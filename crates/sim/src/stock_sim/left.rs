//! What the whole program leaves standing, read in the part's own frame
//! (#5449, #1565).
//!
//! Provenance: our own design. The solid test is `solid_rest`'s ray
//! parity, the material is the classic voxel model (a cell stands until
//! some tool's swept envelope reaches over it), and the pieces are found
//! by textbook flood fill and shortest paths on the grid. Nothing from
//! vendor binaries.
//!
//! ## Why this reading exists
//!
//! The column verdict (`deviate`) reads the program in the frame of the
//! setup it ends in. A program that turns the part between setups cuts
//! faces that frame cannot see, and a carried body's turned faces read
//! up to a cell and a half proud, so that verdict's rest says nothing
//! about them. This reading keeps the material in the PART's frame: a
//! voxel of the stock stands until one setup's tool, in that setup's own
//! frame, comes down over it.
//!
//! ## The laws here
//!
//! - **Each setup is its envelope.** A setup's ops are cut into one
//!   column grid in that setup's frame, from a top over the stock: each
//!   column then holds the lowest the tool's bottom came there
//!   ([`Envelope`]). A voxel stands while it is under every envelope -
//!   the column atom's own law (an upright tool takes everything over
//!   its bottom), so the order of the setups cannot change what is left.
//! - **Leftover is material outside the part**, the part read as a solid
//!   per voxel column (ray parity). A column whose crossings do not pair
//!   is unjudged: counted, never leftover.
//! - **A stock is its own mesh where it has one.** A voxel stands in it
//!   by the mesh's ray parity on the reading's grid, as the part is read:
//!   a body's columns are read at their centres and stand up to a cell
//!   beside the mesh, which read as metal along every face the program
//!   leaves as the stock came. A column whose crossings do not pair is
//!   judged on the body.
//! - **A piece is one face-connected run of leftover voxels.** One that
//!   shares a face with the part (or with an unjudged column, where a
//!   face of the part lies on the ray) is metal left standing; it is
//!   reported past three voxels, never under [`LEFT_REPORT_MIN`]. One
//!   that touches the part nowhere is a piece the program cut free.
//! - **A thin piece is read again finer.** One past a voxel and a half
//!   but under that line is read again in boxes round it, each small
//!   enough for a grid a third of [`LEFT_REPORT_MIN`] or finer (0.1 mm
//!   where the budget allows), so it is judged to that floor however long
//!   it runs; a piece two boxes split is one piece. That floor is the reading's, the same for every job: a 2 mm ball's
//!   corner round (0.29 off a sharp corner) stays under it, a 0.6 sliver
//!   does not.
//! - **How proud is measured to the part's own facets.** The shortest
//!   paths through a piece's own voxels pick its farthest voxel; that
//!   voxel's centre is measured to the facets, half a voxel on for the
//!   metal past it. The path alone counts the voxel beside the part a
//!   whole voxel from it and runs long on a slope: up to a voxel high.
//! - **The voxel edge is stated.** The caller picks it from the stock's
//!   volume and a voxel budget ([`left_edge`]); each piece carries the
//!   edge it was read on.

use std::cmp::Reverse;

use super::carry::Body;
use super::cut::{simulate, SimOp};
use super::dexel::Dexel;
use super::gouge::dist_pt_tri;
use super::kernel::StockError;

use crate::cl::{ArcPlane, Move};
use crate::geo2d::Point2;
use crate::geometry::{Point3, Triangle};
use crate::solid_rest::{crossings_from_claims, plane_claim, Claim, Crossings};

#[path = "left_pieces.rs"]
mod pieces_of;
use pieces_of::{pieces, tiles};

#[path = "left_column.rs"]
mod column;
pub use column::top_at;

#[cfg(test)]
#[path = "left_tests.rs"]
mod tests;

/// The most voxels one reading may hold (three bit planes, about 100 MB).
pub const LEFT_MAX_VOXELS: usize = 256_000_000;

/// A rigid map, `p' = r p + t`, `r` row-major.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rigid {
    pub r: [[f64; 3]; 3],
    pub t: [f64; 3],
}

impl Rigid {
    pub const IDENTITY: Rigid = Rigid { r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], t: [0.0; 3] };

    #[must_use]
    pub fn apply(&self, p: Point3) -> Point3 {
        let (r, t) = (&self.r, &self.t);
        Point3::new(
            r[0][0] * p.x + r[0][1] * p.y + r[0][2] * p.z + t[0],
            r[1][0] * p.x + r[1][1] * p.y + r[1][2] * p.z + t[1],
            r[2][0] * p.x + r[2][1] * p.y + r[2][2] * p.z + t[2],
        )
    }

    /// The map back: `r` is a rotation, so its inverse is its transpose.
    #[must_use]
    pub fn inverse(&self) -> Rigid {
        let (r, t) = (&self.r, &self.t);
        let rt = [[r[0][0], r[1][0], r[2][0]], [r[0][1], r[1][1], r[2][1]], [r[0][2], r[1][2], r[2][2]]];
        let back = |i: usize| -(rt[i][0] * t[0] + rt[i][1] * t[1] + rt[i][2] * t[2]);
        Rigid { r: rt, t: [back(0), back(1), back(2)] }
    }

    /// `self`, then `next`: the map `p -> next(self(p))`.
    #[must_use]
    pub fn then(&self, next: &Rigid) -> Rigid {
        let (a, b) = (&self.r, &next.r);
        let r = std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| b[i][k] * a[k][j]).sum()));
        let t = next.apply(Point3::new(self.t[0], self.t[1], self.t[2]));
        Rigid { r, t: [t.x, t.y, t.z] }
    }
}

/// One setup's swept envelope. `low` is a column grid in the setup's
/// frame over the stock, cut by every op of the setup from a top over
/// the stock: each column's top is the lowest the tool's bottom came
/// there. `to_setup` maps the part frame into the setup's frame.
#[derive(Clone, Debug)]
pub struct Envelope {
    pub to_setup: Rigid,
    pub low: Dexel,
}

impl Envelope {
    /// Cut `ops` into a grid over `min..max` (the stock's box in the
    /// setup's frame) on `cell`, from a top a cell over the stock.
    ///
    /// # Errors
    /// The grid or the ops are invalid (`Dexel::block`, `simulate`).
    pub fn cut(to_setup: Rigid, min: Point3, max: Point3, cell: f64, ops: &[SimOp]) -> Result<Envelope, StockError> {
        let mut low = Dexel::block(min.x - cell, min.y - cell, max.x + cell, max.y + cell, max.z + cell, cell)?;
        // Only the columns are read: a block's cut history would keep
        // every move's exact sweep for nothing.
        low.history = None;
        simulate(&mut low, ops)?;
        Ok(Envelope { to_setup, low })
    }

    fn keeps(&self, p: Point3) -> bool {
        let q = self.to_setup.apply(p);
        self.low.col(Point2::new(q.x, q.y)).is_none_or(|k| q.z < self.low.top_at(k))
    }
}

/// A body the material must stand in - the stock the program starts
/// from, or a setup's own block a clip lowers it to - and the map from
/// the part frame into the body's setup frame.
pub struct Within<'a> {
    pub body: &'a Body,
    pub to_setup: Rigid,
    /// The stock's own facets in the body's frame (empty: the body
    /// alone). The body's columns are read at their centres and stand up
    /// to a cell beside the mesh.
    pub facets: &'a [Triangle],
}

impl Within<'_> {
    fn holds(&self, p: Point3) -> bool {
        let q = self.to_setup.apply(p);
        let Some(k) = self.body.dex.col(Point2::new(q.x, q.y)) else { return false };
        !self.body.empty_at(k) && self.body.floor_at(k) <= q.z && q.z <= self.body.dex.top_at(k)
    }
}

/// Leftover standing no farther than this off the part is not reported,
/// mm: a 2 mm ball's corner round stands 0.29 off a sharp corner. It is
/// the reading's own floor, the same for every job; a piece too thin for
/// its grid to judge is read again finer, never let through.
pub const LEFT_REPORT_MIN: f64 = 0.4;
/// A thin piece's second reading: its finest edge, a box's voxel budget,
/// and how many boxes are read again (largest pieces first; a piece past
/// them is counted).
const FINE_EDGE: f64 = 0.1;
const FINE_BUDGET: usize = 16_000_000;
const FINE_MAX: usize = 40;

/// One setup the program cuts in: the map from the part frame into the
/// setup's frame, and the setup's ops.
pub struct SetupCut<'a> {
    pub to_setup: Rigid,
    pub ops: &'a [SimOp<'a>],
}

/// What one reading is given.
pub struct LeftInput<'a> {
    /// The stock the program starts from, then each clip's block.
    pub within: &'a [Within<'a>],
    /// One per setup the program cuts in.
    pub setups: &'a [SetupCut<'a>],
    /// The part's facets, in the part frame.
    pub part: &'a [Triangle],
    /// The part-frame box read (the stock's bounds there).
    pub min: Point3,
    pub max: Point3,
    /// The voxel edge, mm.
    pub edge: f64,
}

/// One piece of leftover.
#[derive(Clone, Debug, PartialEq)]
pub struct Piece {
    pub voxels: usize,
    pub volume: f64,
    /// How far it reaches from the part, mm; `None` for a piece cut free.
    pub proud: Option<f64>,
    /// Part frame: the voxel reaching farthest from the part (a free
    /// piece: its lowest voxel).
    pub at: Point3,
    pub min: Point3,
    pub max: Point3,
    /// The voxel edge it was read on, mm.
    pub edge: f64,
}

/// The reading.
#[derive(Clone, Debug, PartialEq)]
pub struct LeftReport {
    pub edge: f64,
    pub voxels: [usize; 3],
    /// Voxel columns whose part crossings do not pair.
    pub unjudged_columns: usize,
    /// Metal left standing, farthest reaching first.
    pub left: Vec<Piece>,
    /// Pieces cut free, largest first.
    pub freed: Vec<Piece>,
    /// Thin pieces not read again (past the finer reads' count): metal
    /// under the coarse grid's own line is unjudged there.
    pub thin_unread: usize,
}

/// The voxel edge that keeps the box `min..max` under `budget` voxels,
/// never finer than `finest`.
#[must_use]
pub fn left_edge(min: Point3, max: Point3, budget: usize, finest: f64) -> f64 {
    let v = (max.x - min.x).max(0.0) * (max.y - min.y).max(0.0) * (max.z - min.z).max(0.0);
    (v / budget.max(1) as f64).cbrt().max(finest)
}

/// Read what the program leaves (module laws).
///
/// # Errors
/// No stock, a box or edge that is not finite and positive, or more
/// voxels than [`LEFT_MAX_VOXELS`].
pub fn program_left(input: &LeftInput) -> Result<LeftReport, StockError> {
    if input.within.is_empty() {
        return Err(StockError::Invalid("no stock to read the leftover in".into()));
    }
    let h = input.edge;
    let clear = LEFT_REPORT_MIN.max(3.0 * h);
    // Thicker than a voxel and a half (the grid's own noise reads up to
    // that) and able to be past the floor once read finer.
    let thin = (LEFT_REPORT_MIN - h / 2.0).max(1.5 * h);
    let coarse = read_grid(input, input.min, input.max, h, h, thin)?;
    let g = coarse.grid;
    let (left, mut thin_pieces): (Vec<(Piece, Vec<usize>)>, Vec<_>) =
        coarse.touching.into_iter().partition(|(p, _)| p.proud.unwrap_or(0.0) > clear);
    let mut left: Vec<Piece> = left.into_iter().map(|(p, _)| p).collect();
    thin_pieces.sort_by_key(|(p, _)| Reverse(p.voxels));
    // Fine enough that the finer read's own floor is the report's.
    let t = (LEFT_REPORT_MIN / 3.0).max(FINE_EDGE);
    let (mut reads, mut thin_unread) = (0, 0);
    for (_, run) in &thin_pieces {
        let mut pts: Vec<Point3> = run.iter().map(|&v| g.ijk(v)).map(|(i, j, k)| g.centre(i, j, k)).collect();
        // Three voxels round the piece's voxels, half a voxel to their faces.
        let boxes = tiles(&mut pts, 3.5 * h, input.min, input.max, t, FINE_BUDGET);
        if reads + boxes.len() > FINE_MAX {
            thin_unread += 1;
            continue;
        }
        reads += boxes.len();
        // The boxes see every piece in them. This piece's own are those
        // with a voxel in its voxels or a voxel round them; another piece
        // in a box is read with its own (a box test against what is listed
        // hid a separate skin inside a ring's box). Any voxel, not the
        // farthest: that can stand on metal too narrow for the first grid
        // (a fin on a skin), past this piece's voxels. Listed once: a box
        // can hold millions of other pieces' voxels, each looked up.
        let mut near: Vec<usize> = run.iter().flat_map(|&v| g.around(v, true).map(|(u, _)| u).chain([v])).collect();
        near.sort_unstable();
        near.dedup();
        let own = |at: Point3| g.voxel_of(at).is_some_and(|v| near.binary_search(&v).is_ok());
        let mut found: Vec<Piece> = Vec::new();
        for (lo, hi) in boxes {
            let fine = left_edge(lo, hi, FINE_BUDGET, FINE_EDGE);
            // Envelope columns half the voxel: a turned setup's column then
            // sits at most a quarter voxel and a bit off the voxel it judges.
            let read = read_grid(input, lo, hi, fine, fine / 2.0, LEFT_REPORT_MIN.max(3.0 * fine))?;
            let f = read.grid;
            let mine = |vs: &Vec<usize>| {
                vs.iter().any(|&v| {
                    let (i, j, k) = f.ijk(v);
                    own(f.centre(i, j, k))
                })
            };
            found.extend(read.touching.into_iter().filter(|(_, vs)| mine(vs)).map(|(p, _)| p));
        }
        left.extend(joined(found));
    }
    left.sort_by(|a, b| b.proud.unwrap_or(0.0).total_cmp(&a.proud.unwrap_or(0.0)));
    Ok(LeftReport { edge: h, voxels: coarse.voxels, unjudged_columns: coarse.unjudged, left, freed: coarse.freed, thin_unread })
}

/// One grid's reading.
struct Read {
    grid: Grid,
    voxels: [usize; 3],
    unjudged: usize,
    /// The pieces touching the part that reach past the floor asked for,
    /// each with its voxels.
    touching: Vec<(Piece, Vec<usize>)>,
    freed: Vec<Piece>,
}

/// Read `min..max` on `edge`: each setup's envelope cut over that box on
/// `cell`, the leftover, and the pieces touching the part that reach
/// past `floor`, each measured to the part's facets.
fn read_grid(input: &LeftInput, min: Point3, max: Point3, edge: f64, cell: f64, floor: f64) -> Result<Read, StockError> {
    let g = Grid::of(min, max, edge)?;
    let (part, open) = mesh_solid(&g, input.part);
    let rest = standing(input.within, input.setups, &g, cell, &part, &open)?;
    // The path measure is at most half a voxel over the facet measure,
    // so a piece it passes over never reaches past `floor`.
    let (touching, freed) = pieces(&g, &rest, &part, &open, floor - g.h / 2.0);
    let touching = touching
        .into_iter()
        .filter_map(|(mut p, run)| {
            let d = input.part.iter().map(|t| dist_pt_tri(p.at, t)).fold(f64::INFINITY, f64::min) + g.h / 2.0;
            p.proud = Some(d);
            (d > floor).then_some((p, run))
        })
        .collect();
    Ok(Read { grid: g, voxels: [g.nx, g.ny, g.nz], unjudged: open.iter().filter(|o| **o).count(), touching, freed })
}

/// The material standing on `g` outside `part`: in every `within` body
/// (on its mesh's solid where it has one), under each setup's envelope
/// cut on `cell` over the grid's own box. The grid's, not the box it was
/// asked for: a box a whole number of voxels across can round to one
/// voxel more (a column's 5 +- 0.025 is 1.0000000000000142 voxels of
/// 0.05), and a voxel past an envelope reads as never cut by it.
fn standing(within: &[Within], setups: &[SetupCut], g: &Grid, cell: f64, part: &Bits, open: &[bool]) -> Result<Bits, StockError> {
    let (min, max) = (g.o, Point3::new(g.o.x + g.nx as f64 * g.h, g.o.y + g.ny as f64 * g.h, g.o.z + g.nz as f64 * g.h));
    let envs = setups
        .iter()
        .map(|s| {
            let (lo, hi) = box_in(&s.to_setup, min, max);
            // A setup's column grid stays under the column engine's 1023 a side.
            let cell = cell.max((hi.x - lo.x).max(hi.y - lo.y) / 1000.0);
            let moves: Vec<Vec<Move>> = s.ops.iter().map(|o| near(o, lo, hi, cell)).collect();
            let ops: Vec<SimOp> = s.ops.iter().zip(&moves).map(|(o, m)| SimOp { moves: m, ..*o }).collect();
            Envelope::cut(s.to_setup, lo, hi, cell, &ops)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let stocks: Vec<Option<(Bits, Vec<bool>)>> = within
        .iter()
        .map(|w| {
            (!w.facets.is_empty()).then(|| {
                let back = w.to_setup.inverse();
                let f: Vec<Triangle> =
                    w.facets.iter().map(|t| Triangle { a: back.apply(t.a), b: back.apply(t.b), c: back.apply(t.c) }).collect();
                mesh_solid(g, &f)
            })
        })
        .collect();
    Ok(leftover(g, part, open, within, &stocks, &envs))
}

/// `op`'s moves that can lower a column of the setup-frame box `lo..hi`
/// cut on `cell`: the rest pass off its columns or over its top. Each
/// move only lowers its own columns, so the envelope is the same; a fine
/// read's box is small, and every move chorded on its fine cell cost
/// seconds a box. An arc's bound is its ends grown by its diameter.
fn near(op: &SimOp, lo: Point3, hi: Point3, cell: f64) -> Vec<Move> {
    let grow = op.radius + 2.0 * cell;
    op.moves
        .iter()
        .filter(|m| {
            let (a, b) = (m.from, m.to);
            let arc = m.arc.map_or(0.0, |c| {
                let (u, v) = (c.center.x, c.center.y);
                2.0 * match c.plane {
                    ArcPlane::Xy => (a.x - u).hypot(a.y - v),
                    ArcPlane::Xz => (a.x - u).hypot(a.z - v),
                    ArcPlane::Yz => (a.y - u).hypot(a.z - v),
                }
            });
            let g = grow + arc;
            a.x.min(b.x) - g <= hi.x
                && a.x.max(b.x) + g >= lo.x
                && a.y.min(b.y) - g <= hi.y
                && a.y.max(b.y) + g >= lo.y
                && a.z.min(b.z) - arc <= hi.z + cell
        })
        .copied()
        .collect()
}

/// `found` made one wherever two boxes meet, a voxel apart at most (a
/// piece two boxes split is read in both): the farther reach stands.
fn joined(found: Vec<Piece>) -> Vec<Piece> {
    let meets = |a: &Piece, b: &Piece| {
        let e = a.edge.max(b.edge);
        a.min.x - e <= b.max.x
            && b.min.x - e <= a.max.x
            && a.min.y - e <= b.max.y
            && b.min.y - e <= a.max.y
            && a.min.z - e <= b.max.z
            && b.min.z - e <= a.max.z
    };
    let mut out: Vec<Piece> = Vec::new();
    for mut p in found {
        while let Some(k) = out.iter().position(|q| meets(q, &p)) {
            let q = out.swap_remove(k);
            let far = if q.proud.unwrap_or(0.0) > p.proud.unwrap_or(0.0) { &q } else { &p };
            let (proud, at, edge) = (far.proud, far.at, far.edge);
            p = Piece {
                voxels: p.voxels + q.voxels,
                volume: p.volume + q.volume,
                proud,
                at,
                min: Point3::new(q.min.x.min(p.min.x), q.min.y.min(p.min.y), q.min.z.min(p.min.z)),
                max: Point3::new(q.max.x.max(p.max.x), q.max.y.max(p.max.y), q.max.z.max(p.max.z)),
                edge,
            };
        }
        out.push(p);
    }
    out
}

/// The bounds, in the frame `to` maps into, of the box `min..max`.
fn box_in(to: &Rigid, min: Point3, max: Point3) -> (Point3, Point3) {
    let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for k in 0..8 {
        let c = Point3::new(
            if k & 1 == 0 { min.x } else { max.x },
            if k & 2 == 0 { min.y } else { max.y },
            if k & 4 == 0 { min.z } else { max.z },
        );
        let q = to.apply(c);
        lo = Point3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
        hi = Point3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
    }
    (lo, hi)
}

/// The voxel lattice: centres at `o + (i + 0.5) h`.
#[derive(Clone, Copy, Debug)]
struct Grid {
    o: Point3,
    h: f64,
    nx: usize,
    ny: usize,
    nz: usize,
}

impl Grid {
    fn of(min: Point3, max: Point3, h: f64) -> Result<Grid, StockError> {
        if !(min.is_finite() && max.is_finite() && h.is_finite() && h > 0.0) || max.x <= min.x || max.y <= min.y || max.z <= min.z {
            return Err(StockError::Invalid("the leftover box and voxel edge must be finite, the box non-empty".into()));
        }
        let n = |a: f64, b: f64| ((b - a) / h).ceil().max(1.0);
        let (fx, fy, fz) = (n(min.x, max.x), n(min.y, max.y), n(min.z, max.z));
        if fx * fy * fz > LEFT_MAX_VOXELS as f64 {
            return Err(StockError::Invalid(format!(
                "the leftover grid would be {fx} x {fy} x {fz} voxels of {h} mm; at most {LEFT_MAX_VOXELS}"
            )));
        }
        Ok(Grid { o: min, h, nx: fx as usize, ny: fy as usize, nz: fz as usize })
    }

    fn len(&self) -> usize {
        self.nx * self.ny * self.nz
    }

    fn ijk(&self, v: usize) -> (usize, usize, usize) {
        (v % self.nx, (v / self.nx) % self.ny, v / (self.nx * self.ny))
    }

    fn centre(&self, i: usize, j: usize, k: usize) -> Point3 {
        let c = |o: f64, n: usize| o + (n as f64 + 0.5) * self.h;
        Point3::new(c(self.o.x, i), c(self.o.y, j), c(self.o.z, k))
    }

    /// The voxel holding `p`, if the grid does.
    fn voxel_of(&self, p: Point3) -> Option<usize> {
        let at = |x: f64, o: f64, n: usize| {
            let i = ((x - o) / self.h).floor();
            (i >= 0.0 && i < n as f64).then_some(i as usize)
        };
        Some(at(p.x, self.o.x, self.nx)? + self.nx * (at(p.y, self.o.y, self.ny)? + self.ny * at(p.z, self.o.z, self.nz)?))
    }

    /// The neighbours of `v` inside the grid, each with its centre's
    /// distance: the 6 sharing a face, or all 26.
    fn around(&self, v: usize, all: bool) -> impl Iterator<Item = (usize, f64)> + '_ {
        let (i, j, k) = self.ijk(v);
        (-1i64..=1).flat_map(move |dk| (-1i64..=1).flat_map(move |dj| (-1i64..=1).map(move |di| (di, dj, dk)))).filter_map(
            move |(di, dj, dk)| {
                let steps = di.abs() + dj.abs() + dk.abs();
                if steps == 0 || (!all && steps > 1) {
                    return None;
                }
                let (a, b, c) = (i as i64 + di, j as i64 + dj, k as i64 + dk);
                if a < 0 || b < 0 || c < 0 || a >= self.nx as i64 || b >= self.ny as i64 || c >= self.nz as i64 {
                    return None;
                }
                let u = a as usize + self.nx * (b as usize + self.ny * c as usize);
                Some((u, self.h * (steps as f64).sqrt()))
            },
        )
    }
}

/// One bit per voxel.
struct Bits(Vec<u64>);

impl Bits {
    fn new(n: usize) -> Bits {
        Bits(vec![0; n.div_ceil(64)])
    }

    fn get(&self, v: usize) -> bool {
        self.0.get(v >> 6).is_some_and(|w| (w >> (v & 63)) & 1 == 1)
    }

    fn set(&mut self, v: usize) {
        if let Some(w) = self.0.get_mut(v >> 6) {
            *w |= 1 << (v & 63);
        }
    }

    fn ones(&self) -> impl Iterator<Item = usize> + '_ {
        self.0.iter().enumerate().flat_map(|(n, &w)| (0..64).filter(move |b| (w >> b) & 1 == 1).map(move |b| n * 64 + b))
    }
}

/// A closed mesh's solid on the grid (the part's, or a stock's), and the
/// columns whose crossings do not pair. Facets are binned row by row, so one row's claims are held at
/// a time.
fn mesh_solid(g: &Grid, facets: &[Triangle]) -> (Bits, Vec<bool>) {
    let mut part = Bits::new(g.len());
    let mut open = vec![false; g.nx * g.ny];
    let idx = |lo: f64, hi: f64, o: f64, n: usize| -> Option<(usize, usize)> {
        let a = ((lo - o) / g.h - 0.5).ceil().max(0.0) - 1.0;
        let b = (((hi - o) / g.h - 0.5).floor() + 1.0).min(n as f64 - 1.0);
        (a.is_finite() && b.is_finite() && b >= a.max(0.0)).then(|| (a.max(0.0) as usize, b as usize))
    };
    let spans: Vec<Option<(usize, usize, usize, usize)>> = facets
        .iter()
        .map(|t| {
            let (xs, ys) = ([t.a.x, t.b.x, t.c.x], [t.a.y, t.b.y, t.c.y]);
            let lo = |v: [f64; 3]| v[0].min(v[1]).min(v[2]);
            let hi = |v: [f64; 3]| v[0].max(v[1]).max(v[2]);
            let (i0, i1) = idx(lo(xs), hi(xs), g.o.x, g.nx)?;
            let (j0, j1) = idx(lo(ys), hi(ys), g.o.y, g.ny)?;
            Some((i0, i1, j0, j1))
        })
        .collect();
    let mut order: Vec<usize> = (0..facets.len()).filter(|&f| spans[f].is_some()).collect();
    order.sort_by_key(|&f| spans[f].map_or(0, |s| s.2));
    let (mut next, mut active) = (0usize, Vec::<usize>::new());
    let mut bins: Vec<Vec<Claim>> = (0..g.nx).map(|_| Vec::new()).collect();
    for j in 0..g.ny {
        while let Some(&f) = order.get(next) {
            if spans[f].is_none_or(|s| s.2 > j) {
                break;
            }
            active.push(f);
            next += 1;
        }
        active.retain(|&f| spans[f].is_some_and(|s| s.3 >= j));
        bins.iter_mut().for_each(Vec::clear);
        let cy = g.o.y + (j as f64 + 0.5) * g.h;
        for &f in &active {
            let (Some(t), Some(Some((i0, i1, _, _)))) = (facets.get(f), spans.get(f)) else { continue };
            for (i, bin) in bins.iter_mut().enumerate().take(*i1 + 1).skip(*i0) {
                let cx = g.o.x + (i as f64 + 0.5) * g.h;
                if let Some(c) = plane_claim(&t.a, &t.b, &t.c, cx, cy) {
                    bin.push(c);
                }
            }
        }
        for (i, bin) in bins.iter().enumerate() {
            if bin.is_empty() {
                continue;
            }
            match crossings_from_claims(bin) {
                Crossings::Paired(z) => {
                    for c in z.as_chunks::<2>().0 {
                        let k0 = ((c[0] - g.o.z) / g.h - 0.5).ceil().max(0.0);
                        let k1 = ((c[1] - g.o.z) / g.h - 0.5).floor().min(g.nz as f64 - 1.0);
                        if !(k0.is_finite() && k1.is_finite()) || k1 < k0 {
                            continue;
                        }
                        for k in k0 as usize..=k1 as usize {
                            part.set(i + g.nx * (j + g.ny * k));
                        }
                    }
                }
                Crossings::Open { .. } => open[i + j * g.nx] = true,
            }
        }
    }
    (part, open)
}

/// The material outside the part: in every `within` body (on its mesh's
/// solid, `stocks`, where it has one), under every envelope, in a judged
/// column. Split across threads by word, so the bits are the same
/// whatever the split.
fn leftover(g: &Grid, part: &Bits, open: &[bool], within: &[Within], stocks: &[Option<(Bits, Vec<bool>)>], envs: &[Envelope]) -> Bits {
    let n = g.len();
    let mut rest = Bits::new(n);
    // A small grid (one column read again) is not worth the threads.
    let threads = if n < 1 << 16 { 1 } else { std::thread::available_parallelism().map_or(1, std::num::NonZeroUsize::get).max(1) };
    let chunk = rest.0.len().div_ceil(threads).max(1);
    std::thread::scope(|s| {
        for (c, words) in rest.0.chunks_mut(chunk).enumerate() {
            s.spawn(move || {
                for (w, word) in words.iter_mut().enumerate() {
                    let base = (c * chunk + w) * 64;
                    let mut bits = 0u64;
                    for b in 0..64 {
                        let v = base + b;
                        if v >= n {
                            break;
                        }
                        let (i, j, k) = g.ijk(v);
                        let col = i + j * g.nx;
                        if part.get(v) || open[col] {
                            continue;
                        }
                        let p = g.centre(i, j, k);
                        let in_stock = within.iter().zip(stocks).all(|(h, s)| match s {
                            Some((solid, unpaired)) if !unpaired[col] => solid.get(v),
                            _ => h.holds(p),
                        });
                        if in_stock && envs.iter().all(|e| e.keeps(p)) {
                            bits |= 1 << b;
                        }
                    }
                    *word = bits;
                }
            });
        }
    });
    rest
}
