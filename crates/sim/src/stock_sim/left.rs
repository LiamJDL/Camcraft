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
//! - **A piece is one face-connected run of leftover voxels.** One that
//!   shares a face with the part is metal left standing; it is reported
//!   past `min_proud`. One that touches the part nowhere is a piece the
//!   program cut free.
//! - **How proud is measured to the part's own facets.** The shortest
//!   paths through a piece's own voxels pick its farthest voxel; that
//!   voxel's centre is measured to the facets, half a voxel on for the
//!   metal past it. The path alone counts the voxel beside the part a
//!   whole voxel from it and runs long on a slope: up to a voxel high.
//! - **The voxel edge is stated.** The caller picks it from the stock's
//!   volume and a voxel budget ([`left_edge`]); the report carries it.

use super::carry::Body;
use super::cut::{simulate, SimOp};
use super::dexel::Dexel;
use super::gouge::dist_pt_tri;
use super::kernel::StockError;

use crate::geo2d::Point2;
use crate::geometry::{Point3, Triangle};
use crate::solid_rest::{crossings_from_claims, plane_claim, Claim, Crossings};

#[path = "left_pieces.rs"]
mod pieces_of;
use pieces_of::pieces;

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
}

impl Within<'_> {
    fn holds(&self, p: Point3) -> bool {
        let q = self.to_setup.apply(p);
        let Some(k) = self.body.dex.col(Point2::new(q.x, q.y)) else { return false };
        !self.body.empty_at(k) && self.body.floor_at(k) <= q.z && q.z <= self.body.dex.top_at(k)
    }
}

/// What one reading is given.
pub struct LeftInput<'a> {
    /// The stock the program starts from, then each clip's block.
    pub within: &'a [Within<'a>],
    /// One per setup the program cuts in.
    pub envelopes: &'a [Envelope],
    /// The part's facets, in the part frame.
    pub part: &'a [Triangle],
    /// The part-frame box read (the stock's bounds there).
    pub min: Point3,
    pub max: Point3,
    /// The voxel edge, mm.
    pub edge: f64,
    /// Leftover reaching no farther than this from the part is not
    /// reported (the allowance; a voxel or two of the grid's own step).
    pub min_proud: f64,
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
    let g = Grid::of(input.min, input.max, input.edge)?;
    let (part, open) = part_solid(&g, input.part);
    let rest = leftover(&g, &part, &open, input.within, input.envelopes);
    // The path measure is at most half a voxel over the facet measure,
    // so a piece it passes over is never past `min_proud`.
    let (left, freed) = pieces(&g, &rest, &part, input.min_proud - g.h / 2.0);
    let mut left: Vec<Piece> = left
        .into_iter()
        .filter_map(|mut p| {
            let d = input.part.iter().map(|t| dist_pt_tri(p.at, t)).fold(f64::INFINITY, f64::min) + g.h / 2.0;
            p.proud = Some(d);
            (d > input.min_proud).then_some(p)
        })
        .collect();
    left.sort_by(|a, b| b.proud.unwrap_or(0.0).total_cmp(&a.proud.unwrap_or(0.0)));
    Ok(LeftReport {
        edge: g.h,
        voxels: [g.nx, g.ny, g.nz],
        unjudged_columns: open.iter().filter(|o| **o).count(),
        left,
        freed,
    })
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

/// The part's solid on the grid, and the columns whose crossings do not
/// pair. Facets are binned row by row, so one row's claims are held at
/// a time.
fn part_solid(g: &Grid, facets: &[Triangle]) -> (Bits, Vec<bool>) {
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

/// The material outside the part: in every `within` body, under every
/// envelope, in a judged column. Split across threads by word, so the
/// bits are the same whatever the split.
fn leftover(g: &Grid, part: &Bits, open: &[bool], within: &[Within], envs: &[Envelope]) -> Bits {
    let n = g.len();
    let mut rest = Bits::new(n);
    let threads = std::thread::available_parallelism().map_or(1, std::num::NonZeroUsize::get).max(1);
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
                        if part.get(v) || open[i + j * g.nx] {
                            continue;
                        }
                        let p = g.centre(i, j, k);
                        if within.iter().all(|h| h.holds(p)) && envs.iter().all(|e| e.keeps(p)) {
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
