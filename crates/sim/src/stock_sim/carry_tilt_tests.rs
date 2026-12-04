//! The carry through any turn (#5435): the exact read along slanted
//! lines, and each ray read it leans on, checked against intersections
//! worked out here.
//! Provenance: our own made-up blocks, a slot, a bar and a clip grid.

use std::sync::Arc;

use super::super::carried::CarriedStock;
use super::super::carry_exact::{Frame, READ_BUDGET};
use super::super::carry_history::{History, SLANTED_MESH};
use super::super::carry_side::CarryTurn;
use super::super::cut::SimOp;
use super::super::dexel::Dexel;
use super::super::field_body::Lattice;
use super::super::{FieldBody, FIELD_BAND};
use super::*;
use crate::cl::{Move, MoveKind};
use crate::fixture_mesh::FixtureMesh;
use crate::geometry::Triangle;

const D30: f64 = std::f64::consts::FRAC_PI_6;

/// A turn of `a` radians about X, row-major (`p' = r p + t`).
fn about_x(a: f64) -> [[f64; 3]; 3] {
    let (s, c) = a.sin_cos();
    [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
}

fn tilt(r: [[f64; 3]; 3], t: [f64; 3]) -> TiltTurn {
    TiltTurn::from_matrix(r, t).expect("a rigid turn")
}

/// The vertical line through (`x`, `y`) after the turn, back in the old
/// frame: `a + z d`, `z` the new height.
fn line_back(r: [[f64; 3]; 3], t: [f64; 3], x: f64, y: f64) -> ([f64; 3], [f64; 3]) {
    let v = [x - t[0], y - t[1], -t[2]];
    ([0, 1, 2].map(|i| r[0][i] * v[0] + r[1][i] * v[1] + r[2][i] * v[2]), r[2])
}

/// Where the line `a + z d` runs inside the box `lo..hi`.
fn slab(a: [f64; 3], d: [f64; 3], lo: [f64; 3], hi: [f64; 3]) -> Option<(f64, f64)> {
    let (mut enter, mut exit) = (f64::NEG_INFINITY, f64::INFINITY);
    for i in 0..3 {
        if d[i].abs() < 1e-12 {
            if a[i] < lo[i] || a[i] > hi[i] {
                return None;
            }
        } else {
            let (u, v) = ((lo[i] - a[i]) / d[i], (hi[i] - a[i]) / d[i]);
            enter = enter.max(u.min(v));
            exit = exit.min(u.max(v));
        }
    }
    (enter <= exit).then_some((enter, exit))
}

/// `span` less `cut`.
fn less(span: (f64, f64), cut: Option<(f64, f64)>) -> Vec<(f64, f64)> {
    let Some((c0, c1)) = cut.filter(|c| c.1 > span.0 && c.0 < span.1) else { return vec![span] };
    [(span.0, c0), (c1, span.1)].into_iter().filter(|(a, b)| b > a).collect()
}

fn close(got: &[(f64, f64)], want: &[(f64, f64)], tol: f64) -> bool {
    got.len() == want.len() && got.iter().zip(want).all(|(g, w)| (g.0 - w.0).abs() <= tol && (g.1 - w.1).abs() <= tol)
}

fn feed(a: (f64, f64, f64), b: (f64, f64, f64)) -> Move {
    Move::new(MoveKind::Feed, Point3::new(a.0, a.1, a.2), Point3::new(b.0, b.1, b.2), Some(300.0))
}

/// A closed box, each face wound outward.
fn box_facets(lo: [f64; 3], hi: [f64; 3]) -> Vec<Triangle> {
    let p = |i: usize| {
        Point3::new(
            if i & 1 == 0 { lo[0] } else { hi[0] },
            if i & 2 == 0 { lo[1] } else { hi[1] },
            if i & 4 == 0 { lo[2] } else { hi[2] },
        )
    };
    [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]]
        .iter()
        .flat_map(|f| [Triangle::new(p(f[0]), p(f[1]), p(f[2])), Triangle::new(p(f[0]), p(f[2]), p(f[3]))])
        .collect()
}

#[test]
fn block_turned_30_about_x_reads_exact() {
    let (r, t) = (about_x(D30), [5.0, -3.0, 2.0]);
    let body = Body::on_floor(Dexel::block(0.0, 0.0, 40.0, 30.0, 20.0, 1.0).expect("block"), 0.0);
    let out = body.carry_tilted(&tilt(r, t)).expect("exact read");
    let mut full = 0;
    for iy in 0..out.dex.ny {
        for ix in 0..out.dex.nx {
            let (k, c) = (ix + iy * out.dex.nx, out.dex.center(ix, iy));
            let (a, d) = line_back(r, t, c.x, c.y);
            match slab(a, d, [0.0; 3], [40.0, 30.0, 20.0]) {
                Some((f, top)) => {
                    full += 1;
                    assert!(
                        (out.floor_at(k) - f).abs() <= 1e-6 && (out.dex.top_at(k) - top).abs() <= 1e-6,
                        "column ({ix}, {iy}) reads {}..{}, the turned block {f}..{top}",
                        out.floor_at(k),
                        out.dex.top_at(k)
                    );
                }
                None => assert!(out.empty_at(k), "column ({ix}, {iy}) is clear of the turned block"),
            }
        }
    }
    assert!(full > 1000, "{full} columns hold the block");
    // The boundary reads (#1580) take quarter-turn frames: the tilted
    // body keeps its exact columns, not the turned history.
    assert!(!out.has_continuous_history(), "a tilted body keeps no turned history");
}

#[test]
fn quarter_turns_keep_their_kinds() {
    let kind = |deg: f64| CarryTurn::from_matrix(about_x(deg.to_radians()), [0.0; 3]).expect("a rigid turn");
    assert!(matches!(kind(90.0), CarryTurn::Side(_)), "{:?}", kind(90.0));
    assert!(matches!(kind(180.0), CarryTurn::Lattice(_)), "{:?}", kind(180.0));
    let thirty = kind(30.0);
    assert!(matches!(thirty, CarryTurn::Tilted(_)), "{thirty:?}");
    assert!(thirty.re_read() && !thirty.side_on());
    assert!(kind(90.0).re_read() && !kind(180.0).re_read());
}

#[test]
fn mirror_refused() {
    let mut r = about_x(D30);
    r[0] = [-1.0, 0.0, 0.0];
    let err = CarryTurn::from_matrix(r, [0.0; 3]).expect_err("a mirror");
    assert_eq!(err, "the transform between the setups mirrors the part - no rigid re-clamp does that");
}

#[test]
fn not_rigid_refused() {
    let stretched = [[1.0, 0.0, 0.0], [0.0, 0.9, -0.5], [0.0, 0.5, 0.9]];
    let err = CarryTurn::from_matrix(stretched, [0.0; 3]).expect_err("not rigid");
    assert_eq!(err, "the transform between the setups is not a rigid turn");
    let doubled = [[1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];
    assert_eq!(TiltTurn::from_matrix(doubled, [0.0; 3]).expect_err("not rigid"), err);
    let mut lost = about_x(D30);
    lost[1][1] = f64::NAN;
    assert!(TiltTurn::from_matrix(lost, [0.0; 3]).expect_err("not finite").contains("not finite"));
}

#[test]
fn field_refuses_a_tilt_by_name() {
    let lat = Lattice { x0: 0.0, y0: 0.0, cell: 1.0, nx: 4, ny: 4 };
    let field = CarriedStock::Field(Box::new(FieldBody::block(lat, 0.0, 4.0, FIELD_BAND).expect("field block")));
    let turn = CarryTurn::from_matrix(about_x(D30), [0.0; 3]).expect("a tilt");
    assert_eq!(field.carry_through(&turn).expect_err("refused"), FIELD_TILT_CARRY_REFUSAL);
}

/// An upright bar D20 x 20 turned 30 degrees about X: a vertical line
/// runs slanted through it, in and out through its round wall.
#[test]
fn a_slanted_line_reads_the_bar_wall() {
    let (r, t) = (about_x(D30), [0.0; 3]);
    let mut h = History::block(-10.0, -10.0, 10.0, 10.0, 20.0, 1.0);
    h.lo.z = 0.0;
    h.cylinder = Some((0.0, 0.0, 10.0));
    let h = h.turned(Frame::tilted(&tilt(r, t)));
    for (x, y) in [(3.0, 4.0), (0.0, -5.0), (6.0, 12.0), (9.0, 2.0)] {
        let (a, d) = line_back(r, t, x, y);
        let (qa, qb, qc) = (d[0] * d[0] + d[1] * d[1], 2.0 * (a[0] * d[0] + a[1] * d[1]), a[0] * a[0] + a[1] * a[1] - 100.0);
        let disc = qb * qb - 4.0 * qa * qc;
        let wall = (disc >= 0.0).then(|| ((-qb - disc.sqrt()) / (2.0 * qa), (-qb + disc.sqrt()) / (2.0 * qa)));
        let want: Vec<(f64, f64)> = match (wall, slab(a, d, [-10.0, -10.0, 0.0], [10.0, 10.0, 20.0])) {
            (Some(w), Some(b)) if w.0.max(b.0) < w.1.min(b.1) => vec![(w.0.max(b.0), w.1.min(b.1))],
            _ => Vec::new(),
        };
        let got = h.spans(x, y).expect("read");
        assert!(close(&got, &want, 1e-9), "({x}, {y}) reads {got:?}, the bar holds {want:?}");
    }
}

/// A 20 x 12 x 10 block with a D4 slot along X at y 6, 4 deep (the
/// channel y 4..8 from z 6 up), turned 30 degrees about X: each line
/// reads the block less the channel, and the body takes its ends.
#[test]
fn a_slanted_line_reads_the_slot_exact() {
    let mut stock = CarriedStock::Column(Body::on_floor(Dexel::block(0.0, 0.0, 20.0, 12.0, 10.0, 0.5).expect("block"), 0.0));
    let slot = [feed((-5.0, 6.0, 6.0), (25.0, 6.0, 6.0))];
    stock.simulate(&[SimOp { moves: &slot, radius: 2.0, ball: false, cone: None, corner: None }]).expect("cut");
    let body = stock.into_body().expect("column body");
    let (r, t) = (about_x(D30), [0.0; 3]);
    let h = body.dex.history.as_ref().expect("retained cuts").turned(Frame::tilted(&tilt(r, t)));
    let out = body.carry_tilted(&tilt(r, t)).expect("exact read");
    let (mut across, mut ends) = (0, 0);
    for iy in 0..out.dex.ny {
        for ix in (0..out.dex.nx).step_by(7) {
            let (k, c) = (ix + iy * out.dex.nx, out.dex.center(ix, iy));
            let (a, d) = line_back(r, t, c.x, c.y);
            let want = slab(a, d, [0.0; 3], [20.0, 12.0, 10.0])
                .map_or_else(Vec::new, |b| less(b, slab(a, d, [-1e9, 4.0, 6.0], [1e9, 8.0, 1e9])));
            across += usize::from(want.len() == 2);
            let got = h.spans(c.x, c.y).expect("read");
            assert!(close(&got, &want, 1e-3), "column ({ix}, {iy}) reads {got:?}, the slotted block {want:?}");
            if let (Some(first), Some(last)) = (want.first(), want.last()) {
                ends += 1;
                assert!(
                    (out.floor_at(k) - first.0).abs() <= 1e-3 && (out.dex.top_at(k) - last.1).abs() <= 1e-3,
                    "column ({ix}, {iy}) holds {}..{}, the slotted block {}..{}",
                    out.floor_at(k),
                    out.dex.top_at(k),
                    first.0,
                    last.1
                );
            }
        }
    }
    assert!(across > 0 && ends > 50, "{across} lines cross the slot, {ends} hold material");
}

/// A 10 mm cube whose clip grid holds the y < 5 half down to z 5, turned
/// 30 degrees about X: a line loses what runs over the low half above 5.
#[test]
fn a_slanted_line_reads_the_clip() {
    let mut h = History::block(0.0, 0.0, 10.0, 10.0, 10.0, 1.0);
    h.lo.z = 0.0;
    let mut grid = Dexel::block(0.0, 0.0, 10.0, 10.0, 10.0, 1.0).expect("grid");
    for k in 0..grid.nx * grid.ny {
        if k / grid.nx < 5 {
            grid.set(k, 5.0);
        }
    }
    h.clip(&grid);
    let (r, t) = (about_x(D30), [0.0; 3]);
    let h = h.turned(Frame::tilted(&tilt(r, t)));
    for (x, y) in [(2.5, -3.0), (7.5, 0.5), (4.5, 1.5), (1.5, 6.0)] {
        let (a, d) = line_back(r, t, x, y);
        let want = slab(a, d, [0.0; 3], [10.0; 3])
            .map_or_else(Vec::new, |b| less(b, slab(a, d, [-1e9, -1e9, 5.0], [1e9, 5.0, 1e9])));
        let got = h.spans(x, y).expect("read");
        assert!(close(&got, &want, 1e-9), "({x}, {y}) reads {got:?}, the clipped cube {want:?}");
    }
}

/// The stock mesh is read along an axis only: a slanted line is refused
/// by name, so the carry takes the column hull.
#[test]
fn a_slanted_line_through_a_stock_mesh_is_refused_by_name() {
    let mesh = Arc::new(FixtureMesh::build(&box_facets([0.0; 3], [10.0; 3])).expect("a closed box"));
    let h = History::with_mesh(Point3::new(0.0, 0.0, 0.0), Point3::new(10.0, 10.0, 10.0), 1.0, mesh);
    let h = h.turned(Frame::tilted(&tilt(about_x(D30), [0.0; 3])));
    assert_eq!(h.spans(5.0, 2.0).expect_err("refused"), SLANTED_MESH);
}

fn about_y(a: f64) -> [[f64; 3]; 3] {
    let (s, c) = a.sin_cos();
    [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
}

/// `a b`: turn by `b`, then by `a`.
fn times(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [0, 1, 2].map(|i| [0, 1, 2].map(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}

/// 25 degrees about X, then 10 about Y, and a shift.
fn compound() -> ([[f64; 3]; 3], [f64; 3]) {
    (times(about_y(10f64.to_radians()), about_x(25f64.to_radians())), [3.0, -2.0, 1.5])
}

/// The box `lo..hi` turned: the bounds of its eight corners.
fn turned_box(turn: &TiltTurn, lo: [f64; 3], hi: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let (mut a, mut b) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for i in 0..8 {
        let pick = |bit: usize, j: usize| if i & bit == 0 { lo[j] } else { hi[j] };
        let p = turn.apply(Point3::new(pick(1, 0), pick(2, 1), pick(4, 2)));
        for (j, v) in [p.x, p.y, p.z].into_iter().enumerate() {
            a[j] = a[j].min(v);
            b[j] = b[j].max(v);
        }
    }
    (a, b)
}

/// A 20 x 12 x 10 block of `cell` columns, each pass cut by a flat 4 mm
/// end mill, its cuts retained.
fn cut_block(cell: f64, passes: &[&[Move]]) -> Body {
    let mut stock = CarriedStock::Column(Body::on_floor(Dexel::block(0.0, 0.0, 20.0, 12.0, 10.0, cell).expect("block"), 0.0));
    for moves in passes {
        stock.simulate(&[SimOp { moves, radius: 2.0, ball: false, cone: None, corner: None }]).expect("cut");
    }
    stock.into_body().expect("column body")
}

/// An L pocket 4 deep, its ends round.
fn pocket() -> [Move; 2] {
    [feed((5.0, 4.0, 6.0), (5.0, 8.0, 6.0)), feed((5.0, 8.0, 6.0), (14.0, 8.0, 6.0))]
}

/// The block with the L pocket and a step 3 down along its front.
fn pocketed() -> Body {
    cut_block(0.5, &[&pocket(), &[feed((-5.0, 0.0, 7.0), (25.0, 0.0, 7.0))]])
}

fn bare(mut body: Body) -> Body {
    body.dex.history = None;
    body
}

/// Along every new column's centre line, each point inside an old
/// column's prism (its cell, floor to top) lies between the new floor
/// and top: the hull holds what the columns hold.
#[test]
fn hull_never_smaller() {
    let body = bare(pocketed());
    let (r, t) = compound();
    let out = body.carry_tilted(&tilt(r, t)).expect("column hull");
    let d = &body.dex;
    let held = |q: [f64; 3]| {
        let (fx, fy) = ((q[0] - d.x0) / d.cell, (q[1] - d.y0) / d.cell);
        if fx < 0.0 || fy < 0.0 || fx >= d.nx as f64 || fy >= d.ny as f64 {
            return false;
        }
        let k = fx as usize + fy as usize * d.nx;
        !body.empty_at(k) && body.floor_at(k) <= q[2] && q[2] <= d.top_at(k)
    };
    let (lo, hi) = turned_box(&tilt(r, t), [0.0; 3], [20.0, 12.0, 10.0]);
    let step = d.cell / 32.0;
    let steps = ((hi[2] - lo[2] + 2.0 * d.cell) / step) as usize;
    let mut points = 0;
    for iy in 0..out.dex.ny {
        for ix in 0..out.dex.nx {
            let (k, c) = (ix + iy * out.dex.nx, out.dex.center(ix, iy));
            let (a, dir) = line_back(r, t, c.x, c.y);
            for i in 0..=steps {
                let s = lo[2] - d.cell + i as f64 * step;
                if held([0, 1, 2].map(|j| a[j] + s * dir[j])) {
                    points += 1;
                    assert!(
                        out.floor_at(k) - 1e-9 <= s && s <= out.dex.top_at(k) + 1e-9,
                        "column ({ix}, {iy}) holds {}..{}, material stands at {s}",
                        out.floor_at(k),
                        out.dex.top_at(k)
                    );
                }
            }
        }
    }
    assert!(points > 100_000, "{points} points held");
}

/// A face level in the old frame lands exact: the block's bottom and
/// top, turned 20 degrees about X, read as their planes wherever a
/// column's centre line meets them inside the block.
#[test]
fn level_face_lands_exact() {
    let body = bare(Body::on_floor(Dexel::block(0.0, 0.0, 30.0, 24.0, 12.0, 1.0).expect("block"), 0.0));
    let (a20, t) = (20f64.to_radians(), [4.0, -6.0, 2.5]);
    let r = about_x(a20);
    let out = body.carry_tilted(&tilt(r, t)).expect("column hull");
    let (mut floors, mut tops) = (0, 0);
    for iy in 0..out.dex.ny {
        for ix in 0..out.dex.nx {
            let (k, c) = (ix + iy * out.dex.nx, out.dex.center(ix, iy));
            let (a, d) = line_back(r, t, c.x, c.y);
            for (h, got) in [(0.0, out.floor_at(k)), (12.0, out.dex.top_at(k))] {
                let s = (h - a[2]) / d[2];
                let (x, y) = (a[0] + s * d[0], a[1] + s * d[1]);
                if (1.0..=29.0).contains(&x) && (1.0..=23.0).contains(&y) {
                    // The plane z = h turned about X: z' = tz + h / cos + tan (y' - ty).
                    let want = t[2] + h / a20.cos() + a20.tan() * (c.y - t[1]);
                    assert!((got - want).abs() <= 1e-9, "column ({ix}, {iy}) reads {got} on the face at {want}");
                    if h == 0.0 {
                        floors += 1;
                    } else {
                        tops += 1;
                    }
                }
            }
        }
    }
    assert!(floors > 300 && tops > 300, "{floors} floors and {tops} tops on the faces");
}

#[test]
fn turned_body_stays_in_its_box() {
    let body = bare(pocketed());
    let turn = tilt(compound().0, compound().1);
    let out = body.carry_tilted(&turn).expect("column hull");
    let (lo, hi) = turned_box(&turn, [0.0; 3], [20.0, 12.0, 10.0]);
    let cell = out.dex.cell;
    assert_eq!(cell, body.dex.cell);
    let mut full = 0;
    for iy in 0..out.dex.ny {
        for ix in 0..out.dex.nx {
            let k = ix + iy * out.dex.nx;
            if out.empty_at(k) {
                continue;
            }
            full += 1;
            let c = out.dex.center(ix, iy);
            let (f, t) = (out.floor_at(k), out.dex.top_at(k));
            assert!(
                c.x - cell / 2.0 >= lo[0] - cell
                    && c.x + cell / 2.0 <= hi[0] + cell
                    && c.y - cell / 2.0 >= lo[1] - cell
                    && c.y + cell / 2.0 <= hi[1] + cell
                    && f >= lo[2] - cell
                    && t <= hi[2] + cell,
                "column ({ix}, {iy}) at {c:?} holds {f}..{t}, the turned box {lo:?}..{hi:?}"
            );
        }
    }
    assert!(full > 500, "{full} columns hold material");
}

/// A body whose tilted lattice would pass the per-axis limit is refused
/// by name on both paths, never allocated.
#[test]
fn too_tall_refused_by_name() {
    let body = Body::on_floor(Dexel::block(0.0, 0.0, 4.0, 4.0, 10_000.0, 1.0).expect("block"), 0.0);
    let turn = tilt(about_x(D30), [0.0; 3]);
    let exact = body.carry_tilted(&turn).expect_err("too tall to read");
    assert!(exact.contains("4096 cells"), "{exact}");
    let hull = bare(body).carry_tilted(&turn).expect_err("too tall for the hull");
    assert!(hull.contains("4096 cells"), "{hull}");
}

/// An exact read that cannot finish - its budget spent, or a stock mesh
/// it cannot read along a slanted line - takes the column hull.
#[test]
fn spent_budget_takes_the_hull() {
    let turn = tilt(about_x(D30), [0.0; 3]);
    let body = pocketed();
    let hull = bare(body.clone()).carry_tilted(&turn).expect("column hull");
    let mut over = body.clone();
    let h = Arc::make_mut(over.dex.history.as_mut().expect("retained cuts"));
    let cuts = h.cuts.clone();
    // The tilted lattice is 40 x 31 columns: 1240 x (cuts + 1) reads must pass 10 million.
    while h.cuts.len() <= 20_000 {
        h.cuts.extend(cuts.iter().cloned());
    }
    assert_eq!(over.exact_turned(Frame::tilted(&turn)).expect("retained cuts").err().as_deref(), Some(READ_BUDGET));
    let mesh = Arc::new(FixtureMesh::build(&box_facets([0.0; 3], [20.0, 12.0, 10.0])).expect("a closed box"));
    let mut meshed = bare(body);
    meshed.dex.history =
        Some(Arc::new(History::with_mesh(Point3::new(0.0, 0.0, 0.0), Point3::new(20.0, 12.0, 10.0), 0.5, mesh)));
    assert_eq!(meshed.exact_turned(Frame::tilted(&turn)).expect("a stock mesh").err().as_deref(), Some(SLANTED_MESH));
    for (name, body) in [("spent budget", over), ("stock mesh", meshed)] {
        let carried = body.carry_tilted(&turn).unwrap_or_else(|e| panic!("{name}: the column hull, not {e}"));
        assert_eq!((carried.dex.nx, carried.dex.ny), (hull.dex.nx, hull.dex.ny), "{name}");
        assert!((carried.volume() - hull.volume()).abs() < 1e-9, "{name}: {} against {}", carried.volume(), hull.volume());
    }
}

/// A 20 x 12 x 10 block, 1 mm cells, with a slot cut 5 down whose near
/// wall stands 0.4 past a cell edge, between a full column's centre and a
/// cut one's (#5435 review): along Y the wall is at x 10.4, along X at y 6.4.
fn walled(along_x: bool) -> Body {
    let slot = if along_x { feed((-5.0, 8.4, 5.0), (25.0, 8.4, 5.0)) } else { feed((12.4, -5.0, 5.0), (12.4, 17.0, 5.0)) };
    cut_block(1.0, &[&[slot]])
}

/// Along every new column's centre line the hull holds what the exact
/// read of the same cuts holds: a wall whose real face stands between two
/// column centres, turned about Z and tilted about X, and the L pocket's
/// round ends and inside corner under the compound turn. The exact read
/// may sit up to its ray step (0.0001) outside the face. A feather
/// thinner than a cell between two cut centres is below the grid, as
/// before the turn: the pocketed block's step meets the pocket's round end
/// in such a cusp, so it is not judged here.
#[test]
fn hull_holds_the_exact_read() {
    let about_z = |a: f64| {
        let (s, c) = a.sin_cos();
        [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    };
    let tol = 0.0001 + 1e-9;
    for (name, body, (r, t)) in [
        ("the wall along Y turned 30 about Z", walled(false), (about_z(D30), [2.0, -1.0, 0.0])),
        ("the wall along X tilted 30 about X", walled(true), (about_x(D30), [0.0, 0.0, 3.0])),
        ("the L pocket under the compound turn", cut_block(0.5, &[&pocket()]), compound()),
    ] {
        let turn = tilt(r, t);
        let exact = body.carry_tilted(&turn).expect("exact read");
        let hull = bare(body).carry_tilted(&turn).expect("column hull");
        let lattice = |b: &Body| (b.dex.x0, b.dex.y0, b.dex.nx, b.dex.ny);
        assert_eq!(lattice(&exact), lattice(&hull), "{name}: one lattice");
        let mut read = 0;
        for k in 0..exact.dex.nx * exact.dex.ny {
            if exact.empty_at(k) {
                continue;
            }
            read += 1;
            let (f, top) = (exact.floor_at(k), exact.dex.top_at(k));
            assert!(
                !hull.empty_at(k) && hull.floor_at(k) <= f + tol && top <= hull.dex.top_at(k) + tol,
                "{name}: column ({}, {}) holds {}..{} in the hull, {f}..{top} read exact",
                k % exact.dex.nx,
                k / exact.dex.nx,
                hull.floor_at(k),
                hull.dex.top_at(k)
            );
        }
        assert!(read > 200, "{name}: {read} columns read");
    }
}

/// Material never comes back through tilted turns either: a hole drilled
/// before a 30 degree tilt whose read takes the column hull is open when
/// the part tilts back, and the block beside it stands whole.
#[test]
fn a_hole_drilled_before_a_tilt_is_open_when_the_part_tilts_back() {
    let body = bare(cut_block(0.5, &[&[feed((10.0, 6.0, 12.0), (10.0, 6.0, 4.0))]]));
    let there = CarriedStock::Column(body).carry_through(&CarryTurn::Tilted(tilt(about_x(D30), [0.0; 3]))).expect("tilted");
    let home = there
        .carry_through(&CarryTurn::Tilted(tilt(about_x(-D30), [0.0; 3])))
        .expect("tilted back")
        .into_body()
        .expect("column body");
    let d = &home.dex;
    let top = |x: f64, y: f64| {
        let k = d.col(crate::geo2d::Point2::new(x, y)).expect("on the lattice");
        if home.empty_at(k) { f64::NEG_INFINITY } else { d.top_at(k) }
    };
    for (x, y) in [(10.25, 6.25), (9.25, 5.25), (10.75, 6.75)] {
        assert!(top(x, y) <= 4.0 + 1e-9, "the hole is filled at ({x}, {y}): top {}", top(x, y));
    }
    for (x, y) in [(3.25, 3.25), (16.75, 9.25), (5.25, 6.25)] {
        assert!(top(x, y) >= 10.0 - 1e-9, "the block lost material at ({x}, {y}): top {}", top(x, y));
    }
}
