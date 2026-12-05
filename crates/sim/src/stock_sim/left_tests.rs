//! The leftover reading on made-up parts: a ridge the cutter stepped
//! round, a lip a corner radius leaves at an open edge, a fin only a
//! side setup could reach, a skin on a slope, a sliver too thin for the
//! grid, a ring too big for one finer read, a skin inside a ring's box but apart from it, a fin too
//! narrow for the first grid on a skin, a ball's corner round that is no finding, a stock face the
//! program leaves as it came, a core a through cut freed, and an open
//! shell that judges nothing.

use super::*;
use crate::cl::{Move, MoveKind};

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// A closed box, 12 facets.
fn block(lo: Point3, hi: Point3) -> Vec<Triangle> {
    let v = |i: usize| p(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z });
    let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    quads
        .iter()
        .flat_map(|q| [Triangle { a: v(q[0]), b: v(q[1]), c: v(q[2]) }, Triangle { a: v(q[0]), b: v(q[2]), c: v(q[3]) }])
        .collect()
}

fn feed(a: Point3, b: Point3) -> Move {
    Move::new(MoveKind::Feed, a, b, Some(500.0))
}

/// Rows along X at height `z`, every `step` in Y from `y0` to `y1`.
fn rows(z: f64, x0: f64, x1: f64, y0: f64, y1: f64, step: f64) -> Vec<Move> {
    let mut out = Vec::new();
    let mut y = y0;
    while y <= y1 + 1e-9 {
        out.push(feed(p(x0, y, z), p(x1, y, z)));
        y += step;
    }
    out
}

/// Rows along Y, every `step` in X.
fn cols(z: f64, x0: f64, x1: f64, y0: f64, y1: f64, step: f64) -> Vec<Move> {
    let mut out = Vec::new();
    let mut x = x0;
    while x <= x1 + 1e-9 {
        out.push(feed(p(x, y0, z), p(x, y1, z)));
        x += step;
    }
    out
}

fn flat(moves: &[Move], r: f64) -> SimOp<'_> {
    SimOp { moves, radius: r, ball: false, cone: None, corner: None }
}

const EDGE: f64 = 0.25;

/// The 60 x 40 stock, `top` high, as a body in its own frame.
fn stock(top: f64) -> Body {
    Body::on_floor(Dexel::block(-30.0, -20.0, 30.0, 20.0, top, EDGE).expect("stock grid"), 0.0)
}

fn read(stock: &Body, setups: &[SetupCut], part: &[Triangle], top: f64) -> LeftReport {
    let within = [Within { body: stock, to_setup: Rigid::IDENTITY, facets: &[] }];
    program_left(&LeftInput { within: &within, setups, part, min: p(-30.0, -20.0, 0.0), max: p(30.0, 20.0, top), edge: EDGE })
        .expect("reading")
}

/// A setup in the part's own frame.
fn upright<'a>(ops: &'a [SimOp<'a>]) -> SetupCut<'a> {
    SetupCut { to_setup: Rigid::IDENTITY, ops }
}

/// The part: a 60 x 40 base 10 high under 30 of stock.
fn base() -> Vec<Triangle> {
    block(p(-30.0, -20.0, 0.0), p(30.0, 20.0, 10.0))
}

#[test]
fn a_ridge_the_cutter_stepped_round_is_left_standing() {
    let s = stock(30.0);
    let mut moves = rows(10.0, -34.0, -6.0, -24.0, 24.0, 2.0);
    moves.extend(rows(10.0, 6.0, 34.0, -24.0, 24.0, 2.0));
    let ops = [flat(&moves, 4.0)];
    let r = read(&s, &[upright(&ops)], &base(), 30.0);
    assert_eq!(r.left.len(), 1, "{r:?}");
    let ridge = &r.left[0];
    let proud = ridge.proud.expect("touches the part");
    assert!((19.5..=20.5).contains(&proud), "the ridge stands 20 over the base: {proud}");
    assert!(ridge.at.x.abs() < 2.0 && ridge.at.z > 29.0, "{ridge:?}");
    assert!((ridge.volume - 4.0 * 40.0 * 20.0).abs() < 0.1 * 3200.0, "{ridge:?}");
    assert!(r.freed.is_empty(), "{r:?}");
}

/// A D50 face mill's passes along Y at the part top, the last with its
/// centre at `last_x`.
fn bull_face(last_x: f64) -> Vec<Move> {
    let mut moves: Vec<Move> = [-40.0, -20.0, 0.0].iter().flat_map(|&x| cols(10.0, x, x, -50.0, 50.0, 1.0)).collect();
    moves.extend(cols(10.0, last_x, last_x, -50.0, 50.0, 1.0));
    moves
}

/// The D50 with 4 mm insert corners.
fn bull(moves: &[Move]) -> SimOp<'_> {
    SimOp { moves, radius: 25.0, ball: false, cone: None, corner: Some(4.0) }
}

#[test]
fn a_corner_radius_stopping_short_of_an_open_edge_leaves_a_lip() {
    let s = stock(15.0);
    // The periphery 0.3 past the +X edge: the corner stands up to 2.48
    // over the part top at the edge.
    let m = bull_face(30.3 - 25.0);
    let r = read(&s, &[upright(&[bull(&m)])], &base(), 15.0);
    assert_eq!(r.left.len(), 1, "{r:?}");
    let lip = &r.left[0];
    let proud = lip.proud.expect("touches the part");
    assert!((2.0..=2.75).contains(&proud), "the lip stands about 2.5 over the top: {proud}");
    assert!(lip.at.x > 28.0, "at the open edge: {lip:?}");
    // The flat taken past the edge leaves nothing.
    let m = bull_face(10.0);
    let r = read(&s, &[upright(&[bull(&m)])], &base(), 15.0);
    assert!(r.left.is_empty() && r.freed.is_empty(), "{r:?}");
}

/// A prism along Y from a convex outline in X-Z.
fn prism(xz: &[(f64, f64)], y0: f64, y1: f64) -> Vec<Triangle> {
    let v = |i: usize, y: f64| p(xz[i % xz.len()].0, y, xz[i % xz.len()].1);
    let mut out = Vec::new();
    for i in 0..xz.len() {
        out.push(Triangle { a: v(i, y0), b: v(i + 1, y0), c: v(i + 1, y1) });
        out.push(Triangle { a: v(i, y0), b: v(i + 1, y1), c: v(i, y1) });
    }
    for i in 1..xz.len() - 1 {
        for y in [y0, y1] {
            out.push(Triangle { a: v(0, y), b: v(i, y), c: v(i + 1, y) });
        }
    }
    out
}

#[test]
fn metal_left_on_a_slope_is_measured_to_the_part_within_half_a_voxel() {
    // The part's slope is the plane 2x + z = 30; a setup turned to face
    // it takes the stock down to 2 over it: a skin 2 thick, off every
    // grid line and diagonal.
    let part = prism(&[(-15.0, 0.0), (15.0, 0.0), (0.0, 30.0), (-15.0, 30.0)], -20.0, 20.0);
    let (c, s) = (1.0 / 5f64.sqrt(), 2.0 / 5f64.sqrt());
    let slope = Rigid { r: [[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]], t: [0.0; 3] };
    let moves = cols(30.0 * c + 2.0, -38.0, 11.0, -24.0, 24.0, 2.0);
    let ops = [flat(&moves, 4.0)];
    let stock = Body::on_floor(Dexel::block(-15.0, -20.0, 15.0, 20.0, 30.0, EDGE).expect("stock grid"), 0.0);
    let within = [Within { body: &stock, to_setup: Rigid::IDENTITY, facets: &[] }];
    let setups = [SetupCut { to_setup: slope, ops: &ops }];
    let r = program_left(&LeftInput { within: &within, setups: &setups, part: &part, min: p(-15.0, -20.0, 0.0), max: p(15.0, 20.0, 30.0), edge: EDGE })
        .expect("reading");
    assert_eq!(r.left.len(), 1, "{r:?}");
    let proud = r.left[0].proud.expect("touches the part");
    assert!((2.0 - EDGE / 2.0..=2.0 + EDGE / 2.0).contains(&proud), "the skin is 2 thick: {proud}");
}

#[test]
fn a_sliver_too_thin_for_the_grid_is_read_again_and_reported() {
    // A pin 4 x 4 rising 20 over the base (its own column, so no face
    // lies on another); the cutter clears round it but stays 0.6 off
    // its +X face: a sliver 0.6 thick, 4 wide, 20 high.
    let mut part = block(p(-2.0, -2.0, 0.0), p(2.0, 2.0, 30.0));
    for (lo, hi) in [((-30.0, -20.0), (-2.0, 20.0)), ((2.0, -20.0), (30.0, 20.0)), ((-2.0, -20.0), (2.0, -2.0)), ((-2.0, 2.0), (2.0, 20.0))] {
        part.extend(block(p(lo.0, lo.1, 0.0), p(hi.0, hi.1, 10.0)));
    }
    let mut moves = rows(10.0, -34.0, 34.0, -24.0, -4.0, 1.0);
    moves.extend(rows(10.0, -34.0, 34.0, 4.0, 24.0, 1.0));
    moves.extend(cols(10.0, -34.0, -4.0, -24.0, 24.0, 1.0));
    moves.extend(cols(10.0, 4.6, 34.0, -24.0, 24.0, 1.0));
    let s = stock(30.0);
    let r = read(&s, &[upright(&[flat(&moves, 2.0)])], &part, 30.0);
    assert_eq!(r.left.len(), 1, "{r:?}");
    let sliver = &r.left[0];
    let proud = sliver.proud.expect("touches the part");
    assert!((0.5..=0.7).contains(&proud), "the sliver is 0.6 thick: {proud}");
    assert!(sliver.edge < EDGE, "read again finer: {sliver:?}");
    assert!((2.0..2.7).contains(&sliver.at.x), "{sliver:?}");
}

#[test]
fn a_two_millimetre_balls_corner_round_is_no_finding() {
    // A wall to the top at x <= 0 beside a floor at 10; a 2 mm ball rides
    // the wall's foot, its round standing 0.29 off the corner.
    let mut part = block(p(-30.0, -20.0, 0.0), p(0.0, 20.0, 30.0));
    part.extend(block(p(0.0, -20.0, 0.0), p(30.0, 20.0, 10.0)));
    let moves = cols(10.0, 1.0, 34.0, -24.0, 24.0, 0.5);
    let s = stock(30.0);
    let r = read(&s, &[upright(&[SimOp { moves: &moves, radius: 1.0, ball: true, cone: None, corner: None }])], &part, 30.0);
    assert!(r.left.is_empty() && r.freed.is_empty(), "{r:?}");
}

#[test]
fn a_program_that_clears_the_top_leaves_nothing() {
    let s = stock(30.0);
    let m = rows(10.0, -34.0, 34.0, -24.0, 24.0, 2.0);
    let r = read(&s, &[upright(&[flat(&m, 4.0)])], &base(), 30.0);
    assert!(r.left.is_empty() && r.freed.is_empty(), "{r:?}");
    assert_eq!(r.voxels, [240, 160, 120]);
}

/// The part's +X face turned up: x' = -z, y' = y, z' = x.
const SIDE: Rigid = Rigid { r: [[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]], t: [0.0; 3] };

fn side_at(x: f64) -> Vec<Move> {
    // Over the stock above the base (part z 10..30 is x' -30..-10).
    cols(x, -34.0, -14.0, -24.0, 24.0, 2.0)
}

#[test]
fn a_fin_only_the_side_setup_could_reach_is_left_standing() {
    let s = stock(30.0);
    let top = rows(10.0, -34.0, 16.0, -24.0, 24.0, 2.0); // clears x up to 20
    let side = side_at(22.0);
    let (a, b) = ([flat(&top, 4.0)], [flat(&side, 4.0)]);
    let r = read(&s, &[upright(&a), SetupCut { to_setup: SIDE, ops: &b }], &base(), 30.0);
    assert_eq!(r.left.len(), 1, "{r:?}");
    let fin = &r.left[0];
    let proud = fin.proud.expect("touches the part");
    assert!((19.5..=20.5).contains(&proud), "the fin stands 20 over the base: {proud}");
    assert!((20.0..=22.0).contains(&fin.at.x), "{fin:?}");
    assert!(r.freed.is_empty(), "{r:?}");
    // The side setup taken to x 20 leaves nothing.
    let side = side_at(20.0);
    let b = [flat(&side, 4.0)];
    let r = read(&s, &[upright(&a), SetupCut { to_setup: SIDE, ops: &b }], &base(), 30.0);
    assert!(r.left.is_empty() && r.freed.is_empty(), "{r:?}");
}

#[test]
fn a_core_a_through_cut_frees_is_a_free_piece() {
    // A frame 10 high: two side bars and two cross bars round a 30 x 20 window.
    let mut frame = block(p(-30.0, -20.0, 0.0), p(-15.0, 20.0, 10.0));
    frame.extend(block(p(15.0, -20.0, 0.0), p(30.0, 20.0, 10.0)));
    frame.extend(block(p(-15.0, -20.0, 0.0), p(15.0, -10.0, 10.0)));
    frame.extend(block(p(-15.0, 10.0, 0.0), p(15.0, 20.0, 10.0)));
    let s = stock(10.0);
    let (a, b, c, d) = (p(-14.0, -9.0, -1.0), p(14.0, -9.0, -1.0), p(14.0, 9.0, -1.0), p(-14.0, 9.0, -1.0));
    let ring = [feed(a, b), feed(b, c), feed(c, d), feed(d, a)];
    let r = read(&s, &[upright(&[flat(&ring, 1.0)])], &frame, 10.0);
    assert!(r.left.is_empty(), "{r:?}");
    assert_eq!(r.freed.len(), 1, "{r:?}");
    let core = &r.freed[0];
    assert!(core.proud.is_none());
    assert!((core.volume - 26.0 * 16.0 * 10.0).abs() < 0.05 * 4160.0, "{core:?}");
}

#[test]
fn an_open_shell_judges_nothing() {
    let s = stock(30.0);
    let mut part = base();
    part.retain(|t| !(t.a.z == 10.0 && t.b.z == 10.0 && t.c.z == 10.0)); // no top
    let mut moves = rows(10.0, -34.0, -6.0, -24.0, 24.0, 2.0);
    moves.extend(rows(10.0, 6.0, 34.0, -24.0, 24.0, 2.0));
    let r = read(&s, &[upright(&[flat(&moves, 4.0)])], &part, 30.0);
    assert_eq!(r.unjudged_columns, 240 * 160, "{r:?}");
    assert!(r.left.is_empty() && r.freed.is_empty(), "{r:?}");
}

#[test]
fn the_edge_keeps_the_box_under_its_budget() {
    let e = left_edge(p(0.0, 0.0, 0.0), p(100.0, 100.0, 100.0), 1_000_000, 0.1);
    assert!((e - 1.0).abs() < 1e-9, "{e}");
    assert!((left_edge(p(0.0, 0.0, 0.0), p(1.0, 1.0, 1.0), 1_000_000, 0.1) - 0.1).abs() < 1e-12);
}

#[test]
fn a_stock_face_the_program_leaves_as_it_came_is_no_finding() {
    // The part keeps the stock's +X side, 29.3; the stock's columns are
    // 2 mm, so the last one (centre 29) stands to 30.
    let stk = block(p(-30.0, -20.0, 0.0), p(29.3, 20.0, 30.0));
    let body = Body::on_mesh(Dexel::from_facets(&stk, 2.0).expect("stock grid"), &stk);
    let (min, max) = body.bounds().expect("stock bounds");
    assert!(max.x > 29.9, "the columns stand past the mesh: {max:?}");
    let part = block(p(-30.0, -20.0, 0.0), p(29.3, 20.0, 10.0));
    let moves = rows(10.0, -40.0, 40.0, -30.0, 30.0, 4.0);
    let ops = [flat(&moves, 4.0)];
    let within = [Within { body: &body, to_setup: Rigid::IDENTITY, facets: &stk }];
    let r = program_left(&LeftInput { within: &within, setups: &[upright(&ops)], part: &part, min, max, edge: EDGE }).expect("reading");
    assert!(r.left.is_empty(), "nothing stands outside the stock's own mesh: {r:?}");
}

#[test]
fn a_fine_read_keeps_every_move_that_reaches_its_box() {
    let arc = |from: Point3, to: Point3, cx: f64, cy: f64| {
        let mut m = feed(from, to);
        m.arc = Some(crate::cl::ArcMove { center: crate::geo2d::Point2::new(cx, cy), ccw: false, plane: crate::cl::ArcPlane::Xy });
        m
    };
    let moves = [
        feed(p(10.0, 10.0, 0.0), p(11.0, 10.0, 0.0)), // off its columns
        feed(p(0.5, 0.5, 5.0), p(0.6, 0.5, 5.0)),     // over its top
        arc(p(51.0, 50.0, 0.0), p(49.0, 50.0, 0.0), 50.0, 50.0), // a small circle far off: its own plane's radius
        feed(p(-1.0, 0.5, 0.0), p(-1.0, 0.6, 0.0)),   // its radius reaches in
        arc(p(5.0, 4.0, 0.0), p(-3.0, 4.0, 0.0), 1.0, 4.0), // its circle passes under the box
    ];
    let kept = near(&flat(&moves, 1.0), p(0.0, 0.0, 0.0), p(1.0, 1.0, 1.0), 0.1);
    assert_eq!(kept, moves[3..].to_vec());
}

/// A round boss `r` across its corners, `n` sides, `z0..z1` high, round
/// the Z axis, facets facing out.
fn boss(r: f64, n: usize, z0: f64, z1: f64) -> Vec<Triangle> {
    let v = |k: usize, z: f64| {
        let a = std::f64::consts::TAU * k as f64 / n as f64;
        p(r * a.cos(), r * a.sin(), z)
    };
    let (c0, c1) = (p(0.0, 0.0, z0), p(0.0, 0.0, z1));
    (0..n)
        .flat_map(|k| {
            let (a0, a1, b0, b1) = (v(k, z0), v(k + 1, z0), v(k, z1), v(k + 1, z1));
            [
                Triangle { a: a0, b: a1, c: b1 },
                Triangle { a: a0, b: b1, c: b0 },
                Triangle { a: c0, b: a1, c: a0 },
                Triangle { a: c1, b: b0, c: b1 },
            ]
        })
        .collect()
}

#[test]
fn a_ring_too_big_for_one_finer_read_is_read_in_boxes_and_reported_once() {
    // A boss 84 across, 20 high, alone in a 100 x 100 x 20 stock: the
    // cutter circles it 0.55 off and clears the rest to the floor. The
    // ring left is 0.55 thick, too thin for the first grid, and its box
    // holds more than one finer read can.
    let part = boss(42.0, 360, 0.0, 20.0);
    let rc = 42.55 + 2.0;
    let round: Vec<Point3> = (0..=720)
        .map(|k| {
            let a = std::f64::consts::TAU * f64::from(k) / 720.0;
            p(rc * a.cos(), rc * a.sin(), 0.0)
        })
        .collect();
    let mut moves: Vec<Move> = round.windows(2).map(|w| feed(w[0], w[1])).collect();
    for k in 0..=108 {
        let y = f64::from(k) - 54.0;
        if y.abs() < rc {
            let x = (rc * rc - y * y).sqrt();
            moves.push(feed(p(-54.0, y, 0.0), p(-x, y, 0.0)));
            moves.push(feed(p(x, y, 0.0), p(54.0, y, 0.0)));
        } else {
            moves.push(feed(p(-54.0, y, 0.0), p(54.0, y, 0.0)));
        }
    }
    let s = Body::on_floor(Dexel::block(-50.0, -50.0, 50.0, 50.0, 20.0, EDGE).expect("stock grid"), 0.0);
    let within = [Within { body: &s, to_setup: Rigid::IDENTITY, facets: &[] }];
    let ops = [flat(&moves, 2.0)];
    let (min, max) = (p(-50.0, -50.0, 0.0), p(50.0, 50.0, 20.0));
    let r = program_left(&LeftInput { within: &within, setups: &[upright(&ops)], part: &part, min, max, edge: EDGE })
        .expect("reading");
    assert_eq!(r.thin_unread, 0, "every thin piece read again: {r:?}");
    assert_eq!(r.left.len(), 1, "one ring: {:?}", r.left);
    let ring = &r.left[0];
    let proud = ring.proud.expect("touches the part");
    assert!((0.45..=0.65).contains(&proud), "the ring is 0.55 thick: {proud}");
    assert!(ring.edge < EDGE, "read again finer: {ring:?}");
    assert!((41.9..42.7).contains(&ring.at.x.hypot(ring.at.y)), "on the ring: {ring:?}");
    assert!(ring.max.x - ring.min.x > 80.0 && ring.max.y - ring.min.y > 80.0, "the whole ring: {ring:?}");
}

#[test]
fn a_skin_inside_a_rings_box_but_apart_from_it_is_reported_too() {
    // The ring above, and a pin 4 x 4 at x 36..40, y 36..40: inside the
    // ring's box, 13 off the ring. The cutter clears round the pin and
    // stays 0.6 off its +X face. Two pieces, each reported on its own.
    let mut part = boss(42.0, 360, 0.0, 20.0);
    part.extend(block(p(36.0, 36.0, 0.0), p(40.0, 40.0, 20.0)));
    let rc = 42.55 + 2.0;
    let round: Vec<Point3> = (0..=720)
        .map(|k| {
            let a = std::f64::consts::TAU * f64::from(k) / 720.0;
            p(rc * a.cos(), rc * a.sin(), 0.0)
        })
        .collect();
    let mut moves: Vec<Move> = round.windows(2).map(|w| feed(w[0], w[1])).collect();
    for k in 0..=108 {
        let y = f64::from(k) - 54.0;
        let x0 = if y.abs() < rc { (rc * rc - y * y).sqrt() } else { -54.0 };
        if y.abs() < rc {
            moves.push(feed(p(-54.0, y, 0.0), p(-x0, y, 0.0)));
        }
        if (35.0..=41.0).contains(&y) {
            // Up to the pin's -X face, on again 0.6 off its +X face.
            moves.push(feed(p(x0, y, 0.0), p(34.0, y, 0.0)));
            moves.push(feed(p(42.6, y, 0.0), p(54.0, y, 0.0)));
        } else {
            moves.push(feed(p(x0, y, 0.0), p(54.0, y, 0.0)));
        }
    }
    let s = Body::on_floor(Dexel::block(-50.0, -50.0, 50.0, 50.0, 20.0, EDGE).expect("stock grid"), 0.0);
    let within = [Within { body: &s, to_setup: Rigid::IDENTITY, facets: &[] }];
    let ops = [flat(&moves, 2.0)];
    let (min, max) = (p(-50.0, -50.0, 0.0), p(50.0, 50.0, 20.0));
    let r = program_left(&LeftInput { within: &within, setups: &[upright(&ops)], part: &part, min, max, edge: EDGE })
        .expect("reading");
    assert_eq!(r.thin_unread, 0, "every thin piece read again: {r:?}");
    assert_eq!(r.left.len(), 2, "the ring and the pin's skin: {:?}", r.left);
    let on_ring = |q: &Piece| (41.9..42.7).contains(&q.at.x.hypot(q.at.y));
    let ring = r.left.iter().find(|q| on_ring(q)).expect("the ring");
    let skin = r.left.iter().find(|q| !on_ring(q)).expect("the pin's skin");
    assert!(ring.max.x - ring.min.x > 80.0 && ring.max.y - ring.min.y > 80.0, "the whole ring: {ring:?}");
    let proud = skin.proud.expect("touches the pin");
    assert!((0.5..=0.75).contains(&proud), "the skin is 0.6 thick: {proud}");
    assert!((40.0..40.8).contains(&skin.at.x) && (35.5..40.5).contains(&skin.at.y), "on the pin's +X face: {skin:?}");
}

#[test]
fn a_fin_too_narrow_for_the_first_grid_is_reported_with_the_skin_it_stands_on() {
    // A 0.5 skin over the base's top, and on it a fin 0.15 wide at y 0.15..0.30, up to the stock's top. The first grid's
    // columns are at y 0.125 and 0.375 and the cutter reaches both, so only the finer read sees the fin. Skin and fin are
    // one piece, and its farthest voxel is on the fin, five of the first grid's voxels over the skin's own.
    let s = stock(15.0);
    let row = |y: f64| feed(p(-34.0, y, 10.5), p(34.0, y, 10.5));
    let mut moves: Vec<Move> = (0..23).map(|k| row(-24.0 + f64::from(k))).collect();
    moves.push(row(0.15 - 2.0));
    moves.extend((0..22).map(|k| row(24.0 - f64::from(k))));
    moves.push(row(0.30 + 2.0));
    let ops = [flat(&moves, 2.0)];
    let r = read(&s, &[upright(&ops)], &base(), 15.0);
    assert_eq!(r.thin_unread, 0, "every thin piece read again: {r:?}");
    assert_eq!(r.left.len(), 1, "the skin and its fin: {:?}", r.left);
    let piece = &r.left[0];
    let proud = piece.proud.expect("touches the part");
    // The finer read's box ends 0.875 over the skin's voxels: the fin is read up to there.
    assert!(proud > 0.75, "past the 0.5 skin, up the fin: {proud}");
    assert!((0.1..0.35).contains(&piece.at.y), "on the fin: {piece:?}");
}

#[test]
fn a_thin_pieces_boxes_each_fit_one_finer_read_and_hug_it() {
    // The voxel centres of a ring 85 across and 20 high on a quarter grid.
    let all: Vec<Point3> = (0..3600)
        .flat_map(|k| {
            let a = std::f64::consts::TAU * f64::from(k) / 3600.0;
            (0..80).map(move |z| p(42.5 * a.cos(), 42.5 * a.sin(), 0.125 + 0.25 * f64::from(z)))
        })
        .collect();
    let (lo, hi, m, t) = (p(-50.0, -50.0, 0.0), p(50.0, 50.0, 20.0), 0.875, 0.4 / 3.0);
    let boxes = tiles(&mut all.clone(), m, lo, hi, t, FINE_BUDGET);
    let vol = |(a, b): &(Point3, Point3)| (b.x - a.x) * (b.y - a.y) * (b.z - a.z);
    for b in &boxes {
        let side = (b.1.x - b.0.x).max(b.1.y - b.0.y).max(b.1.z - b.0.z);
        assert!(side <= 500.0 * t && vol(b) / t.powi(3) <= FINE_BUDGET as f64, "fits one finer read: {b:?}");
    }
    for q in &all {
        let held = |(a, b): &(Point3, Point3)| {
            a.x <= (q.x - m).max(lo.x)
                && b.x >= (q.x + m).min(hi.x)
                && a.y <= (q.y - m).max(lo.y)
                && b.y >= (q.y + m).min(hi.y)
                && a.z <= (q.z - m).max(lo.z)
                && b.z >= (q.z + m).min(hi.z)
        };
        assert!(boxes.iter().any(held), "{q:?} and its margin in a box");
    }
    let total: f64 = boxes.iter().map(vol).sum();
    assert!(total < 0.5 * 86.75 * 86.75 * 20.0, "the boxes hug the ring: {total} in {} boxes", boxes.len());
    assert!(boxes.len() <= FINE_MAX, "{} boxes", boxes.len());
}
