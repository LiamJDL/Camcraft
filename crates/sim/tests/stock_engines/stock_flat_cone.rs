//! #3373: a flat-tip cone (a flat-tip chamfer mill) cuts with its face
//! flat and its flank on the cone. The column engine's exact cut is held
//! against a brute-force minimum of the tool's lower surface, sampled
//! along a plunge, a rising line and a helical XY arc; the field engine
//! is held against the column the way `stock_backend_parity` and
//! `field_arc_sweep` hold the pointed cone. The cone stands over the
//! stock top from every tip (the field's cone has no shank above its
//! widest radius).
//!
//! Gate map (#3373): covers camcraft_sim::stock_sim::dexel (cut_cone),
//! camcraft_sim::stock_sim::dexel_arc (the cone atom) and the field
//! engine's taper (field_solid pose_dist), end to end.

use camcraft_sim::cl::{ArcMove, Move, MoveKind};
use camcraft_sim::geo2d::Point2;
use camcraft_sim::geometry::Point3;
use camcraft_sim::stock_sim::{Backend, Cone, SimOp, Stock, FIELD_BAND};

const TOP: f64 = 5.0;
const CELL: f64 = 0.25;
const N: usize = 48;
const R: f64 = 2.5;
const CONE: Cone = Cone { cot: 2.5, flat: 1.025 };

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn feed(from: Point3, to: Point3, arc: Option<ArcMove>) -> Move {
    Move { rotary: None, kind: MoveKind::Feed, from, to, feed: Some(500.0), arc, axis: None }
}

fn block(b: Backend) -> Stock {
    Stock::block(b, 0.0, 0.0, CELL * N as f64, CELL * N as f64, TOP, CELL).expect("test block")
}

fn centres() -> impl Iterator<Item = (f64, f64)> {
    (0..N * N).map(|k| (((k % N) as f64 + 0.5) * CELL, ((k / N) as f64 + 0.5) * CELL))
}

/// The tool's lower surface over `(x, y)` with its face centre at `c`:
/// flat to the face's radius, then the cone, out to the tool's radius.
fn lower(c: Point3, x: f64, y: f64) -> Option<f64> {
    let rho = (x - c.x).hypot(y - c.y);
    (rho <= R).then(|| c.z + CONE.cot * (rho - CONE.flat).max(0.0))
}

/// Cuts `moves` on both engines, then holds every column: the column
/// engine to the sampled minimum of `at` (the face centre at t in 0..1),
/// the field engine to the column away from the reach rim. Returns how
/// many columns the face cut flat at `face_z`.
fn holds(moves: &[Move], at: impl Fn(f64) -> Point3, face_z: Option<f64>) -> usize {
    let (mut c, mut f) = (block(Backend::Column), block(Backend::Field { band: FIELD_BAND }));
    let f0 = f.clone();
    let ops = [SimOp { moves, radius: R, ball: false, cone: Some(CONE), corner: None }];
    c.simulate(&ops).expect("column program");
    f.simulate(&ops).expect("field program");
    let samples: Vec<Point3> = (0..=20_000).map(|k| at(f64::from(k) / 20_000.0)).collect();
    let (mut faced, mut cut) = (0, 0);
    for (x, y) in centres() {
        let brute = samples.iter().filter_map(|&s| lower(s, x, y)).fold(TOP, f64::min);
        let zc = c.top(x, y);
        assert!(zc <= brute + 1e-9, "({x}, {y}): column {zc} above a sampled pose {brute}");
        assert!(brute - zc <= 2e-3, "({x}, {y}): column {zc}, sampled {brute}");
        if face_z.is_some_and(|z| (zc - z).abs() <= 1e-9) {
            faced += 1;
        }
        let reach = samples.iter().map(|s| (x - s.x).hypot(y - s.y)).fold(f64::INFINITY, f64::min);
        if (reach - R).abs() < 0.5 * CELL {
            continue; // the reach rim: sampling, not the cone law
        }
        let zc = if zc >= TOP { f0.top(x, y) } else { zc };
        if zc < TOP && zc > TOP - CELL {
            continue; // a skim thinner than a cell: field sampling
        }
        let zf = f.top(x, y);
        assert!((zc - zf).abs() <= 1e-5, "({x}, {y}): column {zc} vs field {zf}");
        if zf < f0.top(x, y) {
            cut += 1;
        }
    }
    assert!(cut > 50, "only {cut} columns cut");
    faced
}

#[test]
fn a_flat_tip_plunge_cuts_its_face_flat_and_its_flank_on_the_cone() {
    let (a, b) = (p(6.0, 6.0, 6.5), p(6.0, 6.0, 3.0));
    let faced = holds(&[feed(a, b, None)], |t| p(6.0, 6.0, a.z + (b.z - a.z) * t), Some(3.0));
    // The face is 2.05 across: every column centre within 1.025 of
    // (6, 6) is cut flat at the face, 52 of them on this lattice.
    let under = centres().filter(|&(x, y)| (x - 6.0).hypot(y - 6.0) < CONE.flat).count();
    assert_eq!((faced, under), (52, 52), "the face cuts flat");
}

#[test]
fn a_flat_tip_rising_line_is_the_lowest_of_its_poses() {
    let (a, b) = (p(2.5, 3.0, 2.8), p(9.5, 8.0, 3.6));
    holds(&[feed(a, b, None)], |t| p(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t), None);
}

#[test]
fn a_flat_tip_helical_arc_is_the_lowest_of_its_poses() {
    let (o, rad, a0, sweep, z0, z1) = (Point2::new(6.0, 6.0), 3.0, 0.3, 2.0, 3.0, 3.4);
    let at = |t: f64| {
        let a = a0 + sweep * t;
        p(o.x + rad * a.cos(), o.y + rad * a.sin(), z0 + (z1 - z0) * t)
    };
    let m = feed(at(0.0), at(1.0), Some(ArcMove::xy(o, true)));
    holds(&[m], at, None);
}
