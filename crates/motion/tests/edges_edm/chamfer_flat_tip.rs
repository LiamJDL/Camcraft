//! #3373 motion pins for a flat-tip chamfer mill on the 2D Chamfer.
//!
//! A flat-tip chamfer mill has a face of radius `tip_radius` where a
//! pointed one has its virtual sharp. Its flank is the same cone, so the
//! ride that puts the flank on the chamfer face is the sharp ride lifted
//! by the flat's cone height, `tip_radius * tan(angle_deg)`: the moves
//! carry the face. The cone band must start on the flank, and an open
//! run is refused, because its end caps ride the wall at zero offset,
//! where the face would cut under the chamfer.
//!
//! Gate map (#3373): covers motion::machining2d::chamfer and
//! motion::machining2d::chamfer_open.

use camcraft_motion::cl::{MoveKind, Toolpath};
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::machining2d::{ChamferParams, GenError, chamfer, chamfer_open_runs};

/// The face radius of a D2.05 flat tip.
const R0: f64 = 1.025;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    Region::new(vec![
        Loop::new(vec![
            Point2::new(x0, y0),
            Point2::new(x1, y0),
            Point2::new(x1, y1),
            Point2::new(x0, y1),
        ])
        .expect("loop"),
    ])
    .expect("region")
}

fn params(minimum_cone_radius: f64, tip_radius: f64, top_z: f64) -> ChamferParams {
    ChamferParams {
        width: 1.0,
        angle_deg: 45.0,
        minimum_cone_radius,
        tip_radius,
        clearance_z: 25.0,
        retract_z: Some(15.0),
        top_z,
        feed: 500.0,
        plunge_feed: 100.0,
        climb: true,
        inside: false,
    }
}

fn refusal<T>(result: Result<T, GenError>) -> String {
    match result {
        Ok(_) => panic!("a flat tip outside its law should be refused"),
        Err(error) => error.to_string(),
    }
}

fn gap(a: camcraft_motion::geometry::Point3, b: camcraft_motion::geometry::Point3) -> f64 {
    (a - b).dot(a - b).sqrt()
}

/// The same path to 1e-9: kinds, feeds, ends and arc centres.
fn same_path(a: &Toolpath, b: &Toolpath) {
    assert_eq!(a.moves.len(), b.moves.len(), "move count");
    for (k, (x, y)) in a.moves.iter().zip(&b.moves).enumerate() {
        assert_eq!((x.kind, x.feed), (y.kind, y.feed), "move {k}");
        assert!(gap(x.from, y.from) < 1e-9 && gap(x.to, y.to) < 1e-9, "move {k}: {x:?} vs {y:?}");
        match (x.arc, y.arc) {
            (None, None) => {}
            (Some(p), Some(q)) => {
                assert_eq!((p.ccw, p.plane), (q.ccw, q.plane), "move {k} arc");
                assert!((p.center.x - q.center.x).hypot(p.center.y - q.center.y) < 1e-9, "move {k} arc centre");
            }
            _ => panic!("move {k}: one is an arc, the other is not"),
        }
    }
}

#[test]
fn a_flat_tip_rides_the_sharp_path_lifted_by_its_cone_and_keeps_the_break() {
    let tan = 45f64.to_radians().tan();
    let region = rect(0.0, 0.0, 60.0, 40.0);
    let flat = chamfer(&region, &params(1.5, R0, 10.0)).expect("flat tip");
    let lifted = chamfer(&region, &params(1.5, 0.0, 10.0 + R0 * tan)).expect("sharp, lifted");
    same_path(&flat, &lifted);
    assert!(flat.moves.iter().any(|m| m.arc.is_some()), "the outside offset rounds the corners");
    let feeds: Vec<_> = flat.moves.iter().filter(|m| m.kind == MoveKind::Feed).collect();
    assert!(!feeds.is_empty());
    assert!(
        feeds.iter().all(|m| (m.to.z - 8.525).abs() < 1e-12),
        "the face rides (1.5 + 1 - 1.025) x tan 45 = 1.475 under the top: {feeds:?}"
    );
    // The break is the chamfer, not the tool: it is the unlifted sharp ride's.
    let sharp = chamfer(&region, &params(1.5, 0.0, 10.0)).expect("sharp");
    assert_eq!(flat.breaks, sharp.breaks);
    let b = flat.breaks.first().expect("authored edge break");
    assert!((b.depth - tan).abs() < 1e-12 && b.edge.iter().all(|q| q.z == 10.0));
}

#[test]
fn a_band_that_starts_at_the_face_edge_rides_one_width_under_the_top() {
    let path = chamfer(&rect(0.0, 0.0, 30.0, 30.0), &params(R0, R0, 10.0)).expect("band at the face edge");
    let feeds: Vec<_> = path.moves.iter().filter(|m| m.kind == MoveKind::Feed).collect();
    assert!(!feeds.is_empty());
    assert!(feeds.iter().all(|m| (m.to.z - 9.0).abs() < 1e-12), "{feeds:?}");
}

#[test]
fn a_flat_tip_is_refused_outside_its_law_by_name() {
    let region = rect(0.0, 0.0, 30.0, 30.0);
    let why = refusal(chamfer(&region, &params(1.0, R0, 10.0)));
    assert!(why.contains("inside the flat tip's radius"), "{why}");
    let why = refusal(chamfer(&region, &params(0.0, R0, 10.0)));
    assert!(why.contains("inside the flat tip's radius"), "{why}");
    for (value, word) in [(-0.1, "non-negative"), (f64::NAN, "finite"), (f64::INFINITY, "finite")] {
        let why = refusal(chamfer(&region, &params(1.5, value, 10.0)));
        assert!(why.contains("flat tip radius") && why.contains(word), "{why}");
    }
    let run = vec![Point2::new(-20.0, 20.0), Point2::new(20.0, 20.0)];
    let why = refusal(chamfer_open_runs(std::slice::from_ref(&run), &params(1.5, R0, 10.0), &|_| {
        Ok(Some(rect(-20.0, -20.0, 20.0, 20.0)))
    }));
    assert!(why.contains("closed loops only"), "{why}");
}
