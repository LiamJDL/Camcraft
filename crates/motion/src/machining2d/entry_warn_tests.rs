//! Unit pins for `entry_warn::marked_dive` (#5730): the substituted axial dive is marked as a stand-in dive only
//! where it goes into solid - not into a column that this path has already cut, which no case of the issue
//! reaches - and on a start-side pass it counts among that pass's own stand-ins (#3884) instead. Hand-built
//! levels.
//!
//! Provenance: our own fixtures.

use super::super::descent::Lvl;
use super::super::descent_dive::substituted_dive;
use super::super::levels::{Cert, Motion};
use super::{ENTRY_STAND_IN_NOTE, STAND_IN_DIVE_NOTE};
use crate::cl::{MoveKind, PathBuilder};
use crate::geo2d::{Loop, Point2, Region};
use crate::geometry::Point3;
use crate::links::{Approach, Links};

/// The cutter-centre area: 0..40 x 0..30.
fn area() -> Region {
    let pts = vec![Point2::new(0.0, 0.0), Point2::new(40.0, 0.0), Point2::new(40.0, 30.0), Point2::new(0.0, 30.0)];
    match Loop::new(pts).and_then(|l| Region::new(vec![l])) {
        Ok(r) => r,
        Err(e) => panic!("region: {e:?}"),
    }
}

/// The ladder of a centre-cutting 10 mm tool: clearance Z25, hop Z15.
fn motion() -> Motion {
    let links = Links { approach: Approach { center_cutting: true, ..Approach::DEFAULT }, ..Links::PLANAR };
    Motion::new(25.0, Some(15.0), 500.0, 100.0).with_links(links, 1.0).with_arc_radius(10.0)
}

/// The notes of a substituted dive onto (10, 15) at Z-3 under the material's top at Z0. With `cut`, a cut at that
/// depth along Y15 across the whole area comes first: the column under every dive point on it is already cut.
fn dive(m: &Motion, cut: bool) -> Vec<String> {
    let r = area();
    let cen = Cert::Region(&r);
    let pass = vec![Point2::new(10.0, 15.0), Point2::new(30.0, 15.0)];
    let passes = vec![pass.clone()];
    let l = Lvl { cen: &cen, passes: &passes, pass: &pass, walk: None, mat_top: 0.0, lift_mat_top: 0.0 };
    let mut b = PathBuilder::new(Point3::new(0.0, 15.0, 15.0));
    if cut {
        b.push(MoveKind::Feed, Point3::new(0.0, 15.0, -3.0), Some(100.0));
        b.push(MoveKind::Feed, Point3::new(40.0, 15.0, -3.0), Some(500.0));
        b.push(MoveKind::Rapid, Point3::new(40.0, 15.0, 15.0), None);
    }
    let _ = substituted_dive(&mut b, &l, pass[0], -3.0, m, "the test's entry did not fit", 15.0);
    b.notes().to_vec()
}

fn dived(notes: &[String]) -> bool {
    notes.iter().any(|n| n.contains("axial dive on the floor instead") || n.contains("dived at the pass start"))
}

#[test]
fn a_dive_into_solid_is_marked_and_a_dive_into_a_cut_column_is_not() {
    let m = motion();
    let solid = dive(&m, false);
    assert!(dived(&solid) && solid.iter().any(|n| n == STAND_IN_DIVE_NOTE), "{solid:?}");
    let cut = dive(&m, true);
    assert!(dived(&cut), "it still dives: {cut:?}");
    assert!(!cut.iter().any(|n| n == STAND_IN_DIVE_NOTE), "no plunge into solid, no mark: {cut:?}");
}

#[test]
fn a_start_side_dive_counts_among_the_passs_stand_ins() {
    let mut m = motion();
    m.cleared_links = true;
    let n = dive(&m, false);
    assert!(n.iter().any(|n| n == ENTRY_STAND_IN_NOTE), "{n:?}");
    assert!(!n.iter().any(|n| n == STAND_IN_DIVE_NOTE), "named once, by the start-side warning: {n:?}");
}
