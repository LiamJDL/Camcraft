//! #5776: a chamfer mill in the hole cycles. It spots: on Auto its
//! cycle is Spot and its depth the dimple, a stated Spot depth is
//! taken, and every other cycle is refused by name at the hole, before
//! any other door speaks. A drill's Auto law is unchanged.
//!
//! Provenance: our own fixtures; spotting practice of machining
//! handbooks. No vendor material.

use super::tests::drill_tool;
use super::*;
use crate::cl::{CycleKind, MoveKind};
use crate::geo2d::Point2;
use crate::geometry::Point3;
use crate::tools::{Tool, ToolKind};

/// A sharp 90 degree chamfer mill, 6 mm across.
fn head() -> Tool {
    Tool { kind: ToolKind::Taper, tip_angle: 90.0, ..drill_tool(6.0) }
}

fn through_hole() -> Hole {
    Hole { xy: Point2::new(4.0, -2.0), radius: 3.0, entry_z: 8.0, floor_z: 0.0, through: true, stepped: false }
}

fn params<'a>(tool: &'a Tool, holes: &'a [Hole], cycle: CycleChoice, bottom_z: Option<f64>) -> CycleParams<'a> {
    CycleParams {
        material_top: &[],
        through_clear: THROUGH_CLEAR,
        break_through_from: BreakThroughFrom::FullDiameter,
        clearance_z: 15.0,
        r_z: 10.0,
        hop_z: None,
        bottom_z,
        cycle,
        peck: 0.0,
        dwell: 0.0,
        feed: 500.0,
        plunge_feed: 100.0,
        tool,
        holes,
    }
}

#[test]
fn the_auto_law_gives_a_chamfer_mill_the_spot_cycle_at_any_depth() {
    for depth in [0.5, 6.0, 60.0] {
        assert_eq!(auto_kind(ToolKind::Taper, depth, 6.0), CycleKind::Spot, "depth {depth}");
    }
    // A drill at the same depths is the depth's own cycle, as before.
    assert_eq!(auto_kind(ToolKind::Drill, 0.5, 6.0), CycleKind::Drill);
    assert_eq!(auto_kind(ToolKind::Drill, 60.0, 6.0), CycleKind::Deep);
}

#[test]
fn auto_becomes_the_spot_choice_for_a_chamfer_mill_only() {
    let (head, drill) = (head(), drill_tool(6.0));
    assert_eq!(chamfer_mill_choice(&head, CycleChoice::Auto), CycleChoice::Spot);
    assert_eq!(chamfer_mill_choice(&head, CycleChoice::Peck), CycleChoice::Peck, "a stated choice passes, to be refused by name");
    assert_eq!(chamfer_mill_choice(&drill, CycleChoice::Auto), CycleChoice::Auto, "a drill's Auto stays Auto");
}

#[test]
fn a_chamfer_mill_on_auto_spots_the_dimple_and_not_the_through_floor() {
    let (head, holes) = (head(), [through_hole()]);
    let t = drill(&params(&head, &holes, CycleChoice::Auto, None)).expect("a chamfer mill spots");
    assert_eq!(t.cycles.len(), 1);
    let c = &t.cycles[0];
    assert_eq!(c.kind, CycleKind::Spot);
    assert_eq!(c.bottom_z, 8.0 - SPOT_DEPTH, "the dimple hangs off the mouth; the hole's floor is 8 below");
}

#[test]
fn a_stated_spot_depth_is_taken() {
    let (head, holes) = (head(), [through_hole()]);
    let t = drill(&params(&head, &holes, CycleChoice::Spot, Some(5.5))).expect("a chamfer mill spots");
    assert_eq!((t.cycles[0].kind, t.cycles[0].bottom_z), (CycleKind::Spot, 5.5));
}

#[test]
fn every_other_cycle_is_refused_by_name_at_the_hole() {
    let (head, holes) = (head(), [through_hole()]);
    let choices = [
        (CycleChoice::Drill, "Drill"),
        (CycleChoice::Peck, "Peck"),
        (CycleChoice::Deep, "Deep"),
        (CycleChoice::Tap, "Tap"),
        (CycleChoice::FloatingTap, "FloatingTap"),
        (CycleChoice::Bore, "Bore"),
        (CycleChoice::BackBore, "BackBore"),
        (CycleChoice::Ream, "Ream"),
    ];
    for (choice, word) in choices {
        let err = drill(&params(&head, &holes, choice, None)).expect_err("refused").to_string();
        assert!(err.contains("a chamfer mill spots a hole and runs no other hole cycle"), "{word}: {err}");
        assert!(err.contains(&format!("the {word} cycle at (4, -2)")), "{word}: {err}");
    }
}

#[test]
fn a_drill_on_the_same_hole_is_untouched() {
    let (tool, holes) = (drill_tool(6.0), [through_hole()]);
    let auto = drill(&params(&tool, &holes, CycleChoice::Auto, None)).expect("a drill drills");
    assert_eq!(auto.cycles[0].kind, CycleKind::Peck, "8 deep and its point and run past the floor: over one diameter");
    let spot = drill(&params(&tool, &holes, CycleChoice::Spot, None)).expect("a drill spots when told to");
    assert_eq!((spot.cycles[0].kind, spot.cycles[0].bottom_z), (CycleKind::Spot, 8.0 - SPOT_DEPTH));
}

/// The radial kernel (live tooling) reads the same choice: on Auto the
/// chamfer mill spots the dimple from the hole's mouth, and a stated
/// drilling cycle is refused by name at the hole.
#[test]
fn the_radial_kernel_spots_and_refuses_the_same_way() {
    let head = head();
    let holes =
        [CrossHole { origin: Point3::new(15.0, 0.0, 10.0), dir: Point3::new(-1.0, 0.0, 0.0), radius: 3.0, entry_d: 0.0, floor_d: -8.0, through: false }];
    let radial = |cycle| CrossParams {
        clearance_d: 2.0,
        r_d: 1.0,
        hop_d: None,
        bottom_d: None,
        cycle,
        peck: 0.0,
        dwell: 0.0,
        feed: 500.0,
        plunge_feed: 100.0,
        stock_r: 15.0,
        stock_z_max: None,
        tool: &head,
        holes: &holes,
        through_clear: THROUGH_CLEAR,
        break_through_from: BreakThroughFrom::default(),
    };
    let t = cross_drill(&radial(CycleChoice::Auto)).expect("a chamfer mill spots radially");
    let plunges: Vec<_> = t.moves.iter().filter(|m| m.kind == MoveKind::Plunge).collect();
    assert_eq!(plunges.len(), 1, "one plunge to the dimple, where a drill 8 deep pecks");
    assert!((plunges[0].to.x - (15.0 - SPOT_DEPTH)).abs() < 1e-9, "the dimple hangs off the mouth: x {}", plunges[0].to.x);
    for (choice, word) in [(CycleChoice::Drill, "Drill"), (CycleChoice::Peck, "Peck"), (CycleChoice::Deep, "Deep")] {
        let err = cross_drill(&radial(choice)).expect_err("refused").to_string();
        assert!(err.contains("a chamfer mill spots a hole and runs no other hole cycle"), "{word}: {err}");
        assert!(err.contains(&format!("the {word} cycle at (15, 0)")), "{word}: {err}");
    }
}
