//! #5776: one chamfer mill spots a hole and chamfers its rim. A sharp
//! chamfer mill belongs to the hole cycles' tool family and runs the
//! Spot cycle: on Auto it spots, a stated Spot depth is taken, and
//! every other cycle is refused by name at the hole. The same tool then
//! cuts a 2D Chamfer, so a head that spots and chamfers is one tool
//! with one number. Before, a Drill refused the chamfer mill, a 2D
//! Chamfer the drill, and two tools could not share a number.
//!
//! Gate map (#5776): covers camcraft_app::operation (generate, tool_law,
//! tool_gate), camcraft_motion::drilling (cycle, cross, hole),
//! camcraft_app::stock_sim.
//!
//! Provenance: our own fixtures (common::solid_part); spotting and
//! chamfering practice of machining handbooks. No vendor material.
//!
//! A submodule of the `drill_prior` suite (#3187).

use crate::common::solid_part::{circle, plate, rect};
use flecs_ecs::prelude::World;

use camcraft_app::cl::{CycleKind, MoveKind, Toolpath};
use camcraft_app::commands::{AddTool, CreateOperation, GenerateOperation, History, ImportModel, SetStock};
use camcraft_app::drilling::{CycleChoice, Hole, SPOT_DEPTH};
use camcraft_app::geo2d::Point2;
use camcraft_app::geometry::Mesh;
use camcraft_app::model;
use camcraft_app::operation::{self, Height, HeightReference, OpParams, OpStatus, OpType, SrcRef};
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;

/// The catalog's 6 mm 90 degree chamfer mill.
const HEAD: &str = "CM-0600-90";

/// A 40 x 40 plate, z 0..10, with a 6 mm through hole at the origin, in
/// a stock of the same size. The chamfer mill is the only tool.
fn world() -> (World, History) {
    let mut f = Vec::new();
    plate(&rect(-20.0, -20.0, 20.0, 20.0), Some((&circle((0.0, 0.0), 3.0, 48), 0.0)), 0.0, 10.0, &mut f);
    let world = camcraft_app::world::new_world();
    let mut h = History::default();
    h.execute(&world, ImportModel::from_mesh("plate", Mesh::from_facets(f)));
    h.execute(
        &world,
        SetStock::new(&world, StockShape::Box { dx: 40.0, dy: 40.0, dz: 10.0 }, Default::default()).expect("stock"),
    );
    let head = catalog().into_iter().find(|(n, _)| *n == HEAD).map(|(_, t)| t).expect("the catalog has the chamfer mill");
    h.execute(&world, AddTool::new(&world, HEAD, head).expect("tool"));
    (world, h)
}

fn spot(cycle: CycleChoice, bottom_z: Option<Height>) -> OpParams {
    OpParams::Drill {
        break_through: None,
        break_through_from: Default::default(),
        clearance_z: Height::fixed(30.0),
        retract_z: None,
        top_z: Height::fixed(12.0),
        bottom_z,
        cycle,
        peck: 0.0,
        dwell: 0.0,
        feed: 200.0,
        plunge_feed: 100.0,
        holes: vec![Hole { xy: Point2::new(0.0, 0.0), radius: 3.0, entry_z: 10.0, floor_z: 0.0, through: true, stepped: false }],
        cross: Vec::new(),
        picks: Default::default(),
    }
}

fn chamfer(width: f64) -> OpParams {
    let base = OpParams::Face {
        holes: Default::default(),
        tilt: None,
        stepover: 3.0,
        clearance_z: Height::of(HeightReference::TopOfStock, 25.0),
        cut_z: Height::of(HeightReference::TopOfStock, 0.0),
        top_z: None,
        stepdown: None,
        feed: 1200.0,
        plunge_feed: 300.0,
        climb: true,
        blend_turns: false,
        blend_radius: None,
        picks: Default::default(),
    };
    let mut p = operation::retype_params(&base, OpType::Chamfer2D.ordinal());
    if let OpParams::Chamfer2D { width: w, .. } = &mut p {
        *w = width;
    }
    p
}

fn generate(world: &World, h: &mut History, name: &str, p: OpParams) -> Result<Toolpath, String> {
    h.execute(world, CreateOperation::new(world, name, HEAD, SrcRef::Entity("plate".into()), p).map_err(|e| e.to_string())?);
    h.execute(world, GenerateOperation::new(world, name).map_err(|e| e.to_string())?);
    let e = model::find_by_name(world, name).expect("op");
    assert_eq!(operation::status_of(world, &e), OpStatus::Ok, "{name}: generated and verified");
    Ok(model::toolpath_of(world, &e).expect("cached path").path)
}

#[test]
fn a_chamfer_mill_spots_on_auto_and_simulates() {
    let (world, mut h) = world();
    let t = generate(&world, &mut h, "SPOT", spot(CycleChoice::Auto, None)).expect("a chamfer mill spots");
    assert_eq!(t.cycles.len(), 1);
    let c = t.cycles[0];
    assert_eq!(c.kind, CycleKind::Spot, "Auto with a chamfer mill is the Spot cycle");
    assert_eq!(c.bottom_z, 10.0 - SPOT_DEPTH, "the dimple, not the through hole's floor");
    let g = &t.moves[c.first_move..];
    assert_eq!((g[0].kind, g[0].feed), (MoveKind::Plunge, Some(100.0)), "one plunge to the dimple");
    assert_eq!(g[1].kind, MoveKind::Rapid, "and out");
    camcraft_app::stock_sim::simulate_document(&world).expect("the spot simulates");
}

#[test]
fn a_stated_spot_depth_is_the_cones_tip() {
    let (world, mut h) = world();
    let t = generate(&world, &mut h, "SPOT", spot(CycleChoice::Spot, Some(Height::fixed(7.5)))).expect("a chamfer mill spots");
    assert_eq!((t.cycles[0].kind, t.cycles[0].bottom_z), (CycleKind::Spot, 7.5));
}

#[test]
fn the_head_that_spots_also_chamfers_as_one_tool() {
    let (world, mut h) = world();
    generate(&world, &mut h, "SPOT", spot(CycleChoice::Auto, None)).expect("it spots");
    let rim = generate(&world, &mut h, "RIM", chamfer(0.5)).expect("and it chamfers");
    assert!(rim.moves.iter().any(|m| m.kind == MoveKind::Feed), "the chamfer cuts");
    let tools: Vec<String> = model::named_entities(&world).into_iter().filter(|(_, e)| model::is_tool(&world, e)).map(|(n, _)| n).collect();
    assert_eq!(tools, vec![String::from(HEAD)], "one tool in the document");
    for name in ["SPOT", "RIM"] {
        let e = model::find_by_name(&world, name).expect("op");
        assert_eq!(model::operation_of(&world, &e).expect("operation").tool, HEAD, "{name} mounts it");
    }
    camcraft_app::stock_sim::simulate_document(&world).expect("the two operations simulate as one program");
}

#[test]
fn every_other_cycle_is_refused_by_name_at_the_hole() {
    let choices = [
        (CycleChoice::Drill, "Drill"),
        (CycleChoice::Peck, "Peck"),
        (CycleChoice::Deep, "Deep"),
        (CycleChoice::Tap, "Tap"),
        (CycleChoice::Bore, "Bore"),
        (CycleChoice::Ream, "Ream"),
    ];
    for (cycle, word) in choices {
        let (world, mut h) = world();
        let err = generate(&world, &mut h, "OP", spot(cycle, None)).expect_err("refused");
        assert!(err.contains("a chamfer mill spots a hole and runs no other hole cycle"), "{word}: {err}");
        assert!(err.contains(&format!("the {word} cycle at (0, 0)")), "{word}: {err}");
    }
}
