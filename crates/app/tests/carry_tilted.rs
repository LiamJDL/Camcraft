//! A setup that holds the part turned by any angle starts from what the
//! setup before it left (#5435): the machined body is read again along
//! the new tool axis, by the sim and by verify's prior plan, a part
//! seated on a held riser still only touches it, a gouge cut before the
//! turn still reads, and the verdict says the stock was turned.
//! Provenance: our own made-up plate and riser over our own commands; no
//! vendor material consulted.
//!
//! Gate map (#5435): covers app::stock_sim (carry: carry_turn, walk,
//! side_on_note; incoming_body), app::rest (prior_plan), app::setup_stock, app::fixture_carried,
//! app::posting (sim_clause), sim::stock_sim (carry_tilt).
//! Lane shape (M4.4): all tests here run in seconds.

use flecs_ecs::prelude::World;

use camcraft_app::commands::{
    AddTool, AlignPartToSetup, CreateOperation, CreateSetup, GenerateOperation, History, ImportModel, SetSetupHoldsOn, SetStock,
    TagFixture,
};
use camcraft_app::fixture_carried::carried_fixture_problems;
use camcraft_app::geo2d::Point2;
use camcraft_app::geometry::{Mesh, Point3, Triangle, cube};
use camcraft_app::model;
use camcraft_app::operation::{CARRIED_OUTSIDE_DECLARED, CARRIED_OUTSIDE_NOTED};
use camcraft_app::operation::{Height, OpParams, SrcRef};
use camcraft_app::schema::Location;
use camcraft_app::setup_align::parts_facets_in;
use camcraft_app::setup_relative::carry_point;
use camcraft_app::setup_stock::{self, StockSource};
use camcraft_app::stock::StockShape;
use camcraft_app::rest::prior_plan;
use camcraft_app::stock_sim::{Dexel, incoming_body, simulate_document};
use camcraft_app::tools::catalog;
use camcraft_app::world::new_world;

const TOOL: &str = "EM-0400-2FL";

fn face(cut_z: f64) -> OpParams {
    OpParams::Face {
        holes: Default::default(),
        tilt: None,
        blend_turns: false,
        blend_radius: None,
        stepover: 3.0,
        clearance_z: Height::fixed(cut_z + 30.0),
        cut_z: Height::fixed(cut_z),
        top_z: None,
        stepdown: None,
        feed: 1200.0,
        plunge_feed: 300.0,
        climb: true,
        picks: Default::default(),
    }
}

fn add_face(world: &World, h: &mut History, name: &str, src: SrcRef, cut: f64) {
    let op = CreateOperation::new(world, name, TOOL, src, face(cut)).expect("create");
    h.execute(world, op);
    h.execute(world, GenerateOperation::new(world, name).expect("generate"));
}

/// A 60 x 60 x 16 part on `stock`, Setup1 faced to `cut1`, and Setup2
/// holding the part turned `deg` about X.
fn document(stock: StockShape, at: Location, cut1: f64, deg: f64) -> (World, History) {
    let world = new_world();
    let mut h = History::default();
    h.execute(&world, ImportModel::from_mesh("part", cube(Point3::new(-30.0, -30.0, 0.0), Point3::new(30.0, 30.0, 16.0))));
    h.execute(&world, SetStock::new(&world, stock, at).expect("stock"));
    let tool = catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).expect("tool");
    h.execute(&world, AddTool::new(&world, TOOL, tool).expect("add tool"));
    h.execute(&world, CreateSetup::new(&world, None, None).expect("materialize Setup1"));
    add_face(&world, &mut h, "Face1", SrcRef::Stock, cut1);
    h.execute(&world, CreateSetup::new(&world, None, Some("Setup1")).expect("Setup2"));
    h.execute(&world, AlignPartToSetup::angles(&world, "Setup2", [deg, 0.0, 0.0]).expect("lean it"));
    (world, h)
}

/// The top of the part as Setup2 holds it.
fn part_top(world: &World) -> f64 {
    top_in(world, "Setup2")
}

/// The top of the part as `setup` holds it.
fn top_in(world: &World, setup: &str) -> f64 {
    let tris = parts_facets_in(world, Some(setup));
    tris.iter().flat_map(|t| [t.a.z, t.b.z, t.c.z]).fold(f64::NEG_INFINITY, f64::max)
}

fn sub(a: Point3, b: Point3) -> [f64; 3] {
    [a.x - b.x, a.y - b.y, a.z - b.z]
}

/// The column over the block's middle tops out at Setup1's faced top
/// (old Z 17) turned into Setup2 - not the block's old top, 1 / cos 30
/// above it: never below the faced top, and at most the exact read's
/// 0.0001 step (RAY_EPS) above it, as an unproven sliver stays material.
fn tops_out_at_the_faced_top(world: &World, dex: &Dexel) {
    let carried = |x: f64, y: f64, z: f64| carry_point(world, "Setup1", "Setup2", Point3::new(x, y, z)).expect("carried");
    let p = carried(0.0, 0.0, 17.0);
    let (u, v) = (sub(carried(10.0, 0.0, 17.0), p), sub(carried(0.0, 10.0, 17.0), p));
    let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    let mid = carried(0.0, 0.0, 7.5);
    let k = dex.col(Point2::new(mid.x, mid.y)).expect("a column over the block");
    let c = dex.center(k % dex.nx, k / dex.nx);
    let want = p.z - (n[0] * (c.x - p.x) + n[1] * (c.y - p.y)) / n[2];
    let top = dex.top_at(k);
    assert!(top >= want - 1e-9 && top <= want + 1e-4, "the column over the middle tops out at {top}, the faced top at {want}");
}

#[test]
fn a_tilted_setup_takes_what_the_last_left() {
    // The block Z -2..18 round the part, faced 1 off its top in Setup1.
    let block = StockShape::Box { dx: 60.0, dy: 60.0, dz: 20.0 };
    let at = Location { pos: Point3::new(0.0, 0.0, -2.0), ..Default::default() };
    let (world, mut h) = document(block, at, 17.0, 30.0);
    assert_eq!(setup_stock::carry_refusal(&world, "Setup2"), None, "a 30 degree turn carries");
    assert_eq!(setup_stock::effective(&world, "Setup2"), Some(StockSource::FromPrevious));
    // Setup2 faces the part's top, so the program enters it.
    add_face(&world, &mut h, "Face2", SrcRef::Entity("part".into()), part_top(&world));
    let body = incoming_body(&world, "Setup2").expect("the carried body");
    tops_out_at_the_faced_top(&world, &body.dex);
    // The verdict says the stock was turned and read again.
    let clause = camcraft_app::posting::sim_clause(&world);
    let line = clause.not_judged.unwrap_or_default();
    assert!(
        line.contains("'Setup1' into setup 'Setup2' is turned X 30°, Y 0°, Z 0° and read again along the new tool axis"),
        "{line} / {:?}",
        clause.problem
    );
}

#[test]
fn a_gouge_cut_before_a_tilt_still_reads_in_the_verdict() {
    // Setup1 faces 1 mm into the part. Leaned 120 degrees that face looks
    // down, where the new tool axis cannot see it: the verdict taken
    // before the turn keeps it.
    let block = StockShape::Box { dx: 60.0, dy: 60.0, dz: 20.0 };
    let at = Location { pos: Point3::new(0.0, 0.0, -2.0), ..Default::default() };
    let (world, mut h) = document(block, at, 15.0, 120.0);
    add_face(&world, &mut h, "Face2", SrcRef::Entity("part".into()), part_top(&world));
    let sim = simulate_document(&world).expect("judged");
    assert!(sim.dev.gouge_cells > 0 && (sim.dev.max_gouge - 1.0).abs() < 1e-6, "worst {}", sim.dev.max_gouge);
}

#[test]
fn the_prior_plan_reads_the_carried_stock_through_a_tilt() {
    // Verify's prior plan - what the rapid, reach and entry acquittals
    // read - crosses the tilt too: Setup2's op is judged against the
    // faced body, never the raw block.
    let block = StockShape::Box { dx: 60.0, dy: 60.0, dz: 20.0 };
    let at = Location { pos: Point3::new(0.0, 0.0, -2.0), ..Default::default() };
    let (world, mut h) = document(block, at, 17.0, 30.0);
    add_face(&world, &mut h, "Face2", SrcRef::Entity("part".into()), part_top(&world));
    let plan = prior_plan(&world, "Face2", Some("Setup2"), 3.0).expect("readable").expect("a plan across the tilt");
    tops_out_at_the_faced_top(&world, &plan.simulate().expect("the program ahead, simulated"));
}

/// A closed box, each face wound outward.
fn slab(lo: Point3, hi: Point3) -> Vec<Triangle> {
    let c = |i: usize| {
        Point3::new(
            if i & 1 == 0 { lo.x } else { hi.x },
            if i & 2 == 0 { lo.y } else { hi.y },
            if i & 4 == 0 { lo.z } else { hi.z },
        )
    };
    [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]]
        .iter()
        .flat_map(|q| [Triangle::new(c(q[0]), c(q[1]), c(q[2])), Triangle::new(c(q[0]), c(q[2]), c(q[3]))])
        .collect()
}

/// Review Focus 5: the part seated on a riser that Setup2 holds on,
/// turned 30 degrees. Its base is a face level in Setup1 and lands
/// exact, so the carried check reads contact, not penetration - on the
/// column hull, as a from-model stock is read along an axis only. The
/// same riser standing 1 into the part is a penetration.
#[test]
fn seated_riser_reads_no_penetration() {
    for (top, clash) in [(0.0, false), (1.0, true)] {
        let from_model = StockShape::FromModel { source: "part".into() };
        let (world, mut h) = document(from_model, Location::default(), 16.0, 30.0);
        let e = model::spawn(&world, "Riser");
        model::set_facets(&world, &e, slab(Point3::new(-50.0, -50.0, top - 10.0), Point3::new(50.0, 50.0, top)).into());
        model::set_rev(&world, &e, 1);
        h.execute(&world, TagFixture::new(&world, "Riser", Some("Setup1")).expect("tagged"));
        h.execute(&world, SetSetupHoldsOn::new(&world, "Setup2", Some("Setup1".into())).expect("holds on Setup1"));
        add_face(&world, &mut h, "Face2", SrcRef::Entity("part".into()), part_top(&world));
        let problems = carried_fixture_problems(&world);
        assert_eq!(!problems.is_empty(), clash, "riser top at {top}: {problems:?}");
    }
}

/// The same riser under a part the machine turns twice on one hold: Setup2
/// and Setup3 both hold on Setup1. The body Setup3 is entered with has been
/// read through two turns, and a turned read is never smaller than the stock:
/// a seat that is a wall (after a side-on turn of a from-model stock) or a
/// slope (after a tilt) in the frame before reads cells proud of itself.
/// The riser does not move against the part and cuts only remove material,
/// so it is judged where it is fitted: seated is contact in every setup, and
/// the same riser 1 into the part is refused.
#[test]
fn a_riser_seated_through_two_turns_reads_no_penetration() {
    let block = || StockShape::Box { dx: 60.0, dy: 60.0, dz: 16.0 };
    let from_model = || StockShape::FromModel { source: "part".into() };
    for (stock, first, second) in [(block(), 40.0, 70.0), (from_model(), 90.0, 30.0), (from_model(), 40.0, 70.0)] {
        for (top, clash) in [(0.0, false), (1.0, true)] {
            let (world, mut h) = document(stock.clone(), Location::default(), 16.0, first);
            let e = model::spawn(&world, "Riser");
            model::set_facets(&world, &e, slab(Point3::new(-50.0, -50.0, top - 10.0), Point3::new(50.0, 50.0, top)).into());
            model::set_rev(&world, &e, 1);
            h.execute(&world, TagFixture::new(&world, "Riser", Some("Setup1")).expect("tagged"));
            h.execute(&world, SetSetupHoldsOn::new(&world, "Setup2", Some("Setup1".into())).expect("holds on Setup1"));
            add_face(&world, &mut h, "Face2", SrcRef::Entity("part".into()), top_in(&world, "Setup2"));
            h.execute(&world, CreateSetup::new(&world, None, Some("Setup1")).expect("Setup3"));
            h.execute(&world, AlignPartToSetup::angles(&world, "Setup3", [second, 0.0, 0.0]).expect("lean it again"));
            h.execute(&world, SetSetupHoldsOn::new(&world, "Setup3", Some("Setup1".into())).expect("holds on Setup1"));
            add_face(&world, &mut h, "Face3", SrcRef::Entity("part".into()), top_in(&world, "Setup3"));
            let problems = carried_fixture_problems(&world);
            assert_eq!(!problems.is_empty(), clash, "turned {first} then {second}, riser top at {top}: {problems:?}");
            if clash {
                assert!(problems.iter().any(|p| p.contains("setup 'Setup3'")), "the buried riser is named in Setup3 too: {problems:?}");
            }
        }
    }
}

/// A wedge 60 long in X, its YZ section the triangle (-30, 40), (30, 40),
/// (30, 0): a full top and a sloped underside, so its box's corner at
/// (-30, 0) holds no material. Each face wound outward.
fn wedge() -> Vec<Triangle> {
    let p = Point3::new;
    let (a0, b0, c0) = (p(-30.0, -30.0, 40.0), p(-30.0, 30.0, 40.0), p(-30.0, 30.0, 0.0));
    let (a1, b1, c1) = (p(30.0, -30.0, 40.0), p(30.0, 30.0, 40.0), p(30.0, 30.0, 0.0));
    vec![
        Triangle::new(a0, b0, c0),
        Triangle::new(a1, c1, b1),
        Triangle::new(a0, a1, b1),
        Triangle::new(a0, b1, b0),
        Triangle::new(b0, b1, c1),
        Triangle::new(b0, c1, c0),
        Triangle::new(a0, c0, c1),
        Triangle::new(a0, c1, a1),
    ]
}

/// A from-model stock leaned off the quarter is entered with what the
/// setup before left, and that body never stands outside the stock's own
/// turned box. Here the stock is the part itself, so Setup2's declared
/// stock is the same solid turned: a face cut 4 under the leaned top must
/// read no carried stock beside it. Turned, the empty corner of the
/// wedge's box stands 20 past the wedge on one side; a clamp to that box
/// let the grid's cells (the carry reads to whole cells) through.
#[test]
fn a_leaned_mesh_stock_never_stands_beside_itself() {
    for deg in [30.0, -30.0] {
        let world = new_world();
        let mut h = History::default();
        h.execute(&world, ImportModel::from_mesh("part", Mesh::from_facets(wedge())));
        let stock = SetStock::new(&world, StockShape::FromModel { source: "part".into() }, Location::default()).expect("stock");
        h.execute(&world, stock);
        let tool = catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).expect("tool");
        h.execute(&world, AddTool::new(&world, TOOL, tool).expect("add tool"));
        h.execute(&world, CreateSetup::new(&world, None, None).expect("materialize Setup1"));
        add_face(&world, &mut h, "Face1", SrcRef::Stock, 40.0);
        h.execute(&world, CreateSetup::new(&world, None, Some("Setup1")).expect("Setup2"));
        h.execute(&world, AlignPartToSetup::angles(&world, "Setup2", [deg, 0.0, 0.0]).expect("lean it"));
        assert_eq!(setup_stock::effective(&world, "Setup2"), Some(StockSource::FromPrevious));
        add_face(&world, &mut h, "Face2", SrcRef::Entity("part".into()), part_top(&world) - 4.0);
        let path = model::find_by_name(&world, "Face2").and_then(|e| model::toolpath_of(&world, &e)).expect("Face2 generated");
        let beside: Vec<_> = path
            .path
            .notes
            .iter()
            .filter(|n| n.starts_with(CARRIED_OUTSIDE_DECLARED) || n.starts_with(CARRIED_OUTSIDE_NOTED))
            .collect();
        assert!(beside.is_empty(), "leaned {deg}: {beside:?}");
    }
}
