//! A setup that holds its part on another setup's hardware (`holds_on`)
//! sees that setup's fixtures, posed into its own frame by the transform
//! the part is carried through; `fixed` steel stays where it is. A
//! document that uses none of this reads its fixtures exactly as before.
//!
//! Provenance: our own fixtures over our own commands; made-up parts only.
//!
//! Gate map: covers app::fixture, app::fixture_carried, app::fixture_struck,
//! app::rotary_stack, app::posting_index_swing, app::posting_swing_standing,
//! app::mcp (fixture_tools).

use flecs_ecs::core::EntityViewGet;
use flecs_ecs::prelude::World;

use camcraft_app::commands::{AlignPartToSetup, CreateSetup, History, SetFixtureFixed, SetSetupHoldsOn, SetStock, TagFixture};
use camcraft_app::fixture;
use camcraft_app::geometry::{quat_from_axis_angle, Point3, Triangle};
use camcraft_app::model;
use camcraft_app::schema::{Location, SetupDef};
use camcraft_app::setup_relative;
use camcraft_app::stock::StockShape;
use camcraft_app::world::new_world;

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn corner(lo: Point3, hi: Point3, i: usize) -> Point3 {
    p(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z })
}

fn cube(lo: Point3, hi: Point3) -> Vec<Triangle> {
    let c = |i| corner(lo, hi, i);
    let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    quads
        .iter()
        .flat_map(|q| [Triangle::new(c(q[0]), c(q[1]), c(q[2])), Triangle::new(c(q[0]), c(q[2]), c(q[3]))])
        .collect()
}

fn plant(world: &World, h: &mut History, name: &str, lo: Point3, hi: Point3) {
    let e = model::spawn(world, name);
    model::set_facets(world, &e, cube(lo, hi).into());
    model::set_rev(world, &e, 1);
    h.execute(world, TagFixture::new(world, name, Some("A")).expect("tagged"));
}

const PLATE: (Point3, Point3) = (Point3 { x: -50.0, y: -50.0, z: -10.0 }, Point3 { x: 50.0, y: 50.0, z: 0.0 });
const POST: (Point3, Point3) = (Point3 { x: 40.0, y: -5.0, z: 0.0 }, Point3 { x: 50.0, y: 5.0, z: 30.0 });
const STOP: (Point3, Point3) = (Point3 { x: -60.0, y: -60.0, z: -10.0 }, Point3 { x: -55.0, y: -55.0, z: -5.0 });

/// A 60 x 60 x 20 box. Setup A holds it on a plate and a post, beside a
/// stop fixed to the machine; setup B is the part turned 90 degrees about
/// X and moved 5 in Y - the same clamping, turned by the machine.
fn doc(hold: bool) -> (World, History) {
    let world = new_world();
    let mut h = History::default();
    let stock = SetStock::new(&world, StockShape::Box { dx: 60.0, dy: 60.0, dz: 20.0 }, Default::default());
    h.execute(&world, stock.expect("box stock"));
    h.execute(&world, CreateSetup::new(&world, Some("A"), None).expect("A"));
    h.execute(&world, CreateSetup::new(&world, Some("B"), None).expect("B"));
    plant(&world, &mut h, "Plate", PLATE.0, PLATE.1);
    plant(&world, &mut h, "Post", POST.0, POST.1);
    plant(&world, &mut h, "Stop", STOP.0, STOP.1);
    h.execute(&world, SetFixtureFixed::new(&world, "Stop", true).expect("fixed"));
    let turn = Location { pos: p(0.0, 5.0, 0.0), rot: quat_from_axis_angle(0, std::f64::consts::FRAC_PI_2) };
    h.execute(&world, AlignPartToSetup::new(&world, "B", Some(turn)).expect("turned"));
    if hold {
        h.execute(&world, SetSetupHoldsOn::new(&world, "B", Some("A".into())).expect("holds on A"));
    }
    (world, h)
}

/// The box of a box carried from setup `from` into `to`, corner by corner.
fn carried(world: &World, from: &str, to: &str, (lo, hi): (Point3, Point3)) -> (Point3, Point3) {
    let pts: Vec<Point3> =
        (0..8).map(|i| setup_relative::carry_point(world, from, to, corner(lo, hi, i)).expect("carried")).collect();
    let f = |pick: fn(f64, f64) -> f64, s: f64| {
        let mut out = p(s, s, s);
        for q in &pts {
            out = p(pick(out.x, q.x), pick(out.y, q.y), pick(out.z, q.z));
        }
        out
    };
    (f(f64::min, f64::MAX), f(f64::max, f64::MIN))
}

fn near(a: Point3, b: Point3) -> bool {
    (a.x - b.x).abs() < 1e-9 && (a.y - b.y).abs() < 1e-9 && (a.z - b.z).abs() < 1e-9
}

fn box_of(world: &World, setup: &str, name: &str) -> Option<(Point3, Point3)> {
    fixture::named_boxes_for(world, Some(setup)).into_iter().find(|(n, _)| n == name).map(|(_, b)| (b.min, b.max))
}

#[test]
fn held_fixtures_turn_with_the_part() {
    let (world, _h) = doc(true);
    for (name, b) in [("Plate", PLATE), ("Post", POST)] {
        let want = carried(&world, "A", "B", b);
        let got = box_of(&world, "B", name).unwrap_or_else(|| panic!("{name} is in B's hold"));
        assert!(near(got.0, want.0) && near(got.1, want.1), "{name}: got {got:?}, want {want:?}");
    }
    // The turn is real: the post stood in Z in A, it lies along Y in B.
    let post = box_of(&world, "B", "Post").expect("post");
    assert!((post.1.y - post.0.y - 30.0).abs() < 1e-9, "{post:?}");
}

#[test]
fn fixed_fixture_stays_put() {
    let (world, _h) = doc(true);
    let stop = box_of(&world, "B", "Stop").expect("the fixed stop is in B's hold");
    assert!(near(stop.0, STOP.0) && near(stop.1, STOP.1), "{stop:?}");
}

#[test]
fn meshes_are_posed_vertex_by_vertex() {
    let (world, _h) = doc(true);
    let e = model::find_by_name(&world, "Post").expect("post");
    let own = model::world_facets(&world, &e).expect("facets");
    let held = fixture::world_facets_in(&world, &e, Some("B")).expect("posed facets");
    assert_eq!(own.len(), held.len());
    for (t, u) in own.iter().zip(&held) {
        for (a, b) in [(t.a, u.a), (t.b, u.b), (t.c, u.c)] {
            let want = setup_relative::carry_point(&world, "A", "B", a).expect("carried");
            assert!(near(b, want), "{b:?} != {want:?}");
        }
    }
    let meshed = fixture::meshes_for(&world, Some("B"));
    let post = meshed.iter().find(|m| m.name == "Post").expect("the post's mesh is in B");
    let want = carried(&world, "A", "B", POST);
    assert!(near(post.aabb.min, want.0) && near(post.aabb.max, want.1), "{:?}", post.aabb);
}

#[test]
fn a_document_without_holds_reads_as_before() {
    let (world, _h) = doc(false);
    assert!(fixture::named_boxes_for(&world, Some("B")).iter().all(|(n, _)| !["Plate", "Post", "Stop"].contains(&n.as_str())));
    for (name, b) in [("Plate", PLATE), ("Post", POST), ("Stop", STOP)] {
        assert!(box_of(&world, "A", name).is_some_and(|g| near(g.0, b.0) && near(g.1, b.1)), "{name}");
    }
    // Holding B on A changes nothing in A.
    let (held, _h) = doc(true);
    assert_eq!(fixture::named_boxes_for(&held, Some("A")).len(), fixture::named_boxes_for(&world, Some("A")).len());
    for (name, b) in [("Plate", PLATE), ("Post", POST), ("Stop", STOP)] {
        assert!(box_of(&held, "A", name).is_some_and(|g| near(g.0, b.0) && near(g.1, b.1)), "{name}");
    }
}

#[test]
fn unreadable_when_the_turn_cannot_be_read() {
    let (world, _h) = doc(true);
    // A hand-corrupted alignment: no rigid turn reads from it.
    let b = model::find_by_name(&world, "B").expect("B").entity_view(&world);
    let mut def = b.try_get::<&SetupDef>(|d| d.clone()).expect("setup");
    def.part_alignment = Some(Location { pos: p(0.0, 0.0, 0.0), rot: [0.0; 4] });
    b.set(def);
    let lost = fixture::unreadable_for(&world, Some("B"));
    assert!(lost.contains(&"Plate".to_string()) && lost.contains(&"Post".to_string()), "{lost:?}");
    assert!(!lost.contains(&"Stop".to_string()), "fixed steel does not turn: {lost:?}");
    assert!(box_of(&world, "B", "Post").is_none());
}

#[test]
fn the_fixtures_page_keeps_listing_the_setups_own() {
    let (world, _h) = doc(true);
    // B owns no steel: its page, hiding and library list stay empty...
    assert!(fixture::tagged(&world, Some("B")).is_empty());
    // ...while every check of B walks the hold it stands in.
    let names: Vec<String> = fixture::hold(&world, Some("B")).into_iter().map(|(n, _)| n).collect();
    assert_eq!(names, ["Plate", "Post", "Stop"]);
    assert_eq!(fixture::hold(&world, Some("A")).len(), fixture::tagged(&world, Some("A")).len());
}

#[test]
fn the_setup_sheet_lists_the_hold_as_fitted_once() {
    let (world, _h) = doc(true);
    let sheet = camcraft_app::setup_sheet::render(&world, Some("B")).expect("B's sheet");
    let plate = sheet.lines().find(|l| l.trim_start().starts_with("Plate")).unwrap_or_else(|| panic!("no plate:\n{sheet}"));
    assert!(plate.contains("(fitted in setup A)"), "{plate}");
    let own = camcraft_app::setup_sheet::render(&world, Some("A")).expect("A's sheet");
    assert!(own.contains("Plate") && !own.contains("fitted in setup"), "{own}");
}

/// A chain of holds, C on B on A: a clamp fitted in B, the middle link,
/// stands in C too, turned from B into C, beside the root's plate.
#[test]
fn a_middle_links_steel_stands_in_the_setups_after_it() {
    let (world, mut h) = doc(true);
    h.execute(&world, CreateSetup::new(&world, Some("C"), None).expect("C"));
    let turn = Location { pos: p(0.0, 0.0, 7.0), rot: quat_from_axis_angle(1, std::f64::consts::FRAC_PI_2) };
    h.execute(&world, AlignPartToSetup::new(&world, "C", Some(turn)).expect("turned"));
    h.execute(&world, SetSetupHoldsOn::new(&world, "C", Some("B".into())).expect("holds on B"));
    let clamp = (p(0.0, 0.0, 20.0), p(10.0, 4.0, 26.0));
    let e = model::spawn(&world, "Clamp");
    model::set_facets(&world, &e, cube(clamp.0, clamp.1).into());
    model::set_rev(&world, &e, 1);
    h.execute(&world, TagFixture::new(&world, "Clamp", Some("B")).expect("tagged in B"));
    let want = carried(&world, "B", "C", clamp);
    let got = box_of(&world, "C", "Clamp").expect("B's clamp is in C's hold");
    assert!(near(got.0, want.0) && near(got.1, want.1), "got {got:?}, want {want:?}");
    let plate = box_of(&world, "C", "Plate").expect("A's plate is in C's hold");
    let want = carried(&world, "A", "C", PLATE);
    assert!(near(plate.0, want.0) && near(plate.1, want.1), "plate: got {plate:?}, want {want:?}");
}
