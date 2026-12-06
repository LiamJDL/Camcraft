//! #5777: on an A B trunnion whose post indexes each section at its first
//! motion (the Haas post: G53 G0 Z to the safe Z, then A and B, then X/Y
//! at that height, then Z down at the first point), the first-traverse
//! law reads that descent, not a traverse at the clearance plane from an
//! unknown X/Y. A plate that stands beside a turned face, over the
//! clearance plane, holds nothing and the program posts in that order; a
//! bar over the first point still holds the post; a user's own post that
//! declares the same order is not taken at its word here, and changing to
//! it moves the operation's stamp.
//!
//! Provenance: our own tests over a made-up A B trunnion (round numbers,
//! no real machine's data) and a made-up block, riser, plate and bar.
//!
//! Gate map: covers app::operation (first_traverse, first_traverse_posed,
//! generate, job, stamp), app::posting.

use std::collections::BTreeMap;

use camcraft_app::commands::{
    AddTool, AlignPartToSetup, CreateOperation, CreateSetup, GenerateOperation, History, ImportModel, LoadMachine,
    SelectPost, SetPostScriptOptions, SetSetupHoldsOn, SetSetupWorkOffset, SetStock, SetWcsOrigin, TagFixture,
};
use camcraft_app::fixture::named_boxes_for;
use camcraft_app::geometry::{Mesh, Point3, Triangle, quat_rotate_point};
use camcraft_app::machine::parse_mch;
use camcraft_app::operation::{Height, OpParams, OpStatus, SrcRef};
use camcraft_app::post::options::OptionValue;
use camcraft_app::schema::{Location, PostRef, PostScriptOptions};
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::verify::Warning;
use camcraft_app::{model, posting, setup_align};
use flecs_ecs::prelude::World;

/// A made-up trunnion: A about X carrying B about Z, safe Z at the top.
const MILL: &str = r#"{
  "general": { "model": "EXAMPLE TRUNNION MILL", "vendor": "test", "kind": "mill" },
  "kinematics": { "default": {
    "units": { "length": "mm", "angle": "degrees" },
    "parts": [
      { "id": "base", "name": "table", "type": "table", "parts": [
        { "id": "col", "name": "Z", "type": "linear", "travel": { "min": -500.0, "max": 500.0 }, "safe_retract": 0.0, "parts": [
          { "id": "sld", "name": "X", "type": "linear", "travel": { "min": -600.0, "max": 600.0 }, "parts": [
            { "id": "ram", "name": "Y", "type": "linear", "travel": { "min": -300.0, "max": 300.0 } }
          ] }
        ] },
        { "id": "cradle", "name": "A", "type": "rotary", "axis": [1.0, 0.0, 0.0],
          "travel": { "min": -120.0, "max": 120.0 }, "nose_to_axis": 400.0, "axis_to_table": 300.0, "parts": [
          { "id": "platter", "name": "B", "type": "rotary", "axis": [0.0, 0.0, 1.0] }
        ] },
        { "id": "head", "name": "head", "type": "head",
          "spindle": { "max_speed": 15000.0 },
          "tool_station": { "max_tool_length": 300.0 } }
      ] }
    ] } },
  "controller": { "post": "Haas" }
}"#;

/// The block (the part), the riser under it and the plate under that,
/// in the modelled frame; the A B pivot is the block's base centre.
const BLOCK: ([f64; 3], [f64; 3]) = ([-30.0, -20.0, 0.0], [30.0, 20.0, 80.0]);
const RISER: ([f64; 3], [f64; 3]) = ([-20.0, -15.0, -60.0], [20.0, 15.0, 0.0]);
const PLATE: ([f64; 3], [f64; 3]) = ([-165.0, -125.0, -83.5], [165.0, 125.0, -60.0]);

fn ok<T, E: std::fmt::Debug>(r: Result<T, E>, what: &str) -> T {
    r.unwrap_or_else(|e| panic!("{what}: {e:?}"))
}

/// An axis-aligned box's facets, wound outward.
fn block((lo, hi): ([f64; 3], [f64; 3])) -> Vec<Triangle> {
    let p = |i: usize, j: usize, k: usize| Point3::new([lo[0], hi[0]][i], [lo[1], hi[1]][j], [lo[2], hi[2]][k]);
    let quad = |a: Point3, b: Point3, c: Point3, d: Point3| [Triangle::new(a, b, c), Triangle::new(a, c, d)];
    [
        quad(p(0, 0, 0), p(0, 1, 0), p(1, 1, 0), p(1, 0, 0)),
        quad(p(0, 0, 1), p(1, 0, 1), p(1, 1, 1), p(0, 1, 1)),
        quad(p(0, 0, 0), p(1, 0, 0), p(1, 0, 1), p(0, 0, 1)),
        quad(p(0, 1, 0), p(0, 1, 1), p(1, 1, 1), p(1, 1, 0)),
        quad(p(0, 0, 0), p(0, 0, 1), p(0, 1, 1), p(0, 1, 0)),
        quad(p(1, 0, 0), p(1, 1, 0), p(1, 1, 1), p(1, 0, 1)),
    ]
    .concat()
}

/// The box that holds `pts`.
fn bounds(pts: impl IntoIterator<Item = Point3>) -> ([f64; 3], [f64; 3]) {
    pts.into_iter().fold(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]), |(lo, hi), p| {
        ([lo[0].min(p.x), lo[1].min(p.y), lo[2].min(p.z)], [hi[0].max(p.x), hi[1].max(p.y), hi[2].max(p.z)])
    })
}

fn corners((lo, hi): ([f64; 3], [f64; 3])) -> Vec<Point3> {
    (0..8).map(|i| Point3::new([lo[0], hi[0]][(i >> 2) & 1], [lo[1], hi[1]][(i >> 1) & 1], [lo[2], hi[2]][i & 1])).collect()
}

/// A modelled point in Setup2's turned frame.
fn to_turned(world: &World, p: Point3) -> Point3 {
    let a = setup_align::stored(world, "Setup2").expect("Setup2 is turned");
    let r = quat_rotate_point(a.rot, p);
    Point3::new(r.x + a.pos.x, r.y + a.pos.y, r.z + a.pos.z)
}

fn add_model(world: &World, h: &mut History, name: &str, b: ([f64; 3], [f64; 3])) {
    h.execute(world, ImportModel::from_mesh(name, Mesh::from_facets(block(b))));
}

/// Setup1 as modelled on the pivot, its riser and plate tagged to it;
/// Setup2 turned 90 degrees about X (the block's +Y face up), held on
/// Setup1's steel, its offset on the pivot's image. The Haas post with
/// the trunnion indexing each setup. Returns Setup2's face top.
fn doc() -> (World, History, f64) {
    let world = camcraft_app::world::new_world();
    let mut h = History::default();
    h.execute(&world, ok(LoadMachine::new(&world, "test".into(), Some(ok(parse_mch(MILL), "mill"))), "machine"));
    h.execute(&world, ok(SelectPost::new(&world, PostRef::Named("Haas".into())), "post"));
    let ov = BTreeMap::from([("trunnionSetups".to_owned(), OptionValue::Str("index".into()))]);
    let map = PostScriptOptions { by_post: BTreeMap::from([("builtin:Haas".to_owned(), ov)]) };
    h.execute(&world, ok(SetPostScriptOptions::new(&world, map), "options"));
    add_model(&world, &mut h, "part", BLOCK);
    add_model(&world, &mut h, "RISER", RISER);
    add_model(&world, &mut h, "PLATE", PLATE);
    let mut t = catalog().into_iter().find(|(n, _)| *n == "EM-0600-4FL").map(|(_, t)| t).expect("catalog");
    (t.diameter, t.shank_d, t.flute_len, t.shank_len, t.holder_len) = (10.0, 10.0, 15.0, 15.0, 30.0);
    h.execute(&world, ok(AddTool::new(&world, "EM", t), "tool"));
    h.execute(&world, ok(CreateSetup::new(&world, None, None), "Setup1"));
    h.execute(&world, ok(SetSetupWorkOffset::new(&world, "Setup1", Some(0)), "G54"));
    h.execute(&world, ok(SetWcsOrigin::for_setup(&world, Some("Setup1"), Location::default()), "wcs1"));
    let stock1 = Location { pos: Point3::new(0.0, 0.0, 0.0), ..Location::default() };
    h.execute(&world, ok(SetStock::new(&world, StockShape::Box { dx: 60.0, dy: 40.0, dz: 80.0 }, stock1), "stock1"));
    for f in ["RISER", "PLATE"] {
        h.execute(&world, ok(TagFixture::new(&world, f, Some("Setup1")), "fixture"));
    }
    h.execute(&world, ok(CreateSetup::new(&world, None, None), "Setup2"));
    h.execute(&world, ok(SetSetupWorkOffset::new(&world, "Setup2", Some(0)), "G54"));
    h.execute(&world, ok(AlignPartToSetup::angles(&world, "Setup2", [90.0, 0.0, 0.0]), "turn"));
    h.execute(&world, ok(SetSetupHoldsOn::new(&world, "Setup2", Some("Setup1".into())), "holds on"));
    let pivot = to_turned(&world, Point3::new(0.0, 0.0, 0.0));
    h.execute(&world, ok(SetWcsOrigin::for_setup(&world, Some("Setup2"), Location { pos: pivot, ..Location::default() }), "wcs2"));
    let (lo, hi) = bounds(corners(BLOCK).into_iter().map(|c| to_turned(&world, c)));
    let stock2 = Location { pos: Point3::new((lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, lo[2]), ..Location::default() };
    let shape = StockShape::Box { dx: hi[0] - lo[0], dy: hi[1] - lo[1], dz: hi[2] - lo[2] + 1.0 };
    h.execute(&world, ok(SetStock::new(&world, shape, stock2), "stock2"));
    (world, h, hi[2])
}

fn face(top: f64) -> OpParams {
    OpParams::Face {
        holes: Default::default(),
        tilt: None,
        blend_radius: None,
        blend_turns: false,
        stepover: 6.0,
        clearance_z: Height::fixed(top + 10.0),
        cut_z: Height::fixed(top),
        top_z: None,
        stepdown: None,
        feed: 1200.0,
        plunge_feed: 300.0,
        climb: true,
        picks: Default::default(),
    }
}

/// Generate Setup2's face; its status and warnings.
fn generate(world: &World, h: &mut History, top: f64) -> (OpStatus, Vec<Warning>) {
    if model::find_by_name(world, "Face2").is_none() {
        h.execute(world, ok(CreateOperation::new(world, "Face2", "EM", SrcRef::Stock, face(top)), "create"));
    }
    h.execute(world, ok(GenerateOperation::new(world, "Face2"), "generate"));
    let e = model::find_by_name(world, "Face2").expect("op");
    let cached = model::toolpath_of(world, &e).expect("cached path");
    (camcraft_app::operation::status_of(world, &e), cached.warnings.clone())
}

fn first_traverse(warns: &[Warning]) -> Vec<&Warning> {
    warns.iter().filter(|w| matches!(w, Warning::FirstTraverseLow { .. })).collect()
}

/// The top of the named steel in Setup2's frame.
fn top_of(world: &World, name: &str) -> f64 {
    named_boxes_for(world, Some("Setup2")).into_iter().find(|(n, _)| n == name).map(|(_, b)| b.max.z).expect("the steel stands in Setup2")
}

#[test]
fn a_plate_beside_the_turned_face_holds_nothing_when_the_post_lifts_first() {
    let (world, mut h, top) = doc();
    let plate = top_of(&world, "PLATE");
    assert!(plate > top + 10.0 + 50.0, "the plate stands over the clearance plane: plate {plate}, face {top}");
    let (status, warns) = generate(&world, &mut h, top);
    assert_eq!(status, OpStatus::Ok);
    assert!(first_traverse(&warns).is_empty(), "the descent at the first point is clear of the plate: {warns:?}");
    let program = ok(posting::post_setup_unwritten(&world), "the turned setup posts").program;
    // The order the law reads: Z to the safe Z, the index, X/Y, then Z.
    let lines: Vec<&str> = program.lines().map(str::trim).collect();
    let turn = lines.iter().position(|l| l.starts_with("G0 A")).unwrap_or_else(|| panic!("no index:\n{program}"));
    assert!(lines[..turn].iter().rev().find(|l| l.contains('Z')).is_some_and(|l| l.starts_with("G53 G0 Z0.")), "{program}");
    let moves: Vec<&&str> = lines[turn + 1..].iter().filter(|l| l.starts_with("G0") || l.starts_with("G1")).take(2).collect();
    assert!(moves.len() == 2 && moves[0].contains('X') && moves[0].contains('Y') && !moves[0].contains('Z'), "X/Y first: {moves:?}");
    assert!(moves[1].contains('Z'), "then Z down at the first point: {moves:?}");
}

#[test]
fn a_bar_over_the_first_point_still_holds_the_post() {
    let (world, mut h, top) = doc();
    let clear = top + 10.0;
    // A bar 100 over the clearance plane across the whole face: no move
    // of the path comes near it, only the descent from the safe Z.
    let (lo, hi) = bounds(corners(BLOCK).into_iter().map(|c| to_turned(&world, c)));
    let bar = ([lo[0] - 40.0, lo[1] - 40.0, clear + 100.0], [hi[0] + 40.0, hi[1] + 10.0, clear + 110.0]);
    // Steel tagged to a setup is stated in that setup's frame (`fixture::pose_in`).
    add_model(&world, &mut h, "BAR", bar);
    h.execute(&world, ok(TagFixture::new(&world, "BAR", Some("Setup2")), "fixture"));
    assert!((top_of(&world, "BAR") - (clear + 110.0)).abs() < 1e-6, "the bar stands where it was drawn");
    let (_, warns) = generate(&world, &mut h, top);
    let want = Warning::FirstTraverseLow { at: 0, height_mm: clear, top_mm: top_of(&world, "PLATE").max(clear + 110.0), fixture: true, tilted: false };
    assert_eq!(first_traverse(&warns), vec![&want], "{warns:?}");
    let err = posting::post_setup_unwritten(&world).map(|p| p.program).expect_err("the program must not post");
    assert!(err.contains("Face2") && err.contains("raise the clearance height"), "{err}");
}

#[test]
fn a_users_own_post_reads_the_plane_and_changing_to_it_moves_the_stamp() {
    let (world, mut h, top) = doc();
    let (status, warns) = generate(&world, &mut h, top);
    assert_eq!(status, OpStatus::Ok);
    assert!(first_traverse(&warns).is_empty(), "{warns:?}");
    // The shipped Haas script, as a user's own file: the same declaration.
    let dir = std::env::temp_dir().join(format!("camcraft_first_traverse_indexed_{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("temp dir");
    let file = dir.join("haas_copy.cps");
    std::fs::write(&file, ok(posting::builtin_post_text("Haas"), "the Haas post")).expect("write the copy");
    h.execute(&world, ok(SelectPost::new(&world, PostRef::File(file.to_string_lossy().into_owned())), "the user's post"));
    let e = model::find_by_name(&world, "Face2").expect("op");
    assert_eq!(camcraft_app::operation::status_of(&world, &e), OpStatus::Stale, "a change of the setup's post moves the stamp");
    let (_, warns) = generate(&world, &mut h, top);
    let want = Warning::FirstTraverseLow { at: 0, height_mm: top + 10.0, top_mm: top_of(&world, "PLATE"), fixture: true, tilted: false };
    assert_eq!(first_traverse(&warns), vec![&want], "the plane law: {warns:?}");
    let _ = std::fs::remove_dir_all(&dir);
}
