//! A setup's A and B (#5436, the machine view): the words the Haas post
//! turns an A-over-B trunnion to for a setup - its part turn when the
//! post option `trunnionSetups` is index, A0 B0 when it is clamp, and the
//! post's own refusal for a turned setup with neither - read from the
//! rotaries the post reads, so a view that places each setup's meshes
//! agrees with the program it plays.
//!
//! Provenance: our own tests over the made-up trunnion of
//! `haas_trunnion_ab.rs` (round numbers, no real machine's data); the
//! expected words are that test's, made from a rotation built by hand.
//!
//! Gate map: covers app::setup_trunnion, app::setup_stock_view, app::fixture,
//! app::mcp (fixture_tools).

use flecs_ecs::prelude::World;

use std::collections::BTreeMap;

use camcraft_app::commands::{AlignPartToSetup, CreateSetup, History, SelectPost, SetPostScriptOptions, SetSetupMachine, SetStock};
use camcraft_app::geometry::{quat_from_axis_angle, quat_mul, Point3};
use camcraft_app::machine::{parse_mch, Machine};
use camcraft_app::post::options::OptionValue;
use camcraft_app::schema::{Location, PostRef};
use camcraft_app::setup_trunnion;
use camcraft_app::stock::StockShape;
use camcraft_app::world::new_world;

/// A made-up table-table trunnion on a made-up mill: A about +X (travel
/// -120..120) carrying B about +Z. `{SIGN}` is both rotaries' convention.
const TRUNNION: &str = r#"{
  "general": { "model": "EXAMPLE A B TRUNNION MILL", "vendor": "test", "kind": "mill" },
  "kinematics": { "default": {
    "units": { "length": "mm", "angle": "degrees" },
    "parts": [
      { "id": "base", "name": "table", "type": "table", "parts": [
        { "id": "col", "name": "Z", "type": "linear", "travel": { "min": -500.0, "max": 0.0 }, "safe_retract": 0.0, "parts": [
          { "id": "sld", "name": "X", "type": "linear", "travel": { "min": -600.0, "max": 600.0 }, "parts": [
            { "id": "ram", "name": "Y", "type": "linear", "travel": { "min": -300.0, "max": 300.0 } }
          ] }
        ] },
        { "id": "cradle", "name": "A", "type": "rotary", "axis": [1.0, 0.0, 0.0], "sign_convention": "{SIGN}",
          "travel": { "min": -120.0, "max": 120.0 }, "parts": [
          { "id": "platter", "name": "B", "type": "rotary", "axis": [0.0, 0.0, 1.0], "sign_convention": "{SIGN}" }
        ] },
        { "id": "head", "name": "head", "type": "head",
          "spindle": { "max_speed": 15000.0, "rigid_tapping": true },
          "tool_station": { "coolants": [ { "name": "Flood", "mCode": "M8" } ] } }
      ] }
    ] } },
  "controller": { "post": "Haas" }
}"#;

fn trunnion(sign: &str) -> Machine {
    parse_mch(&TRUNNION.replace("{SIGN}", sign)).unwrap_or_else(|e| panic!("the example trunnion parses: {e}"))
}

fn q(axis: usize, deg: f64) -> [f64; 4] {
    quat_from_axis_angle(axis, deg.to_radians())
}

/// Setups A (upright) and B (the part turned by `turn`), both on `m`,
/// posted through Haas with `trunnionSetups` set to `mode` (None: unset).
fn doc(m: &Machine, turn: [f64; 4], mode: Option<&str>) -> World {
    let world = new_world();
    let mut h = History::default();
    let haas = PostRef::Named("Haas".into());
    h.execute(&world, SelectPost::new(&world, haas.clone()).expect("Haas"));
    if let Some(mode) = mode {
        let opts = BTreeMap::from([("trunnionSetups".to_owned(), OptionValue::Str(mode.to_owned()))]);
        h.execute(&world, SetPostScriptOptions::for_post(&world, &haas, opts).expect("trunnionSetups"));
    }
    h.execute(&world, SetStock::new(&world, StockShape::Box { dx: 60.0, dy: 60.0, dz: 20.0 }, Default::default()).expect("stock"));
    for s in ["A", "B"] {
        h.execute(&world, CreateSetup::new(&world, Some(s), None).expect("setup"));
        h.execute(&world, SetSetupMachine::new(&world, s, Some(("trunnion.mch".into(), Some(m.clone())))).expect("machine"));
    }
    let at = Location { pos: Point3::new(0.0, 0.0, 0.0), rot: turn };
    h.execute(&world, AlignPartToSetup::new(&world, "B", Some(at)).expect("turned"));
    world
}

fn words(world: &World, setup: &str) -> [f64; 2] {
    setup_trunnion::ab_words(world, Some(setup)).expect("readable").expect("an A B trunnion")
}

fn near(got: [f64; 2], want: [f64; 2]) -> bool {
    (got[0] - want[0]).abs() < 1e-9 && (got[1] - want[1]).abs() < 1e-9
}

#[test]
fn a_turned_setup_reads_the_words_the_post_indexes_to() {
    // The turn and words of haas_trunnion_ab.rs's each_setup_indexes_a_and_b_from_its_part_turn.
    let side = quat_mul(q(0, 30.0), q(2, 90.0));
    let got = words(&doc(&trunnion("table_rh"), side, Some("index")), "B");
    assert!(near(got, [30.0, 90.0]), "{got:?}");
    // tool_rh turns the other way for the same part turn.
    let got = words(&doc(&trunnion("tool_rh"), side, Some("index")), "B");
    assert!(near(got, [-30.0, -90.0]), "{got:?}");
}

#[test]
fn a_quarter_tilt_turns_a_alone_and_an_upright_setup_reads_a0_b0() {
    let world = doc(&trunnion("table_rh"), q(0, -90.0), Some("index"));
    assert!(near(words(&world, "A"), [0.0, 0.0]), "{:?}", words(&world, "A"));
    assert!(near(words(&world, "B"), [-90.0, 0.0]), "{:?}", words(&world, "B"));
}

#[test]
fn a_clamped_setup_reads_a0_b0() {
    let world = doc(&trunnion("table_rh"), quat_mul(q(0, 30.0), q(2, 90.0)), Some("clamp"));
    assert!(near(words(&world, "B"), [0.0, 0.0]), "{:?}", words(&world, "B"));
}

#[test]
fn a_turned_setup_without_the_option_is_refused_as_the_post_refuses_it() {
    let world = doc(&trunnion("table_rh"), q(0, 30.0), None);
    let why = setup_trunnion::ab_words(&world, Some("B")).expect_err("the post refuses it");
    assert!(why.contains("trunnionSetups") && why.contains("'B'"), "{why}");
    assert!(near(words(&world, "A"), [0.0, 0.0]), "an upright setup still posts A0 B0");
}

#[test]
fn a_machine_without_the_trunnion_reads_none() {
    let world = doc(&Machine::default(), q(0, 30.0), Some("index"));
    assert_eq!(setup_trunnion::ab_words(&world, Some("B")), Ok(None));
}

#[test]
fn a_turn_the_trunnion_cannot_make_is_refused_by_name() {
    let world = doc(&trunnion("table_rh"), q(1, 30.0), Some("index"));
    let why = setup_trunnion::ab_words(&world, Some("B")).expect_err("a turn about Y alone is no A B turn");
    assert!(why.contains("cannot make") && why.contains("30 degrees"), "{why}");
}
