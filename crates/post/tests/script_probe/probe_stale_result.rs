//! A Haas probe result reads its touches' trips from #100.., and those
//! macro variables keep their values through power off (Haas Mill
//! Operator's Manual 96-8000 rev V). So a result whose touch was refused
//! above (here: a probe stood at an A the post will not probe at) must
//! not be written, or it checks, and can set a work offset from, an old
//! trip. And on an A B trunnion that indexes each setup's part turn, one
//! work offset sits on the pivot for every setup: a correction measured
//! at one turn is wrong at another, so the result sets no offset there.
//!
//! Provenance: our own made-up streams and a made-up trunnion (round
//! numbers, no real machine's data); the machine file haas-vf2-hrt210.mch
//! is the repository's own.

use camcraft_post::machine::parse_mch;
use camcraft_post::post::{engine, machine};
use serde_json::{Value, json};

const HAAS: &str = include_str!("../../../../assets/posts/haas.cps");
const HRT210: &str = include_str!("../../../../assets/machines/haas-vf2-hrt210.mch");

/// A made-up A B trunnion: A about +X carrying B, the platter, about +Z.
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
        { "id": "cradle", "name": "A", "type": "rotary", "axis": [1.0, 0.0, 0.0], "sign_convention": "table_rh",
          "travel": { "min": -120.0, "max": 120.0 }, "parts": [
          { "id": "platter", "name": "B", "type": "rotary", "axis": [0.0, 0.0, 1.0], "sign_convention": "table_rh" }
        ] },
        { "id": "head", "name": "head", "type": "head", "spindle": { "max_speed": 15000.0 } }
      ] }
    ] } },
  "controller": { "post": "Haas" }
}"#;

/// One Z touch on G54 at (11, 22), the rim expected at Z 18. `head`
/// goes before TOOL (a PartTurn); `first` is the section's first record;
/// `found` is the result record.
fn stream(head: &str, first: &str, found: &str) -> String {
    format!(
        "; HSMW-CNC v1\nPARAM StartX 11.000000\nPARAM StartY 22.000000\nPARAM StartZ 40.000000\n\
         PARAM OperationName Probe1\nPARAM ToolDiameter 4.000000\nPARAM ToolKind Touch probe\n\
         PARAM SpindleSpeed 0.000000\nPARAM WorkOffset 1.000000\nPARAM OriginX 0.000000\n\
         PARAM OriginY 0.000000\nPARAM OriginZ 0.000000\nPARAM ClearancePlane 40.000000\n\
         PARAM RetractPlane 40.000000\n{head}TOOL 7 PROBE-4\nSECTION\n{first}\
         GUARD 11000 22000 20000 F 120000\nTOUCH 11000 22000 16000 EXPECT 11000 22000 18000 F 30000 M 0\n\
         RETREAT 0 0 2000 EXPECT 11000 22000 20000 F 60000\nGUARD 11000 22000 40000 F 120000\n{found}\nENDSECTION\n"
    )
}

fn hrt210() -> Value {
    machine::mirror(&parse_mch(HRT210).expect("the machine"))
}

fn trunnion() -> Value {
    machine::mirror(&parse_mch(TRUNNION).expect("the example trunnion"))
}

#[test]
fn a_result_whose_touch_was_refused_writes_nothing_from_the_old_trip() {
    let opts = json!({ "Units": "mm" });
    let set = "FOUND SET 0 TOL 500 AXIS Z 18000 0";
    // Upright, the touch is written and the result sets G54 from it.
    let ok = engine::run_with(
        HAAS,
        &hrt210(),
        &stream("", "Rapid X 11000 Y 22000 Z 40000\n", set),
        &opts,
    )
    .expect("the upright probe posts");
    assert!(ok.warnings.is_empty(), "{:?}", ok.warnings);
    assert!(
        ok.program.contains("#102=#5063") && ok.program.contains("G10 L2 P1 Z[#5223+#190]"),
        "{}",
        ok.program
    );
    // Stood at A-12 the touch is refused, so nothing writes #102: the
    // result must not read it, nor set G54 from it.
    let err = engine::run_with(
        HAAS,
        &hrt210(),
        &stream("", "Rapid X 11000 Y 22000 Z 40000 A -12000 B 0 C 0\n", set),
        &opts,
    )
    .expect_err("a result from a touch that was never written is refused");
    assert!(
        err.to_string()
            .contains("reads touch 0, which was not written"),
        "{err}"
    );
}

#[test]
fn a_probe_on_an_indexed_trunnion_sets_no_offset_on_the_pivot() {
    let opts = json!({ "Units": "mm", "trunnionSetups": "index" });
    // The setup turns the part 90 degrees about X.
    let turn = "PARAM PartTurn 1 0 0 0 0 -1 0 1 0\nPARAM PartShift 0 0 0\n";
    let check = engine::run_with(
        HAAS,
        &trunnion(),
        &stream(turn, "", "FOUND CONFIRM TOL 500 AXIS Z 18000 0"),
        &opts,
    )
    .expect("a probe that only checks posts");
    assert!(check.warnings.is_empty(), "{:?}", check.warnings);
    assert!(
        check.program.contains("#102=#5063")
            && check.program.contains("#3006=1(CHECK PROBE RESULT #190..)"),
        "{}",
        check.program
    );
    let err = engine::run_with(
        HAAS,
        &trunnion(),
        &stream(turn, "", "FOUND SET 0 TOL 500 AXIS Z 18000 0"),
        &opts,
    )
    .expect_err("a result that would set the pivot's offset is refused");
    assert!(
        err.to_string().contains("one work offset on the A B pivot"),
        "{err}"
    );
}
