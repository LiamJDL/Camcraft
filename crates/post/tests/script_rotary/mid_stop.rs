//! The Haas post's midOpStop option: an optional stop inside a long operation, after its clearance retract nearest the
//! middle, where the tool is already lifted. Coolant and spindle off, Z to the top, M1; then what the control does not
//! restart by itself - the table (brakes off, turned, brakes on), the spindle, the coolant and the tool length - and the
//! tool goes back at that height, X Y first. Everything else is the program posted without it.
//!
//! Provenance: our own synthetic stream on the A B test trunnion of `ab_trunnion_pass`; made-up numbers.
//!
//! Gate map: covers haas.cps (onMidStop, trunTurn, xyFirst), post::mid_stop, post::engine.
//! Lane shape: all tests here run in milliseconds.

use crate::ab_trunnion_pass::trunnion;
use camcraft_post::post::engine;
use serde_json::{json, Value};

const HAAS: &str = include_str!("../../../../assets/posts/haas.cps");

/// The part turned 30 degrees about X.
const TURN: &str = "1 0 0 0 0.866025404 -0.5 0 0.5 0.866025404";

const NOTE: &str = "(STOP - OPTIONAL - LOOK AT THE CUT)";

/// One operation of `passes` passes on T2, four moves a pass: over at the clearance, down at feed, along, up.
fn op(passes: usize) -> String {
    let mut s = format!(
        "; HSMW-CNC v1\nPARAM OperationName FINISH\nPARAM PartTurn {TURN}\nPARAM PartShift 0 0 0\nTOOL 2 EM12\nPARAM SpindleSpeed 8000\nSECTION\n"
    );
    for k in 0..passes {
        let x = 1000 * k;
        s += &format!(
            "Rapid X {x} Y 0 Z 30000\nFeed X {x} Y 0 Z 2000 F 500000\nFeed X {x} Y 5000 Z 2000 F 500000\nRapid X {x} Y 5000 Z 30000\n"
        );
    }
    s + "ENDSECTION\n"
}

fn post(passes: usize, extra: Value) -> String {
    let mut o = json!({ "Units": "mm", "trunnionSetups": "index", "rotaryBrake": true });
    for (k, v) in extra.as_object().expect("an object") {
        o[k] = v.clone();
    }
    let out = engine::run_with(HAAS, &trunnion("B", "tool_rh"), &op(passes), &o).expect("posts");
    assert!(out.warnings.is_empty(), "{:?}\n{}", out.warnings, out.program);
    out.program
}

#[test]
fn a_long_operation_stops_once_at_its_clearance_nearest_the_middle_and_gets_everything_back() {
    let plain = post(100, json!({}));
    let p = post(100, json!({ "midOpStop": 300 }));
    let lines: Vec<&str> = p.lines().collect();
    assert_eq!(lines.iter().filter(|l| **l == NOTE).count(), 1, "{p}");
    let at = lines.iter().position(|l| *l == NOTE).expect("the stop");
    // 400 moves: the middle is move 200, pass 50's rapid over at the clearance (X50, turned about X).
    assert!(lines[at - 1].starts_with("G0 X50. "), "after a rapid at the clearance, mid-operation:\n{p}");
    let turn = lines[at + 7];
    assert!(turn.starts_with("G0 A") && turn.contains(" B"), "{p}");
    assert_eq!(lines.iter().filter(|l| **l == turn).count(), 2, "the table turned as the operation turned it, again:\n{p}");
    assert_eq!(
        &lines[at + 1..at + 13],
        ["M9", "M5", "G53 G0 Z0.", "M1", "M11", "M13", turn, "M10", "M12", "S8000 M3", "M8", "G43 H2"],
        "{p}"
    );
    // Back at the safe Z: X Y first, then down to where the next move starts.
    assert!(lines[at + 13].starts_with("G0 X") && !lines[at + 13].contains('Z'), "{p}");
    assert!(lines[at + 14].starts_with("G0 Z"), "{p}");
    // Take the stop out and the program is the one posted without it.
    let mut rest = lines.clone();
    rest.drain(at..at + 15);
    assert_eq!(rest, plain.lines().collect::<Vec<_>>());
}

#[test]
fn no_stop_unless_the_operation_has_more_moves_than_asked() {
    let plain = post(100, json!({}));
    assert!(!plain.contains(NOTE), "{plain}");
    assert_eq!(post(100, json!({ "midOpStop": 400 })), plain, "400 moves is not more than 400");
    assert_eq!(post(100, json!({ "midOpStop": 0 })), plain);
}
