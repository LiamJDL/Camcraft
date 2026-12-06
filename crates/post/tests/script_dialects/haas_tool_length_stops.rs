//! The Haas post's tool length stops (toolLengthStops, toolLengthMin, toolLengthOld): a machinist's three checks on
//! each tool's length before it cuts. A tool run on no length goes its whole length low; one run on the length an
//! older tool left in its pocket goes that error low; one shorter than the program was checked at brings the
//! spindle nearer the work than the check did. The program stops on an alarm (#3000 = 200 + the tool) before
//! anything moves, and again at each operation's N under coldStart, so a restart there checks its own tool.
//!
//! Provenance: our own synthetic stream; made-up tools and lengths.
//!
//! Gate map: covers assets/posts/haas.cps (lengthStops, lengthHeader, onOpen, startPreamble), camcraft_post::post::engine.
//! Lane shape: all tests here run in milliseconds.

use camcraft_post::post::engine;
use serde_json::{json, Value};

const HAAS: &str = include_str!("../../../../assets/posts/haas.cps");

/// One operation on tool `tool`: down 8 at feed, across, up.
fn section(name: &str, tool: u32) -> String {
    format!(
        "PARAM OperationName {name}\nPARAM ToolDiameter 10.000000\nPARAM SpindleSpeed 6000.000000\nPARAM WorkOffset G54\nPARAM ClearancePlane 50.000000\n\
         TOOL {tool} TEST TOOL\nSECTION\nRapid X 30000 Y 30000 Z 50000\nPlunge X 30000 Y 30000 Z -8000 F 50800\n\
         Feed X 60000 Y 30000 Z -8000 F 600000\nRapid X 60000 Y 30000 Z 50000\nENDSECTION\n"
    )
}

/// Four operations on T5, T3, T6 and T3 again: out of tool order, one tool twice.
fn stream() -> String {
    [("FACE", 5), ("SIDE", 3), ("BORE", 6), ("SIDE2", 3)].iter().map(|&(n, t)| section(n, t)).collect()
}

fn mill() -> Value {
    json!({ "name": "Test mill", "spindleMax": 8000, "coolants": [{ "name": "Flood", "mCode": "M8" }] })
}

/// The options under test, over the classic control and millimetres.
fn opts(extra: Value) -> Value {
    let mut o = json!({ "Units": "mm", "control": "classic" });
    for (k, v) in extra.as_object().expect("an object") {
        o[k] = v.clone();
    }
    o
}

fn post(extra: Value) -> String {
    let out = engine::run_with(HAAS, &mill(), &stream(), &opts(extra)).expect("posts");
    assert!(out.warnings.is_empty(), "{:?}\n{}", out.warnings, out.program);
    out.program
}

fn refused(extra: Value) -> String {
    engine::run_with(HAAS, &mill(), &stream(), &opts(extra)).expect_err("refused").to_string()
}

fn all_three() -> Value {
    json!({ "toolLengthStops": 30, "toolLengthMin": "T3=125 T5=140", "toolLengthOld": "T5=111.111 T6=150.505" })
}

/// Each tool's stops for `all_three`, in the order they are written.
fn stops_of(t: u32) -> Vec<&'static str> {
    match t {
        3 => vec![
            "IF [#2003 + #2203 LT 30.] THEN #3000 = 203 (T3 HAS NO LENGTH - SET IT)",
            "IF [#2003 + #2203 LT 125.] THEN #3000 = 203 (T3 UNDER 125 - FIT A LONGER ONE)",
        ],
        5 => vec![
            "IF [#2005 + #2205 LT 30.] THEN #3000 = 205 (T5 HAS NO LENGTH - SET IT)",
            "IF [ABS[#2005 - 111.111] LT 0.002] THEN #3000 = 205 (T5 OLD TOOL LENGTH - PROBE IT)",
            "IF [#2005 + #2205 LT 140.] THEN #3000 = 205 (T5 UNDER 140 - FIT A LONGER ONE)",
        ],
        6 => vec![
            "IF [#2006 + #2206 LT 30.] THEN #3000 = 206 (T6 HAS NO LENGTH - SET IT)",
            "IF [ABS[#2006 - 150.505] LT 0.002] THEN #3000 = 206 (T6 OLD TOOL LENGTH - PROBE IT)",
        ],
        _ => panic!("no stops for T{t}"),
    }
}

fn moves(l: &str) -> bool {
    let w = l.split_whitespace().next().unwrap_or("");
    ["G0", "G1", "G2", "G3", "G53", "M6"].contains(&w) || l.split_whitespace().any(|x| x == "M6")
}

#[test]
fn the_stops_are_off_unless_asked_and_their_lists_alone_change_nothing() {
    let plain = post(json!({}));
    assert!(!plain.contains("#3000 = 2") && !plain.contains("SHORTEST"), "{plain}");
    let lists = post(json!({ "toolLengthStops": 0, "toolLengthMin": "T3=125", "toolLengthOld": "T6=150.505" }));
    assert_eq!(plain, lists, "with toolLengthStops 0 the lists are not read");
}

#[test]
fn before_anything_moves_each_called_tool_stops_on_no_length_an_old_length_or_too_short() {
    let p = post(all_three());
    let lines: Vec<&str> = p.lines().collect();
    let g21 = lines.iter().position(|l| *l == "G21").expect("the unit block");
    assert_eq!(lines[g21 - 1], "(SHORTEST LENGTHS T3 125 T5 140 - ALARM 1203 1205)", "{p}");
    let want: Vec<&str> = [3, 5, 6].iter().flat_map(|&t| stops_of(t)).collect();
    assert_eq!(&lines[g21 + 1..g21 + 1 + want.len()], &want[..], "in tool order, each tool once:\n{p}");
    assert!(!lines[..g21 + 1 + want.len()].iter().any(|l| moves(l)), "a move before the stops:\n{p}");
    // Without coldStart there are no N blocks: the stops are written once, at the top.
    assert_eq!(p.matches("HAS NO LENGTH").count(), 3, "{p}");
}

#[test]
fn under_cold_start_each_operations_n_checks_its_own_tool_again() {
    let mut o = all_three();
    o["coldStart"] = json!(true);
    let p = post(o);
    let lines: Vec<&str> = p.lines().collect();
    let ns: Vec<usize> = (0..lines.len()).filter(|&i| lines[i].starts_with('N')).collect();
    assert_eq!(ns.len(), 4, "every operation its own N:\n{p}");
    for &i in &ns {
        let t: u32 = lines[i..]
            .iter()
            .find_map(|l| l.strip_suffix(" M6").and_then(|w| w.strip_prefix('T')).and_then(|n| n.parse().ok()))
            .expect("the operation's tool");
        let want = stops_of(t);
        assert_eq!(&lines[i + 1..i + 1 + want.len()], &want[..], "N at line {i}, T{t}:\n{p}");
        assert_eq!(lines[i + 1 + want.len()], "M5", "the stops come before the cold start's M5:\n{p}");
    }
}

#[test]
fn the_header_names_the_alarm_the_classic_shows_and_on_ngc_the_3000_value() {
    let mut o = all_three();
    o["control"] = json!("ngc");
    let p = post(o);
    assert!(p.lines().any(|l| l == "(SHORTEST LENGTHS T3 125 T5 140 - #3000 = 203 205)"), "{p}");
    let one = post(json!({ "toolLengthStops": 30 }));
    assert!(!one.contains("SHORTEST"), "no shortest lengths, no header line:\n{one}");
    assert_eq!(one.matches("HAS NO LENGTH").count(), 3, "{one}");
}

#[test]
fn a_list_it_cannot_read_an_air_test_or_a_message_the_control_would_cut_is_refused() {
    let e = refused(json!({ "toolLengthStops": 30, "toolLengthMin": "T3:125" }));
    assert!(e.contains("toolLengthMin") && e.contains("T3:125"), "{e}");
    let e = refused(json!({ "toolLengthStops": 30, "airTest": true }));
    assert!(e.contains("air test"), "{e}");
    let e = refused(json!({ "toolLengthStops": 30, "toolLengthMin": "T3=1234.5678" }));
    assert!(e.contains("34 characters"), "{e}");
}
