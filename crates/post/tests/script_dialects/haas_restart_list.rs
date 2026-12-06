//! The Haas post's restart list under coldStart: the header lists every operation's N with its tool and name, so the
//! operator can see where the program may be started. Each listed N is the one that operation's first block carries.
//!
//! Provenance: our own synthetic stream; made-up operations and tools.
//!
//! Gate map: covers assets/posts/haas.cps (restartList, block, onOpen), camcraft_post::post::options (programSections),
//! camcraft_post::post::engine.
//! Lane shape: all tests here run in milliseconds.

use camcraft_post::post::engine;
use serde_json::{json, Value};

const HAAS: &str = include_str!("../../../../assets/posts/haas.cps");

/// One operation named `name` on tool `tool`: down 8 at feed, across, up.
fn section(name: &str, tool: u32) -> String {
    format!(
        "PARAM OperationName {name}\nPARAM ToolDiameter 10.000000\nPARAM SpindleSpeed 6000.000000\nPARAM WorkOffset G54\nPARAM ClearancePlane 50.000000\n\
         TOOL {tool} TEST TOOL\nSECTION\nRapid X 30000 Y 30000 Z 50000\nPlunge X 30000 Y 30000 Z -8000 F 50800\n\
         Feed X 60000 Y 30000 Z -8000 F 600000\nRapid X 60000 Y 30000 Z 50000\nENDSECTION\n"
    )
}

/// Four operations: one tool twice, one name with spaces and a parenthesis.
fn stream() -> String {
    [("Face", 5), ("Side rough", 3), ("Bore", 6), ("Side (finish)", 3)].iter().map(|&(n, t)| section(n, t)).collect()
}

fn mill() -> Value {
    json!({ "name": "Test mill", "spindleMax": 8000, "coolants": [{ "name": "Flood", "mCode": "M8" }] })
}

fn post(extra: Value) -> String {
    let mut o = json!({ "Units": "mm" });
    for (k, v) in extra.as_object().expect("an object") {
        o[k] = v.clone();
    }
    let out = engine::run_with(HAAS, &mill(), &stream(), &o).expect("posts");
    assert!(out.warnings.is_empty(), "{:?}\n{}", out.warnings, out.program);
    out.program
}

#[test]
fn under_cold_start_the_header_lists_every_operations_n_tool_and_name() {
    let p = post(json!({ "coldStart": true }));
    let lines: Vec<&str> = p.lines().collect();
    let at = lines.iter().position(|l| *l == "(RESTART AT ANY N BELOW - EACH STARTS COLD)").unwrap_or_else(|| panic!("no list:\n{p}"));
    assert_eq!(
        &lines[at + 1..at + 5],
        ["(N10 T5 FACE)", "(N20 T3 SIDE ROUGH)", "(N30 T6 BORE)", "(N40 T3 SIDE FINISH)"],
        "{p}"
    );
    let g21 = lines.iter().position(|l| *l == "G21").expect("the unit block");
    assert!(at < g21, "the list is in the header, before anything is commanded:\n{p}");
    // Each listed N starts a block, in that order, and its operation calls the listed tool.
    for (n, t) in [(10, 5), (20, 3), (30, 6), (40, 3)] {
        let i = lines.iter().position(|l| l.starts_with(&format!("N{n} "))).unwrap_or_else(|| panic!("no N{n}:\n{p}"));
        let called = lines[i..].iter().find_map(|l| l.strip_suffix(" M6")).unwrap_or_else(|| panic!("no tool after N{n}:\n{p}"));
        assert_eq!(called, format!("T{t}"), "N{n}:\n{p}");
    }
    assert_eq!(lines.iter().filter(|l| l.starts_with('N')).count(), 4, "one N an operation:\n{p}");
}

#[test]
fn the_list_follows_the_first_number_and_the_step() {
    let p = post(json!({ "coldStart": true, "sequenceNumberStart": 100, "sequenceNumberIncrement": 5 }));
    for (n, line) in [(100, "(N100 T5 FACE)"), (105, "(N105 T3 SIDE ROUGH)"), (110, "(N110 T6 BORE)"), (115, "(N115 T3 SIDE FINISH)")] {
        assert!(p.lines().any(|l| l == line), "{line}:\n{p}");
        assert!(p.lines().any(|l| l.starts_with(&format!("N{n} "))), "N{n}:\n{p}");
    }
}

#[test]
fn no_list_without_cold_start_or_when_other_blocks_are_numbered() {
    for o in [json!({}), json!({ "showSequenceNumbers": "op-start" }), json!({ "coldStart": true, "showSequenceNumbers": "every-block" })] {
        let p = post(o.clone());
        assert!(!p.contains("RESTART AT ANY N"), "{o}:\n{p}");
    }
}
