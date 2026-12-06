//! The Haas post's lineEnding option: CR LF at the end of every line, for a control or a file share that reads only
//! those; LF, the default, as before.
//!
//! Provenance: our own synthetic stream.
//!
//! Gate map: covers assets/posts/haas.cps (lineEnding, onOpen), camcraft_post::post::line_ending.
//! Lane shape: all tests here run in milliseconds.

use camcraft_post::post::engine;
use serde_json::{json, Value};

const HAAS: &str = include_str!("../../../../assets/posts/haas.cps");

const STREAM: &str = "PARAM OperationName FACE\nPARAM ToolDiameter 10.000000\nPARAM SpindleSpeed 6000.000000\nPARAM WorkOffset G54\n\
     TOOL 1 TEST TOOL\nSECTION\nRapid X 30000 Y 30000 Z 50000\nPlunge X 30000 Y 30000 Z -8000 F 50800\n\
     Feed X 60000 Y 30000 Z -8000 F 600000\nRapid X 60000 Y 30000 Z 50000\nENDSECTION\n";

fn post(options: Value) -> String {
    let mill = json!({ "name": "Test mill", "spindleMax": 8000, "coolants": [{ "name": "Flood", "mCode": "M8" }] });
    engine::run_with(HAAS, &mill, STREAM, &options).expect("posts").program
}

#[test]
fn crlf_ends_every_line_with_cr_lf_and_lf_is_as_before() {
    let plain = post(json!({ "Units": "mm" }));
    assert!(!plain.contains('\r') && plain.ends_with('\n'), "{plain}");
    assert_eq!(post(json!({ "Units": "mm", "lineEnding": "lf" })), plain);
    assert_eq!(post(json!({ "Units": "mm", "lineEnding": "crlf" })), plain.replace('\n', "\r\n"));
}
