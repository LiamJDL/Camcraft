//! #5449: what the whole program leaves standing on the part, read by
//! verify in the block's frame, as advisory findings.
//!
//! Gate map: covers app::stock_sim::left (left_findings) and its wiring
//! into app::script::api (verify_with) and the MCP verify findings, read
//! only when verify is asked with `left: true`.
//!
//! Provenance: a made-up block, 60 x 40 x 10, under a 20 mm stock;
//! no vendor material consulted.

use camcraft_app::mcp::Server;
use serde_json::{json, Value};

fn call(s: &mut Server, id: i64, name: &str, args: Value) -> Value {
    let msg = json!({ "jsonrpc": "2.0", "id": id, "method": "tools/call", "params": { "name": name, "arguments": args } });
    let r = s.handle(&msg).expect("a response")["result"].clone();
    assert_ne!(r["isError"], json!(true), "{name} refused: {r}");
    r["structuredContent"].clone()
}

/// A closed box x -30..30, y -20..20, z 0..10, as an ASCII STL.
fn block_stl(dir: &std::path::Path) -> std::path::PathBuf {
    let (x, y, z) = ([-30.0, 30.0], [-20.0, 20.0], [0.0, 10.0]);
    let p = |i: usize| [x[i & 1], y[(i >> 1) & 1], z[(i >> 2) & 1]];
    // Each face as two triangles, wound outward.
    let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    let mut s = String::from("solid block\n");
    for q in quads {
        for t in [[q[0], q[1], q[2]], [q[0], q[2], q[3]]] {
            s.push_str(" facet normal 0 0 0\n  outer loop\n");
            for i in t {
                let v = p(i);
                s.push_str(&format!("   vertex {} {} {}\n", v[0], v[1], v[2]));
            }
            s.push_str("  endloop\n endfacet\n");
        }
    }
    s.push_str("endsolid block\n");
    let path = dir.join("block.stl");
    std::fs::write(&path, s).expect("write stl");
    path
}

/// Face the 20 mm stock down to `cut_z` over the block and read verify's findings.
fn findings_facing_to(cut_z: f64, tag: &str) -> Vec<Value> {
    let verify = verify_facing_to(cut_z, tag, json!({ "left": true }));
    assert!(verify["gate"]["left_not_judged"].is_null(), "the leftover was read: {verify}");
    verify["findings"].as_array().cloned().unwrap_or_default()
}

/// The same program, verified with `args` (the whole document, or named operations).
fn verify_facing_to(cut_z: f64, tag: &str, args: Value) -> Value {
    let dir = std::env::temp_dir().join(format!("camcraft-program-left-{tag}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("fixture dir");
    let stl = block_stl(&dir);
    let mut s = Server::new();
    call(&mut s, 1, "import_model", json!({ "path": stl.display().to_string(), "name": "block" }));
    call(&mut s, 2, "set_stock", json!({ "box": { "dx": 60.0, "dy": 40.0, "dz": 20.0 } }));
    call(&mut s, 3, "add_tool", json!({ "catalog": "EM-1000-4FL" }));
    call(&mut s, 4, "add_operation", json!({ "kind": "face", "tool": "EM-1000-4FL", "name": "F", "source": "block",
        "params": { "top_z": { "reference": "fixed", "offset": 20.0 }, "stepdown": 2.0,
                    "cut_z": { "reference": "fixed", "offset": cut_z } } }));
    call(&mut s, 5, "generate", json!({ "name": "F" }));
    let verify = call(&mut s, 6, "verify", args);
    std::fs::remove_dir_all(&dir).expect("clean fixture");
    verify
}

fn left(findings: &[Value]) -> Vec<&Value> {
    findings.iter().filter(|f| f["kind"] == json!("metal_left")).collect()
}

#[test]
fn a_face_that_stops_two_millimetres_high_leaves_metal_on_the_part() {
    let findings = findings_facing_to(12.0, "high");
    let left = left(&findings);
    assert_eq!(left.len(), 1, "one piece over the whole top: {findings:?}");
    assert_eq!(left[0]["blocks_post"], json!(false), "advisory: {}", left[0]);
    let msg = left[0]["message"].as_str().expect("a message");
    let proud: f64 = msg.split(", ").nth(1).and_then(|s| s.split(" mm").next()).and_then(|s| s.parse().ok()).expect(msg);
    assert!((1.75..=2.25).contains(&proud), "about 2 mm proud: {msg}");
}

#[test]
fn a_face_to_the_part_top_leaves_nothing() {
    let findings = findings_facing_to(10.0, "flush");
    assert!(left(&findings).is_empty(), "{findings:?}");
    assert!(!findings.iter().any(|f| f["kind"] == json!("piece_freed")), "{findings:?}");
}

#[test]
fn a_verify_of_named_operations_leaves_the_leftover_to_the_whole_document() {
    let verify = verify_facing_to(12.0, "named", json!({ "name": "F", "left": true }));
    let findings = verify["findings"].as_array().cloned().unwrap_or_default();
    assert!(left(&findings).is_empty(), "the reading is the whole program's, not one operation's: {findings:?}");
    let why = verify["gate"]["left_not_judged"].as_str().unwrap_or_default();
    assert!(why.contains("whole document"), "a named verify says where the leftover is read: {verify}");
}

/// The reading voxels the whole program: a 120 x 80 x 6 sheet cut out on
/// four tabs took 160 s against 0.2 s without it. A plain verify does not
/// pay for it, and says nothing of it.
#[test]
fn a_verify_reads_the_leftover_only_when_asked() {
    let verify = verify_facing_to(12.0, "plain", json!({}));
    let findings = verify["findings"].as_array().cloned().unwrap_or_default();
    assert!(left(&findings).is_empty(), "a plain verify reads no leftover: {findings:?}");
    assert!(verify["gate"]["left_not_judged"].is_null(), "and says nothing of it: {verify}");
}
