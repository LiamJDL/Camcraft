//! #5436: get_fixture_findings with `meshes` - for each setup the work
//! offset it posts, its trunnion A and B, and the stock, part and fixture
//! meshes in its work frame (the program's own coordinates), the hold a
//! setup stands on included and named by the setup it is fitted in.
//! Provenance: our own tests over the MCP fixture surface, made-up boxes.

use super::{tmp_dir, Client};
use serde_json::{json, Value};

/// A box from `lo` to `hi` as ASCII STL, twelve triangles wound outward.
fn stl(path: &std::path::Path, lo: [f64; 3], hi: [f64; 3]) {
    let v = |i: usize| [if i & 1 == 0 { lo[0] } else { hi[0] }, if i & 2 == 0 { lo[1] } else { hi[1] }, if i & 4 == 0 { lo[2] } else { hi[2] }];
    let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    let mut s = String::from("solid box\n");
    for q in quads {
        for tri in [[q[0], q[1], q[2]], [q[0], q[2], q[3]]] {
            s.push_str(" facet normal 0 0 0\n  outer loop\n");
            for i in tri {
                let p = v(i);
                s.push_str(&format!("   vertex {} {} {}\n", p[0], p[1], p[2]));
            }
            s.push_str("  endloop\n endfacet\n");
        }
    }
    s.push_str("endsolid box\n");
    std::fs::write(path, s).expect("write stl");
}

fn entry<'a>(f: &'a Value, setup: &str) -> &'a Value {
    f["workholding"].as_array().and_then(|w| w.iter().find(|e| e["setup"] == json!(setup))).unwrap_or_else(|| panic!("no {setup}: {f}"))
}

fn mesh<'a>(work: &'a Value, kind: &str, name: &str) -> &'a Value {
    work["meshes"].as_array().and_then(|m| m.iter().find(|r| r["kind"] == json!(kind) && r["name"] == json!(name)))
        .unwrap_or_else(|| panic!("no {kind} {name}: {work}"))
}

/// The span of coordinate `k` (0 x, 1 y, 2 z) over a flat triangle list.
fn span(row: &Value, k: usize) -> (f64, f64) {
    let v: Vec<f64> = row["triangles"].as_array().expect("triangles").iter().map(|n| n.as_f64().expect("a number")).collect();
    assert!(!v.is_empty() && v.len().is_multiple_of(9), "{row}");
    v.iter().skip(k).step_by(3).fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(*x), hi.max(*x)))
}

#[test]
fn workholding_lists_held_fixtures_with_meshes() {
    let dir = tmp_dir("held-workholding");
    let (part, plate) = (dir.join("part.stl"), dir.join("plate.stl"));
    stl(&part, [-30.0, -30.0, 0.0], [30.0, 30.0, 20.0]);
    stl(&plate, [-50.0, -50.0, -10.0], [50.0, 50.0, 0.0]);
    let mut c = Client::new();
    c.request("initialize", json!({ "protocolVersion": "2025-06-18" }));
    c.ok("import_model", json!({ "path": part.display().to_string(), "name": "part" }));
    c.ok("set_stock", json!({ "box": { "dx": 60.0, "dy": 60.0, "dz": 20.0 } }));
    c.ok("add_setup", json!({ "name": "A" }));
    c.ok("set_wcs", json!({ "origin": [-5.0, 0.0, 0.0] }));
    c.ok("import_model", json!({ "path": plate.display().to_string(), "name": "plate" }));
    c.ok("add_fixture", json!({ "model": "plate", "setup": "A" }));
    c.ok("add_setup", json!({ "name": "B", "datum_from": "A" }));
    c.ok("set_setup_holds_on", json!({ "setup": "B", "on": "A" }));
    c.ok("set_wcs", json!({ "origin": [10.0, 0.0, 0.0] }));
    c.ok("set_work_offset", json!({ "setup": "B", "index": 2 }));

    // Without meshes the answer is the old one, plus who each steel is fitted in.
    let plain = c.ok("get_fixture_findings", json!({}));
    let b = entry(&plain, "B");
    assert_eq!(b["fixtures"][0]["name"], json!("plate"), "{b}");
    assert_eq!(b["fixtures"][0]["held_from"], json!("A"), "{b}");
    assert!(b["work"].is_null(), "{b}");
    assert_eq!(entry(&plain, "A")["fixtures"][0]["held_from"], Value::Null);

    let f = c.ok("get_fixture_findings", json!({ "meshes": true }));
    let work = &entry(&f, "B")["work"];
    assert_eq!(work["offset"], json!("G55"), "{work}");
    assert!(work["a"].is_null() && work["b"].is_null(), "no trunnion loaded: {work}");
    // The work frame: B's work offset stands at X10 of the setup frame.
    let p = mesh(work, "fixture", "plate");
    assert_eq!(p["held_from"], json!("A"), "{p}");
    assert_eq!(span(p, 0), (-60.0, 40.0));
    assert_eq!(span(p, 2), (-10.0, 0.0));
    assert_eq!(span(mesh(work, "part", "part"), 0), (-40.0, 20.0));
    let stock = work["meshes"].as_array().and_then(|m| m.iter().find(|r| r["kind"] == json!("stock"))).expect("a stock row");
    assert!(stock["triangles"].is_array() || stock["refused"].is_string(), "{stock}");
    let a = &entry(&f, "A")["work"];
    assert_eq!(a["offset"], json!("G54"), "{a}");
    assert_eq!(span(mesh(a, "fixture", "plate"), 0), (-45.0, 55.0));
    assert!(mesh(a, "fixture", "plate")["held_from"].is_null());
    let _ = std::fs::remove_dir_all(dir);
}
