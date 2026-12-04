//! #5436: a strap clamp in one call - the strap, the stud, the washer and
//! the nut as four fixtures, the stud drawn full height so every check sees the
//! steel that stands above the strap. Driven in-process over the MCP
//! server's JSON-RPC handler.
//! Provenance: plain strap-clamp practice; made-up sizes only.
//!
//! Gate map (#5436): covers app::mcp::clamp_tools,
//! app::commands::profile_fixture.

use camcraft_app::mcp::Server;
use serde_json::{Value, json};

struct Client {
    server: Server,
    next: i64,
}

impl Client {
    fn new() -> Self {
        let mut c = Self { server: Server::new(), next: 1 };
        c.request("initialize", json!({ "protocolVersion": "2025-06-18" }));
        c
    }

    fn request(&mut self, method: &str, params: Value) -> Value {
        let id = self.next;
        self.next += 1;
        let msg = json!({ "jsonrpc": "2.0", "id": id, "method": method, "params": params });
        self.server.handle(&msg).expect("a request gets a response")
    }

    fn call(&mut self, name: &str, args: Value) -> (bool, Value) {
        let reply = self.request("tools/call", json!({ "name": name, "arguments": args }));
        let result = &reply["result"];
        assert!(result.is_object(), "tools/call answers with a result: {reply}");
        let is_err = result["isError"] == json!(true);
        let body = if is_err { result["content"][0]["text"].clone() } else { result["structuredContent"].clone() };
        (is_err, body)
    }

    fn ok(&mut self, name: &str, args: Value) -> Value {
        let (err, body) = self.call(name, args);
        assert!(!err, "{name} refused: {body}");
        body
    }

    fn refused(&mut self, name: &str, args: Value) -> String {
        let (err, body) = self.call(name, args);
        assert!(err, "{name} should have refused, got {body}");
        body.as_str().unwrap_or_default().to_owned()
    }

    /// Every fixture's name and box, by name.
    fn fixtures(&mut self) -> Vec<(String, [f64; 3], [f64; 3])> {
        let f = self.ok("get_fixture_findings", json!({}));
        let rows = f["workholding"][0]["fixtures"].as_array().cloned().unwrap_or_default();
        let v3 = |v: &Value| [0, 1, 2].map(|i| v[i].as_f64().unwrap_or(f64::NAN));
        let mut out: Vec<_> = rows
            .iter()
            .map(|r| (r["name"].as_str().unwrap_or_default().to_owned(), v3(&r["bounds"]["min"]), v3(&r["bounds"]["max"])))
            .collect();
        out.sort_by(|a, b| a.0.cmp(&b.0));
        out
    }
}

/// The stud at (0, -40) on a plate at Z -10, the nose on the part at
/// (0, -20), Z 20: the defaults give a 16 stud, a 25 x 16 strap, a 30 heel,
/// a 32 x 3.7 washer and a 16 nut.
fn clamp() -> Value {
    json!({ "name": "C1", "stud": [0.0, -40.0], "base_z": -10.0, "nose": [0.0, -20.0], "nose_z": 20.0 })
}

fn near(got: [f64; 3], want: [f64; 3], what: &str) {
    assert!(got.iter().zip(want).all(|(g, w)| (g - w).abs() < 1e-9), "{what}: {got:?} vs {want:?}");
}

#[test]
fn strap_clamp_is_four_fixtures() {
    let mut c = Client::new();
    let out = c.ok("add_strap_clamp", clamp());
    assert_eq!(out["fixtures"], json!(["C1 strap", "C1 stud", "C1 washer", "C1 nut"]), "{out}");
    let names: Vec<String> = c.fixtures().into_iter().map(|f| f.0).collect();
    assert_eq!(names, ["C1 nut", "C1 strap", "C1 stud", "C1 washer"]);
    // One undo takes the whole clamp away.
    c.ok("undo", json!({}));
    assert!(c.fixtures().is_empty(), "one undo step");
}

#[test]
fn stud_stands_full_height() {
    let mut c = Client::new();
    c.ok("add_strap_clamp", clamp());
    let stud = c.fixtures().into_iter().find(|f| f.0 == "C1 stud").expect("the stud");
    // From the plate to 10 above the nut: 20 + 16 + 3.7 + 16 + 10.
    assert!((stud.1[2] + 10.0).abs() < 1e-9 && (stud.2[2] - 65.7).abs() < 1e-9, "{stud:?}");
    // A 32-gon round the 16 stud: never inside its circle.
    assert!(stud.1[0] <= -8.0 && stud.2[0] >= 8.0 && stud.2[0] < 8.1, "{stud:?}");
    let mut c = Client::new();
    let mut tall = clamp();
    tall["stud_top_z"] = json!(80.0);
    c.ok("add_strap_clamp", tall);
    let stud = c.fixtures().into_iter().find(|f| f.0 == "C1 stud").expect("the stud");
    assert!((stud.2[2] - 80.0).abs() < 1e-9, "{stud:?}");
}

#[test]
fn strap_reaches_the_nose() {
    let mut c = Client::new();
    c.ok("add_strap_clamp", clamp());
    let f = c.fixtures();
    // From the nose back past the stud by the heel, 25 wide, 16 thick.
    near(f[1].1, [-12.5, -70.0, 20.0], "strap min");
    near(f[1].2, [12.5, -20.0, 36.0], "strap max");
    // The washer sits on the strap over the stud, 2 x the stud across and
    // 0.2 x it + 0.5 thick; the nut on the washer, as tall as the stud is
    // across, round through the corners of a nut 1.7 x the stud across
    // flats, so it holds at any turn.
    let (nut, washer) = (&f[0], &f[3]);
    assert!((washer.1[2] - 36.0).abs() < 1e-9 && (washer.2[2] - 39.7).abs() < 1e-9, "{washer:?}");
    assert!((nut.1[2] - 39.7).abs() < 1e-9 && (nut.2[2] - 55.7).abs() < 1e-9, "{nut:?}");
    for (part, r) in [(nut, 13.6 / (std::f64::consts::PI / 6.0).cos()), (washer, 16.0)] {
        assert!(((part.1[0] + part.2[0]) * 0.5).abs() < 1e-9 && ((part.1[1] + part.2[1]) * 0.5 + 40.0).abs() < 1e-9, "{part:?}");
        let across = (part.2[0] - part.1[0]).min(part.2[1] - part.1[1]);
        assert!(across >= 2.0 * r - 1e-9 && across < 2.0 * r * 1.01, "{part:?}: {across} across, the circle {}", 2.0 * r);
    }
}

#[test]
fn clamp_refusals() {
    let mut c = Client::new();
    let with = |k: &str, v: Value| {
        let mut a = clamp();
        a[k] = v;
        a
    };
    let cases = [
        (with("nose", json!([0.0, -40.0])), "the nose is on the stud"),
        (with("base_z", json!(20.0)), "the stud's base must be under the nose"),
        (with("stud_d", json!(0.0)), "\"stud_d\" must be a size over 0"),
        (with("heel", json!(-5.0)), "\"heel\" must be a size over 0"),
        (with("washer_t", json!(0.0)), "\"washer_t\" must be a size over 0"),
        (with("stud_top_z", json!(40.0)), "under the nut's top"),
    ];
    for (args, want) in cases {
        let why = c.refused("add_strap_clamp", args);
        assert!(why.contains(want), "{why}");
    }
    assert!(c.fixtures().is_empty(), "a refusal adds nothing");
    c.ok("add_strap_clamp", clamp());
    let why = c.refused("add_strap_clamp", clamp());
    assert!(why.contains("'C1 strap' already exists"), "{why}");
}

/// The defaults never draw the nut or washer smaller than a plain ISO 4032
/// nut on an ISO 7089 washer, M5 to M30: (d, nut across flats s, nut
/// height m, washer diameter d2, washer thickness h).
#[test]
fn defaults_hold_an_iso_nut_and_washer() {
    let iso = [
        (5.0, 8.0, 4.7, 10.0, 1.0),
        (6.0, 10.0, 5.2, 12.0, 1.6),
        (8.0, 13.0, 6.8, 16.0, 1.6),
        (10.0, 16.0, 8.4, 20.0, 2.0),
        (12.0, 18.0, 10.8, 24.0, 2.5),
        (16.0, 24.0, 14.8, 30.0, 3.0),
        (20.0, 30.0, 18.0, 37.0, 3.0),
        (24.0, 36.0, 21.5, 44.0, 4.0),
        (30.0, 46.0, 25.6, 56.0, 4.0),
    ];
    for (d, s, m, d2, h) in iso {
        let mut c = Client::new();
        let mut a = clamp();
        a["stud_d"] = json!(d);
        a["stud"] = json!([0.0, -60.0]);
        a["strap_width"] = json!(2.0 * d);
        c.ok("add_strap_clamp", a);
        let f = c.fixtures();
        let (nut, washer) = (&f[0], &f[3]);
        let across = |b: &(String, [f64; 3], [f64; 3])| (b.2[0] - b.1[0]).min(b.2[1] - b.1[1]);
        assert!(washer.2[2] - washer.1[2] >= h - 1e-9 && across(washer) >= d2 - 1e-9, "M{d} washer {washer:?}");
        assert!(nut.2[2] - nut.1[2] >= m - 1e-9, "M{d} nut height {nut:?}");
        assert!(across(nut) >= s / (std::f64::consts::PI / 6.0).cos() - 1e-9, "M{d} nut corners {nut:?}");
    }
}
