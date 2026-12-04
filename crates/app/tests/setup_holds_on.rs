//! A setup that holds the part on another setup's hardware (`holds_on`):
//! the machine turns the part - a trunnion or rotary index - and nobody
//! re-clamps it, so the hold is described once, on the setup it names.
//! Stored, saved, set undoably, and refused by name.
//!
//! Provenance: our own fixtures over our own commands; made-up parts only.
//!
//! Gate map: covers app::setup_hold, app::commands (setup, setup_delete,
//! setup_holds_on), app::project (entity, setup_links, apply, wire),
//! app::mcp (setup_tools), app::schema.

use flecs_ecs::prelude::World;

use camcraft_app::commands::{CreateSetup, DeleteSetup, History, SetSetupHoldsOn, SetSetupMachine, SetStock};
use camcraft_app::machine::Machine;
use camcraft_app::stock::StockShape;
use camcraft_app::world::new_world;
use camcraft_app::{project, setup_hold};

/// A 60 x 60 x 20 box stock and the named setups, in order.
fn doc(names: &[&str]) -> (World, History) {
    let world = new_world();
    let mut h = History::default();
    let stock = SetStock::new(&world, StockShape::Box { dx: 60.0, dy: 60.0, dz: 20.0 }, Default::default());
    h.execute(&world, stock.expect("box stock"));
    for n in names {
        h.execute(&world, CreateSetup::new(&world, Some(n), None).expect("setup"));
    }
    (world, h)
}

fn hold(world: &World, h: &mut History, setup: &str, on: &str) {
    h.execute(world, SetSetupHoldsOn::new(world, setup, Some(on.to_owned())).expect("holds on"));
}

fn tmp(tag: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("camcraft-holds-on-{tag}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("temp dir");
    dir
}

#[test]
fn holds_on_round_trips_and_undoes() {
    let (world, mut h) = doc(&["A", "B"]);
    hold(&world, &mut h, "B", "A");
    assert_eq!(setup_hold::stored(&world, "B").as_deref(), Some("A"));
    let dir = tmp("rt");
    let path = dir.join("doc.camproj");
    project::save(&world, &path).expect("save");
    let text = std::fs::read_to_string(&path).expect("read");
    assert!(text.contains("\"holds_on\": \"A\""), "{text}");
    let w = new_world();
    project::open(&w, &text).expect("open");
    assert_eq!(setup_hold::stored(&w, "B").as_deref(), Some("A"));
    assert!(h.undo(&world));
    assert_eq!(setup_hold::stored(&world, "B"), None);
    assert!(h.redo(&world));
    assert_eq!(setup_hold::stored(&world, "B").as_deref(), Some("A"));
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn untouched_document_writes_no_holds_on_key() {
    let (world, _h) = doc(&["A", "B"]);
    let dir = tmp("untouched");
    let path = dir.join("doc.camproj");
    project::save(&world, &path).expect("save");
    let text = std::fs::read_to_string(&path).expect("read");
    assert!(!text.contains("holds_on"), "an untouched document writes no key");
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn root_follows_the_chain() {
    let (world, mut h) = doc(&["A", "B", "C"]);
    hold(&world, &mut h, "B", "A");
    hold(&world, &mut h, "C", "B");
    assert_eq!(setup_hold::root(&world, "C"), "A");
    assert_eq!(setup_hold::root(&world, "B"), "A");
    assert_eq!(setup_hold::root(&world, "A"), "A");
}

#[test]
fn clearing_holds_on_is_undoable() {
    let (world, mut h) = doc(&["A", "B"]);
    hold(&world, &mut h, "B", "A");
    h.execute(&world, SetSetupHoldsOn::new(&world, "B", None).expect("clear"));
    assert_eq!(setup_hold::stored(&world, "B"), None);
    assert!(h.undo(&world));
    assert_eq!(setup_hold::stored(&world, "B").as_deref(), Some("A"));
}

#[test]
fn refusals_name_the_reason() {
    let (world, mut h) = doc(&["A", "B"]);
    let why = |s: &str, on: &str| match SetSetupHoldsOn::new(&world, s, Some(on.to_owned())) {
        Ok(_) => panic!("'{s}' on '{on}' must be refused"),
        Err(e) => e.to_string(),
    };
    let own = why("B", "B");
    assert!(own.contains("'B'") && own.contains("itself"), "{own}");
    let unknown = why("B", "nope");
    assert!(unknown.contains("nope"), "{unknown}");
    assert!(SetSetupHoldsOn::new(&world, "nope", Some("A".into())).is_err(), "an unknown setup is refused");
    hold(&world, &mut h, "B", "A");
    let looped = why("A", "B");
    assert!(looped.contains("'A'") && looped.contains("'B'"), "{looped}");
    let (world2, mut h2) = doc(&["A", "B"]);
    let other2 = SetSetupMachine::new(&world2, "B", Some(("other.mch".into(), Some(Machine::default())))).expect("mount");
    h2.execute(&world2, other2);
    let machine = match SetSetupHoldsOn::new(&world2, "B", Some("A".into())) {
        Ok(_) => panic!("a hold across machines must be refused"),
        Err(e) => e.to_string(),
    };
    assert!(machine.contains("'A'") && machine.contains("'B'") && machine.contains("machine"), "{machine}");
}

#[test]
fn delete_refused_while_held_on() {
    let (world, mut h) = doc(&["A", "B"]);
    hold(&world, &mut h, "B", "A");
    let why = match DeleteSetup::new(&world, "A") {
        Ok(_) => panic!("deleting the hold B stands on must be refused"),
        Err(e) => e.to_string(),
    };
    assert!(why.contains("'B'") && why.contains("'A'"), "{why}");
}

#[test]
fn the_mcp_tool_sets_clears_and_refuses_by_name() {
    use serde_json::{json, Value};
    let (world, _h) = doc(&["A", "B"]);
    let dir = tmp("mcp");
    let file = dir.join("job.camproj");
    project::save(&world, &file).expect("save");
    let mut server = camcraft_app::mcp::Server::new();
    let mut id = 0;
    let mut send = |method: &str, params: Value| {
        id += 1;
        server.handle(&json!({ "jsonrpc": "2.0", "id": id, "method": method, "params": params })).expect("a response")
    };
    send("initialize", json!({ "protocolVersion": "2025-06-18" }));
    let mut call = |name: &str, args: Value| {
        let reply = send("tools/call", json!({ "name": name, "arguments": args }));
        let r = &reply["result"];
        assert!(r.is_object(), "tools/call answers with a result: {reply}");
        let refused = r["isError"] == json!(true);
        (refused, if refused { r["content"][0]["text"].clone() } else { r["structuredContent"].clone() })
    };
    let (refused, body) = call("open_project", json!({ "path": file.to_string_lossy() }));
    assert!(!refused, "{body}");
    let (refused, body) = call("set_setup_holds_on", json!({ "setup": "B", "on": "A" }));
    assert!(!refused, "{body}");
    assert_eq!(body["holds_on"], json!("A"), "{body}");
    assert_eq!(body["root"], json!("A"), "{body}");
    let (refused, body) = call("set_setup_holds_on", json!({ "setup": "A", "on": "B" }));
    assert!(refused, "a loop of holds is refused: {body}");
    assert!(body.as_str().is_some_and(|t| t.contains("'A'") && t.contains("'B'")), "{body}");
    let (refused, body) = call("set_setup_holds_on", json!({ "setup": "B", "on": null }));
    assert!(!refused, "{body}");
    assert_eq!(body["holds_on"], Value::Null, "{body}");
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn a_file_holding_on_no_setup_is_refused_by_name() {
    let (world, mut h) = doc(&["A", "B"]);
    hold(&world, &mut h, "B", "A");
    let dir = tmp("corrupt");
    let path = dir.join("doc.camproj");
    project::save(&world, &path).expect("save");
    let text = std::fs::read_to_string(&path).expect("read");
    let gone = text.replace("\"holds_on\": \"A\"", "\"holds_on\": \"gone\"");
    let why = project::open(&new_world(), &gone).expect_err("a hold on no setup is a corrupt file");
    assert!(format!("{why}").contains("'B' holds the part on 'gone'"), "{why}");
    let own = text.replace("\"holds_on\": \"A\"", "\"holds_on\": \"B\"");
    assert!(project::open(&new_world(), &own).is_err(), "a setup held on itself is a corrupt file");
    let _ = std::fs::remove_dir_all(dir);
}
