//! Per-operation spindle speed (#5172): an operation may command its own
//! speed, so one tool can finish at a higher speed and a slower feed than
//! it roughed. Blank, the operation runs its tool's speed and the program,
//! the project file and the job read are unchanged; set, only that
//! operation's section posts it, the file keeps it, the machine checks
//! judge it and name the operation's speed as the fix, cutting data lands
//! on it and leaves the shared tool alone, and a tool that turns no
//! spindle or a constant-surface-speed operation refuses one by name.
//! Provenance: our own made-up box stock and catalog tools over our own
//! commands; no outside source.
//!
//! Gate map: covers app::commands (EditOperationParams::with_rpm,
//! CreateOperation::with_own_rpm, ApplyCuttingData), app::posting
//! (own_speed, posted_rpm_of, at_op_speed, default_limit_check),
//! app::machine (check_ops), app::project (the additive key), app::mcp
//! (add_operation, edit_operation, get_job), app::setup_sheet,
//! post::machine (check_op_spindle).

use flecs_ecs::prelude::World;
use serde_json::{json, Value};

use camcraft_app::commands::{
    AddTool, ApplyCuttingData, ChangeTool, CreateOperation, EditOperationParams, GenerateOperation, History, LoadMachine,
    SetStock, SetWorkMaterial,
};
use camcraft_app::machine::Machine;
use camcraft_app::mcp::Server;
use camcraft_app::model;
use camcraft_app::operation::{retype_params, Height, OpParams, OpType, SrcRef};
use camcraft_app::post::{self, cnc};
use camcraft_app::posting;
use camcraft_app::project;
use camcraft_app::stock::StockShape;
use camcraft_app::tools::{catalog, probe_tool, Tool, ToolMaterial, TurningData, WorkMaterial};
use camcraft_app::world::new_world;

/// The catalog's 6 mm four-flute end mill, 9500 rpm.
const TOOL: &str = "EM-0600-4FL";
const MILLS: [&str; 7] = ["Fanuc", "Haas", "Siemens 840D", "Heidenhain", "Mazak", "grblHAL", "TinyG"];

fn face(cut_z: f64) -> OpParams {
    OpParams::Face {
        holes: Default::default(),
        blend_turns: false,
        blend_radius: None,
        tilt: None,
        stepover: 3.0,
        clearance_z: Height::fixed(25.0),
        cut_z: Height::fixed(cut_z),
        top_z: None,
        stepdown: None,
        feed: 1200.0,
        plunge_feed: 300.0,
        climb: true,
        picks: Default::default(),
    }
}

fn catalog_tool(name: &str) -> Tool {
    catalog().into_iter().find(|(n, _)| *n == name).map(|(_, t)| t).expect("catalog entry")
}

/// Box stock, one end mill, and two generated faces on it - Rough1 then
/// Finish1 - with Finish1 at its own `finish` speed when one is given.
fn rough_and_finish(finish: Option<f64>) -> (World, History) {
    let world = new_world();
    let mut h = History::default();
    let stock = SetStock::new(&world, StockShape::Box { dx: 60.0, dy: 60.0, dz: 20.0 }, Default::default());
    h.execute(&world, stock.expect("box stock"));
    h.execute(&world, AddTool::new(&world, TOOL, catalog_tool(TOOL)).expect("catalog tool"));
    for (name, z) in [("Rough1", 19.5), ("Finish1", 19.0)] {
        h.execute(&world, CreateOperation::new(&world, name, TOOL, SrcRef::Stock, face(z)).expect("create"));
        h.execute(&world, GenerateOperation::new(&world, name).expect("generate"));
    }
    if finish.is_some() {
        h.execute(&world, EditOperationParams::with_rpm(&world, "Finish1", finish).expect("own speed"));
    }
    (world, h)
}

fn rpm_of(world: &World, name: &str) -> Option<f64> {
    model::find_by_name(world, name).and_then(|e| model::operation_of(world, &e)).and_then(|o| o.rpm)
}

fn tool_rpm(world: &World) -> f64 {
    model::find_by_name(world, TOOL).and_then(|e| model::tool_of(world, &e)).map(|t| t.rpm).expect("tool")
}

/// Each section's `PARAM SpindleSpeed`, in program order.
fn stream_speeds(world: &World) -> Vec<f64> {
    let records = posting::stream_records(world).expect("a fresh world streams");
    records
        .iter()
        .filter_map(|r| match r {
            cnc::Record::Param { name, value } if name == "SpindleSpeed" => value.as_f64(),
            _ => None,
        })
        .collect()
}

/// Every S word a program commands, in order.
fn s_words(program: &str) -> Vec<f64> {
    program
        .split(|c: char| c.is_whitespace() || c == '*')
        .filter_map(|w| w.strip_prefix('S'))
        .filter_map(|n| n.trim_end_matches('.').parse::<f64>().ok())
        .collect()
}

fn post_with(world: &World, name: &str) -> post::PostOutput {
    let records = posting::stream_records(world).expect("streams");
    let script = posting::builtin_post_text(name).expect("a built-in");
    post::post(script, &posting::machine_value(world), &cnc::serialize(&records)).expect("the script runs")
}

fn post_file(world: &World, tag: &str) -> Result<String, String> {
    let path = std::env::temp_dir().join(format!("camcraft-5172-{tag}-{}.nc", std::process::id()));
    let _ = std::fs::remove_file(&path);
    let out = posting::post_setup(world, &path).map(|p| p.program);
    let _ = std::fs::remove_file(&path);
    out
}

fn saved(world: &World, tag: &str) -> String {
    let path = std::env::temp_dir().join(format!("camcraft-5172-{tag}-{}.json", std::process::id()));
    project::save(world, &path).expect("save");
    let text = std::fs::read_to_string(&path).expect("written");
    let _ = std::fs::remove_file(&path);
    text
}

/// Turning data that puts a turning op under constant surface speed.
const G96: TurningData = TurningData { vc: 170.0, feed_per_rev: 0.2, max_rpm: None };

/// Bar stock on a bench lathe and the catalog insert as "TN", stating
/// `turning` data (constant surface speed) or none (constant rpm, G97).
fn lathe(turning: Option<TurningData>) -> (World, History) {
    let world = new_world();
    let mut h = History::default();
    let bar = SetStock::new(&world, StockShape::Cylinder { diameter: 12.0, height: 32.0 }, Default::default());
    h.execute(&world, bar.expect("bar stock"));
    let bench = Machine { model: "Bench lathe".into(), kind: Some("lathe".into()), spindle_max: Some(4000.0), ..Default::default() };
    h.execute(&world, LoadMachine::new(&world, "lathe.mch".into(), Some(bench)).expect("lathe"));
    let insert = Tool { tool_material: Some(ToolMaterial::Carbide), turning, ..catalog_tool("TN-1600-0R8") };
    h.execute(&world, AddTool::new(&world, "TN", insert).expect("insert"));
    (world, h)
}

fn facing() -> OpParams {
    OpParams::Facing {
        tolerance: 0.05,
        clearance_z: Height::fixed(40.0),
        top_z: Height::fixed(32.0),
        bottom_z: Height::fixed(31.0),
        stepdown: 0.5,
        feed: 150.0,
        plunge_feed: 80.0,
        picks: Default::default(),
    }
}

#[test]
fn a_blank_speed_runs_the_tools_and_writes_no_key() {
    let (world, _h) = rough_and_finish(None);
    assert_eq!((rpm_of(&world, "Rough1"), rpm_of(&world, "Finish1")), (None, None));
    assert_eq!(stream_speeds(&world), vec![9500.0, 9500.0], "both sections run the tool's speed");
    let (own, _h2) = rough_and_finish(Some(6000.0));
    let (blank, set) = (saved(&world, "blank"), saved(&own, "own"));
    assert_eq!(set.matches("\"rpm\"").count(), blank.matches("\"rpm\"").count() + 1, "only the set op writes the key");
    // Set, then cleared: the file is the blank one again.
    let (cleared, mut h3) = rough_and_finish(Some(6000.0));
    h3.execute(&cleared, EditOperationParams::with_rpm(&cleared, "Finish1", None).expect("clear"));
    assert_eq!(saved(&cleared, "cleared").matches("\"rpm\"").count(), blank.matches("\"rpm\"").count());
}

#[test]
fn an_own_speed_posts_in_its_section_only_and_the_tool_keeps_its_speed() {
    let (world, _h) = rough_and_finish(Some(6000.0));
    assert_eq!(stream_speeds(&world), vec![9500.0, 6000.0]);
    assert_eq!((tool_rpm(&world), rpm_of(&world, "Rough1")), (9500.0, None));
    for name in MILLS {
        let out = post_with(&world, name);
        assert!(out.warnings.is_empty(), "{name}: {:?}", out.warnings);
        let s = s_words(&out.program);
        let last_rough = s.iter().rposition(|v| *v == 9500.0).unwrap_or_else(|| panic!("{name}: S9500: {}", out.program));
        let finish = s.iter().position(|v| *v == 6000.0).unwrap_or_else(|| panic!("{name}: S6000: {}", out.program));
        assert!(last_rough < finish, "{name}: the rough runs 9500, then the finish 6000, on one tool: {s:?}");
    }
}

#[test]
fn the_speed_is_one_undo_step_and_keeps_the_toolpath() {
    let (world, mut h) = rough_and_finish(None);
    let e = model::find_by_name(&world, "Finish1").expect("op");
    let stamp = model::operation_of(&world, &e).expect("op").stamp;
    assert!(stamp.is_some(), "generated");
    h.execute(&world, EditOperationParams::with_rpm(&world, "Finish1", Some(12000.0)).expect("edit"));
    assert_eq!(rpm_of(&world, "Finish1"), Some(12000.0));
    assert_eq!(model::operation_of(&world, &e).expect("op").stamp, stamp, "a speed shapes no toolpath");
    h.undo(&world);
    assert_eq!(rpm_of(&world, "Finish1"), None, "undo runs the tool's speed again");
    h.redo(&world);
    assert_eq!(rpm_of(&world, "Finish1"), Some(12000.0));
}

#[test]
fn a_bad_speed_a_spindleless_tool_and_constant_surface_speed_are_refused_by_name() {
    let (world, mut h) = rough_and_finish(None);
    for bad in [0.0, -5.0, f64::NAN, f64::INFINITY] {
        let err = EditOperationParams::with_rpm(&world, "Finish1", Some(bad)).err().map(|e| e.to_string()).unwrap_or_default();
        assert!(err.contains("must be over 0"), "{bad}: {err}");
    }
    assert!(EditOperationParams::with_rpm(&world, "Nope", Some(6000.0)).is_err(), "an unknown operation");
    // A probe is never spun.
    h.execute(&world, AddTool::new(&world, "PROBE-4", probe_tool(4.0, 30.0)).expect("probe"));
    let probe = retype_params(&face(19.5), OpType::Probe as usize);
    let err = CreateOperation::new(&world, "Probe1", "PROBE-4", SrcRef::Stock, probe)
        .and_then(|c| c.with_own_rpm(&world, Some(1000.0)))
        .err()
        .map(|e| e.to_string())
        .unwrap_or_default();
    assert!(err.contains("turns no spindle"), "{err}");
    // A turning op on a tool with turning data runs G96: the diameter sets the speed.
    let (lathe_world, _lh) = lathe(Some(G96));
    let err = CreateOperation::new(&lathe_world, "Turn1", "TN", SrcRef::Stock, facing())
        .and_then(|c| c.with_own_rpm(&lathe_world, Some(1000.0)))
        .err()
        .map(|e| e.to_string())
        .unwrap_or_default();
    assert!(err.contains("constant surface speed"), "{err}");
}

#[test]
fn constant_surface_speed_takes_over_from_an_own_speed() {
    let (world, mut h) = lathe(None);
    let turn = CreateOperation::new(&world, "Turn1", "TN", SrcRef::Stock, facing()).and_then(|c| c.with_own_rpm(&world, Some(1000.0)));
    h.execute(&world, turn.expect("a constant-rpm turning op takes its own speed"));
    assert_eq!(rpm_of(&world, "Turn1"), Some(1000.0));
    // Cutting data gives the tool turning data: G96, and the own speed goes.
    h.execute(&world, SetWorkMaterial::new(&world, Some(WorkMaterial::MildSteel)).expect("material"));
    let cmd = ApplyCuttingData::new(&world, "Turn1").expect("a suggestion");
    assert!(cmd.suggestion().turning.is_some(), "a turning suggestion");
    h.execute(&world, cmd);
    assert_eq!(rpm_of(&world, "Turn1"), None, "the diameter sets the speed now");
    h.undo(&world);
    assert_eq!(rpm_of(&world, "Turn1"), Some(1000.0), "one undo puts it back");
    // Turning data given by hand leaves the number in place; the program ignores it.
    let tool = |w: &World| model::find_by_name(w, "TN").and_then(|e| model::tool_of(w, &e)).expect("tool");
    h.execute(&world, ChangeTool::new(&world, "TN", Tool { turning: Some(G96), ..tool(&world) }).expect("turning data"));
    let op = model::find_by_name(&world, "Turn1").and_then(|e| model::operation_of(&world, &e)).expect("op");
    assert_eq!(posting::own_speed(&op, &tool(&world)), None);
    assert_eq!(posting::posted_rpm_of(&op, &tool(&world)), tool(&world).rpm);
}

#[test]
fn the_machine_judges_the_speed_the_program_commands() {
    // No machine mounted: the default machine's 12000 judges the finish's own 15000.
    let (world, _h) = rough_and_finish(Some(15000.0));
    let err = post_file(&world, "over").expect_err("15000 is over the default machine's 12000");
    assert!(
        err.contains(
            "Finish1: tool EM-0600-4FL runs 15000 rpm, above the machine's 12000 - set the operation's own speed (edit_operation rpm) or apply_cutting_data"
        ),
        "{err}"
    );
    assert!(!err.contains("Rough1:"), "the rough runs the tool's 9500: {err}");
    // A tool over the limit that no section runs at: the post goes.
    let (world, mut h) = rough_and_finish(Some(9000.0));
    h.execute(&world, EditOperationParams::with_rpm(&world, "Rough1", Some(8000.0)).expect("rough's own"));
    h.execute(&world, ChangeTool::new(&world, TOOL, Tool { rpm: 15000.0, ..catalog_tool(TOOL) }).expect("faster tool"));
    let program = post_file(&world, "under").expect("every section runs under the limit");
    assert!(program.contains("S8000") && program.contains("S9000") && !program.contains("S15000"), "{program}");
    // A mounted machine's own range, by the same rule.
    let slow = Machine { model: "Slow".into(), spindle_max: Some(8500.0), ..Default::default() };
    h.execute(&world, LoadMachine::new(&world, "slow.mch".into(), Some(slow)).expect("mount"));
    let err = post_file(&world, "mounted").expect_err("9000 is over 8500");
    assert!(err.contains("Finish1: tool EM-0600-4FL runs 9000 rpm, above the machine's 8500 - set the operation's own speed"), "{err}");
    assert!(!err.contains("Rough1:"), "{err}");
}

#[test]
fn cutting_data_lands_on_an_own_speed_and_leaves_the_tool() {
    let (world, mut h) = rough_and_finish(Some(7000.0));
    h.execute(&world, SetWorkMaterial::new(&world, Some(WorkMaterial::MildSteel)).expect("material"));
    let cmd = ApplyCuttingData::new(&world, "Finish1").expect("a suggestion");
    let rpm = cmd.suggestion().rpm;
    assert!(rpm != 7000.0 && rpm != 9500.0, "a distinct suggestion: {rpm}");
    h.execute(&world, cmd);
    assert_eq!(rpm_of(&world, "Finish1"), Some(rpm), "the op that runs its own speed takes it");
    assert_eq!((tool_rpm(&world), rpm_of(&world, "Rough1")), (9500.0, None), "the shared tool and the rough are untouched");
    h.undo(&world);
    assert_eq!(rpm_of(&world, "Finish1"), Some(7000.0), "one undo puts it back");
}

#[test]
fn the_file_keeps_an_own_speed_and_refuses_a_bad_one() {
    let (world, _h) = rough_and_finish(Some(6000.0));
    let text = saved(&world, "keep");
    assert!(text.contains("\"rpm\": 6000.0"), "{text}");
    let back = new_world();
    project::open(&back, &text).expect("reopen");
    assert_eq!((rpm_of(&back, "Rough1"), rpm_of(&back, "Finish1")), (None, Some(6000.0)));
    let bad = text.replace("\"rpm\": 6000.0", "\"rpm\": -1.0");
    let err = project::open(&new_world(), &bad).err().map(|e| e.to_string()).unwrap_or_default();
    assert!(err.contains("operation spindle speed -1 rpm must be over 0"), "{err}");
}

#[test]
fn the_setup_sheet_says_an_own_speed_under_its_row() {
    let (world, _h) = rough_and_finish(Some(6000.0));
    let sheet = camcraft_app::setup_sheet::render(&world, None).expect("a sheet");
    assert_eq!(sheet.matches("own spindle speed").count(), 1, "{sheet}");
    assert!(sheet.contains("own spindle speed 6000 rpm"), "{sheet}");
}

struct Client {
    server: Server,
    next: i64,
}

impl Client {
    fn call(&mut self, name: &str, args: Value) -> (bool, Value) {
        let id = self.next;
        self.next += 1;
        let msg = json!({ "jsonrpc": "2.0", "id": id, "method": "tools/call", "params": { "name": name, "arguments": args } });
        let reply = self.server.handle(&msg).expect("a request gets a response");
        let result = &reply["result"];
        let is_err = result["isError"] == json!(true);
        (is_err, if is_err { result["content"][0]["text"].clone() } else { result["structuredContent"].clone() })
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

    fn rpm(&mut self, op: &str) -> Value {
        let job = self.ok("get_job", json!({}));
        let ops = job["operations"].as_array().cloned().unwrap_or_default();
        ops.iter().find(|o| o["name"] == json!(op)).map_or(Value::Null, |o| o["rpm"].clone())
    }
}

#[test]
fn mcp_sets_and_clears_an_own_speed_in_the_params_patch() {
    let mut c = Client { server: Server::new(), next: 1 };
    c.ok("set_stock", json!({ "box": { "dx": 40.0, "dy": 40.0, "dz": 20.0 } }));
    c.ok("add_tool", json!({ "catalog": TOOL }));
    c.ok("add_operation", json!({ "kind": "face", "tool": TOOL, "name": "F1" }));
    assert_eq!(c.rpm("F1"), Value::Null, "blank: the job read names no speed");
    c.ok("add_operation", json!({ "kind": "face", "tool": TOOL, "name": "F2", "params": { "rpm": 6000.0 } }));
    assert_eq!(c.rpm("F2"), json!(6000.0));
    let r = c.ok("edit_operation", json!({ "name": "F1", "params": { "rpm": 7000.0 } }));
    assert_eq!(r["rpm"], json!(7000.0), "{r}");
    assert_eq!(c.rpm("F1"), json!(7000.0));
    let r = c.ok("edit_operation", json!({ "name": "F1", "params": { "stepover": 2.0, "rpm": 8000.0 } }));
    assert_eq!(r["rpm"], json!(8000.0), "a speed rides a parameter edit: {r}");
    c.ok("edit_operation", json!({ "name": "F1", "params": { "rpm": null } }));
    assert_eq!(c.rpm("F1"), Value::Null, "null runs the tool's speed again");
    assert!(c.refused("edit_operation", json!({ "name": "F2", "params": { "rpm": "fast" } })).contains("rpm"));
    assert!(c.refused("edit_operation", json!({ "name": "F2", "params": { "rpm": 0 } })).contains("must be over 0"));
    assert_eq!(c.rpm("F2"), json!(6000.0), "a refusal changes nothing");
}
