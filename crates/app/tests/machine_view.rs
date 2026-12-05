//! The machine Simulate plays on, kept with the project: its machine and job files stated as one undo step, saved and
//! opened with the project (an older project, or one that names none, opens with none), and every refusal named -
//! through the command and over MCP.
//!
//! Gate map (M4.4): covers app::commands::SetMachineView, app::machine_play (view_of, view_set), app::project,
//! app::mcp::setup_tools (set_machine_view).

use std::path::PathBuf;

use camcraft_app::commands::{History, SetMachineView};
use camcraft_app::machine_play::view_of;
use camcraft_app::mcp::Server;
use camcraft_app::schema::MachineView;
use camcraft_app::world::new_world;
use serde_json::{Value, json};

/// A folder holding a machine file and a job file (their contents are not read here), canonical paths.
fn files(tag: &str) -> (PathBuf, PathBuf) {
    let dir = std::env::temp_dir().join(format!("camcraft-machine-view-{tag}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("folder");
    let (m, j) = (dir.join("mill.mch"), dir.join("job.json"));
    std::fs::write(&m, "{}").expect("machine file");
    std::fs::write(&j, "{}").expect("job file");
    (m.canonicalize().expect("machine"), j.canonicalize().expect("job"))
}

fn view(m: &std::path::Path, j: &std::path::Path) -> MachineView {
    MachineView { machine: m.to_string_lossy().into_owned(), job: j.to_string_lossy().into_owned() }
}

#[test]
fn the_machine_view_is_one_undo_step_and_rides_the_project_file() {
    let (m, j) = files("undo");
    let dir = m.parent().expect("folder").to_owned();
    let world = new_world();
    let mut history = History::default();
    assert_eq!(view_of(&world), None, "a new project names no machine");
    let err = SetMachineView::new(&world, None).err().expect("nothing to clear").to_string();
    assert!(err.contains("no machine to clear"), "{err}");
    // A relative spelling lands absolute: the project keeps where the files are.
    let rel = dir.join(".").join("mill.mch");
    history.execute(&world, SetMachineView::new(&world, Some((&rel, &j))).expect("set"));
    assert_eq!(view_of(&world), Some(view(&m, &j)));
    let err = SetMachineView::new(&world, Some((&m, &j))).err().expect("the same files").to_string();
    assert!(err.contains("already names those files"), "{err}");
    let err = SetMachineView::new(&world, Some((&dir.join("gone.mch"), &j))).err().expect("a missing file").to_string();
    assert!(err.contains("the machine file") && err.contains("gone.mch") && err.contains("cannot be read"), "{err}");
    history.undo(&world);
    assert_eq!(view_of(&world), None, "undo takes it back");
    history.redo(&world);
    assert_eq!(view_of(&world), Some(view(&m, &j)));

    let path = dir.join("project.camproj");
    camcraft_app::project::save(&world, &path).expect("save");
    let text = std::fs::read_to_string(&path).expect("written");
    assert!(text.contains("\"machine_view\""), "{text}");
    let back = new_world();
    camcraft_app::project::load(&back, &path).expect("load");
    assert_eq!(view_of(&back), Some(view(&m, &j)), "the project opens with its machine");

    // Cleared, the file carries no key; opening a project that names none clears the one in hand (the units law).
    history.execute(&world, SetMachineView::new(&world, None).expect("clear"));
    camcraft_app::project::save(&world, &path).expect("save");
    assert!(!std::fs::read_to_string(&path).expect("written").contains("machine_view"));
    camcraft_app::project::load(&back, &path).expect("load");
    assert_eq!(view_of(&back), None, "opening a project without one leaves none");
    let _ = std::fs::remove_dir_all(&dir);
}

fn call(server: &mut Server, id: i64, name: &str, args: Value) -> (bool, Value) {
    let msg = json!({ "jsonrpc": "2.0", "id": id, "method": "tools/call", "params": { "name": name, "arguments": args } });
    let reply = server.handle(&msg).expect("a response");
    let result = &reply["result"];
    let is_err = result["isError"] == json!(true);
    (is_err, if is_err { result["content"][0]["text"].clone() } else { result["structuredContent"].clone() })
}

#[test]
fn set_machine_view_over_mcp_names_the_files_and_refuses_by_name() {
    let (m, j) = files("mcp");
    let mut server = Server::new();
    let _ = server.handle(&json!({ "jsonrpc": "2.0", "id": 0, "method": "initialize", "params": { "protocolVersion": "2025-06-18" } }));
    let (ms, js) = (m.to_string_lossy().into_owned(), j.to_string_lossy().into_owned());
    for args in [json!({}), json!({ "machine": ms }), json!({ "machine": ms, "job": js, "clear": true })] {
        let (err, body) = call(&mut server, 1, "set_machine_view", args.clone());
        assert!(err && body.as_str().is_some_and(|b| b.contains("\"clear\": true")), "{args}: {body}");
    }
    let (err, body) = call(&mut server, 2, "set_machine_view", json!({ "machine": ms, "job": js }));
    assert!(!err, "{body}");
    assert_eq!(body, json!({ "machine": ms, "job": js }));
    let (err, body) = call(&mut server, 3, "set_machine_view", json!({ "machine": ms, "job": js }));
    assert!(err && body.as_str().is_some_and(|b| b.contains("already names")), "{body}");
    let (err, body) = call(&mut server, 4, "set_machine_view", json!({ "clear": true }));
    assert!(!err && body == json!({ "machine": null, "job": null }), "{body}");
    let _ = std::fs::remove_dir_all(m.parent().expect("folder"));
}


/// The scene a program is played on carries the job file's fixture hardware beside the document's own bodies: a
/// plate and a bolt the job states stand on the table.
#[test]
fn the_scene_stands_the_job_files_hardware_on_the_machine() {
    let toy = camcraft_machine::toy::Toy::new("job-hardware").expect("the toy machine");
    let job = toy.0.join("job.json");
    let text = json!({
        "G54": { "X": 100.0, "Y": 50.0, "Z": -300.0 },
        "trunnion": { "wcs": "G54" },
        "fixture_hardware": [
            { "name": "the plate", "wcs": "G54", "seat_work_z_mm": -20.0, "head_k_mm": 20.0,
              "boxes": [{ "x": [-50.0, 50.0], "y": [-30.0, 30.0] }] },
            { "name": "a bolt", "wcs": "G54", "seat_work_z_mm": 0.0, "head_k_mm": 8.0, "at": [[40.0, 20.0]], "head_d_mm": 13.0 },
            { "name": "a clamp left off", "wcs": "G54", "present": false, "seat_work_z_mm": 0.0, "head_k_mm": 30.0,
              "boxes": [{ "x": [0.0, 10.0], "y": [0.0, 10.0] }] }
        ]
    });
    std::fs::write(&job, text.to_string()).expect("job file");
    let world = new_world();
    let (scene, _) = camcraft_app::machine_check::scene_of(&world, &toy.mch(), &job, None).expect("the scene");
    let fixtures: Vec<&str> = scene
        .bodies
        .iter()
        .filter(|b| matches!(b.role, camcraft_machine::scene::Role::Fixture))
        .map(|b| b.name.as_str())
        .collect();
    assert_eq!(fixtures, ["the plate", "a bolt"], "the job's fitted hardware stands in the scene");
    assert!(scene.notes.iter().any(|n| n.contains("a clamp left off") && n.contains("not fitted")), "{:?}", scene.notes);
}

/// What stands where one setup holds the part is carried to where another holds it: a point of the part, seen in a
/// turned setup, lands where the as-modelled setup has it, and the other way round.
#[test]
fn a_turned_setups_point_is_carried_to_where_another_setup_holds_the_part() {
    use camcraft_app::commands::{AlignPartToSetup, CreateSetup, ImportModel};
    use camcraft_app::geometry::{Mesh, Point3, cube, transform_point};
    use camcraft_app::setup_align;
    let world = new_world();
    let mut h = History::default();
    let block = cube(Point3::new(-5.0, -5.0, 0.0), Point3::new(5.0, 5.0, 10.0)).facets.to_vec();
    h.execute(&world, ImportModel::from_mesh("part", Mesh::from_facets(block)));
    h.execute(&world, CreateSetup::new(&world, Some("Flat"), None).expect("Flat"));
    h.execute(&world, CreateSetup::new(&world, Some("Turned"), None).expect("Turned"));
    h.execute(&world, AlignPartToSetup::angles(&world, "Turned", [90.0, 0.0, 0.0]).expect("the turn"));
    assert!(setup_align::carry(&world, Some("Flat"), Some("Flat")).is_none(), "one setup holds the part one way");
    let turned = setup_align::stored(&world, "Turned").expect("the stored turn");
    let p = Point3::new(3.0, 4.0, 5.0);
    let seen = transform_point(p, turned.pos, turned.rot);
    assert!((seen.x - p.x).abs() + (seen.y - p.y).abs() + (seen.z - p.z).abs() > 1.0, "the turned setup moves the point: {seen:?}");
    let c = setup_align::carry(&world, Some("Turned"), Some("Flat")).expect("the two setups hold the part differently");
    let back = transform_point(seen, c.pos, c.rot);
    assert!((back.x - p.x).abs() < 1e-9 && (back.y - p.y).abs() < 1e-9 && (back.z - p.z).abs() < 1e-9, "{back:?}");
    let there = setup_align::carry(&world, Some("Flat"), Some("Turned")).expect("and the other way");
    let again = transform_point(p, there.pos, there.rot);
    assert!((again.x - seen.x).abs() < 1e-9 && (again.y - seen.y).abs() < 1e-9 && (again.z - seen.z).abs() < 1e-9, "{again:?}");
}
