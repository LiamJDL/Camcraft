//! One file per hold: setups on one clamping - the machine turns the part
//! between them (`holds_on`) - run straight on in one program, and a new
//! hold starts the next file, numbered on from the document's number.
//!
//! Provenance: our own fixtures over our own commands; made-up parts only.
//!
//! Gate map: covers app::posting_mounts, app::posting_setup_change,
//! app::setup_post_options, app::project (file), app::schema.

use std::collections::BTreeMap;

use flecs_ecs::prelude::World;

use camcraft_app::commands::{
    ActivateSetup, AddTool, CreateOperation, CreateSetup, GenerateOperation, History, SetPostOptions, SetProgramInfo, SetSetupHoldsOn,
    SetSetupPost, SetSetupPostScriptOptions, SetStock,
};
use camcraft_app::operation::{Height, OpParams, SrcRef};
use camcraft_app::post::options::OptionValue;
use camcraft_app::schema::{BetweenSetups, PostOptions, PostRef, PostScriptOptions, ProgramInfo};
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::world::new_world;
use camcraft_app::{posting, project, setup_post_options};

const TOOL: &str = "EM-0400-2FL";

fn face() -> OpParams {
    OpParams::Face {
        holes: Default::default(),
        blend_turns: false,
        blend_radius: None,
        tilt: None,
        stepover: 3.0,
        clearance_z: Height::fixed(25.0),
        cut_z: Height::fixed(19.5),
        top_z: None,
        stepdown: None,
        feed: 1200.0,
        plunge_feed: 300.0,
        climb: true,
        picks: Default::default(),
    }
}

/// Stock, tool, three setups (G54, G55, G56) with one generated face in
/// each, numbered 1204; `held` are (setup, the setup it holds on).
fn doc(held: &[(&str, &str)]) -> (World, History) {
    doc_n(3, held)
}

/// [`doc`] with `n` setups.
fn doc_n(n: usize, held: &[(&str, &str)]) -> (World, History) {
    let world = new_world();
    let mut h = History::default();
    let block = || SetStock::new(&world, StockShape::Box { dx: 60.0, dy: 60.0, dz: 20.0 }, Default::default());
    h.execute(&world, block().expect("box stock"));
    let tool = catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).expect("tool");
    h.execute(&world, AddTool::new(&world, TOOL, tool).expect("add tool"));
    for i in 1..=n {
        h.execute(&world, CreateSetup::new(&world, None, None).expect("setup"));
        if i > 1 {
            h.execute(&world, block().expect("setup stock"));
        }
        let name = format!("Face{i}");
        h.execute(&world, CreateOperation::new(&world, &name, TOOL, SrcRef::Stock, face()).expect("create"));
        h.execute(&world, GenerateOperation::new(&world, &name).expect("generate"));
    }
    for (s, on) in held {
        h.execute(&world, SetSetupHoldsOn::new(&world, s, Some((*on).to_owned())).expect("holds on"));
    }
    let number = ProgramInfo { number: Some(1204), comment: None };
    h.execute(&world, SetProgramInfo::new(&world, number).expect("program number"));
    (world, h)
}

fn choose(world: &World, h: &mut History, b: BetweenSetups) {
    let next = PostOptions { between_setups: b, ..posting::post_options(world) };
    h.execute(world, SetPostOptions::new(world, next).expect("between setups"));
}

fn tmp(tag: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("camcraft-per-hold-{tag}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("temp dir");
    dir
}

fn post(world: &World, tag: &str) -> Vec<posting::PostedMount> {
    let dir = tmp(tag);
    let files = posting::post_mounts(world, &dir.join("prog.nc")).expect("posts");
    let _ = std::fs::remove_dir_all(&dir);
    files
}

fn setups(files: &[posting::PostedMount]) -> Vec<Vec<&str>> {
    files.iter().map(|f| f.mount.setups.iter().map(String::as_str).collect()).collect()
}

fn number(f: &posting::PostedMount) -> &str {
    f.posted.program.lines().nth(1).and_then(|l| l.split_whitespace().next()).unwrap_or_default()
}

#[test]
fn one_file_per_hold_runs_each_hold_straight_on() {
    let (world, mut h) = doc(&[("Setup2", "Setup1")]);
    choose(&world, &mut h, BetweenSetups::FilePerHold);
    let files = post(&world, "hold");
    assert_eq!(setups(&files), vec![vec!["Setup1", "Setup2"], vec!["Setup3"]]);
    let first = &files[0].posted.program;
    assert!(first.contains("Face1") && first.contains("Face2") && !first.contains("Face3"), "{first}");
    let stops = first.lines().filter(|l| l.split_whitespace().any(|w| w == "M0" || w == "M00" || w == "M1" || w == "M01")).count();
    assert_eq!(stops, 0, "nobody touches the part between setups on one hold:\n{first}");
    assert!(!first.contains("SETUP CHANGE"), "{first}");
    assert!(files[1].posted.program.contains("Face3") && !files[1].posted.program.contains("Face1"));
    let names: Vec<String> = files.iter().filter_map(|f| f.path.file_name()).map(|n| n.to_string_lossy().into_owned()).collect();
    assert_eq!(names, vec!["prog_01_Setup1_Setup2.nc", "prog_02_Setup3.nc"]);
}

#[test]
fn programs_number_in_run_order() {
    let (world, mut h) = doc(&[("Setup2", "Setup1")]);
    choose(&world, &mut h, BetweenSetups::FilePerHold);
    let files = post(&world, "numbers");
    assert_eq!(files.iter().map(number).collect::<Vec<_>>(), vec!["O1204", "O1205"]);
}

#[test]
fn a_hold_taken_up_again_after_another_starts_its_own_file() {
    let (world, mut h) = doc(&[("Setup3", "Setup1")]);
    choose(&world, &mut h, BetweenSetups::FilePerHold);
    let files = post(&world, "again");
    assert_eq!(setups(&files), vec![vec!["Setup1"], vec!["Setup2"], vec!["Setup3"]]);
    assert_eq!(files.iter().map(number).collect::<Vec<_>>(), vec!["O1204", "O1205", "O1206"]);
}

#[test]
fn one_file_per_setup_posts_as_before() {
    let (world, mut h) = doc(&[("Setup2", "Setup1")]);
    choose(&world, &mut h, BetweenSetups::FilePerSetup);
    let files = post(&world, "per-setup");
    assert_eq!(setups(&files), vec![vec!["Setup1"], vec!["Setup2"], vec!["Setup3"]]);
    assert!(files.iter().all(|f| number(f) == "O1204"), "every file keeps the document's number");
}

#[test]
fn the_one_file_post_refuses_by_name_when_holds_need_two_files() {
    let (world, mut h) = doc(&[("Setup2", "Setup1")]);
    choose(&world, &mut h, BetweenSetups::FilePerHold);
    let dir = tmp("single");
    let why = posting::post_script(&world, &dir.join("prog.nc"), posting::builtin_post_text("Fanuc").expect("post"))
        .expect_err("one file cannot hold two holds");
    let _ = std::fs::remove_dir_all(&dir);
    assert!(why.contains("One file per hold") && why.contains("Setup1") && why.contains("Setup3"), "{why}");
}

#[test]
fn file_per_hold_round_trips() {
    let (world, mut h) = doc(&[("Setup2", "Setup1")]);
    choose(&world, &mut h, BetweenSetups::FilePerHold);
    let dir = tmp("rt");
    let path = dir.join("doc.ccam");
    project::save(&world, &path).expect("save");
    let text = std::fs::read_to_string(&path).expect("read");
    assert!(text.contains(&format!("\"between_setups\": \"{}\"", BetweenSetups::FilePerHold.word())), "{text}");
    let w = new_world();
    project::open(&w, &text).expect("open");
    assert_eq!(posting::post_options(&w).between_setups, BetweenSetups::FilePerHold);
    let _ = std::fs::remove_dir_all(dir);
}

/// Review Focus 3: Setup1, Setup2 on Setup1's hold, Setup3 through
/// another post (its own mount), then Setup4. The holds group within each
/// mount in program order and never join across a mount.
#[test]
fn holds_split_per_mount_in_program_order() {
    let (world, mut h) = doc_n(4, &[("Setup2", "Setup1")]);
    h.execute(&world, SetSetupPost::new(&world, "Setup3", Some(PostRef::Named("Haas".into()))).expect("Haas on Setup3"));
    choose(&world, &mut h, BetweenSetups::FilePerHold);
    assert_eq!(setups(&post(&world, "mounts")), [vec!["Setup1", "Setup2"], vec!["Setup4"], vec!["Setup3"]]);
}


/// Each hold's file posts with its first setup's script options, so a
/// setup that disagrees with the first on its own hold is refused by
/// name, whichever setup is active.
#[test]
fn a_hold_the_active_setup_is_not_on_is_checked_too() {
    let (world, mut h) = doc(&[("Setup3", "Setup2")]);
    choose(&world, &mut h, BetweenSetups::FilePerHold);
    h.execute(&world, ActivateSetup::new(&world, Some("Setup1")).expect("active"));
    let mut own = BTreeMap::new();
    own.insert("writeToolList".into(), OptionValue::Bool(false));
    own.insert("showSequenceNumbers".into(), OptionValue::Str("every-block".into()));
    let mut next = PostScriptOptions::default();
    next.set_for_post(&setup_post_options::post_key(&PostRef::Builtin), own);
    h.execute(&world, SetSetupPostScriptOptions::for_setup(&world, "Setup3", Some(next)).expect("own options"));
    let problems = setup_post_options::program_problems(&world);
    assert!(problems.iter().any(|p| p.contains("'Setup3'") && p.contains("'Setup2'")), "{problems:?}");
}
