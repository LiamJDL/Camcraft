//! The machine in Simulate is posed once per playhead (the frame-cost law, crates/ui/AGENTS.md): a still frame poses
//! nothing, and a new playhead gives what a fresh pose gives; and its stock is cut as it plays, in the document's
//! frame, judged. The seed's program plays on the made-up machine of `camcraft_machine::toy`.
//! Provenance: our own tests over our own shell.

use std::sync::Arc;
use std::sync::atomic::Ordering;

use camcraft_app::machine_play::MachinePlay;
use camcraft_machine::toy::Toy;

use super::*;
use crate::state::Sim;

/// The toy machine's job file: where its work offsets sit, and the tool's length.
fn job_file(toy: &Toy) -> std::path::PathBuf {
    let job = toy.0.join("job.json");
    let text = r#"{ "G54": { "X": 100, "Y": 50, "Z": -300 }, "G59": { "X": 0, "Y": 0, "Z": 0 },
        "trunnion": { "wcs": "G59" }, "tool_offsets": { "1": 80 } }"#;
    std::fs::write(&job, text).expect("job file");
    job
}

/// The seed as shipped is refused by the post (its shank meets 30 mm of wall, `post_refusal.rs`): its contour 10 mm
/// deep instead, which the 15 mm of flute reaches with the shank clear, generated.
fn shallow(state: &mut State) {
    let e = model::find_by_name(&state.world, "Contour1").expect("the seed's op");
    let mut params = model::operation_of(&state.world, &e).expect("op").params.clone();
    if let OpParams::Contour { bottom_z, .. } = &mut params {
        *bottom_z = Height::fixed(20.0);
    }
    state.pending.push_back(CommandKind::EditOperationParams { name: "Contour1".into(), params });
    state.pending.push_back(CommandKind::GenerateOperation("Contour1".into()));
    state.settle();
}

/// The seed with Simulate up and the toy machine shown, its check finished; `prep` changes the document first.
fn playing(toy: &Toy, prep: impl FnOnce(&mut State)) -> (State, Arc<camcraft_app::sim::Script>, Arc<MachinePlay>) {
    playing_on(toy, job_file(toy), prep)
}

/// [`playing`] on a job file of the caller's.
fn playing_on(toy: &Toy, job: std::path::PathBuf, prep: impl FnOnce(&mut State)) -> (State, Arc<camcraft_app::sim::Script>, Arc<MachinePlay>) {
    let mut state = ShellUi::seeded().state;
    shallow(&mut state);
    prep(&mut state);
    let sc = crate::egui_app::shell::cached_script(&mut state);
    assert!(sc.total > 0.0, "the seed has a program");
    let play = MachinePlay::build(&state.world, &toy.mch(), &job, &sc).unwrap_or_else(|e| panic!("{e}"));
    let started = std::time::Instant::now();
    while play.found.get().is_none() {
        assert!(started.elapsed().as_secs() < 120, "the check did not finish");
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
    let ms = &mut state.machine_sim;
    (ms.machine, ms.job, ms.shown) = (Some(toy.mch()), Some(job), true);
    ms.play = Some((Arc::downgrade(&sc), Ok(Arc::clone(&play))));
    state.sim = Some(Sim { t: sc.total * 0.5, playing: false, speed: 1.0 });
    (state, sc, play)
}

fn verts(state: &State) -> Vec<Vec<[f32; 3]>> {
    crate::machine_sim::parts(state).into_iter().map(|p| p.verts).collect()
}

fn fresh(play: &MachinePlay, t: f64) -> Vec<Vec<[f32; 3]>> {
    play.at(t).expect("a moment").bodies.into_iter().map(|(v, _)| v).collect()
}

#[test]
fn a_still_frame_poses_the_machine_once_and_a_new_playhead_poses_it_again() {
    let toy = Toy::new("ui-machine-sim").expect("the toy machine");
    let (mut state, sc, play) = playing(&toy, |_| {});
    let posed = || state.machine_sim.computed.load(Ordering::Relaxed);
    let first = verts(&state);
    assert!(!first.is_empty(), "the machine is drawn");
    assert_eq!(first, fresh(&play, sc.total * 0.5), "the drawn machine is a fresh pose");
    assert!(crate::machine_sim::tool_pose(&state).is_some(), "the tool rides the spindle");
    let _ = (crate::machine_sim::struck(&state), crate::machine_sim::tool_hit(&state));
    assert_eq!(verts(&state), first);
    assert_eq!(posed(), 1, "a still frame poses nothing again");

    state.sim.as_mut().expect("sim").t = sc.total * 0.9;
    let moved = verts(&state);
    assert_eq!(state.machine_sim.computed.load(Ordering::Relaxed), 2, "a new playhead poses once");
    assert_eq!(moved, fresh(&play, sc.total * 0.9), "the new pose is a fresh one");
    assert_ne!(moved, first, "the machine moved");
}

#[test]
fn a_hidden_machine_or_a_changed_document_draws_nothing() {
    let toy = Toy::new("ui-machine-sim-hidden").expect("the toy machine");
    let (mut state, _, _) = playing(&toy, |_| {});
    assert!(crate::machine_sim::shown(&state));
    state.machine_sim.shown = false;
    assert!(verts(&state).is_empty() && !crate::machine_sim::shown(&state), "hidden");
    state.machine_sim.shown = true;
    state.doc_version += 1;
    let _ = crate::egui_app::shell::cached_script(&mut state);
    assert!(verts(&state).is_empty(), "the playback was built on the old program");
    assert_eq!(state.machine_sim.computed.load(Ordering::Relaxed), 0, "and nothing was posed");
}

/// The stock at the playhead once the stock thread has caught up with it.
fn caught_up(state: &State, play: &MachinePlay) -> Arc<camcraft_app::machine_play::Stock> {
    let begun = std::time::Instant::now();
    loop {
        match crate::machine_sim::stock(state) {
            Some((Some(s), true)) => return s,
            Some(_) => assert!(begun.elapsed().as_secs() < 120, "the stock did not catch up"),
            None => panic!("the stock is not cut: {}", play.stock_note()),
        }
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
}

/// The volume a closed mesh holds, mm3.
fn volume(tris: &[camcraft_app::geometry::Triangle]) -> f64 {
    tris.iter().map(|t| t.a.x * (t.b.y * t.c.z - t.b.z * t.c.y) - t.a.y * (t.b.x * t.c.z - t.b.z * t.c.x) + t.a.z * (t.b.x * t.c.y - t.b.y * t.c.x)).sum::<f64>() / 6.0
}

#[test]
fn the_stock_is_cut_as_it_plays_in_the_document_frame_and_judged() {
    let toy = Toy::new("ui-machine-sim-stock").expect("the toy machine");
    let (mut state, sc, play) = playing(&toy, |_| {});
    let world = &state.world;
    let raw = camcraft_app::setup::stock_entity(world, camcraft_app::setup::active(world).as_deref())
        .and_then(|e| camcraft_app::model::world_facets(world, &e))
        .expect("the seed has a stock");
    let (lo, hi) = raw.iter().flat_map(|t| [t.a, t.b, t.c]).fold(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]), |(lo, hi), p| {
        let p = [p.x, p.y, p.z];
        (std::array::from_fn(|q| lo[q].min(p[q])), std::array::from_fn(|q| hi[q].max(p[q])))
    });
    state.sim.as_mut().expect("sim").t = 0.0;
    let first = caught_up(&state, &play);
    state.sim.as_mut().expect("sim").t = sc.total;
    let last = caught_up(&state, &play);
    let count = |s: &camcraft_app::machine_play::Stock| {
        let mut n = [0usize; 4];
        s.classes.iter().step_by(3).for_each(|c| n[(*c as usize).min(3)] += 1);
        n
    };
    let (v0, v1, vr) = (volume(&first.tris), volume(&last.tris), volume(&raw));
    eprintln!("stock: raw {vr:.0} mm3, first {v0:.0}, last {v1:.0}, classes first {:?} last {:?}; {}", count(&first), count(&last), play.stock_note());
    for s in [&first, &last] {
        assert_eq!(s.classes.len(), 3 * s.tris.len(), "three classes to a facet");
        // In the document's frame: inside the raw stock's box, a picture's cell over at most (the toy's work offset
        // stands hundreds of mm off the document's origin).
        for p in s.tris.iter().flat_map(|t| [t.a, t.b, t.c]) {
            let p = [p.x, p.y, p.z];
            assert!((0..3).all(|q| p[q] > lo[q] - 2.0 && p[q] < hi[q] + 2.0), "{p:?} is outside the stock's box {lo:?} {hi:?}");
        }
    }
    // Uncut, the picture is the raw stock; cut, the contour's walls are the block's and the metal outside it is gone.
    assert!((v0 - vr).abs() < 0.03 * vr, "the uncut picture holds the raw stock: {v0:.0} against {vr:.0}");
    let (n0, n1) = (count(&first), count(&last));
    assert!(n0[1] > 0 && n0[2] == 0 && n0[3] == 0, "uncut, the stock stands over the block and nowhere in it: {n0:?}");
    assert!(v1 < v0 - 3000.0 && n1[0] > 0 && n1[2] == 0, "cut to the block's walls, none past them: {v1:.0} mm3, {n1:?}");
    // The scene draws it in the stock's slot, classes and all.
    let drawn = crate::egui_app::world::collect(&state).parts.into_iter().filter(|p| p.stock).map(|p| p.classes.len()).collect::<Vec<_>>();
    assert!(drawn.contains(&last.classes.len()), "the stock slot draws the cut stock: {drawn:?}");
}

#[test]
fn the_work_is_drawn_as_the_machine_holds_it_whatever_setup_is_active() {
    let toy = Toy::new("ui-machine-sim-active").expect("the toy machine");
    // A second setup that turns the part a quarter turn, made active: the program is the first setup's, which holds the
    // part as modelled, and so does the machine.
    let (state, _, play) = playing(&toy, |state| {
        state.pending.push_back(CommandKind::CreateSetup { name: None, datum_from: None });
        state.pending.push_back(CommandKind::CreateSetup { name: Some("Turned".into()), datum_from: None });
        state.pending.push_back(CommandKind::AlignPart {
            setup: "Turned".into(),
            angles: [90.0, 0.0, 0.0],
            pivot: camcraft_app::setup_turn::TurnPivot::PartCentre,
        });
        state.pending.push_back(CommandKind::ActivateSetup(Some("Turned".into())));
        state.settle();
    });
    assert_eq!(camcraft_app::setup::active(&state.world).as_deref(), Some("Turned"), "{}", state.status);
    assert!(!play.setup.is_empty() && play.setup != "Turned", "the program's setup holds the work: {}", play.setup);
    let parts: Vec<_> =
        model::model_entities(&state.world).into_iter().filter(|(_, e)| camcraft_app::setup_align::is_part(&state.world, e)).collect();
    assert!(!parts.is_empty(), "the seed has a part");
    let held_in = |e: &flecs_ecs::prelude::Entity, setup: &str| -> Vec<[f32; 3]> {
        camcraft_app::setup_align::facets_in(&state.world, e, Some(setup))
            .expect("its facets")
            .iter()
            .flat_map(|t| [t.a, t.b, t.c].map(|p| [p.x as f32, p.y as f32, p.z as f32]))
            .collect()
    };
    let apart = |a: &[[f32; 3]], b: &[[f32; 3]]| a.iter().zip(b).flat_map(|(a, b)| (0..3).map(move |i| (a[i] - b[i]).abs())).fold(0.0f32, f32::max);
    for (name, e) in parts {
        let held = held_in(&e, &play.setup);
        assert!(apart(&held_in(&e, "Turned"), &held) > 1.0, "the active setup turns {name}");
        let drawn = crate::egui_app::world_verts::model_src(&state, &e, [0.0; 3]).expect("the part draws").verts;
        let off = apart(&drawn, &held);
        assert!(drawn.len() == held.len() && off < 1e-3, "{name} is drawn {off} mm from where the machine holds it");
    }
}

/// Selecting the Machine node opens the machine right there, in the main view. The
/// project names its machine and job files: a click on the browser's Machine node opens the Machine page and puts
/// Simulate up at the start of the program with the machine built and drawn - no Show, no file pickers.
#[test]
fn the_machine_node_opens_the_projects_machine_in_simulate() {
    let toy = Toy::new("ui-machine-node").expect("the toy machine");
    let job = job_file(&toy);
    let mut h = shell_harness();
    shallow(&mut h.state_mut().state);
    h.run_steps(2);
    let click = |h: &mut Harness<'static, ShellUi>| {
        let (_, leaves) = panes::browser_rows(&h.state().state);
        let node = leaves.into_iter().find(|l| matches!(l, panes::Leaf::Page(_, crate::state::SetupPage::Machine)));
        super::super::browser_pane::click(&mut h.state_mut().state, node.expect("the Machine node"));
        h.run_steps(2);
    };
    // A project that names no machine says so and leaves Simulate down.
    click(&mut h);
    let st = &h.state().state;
    assert!(st.sim.is_none() && !st.machine_sim.shown, "{}", st.status);
    assert!(st.status.contains("no machine model"), "{}", st.status);

    h.state_mut().state.pending.push_back(CommandKind::SetMachineView(Some((toy.mch(), job))));
    h.run_steps(2);
    assert!(h.state().state.status.contains("machine saved"), "{}", h.state().state.status);
    click(&mut h);
    let st = &h.state().state;
    assert!(matches!(st.ui_target, UiTarget::SetupNode(_, crate::state::SetupPage::Machine)), "the Machine page opens");
    assert_eq!(st.sim, Some(Sim { t: 0.0, playing: false, speed: 1.0 }), "Simulate is up at the start, ready to play");
    let play = match &st.machine_sim.play {
        Some((_, Ok(p))) => Arc::clone(p),
        Some((_, Err(e))) => panic!("the machine did not build: {e}"),
        None => panic!("the machine was not built: {}", st.status),
    };
    assert!(crate::machine_sim::shown(st) && !crate::machine_sim::parts(st).is_empty(), "the machine is drawn");
    let started = std::time::Instant::now();
    while play.found.get().is_none() {
        assert!(started.elapsed().as_secs() < 120, "the check did not finish");
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
}

/// The job file's own hardware (a plate, its pins and bolts) is no document model: the machine draws it.
#[test]
fn the_job_files_own_hardware_is_drawn_with_the_machine() {
    let toy = Toy::new("ui-machine-sim-hardware").expect("the toy machine");
    let (bare, _, _) = playing(&toy, |_| {});
    let job = toy.0.join("job-plate.json");
    let text = r#"{ "G54": { "X": 100, "Y": 50, "Z": -300 }, "G59": { "X": 0, "Y": 0, "Z": 0 },
        "trunnion": { "wcs": "G59" }, "tool_offsets": { "1": 80 },
        "fixture_hardware": [ { "name": "a plate", "wcs": "G54", "on_platter": false, "seat_work_z_mm": -60.0, "head_k_mm": 10.0,
            "boxes": [ { "x": [-80.0, 80.0], "y": [-60.0, 60.0] } ] } ] }"#;
    std::fs::write(&job, text).expect("job file");
    let (plated, _, play) = playing_on(&toy, job, |_| {});
    assert!(play.scene.bodies.iter().any(|b| b.name == "a plate"), "the plate stands in the scene");
    assert_eq!(verts(&plated).len(), verts(&bare).len() + 1, "the plate the job file states is drawn with the machine");
}

/// The machine holds the work as the program's first setup does: what that setup bolts down is drawn with the machine
/// while another setup is the active one, and follows its own setup's eye again once the machine is not drawn.
#[test]
fn the_held_setups_fixtures_are_drawn_while_another_setup_is_active() {
    let toy = Toy::new("ui-machine-sim-held").expect("the toy machine");
    let cube = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata/models/cube.stl");
    let (mut state, _, play) = playing(&toy, |state| {
        let mut run = |k: CommandKind| {
            state.pending.push_back(k);
            state.settle();
        };
        run(CommandKind::CreateSetup { name: None, datum_from: None });
        run(CommandKind::GenerateOperation("Contour1".into()));
        run(CommandKind::ImportFile(cube));
        run(CommandKind::TagFixture { name: "cube".into(), setup: Some("Setup1".into()) });
        run(CommandKind::CreateSetup { name: None, datum_from: None });
    });
    assert_eq!(play.setup, "Setup1", "the machine holds the work as the program's first setup");
    assert_eq!(camcraft_app::setup::active(&state.world).as_deref(), Some("Setup2"), "another setup is the active one");
    assert!(!state.fixture_hidden_by_setup("cube"), "the held setup's fixture is drawn with the machine");
    state.machine_sim.shown = false;
    assert!(state.fixture_hidden_by_setup("cube"), "with no machine drawn it follows its setup's eye");
}
