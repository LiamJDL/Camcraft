//! The machine in Simulate, captured (run by hand, `#[ignore]`): a project opened through the window's own open,
//! Deviate armed where the project takes it, Simulate on its program, the machine shown from a machine file and a job file, and the view drawn
//! at a few playheads through the real `view_pass::encode` path to PNGs. Every path comes from the environment, so
//! no machine, job or part is in the code: `CAMCRAFT_MACHINE_SHOT_PROJECT` (.camproj), `_MACHINE` (.mch), `_JOB`
//! (.json), `_DIR` (where the PNGs go), `_AT` (fractions of the timeline, comma separated; default
//! 0.1,0.3,0.5,0.7,0.9) and `_RADIUS` (mm framed round the document; default 400).
//! Provenance: our own capture rig (`sim_turn_shots.rs`'s pattern).

use std::path::PathBuf;
use std::sync::Arc;

use egui::ColorImage;
use egui_wgpu::wgpu;
use image::ImageEncoder;
use image::codecs::png::{CompressionType, FilterType, PngEncoder};

use crate::state::{CommandKind, Sim};
use crate::viewport::{Camera, View3D};

const SHOT: (u32, u32) = (1400, 900);

#[ignore = "screenshot capture, run by hand with CAMCRAFT_MACHINE_SHOT_* set"]
#[test]
fn the_machine_plays_in_simulate_at_each_playhead() {
    let var = |k: &str| std::env::var(format!("CAMCRAFT_MACHINE_SHOT_{k}")).ok();
    let path = |k: &str| var(k).map(PathBuf::from).unwrap_or_else(|| panic!("CAMCRAFT_MACHINE_SHOT_{k} is not set"));
    let (project, machine, job, dir) = (path("PROJECT"), path("MACHINE"), path("JOB"), path("DIR"));
    let at: Vec<f64> = var("AT").map_or_else(
        || vec![0.1, 0.3, 0.5, 0.7, 0.9],
        |s| s.split(',').map(|v| v.trim().parse().expect("a fraction of the timeline")).collect(),
    );
    let radius: f64 = var("RADIUS").map_or(400.0, |s| s.parse().expect("a radius in mm"));

    let mut state =
        crate::headless_open::open(CommandKind::OpenProjectFile(project)).unwrap_or_else(|e| panic!("{e}")).state;
    crate::actions::toggle_deviate(&mut state);
    // Deviate is the window's own first step, not the machine's: a project that refuses it (a later setup's stock from a
    // model) still plays its program on the machine, and the capture says which it was.
    if state.program_sim.is_some() {
        eprintln!("machine_sim_shots: Deviate armed");
    } else {
        eprintln!("machine_sim_shots: Deviate not armed: {}", state.status);
    }
    let sc = crate::egui_app::shell::cached_script(&mut state);
    assert!(sc.total > 0.0, "the project has a program to play");
    let play = camcraft_app::machine_play::MachinePlay::build(&state.world, &machine, &job, &sc)
        .unwrap_or_else(|e| panic!("{e}"));
    let started = std::time::Instant::now();
    while play.found.get().is_none() {
        assert!(started.elapsed().as_secs() < 900, "the check did not finish");
        std::thread::sleep(std::time::Duration::from_millis(200));
    }
    let found = play.found.get().and_then(|r| r.as_ref().ok()).expect("the check ran");
    let hits: Vec<f64> = found.rows.iter().filter(|r| r.hit).map(|r| r.t).collect();
    eprintln!("machine_sim_shots: {} rows, {} hits, timeline {:.0} s", found.rows.len(), hits.len(), sc.total);
    for r in found.rows.iter().filter(|r| r.hit).take(12) {
        eprintln!("machine_sim_shots: hit at {:.1} s: {}", r.t, r.text);
    }
    // Where the work bodies sit in the document's frame, for the drawn parts below to be held against.
    for b in play.scene.bodies.iter().filter(|b| { use camcraft_machine::scene::Role; matches!(b.role, Role::Fixture | Role::Part | Role::Stock) }) {
        let (lo, hi) = bbox(b.bvh.tris.iter().flatten().map(|v| v.map(|x| x as f32)));
        eprintln!("machine_sim_shots: work body {} ({:?}): {lo:.1?} .. {hi:.1?} (document)", b.name, b.role);
    }
    let ms = &mut state.machine_sim;
    (ms.machine, ms.job, ms.shown) = (Some(machine), Some(job), true);
    ms.play = Some((Arc::downgrade(&sc), Ok(play)));
    let target = state.cam.target;

    let Some(gpu) = crate::headless_gpu::test_gpu("machine_sim_shots").unwrap_or_else(|e| panic!("{e}")) else {
        eprintln!("machine_sim_shots: no adapter - skipped");
        return;
    };
    let format = super::super::shell::VIEW3D_FORMAT;
    let mut view = View3D::new(&gpu.device, format, SHOT.0, SHOT.1);
    let mut eye = Some(crate::trace::eye::StockEye::new(&gpu.device, format).expect("the stock eye builds"));
    // The first hit, when there is one, is drawn too.
    let times = at.iter().map(|f| sc.total * f).chain(hits.first().copied());
    for (k, t) in times.enumerate() {
        state.sim = Some(Sim { t, playing: false, speed: 1.0 });
        state.field_view = None;
        // The machine's stock is cut off this thread: wait for its picture of this moment.
        let begun = std::time::Instant::now();
        while matches!(crate::machine_sim::stock(&state), Some((_, false))) && begun.elapsed().as_secs() < 900 {
            std::thread::sleep(std::time::Duration::from_millis(100));
        }
        let m = crate::machine_sim::tool_pose(&state);
        let turn = crate::machine_sim::turn(&state);
        // Two views: the machine and the work, and the work alone closer in (the machine's steel left out, so a cradle
        // standing up does not hide the part), turned as the machine holds it.
        for (bare, tag) in [(false, ""), (true, "b")] {
            state.cam = Camera::frame(target, if bare { radius / 3.0 } else { radius }).toward([0.9, -1.3, 0.55]);
            let mut scene = super::super::world::collect(&state);
            if bare {
                scene.parts.retain(|p| p.stock || p.classes.first() != Some(&crate::machine_sim::STEEL_CLASS));
                for p in &scene.parts {
                    let (lo, hi) = bbox(p.verts.iter().copied());
                    eprintln!("machine_sim_shots:   drawn{}: {lo:.1?} .. {hi:.1?}", if p.stock { " stock" } else { "" });
                }
            }
            view.set_document(&gpu.device, &gpu.queue, &scene.parts);
            view.set_overlay(&gpu.device, &gpu.queue, &scene.overlay.flat());
            for _ in 0..2 {
                let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("machine-shot") });
                crate::egui_app::view_pass::encode(&mut state, &mut view, &mut eye, &gpu.device, &gpu.queue, &mut enc, 1.0);
                gpu.queue.submit([enc.finish()]);
            }
            let (rgba, w, h) = view.snapshot_rgba(&gpu.device, &gpu.queue).expect("readback");
            let img = ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &rgba);
            let mut png = Vec::new();
            PngEncoder::new_with_quality(&mut png, CompressionType::Best, FilterType::Adaptive)
                .write_image(img.as_raw(), img.width() as u32, img.height() as u32, image::ExtendedColorType::Rgba8)
                .expect("encode PNG");
            let out = dir.join(format!("machine-{k}{tag}.png"));
            std::fs::write(&out, &png).unwrap_or_else(|e| panic!("write {}: {e}", out.display()));
        }
        let note = state.machine_sim.play.as_ref().and_then(|(_, r)| r.as_ref().ok()).map(|p| p.stock_note()).unwrap_or_default();
        let stock = match crate::machine_sim::stock(&state) {
            Some((Some(s), settled)) => {
                let mut n = [0usize; 4];
                s.classes.iter().step_by(3).for_each(|c| n[(*c as usize).min(3)] += 1);
                assert_eq!(s.classes.len(), 3 * s.tris.len(), "three classes to a facet");
                // The tip against the stock as drawn: the document's frame turned with the work.
                let mut v: Vec<[f32; 3]> = s.tris.iter().flat_map(|t| [t.a, t.b, t.c].map(|p| [p.x as f32, p.y as f32, p.z as f32])).collect();
                if let Some((o, d, a)) = turn {
                    camcraft_app::sim_machine_view::turn_verts(&mut v, o, d, a);
                }
                let gap = m.map_or(f64::NAN, |(tip, _)| {
                    v.chunks(3)
                        .map(|c| {
                            let tri: [[f64; 3]; 3] = std::array::from_fn(|i| c[i].map(f64::from));
                            camcraft_machine::mesh::norm(camcraft_machine::mesh::sub(tip, camcraft_machine::mesh::nearest_on_tri(tip, &tri)))
                        })
                        .fold(f64::INFINITY, f64::min)
                });
                format!("{} facets{}: clean {} rest {} gouge {} unjudged {}; tip {gap:.3} mm from it", s.tris.len(), if settled { "" } else { " (not caught up)" }, n[0], n[1], n[2], n[3])
            }
            Some((None, _)) => "not cut yet".to_owned(),
            None => "not cut".to_owned(),
        };
        eprintln!("machine_sim_shots: t {t:.1} s -> machine-{k}.png (stock {stock}; {note}; tool {m:?}, turn {turn:?})");
        // Drawn upright, the spindle stands vertical whatever the rotary axes do.
        let (_, axis) = m.expect("the tool rides the spindle");
        assert!((axis[0].abs() + axis[1].abs() + (axis[2] - 1.0).abs()) < 1e-6, "the spindle leans: {axis:?}");
    }
}

/// The box round some points.
fn bbox(v: impl Iterator<Item = [f32; 3]>) -> ([f32; 3], [f32; 3]) {
    v.fold(([f32::MAX; 3], [f32::MIN; 3]), |(lo, hi), p| (std::array::from_fn(|i| lo[i].min(p[i])), std::array::from_fn(|i| hi[i].max(p[i]))))
}
