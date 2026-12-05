//! Machine 2 gate probe (the machine 2 view gates; local, not for upstream): a project opened through the window's own open, Deviate
//! armed, the machine shown in Simulate from a machine file and a job file, as `machine_sim_shots` does; then, at
//! sampled feed moves, it MEASURES what the window would draw and writes it to `<OUT>/probe.json`, with pictures.
//! It judges nothing: the gate scripts read the numbers and pass or fail.
//! Env: CAMCRAFT_M2GATE_PROJECT (.camproj), _MACHINE (.mch), _JOB (.json), _OUT (dir), _N (feed samples, default
//! 24), _RADIUS (mm framed round the part, default 400), _SHOTS (moments pictured, default 3).

use std::fmt::Write as _;
use std::path::PathBuf;
use std::sync::Arc;

use egui::ColorImage;
use egui_wgpu::wgpu;
use image::ImageEncoder;
use image::codecs::png::{CompressionType, FilterType, PngEncoder};

use crate::state::{CommandKind, Sim};
use crate::viewport::{Camera, View3D};

const SHOT: (u32, u32) = (1200, 800);

fn turned(p: [f64; 3], turn: Option<([f64; 3], [f64; 3], f64)>) -> [f64; 3] {
    let Some((o, d, a)) = turn else { return p };
    let n = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    let k = [d[0] / n, d[1] / n, d[2] / n];
    let v = [p[0] - o[0], p[1] - o[1], p[2] - o[2]];
    let (s, c) = a.sin_cos();
    let kv = [k[1] * v[2] - k[2] * v[1], k[2] * v[0] - k[0] * v[2], k[0] * v[1] - k[1] * v[0]];
    let kd = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
    std::array::from_fn(|i| o[i] + v[i] * c + kv[i] * s + k[i] * kd * (1.0 - c))
}

fn dist_to_tris(p: [f64; 3], verts: &[[f32; 3]]) -> f64 {
    verts
        .as_chunks::<3>().0.iter()
        .map(|c| {
            let tri: [[f64; 3]; 3] = std::array::from_fn(|i| c[i].map(f64::from));
            camcraft_machine::mesh::norm(camcraft_machine::mesh::sub(p, camcraft_machine::mesh::nearest_on_tri(p, &tri)))
        })
        .fold(f64::INFINITY, f64::min)
}

fn copy_part(p: &crate::viewport::GpuPart) -> crate::viewport::GpuPart {
    crate::viewport::GpuPart { verts: p.verts.clone(), selected: p.selected, stock: p.stock, fill: p.fill, classes: p.classes.clone() }
}

fn bbox(v: impl Iterator<Item = [f32; 3]>) -> Option<([f32; 3], [f32; 3])> {
    let mut any = false;
    let b = v.fold(([f32::MAX; 3], [f32::MIN; 3]), |(lo, hi), p| {
        any = true;
        (std::array::from_fn(|i| lo[i].min(p[i])), std::array::from_fn(|i| hi[i].max(p[i])))
    });
    any.then_some(b)
}

fn js_box(b: Option<([f32; 3], [f32; 3])>) -> String {
    match b {
        Some((lo, hi)) => format!("[[{},{},{}],[{},{},{}]]", lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]),
        None => "null".into(),
    }
}

fn js_v(v: [f64; 3]) -> String {
    format!("[{:.6},{:.6},{:.6}]", v[0], v[1], v[2])
}

fn js_s(s: &str) -> String {
    let mut o = String::from("\"");
    for ch in s.chars() {
        match ch {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            c if (c as u32) < 0x20 => {}
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

#[ignore = "machine 2 gate probe, run by the machine 2 view gate scripts with CAMCRAFT_M2GATE_* set"]
#[test]
fn m2_gate_probe_measures_the_window() {
    let var = |k: &str| std::env::var(format!("CAMCRAFT_M2GATE_{k}")).ok();
    let path = |k: &str| var(k).map(PathBuf::from).unwrap_or_else(|| panic!("CAMCRAFT_M2GATE_{k} is not set"));
    let (project, machine, job, out) = (path("PROJECT"), path("MACHINE"), path("JOB"), path("OUT"));
    let n: usize = var("N").map_or(24, |s| s.parse().expect("N"));
    let radius: f64 = var("RADIUS").map_or(400.0, |s| s.parse().expect("RADIUS"));
    let shots: usize = var("SHOTS").map_or(3, |s| s.parse().expect("SHOTS"));
    std::fs::create_dir_all(&out).expect("OUT");
    let mut js = String::from("{\n");

    let mut state = crate::headless_open::open(CommandKind::OpenProjectFile(project)).unwrap_or_else(|e| panic!("{e}")).state;
    let _ = writeln!(js, "\"opened_status\": {},", js_s(&state.status));
    // REGEN=1: "Regenerate all stale" first, as the window's own button does (the post refuses a stale op).
    if var("REGEN").as_deref() == Some("1") {
        state.pending.push_back(CommandKind::RegenerateAll);
        state.settle();
        let _ = writeln!(js, "\"regen_status\": {},", js_s(&state.status));
    }
    crate::actions::toggle_deviate(&mut state);
    let sc = crate::egui_app::shell::cached_script(&mut state);
    let _ = write!(js, "\"timeline_s\": {:.3},\n\"script_segs\": {},\n\"ops\": [{}],\n", sc.total, sc.segs.len(), sc.ops.iter().map(|o| js_s(o)).collect::<Vec<_>>().join(","));
    let built = camcraft_app::machine_play::MachinePlay::build(&state.world, &machine, &job, &sc);
    let play = match built {
        Ok(p) => p,
        Err(e) => {
            let _ = write!(js, "\"build_error\": {}\n}}\n", js_s(&e));
            std::fs::write(out.join("probe.json"), js).expect("write");
            return;
        }
    };
    let started = std::time::Instant::now();
    while play.found.get().is_none() && started.elapsed().as_secs() < 1200 {
        std::thread::sleep(std::time::Duration::from_millis(200));
    }
    let (rows, hits): (usize, Vec<String>) = match play.found.get() {
        Some(Ok(f)) => (f.rows.len(), f.rows.iter().filter(|r| r.hit).take(30).map(|r| format!("{:.2} s: {}", r.t, r.text)).collect()),
        Some(Err(e)) => (0, vec![format!("sweep refused: {e}")]),
        None => (0, vec!["sweep did not finish".into()]),
    };
    let _ = write!(js, "\"setup\": {},\n\"title\": {},\n\"rows\": {rows},\n\"hits\": [{}],\n", js_s(&play.setup), js_s(&play.scene.title), hits.iter().map(|h| js_s(h)).collect::<Vec<_>>().join(","));
    let notes: Vec<String> = play.scene.notes.iter().chain(&play.read.notes).map(|n| js_s(n)).collect();
    let _ = writeln!(js, "\"notes\": [{}],", notes.join(","));
    let ids: Vec<String> = play.scene.machine.model.part_ids().map(|s| s.to_string()).collect();
    let bodies: Vec<String> = play
        .scene
        .bodies
        .iter()
        .map(|b| format!("{{\"name\":{},\"role\":\"{:?}\",\"side\":\"{:?}\",\"link\":{},\"tris\":{},\"tool\":{}}}", js_s(&b.name), b.role, b.side, js_s(ids.get(b.link).map_or("?", String::as_str)), b.bvh.tris.len(), b.tool.map_or("null".into(), |t| t.to_string())))
        .collect();
    let _ = write!(js, "\"bodies\": [\n  {}\n],\n", bodies.join(",\n  "));
    let mut cut: Vec<_> = play.scene.cutters.iter().map(|(t, (r, b))| format!("\"{t}\":[{r},{b}]")).collect();
    cut.sort();
    let _ = writeln!(js, "\"cutters\": {{{}}},", cut.join(","));
    let contacts: Vec<(String, String)> = var("CONTACTS").map(|c| c.split(';').filter_map(|p| p.split_once(':').map(|(a, b)| (a.trim().to_owned(), b.trim().to_owned()))).collect()).unwrap_or_default();
    // The program as the machine reads it: every piece of motion, machine axes.
    let segs: Vec<String> = play
        .read
        .segs
        .iter()
        .map(|g| format!("[\"{:?}\",{},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4}]", g.kind, g.line, g.tool, g.a[0], g.a[1], g.a[2], g.a[3], g.a[4], g.b[0], g.b[1], g.b[2], g.b[3], g.b[4]))
        .collect();
    let _ = write!(js, "\"machine_segs\": [\n  {}\n],\n", segs.join(",\n  "));

    let f0 = sc.at(0.0);
    let first_feed_op = sc.segs.iter().find(|g| g.feed.is_some()).and_then(|g| sc.ops.get(g.op)).cloned().unwrap_or_default();
    let _ = writeln!(js, "\"start\": {{\"op\": {}, \"first_feed_op\": {}, \"nc_line\": {}}},", js_s(f0.op.and_then(|i| sc.ops.get(i)).map_or("", String::as_str)), js_s(&first_feed_op), play.at(0.0).map_or(0, |m| m.line));
    // The window holds the machine and a playhead first, as Simulate does: the held setup's fixtures follow that, not their eye.
    let ms = &mut state.machine_sim;
    (ms.machine, ms.job, ms.shown) = (Some(machine), Some(job), true);
    ms.play = Some((Arc::downgrade(&sc), Ok(Arc::clone(&play))));
    state.sim = Some(Sim { t: 0.0, playing: false, speed: 1.0 });
    let fixtures: Vec<String> = if play.setup.is_empty() {
        Vec::new()
    } else {
        camcraft_app::fixture::tagged(&state.world, Some(play.setup.as_str())).into_iter().map(|(n, _)| format!("{}:{}", js_s(&n), !state.hidden_in_view(&n))).collect()
    };
    let _ = writeln!(js, "\"fixtures_drawn\": {{{}}},", fixtures.join(","));
    // The eyes as the window opens, for the pictures.
    let opened = (state.shown_setups.clone(), state.hidden_paths.clone(), state.show_all_paths);
    // Then every setup drawn and every path shown, as the user can with the browser's eyes: the tool is judged against them.
    let active = camcraft_app::setup::active(&state.world);
    let _ = writeln!(js, "\"active_setup\": {},", js_s(active.as_deref().unwrap_or("")));
    for name in camcraft_app::setup::names(&state.world) {
        if Some(&name) != active.as_ref() && !state.setup_displayed(&name) {
            state.toggle_setup_display(&name);
        }
    }
    state.show_all_toolpaths();

    // Sample feed moves evenly: the end of each chosen Simulate seg.
    let feeds: Vec<usize> = (0..sc.segs.len()).filter(|&i| sc.segs[i].feed.is_some() && sc.segs[i].secs > 0.0).collect();
    let pick: Vec<usize> = if feeds.len() <= n { feeds.clone() } else { (0..n).map(|k| feeds[k * (feeds.len() - 1) / (n - 1).max(1)]).collect() };
    let shot_at: Vec<usize> = if pick.is_empty() { Vec::new() } else { (0..shots.min(pick.len())).map(|k| pick[k * (pick.len() - 1) / (shots.min(pick.len()) - 1).max(1)]).collect() };
    let gpu = crate::headless_gpu::test_gpu("m2_gate_probe").unwrap_or_else(|e| panic!("{e}"));
    let format = super::super::shell::VIEW3D_FORMAT;
    let mut samples = Vec::new();
    let mut pictures = Vec::new();
    for (k, &i) in pick.iter().enumerate() {
        let s = &sc.segs[i];
        let t = sc.cum[i] - s.dwell;
        state.sim = Some(Sim { t, playing: false, speed: 1.0 });
        state.field_view = None;
        let begun = std::time::Instant::now();
        while matches!(crate::machine_sim::stock(&state), Some((_, false))) && begun.elapsed().as_secs() < 600 {
            std::thread::sleep(std::time::Duration::from_millis(100));
        }
        let f = sc.at(t);
        let doc = [f.pos.x, f.pos.y, f.pos.z];
        // The seg's setup as the post reads it (for the clock check's frame): its declared setup, that
        // setup's work origin and its part alignment, handed over for the judge to map Simulate's point with.
        let declared = sc
            .ops
            .get(s.op)
            .and_then(|n| camcraft_app::model::find_by_name(&state.world, n))
            .and_then(|e| camcraft_app::program_entry::declared_setup(&state.world, &e));
        let (wcs_index, wcs_origin) = camcraft_app::posting::wcs_context(&state.world, declared.as_deref());
        let align = camcraft_app::setup_align::alignment(&state.world, declared.as_deref());
        let frame_js = format!(
            "{{\"setup\":{},\"wcs\":{wcs_index},\"origin\":{},\"align\":{}}}",
            js_s(declared.as_deref().unwrap_or("")),
            js_v(wcs_origin),
            align.map_or("null".into(), |a| format!("[{},{},{},{},{},{},{}]", a.rot[0], a.rot[1], a.rot[2], a.rot[3], a.pos.x, a.pos.y, a.pos.z))
        );
        let pose = crate::machine_sim::tool_pose(&state);
        let turn = crate::machine_sim::turn(&state);
        let tdoc = turned(doc, turn);
        let scene = super::super::world::collect(&state);
        let steel = |p: &crate::viewport::GpuPart| p.classes.first() == Some(&crate::machine_sim::STEEL_CLASS) || p.classes.first() == Some(&crate::viewport::STRUCK_CLASS) && !p.stock;
        let model_verts: Vec<[f32; 3]> = scene.parts.iter().filter(|p| !p.stock && !steel(p)).flat_map(|p| p.verts.iter().copied()).collect();
        let stock_verts: Vec<[f32; 3]> = scene.parts.iter().filter(|p| p.stock).flat_map(|p| p.verts.iter().copied()).collect();
        let steel_box = bbox(scene.parts.iter().filter(|p| steel(p)).flat_map(|p| p.verts.iter().copied()));
        let ov = scene.overlay.flat();
        let mut longest = (0.0f64, [0.0f32; 6], [0.0f32; 6]);
        for l in ov.as_chunks::<2>().0.iter() {
            let d = ((l[1][0] - l[0][0]) as f64).hypot((l[1][1] - l[0][1]) as f64).hypot((l[1][2] - l[0][2]) as f64);
            if d > longest.0 {
                longest = (d, l[0], l[1]);
            }
        }
        let (tip, axis) = pose.unwrap_or(([f64::NAN; 3], [f64::NAN; 3]));
        let gap_doc = camcraft_machine::mesh::norm(camcraft_machine::mesh::sub(tip, tdoc));
        let to_model = if model_verts.is_empty() || tip[0].is_nan() { f64::NAN } else { dist_to_tris(tip, &model_verts) };
        let to_stock = if stock_verts.is_empty() || tip[0].is_nan() { f64::NAN } else { dist_to_tris(tip, &stock_verts) };
        let names: Vec<&str> = play.scene.bodies.iter().filter(|b| b.role == camcraft_machine::scene::Role::Machine && b.side != camcraft_machine::scene::Side::Enclosure && !b.change).map(|b| b.name.as_str()).collect();
        let mom = play.at(t);
        let body_boxes: Vec<String> = mom.as_ref().map(|m| m.bodies.iter().zip(&names).map(|((v, _), n)| format!("{}:{}", js_s(n), js_box(bbox(v.iter().copied())))).collect()).unwrap_or_default();
        let line = mom.as_ref().map_or(0, |m| m.line);
        let model_names: Vec<String> = camcraft_app::model::model_entities(&state.world).into_iter().map(|(n, _)| n).filter(|n| !state.hidden_in_view(n)).collect();
        let model_boxes: Vec<String> = model_names.iter().zip(&scene.parts).map(|(n, p)| format!("{}:{}", js_s(n), js_box(bbox(p.verts.iter().copied())))).collect();
        let (start_s, _) = camcraft_machine::timeline::starts(&play.read.segs);
        let (si, sf) = camcraft_machine::timeline::at_frac(&start_s, &play.read.segs, play.clocks.ours(t));
        let frames = play.read.segs.get(si).and_then(|g| play.scene.frames(&camcraft_machine::timeline::axes(g, sf)).ok());
        let body = |n: &str| play.scene.bodies.iter().position(|b| b.name == n);
        let mut gaps = Vec::new();
        for (a, b) in &contacts {
            let g = match (body(a), body(b), frames.as_ref()) {
                (Some(ia), Some(ib), Some(fr)) => {
                    let (ba, bb) = (&play.scene.bodies[ia], &play.scene.bodies[ib]);
                    let x = play.scene.place(fr, ba).inv().after(&play.scene.place(fr, bb));
                    ba.bvh.distance_under(&bb.bvh, &x, 50.0).map_or("null".into(), |d| format!("{d:.5}"))
                }
                _ => "null".into(),
            };
            gaps.push(format!("[{},{},{}]", js_s(a), js_s(b), g));
        }
        let seg_d = |p: [f64; 3], a: [f32; 6], b: [f32; 6]| -> f64 {
            let o = [f64::from(a[0]), f64::from(a[1]), f64::from(a[2])];
            let d = [f64::from(b[0]) - o[0], f64::from(b[1]) - o[1], f64::from(b[2]) - o[2]];
            let w = [p[0] - o[0], p[1] - o[1], p[2] - o[2]];
            let l2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
            let u = if l2 > 0.0 { ((w[0] * d[0] + w[1] * d[1] + w[2] * d[2]) / l2).clamp(0.0, 1.0) } else { 0.0 };
            ((w[0] - u * d[0]).powi(2) + (w[1] - u * d[1]).powi(2) + (w[2] - u * d[2]).powi(2)).sqrt()
        };
        // The floor grid's lines run the whole floor (4.8 m and longer); a path's never do.
        let span = |l: &[[f32; 6]; 2]| f64::from(l[1][0] - l[0][0]).hypot(f64::from(l[1][1] - l[0][1])).hypot(f64::from(l[1][2] - l[0][2]));
        let path: Vec<&[[f32; 6]; 2]> = ov.as_chunks::<2>().0.iter().filter(|l| span(l) < 2000.0).collect();
        let tip_to_overlay = path.iter().map(|l| seg_d(tip, l[0], l[1])).fold(f64::INFINITY, f64::min);
        let path_js: Vec<String> = path.iter().map(|l| format!("[{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}]", l[0][0], l[0][1], l[0][2], l[1][0], l[1][1], l[1][2])).collect();
        let outside = |v: [f32; 6]| -> f64 {
            match steel_box {
                Some((lo, hi)) => (0..3).map(|c| f64::from((lo[c] - 200.0 - v[c]).max(v[c] - hi[c] - 200.0).max(0.0))).fold(0.0, f64::max),
                None => 0.0,
            }
        };
        let (mut strays, mut stray_worst) = (0usize, 0.0f64);
        for l in ov.as_chunks::<2>().0.iter() {
            let (oa, ob) = (outside(l[0]), outside(l[1]));
            if (oa == 0.0) != (ob == 0.0) && oa.max(ob) > 500.0 {
                strays += 1;
                stray_worst = stray_worst.max(oa.max(ob));
            }
        }
        let turn_js = turn.map_or("null".into(), |(o, d, a)| format!("[{},{},{:.9}]", js_v(o), js_v(d), a));
        samples.push(format!(
            "{{\"k\":{k},\"seg\":{i},\"t\":{t:.4},\"op\":{},\"nc_line\":{line},\"doc\":{},\"frame\":{frame_js},\"turn\":{turn_js},\"tip\":{},\"axis\":{},\"turned_doc\":{},\"tip_to_turned_doc\":{gap_doc:.5},\"tip_to_model\":{to_model:.5},\"tip_to_stock\":{to_stock:.5},\"steel_box\":{},\"model_box\":{},\"stock_box\":{},\"overlay_lines\":{},\"overlay_longest\":{:.3},\"overlay_longest_ends\":[[{},{},{}],[{},{},{}]],\"machine_boxes\":{{{}}},\"model_boxes\":{{{}}},\"contacts\":[{}],\"tip_to_overlay\":{:.5},\"path_lines\":{},\"path\":[{}],\"strays\":{},\"stray_worst\":{:.1}}}",
            js_s(sc.ops.get(s.op).map_or("?", String::as_str)),
            js_v(doc),
            js_v(tip),
            js_v(axis),
            js_v(tdoc),
            js_box(steel_box),
            js_box(bbox(model_verts.iter().copied())),
            js_box(bbox(stock_verts.iter().copied())),
            ov.len() / 2,
            longest.0,
            longest.1[0], longest.1[1], longest.1[2], longest.2[0], longest.2[1], longest.2[2],
            body_boxes.join(","),
            model_boxes.join(","),
            gaps.join(","),
            tip_to_overlay,
            path.len(),
            path_js.join(","),
            strays,
            stray_worst
        ));
        if !shot_at.contains(&i) {
            continue;
        }
        let Some(gpu) = gpu.as_ref() else { continue };
        // The pictures as the window opens: its saved setup and path eyes, not the all-eyes-on measuring state (a reference
        // setup's fixtures would stand over the part and count as it).
        let measuring = (
            std::mem::replace(&mut state.shown_setups, opened.0.clone()),
            std::mem::replace(&mut state.hidden_paths, opened.1.clone()),
            std::mem::replace(&mut state.show_all_paths, opened.2),
        );
        let pic = super::super::world::collect(&state);
        let pic_ov = pic.overlay.flat();
        let pic_model: Vec<[f32; 3]> = pic.parts.iter().filter(|p| !p.stock && !steel(p)).flat_map(|p| p.verts.iter().copied()).collect();
        let mut view = View3D::new(&gpu.device, format, SHOT.0, SHOT.1);
        let mut eye = Some(crate::trace::eye::StockEye::new(&gpu.device, format).expect("the stock eye builds"));
        let centre = bbox(pic_model.iter().copied()).map_or(tip, |(lo, hi)| std::array::from_fn(|d| f64::from(lo[d] + hi[d]) / 2.0));
        let mut snap = |state: &mut crate::state::State, parts: &[crate::viewport::GpuPart], lines: &[[f32; 6]], cam: Camera| -> (Vec<u8>, u32, u32) {
            state.cam = cam;
            view.set_document(&gpu.device, &gpu.queue, parts);
            view.set_overlay(&gpu.device, &gpu.queue, lines);
            for _ in 0..2 {
                let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("m2-gate") });
                crate::egui_app::view_pass::encode(state, &mut view, &mut eye, &gpu.device, &gpu.queue, &mut enc, 1.0);
                gpu.queue.submit([enc.finish()]);
            }
            view.snapshot_rgba(&gpu.device, &gpu.queue).expect("readback")
        };
        for (tag, r) in [("near", radius), ("wide", radius * 3.0)] {
            let cam = Camera::frame(centre, r).toward([0.9, -1.3, 0.55]);
            let (bg, w, h) = snap(&mut state, &[], &[], cam);
            let steel_parts: Vec<crate::viewport::GpuPart> = pic.parts.iter().filter(|p| steel(p)).map(copy_part).collect();
            let model_parts: Vec<crate::viewport::GpuPart> = pic.parts.iter().filter(|p| !steel(p)).map(copy_part).collect();
            let count = |img: &[u8]| img.as_chunks::<4>().0.iter().zip(bg.as_chunks::<4>().0.iter()).filter(|(a, b)| (0..3).any(|c| (i32::from(a[c]) - i32::from(b[c])).abs() > 12)).count();
            let (st, _, _) = snap(&mut state, &steel_parts, &[], cam);
            let (mo, _, _) = snap(&mut state, &model_parts, &[], cam);
            let (full, _, _) = snap(&mut state, &pic.parts, &pic_ov, cam);
            let file = format!("shot-{k:02}-{tag}.png");
            let img = ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &full);
            let mut png = Vec::new();
            PngEncoder::new_with_quality(&mut png, CompressionType::Fast, FilterType::Adaptive)
                .write_image(img.as_raw(), img.width() as u32, img.height() as u32, image::ExtendedColorType::Rgba8)
                .expect("encode PNG");
            std::fs::write(out.join(&file), &png).expect("write png");
            pictures.push(format!("{{\"k\":{k},\"view\":\"{tag}\",\"file\":{},\"pixels\":{},\"machine_pixels\":{},\"model_pixels\":{},\"full_pixels\":{}}}", js_s(&file), (w * h), count(&st), count(&mo), count(&full)));
        }
        (state.shown_setups, state.hidden_paths, state.show_all_paths) = measuring;
    }
    let _ = write!(js, "\"gpu\": {},\n\"samples\": [\n  {}\n],\n\"pictures\": [\n  {}\n]\n}}\n", gpu.is_some(), samples.join(",\n  "), pictures.join(",\n  "));
    std::fs::write(out.join("probe.json"), js).expect("write probe.json");
}

/// The picked-face outline of a selected operation, measured on the frame the window paints (a gate rung,
/// local): every vertex egui draws in the pick ink (or its halo), and every pixel of the rendered frame in the pick ink,
/// against the box the document's models project to. Needle-thin picked faces stroked with uncapped
/// miters threw spikes thousands of pixels long (`pick_highlight_mesh.rs`). Judges nothing: writes
/// `<OUT>/pick_probe.json`. Env: CAMCRAFT_M2GATE_PROJECT, _OP (the operation to select), _OUT, _PICK (face|edge,
/// default face).
#[ignore = "machine 2 gate probe, run by the machine 2 view gate scripts with CAMCRAFT_M2GATE_* set"]
#[test]
fn m2_gate_probe_pick_outline_stays_on_the_part() {
    let var = |k: &str| std::env::var(format!("CAMCRAFT_M2GATE_{k}")).ok();
    let project = PathBuf::from(var("PROJECT").expect("CAMCRAFT_M2GATE_PROJECT"));
    let op = var("OP").expect("CAMCRAFT_M2GATE_OP");
    let out = PathBuf::from(var("OUT").expect("CAMCRAFT_M2GATE_OUT"));
    let pick = match var("PICK").as_deref() {
        Some("edge") => crate::state::GeoPick::Edge,
        _ => crate::state::GeoPick::Face,
    };
    std::fs::create_dir_all(&out).expect("OUT");
    let _gpu = crate::headless_gpu::gpu_guard();
    let _g = super::snapshot_guard();
    let opened = crate::headless_open::open(CommandKind::OpenProjectFile(project)).unwrap_or_else(|e| panic!("{e}")).state;
    let mut sh = super::ShellUi::blank();
    sh.state = opened;
    sh.state.machines_pane.user_dir = Some(None);
    sh.state.pending.push_back(CommandKind::Select(Some(op.clone())));
    sh.state.pending.push_back(CommandKind::FrameAll);
    sh.state.settle();
    sh.state.ui_target = crate::state::UiTarget::Operation(op.clone());
    sh.state.geo_pick = pick;
    sh.state.sync_ops_ui();
    let mut h = super::Harness::builder().with_size(egui::Vec2::new(1600.0, 1000.0)).build_ui_state(super::frame, sh);
    h.run_steps(6);
    let st = &h.state().state;
    let ([vx0, vy0], [vx1, vy1]) = st.viewport_rect;
    let (vw, vh) = ((vx1 - vx0).max(1.0), (vy1 - vy0).max(1.0));
    let mvp = st.cam.mvp(f64::from(vw) / f64::from(vh));
    // The document's models as drawn (no machine here), projected.
    let scene = super::super::world::collect(st);
    let mut part = (f32::MAX, f32::MAX, f32::MIN, f32::MIN);
    let mut nverts = 0usize;
    for p in scene.parts.iter().filter(|p| !p.stock) {
        for v in &p.verts {
            if let Some([u, w]) = crate::interact::project_uv(&mvp, v.map(f64::from)) {
                let (x, y) = (vx0 + u * vw, vy0 + w * vh);
                part = (part.0.min(x), part.1.min(y), part.2.max(x), part.3.max(y));
                nverts += 1;
            }
        }
    }
    let ink = crate::egui_app::ground_ink::overlay(crate::egui_app::ground_ink::Overlay::Pick);
    let pick_c = egui::Color32::from_rgb((ink[0] * 255.0).clamp(0.0, 255.0) as u8, (ink[1] * 255.0).clamp(0.0, 255.0) as u8, (ink[2] * 255.0).clamp(0.0, 255.0) as u8);
    let halo_c = egui::Color32::from_black_alpha(crate::pick_ink::HALO_ALPHA);
    let mut pts: Vec<egui::Pos2> = Vec::new();
    fn walk(s: &egui::Shape, pc: egui::Color32, hc: egui::Color32, out: &mut Vec<egui::Pos2>) {
        match s {
            egui::Shape::LineSegment { points, stroke } if stroke.color == pc || stroke.color == hc => out.extend(points.iter().copied()),
            egui::Shape::Path(p) if p.stroke.color == egui::epaint::ColorMode::Solid(pc) || p.stroke.color == egui::epaint::ColorMode::Solid(hc) => out.extend(p.points.iter().copied()),
            egui::Shape::Mesh(m) => out.extend(m.vertices.iter().filter(|v| v.color == pc || v.color == hc).map(|v| v.pos)),
            egui::Shape::Vec(v) => v.iter().for_each(|x| walk(x, pc, hc, out)),
            _ => {}
        }
    }
    for cs in &h.output().shapes {
        walk(&cs.shape, pick_c, halo_c, &mut pts);
    }
    let pick_box = pts.iter().fold((f32::MAX, f32::MAX, f32::MIN, f32::MIN), |b, p| (b.0.min(p.x), b.1.min(p.y), b.2.max(p.x), b.3.max(p.y)));
    let worst_out = pts.iter().map(|p| (part.0 - p.x).max(p.x - part.2).max(part.1 - p.y).max(p.y - part.3).max(0.0)).fold(0.0f32, f32::max);
    // The picture: pixels in the pick ink, inside the viewport.
    let img = h.render().expect("render");
    let (iw, ih) = (img.width() as usize, img.height() as usize);
    let raw = img.as_raw();
    let mut ink_box = (f32::MAX, f32::MAX, f32::MIN, f32::MIN);
    let (mut ink_px, mut ink_out_px, mut ink_worst) = (0usize, 0usize, 0.0f32);
    for y in (vy0.max(0.0) as usize)..(vy1.min(ih as f32) as usize) {
        for x in (vx0.max(0.0) as usize)..(vx1.min(iw as f32) as usize) {
            let o = 4 * (y * iw + x);
            let d = (i32::from(raw[o]) - i32::from(pick_c.r())).abs() + (i32::from(raw[o + 1]) - i32::from(pick_c.g())).abs() + (i32::from(raw[o + 2]) - i32::from(pick_c.b())).abs();
            if d <= 60 {
                let (fx, fy) = (x as f32, y as f32);
                ink_px += 1;
                ink_box = (ink_box.0.min(fx), ink_box.1.min(fy), ink_box.2.max(fx), ink_box.3.max(fy));
                let out_by = (part.0 - fx).max(fx - part.2).max(part.1 - fy).max(fy - part.3).max(0.0);
                if out_by > 0.0 {
                    ink_out_px += 1;
                    ink_worst = ink_worst.max(out_by);
                }
            }
        }
    }
    let png_path = out.join("pick_frame.png");
    let mut png = Vec::new();
    PngEncoder::new_with_quality(&mut png, CompressionType::Fast, FilterType::Adaptive)
        .write_image(raw, iw as u32, ih as u32, image::ExtendedColorType::Rgba8)
        .expect("encode PNG");
    std::fs::write(&png_path, &png).expect("write png");
    let bx = |b: (f32, f32, f32, f32)| if b.0 <= b.2 { format!("[{},{},{},{}]", b.0, b.1, b.2, b.3) } else { "null".into() };
    let js = format!(
        "{{\n\"op\": {},\n\"status\": {},\n\"viewport\": [{vx0},{vy0},{vx1},{vy1}],\n\"part_box\": {},\n\"part_verts\": {nverts},\n\"pick_rgb\": [{},{},{}],\n\"pick_vertices\": {},\n\"pick_box\": {},\n\"pick_worst_out_px\": {worst_out},\n\"ink_pixels\": {ink_px},\n\"ink_box\": {},\n\"ink_out_pixels\": {ink_out_px},\n\"ink_worst_out_px\": {ink_worst},\n\"picture\": {}\n}}\n",
        js_s(&op),
        js_s(&h.state().state.status),
        bx(part),
        pick_c.r(), pick_c.g(), pick_c.b(),
        pts.len(),
        bx(pick_box),
        bx(ink_box),
        js_s(&png_path.to_string_lossy())
    );
    std::fs::write(out.join("pick_probe.json"), js).expect("write pick_probe.json");
}
