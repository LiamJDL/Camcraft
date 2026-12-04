//! The machine view: the program on a time line, the scene posed at any moment of it, and the window that plays it
//! (transport, readout, NC lines, the findings to click), or one picture of it into a PNG.
//! Provenance: our own; the window shows the drawing through egui-wgpu's native texture route.

use eframe::egui;
use rayon::prelude::*;

use crate::clash::{describe, Finding};
pub use crate::gpu::Camera;
use crate::gpu::{lin, m4_of, Draw, Gpu, What};
use crate::nc::{Ax, Kind, Read};
use std::sync::Arc;

use crate::mesh::V;
use crate::scene::{Role, Scene, Side};
use crate::stock;

/// The program on a time line, and what is drawn at any moment of it.
pub struct Play {
    pub scene: Scene,
    pub read: Read,
    pub found: Vec<Finding>,
    pub start: Vec<f64>,
    pub total: f64,
    pub show_enclosure: bool,
    pub show_frame: bool,
    pub show_trace: bool,
    /// The finished part, drawn inside the stock (off while the stock is cut: it shows through where they meet).
    pub show_part: bool,
    /// The program's cuts for the stock player, when a stock was given.
    pub stock: Option<Arc<stock::Plan>>,
    /// A cut stock mesh, in the platter's frame, is in the stock body's place.
    pub stock_cut: bool,
    platter: usize,
}

impl Play {
    #[must_use]
    pub fn new(scene: Scene, read: Read, found: Vec<Finding>) -> Play {
        let mut start = Vec::with_capacity(read.segs.len());
        let mut t = 0.0;
        for s in &read.segs {
            start.push(t);
            t += s.secs.max(0.0);
        }
        let platter = scene.machine.model.table_part().unwrap_or(0);
        let mut scene = scene;
        let stock = match stock::Plan::of(&scene, &read.segs) {
            Ok(p) => Some(Arc::new(p)),
            Err(e) => {
                scene.notes.push(format!("stock: not cut as the program plays: {e}"));
                None
            }
        };
        let show_part = stock.is_none();
        Play { scene, read, found, start, total: t, show_enclosure: true, show_frame: true, show_trace: true, show_part, stock, stock_cut: false, platter }
    }

    /// The piece of motion at time `t`, and how far along it.
    #[must_use]
    pub fn at_frac(&self, t: f64) -> (usize, f64) {
        if self.read.segs.is_empty() {
            return (0, 0.0);
        }
        let i = self.start.partition_point(|&s| s <= t).saturating_sub(1).min(self.read.segs.len() - 1);
        let g = &self.read.segs[i];
        (i, if g.secs > 0.0 { ((t - self.start[i]) / g.secs).clamp(0.0, 1.0) } else { 1.0 })
    }

    /// Where the view first looks: the middle of the stock (else the part) at the program's start.
    #[must_use]
    pub fn home(&self) -> Camera {
        let b = self.scene.bodies.iter().find(|b| b.role == Role::Stock).or_else(|| self.scene.bodies.iter().find(|b| b.role == Role::Part));
        let c = b.and_then(|b| {
            let (lo, hi) = b.bvh.bounds()?;
            let fr = self.scene.frames(&self.at(0.0).1).ok()?;
            Some(self.scene.place(&fr, b).apply([(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0]))
        });
        c.map_or_else(Camera::default, |target| Camera { target, dist: 900.0, ..Camera::default() })
    }

    /// The tool tip in the machine frame at time `t`.
    #[must_use]
    pub fn tip(&self, t: f64) -> Option<V> {
        let (i, p) = self.at(t);
        let len = self.scene.lengths.get(&self.read.segs.get(i)?.tool).copied().unwrap_or(0.0);
        let fr = self.scene.frames(&p).ok()?;
        Some(fr[self.scene.machine.model.tool_part()?].apply([0.0, 0.0, -len]))
    }

    /// The piece of motion at time `t`, and the axes there.
    #[must_use]
    pub fn at(&self, t: f64) -> (usize, Ax) {
        let (i, f) = self.at_frac(t);
        let Some(g) = self.read.segs.get(i) else { return (0, [0.0; 5]) };
        let mut p = [0.0; 5];
        for k in 0..5 {
            p[k] = g.a[k] + (g.b[k] - g.a[k]) * f;
        }
        (i, p)
    }

    /// The tool tip's path in the platter's frame: two vertices of 7 floats (position, colour) per piece.
    #[must_use]
    pub fn trace(&self) -> Vec<f32> {
        let head = self.scene.machine.model.tool_part().unwrap_or(0);
        let tip = |p: &Ax, tool: u32| -> [f32; 3] {
            let Ok(fr) = self.scene.frames(p) else { return [0.0; 3] };
            let len = self.scene.lengths.get(&tool).copied().unwrap_or(0.0);
            let m = fr[head].apply([0.0, 0.0, -len]);
            let q = fr[self.platter].inv().apply(m);
            [q[0] as f32, q[1] as f32, q[2] as f32]
        };
        self.read
            .segs
            .par_iter()
            .flat_map_iter(|g| {
                let c = lin(if g.kind == Kind::Rapid { [1.0, 0.55, 0.15, 1.0] } else { [0.2, 0.85, 0.75, 1.0] });
                let (a, b) = (tip(&g.a, g.tool), tip(&g.b, g.tool));
                [a[0], a[1], a[2], c[0], c[1], c[2], c[3], b[0], b[1], b[2], c[0], c[1], c[2], c[3]]
            })
            .collect()
    }

    /// What is drawn at time `t`.
    pub fn draws(&self, t: f64) -> Result<Vec<Draw>, String> {
        let (i, p) = self.at(t);
        let frames = self.scene.frames(&p)?;
        let tool = self.read.segs.get(i).map_or(0, |g| g.tool);
        let mut hot: Vec<(usize, bool)> = Vec::new();
        for f in &self.found {
            if f.segs.0 <= i && i <= f.segs.1 {
                hot.push((f.a, f.min <= 0.0));
                hot.push((f.b, f.min <= 0.0));
            }
        }
        let mut out = Vec::new();
        for (k, b) in self.scene.bodies.iter().enumerate() {
            if b.tool.is_some_and(|t| t != tool) || (b.side == Side::Enclosure && !self.show_enclosure) || (b.side == Side::Frame && !self.show_frame) || (b.role == Role::Part && !self.show_part) {
                continue;
            }
            let base: [f32; 4] = match (b.role, b.name.as_str()) {
                (Role::Machine, "enclosure") => [0.75, 0.77, 0.80, 0.10],
                (Role::Machine, "table") => [0.40, 0.42, 0.46, 1.0],
                (Role::Machine, "tr_body") => [0.30, 0.32, 0.35, 1.0],
                (Role::Machine, "cradle") => [0.48, 0.50, 0.55, 1.0],
                (Role::Machine, "platter") => [0.66, 0.68, 0.70, 1.0],
                (Role::Machine, "head") => [0.33, 0.35, 0.39, 1.0],
                (Role::Machine, "spindle") => [0.58, 0.59, 0.61, 1.0],
                (Role::Machine, _) => [0.46, 0.48, 0.51, 1.0],
                (Role::Fixture, _) => [0.82, 0.58, 0.22, 1.0],
                (Role::Part, _) => [0.28, 0.58, 0.88, 1.0],
                (Role::Stock, _) if self.stock_cut => [0.74, 0.76, 0.80, 1.0],
                (Role::Stock, _) => [0.80, 0.80, 0.76, 0.28],
                (Role::Cutter, _) => [0.96, 0.82, 0.28, 1.0],
                (Role::Holder, _) => [0.24, 0.24, 0.28, 1.0],
            };
            let color = match hot.iter().find(|(h, _)| *h == k) {
                Some((_, true)) => [0.95, 0.12, 0.10, base[3].max(0.6)],
                Some((_, false)) => [1.0, 0.55, 0.05, base[3].max(0.6)],
                None => base,
            };
            let at = if self.stock_cut && b.role == Role::Stock { frames[self.platter] } else { self.scene.place(&frames, b) };
            out.push(Draw { what: What::Body(k), model: m4_of(&at), color: lin(color) });
        }
        if self.show_trace {
            let m = m4_of(&frames[self.platter]);
            let done = 2 * (i as u32 + 1);
            out.push(Draw { what: What::Trace(0, done), model: m, color: [1.0; 4] });
            out.push(Draw { what: What::Trace(done, u32::MAX), model: m, color: [0.07, 0.07, 0.07, 1.0] });
        }
        Ok(out)
    }

    /// The start time of the first piece of the next (`+1`) or previous (`-1`) NC line that moves.
    fn step_line(&self, t: f64, dir: i32) -> f64 {
        let (i, _) = self.at(t);
        let cur = self.read.segs.get(i).map_or(0, |g| g.line);
        if dir > 0 {
            self.read.segs.iter().position(|g| g.line > cur).map_or(self.total, |k| self.start[k])
        } else {
            let Some(prev) = self.read.segs[..i].iter().rev().find(|g| g.line < cur).map(|g| g.line) else { return 0.0 };
            let k = self.read.segs.iter().position(|g| g.line == prev).unwrap_or(0);
            self.start[k]
        }
    }
}

/// Renders one picture of the program at the start of NC line `line` (0 = the end) into a PNG, on its own GPU device.
pub fn shot(play: &mut Play, path: &str, line: usize, cam: &Camera, size: [u32; 2]) -> Result<(), String> {
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle_from_env());
    let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions { power_preference: wgpu::PowerPreference::HighPerformance, compatible_surface: None, force_fallback_adapter: false, ..Default::default() })).map_err(|e| format!("gpu: {e}"))?;
    let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default())).map_err(|e| format!("gpu: {e}"))?;
    let mut gpu = Gpu::new(device, queue, &play.scene, &play.trace());
    let t = if line == 0 { play.total } else { play.read.segs.iter().position(|g| g.line >= line).map_or(play.total, |k| play.start[k]) };
    if let Some(plan) = play.stock.clone() {
        let (i, f) = play.at_frac(t);
        let (run, k, _) = plan.moves_at(i, f);
        gpu.set_body(plan.body, &stock::cut_to(&plan, run, k)?);
        play.stock_cut = true;
    }
    let mut cam = *cam;
    if cam.target[0].is_nan() {
        cam.target = play.tip(t).ok_or("no tool tip at that moment to aim at")?;
    }
    gpu.render(size, &cam, &play.draws(t)?);
    let (w, h, px) = gpu.pixels()?;
    write_png(path, w, h, &px)
}

fn write_png(path: &str, w: u32, h: u32, px: &[u8]) -> Result<(), String> {
    let file = std::fs::File::create(path).map_err(|e| format!("{path}: {e}"))?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(file), w, h);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    enc.write_header().and_then(|mut wr| wr.write_image_data(px)).map_err(|e| format!("{path}: {e}"))
}

struct App {
    play: Play,
    gpu: Gpu,
    renderer: std::sync::Arc<egui::mutex::RwLock<egui_wgpu::Renderer>>,
    tex: Option<egui::TextureId>,
    cam: Camera,
    t: f64,
    playing: bool,
    speed: f64,
    error: Option<String>,
    /// `CAMCRAFT_MACHINE_SNAP=<png>`: the window photographs itself at the first finding and closes (a self-check).
    snap: Option<String>,
    frames: u32,
    /// The stock being cut as the program plays.
    live: Option<stock::Live>,
    began: std::time::Instant,
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        if let Some(path) = self.snap.clone() {
            self.frames += 1;
            if self.frames == 1 {
                self.go_to(self.play.found.first().map_or(self.play.total * 0.5, |f| f.t));
            } else if self.frames >= 12 && (self.live.as_ref().is_none_or(stock::Live::settled) || self.began.elapsed().as_secs() > 300) {
                self.snap = None;
                let ctx = ui.ctx().clone();
                ui.ctx().send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::ScreenshotCallback::new(move |img| {
                    let px: Vec<u8> = img.pixels.iter().flat_map(|c| c.to_srgba_unmultiplied()).collect();
                    let (w, h) = (u32::try_from(img.size[0]).unwrap_or(0), u32::try_from(img.size[1]).unwrap_or(0));
                    match write_png(&path, w, h, &px) {
                        Ok(()) => println!("window picture {path}"),
                        Err(e) => eprintln!("camcraft-machine: {e}"),
                    }
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                    ctx.request_repaint();
                })));
            }
            ui.ctx().request_repaint();
        }
        if self.playing {
            let dt = f64::from(ui.input(|i| i.stable_dt));
            self.t = (self.t + dt * self.speed).min(self.play.total);
            if self.t >= self.play.total {
                self.playing = false;
            }
            ui.ctx().request_repaint();
        }
        self.cut_stock(ui.ctx());
        egui::Panel::right("side").default_size(430.0).show(ui, |ui| self.side(ui));
        egui::Panel::bottom("transport").show(ui, |ui| self.transport(ui));
        egui::CentralPanel::no_frame().show(ui, |ui| self.view(ui));
    }
}

impl App {
    /// Jumps to time `t`, paused, with the camera on the tool tip.
    fn go_to(&mut self, t: f64) {
        self.t = t;
        self.playing = false;
        if let Some(p) = self.play.tip(t) {
            self.cam.target = p;
            self.cam.dist = 900.0;
        }
    }

    /// Asks the stock player for this moment, and shows the newest cut stock it has meshed.
    fn cut_stock(&mut self, ctx: &egui::Context) {
        let (Some(live), Some(plan)) = (&mut self.live, &self.play.stock) else { return };
        let (i, f) = self.play.at_frac(self.t);
        let (run, k, frac) = plan.moves_at(i, f);
        live.ask(run, k, frac);
        match live.poll() {
            Some(Ok(tris)) => {
                self.gpu.set_body(plan.body, &tris);
                self.play.stock_cut = true;
            }
            Some(Err(e)) => {
                self.error = Some(format!("stock: {e}"));
                self.live = None;
                return;
            }
            None => {}
        }
        if !live.settled() {
            ctx.request_repaint_after(std::time::Duration::from_millis(60));
        }
    }

    fn view(&mut self, ui: &mut egui::Ui) {
        let (rect, resp) = ui.allocate_exact_size(ui.available_size(), egui::Sense::click_and_drag());
        let d = resp.drag_delta();
        if resp.dragged_by(egui::PointerButton::Primary) {
            self.cam.orbit(f64::from(d.x), f64::from(d.y));
        } else if resp.dragged_by(egui::PointerButton::Secondary) || resp.dragged_by(egui::PointerButton::Middle) {
            self.cam.pan(f64::from(d.x), f64::from(d.y));
        }
        if resp.hovered() {
            let s = ui.input(|i| i.smooth_scroll_delta.y);
            if s != 0.0 {
                self.cam.dist = (self.cam.dist * (-f64::from(s) * 0.0015).exp()).clamp(50.0, 20_000.0);
            }
        }
        let ppp = ui.ctx().pixels_per_point();
        let size = [(rect.width() * ppp) as u32, (rect.height() * ppp) as u32];
        let draws = match self.play.draws(self.t) {
            Ok(d) => d,
            Err(e) => {
                self.error = Some(e);
                return;
            }
        };
        let fresh = self.gpu.render(size, &self.cam, &draws);
        let Some(view) = self.gpu.shown_view() else { return };
        let mut r = self.renderer.write();
        let id = match self.tex {
            Some(id) if fresh => {
                r.update_egui_texture_from_wgpu_texture(&self.gpu.device, view, wgpu::FilterMode::Linear, id);
                id
            }
            Some(id) => id,
            None => r.register_native_texture(&self.gpu.device, view, wgpu::FilterMode::Linear),
        };
        drop(r);
        self.tex = Some(id);
        ui.painter().image(id, rect, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), egui::Color32::WHITE);
    }

    fn transport(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            if ui.button("⏮").on_hover_text("start").clicked() {
                self.t = 0.0;
            }
            if ui.button("◀ line").clicked() {
                self.t = self.play.step_line(self.t, -1);
                self.playing = false;
            }
            if ui.button(if self.playing { "⏸ pause" } else { "▶ play" }).clicked() {
                if self.t >= self.play.total {
                    self.t = 0.0;
                }
                self.playing = !self.playing;
            }
            if ui.button("line ▶").clicked() {
                self.t = self.play.step_line(self.t, 1);
                self.playing = false;
            }
            if ui.button("⏭").on_hover_text("end").clicked() {
                self.t = self.play.total;
            }
            ui.add(egui::Slider::new(&mut self.speed, 0.1..=2000.0).logarithmic(true).text("x speed"));
        });
        let total = self.play.total.max(1e-6);
        ui.spacing_mut().slider_width = (ui.available_width() - 120.0).max(100.0);
        ui.add(egui::Slider::new(&mut self.t, 0.0..=total).show_value(false));
    }

    fn side(&mut self, ui: &mut egui::Ui) {
        let (i, p) = self.play.at(self.t);
        let g = self.play.read.segs.get(i).copied();
        let line = g.map_or(0, |g| g.line);
        let mmss = |s: f64| format!("{}:{:02}", (s / 60.0) as u64, (s % 60.0) as u64);
        ui.heading(&self.play.scene.title);
        if let Some(e) = &self.error {
            ui.colored_label(egui::Color32::RED, e);
        }
        ui.monospace(format!(
            "line {line}   T{}   {}\nX{:10.3}  Y{:10.3}  Z{:10.3}\nA{:10.3}  B{:10.3}   (machine)\n{} of {}",
            g.map_or(0, |g| g.tool),
            g.map_or("", |g| if g.kind == Kind::Rapid { "rapid" } else { "feed" }),
            p[0],
            p[1],
            p[2],
            p[3],
            p[4],
            mmss(self.t),
            mmss(self.play.total)
        ));
        ui.separator();
        let text = &self.play.read.text;
        for n in line.saturating_sub(4).max(1)..=(line + 4).min(text.len()) {
            let s = format!("{n:6}  {}", text[n - 1]);
            if n == line {
                ui.label(egui::RichText::new(s).monospace().strong().color(egui::Color32::from_rgb(255, 210, 90)));
            } else {
                ui.label(egui::RichText::new(s).monospace().weak());
            }
        }
        ui.separator();
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.play.show_enclosure, "enclosure");
            ui.checkbox(&mut self.play.show_frame, "base, column");
            ui.checkbox(&mut self.play.show_trace, "tool path");
            ui.checkbox(&mut self.play.show_part, "finished part");
            if ui.button("reset view").clicked() {
                self.cam = self.play.home();
            }
        });
        ui.separator();
        let hits = self.play.found.iter().filter(|f| f.min <= 0.0).count();
        ui.label(egui::RichText::new(format!("{hits} hits, {} near misses (click one to go there)", self.play.found.len() - hits)).strong());
        let mut jump = None;
        egui::ScrollArea::vertical().max_height(ui.available_height() * 0.6).show(ui, |ui| {
            for (k, f) in self.play.found.iter().enumerate() {
                let col = if f.min <= 0.0 { egui::Color32::from_rgb(255, 90, 80) } else { egui::Color32::from_rgb(255, 170, 60) };
                let here = f.segs.0 <= i && i <= f.segs.1;
                if ui.selectable_label(here, egui::RichText::new(describe(&self.play.scene, f)).color(col).small()).clicked() {
                    jump = Some(k);
                }
            }
        });
        if let Some(k) = jump {
            self.go_to(self.play.found[k].t);
        }
        egui::CollapsingHeader::new("notes").show(ui, |ui| {
            for n in self.play.scene.notes.iter().chain(&self.play.read.notes) {
                ui.label(egui::RichText::new(n).small());
            }
        });
    }
}

/// Opens the window and plays the program.
pub fn run(play: Play, title: &str) -> Result<(), String> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1700.0, 1000.0]).with_title(title),
        renderer: eframe::Renderer::Wgpu,
        ..Default::default()
    };
    eframe::run_native(
        title,
        options,
        Box::new(move |cc| {
            let rs = cc.wgpu_render_state.clone().ok_or("no wgpu render state")?;
            let trace = play.trace();
            let gpu = Gpu::new(rs.device.clone(), rs.queue.clone(), &play.scene, &trace);
            let live = play.stock.clone().map(stock::Live::start).transpose()?;
            let snap = std::env::var("CAMCRAFT_MACHINE_SNAP").ok();
            let cam = play.home();
            Ok(Box::new(App { play, gpu, renderer: rs.renderer.clone(), tex: None, cam, t: 0.0, playing: false, speed: 20.0, error: None, snap, frames: 0, live, began: std::time::Instant::now() }))
        }),
    )
    .map_err(|e| format!("window: {e}"))
}
