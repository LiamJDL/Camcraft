//! The machine in Simulate (#2592's playback): the machine file's model posed by the document's own program on
//! Simulate's clock (`camcraft_app::machine_play`), drawn with the document. The tool rides the spindle, the bodies
//! in a hit wear the gouge colour, the stock is cut as it plays in Deviate's colours, and the program's hits and near
//! misses are found while it plays and stepped through on the row under the transport. View state, never a command: the machine and job files are this
//! session's own.
//! Provenance: our own.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, PoisonError, Weak};

use camcraft_app::machine_play::{MachinePlay, Moment, Stock};
use camcraft_app::sim::Script;

use crate::file_dialog::FileDialog;
use crate::state::State;
use crate::viewport::{GpuPart, STRUCK_CLASS};

/// The class machine steel's vertices carry: shaded darker than the document's models (`viewport/shader.rs`).
pub const STEEL_CLASS: f32 = 2.0;

/// A playback and the timeline it was built on, or why it could not be built.
type Built = (Weak<Script>, Result<Arc<MachinePlay>, String>);

/// A moment drawn, keyed on its input: the playback, Simulate's time and whether the findings are in.
type Drawn = ((usize, u64, bool), Arc<Moment>);

/// The machine in Simulate: the files, the playback built from them, and the moment last drawn.
#[derive(Default)]
pub struct MachineSim {
    pub machine: Option<PathBuf>,
    pub job: Option<PathBuf>,
    /// Drawn while Simulate plays.
    pub shown: bool,
    pub play: Option<Built>,
    /// The moment last drawn.
    moment: Mutex<Option<Drawn>>,
    /// Moments computed, for the frame-cost tests.
    pub(crate) computed: AtomicUsize,
}

/// The playback to draw and Simulate's time: Simulate up, the machine shown, built on Simulate's current timeline.
fn live(state: &State) -> Option<(&Arc<MachinePlay>, f64)> {
    let sim = state.sim.as_ref()?;
    let ms = &state.machine_sim;
    let (built_on, Ok(play)) = ms.play.as_ref().filter(|_| ms.shown)? else { return None };
    let (version, sc) = state.sim_script_cache.as_ref()?;
    (*version == state.doc_version && std::ptr::eq(built_on.as_ptr(), Arc::as_ptr(sc))).then_some((play, sim.t))
}

/// The setup the machine holds the work as, while it is drawn (`Some(None)`: a document without setups): the
/// document's models are posed in it, not in the active setup, which may turn the part another way.
pub(crate) fn setup(state: &State) -> Option<Option<&str>> {
    live(state).map(|(p, _)| Some(p.setup.as_str()).filter(|s| !s.is_empty()))
}

/// Whether the machine is drawn this frame: its own turn of the work then takes the place of Simulate's, the machine
/// standing upright and the work turning with its rotary axes.
pub(crate) fn shown(state: &State) -> bool {
    live(state).is_some()
}

/// The work's turn at the playhead while the machine is drawn (a point on its line, the line, radians).
pub(crate) fn turn(state: &State) -> Option<([f64; 3], [f64; 3], f64)> {
    moment(state)?.turn
}

/// The machine at the playhead, computed once per moment.
fn moment(state: &State) -> Option<Arc<Moment>> {
    let (play, t) = live(state)?;
    let key = (Arc::as_ptr(play) as usize, t.to_bits(), play.found.get().is_some());
    let mut cache = state.machine_sim.moment.lock().unwrap_or_else(PoisonError::into_inner);
    if let Some((k, m)) = cache.as_ref()
        && *k == key
    {
        return Some(Arc::clone(m));
    }
    let _span = crate::frame_cost::span("scene/parts.machine");
    let m = Arc::new(play.at(t)?);
    state.machine_sim.computed.fetch_add(1, Ordering::Relaxed);
    *cache = Some((key, Arc::clone(&m)));
    Some(m)
}

/// The machine's bodies at the playhead as model parts: steel, or the gouge colour while in a hit.
pub(crate) fn parts(state: &State) -> Vec<GpuPart> {
    let Some(m) = moment(state) else { return Vec::new() };
    let part = |(verts, hit): &(Vec<[f32; 3]>, bool)| GpuPart { verts: verts.clone(), selected: false, stock: false, fill: false, classes: vec![if *hit { STRUCK_CLASS } else { STEEL_CLASS }; verts.len()] };
    m.bodies.iter().map(part).collect()
}

/// The stock at the playhead while the machine is drawn, as far as the stock thread has cut it (the document's frame,
/// three classes to a facet), and whether it has caught up with the playhead.
pub(crate) fn stock(state: &State) -> Option<(Option<Arc<Stock>>, bool)> {
    let (play, t) = live(state)?;
    play.stock_at(t)
}

/// Where the program puts the tool at the playhead, as drawn (tip, axis tip to spindle): upright, in its spindle.
pub(crate) fn tool_pose(state: &State) -> Option<([f64; 3], [f64; 3])> {
    moment(state)?.tool
}

/// Whether the tool is in a hit at the playhead.
pub(crate) fn tool_hit(state: &State) -> bool {
    moment(state).is_some_and(|m| m.tool_hit)
}

/// The document's bodies in a hit at the playhead, by name.
pub(crate) fn struck(state: &State) -> Vec<String> {
    moment(state).map(|m| m.struck.clone()).unwrap_or_default()
}

fn pick(title: &str, what: &str, ext: &str) -> Option<PathBuf> {
    FileDialog::new().set_title(title).add_filter(what, &[ext]).pick_file()
}

fn name_of(p: Option<&Path>, none: &str) -> String {
    p.and_then(Path::file_name).map_or_else(|| none.to_owned(), |n| n.to_string_lossy().into_owned())
}

/// The Machine row under the transport: the machine and job files, Show, and what the check of the program found,
/// with a step to the next hit or near miss after the playhead.
pub(crate) fn row(ui: &mut egui::Ui, state: &mut State) {
    // The check and the stock are worked out off this thread: look again until both have caught up.
    if live(state).is_some_and(|(p, _)| p.found.get().is_none()) || stock(state).is_some_and(|(_, settled)| !settled) {
        ui.ctx().request_repaint_after(std::time::Duration::from_millis(50));
    }
    let sc = crate::egui_app::shell::cached_script(state);
    let ms = &mut state.machine_sim;
    let mut build = false;
    let mut go: Option<f64> = None;
    ui.horizontal(|ui| {
        ui.label("Machine");
        if ui.button(name_of(ms.machine.as_deref(), "Machine file...")).on_hover_text("The machine file whose model plays the program (.mch with a urdf block)").clicked()
            && let Some(p) = pick("Machine file", "Machine", "mch")
        {
            (ms.machine, ms.play, build) = (Some(p), None, ms.shown);
        }
        if ui.button(name_of(ms.job.as_deref(), "Job file...")).on_hover_text("Where each work offset sits on the machine, and the tool lengths").clicked()
            && let Some(p) = pick("Job file", "Job", "json")
        {
            (ms.job, ms.play, build) = (Some(p), None, ms.shown);
        }
        let ready = ms.machine.is_some() && ms.job.is_some();
        let current = ms.play.as_ref().is_some_and(|(w, _)| std::ptr::eq(w.as_ptr(), Arc::as_ptr(&sc)));
        if ui.add_enabled(ready, egui::Button::new(if ms.shown { "Hide" } else { "Show" })).on_hover_text("Play the posted program on the machine with Simulate").clicked() {
            ms.shown = !ms.shown;
            build = ms.shown && !current;
        }
        if !ms.shown || build {
            return;
        }
        if !current {
            build = ui.button("Rebuild").on_hover_text("Post the program again and play it on the machine").clicked();
            ui.label("the document changed");
            return;
        }
        match ms.play.as_ref().map(|(_, r)| r) {
            Some(Err(why)) => {
                ui.label(why.as_str());
            }
            Some(Ok(play)) => match play.found.get() {
                None => {
                    ui.label(format!("{}: checking the program", play.scene.title));
                }
                Some(Err(why)) => {
                    ui.label(why.as_str());
                }
                Some(Ok(found)) => {
                    let (hits, near) = found.rows.iter().fold((0, 0), |(h, n), r| if r.hit { (h + 1, n) } else { (h, n + 1) });
                    ui.label(format!("{}: {hits} hits, {near} near misses; {}", play.scene.title, play.stock_note()));
                    let t = state.sim.as_ref().map_or(0.0, |s| s.t);
                    for (label, want) in [("Next hit", true), ("Next near miss", false)] {
                        let next = found.rows.iter().filter(|r| r.hit == want && r.t > t + 1e-6).min_by(|a, b| a.t.total_cmp(&b.t));
                        if let Some(r) = next
                            && ui.button(label).on_hover_text(r.text.as_str()).clicked()
                        {
                            go = Some(r.t);
                        }
                    }
                }
            },
            None => {}
        }
    });
    if build && let (Some(m), Some(j)) = (ms.machine.clone(), ms.job.clone()) {
        let built = MachinePlay::build(&state.world, &m, &j, &sc);
        state.machine_sim.play = Some((Arc::downgrade(&sc), built));
    }
    if let (Some(t), Some(sim)) = (go, state.sim.as_mut()) {
        sim.t = t;
        sim.playing = false;
    }
}
