//! The machine in Simulate: the posted program played on the machine file's model, with the setup's own fixtures,
//! stock, part and tools (the machine check's scene, [`machine_check::scene_of`]), on Simulate's own clock. Simulate
//! plays the toolpaths; the machine plays the program, which also holds what only the post adds (the tool changes,
//! the trunnion turning, the retracts). [`Clocks`] puts Simulate's moments on the program's by the points both reach:
//! each program line's own world position (`Posted::line_pos`), so the timing needs no machine geometry, and where
//! the machine puts the tool against where the toolpath has it is the machine's own answer.
//!
//! The machine is drawn upright ([`timeline::upright`]): it stands as it does on the shop floor, its table held level,
//! and the work turns with the rotary axes, so the document's models, stock and toolpaths ride the same turn.
//!
//! The program's hits and near misses are found by the machine check's sweep on a thread of their own, and the stock
//! is cut as it plays on another (`camcraft_machine::stock`): every setup on the one platter, where CamCraft's field
//! view draws one setup's stock. Each picture goes back into the document's frame, to ride the work's turn, and is
//! judged facet by facet by Deviate's own law (`machined_classes`) against the setup's part.
//!
//! Provenance: our own.

use std::path::Path;

use flecs_ecs::core::WorldGet;
use std::sync::{Arc, Mutex, OnceLock, PoisonError};

use camcraft_machine::clash::{self, Finding};
use camcraft_machine::nc::{self, Kind, Read};
use camcraft_machine::mesh::{Tri, Xf};
use camcraft_machine::scene::{Role, Scene, Side};
use camcraft_machine::stock::{Live, Plan};
use camcraft_machine::timeline::{self, Clocks};
use camcraft_sim::stock_sim::preview::{pack_target, DistanceLattice};
use flecs_ecs::prelude::World;

use crate::geometry::{Point3, Triangle};
use crate::schema::{MachineView, MachineViewDef};
use crate::{machine_check, machined_classes, posting, sim, stock_view};

/// A run closer than this is a near miss, mm (the machine check's own default).
const NEAR: f64 = 5.0;

/// A Simulate move and a program line meet when their points are this close, mm: both are the toolpath's own numbers.
const MEET: f64 = 1e-3;

/// The stock picture puts a wall anywhere in the lattice cell it crosses, so a facet is judged clean within this many
/// cells more than the program's tolerance (CamCraft's own field mesh lands within 0.15, `preview::gate_tol`).
const PICTURE_SLACK: f64 = 0.5;

/// One finding, for the list: its moment on Simulate's clock, whether it is a hit, and its words.
#[derive(Clone, Debug)]
pub struct Row {
    pub t: f64,
    pub hit: bool,
    pub text: String,
}

/// The program's findings: each one, and its row.
pub struct Found {
    pub list: Vec<Finding>,
    pub rows: Vec<Row>,
}

/// The machine at one of Simulate's moments, drawn upright.
pub struct Moment {
    /// Each of the machine's own bodies drawn: its triangles' corners, three to a triangle, and whether it is in a hit.
    pub bodies: Vec<(Vec<[f32; 3]>, bool)>,
    /// The tool tip and its axis (tip to spindle), where the program puts them.
    pub tool: Option<([f64; 3], [f64; 3])>,
    /// The tool is in a hit.
    pub tool_hit: bool,
    /// The setup's own bodies in a hit, by name.
    pub struck: Vec<String>,
    /// The NC line playing (1-based).
    pub line: usize,
    /// The work's turn into the drawing (a point on its line, the line, radians, right-handed): the document's models,
    /// stock and toolpaths ride it. `None` while the work sits level.
    pub turn: Option<([f64; 3], [f64; 3], f64)>,
}

pub struct MachinePlay {
    pub scene: Scene,
    pub read: Read,
    start: Vec<f64>,
    pub clocks: Clocks,
    /// The setup whose fixtures, stock and part are placed.
    pub setup: String,
    /// The findings, once the sweep is done.
    pub found: OnceLock<Result<Found, String>>,
    /// The stock cut as it plays, or why it is not.
    stock: Result<Cutting, String>,
}

/// The stock at a moment: its facets in the document's frame, and three classes to a facet (0 clean, 1 rest, 2 gouge,
/// 3 unjudged: `machined_classes`).
pub struct Stock {
    pub tris: Vec<Triangle>,
    pub classes: Vec<f32>,
}

/// The stock thread, the newest picture and the thread's last failure.
type Shown = (Live<Stock>, Option<Arc<Stock>>, Option<String>);

/// The stock thread and what it has made.
struct Cutting {
    plan: Arc<Plan>,
    /// A facet within this of the part is clean, mm.
    gate: f64,
    live: Mutex<Shown>,
}

impl Cutting {
    /// The stock thread on `scene`'s stock and `read`'s feeds, judging against the setup's part at `tol` (`None`: the
    /// model is too coarse for the program's tolerance, and every facet is unjudged).
    fn start(scene: &Scene, read: &Read, tol: Option<f64>) -> Result<Cutting, String> {
        let plan = Arc::new(Plan::of(scene, &read.segs)?);
        let (cell, back) = (plan.cell, scene.bodies[plan.body].local.inv());
        let part: Vec<Triangle> = scene.bodies.iter().filter(|b| b.role == Role::Part).flat_map(|b| b.bvh.tris.iter().map(|t| tri(t, &Xf::ID))).collect();
        let gate = tol.unwrap_or(crate::stock_sim::DEV_TOL) + PICTURE_SLACK * cell;
        // The part as a field, signed on its first use on the thread.
        let target: OnceLock<Option<DistanceLattice>> = OnceLock::new();
        let finish = move |mesh: Vec<Tri>| {
            let lattice = target.get_or_init(|| tol.and_then(|_| stock_view::build_target(&part, cell).0).and_then(|t| t.field().and_then(pack_target)));
            let tris: Vec<Triangle> = mesh.iter().map(|t| tri(t, &back)).collect();
            let classes = machined_classes::facet_classes(&tris, lattice.as_ref(), gate).into_iter().flat_map(|k| [k; 3]).collect();
            Stock { tris, classes }
        };
        let live = Live::start(Arc::clone(&plan), finish)?;
        Ok(Cutting { plan, gate, live: Mutex::new((live, None, None)) })
    }
}

/// A triangle of the machine check moved by `x`, as the document's.
fn tri(t: &Tri, x: &Xf) -> Triangle {
    let p = |v: [f64; 3]| {
        let q = x.apply(v);
        Point3::new(q[0], q[1], q[2])
    };
    Triangle::new(p(t[0]), p(t[1]), p(t[2]))
}

impl MachinePlay {
    /// The document's own post (nothing written) played on `machine`, the control's half from `job`, on the clock of
    /// Simulate's `script`; the sweep for its findings started.
    ///
    /// # Errors
    /// The refusal of the post, the job file, the machine file or the document, by name.
    pub fn build(world: &World, machine: &Path, job: &Path, script: &sim::Script) -> Result<Arc<MachinePlay>, String> {
        let (scene, setup) = machine_check::scene_of(world, machine, job, None)?;
        let posted = posting::post_setup_unwritten(world)?;
        let rules = nc::Rules { straight_rapids: false, change: scene.change };
        let read = nc::read_with(&posted.program, &scene.offsets, &scene.lengths, [0.0; 5], &rules);
        let (start, _) = timeline::starts(&read.segs);
        let ours = timeline::line_ends(&read.segs, &start, |line| line.checked_sub(1).and_then(|l| posted.line_pos.get(l).copied().flatten()));
        let theirs: Vec<([f64; 3], f64)> = script.segs.iter().zip(&script.cum).map(|(s, c)| ([s.to.x, s.to.y, s.to.z], c - s.dwell)).collect();
        let clocks = Clocks::of(&theirs, &ours, MEET);
        let stock = Cutting::start(&scene, &read, crate::model_fidelity::program_tol(world).ok());
        let play = Arc::new(MachinePlay { scene, read, start, clocks, setup, found: OnceLock::new(), stock });
        #[cfg(not(target_arch = "wasm32"))]
        {
            let p = Arc::clone(&play);
            std::thread::spawn(move || {
                let _ = p.found.set(p.sweep());
            });
        }
        #[cfg(target_arch = "wasm32")]
        let _ = play.found.set(Err("the findings are read in the desktop app".into()));
        Ok(play)
    }

    fn sweep(&self) -> Result<Found, String> {
        let list = clash::sweep(&self.scene, &self.read.segs, NEAR)?.found;
        let assumed = |f: &Finding| self.scene.bodies[f.a].assumed || self.scene.bodies[f.b].assumed;
        let rows = list.iter().map(|f| Row { t: self.clocks.theirs(f.t), hit: f.min <= 0.0 && !assumed(f), text: clash::describe(&self.scene, f) }).collect();
        Ok(Found { list, rows })
    }

    /// The stock at Simulate's moment `t`, asked of the stock thread: the newest picture it has made (none yet while it
    /// first cuts every run), and whether that is the moment asked for. `None`: the stock is not cut (`stock_note`).
    #[must_use]
    pub fn stock_at(&self, t: f64) -> Option<(Option<Arc<Stock>>, bool)> {
        let c = self.stock.as_ref().ok()?;
        let (i, f) = timeline::at_frac(&self.start, &self.read.segs, self.clocks.ours(t));
        let (run, k, frac) = c.plan.moves_at(i, f);
        let mut g = c.live.lock().unwrap_or_else(PoisonError::into_inner);
        let (live, shown, failed) = &mut *g;
        live.ask(run, k, frac);
        match live.poll() {
            Some(Ok(s)) => (*shown, *failed) = (Some(Arc::new(s)), None),
            Some(Err(e)) => *failed = Some(e),
            None => {}
        }
        Some((shown.clone(), live.settled()))
    }

    /// What the stock shows, in words: how finely it is judged, or why it is not cut.
    #[must_use]
    pub fn stock_note(&self) -> String {
        match &self.stock {
            Ok(c) => match &c.live.lock().unwrap_or_else(PoisonError::into_inner).2 {
                Some(e) => format!("stock: {e}"),
                None => format!("stock judged to {:.2} mm", c.gate),
            },
            Err(e) => format!("stock not cut: {e}"),
        }
    }

    /// The machine at Simulate's moment `t`.
    #[must_use]
    pub fn at(&self, t: f64) -> Option<Moment> {
        let (i, f) = timeline::at_frac(&self.start, &self.read.segs, self.clocks.ours(t));
        let g = self.read.segs.get(i)?;
        let p = timeline::axes(g, f);
        let frames = self.scene.frames(&p).ok()?;
        let (show, turn) = timeline::upright(&self.scene, &p, &frames)?;
        let mut hit = vec![false; self.scene.bodies.len()];
        if let Some(Ok(found)) = self.found.get() {
            for (x, row) in found.list.iter().zip(&found.rows) {
                if row.hit && x.segs.0 <= i && i <= x.segs.1 {
                    (hit[x.a], hit[x.b]) = (true, true);
                }
            }
        }
        // The changer's arm only while it stands swung down; the tool, fixtures, stock and part are the document's.
        // The job file's own hardware is no document model (the one work body stated as solids): it is drawn here.
        let drawn = |b: &camcraft_machine::scene::Body| {
            (b.role == Role::Machine && b.side != Side::Enclosure && (!b.change || (g.kind == Kind::Change && g.trip.is_none())))
                || (b.role == Role::Fixture && b.side == Side::Work && !b.solids.is_empty())
        };
        let bodies = self
            .scene
            .bodies
            .iter()
            .enumerate()
            .filter(|(_, b)| drawn(b))
            .map(|(k, b)| {
                let x = show.after(&self.scene.place(&frames, b));
                let verts = b.bvh.tris.iter().flat_map(|tri| tri.map(|v| x.apply(v).map(|c| c as f32))).collect();
                (verts, hit[k])
            })
            .collect();
        let tool = timeline::tip(&self.scene, g, f, &p).map(|(tip, axis)| (show.apply(tip), show.rot(axis)));
        let tool_hit = self.scene.bodies.iter().zip(&hit).any(|(b, h)| *h && b.tool.is_some());
        let struck = self.scene.bodies.iter().zip(&hit).filter(|(b, h)| **h && b.side == Side::Work && b.role != Role::Machine).map(|(b, _)| b.name.clone()).collect();
        Some(Moment { bodies, tool, tool_hit, struck, line: g.line, turn })
    }
}

/// The document's machine view: the machine and job files Simulate plays on, `None` when it names none.
#[must_use]
pub fn view_of(world: &World) -> Option<MachineView> {
    world.try_get::<&MachineViewDef>(|v| v.0.clone()).unwrap_or_default()
}

/// Write the singleton. For `SetMachineView` and the project reader.
pub fn view_set(world: &World, v: Option<MachineView>) {
    world.set(MachineViewDef(v));
}
