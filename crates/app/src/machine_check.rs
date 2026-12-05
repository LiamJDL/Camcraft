//! The machine check (#2592): the program played on the machine file's own model (its URDF), with the setup's own
//! fixtures, stock, part and tools on it, and every hit and near miss named by its NC line. The machine, its moves and
//! the judging are `camcraft_machine`'s; this reads the document into its inputs, so what the setup shows is what is
//! checked: the tools as the collision laws judge them (`sim_tool_body::for_operation`'s reads), the fixtures, stock
//! and part in the setup's frame, put in its work offset's program frame by the post's own origin law.
//!
//! The control's half - where each work offset sits on the machine, which one is the trunnion's, the measured tool
//! lengths - is not in the document yet: it comes from a job file (`camcraft_machine::scene::Inputs::control_of`).
//!
//! Provenance: our own.

use std::path::Path;

use camcraft_machine::mesh::{Tri, Xf};
use camcraft_machine::scene::{self, Inputs, Piece, Role, Scene, Shape, ToolSpec, WorkBody};
use camcraft_machine::{clash, nc, report};
use flecs_ecs::prelude::World;

use crate::geometry::Triangle;
use crate::tools::ToolKind;
use crate::{model, posting, setup, setup_align, setup_offsets, tool_body};

/// A tool length (mm) the job file and the tool's own stack may differ by before it is said.
const LENGTH_SAID: f64 = 0.5;

/// What the check found.
#[derive(Debug)]
pub struct Checked {
    /// The setup whose fixtures, stock and part were placed.
    pub setup: String,
    pub hits: usize,
    pub near: usize,
    /// Findings on an assumed zone (the machine file's warn_only parts): warnings, never hits.
    pub warned: usize,
    /// Each finding as `camcraft_machine::clash::describe` words it: the hits, then the near misses, then the assumed
    /// zones', each in program order.
    pub findings: Vec<String>,
    /// What the inputs and the reading of the program say about themselves.
    pub notes: Vec<String>,
    /// The closest each pair came, by body, and the tool changes (`report::summary`).
    pub summary: String,
    /// One row per hit: line, obstacle, element, depth (`report::hits_tsv`).
    pub hits_tsv: String,
}

fn tris(t: &[Triangle]) -> Vec<Tri> {
    t.iter().map(|t| [[t.a.x, t.a.y, t.a.z], [t.b.x, t.b.y, t.b.z], [t.c.x, t.c.y, t.c.z]]).collect()
}

fn cyl(name: &str, role: Role, r: f64, above: f64, len: f64) -> Piece {
    Piece { name: name.to_owned(), role, shape: Shape::Cyl { d: 2.0 * r, z0: above, z1: above + len } }
}

/// Each spindle tool of the library by the number it posts as, as the collision laws judge it: the cutter, the shank
/// (a drawn neck's bands) and the holder bands, and the length from the spindle nose (the job file's, else the
/// stack's top). A tool with no length in `inputs` gets its stack's. A number two tools post as is the first's.
fn tools(world: &World, inputs: &mut Inputs) -> Result<Vec<ToolSpec>, String> {
    let mut out: Vec<ToolSpec> = Vec::new();
    for (name, number) in crate::tool_numbers::numbers(world)? {
        let te = model::find_by_name(world, &name).ok_or_else(|| format!("tool {name} is gone"))?;
        let stored = model::tool_of(world, &te).ok_or_else(|| format!("{name} is not a tool"))?;
        if tool_body::LATHE_HELD.contains(&stored.kind) {
            continue;
        }
        if let Some(t) = out.iter().find(|t| t.number == number) {
            inputs.notes.push(format!("T{}: {name} posts as this number too: the first tool with it is placed", t.number));
            continue;
        }
        let neck = crate::tool_cutter::neck_of(world, &te, &stored);
        let (tool, body) = tool_body::judged(world, &te, stored).map_err(|e| format!("tool {name}: {e}"))?;
        let g = tool.geom();
        let stack = tool_body::stack(&g, body.as_ref()).with_neck(neck);
        let r = tool.diameter / 2.0;
        let mut pieces = Vec::new();
        if matches!(tool.kind, ToolKind::BallNose | ToolKind::Probe) {
            pieces.push(Piece { name: "ball".into(), role: Role::Cutter, shape: Shape::Ball { d: tool.diameter } });
            if g.flute_len > r {
                pieces.push(cyl("flutes", Role::Cutter, r, r, g.flute_len - r));
            }
        } else {
            // A corner radius or a point is judged as the full cylinder: never smaller than the tool.
            pieces.push(cyl("flutes", Role::Cutter, r, 0.0, g.flute_len));
        }
        let real = |b: &&camcraft_tools::holder_profile::HolderBand| b.len > 0.0 && b.r > 0.0;
        pieces.extend(stack.shank_bands(&g).iter().filter(real).map(|b| cyl("shank", Role::Holder, b.r, b.above, b.len)));
        pieces.extend(stack.bands.iter().filter(real).map(|b| cyl("holder", Role::Holder, b.r, b.above, b.len)));
        let length = match inputs.lengths.get(&number) {
            Some(&h) => {
                if (h - stack.top).abs() > LENGTH_SAID {
                    inputs.notes.push(format!("T{number} {name}: the job file's length {h:.3} against the tool's own {:.3} (holder top over the tip): the job file's is used", stack.top));
                }
                h
            }
            None => {
                inputs.lengths.insert(number, stack.top);
                stack.top
            }
        };
        out.push(ToolSpec { number, length, pieces });
    }
    Ok(out)
}

/// The setup's fixtures, stock and parts, in the program frame of its work offset: program = sign (world - origin),
/// the post's origin law (`posting::wcs_context`, the WCS flip and the machine's axis directions, as `nc_sim` maps
/// it). A turned WCS is refused, as `nc_sim` refuses it, and so is a setup that turns the part: its frame is the
/// machine's only with the rotary axes at the turn, and the bodies are placed with them at the work offset's own A B.
fn work(world: &World, declared: Option<&str>) -> Result<Vec<WorkBody>, String> {
    let name = declared.unwrap_or("document");
    if setup_align::alignment(world, declared).is_some_and(|a| !setup_align::is_identity_rot(a.rot)) {
        return Err(format!("setup '{name}' turns the part: name a setup that holds it as it sits on the machine (setup)"));
    }
    let wcs = scene::wcs_key(&setup_offsets::offset_name(world, declared, setup_offsets::index(world, declared)));
    if let Some(loc) = setup::wcs_entity(world, declared).and_then(|e| model::transform_of(world, &e))
        && !setup_align::is_identity_rot(loc.rot)
    {
        return Err(format!("setup '{name}': its WCS is turned - the machine check reads a square WCS only"));
    }
    let (_, o) = posting::wcs_context(world, declared);
    let flip = crate::setup_wcs_flip::of_setup(world, declared);
    let machine = crate::machine::of_setup(world, declared).1;
    let sign: [f64; 3] = std::array::from_fn(|k| {
        machine.as_ref().and_then(|m| m.axis(k)).map_or(1.0, |a| a.direction.sign()) * if flip[k] { -1.0 } else { 1.0 }
    });
    let place = Xf { r: [[sign[0], 0.0, 0.0], [0.0, sign[1], 0.0], [0.0, 0.0, sign[2]]], t: std::array::from_fn(|k| -sign[k] * o[k]) };
    let body = |name: String, t: &[Triangle], role: Role| WorkBody { name, wcs: wcs.clone(), on_platter: true, place, tris: tris(t), solids: Vec::new(), role };
    let mut out = Vec::new();
    for (fixture, e) in crate::fixture::tagged(world, declared) {
        if let Some(t) = setup_align::facets_in(world, &e, declared) {
            out.push(body(fixture, &t, Role::Fixture));
        }
    }
    if let Some(t) = setup::stock_entity(world, declared).and_then(|e| model::world_facets(world, &e)) {
        out.push(body(format!("{name} stock"), &t, Role::Stock));
    }
    let parts = setup_align::parts_facets_in(world, declared);
    if !parts.is_empty() {
        out.push(body(format!("{name} part"), &parts, Role::Part));
    }
    Ok(out)
}

/// The machine file's model with the tools the library posts and the fixtures, stock and part of `setup` (else the
/// setup of the program's first operation) on it, the control's half and the fixture hardware from `job`; and the
/// setup's name.
///
/// # Errors
/// The refusal of the job file, the machine file or the document, by name.
pub fn scene_of(world: &World, machine: &Path, job: &Path, setup: Option<&str>) -> Result<(Scene, String), String> {
    let j = scene::read_job(job)?;
    let mut inputs = Inputs::control_of(&j)?;
    // `None` is a document without setups: its stock, WCS and parts are the legacy ones, which a setup name misses.
    let declared = match setup {
        Some(s) if setup::exists(world, s) => Some(s.to_owned()),
        Some(s) => return Err(format!("no setup '{s}'")),
        // The first operation's own setup (one that names none is the first setup's); with no program, the active one.
        None => match posting::program_ops(world).ok().and_then(|ops| ops.into_iter().next()).and_then(|(_, e)| model::operation_of(world, &e)) {
            Some(op) => setup::effective(world, op.setup.as_deref()),
            None => setup::active(world),
        },
    };
    inputs.tools = tools(world, &mut inputs)?;
    inputs.work = work(world, declared.as_deref())?;
    // The job file's own hardware (a plate, its pins and bolts) stands on the machine beside the document's bodies.
    let hardware = scene::hardware_of(&j, &inputs.offsets, &inputs.trunnion, &mut inputs.notes);
    inputs.work.extend(hardware);
    let name = declared.unwrap_or_default();
    inputs.notes.push(format!("the fixtures, stock and part are {}, placed once for the whole program", if name.is_empty() { "the document's".to_owned() } else { format!("setup '{name}''s") }));
    Ok((Scene::build(machine, inputs)?, name))
}

/// Play `program` (else the document's own post, unwritten) on `machine` with the tools the program uses and the
/// fixtures, stock and part of `setup` (else the setup of the program's first operation), the control's half from
/// `job`. `near`: the near-miss distance, mm.
///
/// # Errors
/// The refusal of the post, the job file, the machine file or the document, by name.
pub fn check(world: &World, machine: &Path, job: &Path, setup: Option<&str>, program: Option<String>, near: f64) -> Result<Checked, String> {
    let (scene, name) = scene_of(world, machine, job, setup)?;
    let text = match program {
        Some(t) => t,
        None => posting::post_setup_unwritten(world)?.program,
    };
    let rules = nc::Rules { straight_rapids: false, change: scene.change };
    let read = nc::read_with(&text, &scene.offsets, &scene.lengths, [0.0; 5], &rules);
    let sw = clash::sweep(&scene, &read.segs, near)?;
    let (warned, real): (Vec<_>, Vec<_>) = sw.found.iter().partition(|f| scene.bodies[f.a].assumed || scene.bodies[f.b].assumed);
    let (hit, near): (Vec<_>, Vec<_>) = real.into_iter().partition(|f| f.min <= 0.0);
    Ok(Checked {
        setup: name,
        hits: hit.len(),
        near: near.len(),
        warned: warned.len(),
        findings: hit.iter().chain(&near).chain(&warned).map(|f| clash::describe(&scene, f)).collect(),
        notes: scene.notes.iter().chain(&read.notes).cloned().collect(),
        summary: report::summary(&scene, &read, &sw, 40),
        hits_tsv: report::hits_tsv(&scene, &sw),
    })
}
