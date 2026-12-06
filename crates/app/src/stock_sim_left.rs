//! The program's leftover, read in the frame of the block it cuts
//! (#5449 metal left on the part, #1565 pieces cut free).
//!
//! The column verdict reads the program in the frame of the setup it
//! ends in, so a program that turns the part cannot say what an earlier
//! setup left standing under a later one. This reads every setup from
//! the block the program last started on (#320) on one voxel grid in
//! that block's frame (`camcraft_sim::stock_sim::program_left`): each
//! setup is the envelope its own ops cut, the part is solid by parity,
//! and each run of leftover is metal left on the part or a piece cut
//! free. Advisory: it holds no post.

use super::carry::{self, Entry};
use super::{plan_program, refuse_unjudged, waterjet, wire};
use crate::posting::GateWarning;
use camcraft_sim::stock_sim::{left_edge, program_left, CarriedStock, LeftInput, Piece, Rigid, SetupCut, SimOp, Within, LEFT_REPORT_MIN};
use flecs_ecs::prelude::World;

/// The voxels one reading may take: 64 million bits is 8 MB.
const BUDGET: usize = 64_000_000;
/// The finest voxel edge worth reading, mm.
const FINEST: f64 = 0.1;
/// Findings listed of each kind; the rest are counted in one line.
const LISTED: usize = 20;

/// The leftover findings of the whole program.
///
/// # Errors
/// What the reading cannot judge, by name: a program the column verdict
/// refuses (rotary, lathe, posed, wire, waterjet), a sinker electrode or
/// an undercut cutter, the field engine, a stock it cannot read.
pub(crate) fn left_findings(world: &World) -> Result<Vec<GateWarning>, String> {
    let planned = plan_program(world)?;
    wire::refuse_wire_cuts(world)?;
    waterjet::refuse_waterjet_cuts(world)?;
    refuse_unjudged(&planned)?;
    if let Some(p) = planned.iter().find(|p| p.electrode.is_some() || p.undercut.is_some()) {
        return Err(format!("{}: the leftover reading has no sinker or undercut atom", p.name));
    }
    if planned.is_empty() {
        return Ok(Vec::new());
    }
    let steps = carry::step_setups(world, &planned)?;
    // The walk's law (`carry::walk`): the block is the first setup's
    // until a setup takes a new one; a same-hold setup's own stock clips.
    let mut origin = steps[0].clone();
    let (mut start, mut clips, mut frame) = (0, Vec::new(), steps[0].clone());
    for (i, eff) in steps.iter().enumerate() {
        if *eff == frame {
            continue;
        }
        match carry::entry(world, frame.as_deref(), eff.as_deref())? {
            Entry::Clip => clips.push(eff.clone()),
            Entry::Carry(_) => {}
            Entry::NewBlock => (origin, start, clips) = (eff.clone(), i, Vec::new()),
        }
        frame = eff.clone();
    }
    let min_r = planned.iter().map(|p| p.radius).fold(f64::INFINITY, f64::min);
    let body_of = |setup: &Option<String>| match carry::first_carried(world, setup.as_deref(), min_r)? {
        CarriedStock::Column(b) => Ok(b),
        CarriedStock::Field(_) => Err("the leftover reading runs on the column engine only".to_owned()),
    };
    let block = body_of(&origin)?;
    let (min, max) = block.bounds().ok_or("the stock is empty")?;
    let clip_bodies = clips.iter().map(body_of).collect::<Result<Vec<_>, String>>()?;
    // Each stock's own mesh, in its body's frame (none: its columns alone).
    let mesh = |s: &Option<String>| crate::stock_view::stock_facets(world, s.as_deref()).unwrap_or_default();
    let (block_mesh, clip_meshes): (Vec<_>, Vec<_>) = (mesh(&origin), clips.iter().map(mesh).collect());
    let mut within = vec![Within { body: &block, to_setup: Rigid::IDENTITY, facets: &block_mesh }];
    for ((c, body), facets) in clips.iter().zip(&clip_bodies).zip(&clip_meshes) {
        within.push(Within { body, to_setup: rigid(world, &origin, c)?, facets });
    }
    let edge = left_edge(min, max, BUDGET, FINEST);
    let mut setups: Vec<&Option<String>> = Vec::new();
    for s in &steps[start..] {
        if !setups.contains(&s) {
            setups.push(s);
        }
    }
    let ops: Vec<Vec<SimOp>> = setups
        .iter()
        .map(|&s| {
            planned[start..]
                .iter()
                .zip(&steps[start..])
                .filter(|(_, e)| *e == s)
                .map(|(p, _)| SimOp { moves: &p.moves, radius: p.radius, ball: p.ball, cone: crate::stock_sim::Cone::of(p.cone, p.flat), corner: p.corner })
                .collect()
        })
        .collect();
    let cuts = setups
        .iter()
        .zip(&ops)
        .map(|(&s, ops)| Ok(SetupCut { to_setup: rigid(world, &origin, s)?, ops }))
        .collect::<Result<Vec<_>, String>>()?;
    let part = crate::setup_align::parts_facets_in(world, origin.as_deref());
    let input = LeftInput { within: &within, setups: &cuts, part: &part, min, max, edge };
    let report = program_left(&input).map_err(|e| e.to_string())?;
    let frame = origin.as_deref().map_or_else(String::new, |s| format!(" in setup '{s}'"));
    let mut out = listed(&report.left, "metal_left", |p| {
        format!(
            "metal left standing on the part, {:.2} mm proud at {}{frame}, about {:.0} mm3 (read on a {:.2} mm grid)",
            p.proud.unwrap_or(0.0),
            at(p),
            p.volume,
            p.edge
        )
    });
    out.extend(listed(&report.freed, "piece_freed", |p| {
        format!(
            "a piece of about {:.0} mm3 is cut free of the part at {}{frame}, {:.1} x {:.1} x {:.1} mm (read on a {:.2} mm grid)",
            p.volume,
            at(p),
            p.max.x - p.min.x,
            p.max.y - p.min.y,
            p.max.z - p.min.z,
            p.edge
        )
    }));
    if report.unjudged_columns > 0 {
        out.push(GateWarning {
            op: String::new(),
            kind: "left_unjudged",
            message: format!("{} columns of the part are not closed and were not read for leftover", report.unjudged_columns),
        });
    }
    if report.thin_unread > 0 {
        out.push(GateWarning {
            op: String::new(),
            kind: "left_unjudged",
            message: format!(
                "{} thin pieces of leftover were too many to read again finer: metal there under {:.2} mm proud is not judged",
                report.thin_unread,
                LEFT_REPORT_MIN.max(3.0 * report.edge)
            ),
        });
    }
    Ok(out)
}

fn at(p: &Piece) -> String {
    format!("X{:.2} Y{:.2} Z{:.2}", p.at.x, p.at.y, p.at.z)
}

fn listed(pieces: &[Piece], kind: &'static str, say: impl Fn(&Piece) -> String) -> Vec<GateWarning> {
    let mut out: Vec<GateWarning> =
        pieces.iter().take(LISTED).map(|p| GateWarning { op: String::new(), kind, message: say(p) }).collect();
    if pieces.len() > LISTED {
        out.push(GateWarning { op: String::new(), kind, message: format!("and {} more like it", pieces.len() - LISTED) });
    }
    out
}

/// The map from the block's frame to `setup`'s (`transform_between`).
pub(crate) fn rigid(world: &World, origin: &Option<String>, setup: &Option<String>) -> Result<Rigid, String> {
    let (Some(from), Some(to)) = (origin.as_deref(), setup.as_deref()) else { return Ok(Rigid::IDENTITY) };
    if from == to {
        return Ok(Rigid::IDENTITY);
    }
    let t = crate::setup_relative::transform_between(world, from, to)?;
    Ok(Rigid { r: carry::matrix_of(t.rot), t: [t.pos.x, t.pos.y, t.pos.z] })
}
