//! The program on a time line: each piece of motion's start, the piece and the axes at any moment, the tool tip there,
//! and another clock's moments on it (a CAM view's playback of the toolpaths), found by the tool tip ending on the same
//! points.
//! Provenance: our own.

use std::collections::HashMap;

use crate::mesh::{add, mul, norm, sub, Xf, V};
use crate::nc::{Ax, Seg};
use crate::scene::{Body, Role, Scene, Side};

/// Each piece's start time and the program's whole time, seconds.
#[must_use]
pub fn starts(segs: &[Seg]) -> (Vec<f64>, f64) {
    let mut t = 0.0;
    let start = segs
        .iter()
        .map(|s| {
            let at = t;
            t += s.secs.max(0.0);
            at
        })
        .collect();
    (start, t)
}

/// The piece of motion at time `t`, and how far along it.
#[must_use]
pub fn at_frac(start: &[f64], segs: &[Seg], t: f64) -> (usize, f64) {
    if segs.is_empty() {
        return (0, 0.0);
    }
    let i = start.partition_point(|&s| s <= t).saturating_sub(1).min(segs.len() - 1);
    let g = &segs[i];
    (i, if g.secs > 0.0 { ((t - start[i]) / g.secs).clamp(0.0, 1.0) } else { 1.0 })
}

/// The axes `f` of the way along piece `g`.
#[must_use]
pub fn axes(g: &Seg, f: f64) -> Ax {
    std::array::from_fn(|k| g.a[k] + (g.b[k] - g.a[k]) * f)
}

/// The tool tip and the tool's axis (tip to spindle) in the machine frame, `f` of the way along piece `g` with the axes
/// at `p`: the spindle less the length the program applies (its H), carried with the changer's arm while the tool rides
/// it. Where the program puts the tip, so a toolpath's points land on it.
#[must_use]
pub fn tip(scene: &Scene, g: &Seg, f: f64, p: &Ax) -> Option<(V, V)> {
    let len = scene.lengths.get(&g.h).copied().unwrap_or(0.0);
    let head = scene.frames(p).ok()?[scene.machine.model.tool_part()?];
    let carried = g.trip.map_or([0.0; 3], |(a, b)| add(a, mul(sub(b, a), f)));
    Some((add(head.apply([0.0, 0.0, -len]), carried), head.rot([0.0, 0.0, 1.0])))
}

/// The frame the set-up's work bodies are stated in (fixtures, stock, part), into the machine frame; `None` when the
/// scene has none.
#[must_use]
pub fn work_frame(scene: &Scene, frames: &[Xf]) -> Option<Xf> {
    let is_work = |b: &&Body| b.side == Side::Work && matches!(b.role, Role::Stock | Role::Fixture | Role::Part);
    scene.bodies.iter().find(is_work).map(|b| scene.place(frames, b))
}

/// How many pieces of ours, after the last anchor, a piece of theirs may skip to find its end: what the post adds
/// between two toolpath moves (a tool change, the table turning, a drilling cycle's pecks).
const AHEAD: usize = 20_000;

/// Another clock's moments on the program's own. A CAM view's playback runs the toolpaths; the program runs them and
/// what the post adds between them. Each piece of theirs that ends where one of the program's pieces ends is an
/// anchor; between anchors each clock's time is shared out in proportion, so what the post added plays inside the
/// link that stands for it.
#[derive(Clone, Debug, Default)]
pub struct Clocks {
    /// (their time, our time) at each anchor, both rising, from (0, 0).
    anchors: Vec<(f64, f64)>,
    /// How many of their pieces found their end among ours.
    pub anchored: usize,
}

impl Clocks {
    /// `theirs`, `ours`: each piece's end point (in one frame for both) and end time, in order. A piece of theirs
    /// anchors on the first of ours after the last anchor (within `AHEAD`) whose end is within `tol` of its end.
    #[must_use]
    pub fn of(theirs: &[(V, f64)], ours: &[(V, f64)], tol: f64) -> Clocks {
        let cell = |p: V| -> [i64; 3] { p.map(|v| (v / tol.max(1e-9)).floor() as i64) };
        let mut grid: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
        for (k, &(p, _)) in ours.iter().enumerate() {
            grid.entry(cell(p)).or_default().push(k);
        }
        let mut anchors = vec![(0.0, 0.0)];
        let (mut next, mut anchored) = (0, 0);
        for &(p, t) in theirs {
            let c = cell(p);
            let mut best: Option<usize> = None;
            for d in 0..27 {
                let key = [c[0] + d % 3 - 1, c[1] + d / 3 % 3 - 1, c[2] + d / 9 - 1];
                let Some(list) = grid.get(&key) else { continue };
                // Each list rises: the first index at or after `next` that ends within the tolerance.
                let from = list.partition_point(|&k| k < next);
                if let Some(&k) = list[from..].iter().take_while(|&&k| k < next + AHEAD).find(|&&k| norm(sub(ours[k].0, p)) <= tol) {
                    best = Some(best.map_or(k, |b| b.min(k)));
                }
            }
            let Some(k) = best else { continue };
            let (t0, u0) = anchors[anchors.len() - 1];
            if t >= t0 && ours[k].1 >= u0 {
                anchors.push((t, ours[k].1));
                anchored += 1;
            }
            next = k + 1;
        }
        let (t1, u1) = (theirs.last().map_or(0.0, |x| x.1), ours.last().map_or(0.0, |x| x.1));
        let (t0, u0) = anchors[anchors.len() - 1];
        if t1 > t0 && u1 >= u0 {
            anchors.push((t1, u1));
        }
        Clocks { anchors, anchored }
    }

    /// Our time at their time `t`.
    #[must_use]
    pub fn ours(&self, t: f64) -> f64 {
        between(&self.anchors, t, false)
    }

    /// Their time at our time `u`.
    #[must_use]
    pub fn theirs(&self, u: f64) -> f64 {
        between(&self.anchors, u, true)
    }
}

/// Along rising `(a, b)` pairs, `b` at `x` (or `a`, `back`), in proportion between the two pairs around it.
fn between(pairs: &[(f64, f64)], x: f64, back: bool) -> f64 {
    let key = |p: &(f64, f64)| if back { (p.1, p.0) } else { *p };
    let i = pairs.partition_point(|p| key(p).0 <= x);
    match (i.checked_sub(1).map(|k| key(&pairs[k])), pairs.get(i).map(key)) {
        (Some((x0, y0)), Some((x1, y1))) if x1 > x0 => y0 + (y1 - y0) * (x - x0) / (x1 - x0),
        (Some((_, y0)), _) => y0,
        (None, Some((_, y1))) => y1,
        (None, None) => 0.0,
    }
}

#[cfg(test)]
#[path = "timeline_tests.rs"]
mod tests;
