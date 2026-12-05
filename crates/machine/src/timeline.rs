//! The program on a time line: each piece of motion's start, the piece and the axes at any moment, the tool tip there,
//! and another clock's moments on it (a CAM view's playback of the toolpaths), found by the tool tip ending on the same
//! points.
//! Provenance: our own.

use std::collections::HashMap;

use crate::mesh::{add, cross, dot, mul, norm, sub, Xf, V};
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

/// Each NC line's end on the time line, where `pos` gives the (1-based) line a point: its last piece's end time. A run
/// of lines at one point (a record the post wrote over several lines, an arc cut in chords) is met at its last.
#[must_use]
pub fn line_ends(segs: &[Seg], start: &[f64], pos: impl Fn(usize) -> Option<V>) -> Vec<(V, f64)> {
    let mut out: Vec<(V, f64)> = Vec::new();
    for (k, g) in segs.iter().enumerate() {
        if segs.get(k + 1).is_some_and(|n| n.line == g.line) {
            continue;
        }
        let Some(p) = pos(g.line) else { continue };
        let end = start[k] + g.secs;
        match out.last_mut() {
            Some(o) if o.0 == p => o.1 = end,
            _ => out.push((p, end)),
        }
    }
    out
}

/// The frame the set-up's work bodies are stated in (fixtures, stock, part), into the machine frame; `None` when the
/// scene has none.
#[must_use]
pub fn work_frame(scene: &Scene, frames: &[Xf]) -> Option<Xf> {
    let is_work = |b: &&Body| b.side == Side::Work && matches!(b.role, Role::Stock | Role::Fixture | Role::Part);
    scene.bodies.iter().find(is_work).map(|b| scene.place(frames, b))
}

/// A turn about a line: a point on the line, the line's unit direction and the angle (radians, right-handed).
pub type Turn = (V, V, f64);

/// How the machine at axes `p` (its part `frames`) is drawn upright: the machine standing, its table held level and
/// the work turned by the rotary axes. The first takes the machine frame into the display; the second (a point on
/// its line, the line, radians, right-handed) takes the work bodies' frame into it, so the two agree. Level is the
/// trunnion's work offset's own A and B, where the part sits level. Where the rotary axes do not meet, the work's
/// turn slides along its line as well; the slide is left in the first, so the work turns in place. `None` when the
/// scene has no work bodies.
#[must_use]
pub fn upright(scene: &Scene, p: &Ax, frames: &[Xf]) -> Option<(Xf, Option<Turn>)> {
    let w = work_frame(scene, frames)?;
    let lv = scene.offsets.get(&scene.trunnion).map_or([p[3], p[4]], |o| [o[3], o[4]]);
    let level = work_frame(scene, &scene.frames(&[p[0], p[1], p[2], lv[0], lv[1]]).ok()?)?;
    let (turn, slide) = screw(&level.inv().after(&w));
    Some((Xf::shift(mul(slide, -1.0)).after(&level.inv()), turn))
}

/// A rigid motion as a turn about a line, then a slide along it: the turn as a point on its line, the line and the
/// angle (radians, right-handed, 0 to pi), none where it only slides; and the slide.
#[must_use]
pub fn screw(x: &Xf) -> (Option<Turn>, V) {
    let (u, a) = axis_angle(&x.r);
    if a < 1e-12 {
        return (None, x.t);
    }
    let slide = mul(u, dot(x.t, u));
    let across = sub(x.t, slide);
    // The line's point nearest the origin, c: square to the line, with (I - R) c the motion across it.
    let c = add(mul(across, 0.5), mul(cross(u, across), 0.5 / (a / 2.0).tan()));
    (Some((c, u, a)), slide)
}

/// A rotation's unit axis and angle (radians, 0 to pi), through its quaternion. The largest of the quaternion's four
/// parts is found first, so nothing is divided by a small number.
fn axis_angle(r: &[V; 3]) -> (V, f64) {
    let tr = r[0][0] + r[1][1] + r[2][2];
    let i = (0..3).fold(0, |m, k| if r[k][k] > r[m][m] { k } else { m });
    let mut q = [0.0; 4];
    if tr > r[i][i] {
        let w = (1.0 + tr).sqrt() / 2.0;
        q = [w, (r[2][1] - r[1][2]) / (4.0 * w), (r[0][2] - r[2][0]) / (4.0 * w), (r[1][0] - r[0][1]) / (4.0 * w)];
    } else {
        let (j, k) = ((i + 1) % 3, (i + 2) % 3);
        let s = (1.0 + r[i][i] - r[j][j] - r[k][k]).sqrt() / 2.0;
        q[0] = (r[k][j] - r[j][k]) / (4.0 * s);
        q[1 + i] = s;
        q[1 + j] = (r[j][i] + r[i][j]) / (4.0 * s);
        q[1 + k] = (r[k][i] + r[i][k]) / (4.0 * s);
    }
    if q[0] < 0.0 {
        q = q.map(|c| -c);
    }
    let v = [q[1], q[2], q[3]];
    let s = norm(v);
    if s < 1e-15 { ([0.0, 0.0, 1.0], 0.0) } else { (mul(v, 1.0 / s), 2.0 * s.atan2(q[0])) }
}

/// How many pieces of ours, after the last anchor, a piece of theirs may skip to find its end: what the post adds
/// between two toolpath moves (a tool change, the table turning, a drilling cycle's pecks).
const AHEAD: usize = 20_000;

/// Before a piece of theirs may jump over lines of ours, this many of the pieces after it are asked whether they still
/// meet a line inside the jump.
const LOOK: usize = 8;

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
    /// anchors on the first of ours after the last anchor (within `AHEAD`) whose end is within `tol` of its end; a run
    /// of theirs at one point is one piece, and a piece does not jump over lines the next `LOOK` pieces still meet.
    #[must_use]
    pub fn of(theirs: &[(V, f64)], ours: &[(V, f64)], tol: f64) -> Clocks {
        let cell = |p: V| -> [i64; 3] { p.map(|v| (v / tol.max(1e-9)).floor() as i64) };
        let mut grid: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
        for (k, &(p, _)) in ours.iter().enumerate() {
            grid.entry(cell(p)).or_default().push(k);
        }
        // A run of theirs at one point (a playback goes to where a path starts, and the path's first move goes there
        // again) is one piece met at its last, as `line_ends` meets ours. Left apart, the second piece would look ahead
        // for the point's next visit and take it, and every piece between would lose its own line.
        let mut runs: Vec<(V, f64)> = Vec::with_capacity(theirs.len());
        for &(p, t) in theirs {
            match runs.last_mut() {
                Some(o) if norm(sub(o.0, p)) <= tol => o.1 = t,
                _ => runs.push((p, t)),
            }
        }
        // The first of ours at or after `from` (within `AHEAD`) that ends within the tolerance of `p`.
        let first = |p: V, from: usize| -> Option<usize> {
            let c = cell(p);
            let mut best: Option<usize> = None;
            for d in 0..27 {
                let key = [c[0] + d % 3 - 1, c[1] + d / 3 % 3 - 1, c[2] + d / 9 - 1];
                let Some(list) = grid.get(&key) else { continue };
                // Each list rises.
                let at = list.partition_point(|&k| k < from);
                if let Some(&k) = list[at..].iter().take_while(|&&k| k < from + AHEAD).find(|&&k| norm(sub(ours[k].0, p)) <= tol) {
                    best = Some(best.map_or(k, |b| b.min(k)));
                }
            }
            best
        };
        let mut anchors = vec![(0.0, 0.0)];
        let (mut next, mut anchored) = (0, 0);
        for (i, &(p, t)) in runs.iter().enumerate() {
            let Some(k) = first(p, next) else { continue };
            // A piece the program does not have (the way to where a path starts, which a post writes itself): its
            // point's next visit is another piece's line. Taking it would jump over lines the pieces after this one
            // still meet, and they would lose them.
            if k > next && runs[i + 1..].iter().take(LOOK).any(|&(q, _)| first(q, next).is_some_and(|j| j < k)) {
                continue;
            }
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

/// Along rising `(a, b)` pairs, `b` at `x` (or `a`, `back`), in proportion between the two pairs around it; at an `x`
/// that pairs share, the first of them.
fn between(pairs: &[(f64, f64)], x: f64, back: bool) -> f64 {
    let key = |p: &(f64, f64)| if back { (p.1, p.0) } else { *p };
    // Several anchors can share one moment (a link the other clock runs in no time: a setup change in a CAM view's
    // playback). That moment is the first of them, where the link starts; the instant after it, the link is over.
    let first = pairs.partition_point(|p| key(p).0 < x);
    // (`first` is the first pair at or after `x`, so at or before it too is at it.)
    if let Some((_, y)) = pairs.get(first).map(key).filter(|p| p.0 <= x) {
        return y;
    }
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
