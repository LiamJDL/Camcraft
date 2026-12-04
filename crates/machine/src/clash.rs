//! Every hit and near miss along the program, and each pair's closest approach in each operation: the posed bodies read
//! along each piece of motion in steps no longer than a tenth of the gap last read there (0.02 mm at the least), so a
//! step cannot pass over a contact; inside a hit the steps are at most 0.1 mm, so its depth is read to 0.05. A pair
//! whose bodies both have convex solids is judged on them, signed: a hit says how far one is in the other. Where only one
//! has them they are judged against the other's triangles, and where neither has, triangles against triangles: such a
//! pair reads 0 once they touch or cross (or a triangle is inside a solid), the least it can read, so the rest of that
//! piece is not read. A pair is read until it cannot come within a tenth of its closest so far.
//! Provenance: our own.

use rayon::prelude::*;

use crate::mesh::{norm, sub, Xf, V};
use crate::nc::{Ax, Kind, Seg};
use crate::scene::{Body, Role, Scene, Side};
use crate::solid::gap;

/// The shortest step, mm of relative motion.
pub const TAU: f64 = 0.02;
/// Each step is at most this share of the gap read where it starts.
const F: f64 = 0.1;
/// How far past the near-miss distance a pair of triangle bodies is read exactly, mm.
const PAD: f64 = 25.0;
/// The longest step inside a hit, mm: its depth is then read to within half of this.
const IN: f64 = 0.1;

#[derive(Clone, Debug)]
pub struct Finding {
    pub a: usize,
    pub b: usize,
    /// The least clearance read, mm; negative: how far one solid is in the other (0 for triangles that touch or cross).
    pub min: f64,
    pub first_line: usize,
    pub last_line: usize,
    pub min_line: usize,
    /// The machine axes where it was least.
    pub at: Ax,
    /// Program seconds where it was least.
    pub t: f64,
    /// Indices of the first and last piece of motion.
    pub segs: (usize, usize),
}

/// What a closest approach is grouped under: the tool in the spindle, or the change to a tool.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Op {
    pub tool: u32,
    pub change: bool,
}

/// One pair's closest approach in one operation.
#[derive(Clone, Debug)]
pub struct Closest {
    pub a: usize,
    pub b: usize,
    pub op: Op,
    pub gap: f64,
    pub line: usize,
    pub seg: usize,
    pub at: Ax,
}

/// One NC line where a pair is in each other: the deepest reading on that line.
#[derive(Clone, Debug)]
pub struct Hit {
    pub line: usize,
    pub a: usize,
    pub b: usize,
    pub gap: f64,
    pub seg: usize,
    pub at: Ax,
}

#[derive(Clone, Debug, Default)]
pub struct Sweep {
    /// Runs closer than the near-miss distance, in program order.
    pub found: Vec<Finding>,
    pub closest: Vec<Closest>,
    pub hits: Vec<Hit>,
}

fn is_own(b: &Body) -> bool {
    b.role == Role::Machine || b.tool.is_some()
}

/// The work side: what is on the table (the trunnion, the fixtures, the part and stock), as against what moves with the
/// spindle and the machine's frame.
#[must_use]
pub fn is_work(b: &Body) -> bool {
    b.side == Side::Work || matches!(b.role, Role::Fixture | Role::Part | Role::Stock)
}

/// Whether bodies `a` and `b` are judged against each other at all.
#[must_use]
pub fn judged(s: &Scene, a: usize, b: usize) -> bool {
    let (x, y) = (&s.bodies[a], &s.bodies[b]);
    let roles = |p: Role, q: Role| (x.role == p && y.role == q) || (x.role == q && y.role == p);
    // Cutting is the cutter in the part and stock: gouging is CamCraft's verify. The holder against the RAW stock is
    // left out until the stock is cut along with the program (it would name every deep pass).
    if roles(Role::Cutter, Role::Part) || roles(Role::Cutter, Role::Stock) || roles(Role::Holder, Role::Stock) {
        return false;
    }
    if (x.tool.is_some() && y.tool.is_some()) || (x.change && y.change) || s.rigid[x.link] == s.rigid[y.link] {
        return false;
    }
    if s.quiet.iter().all(|q| *q == 0) {
        // No quiet sets in the machine file: the spindle side against the work, and the enclosure against it.
        let sides = |p: Side, q: Side| (x.side == p && y.side == q) || (x.side == q && y.side == p);
        return sides(Side::Spindle, Side::Work) || sides(Side::Enclosure, Side::Work);
    }
    !(is_own(x) && is_own(y) && s.quiet[x.link] & s.quiet[y.link] != 0)
}

/// Whether the pair is read on piece `g`: a tool only while it is in the spindle (or riding the arm), the changer only
/// while it changes; during the change only what moves then.
fn on(x: &Body, y: &Body, g: &Seg) -> bool {
    let still = |b: &Body| b.tool.is_none() && !b.change;
    match (g.kind, g.trip) {
        (Kind::Change, Some(_)) => {
            let m = |b: &Body| b.tool == Some(g.tool);
            (m(x) && still(y)) || (m(y) && still(x))
        }
        (Kind::Change, None) => (x.change && still(y)) || (y.change && still(x)),
        _ => [x, y].iter().all(|b| !b.change && b.tool.is_none_or(|t| t == g.tool)),
    }
}

fn lerp(a: &Ax, b: &Ax, f: f64) -> Ax {
    std::array::from_fn(|k| a[k] + (b[k] - a[k]) * f)
}

fn lerp3(a: &V, b: &V, f: f64) -> V {
    std::array::from_fn(|k| a[k] + (b[k] - a[k]) * f)
}

/// A body's frame into the machine frame at this moment of piece `g` (`trip`: a tool on the arm rides along).
fn placed(s: &Scene, frames: &[Xf], b: &Body, g: &Seg, f: f64) -> Xf {
    let x = s.place(frames, b);
    match g.trip {
        Some((p, q)) if b.tool == Some(g.tool) => Xf::shift(lerp3(&p, &q, f)).after(&x),
        _ => x,
    }
}

/// The ball about a body's own frame that holds it: centre and radius.
fn ball(b: &Body) -> (V, f64) {
    let Some((lo, hi)) = b.bvh.bounds() else { return ([0.0; 3], 0.0) };
    let c: V = std::array::from_fn(|k| (lo[k] + hi[k]) / 2.0);
    let r = b.solids.iter().map(|s| norm(sub(s.centre(), c)) + s.radius()).fold(norm(sub(hi, c)) * 1.001, f64::max);
    (c, r)
}

/// The gap between two placed bodies: on their solids when both have them (signed); one's solids against the other's
/// triangles when only one has them; else on both bodies' triangles. Exact under `limit`, a lower bound past it.
fn gap_of(x: &Body, px: &Xf, y: &Body, py: &Xf, limit: f64) -> f64 {
    let rel = px.inv().after(py);
    let under = match (x.solids.is_empty(), y.solids.is_empty()) {
        (false, false) => {
            let ys: Vec<_> = y.solids.iter().map(|s| s.moved(&rel)).collect();
            return x.solids.iter().flat_map(|a| ys.iter().map(move |b| gap(a, b))).fold(f64::INFINITY, f64::min);
        }
        (false, true) => y.bvh.solids_under(&x.solids.iter().map(|s| s.moved(&rel.inv())).collect::<Vec<_>>(), limit),
        (true, false) => x.bvh.solids_under(&y.solids.iter().map(|s| s.moved(&rel)).collect::<Vec<_>>(), limit),
        (true, true) => x.bvh.distance_under(&y.bvh, &rel, limit),
    };
    under.unwrap_or_else(|| x.bvh.gap(&y.bvh, &rel).max(limit))
}

/// Each piece's operation: the tool in the spindle, or for the change's own motion the tool it changes to.
fn ops(segs: &[Seg]) -> Vec<Op> {
    let mut out = vec![Op { tool: 0, change: false }; segs.len()];
    let mut next = None;
    for i in (0..segs.len()).rev() {
        let g = &segs[i];
        out[i] = if g.kind == Kind::Change {
            if g.trip.is_none() {
                next = Some(g.tool);
            }
            Op { tool: next.unwrap_or(g.tool), change: true }
        } else {
            Op { tool: g.tool, change: false }
        };
    }
    out
}

/// Reads every judged pair along `segs`: the runs closer than `near`, each pair's closest in each operation, and every
/// line where a pair is in each other.
pub fn sweep(s: &Scene, segs: &[Seg], near: f64) -> Result<Sweep, String> {
    // Each pair as (what moves, what it meets): a deep overlap's depth is read from the first one's side.
    let pairs: Vec<(usize, usize)> = (0..s.bodies.len())
        .flat_map(|a| (a + 1..s.bodies.len()).map(move |b| (a, b)))
        .filter(|&(a, b)| judged(s, a, b))
        .map(|(a, b)| if is_work(&s.bodies[a]) && !is_work(&s.bodies[b]) { (b, a) } else { (a, b) })
        .collect();
    let balls: Vec<(V, f64)> = s.bodies.iter().map(ball).collect();
    let op = ops(segs);
    // Each piece's frames at both ends, and its start in program seconds.
    let ends: Vec<(Vec<Xf>, Vec<Xf>)> = segs.par_iter().map(|g| Ok((s.frames(&g.a)?, s.frames(&g.b)?))).collect::<Result<_, String>>()?;
    let starts: Vec<f64> = segs.iter().scan(0.0, |t, g| {
        let t0 = *t;
        *t += g.secs;
        Some(t0)
    }).collect();
    let per_pair: Vec<Sweep> = pairs
        .par_iter()
        .map(|&(a, b)| -> Result<Sweep, String> {
            let (x, y) = (&s.bodies[a], &s.bodies[b]);
            let ((cx, rx), (cy, ry)) = (balls[a], balls[b]);
            let signed = !x.solids.is_empty() && !y.solids.is_empty();
            let mut out = Sweep::default();
            let mut cur: Option<Finding> = None;
            let mut rec: Option<Closest> = None;
            for (i, g) in segs.iter().enumerate() {
                if !on(x, y, g) {
                    out.found.extend(cur.take());
                    continue;
                }
                if rec.as_ref().is_some_and(|r| r.op != op[i]) {
                    out.closest.extend(rec.take());
                }
                // How far any point of one can move against the other over the piece: the axes' straight run, the
                // arm's ride, and each turn that turns one and not the other, about its axis.
                let (f0, f1) = &ends[i];
                let mut rate = norm(sub([g.b[0], g.b[1], g.b[2]], [g.a[0], g.a[1], g.a[2]]));
                if let Some((p, q)) = g.trip {
                    rate += norm(sub(q, p));
                }
                for (k, part, turned) in &s.turns {
                    if turned[x.link] != turned[y.link] {
                        let reach = |fr: &[Xf], c: &V, r: f64, b: &Body| norm(sub(s.place(fr, b).apply(*c), fr[*part].t)) + r;
                        let far = |c: &V, r: f64, b: &Body| reach(f0, c, r, b).max(reach(f1, c, r, b));
                        rate += (g.b[*k] - g.a[*k]).abs().to_radians() * far(&cx, rx, x).min(far(&cy, ry, y));
                    }
                }
                let mut t = 0.0;
                let mut worst: Option<(f64, Ax)> = None;
                loop {
                    let p = lerp(&g.a, &g.b, t);
                    let frames = if t == 0.0 { f0.clone() } else if t >= 1.0 { f1.clone() } else { s.frames(&p)? };
                    let (px, py) = (placed(s, &frames, x, g, t), placed(s, &frames, y, g, t));
                    let lb = norm(sub(px.apply(cx), py.apply(cy))) - rx - ry;
                    let least = lb - rate * (1.0 - t);
                    let thr = near.max(rec.as_ref().map_or(f64::INFINITY, |r| (1.0 - F) * r.gap));
                    if least > 0.0 && least >= thr {
                        break;
                    }
                    let d = gap_of(x, &px, y, &py, near + PAD);
                    if rec.as_ref().is_none_or(|r| d < r.gap) {
                        rec = Some(Closest { a, b, op: op[i], gap: d, line: g.line, seg: i, at: p });
                    }
                    // A pair read on triangles reads 0 when touching or into it: a hit with no depth.
                    if (d < 0.0 || (d <= 0.0 && !signed)) && worst.is_none_or(|w| d < w.0) {
                        worst = Some((d, p));
                    }
                    if d < near {
                        let at = starts[i] + g.secs * t;
                        let e = cur.get_or_insert(Finding { a, b, min: f64::INFINITY, first_line: g.line, last_line: g.line, min_line: g.line, at: p, t: at, segs: (i, i) });
                        e.last_line = g.line;
                        e.segs.1 = i;
                        if d < e.min {
                            (e.min, e.min_line, e.at, e.t) = (d, g.line, p, at);
                        }
                    } else {
                        out.found.extend(cur.take());
                    }
                    if t >= 1.0 || rate <= 0.0 || (d <= 0.0 && !signed) {
                        break;
                    }
                    let step = if d < 0.0 { (F * d.abs()).clamp(TAU, IN) } else { (F * d).max(TAU) };
                    t = (t + step / rate).min(1.0);
                }
                if let Some((d, p)) = worst {
                    match out.hits.last_mut() {
                        Some(h) if h.line == g.line => {
                            if d < h.gap {
                                (h.gap, h.seg, h.at) = (d, i, p);
                            }
                        }
                        _ => out.hits.push(Hit { line: g.line, a, b, gap: d, seg: i, at: p }),
                    }
                }
            }
            out.found.extend(cur);
            out.closest.extend(rec);
            Ok(out)
        })
        .collect::<Result<_, _>>()?;
    let mut all = Sweep::default();
    for p in per_pair {
        all.found.extend(p.found);
        all.closest.extend(p.closest);
        all.hits.extend(p.hits);
    }
    all.found.sort_by(|x, y| x.segs.0.cmp(&y.segs.0).then(x.a.cmp(&y.a)).then(x.b.cmp(&y.b)));
    all.hits.sort_by(|x, y| x.line.cmp(&y.line).then(x.a.cmp(&y.a)).then(x.b.cmp(&y.b)));
    Ok(all)
}

/// "HIT 7.00 mm in" / "CONTACT" (touching or into it: a pair read on triangles has no depth) / "NEAR 3.2 mm".
#[must_use]
pub fn clearance(d: f64) -> String {
    if d < 0.0 {
        format!("HIT {:.2} mm in", -d)
    } else if d == 0.0 {
        "CONTACT (touching or into it)".into()
    } else {
        format!("NEAR {d:.1} mm")
    }
}

/// One line for a finding: what met what, where in the program, how close, and the axes there.
#[must_use]
pub fn describe(s: &Scene, f: &Finding) -> String {
    let lines = if f.first_line == f.last_line { format!("line {}", f.first_line) } else { format!("lines {}-{} (least at {})", f.first_line, f.last_line, f.min_line) };
    let [x, y, z, aa, bb] = f.at;
    let warn = if s.bodies[f.a].assumed || s.bodies[f.b].assumed { " (an assumed zone: warns)" } else { "" };
    format!("{}  {lines}: {} vs {}{warn}  at X{x:.3} Y{y:.3} Z{z:.3} A{aa:.3} B{bb:.3} (machine)", clearance(f.min), s.bodies[f.a].name, s.bodies[f.b].name)
}
