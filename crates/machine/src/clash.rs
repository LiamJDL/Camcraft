//! Every hit and near miss along the program: the posed bodies read at steps along each piece of motion, each pair of
//! bodies from opposite sides closer than the near-miss distance gathered into one finding per run of steps.
//! Provenance: our own.

use rayon::prelude::*;

use crate::nc::{Ax, Seg};
use crate::scene::{Role, Scene, Side};

/// The most any body point moves between two readings, mm. A reading can be up to half of it over the true least
/// clearance between two readings.
pub const STEP: f64 = 2.0;
/// The farthest a point of the work side sits from the A and B axes, mm: sets the step of a turn.
const REACH: f64 = 450.0;

#[derive(Clone, Debug)]
pub struct Finding {
    pub a: usize,
    pub b: usize,
    /// The least clearance read, mm; 0 when the bodies touch or cross.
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

/// Whether bodies `a` and `b` are judged against each other.
#[must_use]
pub fn judged(s: &Scene, a: usize, b: usize) -> bool {
    let (x, y) = (&s.bodies[a], &s.bodies[b]);
    let sides = |p: Side, q: Side| (x.side == p && y.side == q) || (x.side == q && y.side == p);
    let roles = |p: Role, q: Role| (x.role == p && y.role == q) || (x.role == q && y.role == p);
    if !(sides(Side::Spindle, Side::Work) || sides(Side::Enclosure, Side::Work)) {
        return false;
    }
    // Cutting is the cutter in the part and stock: gouging is CamCraft's verify. The holder against the RAW stock is
    // left out until the stock is cut along with the program (it would name every deep pass).
    !(roles(Role::Cutter, Role::Part) || roles(Role::Cutter, Role::Stock) || roles(Role::Holder, Role::Stock))
}

fn lerp(a: &Ax, b: &Ax, f: f64) -> Ax {
    let mut p = [0.0; 5];
    for k in 0..5 {
        p[k] = a[k] + (b[k] - a[k]) * f;
    }
    p
}

/// How far past the near-miss distance an exact reading looks, mm: a pair read that far apart is not read again until
/// the axes have moved that far.
const PAD: f64 = 25.0;

/// One reading point: the piece, how far along it, program seconds, the axes, and the most any body point can have
/// moved against the other side since the reading before.
struct Sample {
    seg: usize,
    t: f64,
    p: Ax,
    moved: f64,
}

/// Every finding of `segs` with a clearance under `near`, in program order. Each pair of bodies is read along the
/// program in order; a pair found `d` apart is not read again until the axes have moved `d - near` (they cannot have
/// closed more than that), so far pairs cost almost nothing.
pub fn sweep(s: &Scene, segs: &[Seg], near: f64) -> Result<Vec<Finding>, String> {
    let pairs: Vec<(usize, usize)> = (0..s.bodies.len()).flat_map(|a| (a + 1..s.bodies.len()).map(move |b| (a, b))).filter(|&(a, b)| judged(s, a, b)).collect();
    let mut samples: Vec<Sample> = Vec::new();
    let mut t = 0.0;
    for (i, g) in segs.iter().enumerate() {
        let lin = ((g.b[0] - g.a[0]).powi(2) + (g.b[1] - g.a[1]).powi(2) + (g.b[2] - g.a[2]).powi(2)).sqrt();
        let rot = ((g.b[3] - g.a[3]).abs() + (g.b[4] - g.a[4]).abs()).to_radians() * REACH;
        let n = ((lin.max(rot) / STEP).ceil() as usize).max(1);
        if i == 0 {
            samples.push(Sample { seg: 0, t: 0.0, p: g.a, moved: 0.0 });
        }
        for k in 1..=n {
            let f = k as f64 / n as f64;
            samples.push(Sample { seg: i, t: t + g.secs * f, p: lerp(&g.a, &g.b, f), moved: (lin + rot) / n as f64 });
        }
        t += g.secs;
    }
    let per_pair: Vec<Vec<Finding>> = pairs
        .par_iter()
        .map(|&(a, b)| -> Result<Vec<Finding>, String> {
            let (ba, bb) = (&s.bodies[a], &s.bodies[b]);
            let mut out = Vec::new();
            let mut cur: Option<Finding> = None;
            let mut budget = 0.0_f64;
            let mut was_on = false;
            for smp in &samples {
                let g = &segs[smp.seg];
                let on = ba.tool.is_none_or(|t| t == g.tool) && bb.tool.is_none_or(|t| t == g.tool);
                if !on || !was_on {
                    budget = 0.0;
                }
                was_on = on;
                budget -= smp.moved;
                if !on || budget > 0.0 {
                    out.extend(cur.take());
                    continue;
                }
                let frames = s.frames(&smp.p)?;
                let x = s.place(&frames, ba).inv().after(&s.place(&frames, bb));
                match ba.bvh.distance_under(&bb.bvh, &x, near + PAD) {
                    Some(d) if d < near => {
                        let e = cur.get_or_insert(Finding { a, b, min: f64::INFINITY, first_line: g.line, last_line: g.line, min_line: g.line, at: smp.p, t: smp.t, segs: (smp.seg, smp.seg) });
                        e.last_line = g.line;
                        e.segs.1 = smp.seg;
                        if d < e.min {
                            e.min = d;
                            e.min_line = g.line;
                            e.at = smp.p;
                            e.t = smp.t;
                        }
                        budget = 0.0;
                    }
                    Some(d) => {
                        out.extend(cur.take());
                        budget = d - near;
                    }
                    None => {
                        out.extend(cur.take());
                        budget = ba.bvh.gap(&bb.bvh, &x).max(near + PAD) - near;
                    }
                }
            }
            out.extend(cur);
            Ok(out)
        })
        .collect::<Result<_, _>>()?;
    let mut done: Vec<Finding> = per_pair.into_iter().flatten().collect();
    done.sort_by(|x, y| x.segs.0.cmp(&y.segs.0).then(x.a.cmp(&y.a)).then(x.b.cmp(&y.b)));
    Ok(done)
}

/// One line for a finding: what met what, where in the program, how close, and the axes there.
#[must_use]
pub fn describe(s: &Scene, f: &Finding) -> String {
    let lines = if f.first_line == f.last_line { format!("line {}", f.first_line) } else { format!("lines {}-{} (least at {})", f.first_line, f.last_line, f.min_line) };
    let what = if f.min <= 0.0 { "HIT ".to_owned() } else { format!("NEAR {:.1} mm", f.min) };
    let [x, y, z, aa, bb] = f.at;
    format!("{what}  {lines}: {} vs {}  at X{x:.3} Y{y:.3} Z{z:.3} A{aa:.3} B{bb:.3} (machine)", s.bodies[f.a].name, s.bodies[f.b].name)
}
