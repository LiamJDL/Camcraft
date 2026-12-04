//! The check's summary as a reviewer reads it: each body of the work side with its closest approach (or how far it is
//! hit), each group of the machine side, each operation, then every NC line with a hit.
//! Provenance: our own.

use std::collections::BTreeMap;
use std::fmt::Write;

use crate::clash::{Closest, Op, Sweep};
use crate::nc::{Ax, Read};
use crate::scene::Scene;

fn work(s: &Scene, i: usize) -> bool {
    crate::clash::is_work(&s.bodies[i])
}

/// The obstacle (work side) first, then what met it.
fn sides(s: &Scene, a: usize, b: usize) -> (usize, usize) {
    if work(s, b) && !work(s, a) {
        (b, a)
    } else {
        (a, b)
    }
}

/// The tip in the trunnion's work offset, A and B as programmed there.
fn tip(s: &Scene, read: &Read, seg: usize, at: &Ax) -> String {
    let w = s.offsets.get(&s.trunnion).copied().unwrap_or([0.0; 5]);
    let g = &read.segs[seg];
    let len = if g.h == 0 { 0.0 } else { s.lengths.get(&g.h).copied().unwrap_or(0.0) };
    let arm = if g.trip.is_some() { " (the tool on the changer's arm)" } else { "" };
    format!(
        "tip X{:.1} Y{:.1} Z{:.2} A{:.1} B{:.1} in {}{arm}",
        at[0] - w[0],
        at[1] - w[1],
        at[2] - w[2] - len,
        at[3] - w[3],
        at[4] - w[4],
        s.trunnion
    )
}

fn how(d: f64) -> String {
    if d < 0.0 {
        format!("HIT {:.2} mm INTO it", -d)
    } else if d == 0.0 {
        "IN CONTACT (touching or into it)".into()
    } else {
        format!("closest {d:.2} mm")
    }
}

fn op_name(o: Op) -> String {
    if o.change {
        format!("M6 T{}: the change", o.tool)
    } else {
        format!("T{}", o.tool)
    }
}

/// Every hit, one per NC line and pair, tab separated: line, what was hit, what hit it, mm into it (0: touching or into
/// it, a pair read on triangles), assumed.
#[must_use]
pub fn hits_tsv(s: &Scene, sw: &Sweep) -> String {
    let mut out = String::from("line\tobstacle\telement\tdepth_mm\tassumed\n");
    for h in &sw.hits {
        let (o, e) = sides(s, h.a, h.b);
        let assumed = s.bodies[h.a].assumed || s.bodies[h.b].assumed;
        let _ = writeln!(out, "{}\t{}\t{}\t{:.3}\t{}", h.line, s.bodies[o].name, s.bodies[e].name, -h.gap, u8::from(assumed));
    }
    out
}

#[must_use]
pub fn summary(s: &Scene, read: &Read, sw: &Sweep, shown: usize) -> String {
    let mut out = String::new();
    let assumed = |c: &Closest| s.bodies[c.a].assumed || s.bodies[c.b].assumed;
    let best = |key: &dyn Fn(&Closest) -> Option<String>, warn: bool| {
        let mut m: BTreeMap<String, &Closest> = BTreeMap::new();
        for c in sw.closest.iter().filter(|c| assumed(c) == warn) {
            if let Some(k) = key(c) {
                if m.get(&k).is_none_or(|o| c.gap < o.gap) {
                    m.insert(k, c);
                }
            }
        }
        m
    };
    let line = |out: &mut String, label: &str, c: &Closest, with: usize| {
        let _ = writeln!(out, "  {label:<46} {} - {}, line {}, {}", how(c.gap), s.bodies[with].name, c.line, tip(s, read, c.seg, &c.at));
    };
    let _ = writeln!(out, "the work side, each body's closest:");
    let mut order: Vec<usize> = (0..s.bodies.len()).filter(|&i| work(s, i)).collect();
    order.sort_by_key(|&i| (s.bodies[i].link, i));
    let by_ob = best(&|c| Some(sides(s, c.a, c.b).0.to_string()), false);
    for i in order {
        if let Some(c) = by_ob.get(&i.to_string()) {
            line(&mut out, &s.bodies[i].name, c, sides(s, c.a, c.b).1);
        }
    }
    let _ = writeln!(out, "the machine side, each group's closest:");
    let group = |c: &Closest| {
        let e = sides(s, c.a, c.b).1;
        Some(if c.op.change { "change".to_owned() } else { s.bodies[e].group.clone() })
    };
    for (k, c) in best(&group, false) {
        let (o, e) = sides(s, c.a, c.b);
        let _ = writeln!(out, "  {k:<10} {} to {} - {}, line {}, {}", how(c.gap).replace(" INTO it", ""), s.bodies[o].name, s.bodies[e].name, c.line, tip(s, read, c.seg, &c.at));
    }
    for (k, c) in best(&group, true) {
        let (o, e) = sides(s, c.a, c.b);
        let _ = writeln!(out, "  {k:<10} {} to {} - {} (an assumed zone: warns), line {}", how(c.gap).replace(" INTO it", ""), s.bodies[o].name, s.bodies[e].name, c.line);
    }
    let _ = writeln!(out, "by operation:");
    let by_op = best(&|c| Some(format!("{:08}{}", c.op.tool, u8::from(c.op.change))), false);
    let mut ops: Vec<&Closest> = by_op.values().copied().collect();
    ops.sort_by_key(|c| c.seg);
    for c in ops {
        let (o, e) = sides(s, c.a, c.b);
        let _ = writeln!(out, "  {:<22} {} {} - {}, line {}, {}", op_name(c.op), how(c.gap).replace(" INTO it", " INTO"), s.bodies[o].name, s.bodies[e].name, c.line, tip(s, read, c.seg, &c.at));
    }
    let real: Vec<_> = sw.hits.iter().filter(|h| !(s.bodies[h.a].assumed || s.bodies[h.b].assumed)).collect();
    let lines: std::collections::BTreeSet<usize> = real.iter().map(|h| h.line).collect();
    let _ = writeln!(out, "hits: {} (line and pair), on {} lines", real.len(), lines.len());
    for h in real.iter().take(shown) {
        let (o, e) = sides(s, h.a, h.b);
        let into = if h.gap < 0.0 { format!("{:.2} mm INTO", -h.gap) } else { "touching or into".into() };
        let _ = writeln!(out, "  line {}: {} is {into} {} - {}", h.line, s.bodies[e].name, s.bodies[o].name, tip(s, read, h.seg, &h.at));
    }
    out
}
