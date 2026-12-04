//! Convex solids (box, cylinder, ball) and the signed gap between two of them, for the machine check. A gap is never
//! more than the true distance: a ball's is exact; any other pair's is read along the line joining the closest pair of
//! points that alternating projections find, with support functions, which can only under-read. A negative gap is how
//! far one solid is in the other, read along the likeliest ways out (the separating axis test over the solids' own
//! directions), the best of them then turned round the sphere while it reads better; so is a gap whose projections
//! did not settle.
//! Provenance: our own (support functions, alternating projections between convex sets, the separating axis theorem).

use crate::mesh::{add, cross, dot, mul, norm, sub, Xf, V};
use std::f64::consts::FRAC_1_SQRT_2;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Solid {
    /// Centre, unit edge directions, half sizes along them.
    Box { c: V, axes: [V; 3], e: V },
    /// Centre, unit axis, radius, half length.
    Cyl { c: V, u: V, r: f64, hh: f64 },
    Ball { c: V, r: f64 },
    /// A triangle: convex, with no inside, so its signed distance is the distance to it.
    Tri { p: [V; 3] },
}

const X3: [V; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

fn neg(v: V) -> V {
    [-v[0], -v[1], -v[2]]
}

fn unit(v: V) -> Option<V> {
    let n = norm(v);
    (n > 1e-12).then(|| mul(v, 1.0 / n))
}

fn l1(v: V) -> f64 {
    v[0].abs() + v[1].abs() + v[2].abs()
}

impl Solid {
    /// A box with its edges along X Y Z, from its low corner to its high one.
    #[must_use]
    pub fn cuboid(lo: V, hi: V) -> Solid {
        Solid::Box { c: mul(add(lo, hi), 0.5), axes: X3, e: mul(sub(hi, lo), 0.5) }
    }

    /// A cylinder on the Z axis from `z0` to `z1`.
    #[must_use]
    pub fn upright(r: f64, z0: f64, z1: f64) -> Solid {
        Solid::Cyl { c: [0.0, 0.0, (z0 + z1) / 2.0], u: [0.0, 0.0, 1.0], r, hh: (z1 - z0).abs() / 2.0 }
    }

    /// The same solid placed by `x`.
    #[must_use]
    pub fn moved(&self, x: &Xf) -> Solid {
        match *self {
            Solid::Box { c, axes, e } => Solid::Box { c: x.apply(c), axes: axes.map(|a| x.rot(a)), e },
            Solid::Cyl { c, u, r, hh } => Solid::Cyl { c: x.apply(c), u: x.rot(u), r, hh },
            Solid::Ball { c, r } => Solid::Ball { c: x.apply(c), r },
            Solid::Tri { p } => Solid::Tri { p: p.map(|v| x.apply(v)) },
        }
    }

    #[must_use]
    pub fn centre(&self) -> V {
        match *self {
            Solid::Box { c, .. } | Solid::Cyl { c, .. } | Solid::Ball { c, .. } => c,
            Solid::Tri { p } => mul(add(add(p[0], p[1]), p[2]), 1.0 / 3.0),
        }
    }

    /// The radius of the ball about the centre that holds the solid.
    #[must_use]
    pub fn radius(&self) -> f64 {
        match *self {
            Solid::Box { e, .. } => norm(e),
            Solid::Cyl { r, hh, .. } => r.hypot(hh),
            Solid::Ball { r, .. } => r,
            Solid::Tri { p } => {
                let c = self.centre();
                p.iter().map(|v| norm(sub(*v, c))).fold(0.0, f64::max)
            }
        }
    }

    fn axes(&self) -> Vec<V> {
        match *self {
            Solid::Box { axes, .. } => axes.to_vec(),
            Solid::Cyl { u, .. } => vec![u],
            Solid::Ball { .. } => Vec::new(),
            Solid::Tri { p } => {
                let (e0, e1, e2) = (sub(p[1], p[0]), sub(p[2], p[1]), sub(p[0], p[2]));
                vec![cross(e0, e1), e0, e1, e2]
            }
        }
    }

    /// The point of the solid nearest `p` (`p` itself inside).
    #[must_use]
    pub fn proj(&self, p: V) -> V {
        match *self {
            Solid::Box { c, axes, e } => {
                let v = sub(p, c);
                (0..3).fold(c, |q, i| add(q, mul(axes[i], dot(v, axes[i]).clamp(-e[i], e[i]))))
            }
            Solid::Cyl { c, u, r, hh } => {
                let v = sub(p, c);
                let h = dot(v, u);
                let w = sub(v, mul(u, h));
                let rho = norm(w);
                let k = if rho > r { r / rho } else { 1.0 };
                add(add(c, mul(u, h.clamp(-hh, hh))), mul(w, k))
            }
            Solid::Ball { c, r } => {
                let v = sub(p, c);
                let d = norm(v);
                if d > r {
                    add(c, mul(v, r / d))
                } else {
                    p
                }
            }
            Solid::Tri { p: t } => crate::mesh::nearest_on_tri(p, &t),
        }
    }

    /// The support function: how far the solid reaches along `n`.
    #[must_use]
    pub fn h(&self, n: V) -> f64 {
        match *self {
            Solid::Box { c, axes, e } => dot(n, c) + (0..3).map(|i| e[i] * dot(n, axes[i]).abs()).sum::<f64>(),
            Solid::Cyl { c, u, r, hh } => {
                let nu = dot(n, u);
                dot(n, c) + hh * nu.abs() + r * (dot(n, n) - nu * nu).max(0.0).sqrt()
            }
            Solid::Ball { c, r } => dot(n, c) + r * norm(n),
            Solid::Tri { p } => p.iter().map(|v| dot(n, *v)).fold(f64::NEG_INFINITY, f64::max),
        }
    }

    /// Signed distance from `p` to the solid's surface, negative inside.
    #[must_use]
    pub fn sdf(&self, p: V) -> f64 {
        match *self {
            Solid::Box { c, axes, e } => {
                let v = sub(p, c);
                let q: V = std::array::from_fn(|i| dot(v, axes[i]).abs() - e[i]);
                norm(q.map(|x| x.max(0.0))) + q[0].max(q[1]).max(q[2]).min(0.0)
            }
            Solid::Cyl { c, u, r, hh } => {
                let v = sub(p, c);
                let h = dot(v, u);
                let d0 = (dot(v, v) - h * h).max(0.0).sqrt() - r;
                let d1 = h.abs() - hh;
                d0.max(0.0).hypot(d1.max(0.0)) + d0.max(d1).min(0.0)
            }
            Solid::Ball { c, r } => norm(sub(p, c)) - r,
            Solid::Tri { p: t } => norm(sub(p, crate::mesh::nearest_on_tri(p, &t))),
        }
    }

    /// A cylinder's direction from its axis out to `p`, square to the axis.
    fn radial(&self, p: V) -> Option<V> {
        match *self {
            Solid::Cyl { c, u, .. } => {
                let v = sub(p, c);
                Some(sub(v, mul(u, dot(v, u))))
            }
            _ => None,
        }
    }
}

/// The gap along unit `n`: a lower bound on the distance, whatever `n` is.
fn sep(e: &Solid, o: &Solid, n: V) -> f64 {
    -o.h(neg(n)) - e.h(n)
}

/// The gap between `e` and `o`, mm: never more than the truth; negative when they overlap, at least that far in.
#[must_use]
pub fn gap(e: &Solid, o: &Solid) -> f64 {
    if let Solid::Ball { c, r } = *e {
        return o.sdf(c) - r;
    }
    if let Solid::Ball { c, r } = *o {
        return e.sdf(c) - r;
    }
    let mut a = e.centre();
    let mut b = o.proj(a);
    let first = sub(b, a);
    let mut settled = false;
    for _ in 0..300 {
        let a1 = e.proj(b);
        let b1 = o.proj(a1);
        let mv = l1(sub(a1, a)) + l1(sub(b1, b));
        (a, b) = (a1, b1);
        if mv < 1e-7 {
            settled = true;
            break;
        }
    }
    let d = sub(b, a);
    let n = norm(d);
    // Settled apart, the projections' direction gives the gap. In each other, or not settled in 300 rounds, that one
    // direction can read far too deep (10.6 where the least overlap was 1.8), or far too close (0.01 where the gap was
    // 0.65): the best of it and the candidates below.
    let along = if n > 1e-6 { sep(e, o, mul(d, 1.0 / n)) } else { f64::NEG_INFINITY };
    if settled && along >= 0.0 {
        return along;
    }
    let (ea, oa) = (e.axes(), o.axes());
    let mut dirs = vec![first, sub(o.centre(), e.centre())];
    dirs.extend(&oa);
    dirs.extend(&ea);
    for u in &oa {
        for w in &ea {
            dirs.push(cross(*u, *w));
        }
    }
    dirs.extend(e.radial(o.centre()));
    dirs.extend(o.radial(e.centre()));
    let (mut best, mut bn) = (along, if n > 1e-6 { mul(d, 1.0 / n) } else { X3[2] });
    for m in dirs.into_iter().filter_map(unit).flat_map(|m| [m, neg(m)]) {
        let s = sep(e, o, m);
        if s > best {
            (best, bn) = (s, m);
        }
    }
    let best = climb(e, o, bn, best);
    // Projections that met put the solids in each other; unsettled ones say nothing either way.
    if n > 1e-6 { best } else { best.min(0.0) }
}

/// From direction `n`, which reads `s`, step round the sphere while the separation grows. Every reading is a separation
/// along some direction, so the gap stays a lower bound. It finds an edge against an edge, which no candidate meets
/// square: a turned box 1.53 into a cylinder read 3.71 deep from the candidates alone.
fn climb(e: &Solid, o: &Solid, mut n: V, mut s: f64) -> f64 {
    const TURNS: [(f64, f64); 8] = [
        (1.0, 0.0),
        (-1.0, 0.0),
        (0.0, 1.0),
        (0.0, -1.0),
        (FRAC_1_SQRT_2, FRAC_1_SQRT_2),
        (-FRAC_1_SQRT_2, FRAC_1_SQRT_2),
        (FRAC_1_SQRT_2, -FRAC_1_SQRT_2),
        (-FRAC_1_SQRT_2, -FRAC_1_SQRT_2),
    ];
    // A move must gain a millionth of a millimetre, and there are at most 64: rounding alone cannot keep it going.
    let (mut step, mut moves) = (0.05, 0);
    while step > 1e-7 && moves < 64 {
        let Some(t1) = unit(cross(n, if n[0].abs() < 0.9 { X3[0] } else { X3[1] })) else { break };
        let t2 = cross(n, t1);
        let better = TURNS.iter().find_map(|&(a, b)| {
            let m = unit(add(n, add(mul(t1, a * step), mul(t2, b * step))))?;
            let r = sep(e, o, m);
            (r > s + 1e-6).then_some((r, m))
        });
        match better {
            Some((r, m)) => (s, n, moves) = (r, m, moves + 1),
            None => step *= 0.5,
        }
    }
    s
}

#[cfg(test)]
#[path = "solid_tests.rs"]
mod tests;
