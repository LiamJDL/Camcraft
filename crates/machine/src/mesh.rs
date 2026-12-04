//! Rigid transforms, triangle soups, and the least distance between two soups placed by a rigid transform: a tree of
//! boxes over each soup, walked in pairs, with an exact triangle-to-triangle distance at the leaves; and from convex
//! solids to a soup, the solids against each triangle the tree does not rule out.
//! Provenance: C. Ericson, "Real-Time Collision Detection" (2005): the closest points of two segments (5.1.9) and of a
//! point and a triangle (5.1.5), and the pairwise walk of two bounding-volume trees (6.3); the segment-triangle crossing
//! test of Moller and Trumbore (1997). Our own code.

use crate::solid::{gap, Solid};

pub type V = [f64; 3];
pub type Tri = [V; 3];

#[inline]
#[must_use]
pub fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
#[inline]
#[must_use]
pub fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
#[must_use]
pub fn mul(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
#[inline]
#[must_use]
pub fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
#[inline]
#[must_use]
pub fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
#[inline]
#[must_use]
pub fn norm(a: V) -> f64 {
    dot(a, a).sqrt()
}

/// A rigid transform `p -> r * p + t` (`r` by rows).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Xf {
    pub r: [V; 3],
    pub t: V,
}

impl Xf {
    pub const ID: Xf = Xf { r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], t: [0.0; 3] };

    #[must_use]
    pub fn shift(t: V) -> Xf {
        Xf { t, ..Xf::ID }
    }
    #[must_use]
    pub fn rot(&self, v: V) -> V {
        [dot(self.r[0], v), dot(self.r[1], v), dot(self.r[2], v)]
    }
    #[must_use]
    pub fn apply(&self, p: V) -> V {
        add(self.rot(p), self.t)
    }
    #[must_use]
    pub fn inv(&self) -> Xf {
        let c = |k: usize| [self.r[0][k], self.r[1][k], self.r[2][k]];
        let r = [c(0), c(1), c(2)];
        Xf { r, t: [-dot(r[0], self.t), -dot(r[1], self.t), -dot(r[2], self.t)] }
    }
    /// `self` after `inner`: `p -> self(inner(p))`.
    #[must_use]
    pub fn after(&self, inner: &Xf) -> Xf {
        let col = |k: usize| [inner.r[0][k], inner.r[1][k], inner.r[2][k]];
        let row = |i: usize| [dot(self.r[i], col(0)), dot(self.r[i], col(1)), dot(self.r[i], col(2))];
        Xf { r: [row(0), row(1), row(2)], t: self.apply(inner.t) }
    }
}

/// The least distance between segments `p1 q1` and `p2 q2` (Ericson 5.1.9).
fn seg_seg(p1: V, q1: V, p2: V, q2: V) -> f64 {
    let (d1, d2, r) = (sub(q1, p1), sub(q2, p2), sub(p1, p2));
    let (a, e, f) = (dot(d1, d1), dot(d2, d2), dot(d2, r));
    let tiny = 1e-24;
    let (s, t);
    if a <= tiny && e <= tiny {
        return norm(r);
    }
    if a <= tiny {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = dot(d1, r);
        if e <= tiny {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = dot(d1, d2);
            let denom = a * e - b * b;
            let mut s0 = if denom > 1e-14 * a * e { ((b * f - c * e) / denom).clamp(0.0, 1.0) } else { 0.0 };
            let mut t0 = (b * s0 + f) / e;
            if t0 < 0.0 {
                t0 = 0.0;
                s0 = (-c / a).clamp(0.0, 1.0);
            } else if t0 > 1.0 {
                t0 = 1.0;
                s0 = ((b - c) / a).clamp(0.0, 1.0);
            }
            s = s0;
            t = t0;
        }
    }
    norm(sub(add(p1, mul(d1, s)), add(p2, mul(d2, t))))
}

/// The least distance from `p` to the triangle `t` (Ericson 5.1.5).
fn pt_tri(p: V, t: &Tri) -> f64 {
    norm(sub(p, nearest_on_tri(p, t)))
}

/// The point of triangle `t` nearest `p`.
#[must_use]
pub fn nearest_on_tri(p: V, t: &Tri) -> V {
    let [a, b, c] = *t;
    let (ab, ac, ap) = (sub(b, a), sub(c, a), sub(p, a));
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = sub(p, b);
    let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return add(a, mul(ab, d1 / (d1 - d3)));
    }
    let cp = sub(p, c);
    let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return add(a, mul(ac, d2 / (d2 - d6)));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        return add(b, mul(sub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6))));
    }
    let k = 1.0 / (va + vb + vc);
    add(a, add(mul(ab, vb * k), mul(ac, vc * k)))
}

/// Whether segment `p q` crosses triangle `t` (Moller-Trumbore); a segment in the triangle's plane never does here.
fn seg_crosses(p: V, q: V, t: &Tri) -> bool {
    let (d, e1, e2) = (sub(q, p), sub(t[1], t[0]), sub(t[2], t[0]));
    let h = cross(d, e2);
    let a = dot(e1, h);
    if a.abs() <= 1e-12 * norm(d) * norm(e1) * norm(e2) {
        return false;
    }
    let f = 1.0 / a;
    let s = sub(p, t[0]);
    let u = f * dot(s, h);
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let qv = cross(s, e1);
    let v = f * dot(d, qv);
    if v < 0.0 || u + v > 1.0 {
        return false;
    }
    (0.0..=1.0).contains(&(f * dot(e2, qv)))
}

/// The least distance between two triangles: 0 when they cross or touch.
#[must_use]
pub fn tri_tri(a: &Tri, b: &Tri) -> f64 {
    for k in 0..3 {
        let n = (k + 1) % 3;
        if seg_crosses(a[k], a[n], b) || seg_crosses(b[k], b[n], a) {
            return 0.0;
        }
    }
    let mut d = f64::INFINITY;
    for i in 0..3 {
        for j in 0..3 {
            d = d.min(seg_seg(a[i], a[(i + 1) % 3], b[j], b[(j + 1) % 3]));
        }
    }
    for k in 0..3 {
        d = d.min(pt_tri(a[k], b)).min(pt_tri(b[k], a));
    }
    d
}

#[derive(Clone, Copy, Debug)]
struct Node {
    lo: V,
    hi: V,
    c: V,
    r: f64,
    leaf: bool,
    /// A leaf: its first triangle and count. Otherwise: its two children.
    a: u32,
    b: u32,
}

const LEAF: usize = 4;

/// A triangle soup and a tree of boxes over it, in the soup's own frame.
#[derive(Clone, Debug, Default)]
pub struct Bvh {
    nodes: Vec<Node>,
    pub tris: Vec<Tri>,
}

fn centroid(t: &Tri) -> V {
    mul(add(add(t[0], t[1]), t[2]), 1.0 / 3.0)
}

fn build(tris: &mut [Tri], first: usize, nodes: &mut Vec<Node>) -> u32 {
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    let (mut clo, mut chi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for t in tris.iter() {
        let c = centroid(t);
        for k in 0..3 {
            for p in t {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
            clo[k] = clo[k].min(c[k]);
            chi[k] = chi[k].max(c[k]);
        }
    }
    let me = nodes.len();
    nodes.push(Node { lo, hi, c: mul(add(lo, hi), 0.5), r: 0.5 * norm(sub(hi, lo)), leaf: true, a: first as u32, b: tris.len() as u32 });
    if tris.len() > LEAF {
        let ext = sub(chi, clo);
        let ax = if ext[0] >= ext[1] && ext[0] >= ext[2] { 0 } else if ext[1] >= ext[2] { 1 } else { 2 };
        let mid = tris.len() / 2;
        tris.select_nth_unstable_by(mid, |p, q| centroid(p)[ax].total_cmp(&centroid(q)[ax]));
        let (l, r) = tris.split_at_mut(mid);
        let left = build(l, first, nodes);
        let right = build(r, first + mid, nodes);
        nodes[me] = Node { leaf: false, a: left, b: right, ..nodes[me] };
    }
    me as u32
}

/// The gap between box `lo hi` and the box of half-sizes `h` round `c`.
fn box_gap(lo: V, hi: V, c: V, h: V) -> f64 {
    let mut s = 0.0;
    for k in 0..3 {
        let d = (lo[k] - (c[k] + h[k])).max((c[k] - h[k]) - hi[k]).max(0.0);
        s += d * d;
    }
    s.sqrt()
}

impl Bvh {
    #[must_use]
    pub fn new(mut tris: Vec<Tri>) -> Bvh {
        let mut nodes = Vec::new();
        if !tris.is_empty() {
            build(&mut tris, 0, &mut nodes);
        }
        Bvh { nodes, tris }
    }

    /// The box of the soup in its own frame, `None` when it is empty.
    #[must_use]
    pub fn bounds(&self) -> Option<(V, V)> {
        self.nodes.first().map(|n| (n.lo, n.hi))
    }

    /// A lower bound of the distance from node `i` of this soup to node `j` of `other`, placed by `x` with `abs`
    /// the element-wise size of its rotation: j's box turned into this frame and boxed again.
    fn node_gap(&self, i: usize, other: &Bvh, j: usize, x: &Xf, abs: &[V; 3]) -> f64 {
        let (ni, nj) = (&self.nodes[i], &other.nodes[j]);
        let h = mul(sub(nj.hi, nj.lo), 0.5);
        let c = x.apply(nj.c);
        let hh = [dot(abs[0], h), dot(abs[1], h), dot(abs[2], h)];
        box_gap(ni.lo, ni.hi, c, hh).max(norm(sub(ni.c, c)) - ni.r - nj.r)
    }

    /// A lower bound of the distance from this soup to `other` placed by `x`, from their boxes alone; infinite when
    /// either is empty.
    #[must_use]
    pub fn gap(&self, other: &Bvh, x: &Xf) -> f64 {
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return f64::INFINITY;
        }
        self.node_gap(0, other, 0, x, &x.r.map(|r| r.map(f64::abs)))
    }

    /// The least distance from this soup to `other` placed by `x` (other's frame into this one's), when it is under
    /// `limit`: 0 when they touch or cross. A soup wholly inside the other without touching it reads as apart.
    #[must_use]
    pub fn distance_under(&self, other: &Bvh, x: &Xf, limit: f64) -> Option<f64> {
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return None;
        }
        let abs = x.r.map(|r| r.map(f64::abs));
        let mut best = limit;
        // Each pair of nodes with its lower bound; of two halves the nearer is read first, so the least is found early
        // and the rest falls to it.
        let mut stack = vec![(0_u32, 0_u32, self.node_gap(0, other, 0, x, &abs))];
        while let Some((i, j, lb)) = stack.pop() {
            if lb >= best {
                continue;
            }
            let (ni, nj) = (&self.nodes[i as usize], &other.nodes[j as usize]);
            if ni.leaf && nj.leaf {
                for tb in &other.tris[nj.a as usize..(nj.a + nj.b) as usize] {
                    let tb = [x.apply(tb[0]), x.apply(tb[1]), x.apply(tb[2])];
                    for ta in &self.tris[ni.a as usize..(ni.a + ni.b) as usize] {
                        let d = tri_tri(ta, &tb);
                        if d < best {
                            best = d;
                            if best <= 0.0 {
                                return Some(0.0);
                            }
                        }
                    }
                }
            } else {
                let halves = if nj.leaf || (!ni.leaf && ni.r >= nj.r) { [(ni.a, j), (ni.b, j)] } else { [(i, nj.a), (i, nj.b)] };
                let [p, q] = halves.map(|(a, b)| (a, b, self.node_gap(a as usize, other, b as usize, x, &abs)));
                let (far, near) = if p.2 <= q.2 { (q, p) } else { (p, q) };
                for h in [far, near] {
                    if h.2 < best {
                        stack.push(h);
                    }
                }
            }
        }
        (best < limit).then_some(best)
    }

    /// The least distance from convex `solids`, given in this soup's frame, to the soup, when it is under `limit`: 0
    /// when one touches or crosses a triangle or holds it. Each node is bounded by the ball that holds it.
    #[must_use]
    pub fn solids_under(&self, solids: &[Solid], limit: f64) -> Option<f64> {
        if self.nodes.is_empty() || solids.is_empty() {
            return None;
        }
        let bound = |i: u32| {
            let n = &self.nodes[i as usize];
            (i, solids.iter().map(|s| s.sdf(n.c) - n.r).fold(f64::INFINITY, f64::min))
        };
        let mut best = limit;
        let mut stack = vec![bound(0)];
        while let Some((i, lb)) = stack.pop() {
            if lb >= best {
                continue;
            }
            let n = &self.nodes[i as usize];
            if n.leaf {
                for t in &self.tris[n.a as usize..(n.a + n.b) as usize] {
                    let t = Solid::Tri { p: *t };
                    for s in solids {
                        let d = gap(s, &t);
                        if d < best {
                            best = d;
                            if best <= 0.0 {
                                return Some(0.0);
                            }
                        }
                    }
                }
            } else {
                let (p, q) = (bound(n.a), bound(n.b));
                let (far, near) = if p.1 <= q.1 { (q, p) } else { (p, q) };
                for h in [far, near] {
                    if h.1 < best {
                        stack.push(h);
                    }
                }
            }
        }
        (best < limit).then_some(best)
    }
}

/// A closed cylinder about Z from `z0` to `z1` of radius `r`; its polygon is drawn round the circle, so it holds it.
#[must_use]
pub fn cylinder(r: f64, z0: f64, z1: f64, n: usize) -> Vec<Tri> {
    let rr = r / (std::f64::consts::PI / n as f64).cos();
    let p = |k: usize, z: f64| {
        let a = std::f64::consts::TAU * k as f64 / n as f64;
        [rr * a.cos(), rr * a.sin(), z]
    };
    let mut out = Vec::with_capacity(4 * n);
    for k in 0..n {
        let (a0, a1, b0, b1) = (p(k, z0), p(k + 1, z0), p(k, z1), p(k + 1, z1));
        out.push([a0, a1, b1]);
        out.push([a0, b1, b0]);
        out.push([[0.0, 0.0, z0], a1, a0]);
        out.push([[0.0, 0.0, z1], b0, b1]);
    }
    out
}

/// A closed sphere of radius `r` about `c`, its polygons held outside the sphere.
#[must_use]
pub fn sphere(c: V, r: f64) -> Vec<Tri> {
    let (nl, nm) = (12_usize, 24_usize);
    let rr = r / (std::f64::consts::PI / nm as f64).cos() / (std::f64::consts::PI / (2 * nl) as f64).cos();
    let p = |i: usize, j: usize| {
        let th = std::f64::consts::PI * i as f64 / nl as f64;
        let ph = std::f64::consts::TAU * j as f64 / nm as f64;
        add(c, [rr * th.sin() * ph.cos(), rr * th.sin() * ph.sin(), rr * th.cos()])
    };
    let mut out = Vec::new();
    for i in 0..nl {
        for j in 0..nm {
            let (a, b, cc, d) = (p(i, j), p(i + 1, j), p(i + 1, j + 1), p(i, j + 1));
            if i > 0 {
                out.push([a, b, d]);
            }
            if i + 1 < nl {
                out.push([b, cc, d]);
            }
        }
    }
    out
}

/// A closed box from `lo` to `hi`.
#[must_use]
pub fn cuboid(lo: V, hi: V) -> Vec<Tri> {
    let p = |i: usize| [if i & 1 == 0 { lo[0] } else { hi[0] }, if i & 2 == 0 { lo[1] } else { hi[1] }, if i & 4 == 0 { lo[2] } else { hi[2] }];
    let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    quads.iter().flat_map(|q| [[p(q[0]), p(q[1]), p(q[2])], [p(q[0]), p(q[2]), p(q[3])]]).collect()
}

#[cfg(test)]
#[path = "mesh_tests.rs"]
mod tests;
