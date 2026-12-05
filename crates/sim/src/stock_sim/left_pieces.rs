//! The pieces of a leftover reading (`left`): one face-connected run of
//! leftover voxels each, split from `left` by the 400-line law.
//! Provenance: textbook flood fill and Dijkstra's shortest paths on the
//! voxel grid; nothing from vendor binaries.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use super::{Bits, Grid, Piece, Point3};

/// A distance the heap can order (finite by construction).
#[derive(Clone, Copy, PartialEq)]
struct Mm(f64);

impl Eq for Mm {}

impl PartialOrd for Mm {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Mm {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

/// Split `rest` into pieces: those sharing a face with the part and
/// reaching farther than `min_proud` from it (metal left standing),
/// and those touching the part nowhere (cut free,
/// largest first), each piece left standing with its voxels. How far a piece reaches is the longest of the
/// shortest paths through its own voxels (all 26 neighbours) from the
/// voxels beside the part, each of those a voxel's step from it. An
/// `open` column (crossings that do not pair: a face of the part lies
/// on its ray) is the part's surface here: a sliver against a face the
/// grid's centres land on still touches it.
pub(super) fn pieces(g: &Grid, rest: &Bits, part: &Bits, open: &[bool], min_proud: f64) -> (Vec<(Piece, Vec<usize>)>, Vec<Piece>) {
    let surface = |u: usize| part.get(u) || open.get(u % (g.nx * g.ny)).copied().unwrap_or(false);
    let mut seen = Bits::new(g.len());
    // Each voxel's place in its piece's run while that piece is measured
    // (u32::MAX: not in it). A binary search of the run for every
    // neighbour took a 120 x 80 x 6 sheet on tabs 160 s at 0.1 mm.
    let mut at = vec![u32::MAX; g.len()];
    let (mut left, mut freed) = (Vec::new(), Vec::new());
    let mut stack: Vec<usize> = Vec::new();
    for v0 in rest.ones() {
        if seen.get(v0) {
            continue;
        }
        let mut run: Vec<usize> = Vec::new();
        seen.set(v0);
        stack.push(v0);
        while let Some(v) = stack.pop() {
            run.push(v);
            for (u, _) in g.around(v, false) {
                if rest.get(u) && !seen.get(u) {
                    seen.set(u);
                    stack.push(u);
                }
            }
        }
        run.sort_unstable();
        let beside: Vec<usize> = (0..run.len()).filter(|&c| g.around(run[c], false).any(|(u, _)| surface(u))).collect();
        if beside.is_empty() {
            freed.push(piece(g, &run, None));
            continue;
        }
        for (c, &v) in run.iter().enumerate() {
            at[v] = c as u32;
        }
        let mut dist = vec![f64::INFINITY; run.len()];
        let mut heap = BinaryHeap::new();
        for &c in &beside {
            dist[c] = g.h;
            heap.push(Reverse((Mm(g.h), c)));
        }
        while let Some(Reverse((Mm(d), c))) = heap.pop() {
            if d > dist[c] {
                continue;
            }
            for (u, step) in g.around(run[c], true) {
                let cu = at[u] as usize;
                if cu < run.len() {
                    let nd = d + step;
                    if nd < dist[cu] {
                        dist[cu] = nd;
                        heap.push(Reverse((Mm(nd), cu)));
                    }
                }
            }
        }
        for &v in &run {
            at[v] = u32::MAX;
        }
        let far = (0..run.len()).max_by(|&a, &b| dist[a].total_cmp(&dist[b]).then(b.cmp(&a))).unwrap_or(0);
        if dist[far] > min_proud {
            left.push((piece(g, &run, Some((far, dist[far]))), run));
        }
    }
    freed.sort_by_key(|f| Reverse(f.voxels));
    (left, freed)
}

/// Boxes covering a thin piece's voxel centres `pts`, each grown by `m`
/// and clipped to `lo..hi`, so that each is read on an edge no coarser
/// than `t` within `budget` voxels and 500 voxels a side (the envelope's
/// columns, half a voxel, then stay under the column engine's 1000). A
/// box is split at the median of its longest side until it fits; one
/// that fits is still split while it is over a sixteenth of the budget
/// and its halves' boxes fill under half of it (a ring, an L), so the
/// reads hug the piece. Provenance: median split, textbook
/// bounding-volume hierarchy; nothing from vendor binaries.
pub(super) fn tiles(pts: &mut [Point3], m: f64, lo: Point3, hi: Point3, t: f64, budget: usize) -> Vec<(Point3, Point3)> {
    let b = bounds(pts, m, lo, hi);
    let size = |b: &(Point3, Point3)| [b.1.x - b.0.x, b.1.y - b.0.y, b.1.z - b.0.z];
    let vol = |b: &(Point3, Point3)| size(b).iter().map(|d| d.max(0.0)).product::<f64>();
    let s = size(&b);
    let n = vol(&b) / t.powi(3);
    let fits = n <= budget as f64 && s.iter().all(|d| *d <= 500.0 * t);
    if pts.len() < 2 || (fits && n <= budget as f64 / 16.0) {
        return vec![b];
    }
    let ax = if s[0] >= s[1] && s[0] >= s[2] { 0 } else if s[1] >= s[2] { 1 } else { 2 };
    let key = |p: &Point3| [p.x, p.y, p.z][ax];
    let mid = pts.len() / 2;
    pts.select_nth_unstable_by(mid, |a, c| key(a).total_cmp(&key(c)));
    let (a, c) = pts.split_at_mut(mid);
    if fits && vol(&bounds(a, m, lo, hi)) + vol(&bounds(c, m, lo, hi)) > vol(&b) / 2.0 {
        return vec![b];
    }
    let mut out = tiles(a, m, lo, hi, t, budget);
    out.extend(tiles(c, m, lo, hi, t, budget));
    out
}

/// The box of `pts` grown by `m`, clipped to `lo..hi`.
fn bounds(pts: &[Point3], m: f64, lo: Point3, hi: Point3) -> (Point3, Point3) {
    let (mut a, mut b) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for p in pts {
        for (k, v) in [p.x, p.y, p.z].into_iter().enumerate() {
            a[k] = a[k].min(v);
            b[k] = b[k].max(v);
        }
    }
    (
        Point3::new((a[0] - m).max(lo.x), (a[1] - m).max(lo.y), (a[2] - m).max(lo.z)),
        Point3::new((b[0] + m).min(hi.x), (b[1] + m).min(hi.y), (b[2] + m).min(hi.z)),
    )
}

/// One piece's numbers from its sorted voxels.
fn piece(g: &Grid, run: &[usize], far: Option<(usize, f64)>) -> Piece {
    let (mut lo, mut hi) = ([usize::MAX; 3], [0usize; 3]);
    for &v in run {
        let (i, j, k) = g.ijk(v);
        for (a, n) in [i, j, k].into_iter().enumerate() {
            lo[a] = lo[a].min(n);
            hi[a] = hi[a].max(n);
        }
    }
    let corner = |n: [usize; 3], add: f64| {
        Point3::new(g.o.x + (n[0] as f64 + add) * g.h, g.o.y + (n[1] as f64 + add) * g.h, g.o.z + (n[2] as f64 + add) * g.h)
    };
    // A free piece is located by its lowest voxel (the first in index
    // order is on its lowest layer).
    let at_voxel = far.map_or_else(|| run.first().copied().unwrap_or(0), |(c, _)| run.get(c).copied().unwrap_or(0));
    let (i, j, k) = g.ijk(at_voxel);
    Piece {
        voxels: run.len(),
        volume: run.len() as f64 * g.h * g.h * g.h,
        proud: far.map(|(_, d)| d),
        at: g.centre(i, j, k),
        min: corner(lo, 0.0),
        max: corner(hi, 1.0),
        edge: g.h,
    }
}
