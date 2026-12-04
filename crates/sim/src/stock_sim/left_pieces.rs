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
/// largest first). How far a piece reaches is the longest of the
/// shortest paths through its own voxels (all 26 neighbours) from the
/// voxels beside the part, each of those a voxel's step from it. An
/// `open` column (crossings that do not pair: a face of the part lies
/// on its ray) is the part's surface here: a sliver against a face the
/// grid's centres land on still touches it.
pub(super) fn pieces(g: &Grid, rest: &Bits, part: &Bits, open: &[bool], min_proud: f64) -> (Vec<Piece>, Vec<Piece>) {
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
            left.push(piece(g, &run, Some((far, dist[far]))));
        }
    }
    freed.sort_by_key(|f| Reverse(f.voxels));
    (left, freed)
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
