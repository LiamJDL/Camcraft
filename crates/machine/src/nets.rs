//! The cut stock's surface from CamCraft's packed lattice of signed distances (material below zero), by naive surface
//! nets: one vertex in each lattice cell whose corners change sign, at the mean of its edges' zero crossings, and a
//! quad across every lattice edge that changes sign. Fast enough to re-mesh a whole stock as the program plays, where
//! the field's own export mesher takes minutes.
//! Provenance: our own; surface nets as published (Gibson 1998), nothing copied.

use crate::mesh::{Tri, V};

const CORNER: [[usize; 3]; 8] = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0, 0, 1], [1, 0, 1], [0, 1, 1], [1, 1, 1]];
const EDGE: [(usize, usize); 12] = [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)];

/// The zero surface of `d`, laid out x fastest then y then z over `dims` texels; texel `(i, j, k)` stands at
/// `(origin + (i, j, k) + 0.5) * cell`. Triangles face out of the material.
#[must_use]
pub fn surface(d: &[f32], dims: [usize; 3], origin: [i32; 3], cell: f64) -> Vec<Tri> {
    let [nx, ny, nz] = dims;
    if nx < 2 || ny < 2 || nz < 2 || d.len() < nx * ny * nz {
        return Vec::new();
    }
    let solid = |i: usize, j: usize, k: usize| d[(k * ny + j) * nx + i] < 0.0;
    let (cx, cy, cz) = (nx - 1, ny - 1, nz - 1);
    let mut vid = vec![u32::MAX; cx * cy * cz];
    let mut verts: Vec<V> = Vec::new();
    for k in 0..cz {
        for j in 0..cy {
            for i in 0..cx {
                let v = CORNER.map(|c| d[((k + c[2]) * ny + j + c[1]) * nx + i + c[0]]);
                let inside = v.iter().filter(|x| **x < 0.0).count();
                if inside == 0 || inside == 8 {
                    continue;
                }
                let (mut s, mut n) = ([0.0f64; 3], 0.0);
                for (a, b) in EDGE {
                    if (v[a] < 0.0) != (v[b] < 0.0) {
                        let t = f64::from(v[a] / (v[a] - v[b]));
                        for q in 0..3 {
                            s[q] += CORNER[a][q] as f64 + t * (CORNER[b][q] as f64 - CORNER[a][q] as f64);
                        }
                        n += 1.0;
                    }
                }
                vid[(k * cy + j) * cx + i] = u32::try_from(verts.len()).unwrap_or(u32::MAX);
                let at = [i, j, k];
                verts.push(std::array::from_fn(|q| (f64::from(origin[q]) + at[q] as f64 + s[q] / n + 0.5) * cell));
            }
        }
    }
    let cid = |i: usize, j: usize, k: usize| vid[(k * cy + j) * cx + i];
    let mut tris = Vec::new();
    let mut quad = |q: [u32; 4], out: bool| {
        if q.contains(&u32::MAX) {
            return;
        }
        let p = q.map(|x| verts[x as usize]);
        let (a, b, c, e) = if out { (p[0], p[1], p[2], p[3]) } else { (p[0], p[3], p[2], p[1]) };
        tris.push([a, b, c]);
        tris.push([a, c, e]);
    };
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let a = solid(i, j, k);
                // The four cells round each lattice edge, in turn about the edge's own direction.
                if i + 1 < nx && j >= 1 && k >= 1 && j < cy && k < cz && a != solid(i + 1, j, k) {
                    quad([cid(i, j - 1, k - 1), cid(i, j, k - 1), cid(i, j, k), cid(i, j - 1, k)], a);
                }
                if j + 1 < ny && i >= 1 && k >= 1 && i < cx && k < cz && a != solid(i, j + 1, k) {
                    quad([cid(i - 1, j, k - 1), cid(i - 1, j, k), cid(i, j, k), cid(i, j, k - 1)], a);
                }
                if k + 1 < nz && i >= 1 && j >= 1 && i < cx && j < cy && a != solid(i, j, k + 1) {
                    quad([cid(i - 1, j - 1, k), cid(i, j - 1, k), cid(i, j, k), cid(i - 1, j, k)], a);
                }
            }
        }
    }
    tris
}
