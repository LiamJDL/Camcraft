//! The stock's frames, lattice and mesher on made-up shapes.

use std::collections::HashMap;

use super::{bounds, dot, turn, upright, Grid};
use crate::mesh::{Tri, V};
use crate::nets;

/// A box's twelve triangles, faces out (corner bits: x 1, y 2, z 4).
fn cuboid(lo: V, hi: V) -> Vec<Tri> {
    let c = |i: usize| -> V { std::array::from_fn(|q| if i & (1 << q) == 0 { lo[q] } else { hi[q] }) };
    let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    quads.iter().flat_map(|q| [[c(q[0]), c(q[1]), c(q[2])], [c(q[0]), c(q[2]), c(q[3])]]).collect()
}

fn volume(tris: &[Tri]) -> f64 {
    tris.iter().map(|[a, b, c]| dot(*a, [b[1] * c[2] - b[2] * c[1], b[2] * c[0] - b[0] * c[2], b[0] * c[1] - b[1] * c[0]])).sum::<f64>() / 6.0
}

#[test]
fn upright_stands_each_axis_on_z_and_turns_rigidly() {
    let s = 0.5f64.sqrt();
    for u in [[0.0, 0.0, 1.0], [0.0, 0.0, -1.0], [0.0, -1.0, 0.0], [0.0, 1.0, 0.0], [s, 0.0, s], [-0.6, 0.48, 0.64]] {
        let r = upright(u);
        let z = turn(&r, u);
        assert!((z[0].abs() + z[1].abs() + (z[2] - 1.0).abs()) < 1e-12, "{u:?} went to {z:?}");
        for i in 0..3 {
            for j in 0..3 {
                assert!((dot(r[i], r[j]) - f64::from(u8::from(i == j))).abs() < 1e-12, "{u:?}: rows {i} {j}");
            }
        }
    }
}

#[test]
fn a_box_comes_back_closed_faces_out_with_its_walls_within_half_a_cell() {
    let (lo, hi, cell) = ([-10.3, -4.1, 2.2], [12.6, 7.9, 9.7], 0.5);
    let stock = cuboid(lo, hi);
    let (a, b) = bounds(stock.iter().flatten().copied());
    let g = Grid::of(a, b, cell);
    let tris = nets::surface(&g.raw(&stock), g.dims, g.origin, g.cell);
    let mut edges: HashMap<([u64; 3], [u64; 3]), i32> = HashMap::new();
    for t in &tris {
        for i in 0..3 {
            *edges.entry((t[i].map(f64::to_bits), t[(i + 1) % 3].map(f64::to_bits))).or_default() += 1;
        }
    }
    assert!(edges.iter().all(|((a, b), n)| edges.get(&(*b, *a)) == Some(n)), "an edge without its twin: the mesh is open");
    let d: V = std::array::from_fn(|q| hi[q] - lo[q]);
    let (want, sides) = (d[0] * d[1] * d[2], 2.0 * (d[0] + d[1]) * d[2]);
    let got = volume(&tris);
    assert!((got - want).abs() <= 0.5 * cell * sides + 0.01 * want, "volume {got:.1}, the box is {want:.1}");
}
