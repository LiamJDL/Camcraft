//! Tests of `mesh.rs`.

use super::*;

fn brute(a: &[Tri], b: &[Tri], x: &Xf) -> f64 {
    let mut d = f64::INFINITY;
    for ta in a {
        for tb in b {
            d = d.min(tri_tri(ta, &[x.apply(tb[0]), x.apply(tb[1]), x.apply(tb[2])]));
        }
    }
    d
}

#[test]
fn triangle_distances_are_exact() {
    let t: Tri = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]];
    let up = |z: f64| -> Tri { [[1.0, 1.0, z], [3.0, 1.0, z], [1.0, 3.0, z]] };
    assert!((tri_tri(&t, &up(2.5)) - 2.5).abs() < 1e-12);
    let pierce: Tri = [[2.0, 2.0, -1.0], [2.0, 2.0, 1.0], [4.0, 2.0, 1.0]];
    assert_eq!(tri_tri(&t, &pierce), 0.0);
    let beside: Tri = [[12.0, 0.0, 0.0], [14.0, 0.0, 0.0], [12.0, 3.0, 0.0]];
    assert!((tri_tri(&t, &beside) - 2.0).abs() < 1e-12);
    let skew: Tri = [[5.0, 5.0, 4.0], [5.0, 5.0, 9.0], [6.0, 5.0, 9.0]];
    assert!((tri_tri(&t, &skew) - 4.0).abs() < 1e-12);
}

#[test]
fn the_tree_matches_every_pair() {
    let a: Vec<Tri> = cylinder(25.0, -40.0, 40.0, 24).into_iter().chain(cuboid([30.0, -5.0, -5.0], [60.0, 5.0, 5.0])).collect();
    let b: Vec<Tri> = sphere([0.0, 0.0, 0.0], 12.0).into_iter().chain(cuboid([-8.0, -8.0, 20.0], [8.0, 8.0, 30.0])).collect();
    let (ta, tb) = (Bvh::new(a.clone()), Bvh::new(b.clone()));
    let mut seen = (0, 0);
    for k in 0..40 {
        let ang = 0.37 * f64::from(k);
        let (s, c) = ang.sin_cos();
        let x = Xf { r: [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], t: [30.0 + 2.0 * f64::from(k), 3.0 * s, 10.0 * c] };
        let want = brute(&a, &b, &x);
        match ta.distance_under(&tb, &x, 6.0) {
            Some(d) => {
                assert!((d - want).abs() < 1e-9, "pose {k}: tree {d}, every pair {want}");
                seen.0 += 1;
            }
            None => {
                assert!(want >= 6.0 - 1e-9, "pose {k}: tree says apart, every pair {want}");
                seen.1 += 1;
            }
        }
    }
    assert!(seen.0 > 5 && seen.1 > 5, "the poses must test both answers: {seen:?}");
}
