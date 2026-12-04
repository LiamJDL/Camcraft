use super::{angles, cover, Cutter};
use crate::mesh::{add, cuboid, mul, Bvh, Tri, V};

/// Two triangles over the parallelogram from `o` along `u` then `v`, facing `u` x `v`.
fn quad(o: V, u: V, v: V) -> [Tri; 2] {
    let (a, b, c) = (add(o, u), add(add(o, u), v), add(o, v));
    [[o, a, b], [o, b, c]]
}

/// A block 100 x 60 x 40 with a pocket 20 x 20, 15 deep, in its -Y face.
fn block() -> Vec<Tri> {
    let (x, y, z) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
    let s = |v: V, k: f64| mul(v, k);
    let mut t = Vec::new();
    for q in [
        quad([0.0, 0.0, 40.0], s(x, 100.0), s(y, 60.0)),  // top, +Z
        quad([0.0, 0.0, 0.0], s(y, 60.0), s(x, 100.0)),   // bottom, -Z
        quad([100.0, 0.0, 0.0], s(y, 60.0), s(z, 40.0)),  // +X
        quad([0.0, 0.0, 0.0], s(z, 40.0), s(y, 60.0)),    // -X
        quad([0.0, 60.0, 0.0], s(z, 40.0), s(x, 100.0)),  // +Y
        quad([0.0, 0.0, 0.0], s(x, 40.0), s(z, 40.0)),    // -Y, round the pocket's mouth
        quad([60.0, 0.0, 0.0], s(x, 40.0), s(z, 40.0)),
        quad([40.0, 0.0, 0.0], s(x, 20.0), s(z, 10.0)),
        quad([40.0, 0.0, 30.0], s(x, 20.0), s(z, 10.0)),
        quad([40.0, 15.0, 10.0], s(x, 20.0), s(z, 20.0)), // the pocket's floor, -Y
        quad([40.0, 0.0, 10.0], s(y, 15.0), s(z, 20.0)),  // its walls: +X, -X, +Z, -Z
        quad([60.0, 0.0, 10.0], s(z, 20.0), s(y, 15.0)),
        quad([40.0, 0.0, 10.0], s(x, 20.0), s(y, 15.0)),
        quad([40.0, 0.0, 30.0], s(y, 15.0), s(x, 20.0)),
    ] {
        t.extend(q);
    }
    t
}

#[test]
fn the_top_first_then_the_side_with_the_pocket() {
    let part = block();
    // On a plate 10 thick, 20 wider all round.
    let mut solid = part.clone();
    solid.extend(cuboid([-20.0, -20.0, -10.0], [120.0, 80.0, 0.0]));
    let c = cover(&part, &solid, None, Cutter { r: 5.0, holder_r: 20.0, out: f64::INFINITY }, 0.5, &|d: V| d[2] >= -0.5);
    let axes: Vec<V> = c.chosen.iter().map(|i| i.d).collect();
    assert_eq!(axes.len(), 2, "{axes:?}");
    assert_eq!(axes[0], [0.0, 0.0, 1.0]);
    assert!(axes[1][1] < -0.9999, "{axes:?}");
    // The side walls are reached from the top only with the whole 40 of the block sticking out under the holder.
    assert!((c.chosen[0].reach - 40.0).abs() < 0.6, "{}", c.chosen[0].reach);
    // The pocket from -Y: its floor 400 less the four R5 corners (21.5) and a strip round its edge; of its walls only
    // the middle 10 of each 20 (the corners stay R5): 600.
    assert!((330.0..380.0).contains(&c.chosen[1].floors) && (540.0..610.0).contains(&c.chosen[1].walls), "{} {}", c.chosen[1].floors, c.chosen[1].walls);
    // The pocket is 15 deep, and the plate stands 20 proud of its face: the holder has to clear the plate.
    assert!((c.chosen[1].reach - 35.0).abs() < 0.6, "{}", c.chosen[1].reach);
    // The bottom is behind the plate; the pocket's corners are tighter than the cutter.
    assert!(c.down == 0.0 && c.slopes == 0.0 && (6600.0..6800.0).contains(&c.blocked), "{} {} {}", c.down, c.slopes, c.blocked);
    assert_eq!(angles(axes[1]), (-90.0, 0.0));
}

#[test]
fn faces_on_the_stock_are_left_as_supplied() {
    let part = block();
    let stock = Bvh::new(cuboid([0.0; 3], [100.0, 60.0, 40.0]));
    let c = cover(&part, &part, Some(&stock), Cutter { r: 5.0, holder_r: 20.0, out: f64::INFINITY }, 0.5, &|d| d[2] >= -0.5);
    assert!((c.total - 1600.0).abs() < 1.0, "{}", c.total);
    assert_eq!(c.chosen.len(), 2);
    assert!(c.down == 0.0 && c.blocked < 700.0, "{} {}", c.down, c.blocked);
}

#[test]
fn the_angles_turn_each_side_up() {
    for d in [[0.0, -1.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [0.6, 0.0, 0.8]] {
        let (a, b) = angles(d);
        let (a, b) = (a.to_radians(), b.to_radians());
        let back = [-a.sin() * b.sin(), a.sin() * b.cos(), a.cos()];
        assert!((0..3).all(|k| (back[k] - d[k]).abs() < 1e-12), "{d:?} -> {back:?}");
    }
}

