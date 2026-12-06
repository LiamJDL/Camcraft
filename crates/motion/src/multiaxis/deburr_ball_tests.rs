//! Pins of the ball end mill on the multi-axis Deburr (#5602): the
//! ball's centre rides r off the chamfer plane, the axis leans clear of
//! an overhang and comes back, no move turns it more than the step, and
//! an edge no pose reaches is refused by name.

use crate::cl::{BreakProfile, MoveKind, Toolpath};
use crate::finishing3d::{DeburrBreak, DeburrEdges, DeburrParams, UnreachableEdges};
use crate::geometry::{cube, Point3, Triangle};
use crate::machining2d::GenError;

use super::avoid::{shank_hits_at, Shank};
use super::deburr_axis::{multiaxis_deburr, AxisDeburrParams, BALL_TURN_DEG};
use super::deburr_pose::DeburrAxisMode;
use super::facet_clip::{clip, Plane};

/// The ball's radius: a D12 ball end mill.
const R: f64 = 6.0;

/// A D12 ball 45 out of a D44 holder.
fn long_reach() -> Shank {
    Shank { flute_len: 18.0, shank_r: 6.0, shank_len: 27.0, holder_r: 22.0, holder_len: 60.0 }
}

/// The same ball in a BT40 holder as `(lo, hi, r)` above the tip: the
/// shank, a D44 collet nut, the D63 flange, and a D140 spindle nose
/// from 80 up - a made-up machine's steel stack.
fn bt40() -> Vec<(f64, f64, f64)> {
    vec![(18.0, 45.0, 6.0), (45.0, 53.0, 22.0), (53.0, 78.0, 31.5), (80.0, 180.0, 70.0)]
}

fn params(width: f64, clearance_z: f64, top_z: f64, shank: Option<Shank>) -> AxisDeburrParams {
    AxisDeburrParams {
        base: DeburrParams {
            width,
            tip_angle_deg: 90.0,
            clearance_z,
            top_z,
            bottom_z: 1.0,
            feed: 400.0,
            plunge_feed: 100.0,
            min_edge_angle_deg: 0.0,
            exclude_holes: false,
            hole_min_diameter: 0.0,
            hole_max_diameter: 0.0,
            unreachable: UnreachableEdges::SkipWithNote,
            sizing: DeburrBreak::default(),
        },
        mode: DeburrAxisMode::Axis5,
        lead_deg: 0.0,
        lag_deg: 0.0,
        max_tilt_deg: 85.0,
        tool_diameter: 2.0 * R,
        shank,
        rotary: Point3::new(1.0, 0.0, 0.0),
        ball: Some(Vec::new()),
    }
}

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn v(a: [f64; 3]) -> Point3 {
    p3(a[0], a[1], a[2])
}

fn add(a: Point3, b: Point3) -> Point3 {
    p3(a.x + b.x, a.y + b.y, a.z + b.z)
}

fn mul(a: Point3, k: f64) -> Point3 {
    p3(a.x * k, a.y * k, a.z * k)
}

fn len(a: Point3) -> f64 {
    a.dot(a).sqrt()
}

fn ang(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]).clamp(-1.0, 1.0);
    d.acos().to_degrees()
}

/// Every posed move as (kind, ball centre, axis).
fn centres(path: &Toolpath) -> Vec<(MoveKind, Point3, [f64; 3])> {
    path.moves.iter().filter_map(|m| Some((m.kind, add(m.to, mul(v(m.axis?), R)), m.axis?))).collect()
}

fn boxes(f: &[Triangle]) -> Vec<[f64; 6]> {
    f.iter()
        .map(|t| {
            [
                t.a.x.min(t.b.x).min(t.c.x),
                t.a.y.min(t.b.y).min(t.c.y),
                t.a.z.min(t.b.z).min(t.c.z),
                t.a.x.max(t.b.x).max(t.c.x),
                t.a.y.max(t.b.y).max(t.c.y),
                t.a.z.max(t.b.z).max(t.c.z),
            ]
        })
        .collect()
}

/// Independent of the generator: sample every posed move every 0.25 mm
/// and every `step_deg` of turn, the tip on its line and the axis
/// turning from the last move's to its own (a simultaneous block), and
/// ask `hit` of each tip and axis.
fn sampled(path: &Toolpath, step_deg: f64, hit: impl Fn(Point3, Point3) -> bool) -> Option<Point3> {
    let mut last: Option<(Point3, Option<[f64; 3]>)> = None;
    for m in &path.moves {
        let Some(a) = m.axis else {
            last = Some((m.to, None));
            continue;
        };
        let (from, a0) = last.map_or((m.to, a), |(p, pa)| (p, pa.unwrap_or(a)));
        let n = ((len(m.to - from) / 0.25).max(ang(a0, a) / step_deg).ceil() as usize).max(1);
        for i in 0..=n {
            let f = i as f64 / n as f64;
            let tip = add(from, mul(m.to - from, f));
            let w = add(mul(v(a0), 1.0 - f), mul(v(a), f));
            if hit(tip, mul(w, 1.0 / len(w))) {
                return Some(tip);
            }
        }
        last = Some((m.to, Some(a)));
    }
    None
}

/// The shared shank test, the verifier's column law, on the shank and
/// the holder.
fn holder_touches(path: &Toolpath, solid: &[Triangle], sh: &Shank) -> Option<Point3> {
    let bx = boxes(solid);
    sampled(path, f64::INFINITY, |tip, at| shank_hits_at(add(tip, mul(at, R)), [at.x, at.y, at.z], R, sh, solid, &bx))
}

/// One band `(lo, hi, r)` above the tip as the finite cylinder it is,
/// sampled every twentieth of a degree as well: a facet cut to the
/// band's length meets it where its shadow across the axis comes within
/// `r`. Exact where the column law cannot look, under an overhang.
fn steel_touches(path: &Toolpath, solid: &[Triangle], (lo, hi, r): (f64, f64, f64)) -> Option<Point3> {
    let cap = [Plane { n: p3(0.0, 0.0, -1.0), d: -lo }, Plane { n: p3(0.0, 0.0, 1.0), d: hi }];
    sampled(path, 0.05, |tip, z| {
        let h = if z.x.abs() < 0.9 { p3(1.0, 0.0, 0.0) } else { p3(0.0, 1.0, 0.0) };
        let x = h - mul(z, h.dot(z));
        let x = mul(x, 1.0 / len(x));
        let y = z.cross(x);
        let local = |q: Point3| {
            let d = q - tip;
            p3(d.dot(x), d.dot(y), d.dot(z))
        };
        solid.iter().any(|t| clip(vec![local(t.a), local(t.b), local(t.c)], &cap).is_none_or(|q| shadow_within(&q, r)))
    })
}

/// Whether a convex polygon's shadow on the XY plane comes within `r`
/// of the origin: an edge passes within `r`, or it holds the origin.
fn shadow_within(poly: &[Point3], r: f64) -> bool {
    let k = poly.len();
    let edges = || (0..k).map(|i| (poly[i], poly[(i + 1) % k]));
    let near = edges().any(|(p, q)| {
        let (dx, dy) = (q.x - p.x, q.y - p.y);
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 0.0 { (-(p.x * dx + p.y * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
        (p.x + t * dx).hypot(p.y + t * dy) <= r
    });
    let turns: Vec<f64> = edges().map(|(p, q)| p.x * q.y - p.y * q.x).collect();
    near || (k >= 3 && (turns.iter().all(|&s| s > 0.0) || turns.iter().all(|&s| s < 0.0)))
}

/// The largest turn between two consecutive moves of one ride: no
/// rapid between them (a piece re-poses on its rapids, at clearance).
fn worst_turn(path: &Toolpath) -> f64 {
    path.moves
        .windows(2)
        .filter(|w| w[0].kind != MoveKind::Rapid && w[1].kind != MoveKind::Rapid)
        .filter_map(|w| Some(ang(w[0].axis?, w[1].axis?)))
        .fold(0.0, f64::max)
}

fn tri(t: &mut Vec<Triangle>, a: Point3, b: Point3, c: Point3, out: Point3) {
    let n = (b - a).cross(c - a);
    t.push(if n.dot(out) >= 0.0 { Triangle::new(a, b, c) } else { Triangle::new(a, c, b) });
}

/// The window's outline in (x, z), counter-clockwise from the middle of
/// its bottom side: X 12 to 42, Z 8 to 28, R4 corners in six chords,
/// with a point at the middle of each straight side (indices 0, 8, 16, 24).
fn window_outline() -> Vec<(f64, f64)> {
    let arc = |cx: f64, cz: f64, a0: f64| -> Vec<(f64, f64)> {
        (0..=6).map(|k| {
            let a = (a0 + 15.0 * f64::from(k)).to_radians();
            (cx + 4.0 * a.cos(), cz + 4.0 * a.sin())
        })
        .collect()
    };
    let mut o = vec![(27.0, 8.0)];
    o.extend(arc(38.0, 12.0, -90.0));
    o.push((42.0, 18.0));
    o.extend(arc(38.0, 24.0, 0.0));
    o.push((27.0, 28.0));
    o.extend(arc(16.0, 24.0, 90.0));
    o.push((12.0, 18.0));
    o.extend(arc(16.0, 12.0, 180.0));
    o
}

/// The made-up window block of #5602: a block 120 x 60 x 36 with the
/// window right through it along Y, and the flange X 0-50, Y -25 to 85,
/// Z 36-46 on top as its own closed box. Not a real part.
fn window_block() -> Vec<Triangle> {
    let hole = window_outline();
    let n = hole.len();
    assert_eq!(n, 32);
    let outer = [(0.0, 0.0), (120.0, 0.0), (120.0, 36.0), (0.0, 36.0)];
    let at = |(x, z): (f64, f64), y: f64| p3(x, y, z);
    let mut t = Vec::new();
    // Each outer corner fans over its quarter of the window: corner 1
    // (bottom right) from the bottom middle to the right middle, and so
    // round; each pair of corners closes on the middle they share.
    let quarter = |k: usize| -> Vec<usize> { (0..=8).map(|i| (8 * k + i) % n).collect() };
    let owner = [1usize, 2, 3, 0];
    for (y, out) in [(0.0, p3(0.0, -1.0, 0.0)), (60.0, p3(0.0, 1.0, 0.0))] {
        for (k, &corner) in owner.iter().enumerate() {
            let q = quarter(k);
            for w in q.windows(2) {
                tri(&mut t, at(outer[corner], y), at(hole[w[0]], y), at(hole[w[1]], y), out);
            }
        }
        for k in 0..4 {
            tri(&mut t, at(outer[k], y), at(outer[(k + 1) % 4], y), at(hole[8 * k], y), out);
        }
    }
    for i in 0..n {
        let (h0, h1) = (hole[i], hole[(i + 1) % n]);
        let inward = p3(27.0 - 0.5 * (h0.0 + h1.0), 0.0, 18.0 - 0.5 * (h0.1 + h1.1));
        tri(&mut t, at(h0, 0.0), at(h1, 0.0), at(h1, 60.0), inward);
        tri(&mut t, at(h0, 0.0), at(h1, 60.0), at(h0, 60.0), inward);
    }
    for k in 0..4 {
        let (o0, o1) = (outer[k], outer[(k + 1) % 4]);
        let out = p3(0.5 * (o0.0 + o1.0) - 60.0, 0.0, 0.5 * (o0.1 + o1.1) - 18.0);
        tri(&mut t, at(o0, 0.0), at(o1, 0.0), at(o1, 60.0), out);
        tri(&mut t, at(o0, 0.0), at(o1, 60.0), at(o0, 60.0), out);
    }
    t.extend(cube(p3(0.0, -25.0, 36.0), p3(50.0, 85.0, 46.0)).facets.iter().copied());
    t
}

/// The plate it stands on: 200 x 160 x 20, centred under the block.
fn plate() -> Vec<Triangle> {
    cube(p3(-40.0, -50.0, -20.0), p3(160.0, 110.0, 0.0)).facets.to_vec()
}

fn mouths() -> Vec<Vec<Point3>> {
    [0.0, 60.0]
        .iter()
        .map(|&y| {
            let mut c: Vec<Point3> = window_outline().into_iter().map(|(x, z)| p3(x, y, z)).collect();
            c.push(c[0]);
            c
        })
        .collect()
}

#[test]
fn the_window_block_mesh_is_closed_and_holds_the_issue_volume() {
    // Divergence theorem over the block alone (the flange is a box on
    // top): 120 x 60 x 36 less the window at six chords a quarter.
    let t = window_block();
    let block = &t[..t.len() - 12];
    let vol: f64 = block.iter().map(|f| f.a.dot(f.b.cross(f.c)) / 6.0).sum();
    let chord_area = 4.0 * 0.5 * 16.0 * 6.0 * 15f64.to_radians().sin();
    let window = 30.0 * 20.0 - 4.0 * 16.0 + chord_area;
    assert!((vol - (259_200.0 - 60.0 * window)).abs() < 1e-6, "volume {vol}");
}

#[test]
fn the_ball_centre_rides_r_off_the_chamfer_plane_of_a_level_edge() {
    // The top front edge of a block (y = 0, z = 15), chord 0.5 on a
    // 90-degree wedge: setback 0.5 / sqrt2 on each face, so the chord's
    // midpoint stands half that in along each, and the centre R further
    // out along the chamfer normal (0, -1, 1)/sqrt2. The natural axis is that normal turned
    // 45 degrees toward +Z: upright.
    let facets = cube(Point3::ZERO, p3(40.0, 40.0, 15.0)).facets.to_vec();
    let front = vec![vec![p3(0.0, 0.0, 15.0), p3(40.0, 0.0, 15.0)]];
    let p = params(0.5, 30.0, 15.0, None);
    let path = multiaxis_deburr(&facets, &p, &DeburrEdges { include: &front, exclude: &[] }).unwrap();
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let m = 0.25 / std::f64::consts::SQRT_2;
    let (cy, cz) = (m - R * h, 15.0 - m + R * h);
    let along: Vec<_> = centres(&path)
        .into_iter()
        .filter(|(k, c, _)| *k == MoveKind::Feed && (c.y - cy).abs() < 1e-6 && (c.z - cz).abs() < 1e-6)
        .collect();
    assert!(along.len() >= 2, "no feed rides the edge's centre line: {:?}", centres(&path));
    let xs = along.iter().map(|(_, c, _)| c.x);
    let (lo, hi) = (xs.clone().fold(f64::INFINITY, f64::min), xs.fold(f64::NEG_INFINITY, f64::max));
    assert!(lo < 2.0 && hi > 38.0, "the ride covers x {lo} to {hi} of 0 to 40");
    for (_, _, a) in &along {
        assert!(ang(*a, [0.0, 0.0, 1.0]) < 1e-6, "natural axis is upright, got {a:?}");
    }
    // The break left is the ball's cove: full depth mid-chord, less by
    // the sag toward each face.
    let profiles: Vec<_> = path.breaks.iter().filter_map(|b| b.volume.as_ref().map(|v| v.profile)).collect();
    assert_eq!(profiles, vec![BreakProfile::ConcaveBall { radius: R }], "declared {:?}", path.breaks);
    // The cove meets each face short of the chamfer's leg, and the op says
    // by how much: R6 on chord 0.5 across 90 degrees reaches 0.980.
    assert!(path.notes.iter().any(|n| n.contains("R6 arc, reaching 0.980 of the chamfer's leg")), "notes {:?}", path.notes);
    assert!(worst_turn(&path) <= BALL_TURN_DEG + 1e-9);
}

#[test]
fn the_axis_leans_clear_of_a_post_and_comes_back() {
    // A thin post 15 to 20 behind the front edge's middle: the upright
    // holder (R22 from 45 up, its axis 4.07 in front of the edge) meets
    // it for x 7 to 33 only, so the axis leans forward there and stands
    // up again past it.
    let mut facets = cube(Point3::ZERO, p3(40.0, 40.0, 15.0)).facets.to_vec();
    facets.extend(cube(p3(18.0, 15.0, 15.0), p3(22.0, 20.0, 80.0)).facets.iter().copied());
    let front = vec![vec![p3(0.0, 0.0, 15.0), p3(40.0, 0.0, 15.0)]];
    let p = params(0.5, 150.0, 15.0, Some(long_reach()));
    let path = multiaxis_deburr(&facets, &p, &DeburrEdges { include: &front, exclude: &[] }).unwrap();
    let feeds: Vec<_> = centres(&path).into_iter().filter(|(k, _, _)| *k == MoveKind::Feed).collect();
    let up = |x0: f64, x1: f64| feeds.iter().filter(|(_, c, _)| c.x > x0 && c.x < x1).all(|(_, _, a)| ang(*a, [0.0, 0.0, 1.0]) < 1e-6);
    assert!(up(2.0, 6.0) && up(34.0, 38.0), "upright away from the post");
    assert!(feeds.iter().any(|(_, c, a)| (c.x - 20.0).abs() < 1.0 && a[1] < -0.01), "leans forward at the post");
    assert_eq!(holder_touches(&path, &facets, &long_reach()), None);
    assert!(worst_turn(&path) <= BALL_TURN_DEG + 1e-9, "turn {}", worst_turn(&path));
}

#[test]
fn a_ball_breaks_both_window_mouths_under_the_flange_clear_of_the_plate() {
    // The plate goes in with the part: the op judges every facet it is
    // given, the hold's included.
    let mut solid = window_block();
    solid.extend(plate());
    let mut p = params(2f64.sqrt(), 120.0, 46.0, None);
    p.ball = Some(bt40());
    // The bottom window goes under the plate: the plate itself is the
    // floor under test, and a leaning spindle nose passes below its top.
    p.base.bottom_z = -100.0;
    let picks = mouths();
    let path = multiaxis_deburr(&solid, &p, &DeburrEdges { include: &picks, exclude: &[] }).unwrap();
    // Both loops are ridden: feed centres stand off each mouth face.
    for (y0, side) in [(0.0, -1.0), (60.0, 1.0)] {
        let n = centres(&path).iter().filter(|(k, c, _)| *k == MoveKind::Feed && (c.y - y0) * side > 1.0).count();
        assert!(n > 36, "the mouth at y = {y0} has {n} feed moves");
    }
    // Each band exactly: the column law cannot look under the flange,
    // and the op is given no shank to read it with.
    for band in bt40() {
        assert_eq!(steel_touches(&path, &solid, band), None, "band {band:?}");
    }
    // 1 x 45 with the D12: the arc reaches 0.947 of each leg.
    assert!(path.notes.iter().any(|n| n.contains("R6 arc, reaching 0.947 of the chamfer's leg")), "notes {:?}", path.notes);
    assert!(worst_turn(&path) <= BALL_TURN_DEG + 1e-9, "turn {}", worst_turn(&path));
}

#[test]
fn a_short_tool_under_the_flange_is_refused_by_name() {
    // A D12 ball 20 out of a D63 holder cannot reach the window under
    // the flange from any admitted lean.
    let short = Shank { flute_len: 12.0, shank_r: 6.0, shank_len: 8.0, holder_r: 31.5, holder_len: 60.0 };
    let mut p = params(2f64.sqrt(), 120.0, 46.0, Some(short));
    p.base.unreachable = UnreachableEdges::Refuse;
    let picks = mouths();
    let mut solid = window_block();
    solid.extend(plate());
    let err = multiaxis_deburr(&solid, &p, &DeburrEdges { include: &picks, exclude: &[] }).unwrap_err();
    assert!(matches!(&err, GenError::Invalid(m) if m.contains("no clear pose")), "{err:?}");
}
