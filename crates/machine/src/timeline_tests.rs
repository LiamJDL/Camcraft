//! Tests of `timeline.rs`.
//! Provenance: our own; the machine here is invented (a table on X and Y, a head on Z).

use super::*;
use crate::mesh::cuboid;
use crate::nc::{read, Kind, Offsets};
use crate::scene::{Inputs, WorkBody};
use crate::toy::Toy;

fn seg(secs: f64) -> Seg {
    Seg { a: [0.0; 5], b: [0.0; 5], kind: Kind::Feed, line: 1, tool: 1, h: 1, secs, trip: None }
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

#[test]
fn a_moment_falls_in_its_piece_and_a_piece_of_no_time_is_passed() {
    let segs = [seg(2.0), seg(0.0), seg(3.0)];
    let (start, total) = starts(&segs);
    assert_eq!((start, total), (vec![0.0, 2.0, 2.0], 5.0));
    let (start, _) = starts(&segs);
    assert_eq!(at_frac(&start, &segs, 1.0), (0, 0.5));
    assert_eq!(at_frac(&start, &segs, 2.0), (2, 0.0));
    assert_eq!(at_frac(&start, &segs, 9.0), (2, 1.0));
    assert_eq!(at_frac(&start, &segs, -1.0), (0, 0.0));
}

#[test]
fn a_line_ends_at_its_last_piece_and_a_run_at_one_point_at_its_last_line() {
    let segs: Vec<Seg> = [(1, 1.0), (1, 1.0), (2, 1.0), (3, 2.0), (4, 1.0), (4, 3.0)].map(|(line, secs)| Seg { line, ..seg(secs) }).into();
    let (start, _) = starts(&segs);
    let pos = |line: usize| match line {
        1 => Some([1.0, 0.0, 0.0]),
        3 | 4 => Some([2.0, 0.0, 0.0]),
        _ => None,
    };
    assert_eq!(line_ends(&segs, &start, pos), vec![([1.0, 0.0, 0.0], 2.0), ([2.0, 0.0, 0.0], 9.0)]);
}

#[test]
fn their_clock_anchors_where_the_tips_meet_and_what_the_post_adds_plays_between() {
    // Ours: the program. A retract, a tool change only the post has and the way back sit between o2 and o6.
    let ours = [
        ([0.0, 0.0, 50.0], 1.0),
        ([0.0, 0.0, 0.0], 2.0),
        ([10.0, 0.0, 0.0], 4.0),
        ([10.0, 0.0, 50.0], 5.0),
        ([99.0, 99.0, 99.0], 9.0),
        ([10.0, 0.0, 50.0], 10.0),
        ([20.0, 0.0, 0.0], 12.0),
    ];
    // Theirs: the toolpaths. One end 0.005 off o2 across two cells, one end nowhere in ours, and the retract point
    // twice: the first takes o3, the second o5.
    let theirs = [
        ([0.0, 0.0, 0.0], 1.0),
        ([9.996, 0.0, -0.003], 3.0),
        ([10.0, 0.0, 50.0], 3.2),
        ([55.0, 55.0, 55.0], 3.5),
        ([10.0, 0.0, 50.0], 4.5),
        ([20.0, 0.0, 0.02], 4.8),
        ([20.0, 0.0, 0.0], 5.0),
    ];
    let s = Clocks::of(&theirs, &ours, 0.01);
    assert_eq!(s.anchored, 5);
    assert!(near(s.ours(0.5), 1.0));
    assert!(near(s.ours(3.0), 4.0));
    assert!(near(s.ours(4.5), 10.0), "the second retract point takes the second visit: {}", s.ours(4.5));
    assert!(near(s.ours(3.85), 7.5), "the tool change plays inside the link: {}", s.ours(3.85));
    assert!(near(s.ours(7.0), 12.0) && near(s.ours(-1.0), 0.0));
    assert!(near(s.theirs(7.5), 3.85) && near(s.theirs(12.0), 5.0));

    // Nothing in common: their whole time stretched over ours.
    let s = Clocks::of(&[([5.0; 3], 1.0), ([6.0; 3], 2.0)], &[([0.0; 3], 3.0), ([1.0; 3], 8.0)], 0.01);
    assert_eq!(s.anchored, 0);
    assert!(near(s.ours(1.0), 4.0) && near(s.theirs(4.0), 1.0));
}

/// A run of theirs at one point is one piece. A CAM view's playback goes to where a path starts, and the path's own first
/// move goes there again; the program writes that point once. Left as two pieces, the second looked ahead for the point's
/// next visit (a second level that starts where the first did) and took it: the first level then played on the second
/// level's lines, and the second on whatever follows the operation.
#[test]
fn a_run_of_theirs_at_one_point_is_one_piece() {
    let s = [0.0, 0.0, 50.0];
    let theirs = [
        (s, 1.0),                 // the way to where the path starts
        (s, 1.0),                 // the path's own first move, to the same point
        ([0.0, 0.0, -1.0], 2.0),  // down
        ([10.0, 0.0, -1.0], 3.0), // the first level's cut
        ([10.0, 0.0, 50.0], 4.0), // up
        (s, 5.0),                 // back to the start
        ([0.0, 0.0, -2.0], 6.0),  // down
        ([10.0, 0.0, -2.0], 7.0), // the second level's cut
        ([10.0, 0.0, 50.0], 8.0), // up
    ];
    // Ours: the same moves, the start written once, each taking twice as long.
    let ours = [
        (s, 2.0),
        ([0.0, 0.0, -1.0], 4.0),
        ([10.0, 0.0, -1.0], 6.0),
        ([10.0, 0.0, 50.0], 8.0),
        (s, 10.0),
        ([0.0, 0.0, -2.0], 12.0),
        ([10.0, 0.0, -2.0], 14.0),
        ([10.0, 0.0, 50.0], 16.0),
    ];
    let c = Clocks::of(&theirs, &ours, 0.01);
    assert_eq!(c.anchored, 8, "every point of the program is met, once");
    assert!(near(c.ours(2.5), 5.0), "half way along the first level's cut, on both clocks: {}", c.ours(2.5));
    assert!(near(c.ours(6.5), 13.0), "half way along the second level's cut: {}", c.ours(6.5));
    assert!(near(c.theirs(5.0), 2.5) && near(c.theirs(13.0), 6.5));
}

/// A piece the program does not have must not take its point's later visit. A post writes the way to where a path starts
/// itself, so that point is no line of the program's; when the path comes back to it (a second pass that starts where the
/// first did), the playback's first piece took that later line, and the whole first pass lost its own lines.
#[test]
fn a_piece_the_program_lacks_does_not_take_a_later_visit() {
    let s = [0.0, 0.0, 50.0];
    let theirs = [
        (s, 1.0),                 // to where the path starts: the program has no line for it
        ([0.0, 0.0, -1.0], 2.0),  // down
        ([10.0, 0.0, -1.0], 3.0), // the first pass
        ([10.0, 0.0, 50.0], 4.0), // up
        (s, 5.0),                 // back to the start
        ([0.0, 5.0, 50.0], 6.0),  // over to the second pass
    ];
    let ours = [
        ([0.0, 0.0, -1.0], 4.0),
        ([10.0, 0.0, -1.0], 6.0),
        ([10.0, 0.0, 50.0], 8.0),
        (s, 10.0),
        ([0.0, 5.0, 50.0], 12.0),
    ];
    let c = Clocks::of(&theirs, &ours, 0.01);
    assert_eq!(c.anchored, 5, "every line of the program is met");
    assert!(near(c.ours(2.5), 5.0), "half way along the first pass, on both clocks: {}", c.ours(2.5));
    assert!(near(c.ours(5.0), 10.0) && near(c.ours(6.0), 12.0));

    // A jump over lines of ours that nothing of theirs meets stands: a tool change the post wrote between two moves.
    let theirs = [([0.0, 0.0, 0.0], 1.0), ([5.0, 0.0, 0.0], 2.0), ([9.0, 0.0, 0.0], 3.0)];
    let ours = [([0.0, 0.0, 0.0], 1.0), ([0.0, 0.0, 99.0], 4.0), ([0.0, 7.0, 99.0], 6.0), ([5.0, 0.0, 0.0], 8.0), ([9.0, 0.0, 0.0], 9.0)];
    let c = Clocks::of(&theirs, &ours, 0.01);
    assert_eq!(c.anchored, 3);
    assert!(near(c.ours(2.0), 8.0) && near(c.ours(1.5), 4.5), "{} {}", c.ours(2.0), c.ours(1.5));
}

/// A link the other clock runs in no time (a CAM view's playback goes from one setup to the next in an instant): its
/// pieces all end at one of their moments. On the program's clock that moment is where the link STARTS, the end of the
/// cut before it; an instant later the link is over. Read as the link's end, the machine stood at the next setup's
/// approach while the playback still showed the cut's last point.
#[test]
fn a_link_the_other_clock_runs_in_no_time_starts_at_its_first_anchor() {
    // Theirs: a cut to (10, 0, 0) by 1.0, a lift, a way over and a way down in no time, then a cut on to (30, 0, 0).
    let theirs =
        [([10.0, 0.0, 0.0], 1.0), ([10.0, 0.0, 50.0], 1.0), ([20.0, 0.0, 50.0], 1.0), ([20.0, 0.0, 0.0], 1.0), ([30.0, 0.0, 0.0], 2.0)];
    // Ours: the same points, the link taking 8 (a tool change and an index inside it).
    let ours =
        [([10.0, 0.0, 0.0], 1.0), ([10.0, 0.0, 50.0], 2.0), ([20.0, 0.0, 50.0], 8.0), ([20.0, 0.0, 0.0], 9.0), ([30.0, 0.0, 0.0], 10.0)];
    let s = Clocks::of(&theirs, &ours, 0.01);
    assert_eq!(s.anchored, 5);
    assert!(near(s.ours(1.0), 1.0), "at the cut's end the program stands at the cut's end, not at the link's: {}", s.ours(1.0));
    assert!(near(s.ours(0.5), 0.5) && near(s.ours(1.5), 9.5), "{} {}", s.ours(0.5), s.ours(1.5));
    assert!(near(s.theirs(5.0), 1.0) && near(s.theirs(9.0), 1.0), "the whole link is their one moment");
}

#[test]
fn the_tip_in_the_work_frame_lands_on_the_programmed_point_wherever_the_table_is() {
    let toy = Toy::new("timeline").unwrap();
    // G59 is where the nose meets the table's own origin; G54 is the set-up's. The stock is stated in a document frame
    // 10 and 20 off the program's.
    let mut offsets = Offsets::new();
    offsets.insert("G54".into(), [100.0, 50.0, -300.0, 0.0, 0.0]);
    offsets.insert("G59".into(), [0.0; 5]);
    let lengths: HashMap<u32, f64> = [(1, 80.0)].into();
    let stock = WorkBody { name: "stock".into(), wcs: "G54".into(), on_platter: true, place: Xf::shift([-10.0, -20.0, 0.0]), tris: cuboid([0.0, 0.0, -20.0], [60.0, 60.0, 0.0]), solids: Vec::new(), role: Role::Stock };
    let inputs = Inputs { offsets: offsets.clone(), trunnion: "G59".into(), lengths: lengths.clone(), work: vec![stock], ..Inputs::default() };
    let scene = Scene::build(&toy.mch(), inputs).unwrap();
    let prog = "%\nO1\nG21 G17 G90 G94 G54\nT1 M6\nG43 H1\nG0 X0. Y0.\nG0 Z20.\nG1 Z-5. F300.\nG1 X40. Y10.\nG1 Y30.\nM30\n";
    let r = read(prog, &offsets, &lengths, [0.0; 5]);
    let world = |line: usize| {
        let g = r.segs.iter().rev().find(|g| g.line == line).unwrap();
        let (p, axis) = tip(&scene, g, 1.0, &g.b).unwrap();
        assert!(norm(sub(axis, [0.0, 0.0, 1.0])) < 1e-9, "line {line}: axis {axis:?}");
        work_frame(&scene, &scene.frames(&g.b).unwrap()).unwrap().inv().apply(p)
    };
    for (line, want) in [(7, [10.0, 20.0, 20.0]), (9, [50.0, 30.0, -5.0]), (10, [50.0, 50.0, -5.0])] {
        let got = world(line);
        assert!(norm(sub(got, want)) < 1e-9, "line {line}: {got:?} against {want:?}");
    }
}

/// A rigid motion split into a turn about a line and a slide along it puts every point where the motion does: a
/// quarter turn about a line off the origin, a half turn that slides, hardly any turn, and a pure slide.
#[test]
fn a_rigid_motion_is_a_turn_about_a_line_and_a_slide_along_it() {
    let turn_about = |c: V, u: V, a: f64, p: V| -> V {
        let w = sub(p, c);
        let (s, k) = a.sin_cos();
        add(c, add(add(mul(w, k), mul(cross(u, w), s)), mul(u, dot(u, w) * (1.0 - k))))
    };
    let unit = |v: V| mul(v, 1.0 / norm(v));
    let cases = [
        (unit([1.0, 0.0, 0.0]), std::f64::consts::FRAC_PI_2, [0.0, 3.0, -4.0], 0.0),
        (unit([0.3, -0.5, 0.8]), std::f64::consts::PI, [12.0, -7.0, 5.0], 2.5),
        (unit([-0.2, 0.9, 0.1]), 0.001, [100.0, 50.0, -20.0], -0.3),
        (unit([0.0, 0.0, 1.0]), 2.9, [-60.0, 9.0, 0.0], 0.0),
    ];
    for (u, a, c, d) in cases {
        let f = |p: V| add(turn_about(c, u, a, p), mul(u, d));
        let o = f([0.0; 3]);
        let col = |e: V| sub(f(e), o);
        let (cx, cy, cz) = (col([1.0, 0.0, 0.0]), col([0.0, 1.0, 0.0]), col([0.0, 0.0, 1.0]));
        let x = Xf { r: [[cx[0], cy[0], cz[0]], [cx[1], cy[1], cz[1]], [cx[2], cy[2], cz[2]]], t: o };
        let (turn, slide) = screw(&x);
        let (c2, u2, a2) = turn.expect("it turns");
        for p in [[1.0, 2.0, 3.0], [-40.0, 7.0, 15.0], [0.0; 3]] {
            let got = add(turn_about(c2, u2, a2, p), slide);
            assert!(norm(sub(got, x.apply(p))) < 1e-9, "{u:?} {a}: {got:?} against {:?}", x.apply(p));
        }
        assert!((a2 - a).abs() < 1e-9 && (norm(slide) - d.abs()).abs() < 1e-9, "{a2} {slide:?}");
    }
    let (turn, slide) = screw(&Xf::shift([1.0, -2.0, 3.0]));
    assert!(turn.is_none() && slide == [1.0, -2.0, 3.0]);
}
