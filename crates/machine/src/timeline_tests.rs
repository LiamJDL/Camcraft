//! Tests of `timeline.rs`.
//! Provenance: our own; the machine here is invented (a table on X and Y, a head on Z).

use super::*;
use crate::mesh::cuboid;
use crate::nc::{read, Kind, Offsets};
use crate::scene::{Inputs, WorkBody};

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

/// The invented machine's files, in a folder of its own that goes when the test ends.
struct Toy(std::path::PathBuf);

impl Drop for Toy {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

const TOY_URDF: &str = r#"<?xml version="1.0"?>
<robot name="toy_mill">
  <link name="base"><collision><origin xyz="0 0.4 0.3"/><geometry><box size="0.3 0.1 0.6"/></geometry></collision></link>
  <link name="saddle"><collision><origin xyz="0 0 -0.08"/><geometry><box size="0.4 0.3 0.05"/></geometry></collision></link>
  <link name="table"><collision><origin xyz="0 0 -0.025"/><geometry><box size="0.6 0.3 0.05"/></geometry></collision></link>
  <link name="head"><collision><origin xyz="0 0 0.1"/><geometry><box size="0.1 0.1 0.2"/></geometry></collision></link>
  <joint name="y" type="prismatic"><parent link="base"/><child link="saddle"/><axis xyz="0 1 0"/>
    <limit lower="-0.3" upper="0.3" effort="1" velocity="1"/></joint>
  <joint name="x" type="prismatic"><parent link="saddle"/><child link="table"/><axis xyz="1 0 0"/>
    <limit lower="-0.4" upper="0.4" effort="1" velocity="1"/></joint>
  <joint name="z" type="prismatic"><parent link="base"/><child link="head"/><axis xyz="0 0 1"/>
    <limit lower="-0.6" upper="0.2" effort="1" velocity="1"/></joint>
</robot>
"#;

const TOY_MCH: &str = r#"{
  "general": { "model": "Toy mill", "vendor": "Camcraft", "kind": "mill" },
  "kinematics": { "default": {
    "units": { "length": "mm", "angle": "degrees" },
    "parts": [ { "id": "base", "name": "table", "type": "table", "parts": [
      { "id": "x", "name": "X", "type": "linear", "travel": { "min": -400.0, "max": 400.0 }, "parts": [
        { "id": "y", "name": "Y", "type": "linear", "travel": { "min": -300.0, "max": 300.0 }, "parts": [
          { "id": "z", "name": "Z", "type": "linear", "travel": { "min": -600.0, "max": 200.0 }, "parts": [
            { "id": "head", "name": "head", "type": "head",
              "spindle": { "min_speed": 100.0, "max_speed": 12000.0, "body_diameter": 80.0, "body_length": 50.0 } } ] } ] } ] } ] } ],
    "urdf": { "file": "toy.urdf",
      "joints": { "X": { "joint": "x", "sign": -1 }, "Y": { "joint": "y", "sign": -1 }, "Z": "z" },
      "tool_link": "head", "table_link": "table" } } },
  "controller": { "post": "Fanuc", "synced_configuration": { "parts": {
    "X": { "coordinate": 0, "max_normal_speed": 5000.0, "max_rapid_speed": 10000.0 },
    "Y": { "coordinate": 1, "max_normal_speed": 5000.0, "max_rapid_speed": 10000.0 },
    "Z": { "coordinate": 2, "max_normal_speed": 3000.0, "max_rapid_speed": 8000.0 } } } }
}
"#;

#[test]
fn the_tip_in_the_work_frame_lands_on_the_programmed_point_wherever_the_table_is() {
    let toy = Toy(std::env::temp_dir().join(format!("cc-machine-timeline-{}", std::process::id())));
    std::fs::create_dir_all(&toy.0).unwrap();
    std::fs::write(toy.0.join("toy.mch"), TOY_MCH).unwrap();
    std::fs::write(toy.0.join("toy.urdf"), TOY_URDF).unwrap();
    // G59 is where the nose meets the table's own origin; G54 is the set-up's. The stock is stated in a document frame
    // 10 and 20 off the program's.
    let mut offsets = Offsets::new();
    offsets.insert("G54".into(), [100.0, 50.0, -300.0, 0.0, 0.0]);
    offsets.insert("G59".into(), [0.0; 5]);
    let lengths: HashMap<u32, f64> = [(1, 80.0)].into();
    let stock = WorkBody { name: "stock".into(), wcs: "G54".into(), on_platter: true, place: Xf::shift([-10.0, -20.0, 0.0]), tris: cuboid([0.0, 0.0, -20.0], [60.0, 60.0, 0.0]), solids: Vec::new(), role: Role::Stock };
    let inputs = Inputs { offsets: offsets.clone(), trunnion: "G59".into(), lengths: lengths.clone(), work: vec![stock], ..Inputs::default() };
    let scene = Scene::build(&toy.0.join("toy.mch"), inputs).unwrap();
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
