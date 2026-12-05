//! The spindle's steel is every tool's: on a machine whose file states
//! its `tooling.spindle_mount` (a library taper) or the spindle's nose
//! under the gauge line (`spindle.nose_diameter` / `nose_length`), a
//! tool is judged no smaller than that steel, whatever its record
//! states - a bare D44 stand-in cylinder on a BT40 spindle still carries
//! the D63 flange for the 27 mm under its gauge line, and the nose and
//! drive keys under that. A machine that states neither judges exactly
//! as before, stamp included.
//!
//! Fixture law (clean-room): a made-up machine - the shipped `vmc.mch`
//! with a stated mount and a made-up nose (D80 x 10), its housing
//! keys dropped so only the steel under the gauge line stands; the BT40
//! numbers are the holder library's own.
//! Provenance: our own tests.
//!
//! Gate map (M4.4): covers app::tool_body (mount_floor), app::machine
//! (spindle nose keys), post::machine (spindle_nose_d / _len),
//! tools::holder_profile (union_of), tools::holder_library (mount).

use camcraft_app::commands::{AddTool, CreateOperation, GenerateOperation, History, HolderPick, LoadMachine, SetStock, TagFixture};
use camcraft_app::geometry::{Point3, Triangle};
use camcraft_app::machine::validate::validate_text;
use camcraft_app::model;
use camcraft_app::operation::{Height, OpParams, SrcRef};
use camcraft_app::schema::Location;
use camcraft_app::stock::StockShape;
use camcraft_app::tool_body;
use camcraft_app::tools::{catalog, Tool};
use camcraft_app::verify::{FixturePart, Warning};
use camcraft_app::world::new_world;
use flecs_ecs::prelude::World;
use std::hash::Hasher;

/// A 4 mm end mill on a 6 mm shank: flutes 12, shank 40, the catalog's
/// D44 x 35 stand-in holder - its gauge line 87 over the tip.
const TOOL: &str = "EM-0400-2FL";
const CUT_Z: f64 = 19.5;

fn catalog_tool() -> Tool {
    catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).expect("catalog entry")
}

/// `vmc.mch` with `mount` and `nose` (diameter, length) stated, its
/// housing keys dropped; `None` for both is the shipped file's steel.
fn machine_text(mount: Option<&str>, nose: Option<(f64, f64)>) -> String {
    let text = include_str!("../../../assets/machines/vmc.mch");
    let mut v: serde_json::Value = serde_json::from_str(text).expect("vmc.mch");
    let sp = v["kinematics"]["default"]["parts"][0]["parts"][1]["spindle"].as_object_mut().expect("the head's spindle");
    sp.remove("body_diameter");
    sp.remove("body_length");
    if let Some((d, l)) = nose {
        sp.insert("nose_diameter".into(), d.into());
        sp.insert("nose_length".into(), l.into());
    }
    if let Some(m) = mount {
        v["tooling"]["spindle_mount"] = m.into();
    }
    serde_json::to_string_pretty(&v).expect("json")
}

/// A world with the machine loaded and the bare catalog tool added.
fn mounted(tag: &str, mount: Option<&str>, nose: Option<(f64, f64)>) -> (World, History) {
    let world = new_world();
    let mut history = History::default();
    let dir = std::env::temp_dir().join(format!("camcraft_mount_floor_{tag}_{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("dir");
    let path = dir.join("m.mch");
    std::fs::write(&path, machine_text(mount, nose)).expect("write");
    history.execute(&world, LoadMachine::from_file(&world, &path).expect("the made-up machine loads"));
    let _ = std::fs::remove_dir_all(&dir);
    history.execute(&world, AddTool::with_holder(&world, TOOL, catalog_tool(), HolderPick::Bare).expect("added"));
    (world, history)
}

/// The judged tool's one cylinder (diameter) and its profile's radius
/// at `z` mm over the tip (`None`: no profile, the record as stated).
fn judged(world: &World, zs: &[f64]) -> (f64, Option<Vec<f64>>) {
    let e = model::find_by_name(world, TOOL).expect("tool");
    let (t, p) = tool_body::judged(world, &e, catalog_tool()).expect("judged");
    let r = p.map(|p| {
        zs.iter().map(|&z| p.bands().iter().filter(|b| b.above <= z && z < b.above + b.len).map(|b| b.r).fold(0.0, f64::max)).collect()
    });
    (t.holder_d, r)
}

fn digest(world: &World) -> u64 {
    let e = model::find_by_name(world, TOOL).expect("tool");
    let mut h = std::collections::hash_map::DefaultHasher::new();
    tool_body::digest(world, &e, &mut h);
    h.finish()
}

#[test]
fn a_bare_tool_on_a_bt40_spindle_carries_the_flange_and_the_nose() {
    let zs = [55.0, 70.0, 80.0, 86.0];
    // The shipped steel: the record as stated, no profile.
    let (w, _) = mounted("none", None, None);
    assert_eq!(judged(&w, &zs), (44.0, None));
    // BT40: the D63 flange from 27 to 2 under the gauge line (87), the
    // standoff above it; the stated D44 below the flange.
    let (w, _) = mounted("bt40", Some("BT40"), None);
    let (d, r) = judged(&w, &zs);
    assert!((d - 63.0).abs() < 1e-9, "the flange is its widest: {d}");
    let r = r.expect("a profile");
    assert!((r[0] - 22.0).abs() < 1e-9 && (r[1] - 31.5).abs() < 1e-9 && (r[2] - 31.5).abs() < 1e-9, "{r:?}");
    assert!((r[3] - (44.45 + 2.0 * 7.0 / 24.0) / 2.0).abs() < 1e-9, "the standoff over the flange: {r:?}");
    // And the nose: D80 for the 10 mm under the gauge line.
    let (w, _) = mounted("nose", Some("BT40"), Some((80.0, 10.0)));
    let (d, r) = judged(&w, &zs);
    assert!((d - 80.0).abs() < 1e-9, "the nose is its widest: {d}");
    let r = r.expect("a profile");
    assert!((r[1] - 31.5).abs() < 1e-9 && (r[2] - 40.0).abs() < 1e-9 && (r[3] - 40.0).abs() < 1e-9, "{r:?}");
    // A nose with no mount stands by itself.
    let (w, _) = mounted("nose_only", None, Some((80.0, 10.0)));
    let (d, r) = judged(&w, &zs);
    assert!((d - 80.0).abs() < 1e-9, "{d}");
    let r = r.expect("a profile");
    assert!((r[1] - 22.0).abs() < 1e-9 && (r[2] - 40.0).abs() < 1e-9, "{r:?}");
}

#[test]
fn the_stamp_moves_only_with_the_stated_steel() {
    let (none, _) = mounted("d_none", None, None);
    let (bare, _) = {
        let world = new_world();
        let mut history = History::default();
        history.execute(&world, AddTool::with_holder(&world, TOOL, catalog_tool(), HolderPick::Bare).expect("added"));
        (world, history)
    };
    assert_eq!(digest(&none), digest(&bare), "no mount, no nose: the stamp as with no machine");
    let (bt40, _) = mounted("d_bt40", Some("BT40"), None);
    let (nose, _) = mounted("d_nose", Some("BT40"), Some((80.0, 10.0)));
    let (nose2, _) = mounted("d_nose2", Some("BT40"), Some((80.0, 11.0)));
    let all = [digest(&none), digest(&bt40), digest(&nose), digest(&nose2)];
    for i in 0..all.len() {
        for j in i + 1..all.len() {
            assert_ne!(all[i], all[j], "{i} {j}");
        }
    }
}

#[test]
fn the_nose_is_stated_whole_and_positive() {
    let only_d = machine_text(None, Some((80.0, 10.0))).replace("\"nose_length\": 10.0", "\"nose_length\": null");
    assert!(validate_text(&only_d).iter().any(|r| r.key == "spindle.nose_diameter"), "{:?}", validate_text(&only_d));
    let negative = machine_text(None, Some((80.0, -10.0)));
    assert!(validate_text(&negative).iter().any(|r| r.key == "spindle nose_length"), "{:?}", validate_text(&negative));
    assert!(validate_text(&machine_text(Some("BT40"), Some((80.0, 10.0)))).is_empty());
}

/// A face pass with a wall `off` mm beyond the outermost pass, from
/// `lo` to `hi` mm over the cut.
fn holder_hits(world: &World, history: &mut History, off: f64, lo: f64, hi: f64) -> usize {
    history.execute(
        world,
        SetStock::new(world, StockShape::Box { dx: 60.0, dy: 60.0, dz: 20.0 }, Location::default()).expect("stock"),
    );
    let params = OpParams::Face {
        holes: Default::default(),
        tilt: None,
        blend_turns: false,
        blend_radius: None,
        stepover: 3.0,
        clearance_z: Height::fixed(25.0),
        cut_z: Height::fixed(CUT_Z),
        top_z: None,
        stepdown: None,
        feed: 1200.0,
        plunge_feed: 300.0,
        climb: true,
        picks: Default::default(),
    };
    history.execute(world, CreateOperation::new(world, "Face1", TOOL, SrcRef::Stock, params).expect("face op"));
    history.execute(world, GenerateOperation::new(world, "Face1").expect("generate"));
    let op = model::find_by_name(world, "Face1").expect("Face1");
    let cache = model::toolpath_of(world, &op).expect("generated");
    let xmax = cache.path.moves.iter().flat_map(|m| [m.from.x, m.to.x]).fold(f64::NEG_INFINITY, f64::max);
    let (y0, y1) =
        cache.path.moves.iter().flat_map(|m| [m.from.y, m.to.y]).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), y| (a.min(y), b.max(y)));
    let (x, za, zb) = (xmax + off, CUT_Z + lo, CUT_Z + hi);
    let (a, b, c, d) = (Point3::new(x, y0, za), Point3::new(x, y1, za), Point3::new(x, y1, zb), Point3::new(x, y0, zb));
    let e = model::spawn(world, "Wall1");
    model::set_facets(world, &e, vec![Triangle::new(a, b, c), Triangle::new(a, c, d)].into());
    model::set_rev(world, &e, 1);
    history.execute(world, TagFixture::new(world, "Wall1", None).expect("tagged"));
    history.execute(world, GenerateOperation::new(world, "Face1").expect("regenerate"));
    let cache = model::toolpath_of(world, &op).expect("generated");
    cache.warnings.iter().filter(|w| matches!(w, Warning::FixtureHit { fixture_part: FixturePart::Holder, .. })).count()
}

/// The wall the bare D44 cylinder misses: 27 off the axis, 62-72 over
/// the tip, inside the BT40 flange's band (60-85); and one 36 off, 78-86
/// over the tip, beyond the flange but inside the D80 nose (77-87).
#[test]
fn the_flange_and_the_nose_strike_walls_the_stated_cylinder_misses() {
    let (w, mut h) = mounted("v_none", None, None);
    assert_eq!(holder_hits(&w, &mut h, 27.0, 62.0, 72.0), 0, "the stated cylinder misses the flange's wall");
    let (w, mut h) = mounted("v_bt40", Some("BT40"), None);
    assert!(holder_hits(&w, &mut h, 27.0, 62.0, 72.0) > 0, "the BT40 flange strikes it");
    let (w, mut h) = mounted("v_bt40b", Some("BT40"), None);
    assert_eq!(holder_hits(&w, &mut h, 36.0, 78.0, 86.0), 0, "the flange misses the nose's wall");
    let (w, mut h) = mounted("v_nose", Some("BT40"), Some((80.0, 10.0)));
    assert!(holder_hits(&w, &mut h, 36.0, 78.0, 86.0) > 0, "the nose strikes it");
}
