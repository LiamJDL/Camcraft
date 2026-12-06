//! #5730: a stand-in axial dive into solid on a planar ladder is an operation warning, never a note only. In each
//! case of the issue the selected entry does not fit at a level, so the centre-cutting tool dives axially into
//! solid on the floor's room at the plunge feed: `entry_warnings` (the operation's warnings, which Verify returns)
//! names it once as `Warning::StandInDive`, as #3884 does for the stand-ins of a start-side pass. Controls: the
//! same pockets with an entry that fits dive nowhere and warn nothing, and a selected Plunge is the user's own
//! entry, not a stand-in.
//!
//! Provenance: the cases of the issue, read from `machining2d::descent::plan_arm` and `plan_core`; our own
//! fixtures; no vendor material consulted.
//!
//! Gate map: covers camcraft_motion::machining2d (descent_dive, entry_warn), camcraft_motion::verify.

use camcraft_motion::approach::Approach;
use camcraft_motion::cl::Toolpath;
use camcraft_motion::entry::Entry3D;
use camcraft_motion::geo2d::{Loop, Point2, Region};
use camcraft_motion::links::Links;
use camcraft_motion::machining2d::{PocketParams, PocketStrategy, STAND_IN_DIVE_NOTE, entry_warnings, pocket};
use camcraft_motion::verify::Warning;

/// A leg limit that no 3 deg ramp along a cut fits: 0.25 mm legs need more than 64 of them for the 3 mm a level
/// drops (`links::MAX_ZIG_LEGS`).
const SHORT_LEGS: f64 = 0.25;

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    let pts = vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)];
    Region::new(vec![Loop::new(pts).unwrap()]).unwrap()
}

/// A round pocket of radius 15.
fn round() -> Region {
    let pts = (0..256)
        .map(|k| {
            let t = std::f64::consts::TAU * f64::from(k) / 256.0;
            Point2::new(15.0 * t.cos(), 15.0 * t.sin())
        })
        .collect();
    Region::new(vec![Loop::new(pts).unwrap()]).unwrap()
}

/// The cases' pocket: a centre-cutting 10 mm tool, two 3 mm levels from Z0 to Z-6, Zigzag, the entry `entry`, the
/// approach `a`.
fn pp(entry: Entry3D, a: Approach) -> PocketParams {
    PocketParams {
        blend_radius: None,
        links: Links { approach: a, ..Links::PLANAR },
        tool_diameter: 10.0,
        stepover: 5.0,
        stock_to_leave: 0.0,
        clearance_z: 5.0,
        retract_z: None,
        top_z: 0.0,
        bottom_z: -6.0,
        stepdown: 3.0,
        feed: 500.0,
        plunge_feed: 100.0,
        climb: true,
        strategy: PocketStrategy::Zigzag,
        entry,
        helix_radius: 1.0,
        optimal_load: camcraft_motion::load::DEFAULT_OPTIMAL_LOAD,
        blend_turns: false,
    }
}

/// The stand-in dives that the notes name (`descent_dive::substituted_dive`).
fn dives(t: &Toolpath) -> usize {
    t.notes.iter().filter(|n| n.contains("axial dive on the floor instead") || n.contains("dived at the pass start")).count()
}

fn stand_in_dives(t: &Toolpath) -> Vec<Warning> {
    entry_warnings(t, false).into_iter().filter(|w| matches!(w, Warning::StandInDive { .. })).collect()
}

/// The path dives into solid in place of the selected entry, and the operation warns once: advisory, and the
/// warning names the plunge.
fn warns_once(case: &str, t: &Toolpath) {
    assert!(dives(t) > 0, "{case}: the selected entry must not fit here, so a dive stands in: {:?}", t.notes);
    let w = stand_in_dives(t);
    assert_eq!(w.len(), 1, "{case}: one StandInDive: {:?}, notes {:?}", entry_warnings(t, false), t.notes);
    let text = w[0].to_string();
    assert!(text.contains("plunges into solid at the plunge feed"), "{case}: the warning names the plunge: {text}");
    assert!(!w[0].blocks_post(), "{case}: advisory - the motion is legal for a centre-cutting tool");
}

/// The selected entry fits: no dive, no warning, no marker.
fn quiet(case: &str, t: &Toolpath) {
    assert_eq!(dives(t), 0, "{case}: the selected entry fits, so nothing dives: {:?}", t.notes);
    assert!(stand_in_dives(t).is_empty(), "{case}: {:?}", entry_warnings(t, false));
    assert!(!t.notes.iter().any(|n| n == STAND_IN_DIVE_NOTE), "{case}: {:?}", t.notes);
}

#[test]
fn a_helix_with_no_room_and_no_ramp_along_the_first_cut_dives_and_warns() {
    // `plan_core`: no helix fits (a 12 mm pocket has a 2 mm square of centre room; helix radius 4.9) and no 3 deg
    // ramp fits along the first cut (the leg limit), so the centre-cutting tool dives (`Descent::Sub`).
    let r = rect(0.0, 0.0, 12.0, 12.0);
    let mut p = pp(Entry3D::Helix, Approach { ramp_max_len: SHORT_LEGS, ..Approach::DEFAULT });
    p.helix_radius = 4.9;
    warns_once("helix", &pocket(&r, &p).expect("pocket"));
    // Control: with no leg limit the helix stands down to the ramp along the first cut - a named stand-in, but no
    // dive into solid.
    let mut c = pp(Entry3D::Helix, Approach::DEFAULT);
    c.helix_radius = 4.9;
    let t = pocket(&r, &c).expect("pocket");
    assert!(t.notes.iter().any(|n| n.contains("stands down to a ramp")), "{:?}", t.notes);
    quiet("helix control", &t);
}

#[test]
fn a_ramp_with_an_angle_on_a_short_first_cut_dives_and_warns() {
    // `plan_arm`: the entry ramp at the user's 3 deg zig-zags along the first cut within the leg limit. With
    // 0.25 mm legs no ramp fits ("the first cut is too short for the entry ramp's angle and length").
    let r = rect(0.0, 0.0, 40.0, 20.0);
    let a = Approach { ramp_angle: 3.0, ramp_max_len: SHORT_LEGS, ..Approach::DEFAULT };
    warns_once("ramp angle", &pocket(&r, &pp(Entry3D::Ramp, a)).expect("pocket"));
    let c = Approach { ramp_angle: 3.0, ..Approach::DEFAULT };
    quiet("ramp angle control", &pocket(&r, &pp(Entry3D::Ramp, c)).expect("pocket"));
}

#[test]
fn a_level_transition_ramp_on_a_short_first_cut_dives_and_warns() {
    // `plan_arm`'s `Entry3D::Ramp if zig`: the level change that the user set to Ramp zig-zags at the links' 3 deg.
    // With 0.25 mm legs it does not fit ("the first cut is too short to ramp at the angle").
    let r = rect(0.0, 0.0, 40.0, 20.0);
    let mut p = pp(Entry3D::Plunge, Approach { ramp_max_len: SHORT_LEGS, ..Approach::DEFAULT });
    p.links.transition = Some(Entry3D::Ramp);
    warns_once("level transition", &pocket(&r, &p).expect("pocket"));
    // Control: legs with no limit fit, and the selected Plunge is the user's own entry, not a stand-in.
    let mut c = pp(Entry3D::Plunge, Approach::DEFAULT);
    c.links.transition = Some(Entry3D::Ramp);
    quiet("level transition control", &pocket(&r, &c).expect("pocket"));
}

#[test]
fn an_arc_lead_that_does_not_fit_dives_and_warns() {
    // `plan_arm`'s Arc: the vertical-plane arc onto the pass start must lie on the first cut's room, with a radius
    // no smaller than the drop. A 12 mm pocket's first cut is under 2 mm long ("the arc's lead room is blocked").
    warns_once("arc", &pocket(&rect(0.0, 0.0, 12.0, 12.0), &pp(Entry3D::Arc, Approach::DEFAULT)).expect("pocket"));
    // Control: the radius and sweep of `entry_approach`'s arc test fit on the rings of a round pocket.
    let mut c = pp(Entry3D::Arc, Approach { arc_radius: 3.0, arc_sweep: 30.0, ..Approach::DEFAULT });
    c.strategy = PocketStrategy::Waterline;
    quiet("arc control", &pocket(&round(), &c).expect("pocket"));
}
