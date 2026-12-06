//! Tests of `scene.rs`: which pieces of a job file's tools cut and which hold.
//! Provenance: our own; the tools and lengths here are made up.

use super::*;

/// The tools of a job file holding `stack`, read through `Inputs::from_job`.
fn read(stack: Value) -> Result<Inputs, String> {
    let j = serde_json::json!({ "G57": { "X": 0.0, "Y": 0.0, "Z": 0.0 }, "tool_offsets": { "3": 80.0, "24": 90.0, "7": 70.0 }, "tool_stack": stack });
    static N: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
    let k = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let p = std::env::temp_dir().join(format!("camcraft-machine-roles-{}-{k}.json", std::process::id()));
    std::fs::write(&p, j.to_string()).expect("the job file is written");
    let r = Inputs::from_job(&p, &[]);
    std::fs::remove_file(&p).expect("the job file is removed");
    r
}

fn roles(i: &Inputs, t: u32) -> Vec<Role> {
    i.tools.iter().find(|s| s.number == t).expect("the tool").pieces.iter().map(|p| p.role).collect()
}

#[test]
fn a_piece_cuts_by_where_it_stands_not_by_its_name() {
    let i = read(serde_json::json!({
        "24": [
            { "name": "D12 flat 50 out of the nut", "d_mm": 12.0, "z_mm": [0.0, 50.0] },
            { "name": "ER32 nut D50", "d_mm": 50.0, "z_mm": [50.0, 70.0] },
            { "name": "BT40 between the neck and the gauge line, taken as D63", "d_mm": 63.0, "z_mm": [70.0, null] }
        ],
        "3": [
            { "name": "ball", "ball_d_mm": 12.0 },
            { "name": "ball mill D12", "d_mm": 12.0, "z_mm": [6.0, 45.0] },
            { "name": "holder D44", "d_mm": 44.0, "z_mm": [45.0, null] }
        ]
    }))
    .expect("the job file reads");
    assert_eq!(roles(&i, 24), [Role::Cutter, Role::Holder, Role::Holder], "the flute named for its nut cuts; the flange holds");
    assert_eq!(roles(&i, 3), [Role::Cutter, Role::Cutter, Role::Holder], "the flute that starts inside the ball cuts");
    assert!(i.notes.iter().any(|n| n == "job: T24: D12 flat 50 out of the nut cuts; ER32 nut D50 holds; BT40 between the neck and the gauge line, taken as D63 holds"), "{:?}", i.notes);
}

#[test]
fn a_stated_role_wins_and_an_unknown_one_is_refused() {
    let i = read(serde_json::json!({ "7": [
        { "name": "drill", "d_mm": 8.0, "z_mm": [0.0, 40.0] },
        { "name": "long flute above the first", "d_mm": 8.0, "z_mm": [40.0, 60.0], "role": "cutter" },
        { "name": "shank", "d_mm": 8.0, "z_mm": [0.0, 70.0], "role": "holder" }
    ] }))
    .expect("the job file reads");
    assert_eq!(roles(&i, 7), [Role::Cutter, Role::Cutter, Role::Holder]);
    let e = read(serde_json::json!({ "7": [{ "name": "drill", "d_mm": 8.0, "z_mm": [0.0, 40.0], "role": "flute" }] })).err().expect("refused");
    assert!(e.contains("T7 piece 0 (drill)") && e.contains("\"flute\""), "{e}");
}
