//! A strap clamp in one call (#5436): the strap, the stud, the washer and
//! the nut as four extruded profile fixtures in one undo step, the stud
//! drawn full height so every check and the machine view see the steel
//! standing above the strap.
//! Provenance: plain strap-clamp practice; the default sizes are generic,
//! not any maker's.

use serde_json::{Map, Value, json};

use super::setup_tools::{cmd_err, obj, opt_nums, setup_or_active};
use super::tools::{Tool, req_str};
use crate::commands::InsertProfileFixture;
use crate::fixture_profile::{ExtrudeAxis, FixtureProfile, ProfilePoint};
use crate::geometry::{IDENTITY_Q, Point3};
use crate::model;
use crate::schema::Location;
use crate::script::Env;

pub(super) const TOOLS: &[Tool] = &[Tool {
    name: "add_strap_clamp",
    description: "Add a strap clamp in one undo step, as four fixtures: '<name> strap' from its nose on the part back past the stud by the heel, '<name> stud' drawn full height from base_z to stud_top_z, and '<name> washer' and '<name> nut' on the strap over the stud, the nut drawn round through its corners so it holds at any turn. The default sizes (stud 16, strap 25 wide and 16 thick, heel 30, washer 2 x the stud across and 0.2 x it + 0.5 thick, nut as tall as the stud is across and 1.7 x it across flats, stud top 10 over the nut) are generic, not any maker's, and never smaller than a plain ISO 4032 nut on an ISO 7089 washer, M5 to M30; a flange nut is taller: give your clamp's own. Refused by name: the nose on the stud, a stud base not under the nose, a size not over 0, a stud top under the nut's top, or a name already in use.",
    schema: s_strap_clamp,
    run: add_strap_clamp,
}];

fn s_strap_clamp() -> Value {
    let xy = |d: &str| json!({ "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2, "description": d });
    let n = |d: &str| json!({ "type": "number", "description": d });
    obj(
        json!({
            "setup": { "type": "string", "description": "Setup the clamp belongs to (default: the active one)." },
            "name": { "type": "string", "description": "Clamp name: its fixtures are '<name> strap', '<name> stud' and '<name> nut'." },
            "stud": xy("Stud centre [x, y]."),
            "base_z": n("Z the stud stands from: the top of the plate or table it screws into."),
            "nose": xy("Where the strap's nose bears on the part [x, y]."),
            "nose_z": n("Z of the face the nose bears on: the strap's underside."),
            "stud_d": n("Stud diameter (default 16)."),
            "strap_width": n("Strap width (default 25)."),
            "strap_thickness": n("Strap thickness (default 16)."),
            "heel": n("How far the strap runs on past the stud, away from the nose (default 30)."),
            "washer_d": n("Washer diameter (default 2 x stud_d)."),
            "washer_t": n("Washer thickness (default 0.2 x stud_d + 0.5)."),
            "nut_h": n("Nut height (default stud_d); the nut is 1.7 x stud_d across flats, drawn round through its corners."),
            "stud_top_z": n("Z of the stud's top (default 10 over the nut's top)."),
        }),
        &["name", "stud", "base_z", "nose", "nose_z"],
    )
}

/// A number under `key`, `default` when absent.
fn num(a: &Map<String, Value>, key: &str, default: Option<f64>) -> Result<f64, String> {
    match a.get(key) {
        None | Some(Value::Null) => default.ok_or_else(|| format!("\"{key}\" is required")),
        Some(v) => v.as_f64().filter(|x| x.is_finite()).ok_or_else(|| format!("\"{key}\" must be a number, got {v}")),
    }
}

/// A size under `key`: over 0, `default` when absent.
fn size(a: &Map<String, Value>, key: &str, default: f64) -> Result<f64, String> {
    let v = num(a, key, Some(default))?;
    if v > 0.0 { Ok(v) } else { Err(format!("\"{key}\" must be a size over 0, got {v}")) }
}

fn xy(a: &Map<String, Value>, key: &str) -> Result<[f64; 2], String> {
    opt_nums::<2>(a, key)?.ok_or_else(|| format!("\"{key}\" is required, as [x, y]"))
}

/// `n` corners `r` from (`cx`, `cy`), anticlockwise from +X.
fn polygon(cx: f64, cy: f64, r: f64, n: usize) -> Vec<ProfilePoint> {
    (0..n)
        .map(|k| {
            let t = std::f64::consts::TAU * k as f64 / n as f64;
            ProfilePoint::line(cx + r * t.cos(), cy + r * t.sin())
        })
        .collect()
}

fn add_strap_clamp(env: &mut Env, a: &Map<String, Value>) -> Result<Value, String> {
    let name = req_str(a, "name")?.trim();
    if name.is_empty() {
        return Err("\"name\" cannot be blank".into());
    }
    let setup = setup_or_active(env, a)?;
    let ([sx, sy], [nx, ny]) = (xy(a, "stud")?, xy(a, "nose")?);
    let (base_z, nose_z) = (num(a, "base_z", None)?, num(a, "nose_z", None)?);
    let stud_d = size(a, "stud_d", 16.0)?;
    let width = size(a, "strap_width", 25.0)?;
    let thick = size(a, "strap_thickness", 16.0)?;
    let heel = size(a, "heel", 30.0)?;
    let washer_d = size(a, "washer_d", 2.0 * stud_d)?;
    let washer_t = size(a, "washer_t", 0.2 * stud_d + 0.5)?;
    let nut_h = size(a, "nut_h", stud_d)?;
    let nut_top = nose_z + thick + washer_t + nut_h;
    let top = num(a, "stud_top_z", Some(nut_top + 10.0))?;
    let len = (sx - nx).hypot(sy - ny);
    if len < 1e-9 {
        return Err("the nose is on the stud: the strap needs a length between them".into());
    }
    if base_z >= nose_z {
        return Err(format!("the stud's base must be under the nose: base_z {base_z} is not under nose_z {nose_z}"));
    }
    if top < nut_top {
        return Err(format!("stud_top_z {top} is under the nut's top {nut_top}: the stud stands through the nut"));
    }
    let names = ["strap", "stud", "washer", "nut"].map(|p| format!("{name} {p}"));
    if let Some(n) = names.iter().find(|n| model::find_by_name(&env.world, n).is_some()) {
        return Err(format!("'{n}' already exists: give the clamp another name"));
    }
    // Along the strap from the nose to the stud, and across it (its left).
    let (dx, dy) = ((sx - nx) / len, (sy - ny) / len);
    let (wx, wy) = (-dy * width * 0.5, dx * width * 0.5);
    let (tx, ty) = (sx + dx * heel, sy + dy * heel);
    let strap = vec![
        ProfilePoint::line(nx + wx, ny + wy),
        ProfilePoint::line(nx - wx, ny - wy),
        ProfilePoint::line(tx - wx, ty - wy),
        ProfilePoint::line(tx + wx, ty + wy),
    ];
    // Each 32-gon circumscribes its circle, the nut's through the corners
    // of its hexagon at any turn: never inside the real steel.
    let round = |d: f64| polygon(sx, sy, d * 0.5 / (std::f64::consts::PI / 32.0).cos(), 32);
    let (stud, washer, nut) = (round(stud_d), round(washer_d), round(1.7 * stud_d / (std::f64::consts::PI / 6.0).cos()));
    let fixture = |name: &str, points: Vec<ProfilePoint>, z0: f64, depth: f64| {
        let profile = FixtureProfile::Extruded { points, axis: ExtrudeAxis::Z, depth };
        let at = Location { pos: Point3::new(0.0, 0.0, z0), rot: IDENTITY_Q };
        InsertProfileFixture::new(&env.world, name, profile, setup.as_deref(), at).map_err(cmd_err)
    };
    // All four are built (and so checked) before any runs.
    let cmds = [
        fixture(&names[0], strap, nose_z, thick)?,
        fixture(&names[1], stud, base_z, top - base_z)?,
        fixture(&names[2], washer, nose_z + thick, washer_t)?,
        fixture(&names[3], nut, nose_z + thick + washer_t, nut_h)?,
    ];
    env.history.begin_group(format!("Strap clamp: {name}"));
    for cmd in cmds {
        env.history.execute(&env.world, cmd);
    }
    env.history.commit_group();
    Ok(json!({ "fixtures": names, "setup": setup }))
}
