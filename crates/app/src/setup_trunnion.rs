//! A setup's trunnion mount (#3592): the document side of
//! `camcraft_post::post::trunnion_mount`. An AC trunnion is bolted to the
//! table at a different place from job to job, so the setup states where
//! its `A` pivot stands (`SetupDef::trunnion_pivot`, machine mm) and the
//! point its work offset is set on (`SetupDef::work_datum`).
//!
//! The laws:
//! - **Stated or untouched.** A setup that states neither posts the
//!   stream it always did: no PARAM, the machine file's pivot.
//! - **One resolver.** [`effective`] gives the mount the post stream
//!   carries ([`insert`]); the machine checker (#1969) reads the same
//!   function, so the two never disagree.
//! - **Refused by name:** a stated mount with no machine mounted, on a
//!   machine that is no AC trunnion, or with no finite pivot anywhere.
//! - **The part offset is zero** until a setup can state it (#1970): the
//!   part WCS origin is read on the `C` platter centre, as the post
//!   always read it.
//!
//! Provenance: our own design (the `rotary_stack` shape, #821) over the
//! public XYZAC trunnion chain; no vendor material consulted.

use flecs_ecs::prelude::World;
use serde_json::Value;

use crate::post::cnc::Record;
use crate::post::trunnion_mount;
pub use crate::post::trunnion_mount::{MAX_COORD_MM, Mount, WorkDatum};
use crate::setup;

/// The part WCS origin from the `C` centre, mm: not stated by a setup
/// yet (#1970).
const WCS_OFFSET: [f64; 3] = [0.0; 3];

/// The setup's own stated pivot and work datum (`None`: not stated).
#[must_use]
pub fn stated(world: &World, declared: Option<&str>) -> (Option<[f64; 3]>, Option<WorkDatum>) {
    setup::effective(world, declared)
        .and_then(|name| setup::def_of(world, &name))
        .map_or((None, None), |d| (d.trunnion_pivot, d.work_datum))
}

/// Why a stated pivot or datum is no mount, or `None`.
#[must_use]
pub fn invalid(pivot: Option<[f64; 3]>, datum: Option<WorkDatum>) -> Option<String> {
    if let Some(why) = pivot.and_then(|p| trunnion_mount::invalid("trunnion A pivot", p)) {
        return Some(why);
    }
    match datum {
        Some(WorkDatum::Machine(v)) => trunnion_mount::invalid("stated work datum", v),
        _ => None,
    }
}

/// The mount the setup posts with; `None` when it states none.
///
/// # Errors
/// By name: no machine mounted, a machine that is no AC trunnion, or no
/// finite pivot in the setup or the machine file.
pub fn effective(world: &World, declared: Option<&str>) -> Result<Option<Mount>, String> {
    let (pivot, datum) = stated(world, declared);
    if pivot.is_none() && datum.is_none() {
        return Ok(None);
    }
    let name = setup::effective(world, declared).unwrap_or_default();
    let Some(machine) = crate::machine::of_setup(world, declared).1 else {
        return Err(format!(
            "setup '{name}' states a trunnion pivot or work datum, but no machine is mounted - mount its AC trunnion machine, or clear them"
        ));
    };
    trunnion_mount::mount_of(&machine, pivot, datum.unwrap_or(WorkDatum::CPlatter), WCS_OFFSET)
        .map(Some)
        .map_err(|why| format!("setup '{name}': {why}"))
}

/// The posted zero's shift from the part WCS at A = C = 0, mm.
/// An unstated mount keeps the post's original zero. Compare this resolved
/// shift, rather than datum modes, when setups share one work-offset register.
///
/// # Errors
/// As [`effective`].
pub(crate) fn datum_shift(world: &World, declared: Option<&str>) -> Result<[f64; 3], String> {
    let Some(mount) = effective(world, declared)? else {
        return Ok([0.0; 3]);
    };
    let machine = crate::machine::of_setup(world, declared)
        .1
        .ok_or_else(|| "the trunnion work datum needs a mounted machine".to_owned())?;
    let platter = trunnion_mount::mount_of(
        &machine,
        Some(mount.a_pivot),
        WorkDatum::CPlatter,
        mount.wcs_offset,
    )?;
    Ok(std::array::from_fn(|i| {
        platter.work_datum[i] + mount.wcs_offset[i] - mount.work_datum[i]
    }))
}

/// Write the setup's mount PARAMs ahead of the section in `records`. A
/// setup that states none leaves the stream as it is.
///
/// # Errors
/// As [`effective`].
pub fn insert(world: &World, declared: Option<&str>, records: &mut Vec<Record>) -> Result<(), String> {
    if let Some(mount) = effective(world, declared)? {
        trunnion_mount::insert(records, &mount);
    }
    Ok(())
}

/// A setup's A and B on an A-over-B trunnion (#5436, the machine view):
/// the words the Haas post writes for it - its part turn solved into the
/// A tilt and the B platter when the post option `trunnionSetups` is
/// index, the zero words when it is clamp or the part is not turned.
/// `Ok(None)` when the setup's machine is no A-over-B trunnion as the post
/// reads one (A about X carrying B about Z). B is the word nearest B's
/// zero: the post may carry it 360 from there, which is the same table.
///
/// Provenance: a port of `assets/posts/haas.cps` `trunnion()`, `tWord`
/// and `trunWords`, so the two read the rotaries alike.
///
/// # Errors
/// What the post refuses: a turned setup with neither option, a turn the
/// A tilt and the B platter cannot make, a word past its travel; and a
/// post whose options cannot be read.
pub fn ab_words(world: &World, setup: Option<&str>) -> Result<Option<[f64; 2]>, String> {
    let Some(m) = crate::machine::of_setup(world, setup).1 else { return Ok(None) };
    let Some((a, b)) = ab_axes(&crate::post::machine::script_props(&crate::post::machine::mirror(&m))) else {
        return Ok(None);
    };
    let zero = [a.zero, b.zero];
    let r = crate::posting::part_turn(world, setup).map_or(IDENTITY, |t| [[t[0], t[1], t[2]], [t[3], t[4], t[5]], [t[6], t[7], t[8]]]);
    if (0..3).all(|i| (0..3).all(|j| (r[i][j] - IDENTITY[i][j]).abs() <= 1e-9)) {
        return Ok(Some(zero));
    }
    let post = crate::setup_mount::post_of(world, setup);
    let (_, cps) = crate::posting::script_of(&post)?;
    let opts = crate::posting::program_options_for_script(world, &cps, Some(&post), setup, None)?;
    match opts.get("trunnionSetups").and_then(Value::as_str) {
        Some("index") => solve(r, &a, &b).map(Some),
        Some("clamp") => Ok(Some(zero)),
        _ => Err(format!(
            "setup '{}' turns the part - set the post option trunnionSetups to index (the A B trunnion turns it) or clamp (it is clamped that way, A0 B0)",
            setup::effective(world, setup).unwrap_or_default()
        )),
    }
}

type M3 = [[f64; 3]; 3];
const IDENTITY: M3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// One rotary of the trunnion as the post reads it.
struct Axis {
    k: [f64; 3],
    sign: f64,
    zero: f64,
    travel: Option<[f64; 2]>,
}

/// haas.cps `trunnion()`: A about X carrying B about Z, both turning the part.
fn ab_axes(props: &Value) -> Option<(Axis, Axis)> {
    let rs = props.get("rotaries")?.as_array()?;
    // The post keeps the last rotary of each name.
    let named = |l: &str| rs.iter().rev().find(|r| r.get("name").and_then(Value::as_str).is_some_and(|n| n.eq_ignore_ascii_case(l)));
    let (a, b) = (named("A")?, named("B")?);
    let still = |r: &Value| r.get("turnsPart") == Some(&Value::Bool(false));
    if !b.get("parent").and_then(Value::as_str).is_some_and(|p| p.eq_ignore_ascii_case("A")) || still(a) || still(b) {
        return None;
    }
    let num = |v: Option<&Value>| v.and_then(Value::as_f64).filter(|x| x.is_finite());
    let axis = |r: &Value, along: usize| -> Option<Axis> {
        let d = r.get("direction")?.as_array()?;
        let d = [num(d.first())?, num(d.get(1))?, num(d.get(2))?];
        let n = dot(d, d).sqrt();
        let k = d.map(|x| x / n);
        if n <= 0.0 || k[along].abs() < 0.999 {
            return None;
        }
        let travel = r.get("travel").and_then(Value::as_array).filter(|t| t.len() == 2);
        let travel = travel.and_then(|t| Some([num(t.first())?, num(t.get(1))?])).filter(|t| t[1] > t[0]);
        let sign = if r.get("signConvention").and_then(Value::as_str) == Some("table_rh") { 1.0 } else { -1.0 };
        Some(Axis { k, sign, zero: num(r.get("zeroOffset")).unwrap_or(0.0), travel })
    };
    Some((axis(a, 0)?, axis(b, 2)?))
}

/// haas.cps `trunWords`: the A and B words whose table turn is `r`.
fn solve(r: M3, a: &Axis, b: &Axis) -> Result<[f64; 2], String> {
    let (ka, kb) = (a.k, b.k);
    let v = mv(r, kb); // where the turn takes the platter's axis
    let phi_a = dot(cross(kb, v), ka).atan2(dot(kb, v));
    let u = mv(mm(rot(ka, -phi_a), r), ka); // what is left turns about B
    let phi_b = dot(cross(ka, u), kb).atan2(dot(ka, u));
    let back = mm(rot(ka, phi_a), rot(kb, phi_b));
    let d2: f64 = (0..9).map(|i| (back[i / 3][i % 3] - r[i / 3][i % 3]).powi(2)).sum();
    let miss = (2.0 * (d2 / 8.0).sqrt().min(1.0).asin()).to_degrees();
    if miss.is_nan() || miss > 0.001 {
        return Err(format!("the A tilt and the B platter cannot make this turn - the nearest they come misses it by {} degrees", trim(miss)));
    }
    let past = |l: &str, phi: f64, ax: &Axis| {
        let t = ax.travel.unwrap_or_default();
        format!("it needs {l}{}, past the {l} travel {} to {} degrees", trim(ax.zero + ax.sign * phi.to_degrees()), trim(t[0]), trim(t[1]))
    };
    let aw = word(phi_a.to_degrees(), a).ok_or_else(|| past("A", phi_a, a))?;
    let bw = word(phi_b.to_degrees(), b).ok_or_else(|| past("B", phi_b, b))?;
    Ok([aw, bw])
}

/// haas.cps `tWord` from the zero word: the word for a turn of `deg`,
/// inside the travel, 360s apart the same, the one nearest the zero;
/// upright is exactly the zero word.
fn word(deg: f64, ax: &Axis) -> Option<f64> {
    const EPS: f64 = 1e-6;
    let inside = |c: f64| ax.travel.is_none_or(|t| c >= t[0] - EPS && c <= t[1] + EPS);
    let base = if deg.abs() < 1e-9 { ax.zero } else { ax.zero + ax.sign * deg };
    if base == ax.zero && inside(base) {
        return Some(base);
    }
    (-2..=2).map(|k| base + 360.0 * f64::from(k)).filter(|c| inside(*c)).fold(None, |best, c| match best {
        Some(b) if (c - ax.zero).abs() >= (b - ax.zero).abs() - EPS => Some(b),
        _ => Some(c),
    })
}

fn trim(x: f64) -> String {
    format!("{x:.3}").trim_end_matches('0').trim_end_matches('.').to_owned()
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn mv(m: M3, p: [f64; 3]) -> [f64; 3] {
    m.map(|row| dot(row, p))
}

fn mm(m: M3, n: M3) -> M3 {
    m.map(|row| [0, 1, 2].map(|j| row[0] * n[0][j] + row[1] * n[1][j] + row[2] * n[2][j]))
}

/// The turn right-handed about unit `k` by `phi` radians (Rodrigues).
fn rot(k: [f64; 3], phi: f64) -> M3 {
    let (s, c) = phi.sin_cos();
    let v = 1.0 - c;
    let [x, y, z] = k;
    [
        [x * x * v + c, x * y * v - z * s, x * z * v + y * s],
        [y * x * v + z * s, y * y * v + c, y * z * v - x * s],
        [z * x * v - y * s, z * y * v + x * s, z * z * v + c],
    ]
}
