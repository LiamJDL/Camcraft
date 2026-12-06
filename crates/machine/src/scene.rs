//! The scene: the machine file's URDF model, and on it a set-up's tools, fixture hardware and part, stock and fixture
//! models (from a job file and the command line, or from a CAM project), each body with the machine part it rides on.
//! Provenance: our own; the job file is a plain JSON record of the set-up (work offsets with A B, the trunnion's
//! offset, each tool's stack of pieces and its length, and the fixture boxes).

use std::collections::HashMap;
use std::path::Path;

use camcraft_sim::machine_model::urdf::{read_urdf, UrdfJointType, UrdfOrigin, UrdfShape};
use camcraft_simview::check::urdf::UrdfModel;
use serde_json::Value;

use crate::mesh::{cuboid, cylinder, sphere, Bvh, Tri, Xf};
use crate::nc::{Ax, Offsets};
use crate::solid::Solid;

/// Which side of the machine a body is on: only a body of one side meeting a body of the other is a finding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// The base, column and slides: not judged.
    Frame,
    /// Fixed in the machine frame: judged against the work side.
    Enclosure,
    /// Moves with the table: table, trunnion, platter, fixtures, part, stock.
    Work,
    /// Moves with the spindle: head, spindle, tool.
    Spindle,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    Machine,
    Fixture,
    Part,
    Stock,
    Cutter,
    Holder,
}

pub struct Body {
    pub name: String,
    pub side: Side,
    pub role: Role,
    /// The machine part the body rides on.
    pub link: usize,
    /// The body's own frame into the part's frame.
    pub local: Xf,
    pub bvh: Bvh,
    /// A tool body: shown and judged only while this tool is in the spindle.
    pub tool: Option<u32>,
    /// Convex solids in the body's own frame, all of it when given: a pair whose bodies both have them is judged on
    /// them, signed (how far one is in the other, for a hit); a pair with one, on its solids against the other's
    /// triangles; a pair with none, on the triangles.
    pub solids: Vec<Solid>,
    /// What the report groups it under: its machine part, or "tool".
    pub group: String,
    /// A zone the machine file marks as not measured: meeting it warns and never fails.
    pub assumed: bool,
    /// The tool changer's: judged only while the tool changes.
    pub change: bool,
}

/// The tool change as the machine runs it (side-mount arm): Z to the park and X Y to it, then the arm pulls the tool
/// down out of the spindle, swings it round to the pocket across its shaft and brings the new one back the same way.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ToolChange {
    /// Machine X Y Z of the change.
    pub park: [f64; 3],
    /// The arm's shaft from the spindle axis, X Y, mm.
    pub shaft: [f64; 2],
    /// How far the arm pulls the tools down before it turns, mm.
    pub drop: f64,
    /// Seconds the change takes.
    pub secs: f64,
}

pub struct Scene {
    /// The machine file's model name.
    pub title: String,
    pub machine: UrdfModel,
    pub bodies: Vec<Body>,
    pub offsets: Offsets,
    /// Tool lengths by H number (nose method).
    pub lengths: HashMap<u32, f64>,
    /// Each tool's cutting radius at its tip, and whether it is a ball.
    pub cutters: HashMap<u32, (f64, bool)>,
    pub notes: Vec<String>,
    /// The trunnion's work offset: its A B are where the part sits level.
    pub trunnion: String,
    /// Each machine part's rigid group: parts joined by fixed joints never move against each other.
    pub rigid: Vec<usize>,
    /// Each machine part's quiet sets, one bit each: the machine's own bodies (and the tools on them) in a common set
    /// are not judged against each other (`machine_checks.quiet` in the machine file).
    pub quiet: Vec<u64>,
    /// Each rotary axis (3 = A, 4 = B): the part its joint turns, and which parts turn with it.
    pub turns: Vec<(usize, usize, Vec<bool>)>,
    pub change: Option<ToolChange>,
}

/// A URDF origin (metres; roll pitch yaw about the fixed X Y Z) as a transform in mm.
fn origin_xf(o: &UrdfOrigin) -> Xf {
    let [r, p, y] = o.rpy;
    let ((sr, cr), (sp, cp), (sy, cy)) = (r.sin_cos(), p.sin_cos(), y.sin_cos());
    // Rz(y) Ry(p) Rx(r), by rows.
    Xf {
        r: [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]],
        t: o.xyz.map(|v| v * 1000.0),
    }
}

/// A URDF box, cylinder or sphere as a convex solid in its link's frame, mm; `None` for a mesh.
fn solid_of(shape: &UrdfShape, o: &UrdfOrigin) -> Option<Solid> {
    let x = origin_xf(o);
    let col = |k: usize| [x.r[0][k], x.r[1][k], x.r[2][k]];
    Some(match shape {
        UrdfShape::Box { size } => Solid::Box { c: x.t, axes: [col(0), col(1), col(2)], e: size.map(|s| s * 500.0) },
        UrdfShape::Cylinder { radius, length } => Solid::Cyl { c: x.t, u: col(2), r: radius * 1000.0, hh: length * 500.0 },
        UrdfShape::Sphere { radius } => Solid::Ball { c: x.t, r: radius * 1000.0 },
        UrdfShape::Mesh { .. } => return None,
    })
}

/// A model to place: an STL in the coordinates of a work offset, shifted, with its role.
pub struct ModelSpec {
    pub path: String,
    pub wcs: String,
    pub shift: [f64; 3],
    pub role: Role,
}

impl ModelSpec {
    /// `path@WCS[+dx,dy,dz][:part|stock|fixture]`.
    pub fn parse(s: &str) -> Result<ModelSpec, String> {
        let (path, rest) = s.rsplit_once('@').ok_or_else(|| format!("--model {s}: want path@WCS[+dx,dy,dz][:part|stock|fixture]"))?;
        let (place, role) = rest.split_once(':').unwrap_or((rest, "part"));
        let role = match role {
            "part" => Role::Part,
            "stock" => Role::Stock,
            "fixture" => Role::Fixture,
            r => return Err(format!("--model {s}: role {r} is not part, stock or fixture")),
        };
        let (wcs, shift) = match place.split_once('+') {
            Some((w, d)) => {
                let v: Vec<f64> = d.split(',').map(|x| x.trim().parse::<f64>()).collect::<Result<_, _>>().map_err(|_| format!("--model {s}: bad shift"))?;
                if v.len() != 3 {
                    return Err(format!("--model {s}: the shift is three numbers"));
                }
                (w, [v[0], v[1], v[2]])
            }
            None => (place, [0.0; 3]),
        };
        Ok(ModelSpec { path: path.to_owned(), wcs: wcs_key(wcs), shift, role })
    }
}

/// "G154 P5", "g154p5", "G114" -> "G154P5"; "G57" stays.
#[must_use]
pub fn wcs_key(s: &str) -> String {
    let t: String = s.chars().filter(|c| !c.is_whitespace()).collect::<String>().to_uppercase();
    if let Some(n) = t.strip_prefix('G').and_then(|n| n.parse::<u32>().ok()).filter(|n| (110..=129).contains(n)) {
        return format!("G154P{}", n - 109);
    }
    t
}

fn tris_of(t: &[camcraft_sim::geometry::Triangle]) -> Vec<Tri> {
    t.iter().map(|t| [[t.a.x, t.a.y, t.a.z], [t.b.x, t.b.y, t.b.z], [t.c.x, t.c.y, t.c.z]]).collect()
}

fn num(v: &Value) -> Option<f64> {
    v.as_f64().or_else(|| v.as_str().and_then(|s| s.trim().parse().ok()))
}

/// One piece of a tool in the tool's own frame: the tip at Z0, up the spindle axis.
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    /// A ball of this diameter sitting on the tip.
    Ball { d: f64 },
    /// A cylinder of this diameter from `z0` to `z1` over the tip.
    Cyl { d: f64, z0: f64, z1: f64 },
}

/// A piece of a tool: one that cuts, or one that holds it (shank, holder, arbor, collet, nut). In a job file a piece's
/// `role` says which ("cutter" or "holder"); without one, a piece that starts under the top of the tool's first piece
/// is part of its cutting end and anything wholly above that holds. A name decides nothing: "50.5 out of the nut" is a
/// flute.
#[derive(Clone, Debug, PartialEq)]
pub struct Piece {
    pub name: String,
    pub role: Role,
    pub shape: Shape,
}

/// A tool: how far it stands out of the spindle nose, and its pieces.
#[derive(Clone, Debug, PartialEq)]
pub struct ToolSpec {
    pub number: u32,
    pub length: f64,
    pub pieces: Vec<Piece>,
}

/// A body of the work side stated in a work offset's frame: fixture hardware, a fixture, the part or the stock.
pub struct WorkBody {
    pub name: String,
    /// The work offset it is stated in.
    pub wcs: String,
    /// It turns with the platter (else it stands on the machine table).
    pub on_platter: bool,
    /// Its points into the work offset's frame.
    pub place: Xf,
    pub tris: Vec<Tri>,
    /// Convex solids for it, when it has them (in its own frame).
    pub solids: Vec<Solid>,
    pub role: Role,
}

/// What a set-up puts on the machine: its work offsets, its tools and the bodies of its work side.
#[derive(Default)]
pub struct Inputs {
    pub offsets: Offsets,
    /// The trunnion's work offset: its A B are where the part sits level.
    pub trunnion: String,
    /// Tool lengths by H number (nose method).
    pub lengths: HashMap<u32, f64>,
    pub tools: Vec<ToolSpec>,
    pub work: Vec<WorkBody>,
    /// What the source of these says about them.
    pub notes: Vec<String>,
}

/// A job file's JSON.
pub fn read_job(job: &Path) -> Result<Value, String> {
    let jtext = std::fs::read_to_string(job).map_err(|e| format!("{}: {e}", job.display()))?;
    serde_json::from_str(&jtext).map_err(|e| format!("{}: {e}", job.display()))
}

/// A job file's fixture hardware as work bodies, each in its own work offset's frame: its `boxes[]` as cuboids and a
/// head of `head_d_mm` at each of `at[]`, from `seat_work_z_mm` up `head_k_mm`. What cannot be drawn is named in
/// `notes` and left out.
pub fn hardware_of(j: &Value, offsets: &Offsets, trunnion: &str, notes: &mut Vec<String>) -> Vec<WorkBody> {
    let mut work = Vec::new();
    for f in j.get("fixture_hardware").and_then(Value::as_array).into_iter().flatten() {
        let name = f.get("name").and_then(Value::as_str).unwrap_or("fixture").to_owned();
        let w = f.get("wcs").and_then(Value::as_str).map_or_else(|| trunnion.to_owned(), wcs_key);
        if !offsets.contains_key(&w) {
            notes.push(format!("job: fixture {name}: {w} is not in the job file: left out"));
            continue;
        }
        if f.get("present").and_then(Value::as_bool) == Some(false) {
            notes.push(format!("job: fixture {name} is marked not fitted: not checked"));
            continue;
        }
        if let Some(u) = f.get("use").and_then(Value::as_str) {
            notes.push(format!("job: fixture {name} names library hardware {u}: give its head_d_mm and head_k_mm in the job file; left out"));
            continue;
        }
        let (Some(z0), Some(k)) = (f.get("seat_work_z_mm").and_then(num), f.get("head_k_mm").and_then(num)) else {
            notes.push(format!("job: fixture {name}: no seat or height: left out"));
            continue;
        };
        let on_platter = f.get("on_platter").and_then(Value::as_bool).unwrap_or(true);
        let (mut tris, mut solids) = (Vec::new(), Vec::new());
        for b in f.get("boxes").and_then(Value::as_array).into_iter().flatten() {
            let r = |a: &str| b.get(a).and_then(Value::as_array).and_then(|v| Some((num(v.first()?)?, num(v.get(1)?)?)));
            if let (Some(x), Some(y)) = (r("x"), r("y")) {
                tris.extend(cuboid([x.0, y.0, z0], [x.1, y.1, z0 + k]));
                solids.push(Solid::cuboid([x.0, y.0, z0], [x.1, y.1, z0 + k]));
            }
        }
        // Bolt heads and clamp knobs: a cylinder of head_d_mm standing at each of at[].
        let heads: Vec<(f64, f64)> = f.get("at").and_then(Value::as_array).into_iter().flatten().filter_map(|a| Some((num(a.get(0)?)?, num(a.get(1)?)?))).collect();
        match f.get("head_d_mm").and_then(num) {
            Some(d) => {
                for (x, y) in heads {
                    let mut c = cylinder(d / 2.0, z0, z0 + k, 32);
                    c.iter_mut().flatten().for_each(|v| (v[0], v[1]) = (v[0] + x, v[1] + y));
                    tris.extend(c);
                    solids.push(Solid::Cyl { c: [x, y, z0 + k / 2.0], u: [0.0, 0.0, 1.0], r: d / 2.0, hh: k / 2.0 });
                }
            }
            None if !heads.is_empty() => notes.push(format!("job: fixture {name}: at[] with no head_d_mm: its heads left out")),
            None => {}
        }
        if solids.is_empty() {
            notes.push(format!("job: fixture {name}: neither boxes[] nor at[]: nothing to check"));
            continue;
        }
        work.push(WorkBody { name, wcs: w, on_platter, place: Xf::ID, tris, solids, role: Role::Fixture });
    }
    work
}

impl Inputs {
    /// What a job file says the control holds: the work offsets (their A B too), the trunnion's offset and the tool
    /// lengths. No tools and no bodies.
    pub fn control_of(j: &Value) -> Result<Inputs, String> {
        let mut notes = Vec::new();
        let mut offsets = Offsets::new();
        for (k, v) in j.as_object().ok_or("the job file is not an object")? {
            let key = wcs_key(k);
            let is_wcs = key.strip_prefix('G').is_some_and(|n| n.parse::<u32>().is_ok_and(|n| (54..=59).contains(&n)) || n.starts_with("154P"));
            if !is_wcs || !v.is_object() {
                continue;
            }
            let g = |a: &str| v.get(a).and_then(num);
            let (Some(x), Some(y), Some(z)) = (g("X"), g("Y"), g("Z")) else {
                notes.push(format!("job: {k} has no X Y Z: left out"));
                continue;
            };
            offsets.insert(key, [x, y, z, g("A").unwrap_or(0.0), g("B").unwrap_or(0.0)]);
        }
        let trunnion = j.pointer("/trunnion/wcs").and_then(Value::as_str).map_or_else(|| "G57".to_owned(), wcs_key);
        if !offsets.contains_key(&trunnion) {
            return Err(format!("job: the trunnion's work offset {trunnion} is not in the job file"));
        }
        let mut lengths = HashMap::new();
        if let Some(o) = j.get("tool_offsets").and_then(Value::as_object) {
            for (k, v) in o {
                if let (Ok(t), Some(l)) = (k.parse::<u32>(), num(v)) {
                    lengths.insert(t, l);
                }
            }
        }
        if j.get("tool_offsets_provisional").and_then(Value::as_bool) == Some(true) {
            notes.push("job: the tool lengths are PROVISIONAL (not measured): every Z, and every clearance under the head, moves with them".into());
        }
        Ok(Inputs { offsets, trunnion, lengths, notes, ..Inputs::default() })
    }

    /// A job file's work offsets, tool stacks and fixture hardware, and the models given on the command line.
    pub fn from_job(job: &Path, models: &[ModelSpec]) -> Result<Inputs, String> {
        let j = read_job(job)?;
        let Inputs { offsets, trunnion, lengths, mut notes, .. } = Inputs::control_of(&j)?;
        let mut tools = Vec::new();
        if let Some(stacks) = j.get("tool_stack").and_then(Value::as_object) {
            for (k, segs) in stacks {
                let Ok(t) = k.parse::<u32>() else { continue };
                let length = lengths.get(&t).copied().unwrap_or_else(|| {
                    notes.push(format!("job: T{t} has no length: drawn 200 long"));
                    200.0
                });
                let mut pieces = Vec::new();
                let mut first_top: Option<f64> = None;
                for (i, s) in segs.as_array().into_iter().flatten().enumerate() {
                    let name = s.get("name").and_then(Value::as_str).unwrap_or("").to_owned();
                    let shape = if let Some(d) = s.get("ball_d_mm").and_then(num) {
                        Shape::Ball { d }
                    } else if let Some(d) = s.get("d_mm").and_then(num) {
                        let z = s.get("z_mm").and_then(Value::as_array);
                        let z0 = z.and_then(|z| z.first()).and_then(num).unwrap_or(0.0);
                        let z1 = z.and_then(|z| z.get(1)).and_then(num).unwrap_or(length);
                        if z1 <= z0 {
                            continue;
                        }
                        Shape::Cyl { d, z0, z1 }
                    } else {
                        notes.push(format!("job: T{t} piece {i} ({name}) has no size: left out"));
                        continue;
                    };
                    let (z0, top) = match shape {
                        Shape::Ball { d } => (0.0, d),
                        Shape::Cyl { z0, z1, .. } => (z0, z1),
                    };
                    let first = *first_top.get_or_insert(top);
                    let role = match s.get("role").and_then(Value::as_str) {
                        Some("cutter") => Role::Cutter,
                        Some("holder") => Role::Holder,
                        Some(r) => return Err(format!("{}: T{t} piece {i} ({name}): role {r:?} is neither \"cutter\" nor \"holder\"", job.display())),
                        None if z0 < first - 1e-9 => Role::Cutter,
                        None => Role::Holder,
                    };
                    pieces.push(Piece { name, role, shape });
                }
                let said: Vec<String> = pieces.iter().map(|p| format!("{} {}", p.name, if p.role == Role::Cutter { "cuts" } else { "holds" })).collect();
                notes.push(format!("job: T{t}: {}", said.join("; ")));
                tools.push(ToolSpec { number: t, length, pieces });
            }
        }

        let mut work = hardware_of(&j, &offsets, &trunnion, &mut notes);

        for m in models {
            if !offsets.contains_key(&m.wcs) {
                return Err(format!("--model {}: {} is not in the job file", m.path, m.wcs));
            }
            let mesh = camcraft_geometry::mesh_read::stl::parse_file(Path::new(&m.path)).map_err(|e| format!("--model {}: {e:?}", m.path))?;
            let name = Path::new(&m.path).file_stem().map_or_else(|| m.path.clone(), |s| s.to_string_lossy().into_owned());
            work.push(WorkBody { name, wcs: m.wcs.clone(), on_platter: true, place: Xf::shift(m.shift), tris: tris_of(&mesh.facets), solids: Vec::new(), role: m.role });
        }
        Ok(Inputs { offsets, trunnion, lengths, tools, work, notes })
    }
}

impl Scene {
    /// Each machine part's frame for these machine axis values.
    pub fn frames(&self, p: &Ax) -> Result<Vec<Xf>, String> {
        let names = ["X", "Y", "Z", "A", "B"];
        let vals: Vec<(&str, f64)> = self.machine.letters.iter().map(|l| (l.as_str(), names.iter().position(|n| n == l).map_or(0.0, |k| p[k]))).collect();
        Ok(self.machine.model.part_frames(&vals)?.into_iter().map(|(r, t)| Xf { r, t }).collect())
    }

    /// A body's frame into the machine frame.
    #[must_use]
    pub fn place(&self, frames: &[Xf], b: &Body) -> Xf {
        frames[b.link].after(&b.local)
    }

    /// The machine file's model, with a set-up's tools and work-side bodies placed on it.
    pub fn build(mch: &Path, inputs: Inputs) -> Result<Scene, String> {
        let mtext = std::fs::read_to_string(mch).map_err(|e| format!("{}: {e}", mch.display()))?;
        let tree = camcraft_post::machine::parse_mch_tree(&mtext).map_err(|e| format!("{}: {e}", mch.display()))?;
        let machine = camcraft_simview::check::urdf::load(&mch.to_string_lossy(), &tree)?
            .ok_or_else(|| format!("{}: the machine file states no urdf block", mch.display()))?;
        // A machine file may state each axis's travel wide on purpose (plus and minus the full travel, so it holds for
        // any work offset); the URDF's span is the real one. That is not news to the person watching.
        let mut notes: Vec<String> = machine.model.notes.iter().filter(|n| !n.contains("disagrees with the machine-file travel span")).cloned().collect();
        let title = serde_json::from_str::<Value>(&mtext).ok().and_then(|v| v["general"]["model"].as_str().map(str::to_owned)).unwrap_or_else(|| mch.display().to_string());
        let ids: Vec<String> = machine.model.part_ids().map(str::to_owned).collect();
        let link = |name: &str| ids.iter().position(|i| i == name);
        let head = machine.model.tool_part().ok_or("the machine file's urdf block states no tool_link")?;
        let platter = machine.model.table_part().ok_or("the machine file's urdf block states no table_link")?;
        let table = link("table").unwrap_or(platter);
        let base_dir = mch.parent().unwrap_or_else(|| Path::new("."));
        let doc = std::fs::read_to_string(base_dir.join(&machine.file)).map_err(|e| format!("{}: {e}", machine.file)).and_then(|t| read_urdf(&t))?;
        let mval: Value = serde_json::from_str(&mtext).unwrap_or(Value::Null);
        let checks = &mval["machine_checks"];
        let names = |v: &Value| -> Vec<String> { v.as_array().into_iter().flatten().filter_map(|n| n.as_str().map(str::to_owned)).collect() };
        let under = |mut p: usize, top: usize| loop {
            if p == top {
                break true;
            }
            match machine.model.part_parent(p) {
                Some(q) => p = q,
                None => break false,
            }
        };

        // Parts joined by a fixed joint never move against each other: one rigid group.
        let mut rigid: Vec<usize> = (0..ids.len()).collect();
        fn root(r: &mut [usize], mut i: usize) -> usize {
            while r[i] != i {
                r[i] = r[r[i]];
                i = r[i];
            }
            i
        }
        for j in doc.joints.iter().filter(|j| j.kind == UrdfJointType::Fixed) {
            if let (Some(p), Some(c)) = (link(&j.parent), link(&j.child)) {
                let (p, c) = (root(&mut rigid, p), root(&mut rigid, c));
                rigid[c] = p;
            }
        }
        for i in 0..rigid.len() {
            rigid[i] = root(&mut rigid, i);
        }
        let mut quiet = vec![0u64; ids.len()];
        for (k, set) in checks["quiet"].as_array().into_iter().flatten().enumerate().take(64) {
            for n in names(set) {
                match link(&n) {
                    Some(p) => quiet[p] |= 1 << k,
                    None => notes.push(format!("machine_checks: quiet names {n}, which is no part of the URDF model")),
                }
            }
        }
        let flagged = |key: &str| -> Vec<usize> { names(&checks[key]).iter().filter_map(|n| link(n)).collect() };
        let (assumed_parts, change_parts) = (flagged("warn_only"), flagged("change_only"));
        // Each rotary axis: the part its joint turns, and every part that turns with it.
        let joint_of = |letter: &str| -> Option<String> { mval["kinematics"].as_object()?.values().find_map(|k| k["urdf"]["joints"][letter]["joint"].as_str().map(str::to_owned)) };
        let mut turns = Vec::new();
        for (k, letter) in [(3, "A"), (4, "B")] {
            let child = joint_of(letter).and_then(|jn| doc.joints.iter().find(|j| j.name == jn).cloned()).and_then(|j| link(&j.child));
            if let Some(child) = child {
                turns.push((k, child, (0..ids.len()).map(|p| under(p, child)).collect::<Vec<bool>>()));
            }
        }
        let tc = &checks["tool_change"];
        let nums = |v: &Value| -> Vec<f64> { v.as_array().into_iter().flatten().filter_map(num).collect() };
        let change = match (nums(&tc["park_mm"]).as_slice(), nums(&tc["shaft_mm"]).as_slice(), num(&tc["drop_mm"])) {
            (&[x, y, z], &[sx, sy], Some(drop)) => Some(ToolChange { park: [x, y, z], shaft: [sx, sy], drop, secs: num(&tc["secs"]).unwrap_or(4.0) }),
            _ => None,
        };

        let heads = camcraft_simview::check::urdf::head_side(&machine.model);
        let mut seen = vec![0usize; ids.len()];
        let mut bodies = Vec::new();
        for b in &machine.model.bodies {
            let id = b.part_id.as_str();
            let side = if id == "enclosure" {
                Side::Enclosure
            } else if heads.as_ref().is_some_and(|h| h[b.part]) {
                Side::Spindle
            } else if under(b.part, table) {
                Side::Work
            } else {
                Side::Frame
            };
            // The loader makes a link's bodies from its collision shapes in order (its visual ones when it has none).
            let k = seen[b.part];
            seen[b.part] += 1;
            let geo = doc.links.iter().find(|l| l.name == id).and_then(|l| if l.collisions.is_empty() { l.visuals.get(k) } else { l.collisions.get(k) });
            let name = geo.and_then(|g| g.name.clone()).unwrap_or_else(|| if k == 0 { id.to_owned() } else { format!("{id} #{}", k + 1) });
            let solids = geo.and_then(|g| solid_of(&g.shape, &g.origin)).into_iter().collect();
            let (assumed, change) = (assumed_parts.contains(&b.part), change_parts.contains(&b.part));
            bodies.push(Body { name, side, role: Role::Machine, link: b.part, local: Xf::ID, bvh: Bvh::new(tris_of(&b.triangles)), tool: None, solids, group: id.to_owned(), assumed, change });
        }

        let Inputs { offsets, trunnion: tw, lengths, tools, work, notes: given } = inputs;
        notes.extend(given);
        let pivot = *offsets.get(&tw).ok_or_else(|| format!("the trunnion's work offset {tw} is not given"))?;

        // A work offset's frame into the platter's: points stated in it while A and B are at its own values.
        let probe = |w: &Ax| -> Result<Xf, String> {
            let names = ["X", "Y", "Z", "A", "B"];
            let pose = [pivot[0], pivot[1], pivot[2], w[3], w[4]];
            let vals: Vec<(&str, f64)> = machine.letters.iter().map(|l| (l.as_str(), names.iter().position(|n| n == l).map_or(0.0, |k| pose[k]))).collect();
            let f: Vec<Xf> = machine.model.part_frames(&vals)?.into_iter().map(|(r, t)| Xf { r, t }).collect();
            let table_to_platter = f[table].inv().after(&f[platter]);
            Ok(table_to_platter.inv().after(&Xf::shift([w[0] - pivot[0], w[1] - pivot[1], w[2] - pivot[2]])))
        };

        let mut cutters: HashMap<u32, (f64, bool)> = HashMap::new();
        for t in &tools {
            let local = Xf::shift([0.0, 0.0, -t.length]);
            for p in &t.pieces {
                let (tris, solid) = match p.shape {
                    Shape::Ball { d } => {
                        if p.role == Role::Cutter {
                            cutters.insert(t.number, (d / 2.0, true));
                        }
                        (sphere([0.0, 0.0, d / 2.0], d / 2.0), Solid::Ball { c: [0.0, 0.0, d / 2.0], r: d / 2.0 })
                    }
                    Shape::Cyl { d, z0, z1 } => {
                        // The piece at the tip cuts (a ball, when the tool has one, wins).
                        if p.role == Role::Cutter && z0 <= 1e-9 && !cutters.get(&t.number).is_some_and(|c| c.1) {
                            cutters.insert(t.number, (d / 2.0, false));
                        }
                        (cylinder(d / 2.0, z0, z1, 48), Solid::upright(d / 2.0, z0, z1))
                    }
                };
                let name = format!("T{} {}", t.number, p.name);
                bodies.push(Body { name, side: Side::Spindle, role: p.role, link: head, local, bvh: Bvh::new(tris), tool: Some(t.number), solids: vec![solid], group: "tool".into(), assumed: false, change: false });
            }
        }

        for w in work {
            let wo = offsets.get(&w.wcs).ok_or_else(|| format!("{}: its work offset {} is not given", w.name, w.wcs))?;
            let (lnk, base) = if w.on_platter { (platter, probe(wo)?) } else { (table, Xf::shift([wo[0] - pivot[0], wo[1] - pivot[1], wo[2] - pivot[2]])) };
            let group = match w.role {
                Role::Stock => "stock",
                Role::Fixture => "fixture",
                _ => "part",
            };
            bodies.push(Body { name: w.name, side: Side::Work, role: w.role, link: lnk, local: base.after(&w.place), bvh: Bvh::new(w.tris), tool: None, solids: w.solids, group: group.into(), assumed: false, change: false });
        }
        Ok(Scene { title, machine, bodies, offsets, lengths, cutters, notes, trunnion: tw, rigid, quiet, turns, change })
    }

    /// The scene of a job file and the models given on the command line.
    pub fn load(mch: &Path, job: &Path, models: &[ModelSpec]) -> Result<Scene, String> {
        Scene::build(mch, Inputs::from_job(job, models)?)
    }
}

#[cfg(test)]
#[path = "scene_tests.rs"]
mod tests;
