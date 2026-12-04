//! The scene: the machine file's URDF model, and on it the tools of the job file, its fixture hardware, and the part
//! and stock models given on the command line, each body with the machine part it rides on.
//! Provenance: our own; the job file is a plain JSON record of the set-up (work offsets with A B, the trunnion's
//! offset, each tool's stack of pieces and its length, and the fixture boxes).

use std::collections::HashMap;
use std::path::Path;

use camcraft_simview::check::urdf::UrdfModel;
use serde_json::Value;

use crate::mesh::{cuboid, cylinder, sphere, Bvh, Tri, Xf};
use crate::nc::{Ax, Offsets};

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

    pub fn load(mch: &Path, job: &Path, models: &[ModelSpec]) -> Result<Scene, String> {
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
        let mut bodies = Vec::new();
        for b in &machine.model.bodies {
            let id = b.part_id.as_str();
            let side = match id {
                "enclosure" => Side::Enclosure,
                "table" | "tr_body" | "cradle" | "platter" => Side::Work,
                "head" | "spindle" => Side::Spindle,
                _ if b.part == platter || b.part == table => Side::Work,
                _ if b.part == head => Side::Spindle,
                _ => Side::Frame,
            };
            bodies.push(Body { name: id.to_owned(), side, role: Role::Machine, link: b.part, local: Xf::ID, bvh: Bvh::new(tris_of(&b.triangles)), tool: None });
        }

        let jtext = std::fs::read_to_string(job).map_err(|e| format!("{}: {e}", job.display()))?;
        let j: Value = serde_json::from_str(&jtext).map_err(|e| format!("{}: {e}", job.display()))?;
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
        let tw = j.pointer("/trunnion/wcs").and_then(Value::as_str).map_or_else(|| "G57".to_owned(), wcs_key);
        let pivot = *offsets.get(&tw).ok_or_else(|| format!("job: the trunnion's work offset {tw} is not in the job file"))?;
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
        if let Some(stacks) = j.get("tool_stack").and_then(Value::as_object) {
            for (k, segs) in stacks {
                let Ok(t) = k.parse::<u32>() else { continue };
                let len = lengths.get(&t).copied().unwrap_or_else(|| {
                    notes.push(format!("job: T{t} has no length: drawn 200 long"));
                    200.0
                });
                let local = Xf::shift([0.0, 0.0, -len]);
                for (i, s) in segs.as_array().into_iter().flatten().enumerate() {
                    let name = s.get("name").and_then(Value::as_str).unwrap_or("");
                    let low = name.to_lowercase();
                    let holder = ["holder", "arbor", "flange", "collet", "shank", "nut"].iter().any(|w| low.contains(w));
                    let role = if holder { Role::Holder } else { Role::Cutter };
                    let tris = if let Some(d) = s.get("ball_d_mm").and_then(num) {
                        if role == Role::Cutter {
                            cutters.insert(t, (d / 2.0, true));
                        }
                        sphere([0.0, 0.0, d / 2.0], d / 2.0)
                    } else if let Some(d) = s.get("d_mm").and_then(num) {
                        let z = s.get("z_mm").and_then(Value::as_array);
                        let z0 = z.and_then(|z| z.first()).and_then(num).unwrap_or(0.0);
                        let z1 = z.and_then(|z| z.get(1)).and_then(num).unwrap_or(len);
                        if z1 <= z0 {
                            continue;
                        }
                        // The piece at the tip cuts (a ball, when the tool has one, wins).
                        if role == Role::Cutter && z0 <= 1e-9 && !cutters.get(&t).is_some_and(|c| c.1) {
                            cutters.insert(t, (d / 2.0, false));
                        }
                        cylinder(d / 2.0, z0, z1, 48)
                    } else {
                        notes.push(format!("job: T{t} piece {i} ({name}) has no size: left out"));
                        continue;
                    };
                    bodies.push(Body { name: format!("T{t} {name}"), side: Side::Spindle, role, link: head, local, bvh: Bvh::new(tris), tool: Some(t) });
                }
            }
        }

        for f in j.get("fixture_hardware").and_then(Value::as_array).into_iter().flatten() {
            let name = f.get("name").and_then(Value::as_str).unwrap_or("fixture").to_owned();
            let w = f.get("wcs").and_then(Value::as_str).map_or_else(|| tw.clone(), wcs_key);
            let Some(wo) = offsets.get(&w) else {
                notes.push(format!("job: fixture {name}: {w} is not in the job file: left out"));
                continue;
            };
            let (Some(z0), Some(k)) = (f.get("seat_work_z_mm").and_then(num), f.get("head_k_mm").and_then(num)) else {
                notes.push(format!("job: fixture {name}: no seat or height: left out"));
                continue;
            };
            let on_platter = f.get("on_platter").and_then(Value::as_bool).unwrap_or(true);
            let mut tris = Vec::new();
            for b in f.get("boxes").and_then(Value::as_array).into_iter().flatten() {
                let r = |a: &str| b.get(a).and_then(Value::as_array).and_then(|v| Some((num(v.first()?)?, num(v.get(1)?)?)));
                if let (Some(x), Some(y)) = (r("x"), r("y")) {
                    tris.extend(cuboid([x.0, y.0, z0], [x.1, y.1, z0 + k]));
                }
            }
            let (lnk, local) = if on_platter {
                (platter, probe(wo)?)
            } else {
                (table, Xf::shift([wo[0] - pivot[0], wo[1] - pivot[1], wo[2] - pivot[2]]))
            };
            bodies.push(Body { name, side: Side::Work, role: Role::Fixture, link: lnk, local, bvh: Bvh::new(tris), tool: None });
        }

        for m in models {
            let wo = offsets.get(&m.wcs).ok_or_else(|| format!("--model {}: {} is not in the job file", m.path, m.wcs))?;
            let mesh = camcraft_geometry::mesh_read::stl::parse_file(Path::new(&m.path)).map_err(|e| format!("--model {}: {e:?}", m.path))?;
            let tris = tris_of(&mesh.facets);
            let local = probe(wo)?.after(&Xf::shift(m.shift));
            let name = Path::new(&m.path).file_stem().map_or_else(|| m.path.clone(), |s| s.to_string_lossy().into_owned());
            bodies.push(Body { name, side: Side::Work, role: m.role, link: platter, local, bvh: Bvh::new(tris), tool: None });
        }
        Ok(Scene { title, machine, bodies, offsets, lengths, cutters, notes, trunnion: tw })
    }
}
