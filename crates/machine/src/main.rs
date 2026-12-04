//! `camcraft-machine`: play a posted program on a machine file's URDF model and name every hit and near miss.
//! Provenance: our own command line.

use std::path::Path;
use std::process::ExitCode;

use camcraft_machine::scene::{ModelSpec, Scene, Side};
use camcraft_machine::{clash, nc, plan, report, view};

const USAGE: &str = "usage: camcraft-machine <machine.mch> <program.nc> --job <job.json> \
[--model path@WCS[+dx,dy,dz][:part|stock|fixture]]... [--near MM] [--start X,Y,Z,A,B] [--report-only] [--summary] [--hits out.tsv] [--straight-rapids] \
[--shot out.png [--line N] [--cam yaw,pitch,dist[,tx,ty,tz]] [--size WxH] [--no-trace]]\n\
       camcraft-machine <machine.mch> --job <job.json> --model ...:part [--model ...] --plan D[,holderD[,stick-out]] [--cell MM]: \
the 3+2 angles a square end mill of diameter D finishes the part from";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match run(&args) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("camcraft-machine: {e}");
            ExitCode::from(2)
        }
    }
}

fn run(args: &[String]) -> Result<ExitCode, String> {
    let (mut pos, mut job, mut models, mut near, mut start, mut report_only) = (Vec::new(), None, Vec::new(), 5.0, [0.0; 5], false);
    let (mut shot, mut line, mut cam, mut size, mut trace_on) = (None, 0usize, view::Camera::default(), [1600u32, 1000u32], true);
    let (mut plan_d, mut cell, mut summary, mut straight, mut hits_out) = (None, 0.5, false, false, None);
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut val = || it.next().cloned().ok_or_else(|| format!("{a} wants a value\n{USAGE}"));
        match a.as_str() {
            "--job" => job = Some(val()?),
            "--model" => models.push(ModelSpec::parse(&val()?)?),
            "--near" => near = val()?.parse().map_err(|_| "--near wants mm".to_owned())?,
            "--start" => {
                let v: Vec<f64> = val()?.split(',').map(str::parse).collect::<Result<_, _>>().map_err(|_| "--start wants X,Y,Z,A,B".to_owned())?;
                start = v.try_into().map_err(|_| "--start wants five numbers".to_owned())?;
            }
            "--report-only" => report_only = true,
            "--summary" => summary = true,
            "--straight-rapids" => straight = true,
            "--hits" => hits_out = Some(val()?),
            "--plan" => {
                let v: Vec<f64> = val()?.split(',').map(str::parse).collect::<Result<_, _>>().map_err(|_| "--plan wants D[,holderD[,stick-out]] in mm".to_owned())?;
                plan_d = Some(match v.as_slice() {
                    [d] => (*d, 50.0, f64::INFINITY),
                    [d, h] => (*d, *h, f64::INFINITY),
                    [d, h, o] => (*d, *h, *o),
                    _ => return Err("--plan wants D[,holderD[,stick-out]] in mm".into()),
                });
            }
            "--cell" => cell = val()?.parse().map_err(|_| "--cell wants mm".to_owned())?,
            "--no-trace" => trace_on = false,
            "--shot" => shot = Some(val()?),
            "--line" => line = val()?.parse().map_err(|_| "--line wants a number".to_owned())?,
            "--cam" => {
                let v: Vec<f64> = val()?.split(',').map(str::parse).collect::<Result<_, _>>().map_err(|_| "--cam wants yaw,pitch,dist,tx,ty,tz".to_owned())?;
                cam = match v.as_slice() {
                    [yaw, pitch, dist, tx, ty, tz] => view::Camera { yaw: yaw.to_radians(), pitch: pitch.to_radians(), dist: *dist, target: [*tx, *ty, *tz] },
                    // Three numbers: aimed at the tool tip (the target is filled in at the picture's moment).
                    [yaw, pitch, dist] => view::Camera { yaw: yaw.to_radians(), pitch: pitch.to_radians(), dist: *dist, target: [f64::NAN; 3] },
                    _ => return Err("--cam wants yaw,pitch,dist or yaw,pitch,dist,tx,ty,tz".into()),
                };
            }
            "--size" => {
                let v = val()?;
                let (w, h) = v.split_once('x').ok_or("--size wants WxH")?;
                size = [w.parse().map_err(|_| "--size wants WxH")?, h.parse().map_err(|_| "--size wants WxH")?];
            }
            "-h" | "--help" => {
                println!("{USAGE}");
                return Ok(ExitCode::SUCCESS);
            }
            _ if a.starts_with("--") => return Err(format!("unknown option {a}\n{USAGE}")),
            _ => pos.push(a.clone()),
        }
    }
    if let (Some((d, h, o)), [mch]) = (plan_d, pos.as_slice()) {
        let scene = Scene::load(Path::new(mch), Path::new(&job.ok_or(USAGE)?), &models)?;
        print!("{}", plan::report(&scene, d, h, o, cell)?);
        return Ok(ExitCode::SUCCESS);
    }
    let [mch, prog] = pos.as_slice() else { return Err(USAGE.into()) };
    let job = job.ok_or(USAGE)?;
    let scene = Scene::load(Path::new(mch), Path::new(&job), &models)?;
    let text = std::fs::read_to_string(prog).map_err(|e| format!("{prog}: {e}"))?;
    let rules = nc::Rules { straight_rapids: straight, change: scene.change };
    let read = nc::read_with(&text, &scene.offsets, &scene.lengths, start, &rules);
    println!("machine {mch}\nprogram {prog}\njob {job}");
    for b in &scene.bodies {
        let side = match b.side {
            Side::Frame => "frame (not judged)",
            Side::Enclosure => "enclosure",
            Side::Work => "work side",
            Side::Spindle => "spindle side",
        };
        println!("  body {:<60} {:?}, {side}, {} triangles", b.name, b.role, b.bvh.tris.len());
    }
    for n in scene.notes.iter().chain(&read.notes) {
        println!("note: {n}");
    }
    let secs: f64 = read.segs.iter().map(|s| s.secs).sum();
    println!("{} pieces of motion, {}:{:02} of program time (rapids at the assumed rates)", read.segs.len(), (secs / 60.0) as u64, (secs % 60.0) as u64);
    let sw = clash::sweep(&scene, &read.segs, near)?;
    let found = sw.found.clone();
    let real = |f: &&clash::Finding| !(scene.bodies[f.a].assumed || scene.bodies[f.b].assumed);
    let hits = found.iter().filter(real).filter(|f| f.min <= 0.0).count();
    if let Some(p) = &hits_out {
        std::fs::write(p, report::hits_tsv(&scene, &sw)).map_err(|e| format!("{p}: {e}"))?;
    }
    if summary {
        print!("{}", report::summary(&scene, &read, &sw, 40));
    } else {
        for f in &found {
            println!("{}", clash::describe(&scene, f));
        }
    }
    println!("{hits} hits, {} near misses under {near} mm (steps of a tenth of the gap, {} mm at the least)", found.len() - hits, clash::TAU);
    let mut play = view::Play::new(scene, read, found);
    if let Some(p) = &play.stock {
        println!("{}", p.describe());
    }
    // Where each tool's tip cuts, in the trunnion's work offset with the platter level: a check that the program and
    // the models sit where they should.
    let trace = play.trace();
    let mut reach: std::collections::BTreeMap<u32, [f32; 6]> = Default::default();
    for (k, g) in play.read.segs.iter().enumerate() {
        if g.kind != nc::Kind::Feed {
            continue;
        }
        let e = reach.entry(g.tool).or_insert([f32::MAX, f32::MAX, f32::MAX, f32::MIN, f32::MIN, f32::MIN]);
        for v in [&trace[14 * k..14 * k + 3], &trace[14 * k + 7..14 * k + 10]] {
            for d in 0..3 {
                e[d] = e[d].min(v[d]);
                e[d + 3] = e[d + 3].max(v[d]);
            }
        }
    }
    for (t, e) in &reach {
        println!("T{t} tip while feeding, on the platter (trunnion offset, level): X{:.1}..{:.1} Y{:.1}..{:.1} Z{:.1}..{:.1}", e[0], e[3], e[1], e[4], e[2], e[5]);
    }
    if let Some(path) = shot {
        play.show_trace = trace_on;
        view::shot(&mut play, &path, line, &cam, size)?;
        println!("picture {path}");
    } else if !report_only {
        let name = Path::new(prog).file_name().map_or_else(|| prog.clone(), |n| n.to_string_lossy().into_owned());
        view::run(play, &format!("camcraft-machine - {name}"))?;
    }
    Ok(if hits > 0 { ExitCode::from(1) } else { ExitCode::SUCCESS })
}
