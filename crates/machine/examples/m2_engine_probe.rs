//! Machine 2 engine probe (the machine 2 view gates; local, not for upstream): what camcraft-machine itself makes
//! of a machine file, a job file, models and a program, written as JSON for the gate scripts to judge. It judges
//! nothing.
//! usage: m2_engine_probe <machine.mch> <job.json> <program.nc|-> [--model spec]... [--pose X,Y,Z,A,B]... > out.json
//! Every body with its link, role, triangle count and its world box at each --pose (and at home); every piece of
//! motion the reader makes (machine axes), with the tool tip at its end in the machine frame and in the platter's.

use std::path::Path;

use camcraft_machine::mesh::Xf;
use camcraft_machine::nc;
use camcraft_machine::scene::{ModelSpec, Scene};
use camcraft_machine::timeline;

fn bx(s: &Scene, frames: &[Xf], k: usize) -> String {
    let b = &s.bodies[k];
    let x = s.place(frames, b);
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for t in &b.bvh.tris {
        for v in t {
            let p = x.apply(*v);
            for d in 0..3 {
                lo[d] = lo[d].min(p[d]);
                hi[d] = hi[d].max(p[d]);
            }
        }
    }
    if b.bvh.tris.is_empty() {
        return "null".into();
    }
    format!("[[{:.4},{:.4},{:.4}],[{:.4},{:.4},{:.4}]]", lo[0], lo[1], lo[2], hi[0], hi[1], hi[2])
}

fn xf(x: &Xf) -> String {
    format!(
        "{{\"r\":[[{:.9},{:.9},{:.9}],[{:.9},{:.9},{:.9}],[{:.9},{:.9},{:.9}]],\"t\":[{:.6},{:.6},{:.6}]}}",
        x.r[0][0], x.r[0][1], x.r[0][2], x.r[1][0], x.r[1][1], x.r[1][2], x.r[2][0], x.r[2][1], x.r[2][2], x.t[0], x.t[1], x.t[2]
    )
}

fn js(s: &str) -> String {
    serde_json::to_string(s).unwrap_or_else(|_| "\"\"".into())
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (mut pos, mut models, mut poses) = (Vec::new(), Vec::new(), vec![[0.0f64; 5]]);
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--model" => models.push(ModelSpec::parse(it.next().expect("--model spec")).expect("model spec")),
            "--pose" => {
                let v: Vec<f64> = it.next().expect("--pose X,Y,Z,A,B").split(',').map(|x| x.parse().expect("number")).collect();
                poses.push(v.try_into().expect("five numbers"));
            }
            _ => pos.push(a.clone()),
        }
    }
    let [mch, job, prog] = pos.as_slice() else { panic!("usage: m2_engine_probe <machine.mch> <job.json> <program.nc|-> [--model spec]... [--pose X,Y,Z,A,B]...") };
    let scene = match Scene::load(Path::new(mch), Path::new(job), &models) {
        Ok(s) => s,
        Err(e) => {
            println!("{{\"load_error\": {}}}", js(&e));
            return;
        }
    };
    let ids: Vec<String> = scene.machine.model.part_ids().map(|s| s.to_string()).collect();
    let head = scene.machine.model.tool_part().unwrap_or(0);
    let platter = scene.machine.model.table_part().unwrap_or(0);
    let mut out = String::from("{\n");
    out.push_str(&format!("\"title\": {},\n\"links\": {},\n\"head\": {},\n\"platter\": {},\n", js(&scene.title), serde_json::to_string(&ids).unwrap_or_default(), js(&ids[head]), js(&ids[platter])));
    out.push_str(&format!("\"letters\": {},\n", serde_json::to_string(&scene.machine.letters).unwrap_or_default()));
    out.push_str(&format!("\"notes\": {},\n", serde_json::to_string(&scene.notes).unwrap_or_default()));
    let mut offs: Vec<_> = scene.offsets.iter().collect();
    offs.sort_by(|a, b| a.0.cmp(b.0));
    out.push_str(&format!("\"offsets\": {{{}}},\n", offs.iter().map(|(k, v)| format!("{}:[{},{},{},{},{}]", js(k), v[0], v[1], v[2], v[3], v[4])).collect::<Vec<_>>().join(",")));
    let mut lens: Vec<_> = scene.lengths.iter().collect();
    lens.sort_by_key(|(k, _)| **k);
    out.push_str(&format!("\"lengths\": {{{}}},\n\"trunnion\": {},\n", lens.iter().map(|(k, v)| format!("\"{k}\":{v}")).collect::<Vec<_>>().join(","), js(&scene.trunnion)));
    out.push_str("\"poses\": [\n");
    for (pi, p) in poses.iter().enumerate() {
        let Ok(frames) = scene.frames(p) else {
            out.push_str(&format!("  {{\"axes\":[{},{},{},{},{}],\"error\":\"frames\"}}{}\n", p[0], p[1], p[2], p[3], p[4], if pi + 1 < poses.len() { "," } else { "" }));
            continue;
        };
        let links: Vec<String> = frames.iter().map(xf).collect();
        let bodies: Vec<String> = (0..scene.bodies.len())
            .map(|k| {
                let b = &scene.bodies[k];
                format!("{{\"name\":{},\"role\":\"{:?}\",\"side\":\"{:?}\",\"link\":{},\"tris\":{},\"tool\":{},\"local\":{},\"box\":{}}}", js(&b.name), b.role, b.side, js(&ids[b.link]), b.bvh.tris.len(), b.tool.map_or("null".into(), |t| t.to_string()), xf(&b.local), bx(&scene, &frames, k))
            })
            .collect();
        out.push_str(&format!("  {{\"axes\":[{},{},{},{},{}],\"links\":[{}],\"bodies\":[\n    {}\n  ]}}{}\n", p[0], p[1], p[2], p[3], p[4], links.join(","), bodies.join(",\n    "), if pi + 1 < poses.len() { "," } else { "" }));
    }
    out.push_str("],\n");
    let text = if prog == "-" { String::new() } else { std::fs::read_to_string(prog).expect("program") };
    let rules = nc::Rules { straight_rapids: false, change: scene.change };
    let read = nc::read_with(&text, &scene.offsets, &scene.lengths, [0.0; 5], &rules);
    out.push_str(&format!("\"read_notes\": {},\n\"segs\": [\n", serde_json::to_string(&read.notes).unwrap_or_default()));
    let n = read.segs.len();
    for (k, g) in read.segs.iter().enumerate() {
        let (tip, plat, pax) = match (timeline::tip(&scene, g, 1.0, &g.b), scene.frames(&g.b)) {
            (Some((t, ax)), Ok(fr)) => (t, fr[platter].inv().apply(t), fr[platter].inv().rot(ax)),
            _ => ([f64::NAN; 3], [f64::NAN; 3], [f64::NAN; 3]),
        };
        out.push_str(&format!(
            "  [\"{:?}\",{},{},{},[{:.5},{:.5},{:.5},{:.5},{:.5}],[{:.5},{:.5},{:.5},{:.5},{:.5}],[{:.5},{:.5},{:.5}],[{:.5},{:.5},{:.5}],{:.5},[{:.9},{:.9},{:.9}]]{}\n",
            g.kind, g.line, g.tool, g.h, g.a[0], g.a[1], g.a[2], g.a[3], g.a[4], g.b[0], g.b[1], g.b[2], g.b[3], g.b[4], tip[0], tip[1], tip[2], plat[0], plat[1], plat[2], g.secs, pax[0], pax[1], pax[2],
            if k + 1 < n { "," } else { "" }
        ));
    }
    out.push_str("]\n}\n");
    print!("{out}");
}
