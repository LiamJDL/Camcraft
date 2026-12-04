//! A Haas classic program read into machine axis moves: X Y Z A B in machine coordinates (the control's own MACHINE
//! page), each piece straight between two axis positions, with its NC line, tool and time. The machine moves its joints
//! straight (no tool-centre control), so a straight piece in axis space is exactly what the axes do.
//! Provenance: the Haas Mill Operator's Manual 96-8000 rev V (classic control): G0 moves every axis at its own rapid
//! rate, so the axes finish at different times (a dog-leg); G28, G53, G43, G93, the work offsets G54-G59 and G154 P1-P99
//! (= G110-G129 for P1-P20), and the canned cycles G73 G81-G89 with G98/G99; RS-274/NGC (NISTIR 6556) for the arc
//! centre words. Our own reader.

use std::collections::HashMap;

use crate::scene::ToolChange;

/// Machine axis positions: X Y Z (mm), A B (degrees).
pub type Ax = [f64; 5];

/// Rapid rates, per axis: mm/min for X Y Z, degrees/min for A B. NOT MEASURED: a vertical mill's catalogue figure for
/// X Y Z and a trunnion table's for A B. Only the time shown and the shape of a rapid that moves a linear and a rotary axis
/// together follow them; a rapid of X Y Z alone has its shape from the axes being equal.
pub const RAPID: Ax = [25_400.0, 25_400.0, 25_400.0, 3_600.0, 3_600.0];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Rapid,
    Feed,
    /// The tool change's own motion: the axes stand at the park while a tool rides the changer's arm (`trip`), or,
    /// with no trip, the arm itself stands swung down.
    Change,
}

/// One straight piece of axis motion.
#[derive(Clone, Copy, Debug)]
pub struct Seg {
    pub a: Ax,
    pub b: Ax,
    pub kind: Kind,
    /// The 1-based NC line.
    pub line: usize,
    /// The tool in the spindle; 0 before the first tool change.
    pub tool: u32,
    /// The H number whose length is applied (0 = none).
    pub h: u32,
    /// Seconds the piece takes.
    pub secs: f64,
    /// A tool riding the changer's arm (`Kind::Change`): its offset from where the spindle holds it, machine frame mm,
    /// at the start and the end of the piece.
    pub trip: Option<([f64; 3], [f64; 3])>,
}

/// How the reader runs the machine: what the control does that the program does not say.
#[derive(Clone, Copy, Debug, Default)]
pub struct Rules {
    /// Every rapid straight (all axes in step), as a reference check does, not each axis at its own rate.
    pub straight_rapids: bool,
    /// The tool change: with it, every M6 goes to the park and swings both tools round the arm.
    pub change: Option<ToolChange>,
}

/// The program read: the pieces in order, the source lines, and a note for everything taken on trust or skipped.
#[derive(Clone, Debug, Default)]
pub struct Read {
    pub segs: Vec<Seg>,
    pub text: Vec<String>,
    pub notes: Vec<String>,
}

/// Work offsets by name ("G54", "G154P5", ...): machine X Y Z A B of each.
pub type Offsets = HashMap<String, Ax>;

fn wcs_name(g: u32, p: Option<f64>) -> Option<String> {
    match g {
        54..=59 => Some(format!("G{g}")),
        110..=129 => Some(format!("G154P{}", g - 109)),
        154 => p.map(|p| format!("G154P{}", p.round() as i64)),
        _ => None,
    }
}

/// The words of one block, comments removed; `None` for a line this reader skips (macro, subprogram).
fn words(line: &str) -> Result<Vec<(char, f64)>, String> {
    let mut s = String::new();
    let mut depth = 0;
    for ch in line.chars() {
        match ch {
            '(' => depth += 1,
            ')' => depth -= 1,
            ';' if depth == 0 => break,
            _ if depth == 0 => s.push(ch.to_ascii_uppercase()),
            _ => {}
        }
    }
    let b = s.as_bytes();
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let c = b[i] as char;
        if c.is_whitespace() || c == '%' {
            i += 1;
            continue;
        }
        if !c.is_ascii_alphabetic() {
            return Err(format!("unexpected '{c}'"));
        }
        let mut j = i + 1;
        while j < b.len() && (b[j] == b' ') {
            j += 1;
        }
        let k0 = j;
        while j < b.len() && (b[j].is_ascii_digit() || b[j] == b'.' || b[j] == b'-' || b[j] == b'+') {
            j += 1;
        }
        let num = &s[k0..j];
        let v: f64 = num.parse().map_err(|_| format!("'{c}' with no number"))?;
        out.push((c, v));
        i = j;
    }
    Ok(out)
}

struct St {
    pos: Ax,
    wcs: String,
    h: u32,
    inc: bool,
    motion: u32,
    plane: u32,
    inverse: bool,
    f: f64,
    tool: u32,
    next: u32,
    cyc_init_z: f64,
    cyc_r: f64,
    cyc_z: f64,
    ret98: bool,
}

/// Reads `text` with these work offsets and tool lengths (H number -> mm, nose method), starting at `start`.
pub fn read(text: &str, offsets: &Offsets, lengths: &HashMap<u32, f64>, start: Ax) -> Read {
    read_with(text, offsets, lengths, start, &Rules::default())
}

/// The tool trips of one change, as offsets from where the spindle holds a tool: down out of the spindle, half round
/// the arm's circle to the pocket opposite across its shaft, up into the pocket and down again, and on round the other
/// half, so either way the arm turns is covered. 120 chords to the circle.
#[must_use]
pub fn trip_path(c: &ToolChange) -> Vec<[f64; 3]> {
    let [sx, sy] = c.shaft;
    let r = sx.hypot(sy);
    let th = (-sy).atan2(-sx);
    let ring: Vec<[f64; 3]> = (0..=120).map(|k| {
        let a = th + std::f64::consts::PI * f64::from(k) / 60.0;
        [sx + r * a.cos(), sy + r * a.sin(), -c.drop]
    }).collect();
    let mut out = vec![[0.0; 3]];
    out.extend(&ring[..=60]);
    out.push([2.0 * sx, 2.0 * sy, 0.0]);
    out.extend(&ring[60..]);
    out
}

/// [`read`] with the machine's own rules.
pub fn read_with(text: &str, offsets: &Offsets, lengths: &HashMap<u32, f64>, start: Ax, rules: &Rules) -> Read {
    let mut r = Read { text: text.lines().map(str::to_owned).collect(), ..Read::default() };
    let mut st = St {
        pos: start,
        wcs: "G54".into(),
        h: 0,
        inc: false,
        motion: 0,
        plane: 17,
        inverse: false,
        f: 0.0,
        tool: 0,
        next: 0,
        cyc_init_z: 0.0,
        cyc_r: 0.0,
        cyc_z: 0.0,
        ret98: true,
    };
    let mut warned: std::collections::BTreeSet<String> = Default::default();
    let mut note = |r: &mut Read, key: &str, msg: String| {
        if warned.insert(key.to_owned()) {
            r.notes.push(msg);
        }
    };
    for (n, raw) in text.lines().enumerate() {
        let line = n + 1;
        let t = raw.trim();
        let tu = t.to_ascii_uppercase();
        if tu.starts_with('#') || tu.starts_with("IF") || tu.starts_with("WHILE") || tu.starts_with("GOTO") || tu.starts_with("END") || tu.contains("G65") || tu.contains('[') {
            note(&mut r, "macro", format!("line {line}: macro lines are skipped (first: {t})"));
            continue;
        }
        let w = match words(t) {
            Ok(w) => w,
            Err(e) => {
                note(&mut r, &format!("bad{line}"), format!("line {line}: not read ({e}): {t}"));
                continue;
            }
        };
        if w.is_empty() {
            continue;
        }
        let get = |c: char| w.iter().rev().find(|(l, _)| *l == c).map(|(_, v)| *v);
        let gs: Vec<f64> = w.iter().filter(|(l, _)| *l == 'G').map(|(_, v)| *v).collect();
        let ms: Vec<u32> = w.iter().filter(|(l, _)| *l == 'M').map(|(_, v)| *v as u32).collect();
        let mut g53 = false;
        let mut g28 = false;
        let mut data_only = false;
        let mut cycle_now = false;
        for &g in &gs {
            let gi = g.round() as u32;
            if (g - g.round()).abs() > 1e-6 {
                note(&mut r, &format!("g{g}"), format!("line {line}: G{g} is not read"));
                continue;
            }
            match gi {
                0..=3 => st.motion = gi,
                17..=19 => st.plane = gi,
                20 => {
                    r.notes.push(format!("line {line}: G20 (inch) - this reader takes mm only; stopped"));
                    return r;
                }
                21 => {}
                90 => st.inc = false,
                91 => st.inc = true,
                93 => st.inverse = true,
                94 => st.inverse = false,
                43 => st.h = get('H').map_or(st.tool, |h| h as u32),
                49 => st.h = 0,
                53 => g53 = true,
                28 => g28 = true,
                80 => st.motion = 0,
                73 | 81..=89 => {
                    if !(80..=89).contains(&st.motion) && st.motion != 73 {
                        st.cyc_init_z = st.pos[2];
                    }
                    st.motion = gi;
                    cycle_now = true;
                }
                98 => st.ret98 = true,
                99 => st.ret98 = false,
                40 | 4 | 103 | 187 | 64 | 61 | 15 | 50 | 69 | 47 => {}
                41 | 42 => note(&mut r, "comp", format!("line {line}: G{gi} cutter compensation: the path is played as programmed, not offset")),
                10 => {
                    note(&mut r, &format!("g10-{line}"), format!("line {line}: G10 (offset or length set in the program) is not applied"));
                    data_only = true;
                }
                _ => {
                    if let Some(name) = wcs_name(gi, get('P')) {
                        st.wcs = name;
                    } else {
                        note(&mut r, &format!("g{gi}"), format!("line {line}: G{gi} is not read"));
                    }
                }
            }
        }
        if data_only {
            continue;
        }
        if ms.iter().any(|m| *m == 97 || *m == 98 || *m == 99) {
            note(&mut r, &format!("sub{line}"), format!("line {line}: subprogram calls are not followed"));
        }
        if let Some(tw) = get('T') {
            st.next = tw as u32;
        }
        let Some(&wo) = offsets.get(&st.wcs) else {
            if ['X', 'Y', 'Z', 'A', 'B'].iter().any(|c| get(*c).is_some()) {
                note(&mut r, &format!("wcs-{}", st.wcs), format!("line {line}: {} is not in the job file: moves on it are skipped", st.wcs));
            }
            if ms.contains(&6) {
                st.tool = st.next;
            }
            continue;
        };
        let hlen = |h: u32, r: &mut Read, note: &mut dyn FnMut(&mut Read, &str, String)| -> f64 {
            if h == 0 {
                return 0.0;
            }
            match lengths.get(&h) {
                Some(l) => *l,
                None => {
                    note(r, &format!("h{h}"), format!("line {line}: H{h} has no length in the job file: taken as 0"));
                    0.0
                }
            }
        };
        let hl = hlen(st.h, &mut r, &mut note);
        let prog = |p: &Ax| -> Ax { [p[0] - wo[0], p[1] - wo[1], p[2] - wo[2] - hl, p[3] - wo[3], p[4] - wo[4]] };
        let letters = ['X', 'Y', 'Z', 'A', 'B'];
        let named: Vec<Option<f64>> = letters.iter().map(|c| get(*c)).collect();
        let any_axis = named.iter().any(Option::is_some);
        let cur = prog(&st.pos);
        let mut target = st.pos;
        for k in 0..5 {
            if let Some(v) = named[k] {
                target[k] = if g53 {
                    v
                } else {
                    let pv = if st.inc { cur[k] + v } else { v };
                    pv + wo[k] + if k == 2 { hl } else { 0.0 }
                };
            }
        }
        if let Some(f) = get('F') {
            st.f = f;
        }
        // A move to where the axes already are is kept, as a point: its line is named when the tool sits in a hit there.
        let push = move |r: &mut Read, st: &mut St, b: Ax, kind: Kind, secs: f64| {
            r.segs.push(Seg { a: st.pos, b, kind, line, tool: st.tool, h: st.h, secs, trip: None });
            st.pos = b;
        };
        let rapid = |r: &mut Read, st: &mut St, b: Ax| {
            let a = st.pos;
            if rules.straight_rapids {
                let secs = (0..5).map(|k| (b[k] - a[k]).abs() / RAPID[k] * 60.0).fold(0.0, f64::max);
                push(r, st, b, Kind::Rapid, secs);
                return;
            }
            let mut times: Vec<f64> = (0..5).map(|k| (b[k] - a[k]).abs() / RAPID[k] * 60.0).filter(|t| *t > 1e-9).collect();
            times.sort_by(f64::total_cmp);
            times.dedup_by(|x, y| (*x - *y).abs() < 1e-9);
            let mut t0 = 0.0;
            for (i, &t) in times.iter().enumerate() {
                let mut p = b;
                if i + 1 < times.len() {
                    for k in 0..5 {
                        let d = b[k] - a[k];
                        p[k] = a[k] + d.signum() * (RAPID[k] / 60.0 * t).min(d.abs());
                    }
                }
                push(r, st, p, Kind::Rapid, t - t0);
                t0 = t;
            }
            st.pos = b;
        };
        let feed_secs = |st: &St, a: &Ax, b: &Ax, len: f64| -> f64 {
            if st.f <= 0.0 {
                return 0.0;
            }
            if st.inverse {
                return 60.0 / st.f;
            }
            let rot = ((b[3] - a[3]).powi(2) + (b[4] - a[4]).powi(2)).sqrt();
            (len.powi(2) + rot.powi(2)).sqrt() / st.f * 60.0
        };
        if g28 {
            let mut mid = st.pos;
            for k in 0..5 {
                if named[k].is_some() {
                    mid[k] = target[k];
                }
            }
            rapid(&mut r, &mut st, mid);
            let mut home = st.pos;
            for k in 0..5 {
                if named[k].is_some() || !any_axis {
                    home[k] = 0.0;
                }
            }
            rapid(&mut r, &mut st, home);
        } else if (st.motion == 73 || (81..=89).contains(&st.motion)) && !g53 {
            if cycle_now || named[0].is_some() || named[1].is_some() {
                if st.plane != 17 || st.inc {
                    note(&mut r, &format!("cyc{line}"), format!("line {line}: a canned cycle outside G17 G90 is not played"));
                } else {
                    if let Some(rv) = get('R') {
                        st.cyc_r = rv;
                    }
                    if let Some(zv) = named[2] {
                        st.cyc_z = zv;
                    }
                    let zm = |pz: f64| pz + wo[2] + hl;
                    let mut over = st.pos;
                    over[0] = target[0];
                    over[1] = target[1];
                    over[3] = target[3];
                    over[4] = target[4];
                    rapid(&mut r, &mut st, over);
                    let mut at_r = st.pos;
                    at_r[2] = zm(st.cyc_r);
                    rapid(&mut r, &mut st, at_r);
                    let mut bottom = st.pos;
                    bottom[2] = zm(st.cyc_z);
                    let s = feed_secs(&st, &at_r, &bottom, (at_r[2] - bottom[2]).abs());
                    push(&mut r, &mut st, bottom, Kind::Feed, s);
                    let mut back = st.pos;
                    back[2] = if st.ret98 { st.cyc_init_z.max(zm(st.cyc_r)) } else { zm(st.cyc_r) };
                    if matches!(st.motion, 84 | 85 | 89) {
                        let mut up = st.pos;
                        up[2] = zm(st.cyc_r);
                        let s = feed_secs(&st, &bottom, &up, (up[2] - bottom[2]).abs());
                        push(&mut r, &mut st, up, Kind::Feed, s);
                    }
                    rapid(&mut r, &mut st, back);
                }
            }
        } else if any_axis {
            let motion = if g53 && st.motion > 1 { 0 } else { st.motion };
            match motion {
                0 => rapid(&mut r, &mut st, target),
                1 => {
                    let a = st.pos;
                    let len = ((target[0] - a[0]).powi(2) + (target[1] - a[1]).powi(2) + (target[2] - a[2]).powi(2)).sqrt();
                    let s = feed_secs(&st, &a, &target, len);
                    push(&mut r, &mut st, target, Kind::Feed, s);
                }
                2 | 3 => {
                    let (u, v, w) = match st.plane {
                        17 => (0, 1, 2),
                        18 => (2, 0, 1),
                        _ => (1, 2, 0),
                    };
                    let a = st.pos;
                    let ijk = [get('I').unwrap_or(0.0), get('J').unwrap_or(0.0), get('K').unwrap_or(0.0)];
                    let (su, sv) = (a[u], a[v]);
                    let (eu, ev) = (target[u], target[v]);
                    let cw = motion == 2;
                    let (cu, cv) = if let Some(rad) = get('R') {
                        let (mu, mv) = ((su + eu) / 2.0, (sv + ev) / 2.0);
                        let (du, dv) = (eu - su, ev - sv);
                        let d = (du * du + dv * dv).sqrt();
                        let hh = (rad * rad - d * d / 4.0).max(0.0).sqrt();
                        let (nu, nv) = (-dv / d, du / d);
                        let s = if cw == (rad > 0.0) { -1.0 } else { 1.0 };
                        (mu + s * hh * nu, mv + s * hh * nv)
                    } else {
                        (su + ijk[u], sv + ijk[v])
                    };
                    let a0 = (sv - cv).atan2(su - cu);
                    let mut a1 = (ev - cv).atan2(eu - cu);
                    let rr = ((su - cu).powi(2) + (sv - cv).powi(2)).sqrt();
                    if cw {
                        while a1 >= a0 - 1e-12 {
                            a1 -= std::f64::consts::TAU;
                        }
                    } else {
                        while a1 <= a0 + 1e-12 {
                            a1 += std::f64::consts::TAU;
                        }
                    }
                    let sweep = a1 - a0;
                    let step = if rr > 0.01 { (2.0 * (1.0 - 0.005 / rr).clamp(-1.0, 1.0).acos()).clamp(1e-3, 3f64.to_radians()) } else { 0.5 };
                    let steps = ((sweep.abs() / step).ceil() as usize).max(1);
                    let len = (sweep.abs() * rr).hypot(target[w] - a[w]);
                    let total = feed_secs(&st, &a, &target, len);
                    for i in 1..=steps {
                        let f = i as f64 / steps as f64;
                        let ang = a0 + sweep * f;
                        let mut p = [0.0; 5];
                        for k in 0..5 {
                            p[k] = a[k] + (target[k] - a[k]) * f;
                        }
                        if i < steps {
                            p[u] = cu + rr * ang.cos();
                            p[v] = cv + rr * ang.sin();
                        } else {
                            p = target;
                        }
                        push(&mut r, &mut st, p, Kind::Feed, total / steps as f64);
                    }
                }
                _ => {}
            }
        }
        if ms.contains(&6) {
            let mut up = st.pos;
            up[2] = rules.change.map_or(0.0, |c| c.park[2]);
            rapid(&mut r, &mut st, up);
            if let Some(c) = rules.change {
                // The control takes X Y to the park itself (A and B stay), and the arm swaps the tools there: the
                // tool in the spindle out round the arm and into the pocket, the new one the same way in.
                let mut park = st.pos;
                park[0] = c.park[0];
                park[1] = c.park[1];
                rapid(&mut r, &mut st, park);
                let path = trip_path(&c);
                let secs = c.secs / 2.0 / (path.len() - 1) as f64;
                for t in [st.tool, st.next] {
                    for w in path.windows(2) {
                        r.segs.push(Seg { a: st.pos, b: st.pos, kind: Kind::Change, line, tool: t, h: st.h, secs, trip: Some((w[0], w[1])) });
                    }
                }
                r.segs.push(Seg { a: st.pos, b: st.pos, kind: Kind::Change, line, tool: st.next, h: st.h, secs: 0.0, trip: None });
            } else {
                note(&mut r, "m6", "tool changes: Z goes home and the tool swaps; the machine file states no tool change, so the changer arm's swing is not played".into());
            }
            st.tool = st.next;
        }
        if ms.iter().any(|m| *m == 0 || *m == 1) {
            note(&mut r, &format!("stop{line}"), format!("line {line}: program stop (M0/M01)"));
        }
        if ms.contains(&30) || ms.contains(&2) {
            break;
        }
    }
    r
}

#[cfg(test)]
#[path = "nc_tests.rs"]
mod tests;
