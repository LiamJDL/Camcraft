//! Automatic 3+2: the fewest trunnion angles from which a square end mill finishes a part's flat floors and walls.
//!
//! Each candidate tool axis (straight down, and the normal of every flat face the trunnion can turn up) is looked down:
//! the part and everything that turns with it are laid on a height map seen down that axis. A floor point is finished
//! where a flat cutter of the tool's radius can sit on it (the map closed by the cutter's disc stays at the point), a
//! wall point where the cutter can stand beside it and reach its height. The angles are then taken one at a time, the
//! one that finishes the most area still left first, straight down always first.
//! Provenance: our own. The angles: tool axis in the part's frame (-sinA sinB, sinA cosB, cosA), checked against the
//! machine file's own model on every run.

use crate::mesh::{add, cross, dot, mul, norm, sub, Bvh, Tri, Xf, V};
use crate::stock::{turn, upright};

/// Within this angle a face is a floor of an axis (square to it) or a wall (along it).
const SQUARE_DEG: f64 = 0.5;
/// What a height may be over and still count as reached.
const TOL: f64 = 0.05;
/// An index that finishes less than this (mm2, or this share of the area to finish) is not worth a turn.
const MIN_GAIN: f64 = 25.0;
const MIN_SHARE: f64 = 0.01;

/// One point of the part's surface: where, which way it faces, the area it stands for, and its triangle.
#[derive(Clone, Copy)]
pub struct Spot {
    pub p: V,
    pub n: V,
    pub w: f64,
    pub tri: usize,
}

/// What a square end mill does from one tool axis.
pub struct Seen {
    /// Each spot finished.
    pub ok: Vec<bool>,
    /// Each spot is a floor (else a wall) of this axis; neither when `square` is false.
    pub floor: Vec<bool>,
    pub square: Vec<bool>,
    /// The stick-out each finished spot needs for the holder to pass over everything round it.
    pub reach: Vec<f32>,
}

/// The square end mill: its radius, its holder's radius, and how far it may stick out of the holder.
#[derive(Clone, Copy)]
pub struct Cutter {
    pub r: f64,
    pub holder_r: f64,
    pub out: f64,
}

/// One chosen index: its tool axis in the part's frame, the area it finishes first, and the stick-out that needs.
pub struct Index {
    pub d: V,
    pub floors: f64,
    pub walls: f64,
    /// Stick-out for all of it, and for nine tenths of it by area.
    pub reach: f64,
    pub reach90: f64,
}

/// What is left when the indexes are chosen, mm2.
pub struct Cover {
    pub chosen: Vec<Index>,
    /// Area to finish: the part's faces that are not the stock's own.
    pub total: f64,
    /// Faces on the stock's surface, left as supplied.
    pub supplied: f64,
    /// Faces no tilt toward the door within the travel turns up, and no chosen axis runs along: the other operation's.
    pub down: f64,
    /// Not square to or along any chosen axis: rounds and slopes, a ball or the 5-axis.
    pub slopes: f64,
    /// Square to or along a chosen axis, but the cutter cannot get there: a corner tighter than it, under the hold.
    pub blocked: f64,
    /// The left-over area by why and the way it faces (to 5 degrees), largest first: why, normal, area, lowest and
    /// highest Z above the part's lowest point.
    pub left: Vec<(&'static str, V, f64, f64, f64)>,
}

fn unit(v: V) -> V {
    let l = norm(v);
    if l > 0.0 {
        mul(v, 1.0 / l)
    } else {
        v
    }
}

/// Spots over each triangle about `cell` apart, the area shared among them.
#[must_use]
pub fn spots(tris: &[Tri], cell: f64) -> Vec<Spot> {
    let mut out = Vec::new();
    for (k, t) in tris.iter().enumerate() {
        let c = cross(sub(t[1], t[0]), sub(t[2], t[0]));
        let area = 0.5 * norm(c);
        if area <= 1e-12 {
            continue;
        }
        let n = mul(c, 0.5 / area);
        // From the corner opposite the longest edge, so a sliver gets a row of spots, not a square of them.
        let len = |i: usize| norm(sub(t[(i + 1) % 3], t[(i + 2) % 3]));
        let o = (0..3).max_by(|&i, &j| len(i).total_cmp(&len(j))).unwrap_or(0);
        let (a, e1, e2) = (t[o], sub(t[(o + 1) % 3], t[o]), sub(t[(o + 2) % 3], t[o]));
        let (n1, n2) = ((norm(e1) / cell).ceil().max(1.0) as usize, (norm(e2) / cell).ceil().max(1.0) as usize);
        let first = out.len();
        for i in 0..n1 {
            for j in 0..n2 {
                let (s, u) = ((i as f64 + 0.5) / n1 as f64, (j as f64 + 0.5) / n2 as f64);
                if s + u <= 1.0 {
                    out.push(Spot { p: add(a, add(mul(e1, s), mul(e2, u))), n, w: 0.0, tri: k });
                }
            }
        }
        if out.len() == first {
            out.push(Spot { p: mul(add(add(t[0], t[1]), t[2]), 1.0 / 3.0), n, w: 0.0, tri: k });
        }
        let w = area / (out.len() - first) as f64;
        for s in &mut out[first..] {
            s.w = w;
        }
    }
    out
}

/// A height map: the highest surface over each cell, minus infinity where there is none.
struct Map {
    o: [f64; 2],
    cell: f64,
    nx: usize,
    ny: usize,
    h: Vec<f32>,
}

impl Map {
    fn at(&self, x: f64, y: f64) -> Option<usize> {
        let (i, j) = (((x - self.o[0]) / self.cell).floor(), ((y - self.o[1]) / self.cell).floor());
        (i >= 0.0 && j >= 0.0 && (i as usize) < self.nx && (j as usize) < self.ny).then(|| j as usize * self.nx + i as usize)
    }

    fn put(&mut self, x: f64, y: f64, z: f64) {
        if let Some(k) = self.at(x, y) {
            self.h[k] = self.h[k].max(z as f32);
        }
    }

    /// Lay a triangle on the map: every cell centre under it, and its edges every half cell so a thin wall shows.
    fn lay(&mut self, t: &Tri) {
        let (lo, hi) = ((0..2).map(|q| t.iter().map(|p| p[q]).fold(f64::INFINITY, f64::min)), (0..2).map(|q| t.iter().map(|p| p[q]).fold(f64::NEG_INFINITY, f64::max)));
        let (lo, hi): (Vec<f64>, Vec<f64>) = (lo.collect(), hi.collect());
        let i0 = (((lo[0] - self.o[0]) / self.cell - 0.5).ceil().max(0.0)) as usize;
        let j0 = (((lo[1] - self.o[1]) / self.cell - 0.5).ceil().max(0.0)) as usize;
        let i1 = ((((hi[0] - self.o[0]) / self.cell - 0.5).floor()) as i64).min(self.nx as i64 - 1);
        let j1 = ((((hi[1] - self.o[1]) / self.cell - 0.5).floor()) as i64).min(self.ny as i64 - 1);
        let det = (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1]);
        if det.abs() > 1e-12 && i1 >= 0 && j1 >= 0 {
            for j in j0..=j1 as usize {
                for i in i0..=i1 as usize {
                    let (x, y) = (self.o[0] + (i as f64 + 0.5) * self.cell, self.o[1] + (j as f64 + 0.5) * self.cell);
                    let u = ((x - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (y - t[0][1])) / det;
                    let v = ((t[1][0] - t[0][0]) * (y - t[0][1]) - (x - t[0][0]) * (t[1][1] - t[0][1])) / det;
                    if u >= -1e-9 && v >= -1e-9 && u + v <= 1.0 + 1e-9 {
                        let z = t[0][2] + u * (t[1][2] - t[0][2]) + v * (t[2][2] - t[0][2]);
                        let k = j * self.nx + i;
                        self.h[k] = self.h[k].max(z as f32);
                    }
                }
            }
        }
        for e in 0..3 {
            let (a, b) = (t[e], t[(e + 1) % 3]);
            let n = ((a[0] - b[0]).hypot(a[1] - b[1]) / (0.5 * self.cell)).ceil() as usize + 1;
            for s in 0..=n {
                let p = add(a, mul(sub(b, a), s as f64 / n as f64));
                self.put(p[0], p[1], p[2]);
            }
        }
    }

    /// The highest (or lowest) value within `rad` of each cell: per row a table of ranges, so each cell costs a look
    /// per row of the disc.
    fn disc(&self, h: &[f32], rad: f64, high: bool) -> Vec<f32> {
        let (nx, ny) = (self.nx, self.ny);
        let pick = |a: f32, b: f32| if high { a.max(b) } else { a.min(b) };
        let mut table = vec![h.to_vec()];
        let mut span = 1;
        while span * 2 <= nx {
            let prev = table.last().map_or(&[][..], Vec::as_slice);
            let mut next = prev.to_vec();
            for y in 0..ny {
                for x in 0..nx - span {
                    next[y * nx + x] = pick(prev[y * nx + x], prev[y * nx + x + span]);
                }
            }
            table.push(next);
            span *= 2;
        }
        let r = (rad / self.cell).floor() as i64;
        let rr = (rad / self.cell).powi(2);
        let mut out = vec![if high { f32::NEG_INFINITY } else { f32::INFINITY }; nx * ny];
        for y in 0..ny as i64 {
            for dy in -r..=r {
                let yy = y + dy;
                if yy < 0 || yy >= ny as i64 {
                    continue;
                }
                let w = (rr - (dy * dy) as f64).max(0.0).sqrt().floor() as i64;
                let row = yy as usize * nx;
                for x in 0..nx as i64 {
                    let (a, b) = ((x - w).max(0) as usize, (x + w).min(nx as i64 - 1) as usize);
                    let k = (usize::BITS - 1 - (b - a + 1).leading_zeros()) as usize;
                    let v = pick(table[k][row + a], table[k][row + b + 1 - (1 << k)]);
                    let o = &mut out[y as usize * nx + x as usize];
                    *o = pick(*o, v);
                }
            }
        }
        out
    }
}

/// What the cutter finishes of `spots` from tool axis `d` (part frame, pointing from the part to the spindle), with
/// `solid` (the part and all that turns with it) in the way.
#[must_use]
pub fn look(d: V, spots: &[Spot], solid: &[Tri], cut: Cutter, cell: f64) -> Seen {
    let (r, rh, out) = (cut.r, cut.holder_r, cut.out);
    let q = upright(unit(d));
    let ps: Vec<V> = spots.iter().map(|s| turn(&q, s.p)).collect();
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in &ps {
        for k in 0..2 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let m = r.max(rh) + 3.0 * cell;
    let (nx, ny) = (((hi[0] - lo[0] + 2.0 * m) / cell).ceil() as usize + 1, ((hi[1] - lo[1] + 2.0 * m) / cell).ceil() as usize + 1);
    let mut map = Map { o: [lo[0] - m, lo[1] - m], cell, nx, ny, h: vec![f32::NEG_INFINITY; nx * ny] };
    for t in solid {
        map.lay(&[turn(&q, t[0]), turn(&q, t[1]), turn(&q, t[2])]);
    }
    let dr = map.disc(&map.h, r, true);
    let closed = map.disc(&dr, r, false);
    let dh = map.disc(&map.h, rh, true);
    let (cos_sq, sin_sq) = (SQUARE_DEG.to_radians().cos(), SQUARE_DEG.to_radians().sin());
    let slack = TOL + r * SQUARE_DEG.to_radians().tan();
    let mut seen = Seen { ok: vec![false; spots.len()], floor: vec![false; spots.len()], square: vec![false; spots.len()], reach: vec![0.0; spots.len()] };
    for (i, (s, p)) in spots.iter().zip(&ps).enumerate() {
        let n = turn(&q, s.n);
        let at = if n[2] >= cos_sq {
            seen.floor[i] = true;
            map.at(p[0], p[1]).filter(|&k| f64::from(closed[k]) <= p[2] + slack)
        } else if n[2].abs() <= sin_sq {
            let e = unit([n[0], n[1], 0.0]);
            let c = add(*p, mul(e, r + 1.5 * cell));
            map.at(c[0], c[1]).filter(|&k| f64::from(dr[k]) <= p[2] + slack)
        } else {
            continue;
        };
        seen.square[i] = true;
        if let Some(k) = at {
            let need = (f64::from(dh[k]) - p[2]).max(0.0);
            seen.ok[i] = need <= out;
            seen.reach[i] = need as f32;
        }
    }
    seen
}

/// Which spots lie on the stock's surface (every corner and the middle of their triangle within `TOL` of it).
#[must_use]
pub fn supplied(tris: &[Tri], spots: &[Spot], stock: &Bvh) -> Vec<bool> {
    let on = |p: V| stock.distance_under(&Bvh::new(vec![[p, p, p]]), &Xf::ID, TOL).is_some();
    let by_tri: Vec<bool> = tris.iter().map(|t| t.iter().all(|&p| on(p)) && on(mul(add(add(t[0], t[1]), t[2]), 1.0 / 3.0))).collect();
    spots.iter().map(|s| by_tri[s.tri]).collect()
}

/// Choose the indexes. `part` and `solid` in the part's frame (Z up at A0 B0); `reach_ok` says whether the trunnion
/// can turn a tool axis up.
#[must_use]
pub fn cover(part: &[Tri], solid: &[Tri], stock: Option<&Bvh>, cut: Cutter, cell: f64, reach_ok: &dyn Fn(V) -> bool) -> Cover {
    let sp = spots(part, cell);
    let sup = stock.map_or_else(|| vec![false; sp.len()], |b| supplied(part, &sp, b));
    let mut cov = Cover { chosen: Vec::new(), total: 0.0, supplied: 0.0, down: 0.0, slopes: 0.0, blocked: 0.0, left: Vec::new() };
    let mut todo = vec![false; sp.len()];
    for (i, s) in sp.iter().enumerate() {
        if sup[i] {
            cov.supplied += s.w;
        } else {
            todo[i] = true;
            cov.total += s.w;
        }
    }
    // Candidate axes: straight down, then each flat face's normal by area (faces within the floor angle together).
    let mut cands: Vec<(V, f64)> = vec![([0.0, 0.0, 1.0], 0.0)];
    let mut order: Vec<usize> = (0..sp.len()).filter(|&i| todo[i]).collect();
    order.sort_by(|&a, &b| sp[b].w.total_cmp(&sp[a].w));
    let cos_sq = SQUARE_DEG.to_radians().cos();
    for i in order {
        match cands.iter_mut().find(|c| dot(c.0, sp[i].n) >= cos_sq) {
            Some(c) => c.1 += sp[i].w,
            None => cands.push((sp[i].n, sp[i].w)),
        }
    }
    let cands: Vec<V> = cands.into_iter().enumerate().filter(|(k, c)| *k == 0 || (c.1 >= MIN_GAIN && reach_ok(c.0))).map(|(_, c)| c.0).collect();
    let seen: Vec<Seen> = cands.iter().map(|&d| look(d, &sp, solid, cut, cell)).collect();
    let mut done = vec![false; sp.len()];
    let mut taken = vec![false; cands.len()];
    let floor_gain = MIN_GAIN.max(MIN_SHARE * cov.total);
    loop {
        let gain = |k: usize| (0..sp.len()).filter(|&i| todo[i] && !done[i] && seen[k].ok[i]).map(|i| sp[i].w).sum::<f64>();
        // Straight down first, whatever it finishes.
        let pick = if taken[0] { (1..cands.len()).filter(|&k| !taken[k]).map(|k| (k, gain(k))).max_by(|a, b| a.1.total_cmp(&b.1)) } else { Some((0, gain(0))) };
        let Some((k, g)) = pick else { break };
        if k != 0 && g < floor_gain {
            break;
        }
        taken[k] = true;
        let mut ix = Index { d: cands[k], floors: 0.0, walls: 0.0, reach: 0.0, reach90: 0.0 };
        let mut need: Vec<(f32, f64)> = Vec::new();
        for i in 0..sp.len() {
            if todo[i] && !done[i] && seen[k].ok[i] {
                done[i] = true;
                if seen[k].floor[i] {
                    ix.floors += sp[i].w;
                } else {
                    ix.walls += sp[i].w;
                }
                need.push((seen[k].reach[i], sp[i].w));
            }
        }
        need.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut acc = 0.0;
        ix.reach = need.last().map_or(0.0, |n| f64::from(n.0));
        ix.reach90 = need.iter().find(|n| {
            acc += n.1;
            acc >= 0.9 * (ix.floors + ix.walls)
        }).map_or(0.0, |n| f64::from(n.0));
        cov.chosen.push(ix);
    }
    let chosen: Vec<usize> = (0..cands.len()).filter(|&k| taken[k]).collect();
    let z0 = sp.iter().map(|s| s.p[2]).fold(f64::INFINITY, f64::min);
    let mut left: Vec<(&'static str, V, f64, f64, f64)> = Vec::new();
    for i in (0..sp.len()).filter(|&i| todo[i] && !done[i]) {
        let s = &sp[i];
        let why = if chosen.iter().any(|&k| seen[k].square[i]) {
            cov.blocked += s.w;
            "the cutter cannot get to"
        } else if !reach_ok(s.n) {
            cov.down += s.w;
            "no tilt toward the door turns it up"
        } else {
            cov.slopes += s.w;
            "slope or round"
        };
        let z = s.p[2] - z0;
        match left.iter_mut().find(|g| g.0 == why && dot(g.1, s.n) >= 5f64.to_radians().cos()) {
            Some(g) => {
                g.2 += s.w;
                g.3 = g.3.min(z);
                g.4 = g.4.max(z);
            }
            None => left.push((why, s.n, s.w, z, z)),
        }
    }
    left.sort_by(|a, b| b.2.total_cmp(&a.2));
    cov.left = left;
    cov
}

/// The trunnion's program angles (degrees) that turn tool axis `d` (part frame) up to the spindle: A not above 0 by
/// choice, B in -180..180.
#[must_use]
pub fn angles(d: V) -> (f64, f64) {
    let d = unit(d);
    let a = -d[2].clamp(-1.0, 1.0).acos();
    if a.sin().abs() < 1e-9 {
        return (0.0, 0.0);
    }
    (a.to_degrees(), d[0].atan2(-d[1]).to_degrees())
}


/// The A travel the picker allows, -120..120.
// ponytail: one range for every machine; read it from the machine file's A joint limit when one differs.
const A_TRAVEL: f64 = 120.0;

fn axis_name(d: V) -> String {
    for (k, n) in ["X", "Y", "Z"].iter().enumerate() {
        if d[k].abs() >= SQUARE_DEG.to_radians().cos() {
            return format!("{}{n}", if d[k] > 0.0 { "+" } else { "-" });
        }
    }
    format!("({:.3}, {:.3}, {:.3})", d[0], d[1], d[2])
}

/// Choose the indexes for the scene's part with a square end mill of diameter `dia` sticking out `out` from a holder of
/// diameter `hold`, read every `cell` mm, and say them.
pub fn report(scene: &crate::scene::Scene, dia: f64, hold: f64, out: f64, cell: f64) -> Result<String, String> {
    use crate::scene::Role;
    let wo = *scene.offsets.get(&scene.trunnion).ok_or("the trunnion's work offset is not in the job file")?;
    let pose = |a: f64, b: f64| -> Result<Vec<Xf>, String> { scene.frames(&[0.0, 0.0, 0.0, wo[3] + a, wo[4] + b]) };
    let f0 = pose(0.0, 0.0)?;
    let part_body = scene.bodies.iter().find(|b| b.role == Role::Part).ok_or("no part model: give one with --model path@WCS:part")?;
    let soup = |pick: &dyn Fn(&crate::scene::Body) -> bool| -> Vec<Tri> {
        scene.bodies.iter().filter(|b| pick(b)).flat_map(|b| {
            let x = scene.place(&f0, b);
            b.bvh.tris.iter().map(move |t| [x.apply(t[0]), x.apply(t[1]), x.apply(t[2])])
        }).collect()
    };
    let part = soup(&|b| b.role == Role::Part);
    // Everything that turns with the part stands in the cutter's way; the stock is what is cut.
    let solid = soup(&|b| b.link == part_body.link && b.role != Role::Stock && b.tool.is_none());
    let stock = soup(&|b| b.role == Role::Stock);
    let stock = (!stock.is_empty()).then(|| Bvh::new(stock));
    // The door is on the spindle's side of the column.
    let centre_y = |name: &str| -> Option<f64> {
        let b = scene.bodies.iter().find(|b| b.name == name)?;
        let (lo, hi) = b.bvh.bounds()?;
        Some(scene.place(&f0, b).apply(mul(add(lo, hi), 0.5))[1])
    };
    let door = match (centre_y("spindle"), centre_y("column")) {
        (Some(s), Some(c)) => (s - c).signum(),
        _ => 0.0,
    };
    let r0 = scene.place(&f0, part_body).inv();
    // Program A and B for an axis, A within the travel and only ever tilting the platter toward the door, so the part
    // stays in sight, and B turning the side up: the other side comes round on B, never by tilting A away.
    let toward_door = |(a, b): (f64, f64)| pose(a, b).map_or(f64::NEG_INFINITY, |f| scene.place(&f, part_body).rot(r0.rot([0.0, 0.0, 1.0]))[1] * door);
    let solve = |d: V| -> Option<(f64, f64)> {
        let (a, b) = angles(d);
        let alt = (-a, if b > 0.0 { b - 180.0 } else { b + 180.0 });
        [(a, b), alt].into_iter().find(|&(a, b)| (a + wo[3]).abs() <= A_TRAVEL && (a.abs() < 1e-9 || door == 0.0 || toward_door((a, b)) > 1e-6))
    };
    let started = std::time::Instant::now();
    let cov = cover(&part, &solid, stock.as_ref(), Cutter { r: dia / 2.0, holder_r: hold / 2.0, out }, cell, &|d| solve(d).is_some());
    let mut text = format!(
        "3+2 plan for {}: a D{dia} square end mill in a D{hold} holder, {}, read every {cell} mm ({:.1} s)\n{:.0} mm2 to finish, {:.0} mm2 left as supplied; {}\n",
        part_body.name,
        if out.is_finite() { format!("{out} mm out") } else { "as far out as it needs".to_owned() },
        started.elapsed().as_secs_f64(),
        cov.total,
        cov.supplied,
        if door == 0.0 { "no column in the machine model, so which way is the door is not known: A tilts either way" } else { "A only tilts the platter toward the door, B turns the side up" }
    );
    for (k, ix) in cov.chosen.iter().enumerate() {
        let (a, b) = solve(ix.d).ok_or("a chosen axis is out of travel")?;
        let f = pose(a, b)?;
        let up = scene.place(&f, part_body).rot(r0.rot(ix.d));
        if up[2] < 0.9999 {
            return Err(format!("A{a:.3} B{b:.3} turns the part's {} to ({:.4}, {:.4}, {:.4}), not up: the angle rule does not fit this machine file", axis_name(ix.d), up[0], up[1], up[2]));
        }
        text += &format!(
            "index {}: A{a:.3} B{b:.3}, tool axis {} of the part: floors {:.0} mm2, walls {:.0} mm2, needs {:.1} mm out of the holder ({:.1} for nine tenths of it)\n",
            k + 1,
            axis_name(ix.d),
            ix.floors,
            ix.walls,
            ix.reach,
            ix.reach90
        );
    }
    text += &format!(
        "left: {:.0} mm2 no tilt toward the door turns up (the other operation), {:.0} mm2 slopes and rounds (a ball or the 5-axis), {:.0} mm2 the cutter cannot get to (tighter than it, behind the hold, or past its stick-out)\n",
        cov.down, cov.slopes, cov.blocked
    );
    for (why, n, area, lo, hi) in cov.left.iter().take(10) {
        text += &format!("  {why}, facing {}: {area:.0} mm2, {lo:.1} to {hi:.1} up from the part's lowest point\n", axis_name(*n));
    }
    Ok(text)
}

#[cfg(test)]
#[path = "plan_tests.rs"]
mod tests;
