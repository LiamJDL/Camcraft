//! The stock cut away as the program plays, as one height map per tool axis. A stretch of the program whose tool axis
//! stays within `AXIS_TOL` of its first (a 3+2 side, a level table, or a slice of a turning cut) is a run: in a frame
//! where its tool stands upright, CamCraft's column stock (`Dexel`, a height map with exact flat and ball sweeps) takes
//! every cut of the run down to the lowest the tool reached. Taking metal away commutes, so each run cuts on its own,
//! a few side by side, and the stock on show is the metal the raw stock and every run so far leave: on one lattice in
//! the platter's frame, the largest of their signed heights, meshed by `nets`.
//! Provenance: our own; the height map and its tool sweeps are camcraft-sim's (`stock_sim::Dexel`).

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::{Arc, Mutex};

use camcraft_sim::field_view::DEFAULT_TEXELS;
use camcraft_sim::geo2d::Point2;
use camcraft_sim::geometry::Point3;
use camcraft_sim::stock_sim::{auto_cell, Dexel};

use crate::mesh::{Tri, V};
use crate::nc::{Ax, Kind, Seg};
use crate::nets;
use crate::scene::{Role, Scene};

/// A piece that turns A or B is cut in steps of at most this many degrees of A plus B.
const TURN_STEP: f64 = 1.0;

/// The display lattice's texels: sixteen times the app's default budget, a finer picture of one part's stock.
const TEXELS: f64 = DEFAULT_TEXELS * 16.0;

/// A run's tool axis stays within this many degrees of its first.
const AXIS_TOL: f64 = 2.0;

/// Runs cut side by side.
const SIDE_BY_SIDE: usize = 4;

/// A rotation, by rows.
pub type Rot = [[f64; 3]; 3];

/// Signed heights on the display lattice, metal below zero.
type Field = Vec<f32>;

/// A mesh for the moment asked: run, cuts, the fraction's bits, and the mesh as the caller's `finish` made it.
type Meshed<T> = (usize, usize, u64, Result<T, String>);

fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub(crate) fn turn(r: &Rot, v: V) -> V {
    [dot(r[0], v), dot(r[1], v), dot(r[2], v)]
}

/// The rotation that stands the unit vector `u` up on +Z, about the horizontal line square to both.
pub(crate) fn upright(u: V) -> Rot {
    let (c, s) = (u[2], u[0].hypot(u[1]));
    if s < 1e-12 {
        return if c > 0.0 { [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] } else { [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]] };
    }
    let (kx, ky) = (u[1] / s, -u[0] / s);
    let d = 1.0 - c;
    [[c + d * kx * kx, d * kx * ky, s * ky], [d * kx * ky, c + d * ky * ky, -s * kx], [-s * ky, s * kx, c]]
}

fn p3(v: V) -> Point3 {
    Point3::new(v[0], v[1], v[2])
}

fn bounds(points: impl Iterator<Item = V>) -> (V, V) {
    points.fold(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]), |(lo, hi), p| (std::array::from_fn(|q| lo[q].min(p[q])), std::array::from_fn(|q| hi[q].max(p[q]))))
}

/// One cut of a run, in the run's frame: the tool tip from `a` to `b`.
#[derive(Clone, Copy)]
struct Cut {
    a: V,
    b: V,
    r: f64,
    ball: bool,
}

/// One stretch of the program cut at one tool axis.
struct Run {
    /// The platter's frame into this run's, where the tool stands upright.
    rot: Rot,
    /// The tool axis in the platter's frame, at the run's first cut.
    axis: V,
    /// The run's first cut, in the program's count.
    start: usize,
    cuts: Vec<Cut>,
    /// The raw stock's box in the run's frame.
    lo: V,
    hi: V,
}

/// The display lattice: texel `(i, j, k)` stands at `(origin + (i, j, k) + 0.5) * cell` in the platter's frame, x
/// fastest, then y, then z.
struct Grid {
    origin: [i32; 3],
    dims: [usize; 3],
    cell: f64,
}

impl Grid {
    /// Two texels clear of the box all round.
    fn of(lo: V, hi: V, cell: f64) -> Grid {
        let (a, b) = (lo.map(|v| (v / cell).floor() as i32 - 2), hi.map(|v| (v / cell).floor() as i32 + 2));
        Grid { origin: a, dims: std::array::from_fn(|q| (b[q] - a[q] + 1).max(0) as usize), cell }
    }

    fn len(&self) -> usize {
        self.dims.iter().product()
    }

    /// Coordinate `q` of texels at index `i` on that axis.
    fn at(&self, q: usize, i: usize) -> f64 {
        (f64::from(self.origin[q]) + i as f64 + 0.5) * self.cell
    }

    /// The raw stock's signed heights: each texel's height off the nearest face its column crosses, held to a cell,
    /// below zero inside (an odd count of crossings under it).
    fn raw(&self, stock: &[Tri]) -> Field {
        let [gx, gy, gz] = self.dims;
        let mut hits = vec![Vec::new(); gx * gy];
        // Columns stand a hair off the texel centres, so none runs down a mesh edge.
        let (ex, ey) = (self.cell * 1.234e-6, self.cell * 2.345e-6);
        for t in stock {
            let d = (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[1][1] - t[0][1]) * (t[2][0] - t[0][0]);
            if d.abs() < 1e-12 {
                continue;
            }
            let (lo, hi) = bounds(t.iter().copied());
            let span = |q: usize| {
                let f = |v: f64| v / self.cell - f64::from(self.origin[q]) - 0.5;
                (f(lo[q]).ceil().max(0.0) as usize, (f(hi[q]).floor() + 1.0).clamp(0.0, self.dims[q] as f64) as usize)
            };
            let ((i0, i1), (j0, j1)) = (span(0), span(1));
            for j in j0..j1 {
                for i in i0..i1 {
                    let (x, y) = (self.at(0, i) + ex, self.at(1, j) + ey);
                    let w = |p: V, q: V| ((p[0] - x) * (q[1] - y) - (p[1] - y) * (q[0] - x)) / d;
                    let (u, v) = (w(t[1], t[2]), w(t[2], t[0]));
                    if u >= 0.0 && v >= 0.0 && u + v <= 1.0 {
                        hits[j * gx + i].push(u * t[0][2] + v * t[1][2] + (1.0 - u - v) * t[2][2]);
                    }
                }
            }
        }
        let c = self.cell;
        let mut out = vec![c as f32; self.len()];
        for (n, h) in hits.iter_mut().enumerate() {
            h.sort_by(f64::total_cmp);
            for k in 0..gz {
                let z = self.at(2, k);
                let near = h.iter().map(|v| (v - z).abs()).fold(c, f64::min);
                let inside = h.partition_point(|&v| v < z) % 2 == 1;
                out[k * gx * gy + n] = (if inside { -near } else { near }) as f32;
            }
        }
        out
    }
}

/// What the player cuts, run by run.
pub struct Plan {
    runs: Vec<Run>,
    /// Each piece of motion's cuts, in the program's count: from, to.
    at: Vec<(usize, usize)>,
    /// The stock body in the scene.
    pub body: usize,
    pub cell: f64,
    grid: Grid,
    /// The raw stock on the display lattice.
    raw: Field,
}

impl Plan {
    /// The program's feeds as cuts, run by run.
    pub fn of(scene: &Scene, segs: &[Seg]) -> Result<Plan, String> {
        let model = &scene.machine.model;
        let (head, platter) = (model.tool_part().ok_or("no tool link")?, model.table_part().ok_or("no table link")?);
        let body = scene.bodies.iter().position(|b| b.role == Role::Stock).ok_or("no stock model given (--model ...:stock)")?;
        let b = &scene.bodies[body];
        if b.link != platter {
            return Err("the stock does not ride the platter".into());
        }
        let stock: Vec<Tri> = b.bvh.tris.iter().map(|t| t.map(|v| b.local.apply(v))).collect();
        // The tip and the tool axis in the platter's frame at axis values `p`.
        let pose = |p: &Ax, len: f64| -> Result<(V, V), String> {
            let fr = scene.frames(p)?;
            let back = fr[platter].inv();
            Ok((back.apply(fr[head].apply([0.0, 0.0, -len])), back.rot(fr[head].rot([0.0, 0.0, 1.0]))))
        };
        let cos_tol = AXIS_TOL.to_radians().cos();
        let (mut runs, mut at, mut total): (Vec<Run>, Vec<(usize, usize)>, usize) = (Vec::new(), Vec::with_capacity(segs.len()), 0);
        for g in segs {
            let from = total;
            if let Some(&(r, ball)) = scene.cutters.get(&g.tool).filter(|_| g.kind == Kind::Feed) {
                let len = scene.lengths.get(&g.tool).copied().unwrap_or(0.0);
                let n = (((g.b[3] - g.a[3]).abs() + (g.b[4] - g.a[4]).abs()) / TURN_STEP).ceil().max(1.0) as usize;
                let poses = (0..=n)
                    .map(|k| pose(&std::array::from_fn(|q| g.a[q] + (g.b[q] - g.a[q]) * k as f64 / n as f64), len))
                    .collect::<Result<Vec<_>, _>>()?;
                for w in poses.windows(2) {
                    let ((ta, xa), (tb, _)) = (w[0], w[1]);
                    if ta == tb {
                        continue;
                    }
                    if runs.last().is_none_or(|run| dot(run.axis, xa) < cos_tol) {
                        runs.push(Run { rot: upright(xa), axis: xa, start: total, cuts: Vec::new(), lo: [0.0; 3], hi: [0.0; 3] });
                    }
                    let Some(run) = runs.last_mut() else { continue };
                    run.cuts.push(Cut { a: turn(&run.rot, ta), b: turn(&run.rot, tb), r, ball });
                    total += 1;
                }
            }
            at.push((from, total));
        }
        if runs.is_empty() {
            return Err("the program has no feed with a known cutter".into());
        }
        let (lo, hi) = bounds(stock.iter().flatten().copied());
        let size: V = std::array::from_fn(|q| hi[q] - lo[q]);
        if !size.iter().all(|s| *s > 0.0) {
            return Err("the stock model is empty or flat".into());
        }
        for run in &mut runs {
            (run.lo, run.hi) = bounds(stock.iter().flatten().map(|p| turn(&run.rot, *p)));
        }
        let min_r = runs.iter().flat_map(|r| &r.cuts).map(|c| c.r).fold(f64::INFINITY, f64::min);
        let cell = auto_cell(if min_r.is_finite() { min_r } else { 1.0 }, size[0], size[1]).max((size[0] * size[1] * size[2] / TEXELS).cbrt());
        let grid = Grid::of(lo, hi, cell);
        let raw = grid.raw(&stock);
        Ok(Plan { runs, at, body, cell, grid, raw })
    }

    /// One line on how the stock is cut.
    #[must_use]
    pub fn describe(&self) -> String {
        let cuts: usize = self.runs.iter().map(|r| r.cuts.len()).sum();
        format!("stock: {cuts} cutting moves at {} tool axes, display cell {:.2} mm", self.runs.len(), self.cell)
    }

    /// The run, the cuts of it done and the fraction of the next, when piece `i` is `frac` done.
    #[must_use]
    pub fn moves_at(&self, i: usize, frac: f64) -> (usize, usize, f64) {
        let (a, b) = self.at.get(i).copied().unwrap_or((0, 0));
        let x = a as f64 + frac.clamp(0.0, 1.0) * (b - a) as f64;
        let m = x.floor() as usize;
        let r = self.runs.partition_point(|r| r.start <= m).saturating_sub(1);
        (r, m - self.runs[r].start.min(m), x.fract())
    }

    /// Run `j`'s column stock, uncut: its box in the run's frame, every column standing over the stock.
    fn fresh(&self, j: usize) -> Result<Dexel, String> {
        let (lo, hi, c) = (self.runs[j].lo, self.runs[j].hi, self.cell / 2.0);
        Dexel::block(lo[0] - c, lo[1] - c, hi[0] + c, hi[1] + c, hi[2] + c, c).map_err(|e| format!("run {j}: {e}"))
    }

    /// Cuts run `j`'s cuts `from..to` into `d`, and `frac` of the one after.
    fn cut(&self, j: usize, d: &mut Dexel, from: usize, to: usize, frac: f64) {
        let one = |d: &mut Dexel, c: &Cut, f: f64| {
            let b: V = std::array::from_fn(|q| c.a[q] + (c.b[q] - c.a[q]) * f);
            if c.ball {
                // The ball's centre rides a radius over the tip.
                d.cut_ball(p3([c.a[0], c.a[1], c.a[2] + c.r]), p3([b[0], b[1], b[2] + c.r]), c.r);
            } else {
                d.cut_chord(p3(c.a), p3(b), c.r);
            }
        };
        let cuts = &self.runs[j].cuts;
        cuts[from.min(to)..to.min(cuts.len())].iter().for_each(|c| one(d, c, 1.0));
        if let Some(c) = cuts.get(to).filter(|_| frac > 0.0) {
            one(d, c, frac);
        }
    }

    /// Raises `out` to each texel's height over run `j`'s floor in `d`, turned into the run's frame and held to a cell:
    /// over the floor is air.
    fn fold(&self, j: usize, d: &Dexel, out: &mut [f32]) {
        let (rot, g, c) = (&self.runs[j].rot, &self.grid, self.grid.cell);
        let [gx, gy, _] = g.dims;
        for (n, o) in out.iter_mut().enumerate() {
            let q = turn(rot, [g.at(0, n % gx), g.at(1, n / gx % gy), g.at(2, n / (gx * gy))]);
            if let Some(k) = d.col(Point2::new(q[0], q[1])) {
                *o = o.max((q[2] - d.top_at(k)).clamp(-c, c) as f32);
            }
        }
    }

    /// Runs `0..n` cut whole, a few side by side.
    fn fulls(&self, n: usize) -> Result<Vec<Dexel>, String> {
        let (next, done) = (AtomicUsize::new(0), Mutex::new(Vec::new()));
        std::thread::scope(|s| {
            for _ in 0..SIDE_BY_SIDE.min(n) {
                s.spawn(|| loop {
                    let j = next.fetch_add(1, Ordering::Relaxed);
                    if j >= n {
                        break;
                    }
                    let d = self.fresh(j).map(|mut d| {
                        self.cut(j, &mut d, 0, self.runs[j].cuts.len(), 0.0);
                        d
                    });
                    if let Ok(mut g) = done.lock() {
                        g.push((j, d));
                    }
                });
            }
        });
        let mut v = done.into_inner().map_err(|_| "a stock run stopped".to_string())?;
        v.sort_by_key(|x| x.0);
        v.into_iter().map(|x| x.1).collect()
    }

    /// The raw stock as the runs of `fulls` leave it.
    fn base(&self, fulls: &[Dexel]) -> Field {
        let mut b = self.raw.clone();
        fulls.iter().enumerate().for_each(|(j, d)| self.fold(j, d, &mut b));
        b
    }

    fn surface(&self, f: &[f32]) -> Vec<Tri> {
        nets::surface(f, self.grid.dims, self.grid.origin, self.grid.cell)
    }
}

/// The stock cut to `k` cuts of run `run`, here and now (the picture route), in the platter's frame.
pub fn cut_to(plan: &Plan, run: usize, k: usize) -> Result<Vec<Tri>, String> {
    let mut f = plan.base(&plan.fulls(run)?);
    let mut d = plan.fresh(run)?;
    plan.cut(run, &mut d, 0, k, 0.0);
    plan.fold(run, &d, &mut f);
    Ok(plan.surface(&f))
}

/// The stock thread: every run cut whole once, then the newest moment asked for, on the metal the runs before it left,
/// each mesh handed through `finish`.
fn serve<T>(plan: &Plan, asks: &Receiver<(usize, usize, f64)>, done: &Sender<Meshed<T>>, finish: &dyn Fn(Vec<Tri>) -> T) {
    let fulls = match plan.fulls(plan.runs.len() - 1) {
        Ok(f) => f,
        Err(e) => {
            let _ = done.send((usize::MAX, 0, 0, Err(e)));
            return;
        }
    };
    // The base for one run; the run being played, its cuts done and its column stock.
    let mut base: Option<(usize, Field)> = None;
    let mut cur: Option<(usize, usize, Dexel)> = None;
    while let Ok(mut ask) = asks.recv() {
        while let Ok(newer) = asks.try_recv() {
            ask = newer;
        }
        let (r, k, frac) = ask;
        if base.as_ref().is_none_or(|b| b.0 != r) {
            base = Some((r, plan.base(&fulls[..r])));
        }
        let Some((_, b)) = &base else { continue };
        let mut mesh = || {
            let (from, mut d) = match cur.take() {
                Some((j, at, d)) if j == r && at <= k => (at, d),
                _ => (0, plan.fresh(r)?),
            };
            plan.cut(r, &mut d, from, k, 0.0);
            let mut f = b.clone();
            if frac > 0.0 {
                let mut p = d.clone();
                plan.cut(r, &mut p, k, k, frac);
                plan.fold(r, &p, &mut f);
            } else {
                plan.fold(r, &d, &mut f);
            }
            cur = Some((r, k, d));
            Ok(plan.surface(&f))
        };
        if done.send((r, k, frac.to_bits(), mesh().map(finish))).is_err() {
            return;
        }
    }
}

/// The stock thread, live: ask for a moment, take the newest mesh when it is ready.
pub struct Live<T = Vec<Tri>> {
    asks: Sender<(usize, usize, f64)>,
    meshes: Receiver<Meshed<T>>,
    asked: (usize, usize, u64),
    shown: (usize, usize, u64),
}

impl<T: Send + 'static> Live<T> {
    /// The thread started on `plan`; each mesh it makes, in the platter's frame, comes back as `finish` makes it (on
    /// the thread, so the work it does costs the caller nothing).
    pub fn start(plan: Arc<Plan>, finish: impl Fn(Vec<Tri>) -> T + Send + 'static) -> Result<Live<T>, String> {
        let (asks, rx) = channel();
        let (done, meshes) = channel();
        std::thread::Builder::new().name("stock".into()).spawn(move || serve(&plan, &rx, &done, &finish)).map_err(|e| format!("stock: {e}"))?;
        Ok(Live { asks, meshes, asked: (usize::MAX, 0, 0), shown: (usize::MAX, 0, 0) })
    }

    /// Ask for run `run` cut to `k` cuts and `frac` of the next.
    pub fn ask(&mut self, run: usize, k: usize, frac: f64) {
        let key = (run, k, frac.to_bits());
        if key != self.asked {
            self.asked = key;
            let _ = self.asks.send((run, k, frac));
        }
    }

    /// The newest mesh, as `finish` made it, if one is ready; a failure by name.
    pub fn poll(&mut self) -> Option<Result<T, String>> {
        let mut last = None;
        while let Ok((r, k, f, m)) = self.meshes.try_recv() {
            self.shown = (r, k, f);
            last = Some(m);
        }
        last
    }

    /// The picture shows the moment last asked for.
    #[must_use]
    pub fn settled(&self) -> bool {
        self.shown == self.asked
    }
}

#[cfg(test)]
#[path = "stock_tests.rs"]
mod tests;
