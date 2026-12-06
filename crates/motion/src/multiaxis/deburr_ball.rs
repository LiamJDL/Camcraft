//! Multi-axis Deburr with a ball end mill (#5602).
//!
//! The ball's centre rides `r` off each chamfer plane, `C = e + s o1 + r n`,
//! and the tip stands `r` back along the axis. A ball swept on that line
//! leaves a cylinder of radius `r` touching the plane along it, so every
//! axis cuts the same chamfer and the axis is free to turn - at most
//! [`BALL_TURN_DEG`] a move - wherever the flutes, the shank, the holder or
//! the spindle would meet the part. An admitted axis keeps the cut arc
//! (`acos((r - depth) / r)` either side of the contact) off the ball's
//! point and under its equator. Our own geometry.

use crate::cl::{BreakFrame, BreakProfile, EdgeBreak, EdgeBreakVolume, MoveKind, PathBuilder, Toolpath};
use crate::finishing3d::{crease, seg_tri, DeburrEdges, DeburrParams, UnreachableEdges};
use crate::geometry::{Point3, Triangle};
use crate::machining2d::GenError;

use super::avoid::{shank_hits_at, Shank};
use super::deburr_axis::{kept, pair, AxisDeburrParams, Kept, BALL_TURN_DEG};
use super::deburr_clear::{self, planes};
use super::deburr_pose::{add, dot, scale, sub, unit, Cross};
use super::facet_clip::{clip, intersection, Plane};

/// The least axis lift, as the cone's.
const MIN_UP: f64 = 1e-3;
/// The least angle from the ball's point to the cut arc, degrees: the
/// point turns at no speed.
const TIP_CLEAR_DEG: f64 = 15.0;
/// Rings searched round a blocked axis, degrees, and the steps round each.
const RINGS_DEG: [f64; 13] = [0.5, 1.0, 2.0, 3.0, 5.0, 8.0, 12.0, 18.0, 25.0, 35.0, 50.0, 70.0, 85.0];
const RING_STEPS: usize = 16;
/// The most the axis turns between two stations of one piece, degrees;
/// past it the piece ends and the next one starts from the air.
const STEP_TURN_DEG: f64 = 12.0;
/// Bisections back toward the natural axis.
const REFINE: usize = 12;
/// The longest centre-path step between stations, mm.
const STATION_MM: f64 = 1.0;
/// The most a band point moves while one checked piece holds the axis, mm.
const TURN_GAP: f64 = 0.1;
/// The clearance every band keeps, mm.
const PAD: f64 = 0.01;
/// The cut wedge's growth, and the ball's allowed graze, mm.
const TOL: f64 = 1e-7;
const GRAZE: f64 = 1e-4;
/// The way in and out starts this far past the edge along the normal, mm.
const LEAD: f64 = 2.0;
/// The column verdict looks along a move this often, mm.
const COLUMN_MM: f64 = 0.25;

/// Steel from `lo` to `hi` along the axis from the ball's centre, of
/// radius `r`; `rho` is its farthest point from the centre.
#[derive(Clone, Copy)]
struct Band {
    lo: f64,
    hi: f64,
    r: f64,
    rho: f64,
    cutting: bool,
}

impl Band {
    fn new((lo, hi, r): (f64, f64, f64), ball: f64, cutting: bool) -> Self {
        let far = (lo - ball).abs().max((hi - ball).abs());
        Band { lo: lo - ball, hi: hi - ball, r, rho: far.hypot(r), cutting }
    }
}

/// One edge segment of a pass: its run points, plane, whole edge, the
/// centre's offset from the edge and the natural axis.
struct Seg {
    p: Point3,
    q: Point3,
    cr: Cross,
    e: (Point3, Point3),
    off: Point3,
    nat: Point3,
}

impl Seg {
    fn at(&self, t: f64) -> Point3 {
        add(lerp(self.p, self.q, t), self.off)
    }
}

/// A point of the centre path and the plane(s) it rides: two where the
/// path turns from one segment to the next.
#[derive(Clone)]
struct Station {
    c: Point3,
    crs: Vec<Cross>,
    nats: Vec<Point3>,
    n: Point3,
    nat: Point3,
    lead: f64,
    e: Point3,
    seg: usize,
    joint: bool,
}

impl Station {
    fn new(c: Point3, sg: &Seg, e: Point3, seg: usize, sk: f64) -> Self {
        let mut st = Station { c, crs: Vec::new(), nats: Vec::new(), n: sg.cr.n, nat: sg.nat, lead: 0.0, e, seg, joint: false };
        st.join(sg, sk);
        st
    }

    fn join(&mut self, sg: &Seg, sk: f64) {
        self.crs.push(sg.cr);
        self.nats.push(sg.nat);
        self.n = unit(self.crs.iter().fold(Point3::ZERO, |s, c| add(s, c.n))).unwrap_or(sg.cr.n);
        self.nat = unit(self.nats.iter().fold(Point3::ZERO, |s, a| add(s, *a))).unwrap_or(sg.nat);
        self.lead = self.crs.iter().map(|c| c.depth(sk)).fold(0.0, f64::max) + LEAD;
    }
}

/// One pass's judge: the part, the tool's steel, and the wedges the
/// pass may cut.
struct Ride<'a> {
    facets: &'a [Triangle],
    boxes: Vec<[f64; 6]>,
    bands: Vec<Band>,
    /// The tool's shank and holder for the verifier's column law.
    column: Option<Shank>,
    r: f64,
    reach: f64,
    bottom: f64,
    max_tilt: f64,
    sk: f64,
    regions: Vec<([f64; 6], Vec<Plane>)>,
}

impl Ride<'_> {
    /// The cut arc clear of the ball's point and under its equator on
    /// every plane, the axis up and inside the max tilt.
    fn admits(&self, st: &Station, a: Point3) -> bool {
        a.z >= MIN_UP
            && deg(a, st.nat) <= self.max_tilt
            && st.crs.iter().all(|cr| {
                let arc = ((self.r - cr.depth(self.sk)) / self.r).clamp(-1.0, 1.0).acos().to_degrees();
                let lam = deg(a, cr.n);
                lam - arc >= TIP_CLEAR_DEG && lam + arc <= 90.0
            })
    }

    /// The facets near the centre's move `c0 -> c1`, less the pass's cut
    /// wedges when `exempt`.
    fn near(&self, c0: Point3, c1: Point3, exempt: bool) -> Vec<Vec<Point3>> {
        let (lo, hi) = span(c0, c1, self.reach);
        let regions: Vec<&[Plane]> =
            if exempt { self.regions.iter().filter(|(b, _)| meets(b, lo, hi)).map(|(_, pl)| pl.as_slice()).collect() } else { Vec::new() };
        let mut out = Vec::new();
        for (f, b) in self.facets.iter().zip(&self.boxes) {
            if meets(b, lo, hi) {
                let mut ps = vec![vec![f.a, f.b, f.c]];
                for pl in &regions {
                    ps = ps.into_iter().flat_map(|p| outside(p, pl)).collect();
                }
                out.extend(ps);
            }
        }
        out
    }

    /// The ball and the floor while the centre moves `c0 -> c1`: the
    /// ball turns with no axis, so every axis shares this answer.
    fn moved(&self, near: &[Vec<Point3>], c0: Point3, c1: Point3) -> bool {
        c0.z.min(c1.z) - self.r >= self.bottom
            && near.iter().all(|pc| (1..pc.len() - 1).all(|i| seg_tri(c0, c1, &Triangle::new(pc[0], pc[i], pc[i + 1])) >= self.r - GRAZE))
    }

    /// The whole tool clear while the centre moves `c0 -> c1` and the
    /// axis turns `a0 -> a1`: the ball and flutes against `near`, the
    /// steel against every facet, nothing under the bottom.
    fn clear(&self, near: &[Vec<Point3>], (c0, a0): (Point3, Point3), (c1, a1): (Point3, Point3)) -> bool {
        self.moved(near, c0, c1) && self.bands_clear(near, (c0, a0), (c1, a1))
    }

    /// Each band in pieces that hold one axis, each piece's outer
    /// polyhedron swept along its stretch of the move and grown by the
    /// most the turn moves the band inside it. Every band's last piece
    /// goes first: a blocked end pose refuses before a sweep is walked.
    fn bands_clear(&self, near: &[Vec<Point3>], (c0, a0): (Point3, Point3), (c1, a1): (Point3, Point3)) -> bool {
        let turn = dot(a0, a1).clamp(-1.0, 1.0).acos();
        if turn > 179f64.to_radians() {
            return false;
        }
        let np = |b: &Band| ((b.rho * turn / TURN_GAP).ceil() as usize).max(1);
        let piece = |b: &Band, j: usize| {
            let np = np(b);
            let grow = b.rho * turn / np as f64 + PAD;
            let (f0, f1) = (j as f64 / np as f64, (j + 1) as f64 / np as f64);
            let a = slerp(a0, a1, f0);
            let (cs, ce) = (lerp(c0, c1, f0), lerp(c0, c1, f1));
            let low = (b.lo * a.z).min(b.hi * a.z) - b.r * (1.0 - a.z * a.z).max(0.0).sqrt();
            if cs.z.min(ce.z) + low - grow < self.bottom {
                return false;
            }
            let (v, side) = frame(a);
            let mut pl = planes((cs, ce), a, v, side, b.lo, b.hi, b.r, 0.0);
            for q in &mut pl {
                q.d += grow;
            }
            if b.cutting {
                near.iter().all(|pc| clip(pc.clone(), &pl).is_some_and(|q| q.is_empty()))
            } else {
                let (lo, hi) = band_box((cs, ce), a, b, grow);
                // ponytail: linear facet scan, add a BVH if big meshes run slow.
                self.facets.iter().zip(&self.boxes).all(|(f, bx)| !meets(bx, lo, hi) || intersection(f, &pl).is_some_and(|q| q.is_empty()))
            }
        };
        self.bands.iter().all(|b| piece(b, np(b) - 1)) && self.bands.iter().all(|b| (0..np(b) - 1).all(|j| piece(b, j)))
    }

    /// The verifier's column verdict on the shank and holder (law (c),
    /// `avoid::shank_hits_at`), kept as the cone keeps it so the post
    /// holds no pose verify convicts: along the move every quarter
    /// millimetre (64 looks at most) and every half degree of turn,
    /// past its start, which was judged when it was posed.
    fn columns(&self, (c0, a0): (Point3, Point3), (c1, a1): (Point3, Point3)) -> bool {
        let Some(sh) = &self.column else {
            return true;
        };
        let k = ((dist(c0, c1) / COLUMN_MM).ceil() as usize).min(64).max((deg(a0, a1) / BALL_TURN_DEG).ceil() as usize).max(1);
        (1..=k).all(|j| {
            let f = j as f64 / k as f64;
            !shank_hits_at(lerp(c0, c1, f), arr(slerp(a0, a1, f)), self.r, sh, self.facets, &self.boxes)
        })
    }

    /// The axis at `st`: the natural one if clear, else the nearest clear
    /// admitted axis to the last one within a step's turn, else a fresh
    /// start from the air (`true`), each brought back toward the natural
    /// axis as far as it stays clear. `Err` says whether any was admitted.
    fn pose(&self, st: &Station, prev: Option<(Point3, Point3)>) -> Result<(Point3, bool), bool> {
        let mut seen = false;
        if let Some((pc, pa)) = prev {
            let near = self.near(pc, st.c, true);
            let moved = self.moved(&near, pc, st.c);
            let ok = |a: Point3| self.admits(st, a) && moved && self.columns((pc, pa), (st.c, a)) && self.bands_clear(&near, (pc, pa), (st.c, a));
            let cands = [st.nat, pa].into_iter().chain(rings(pa, st, STEP_TURN_DEG));
            if let Some(a) = self.first(st, cands, &ok, &mut seen) {
                return Ok((a, false));
            }
        }
        let near = self.near(st.c, st.c, true);
        let moved = self.moved(&near, st.c, st.c);
        let ok = |a: Point3| self.admits(st, a) && moved && self.columns((st.c, a), (st.c, a)) && self.bands_clear(&near, (st.c, a), (st.c, a));
        let cands = std::iter::once(st.nat).chain(rings(st.nat, st, 90.0));
        self.first(st, cands, &ok, &mut seen).map(|a| (a, prev.is_some())).ok_or(seen)
    }

    /// The first clear admitted candidate, turned back toward the
    /// natural axis by bisection.
    fn first(&self, st: &Station, cands: impl Iterator<Item = Point3>, ok: &dyn Fn(Point3) -> bool, seen: &mut bool) -> Option<Point3> {
        for a in cands {
            if !self.admits(st, a) {
                continue;
            }
            *seen = true;
            if !ok(a) {
                continue;
            }
            if a == st.nat {
                return Some(a);
            }
            let (mut lo, mut hi) = (0.0, 1.0);
            for _ in 0..REFINE {
                let mid = 0.5 * (lo + hi);
                if ok(slerp(a, st.nat, mid)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            return Some(slerp(a, st.nat, lo));
        }
        None
    }

    /// The way in and out at `st`: down the axis from the air height to
    /// `lead` past the edge, judged on the raw facets, then along the
    /// normal to the station.
    fn ends_ok(&self, st: &Station, a: Point3, air_z: f64, clearance_z: f64) -> bool {
        let e = add(st.c, scale(st.n, st.lead));
        let tip = sub(e, scale(a, self.r));
        let lift = |z| deburr_clear::above(tip, arr(a), z, 2.0 * self.r);
        let (Some(top), Some(_)) = (lift(air_z), lift(clearance_z)) else {
            return false;
        };
        let ctop = add(top, scale(a, self.r));
        self.columns((ctop, a), (e, a))
            && self.columns((e, a), (st.c, a))
            && self.clear(&self.near(ctop, e, false), (ctop, a), (e, a))
            && self.clear(&self.near(e, st.c, true), (e, a), (st.c, a))
    }
}

/// The ball ride: each kept run, pass by pass, posed station by station,
/// in and out where the whole tool is clear.
pub(super) fn ride(facets: &[Triangle], p: &AxisDeburrParams, bands: &[(f64, f64, f64)], edges: &DeburrEdges<'_>) -> Result<Toolpath, GenError> {
    let b0 = &p.base;
    let r = 0.5 * p.tool_diameter;
    let steel: Vec<(f64, f64, f64)> = if bands.is_empty() {
        p.shank.as_ref().map_or_else(Vec::new, |s| {
            let top = s.flute_len + s.shank_len;
            vec![(s.flute_len, top, s.shank_r), (top, top + s.holder_len, s.holder_r)]
        })
    } else {
        bands.to_vec()
    };
    let steel: Vec<_> = steel.into_iter().filter(|&(lo, hi, rr)| hi > lo && rr > 0.0).collect();
    // The flutes run from the ball up to the first steel band.
    let mut all: Vec<Band> =
        steel.iter().map(|s| s.0).reduce(f64::min).filter(|&lo| lo > r).map(|lo| Band::new((r, lo, r), r, true)).into_iter().collect();
    all.extend(steel.iter().map(|&s| Band::new(s, r, false)));
    let sky = facets.iter().flat_map(|f| [f.a.z, f.b.z, f.c.z]).fold(f64::NEG_INFINITY, f64::max);
    let air_z = sky + all.iter().map(|b| b.r).fold(r, f64::max) + 1.0;
    if b0.clearance_z <= air_z {
        return Err(GenError::Invalid(format!(
            "multi-axis deburr: clearance must be above {air_z} mm to keep the whole tool clear during axis turns"
        )));
    }
    let Kept { filter, w, book, runs, skipped } = kept(facets, b0, edges)?;
    let lean = (p.lead_deg - p.lag_deg).to_radians();
    let reach = all.iter().filter(|b| b.cutting).map(|b| b.rho).fold(r, f64::max) + 1.0;
    let boxes = facets.iter().map(|f| bounds(&[f.a, f.b, f.c])).collect();
    // The column law reads the tool's shank and holder; each band wider
    // than the ball keeps PAD, as the bands do, so the moves between its
    // looks stay inside the verdict.
    let pad = |x: f64| if x > r { x + PAD } else { x };
    let column = p.shank.map(|s| Shank { shank_r: pad(s.shank_r), holder_r: pad(s.holder_r), ..s });
    let mut ride = Ride { facets, boxes, bands: all, column, r, reach, bottom: b0.bottom_z, max_tilt: p.max_tilt_deg, sk: 0.0, regions: Vec::new() };
    let (mut no_pose, mut blocked) = (0usize, 0usize);
    let (mut cut, mut breaks, mut reached) = (Vec::new(), Vec::new(), (f64::INFINITY, f64::NEG_INFINITY));
    for run in &runs {
        let mut raw: Vec<_> = run
            .windows(2)
            .filter_map(|s| {
                let &(cr, sb, e0, e1) = book.get(&pair(crease::vkey(s[0], w), crease::vkey(s[1], w)))?;
                Some((s[0], s[1], cr, sb, (e0, e1), unit(sub(s[1], s[0]))?))
            })
            .collect();
        let Some(&(.., s, _, _)) = raw.first() else {
            continue;
        };
        let closed = raw.len() > 2 && crease::vkey(run[0], w) == crease::vkey(run[run.len() - 1], w);
        if closed {
            // A loop starts where its natural axis stands steepest.
            let up = |i: usize| natural(&raw[i].2, raw[i].5, lean).z;
            let k = (0..raw.len()).max_by(|&i, &j| up(i).total_cmp(&up(j))).unwrap_or(0);
            raw.rotate_left(k);
        }
        let passes: Vec<f64> = b0.sizing.pass_setbacks(s).collect();
        for (i, &sk) in passes.iter().enumerate() {
            let segs: Vec<Seg> = raw
                .iter()
                .map(|&(p0, q0, cr, _, e, t)| Seg { p: p0, q: q0, cr, e, off: add(scale(cr.o1, sk), scale(cr.n, r)), nat: natural(&cr, t, lean) })
                .collect();
            let (stations, joints) = centre_path(&segs, closed, r, sk);
            ride.sk = sk;
            ride.regions = segs
                .iter()
                .filter_map(|sg| prism(&sg.cr, sg.e, sk))
                .chain(joints.iter().filter_map(|&k| {
                    let (v, (ja, jb), (ka, kb)) = (segs[k].p, legs(&segs[(k + segs.len() - 1) % segs.len()].cr), legs(&segs[k].cr));
                    hull(&[v, add(v, scale(ja, sk)), add(v, scale(jb, sk)), add(v, scale(ka, sk)), add(v, scale(kb, sk))])
                }))
                .collect();
            let mut posed: Vec<Vec<(Station, Point3)>> = Vec::new();
            for piece in stations {
                let mut cur: Vec<(Station, Point3)> = Vec::new();
                for st in piece {
                    let prev = cur.last().map(|(s, a)| (s.c, *a));
                    match ride.pose(&st, prev) {
                        Ok((a, restart)) => {
                            if restart {
                                posed.extend((!cur.is_empty()).then(|| std::mem::take(&mut cur)));
                            }
                            cur.push((st, a));
                        }
                        Err(seen) => {
                            *(if seen { &mut blocked } else { &mut no_pose }) += 1;
                            posed.extend((!cur.is_empty()).then(|| std::mem::take(&mut cur)));
                        }
                    }
                }
                posed.extend((!cur.is_empty()).then_some(cur));
            }
            for mut pc in posed {
                while pc.len() > 1 && !ride.ends_ok(&pc[0].0, pc[0].1, air_z, b0.clearance_z) {
                    pc.remove(0);
                    blocked += 1;
                }
                while pc.len() > 1 {
                    let k = pc.len() - 1;
                    if ride.ends_ok(&pc[k].0, pc[k].1, air_z, b0.clearance_z) {
                        break;
                    }
                    pc.pop();
                    blocked += 1;
                }
                if pc.len() < 2 {
                    blocked += pc.len();
                    continue;
                }
                if i + 1 == passes.len() {
                    breaks.push(declared(&pc, &segs, s, r));
                    for x in pc.iter().flat_map(|(st, _)| &st.crs).map(|cr| leg_reach(cr, s, r)) {
                        reached = (reached.0.min(x), reached.1.max(x));
                    }
                }
                cut.push(pc);
            }
        }
    }

    let unreachable = no_pose + blocked;
    if unreachable > 0 && b0.unreachable == UnreachableEdges::Refuse {
        return Err(GenError::Invalid(format!(
            "multi-axis deburr: {unreachable} ball stations have no clear pose ({no_pose} outside the max tilt or the ball's cutting band; {blocked} where the ball, flutes, shank, holder or spindle meet the part, cross the bottom window or have no clear way in or out), and Unreachable edges is set to Refuse; raise Max tilt, use a longer tool, or set it to Skip with note"
        )));
    }
    if cut.is_empty() {
        if let Some(why) = filter.empty() {
            return Err(why);
        }
        return Err(GenError::Empty(format!(
            "multi-axis deburr found no edge it can break inside the programmed window ({unreachable} ball stations have no clear pose) - an exposed edge is an open mesh's rim or a convex crease"
        )));
    }
    let mut b = PathBuilder::approached(Point3::new(0.0, 0.0, b0.clearance_z));
    for (n, what) in skipped.into_iter().chain([
        (no_pose, "ball stations have no pose inside the max tilt or the ball's cutting band and were skipped"),
        (blocked, "ball stations where the ball, flutes, shank, holder or spindle meet the part, cross the bottom window or have no clear way in or out were skipped"),
    ]) {
        if n > 0 {
            b.note(format!("multi-axis deburr: {n} {what}"));
        }
    }
    for note in filter.notes() {
        b.note(note);
    }
    if reached.0 <= reached.1 {
        let (lo, hi) = (format!("{:.3}", reached.0), format!("{:.3}", reached.1));
        let span = if lo == hi { lo } else { format!("{lo} to {hi}") };
        b.note(format!("multi-axis deburr: the ball leaves each break as an R{r} arc, reaching {span} of the chamfer's leg along each face"));
    }
    for pc in &cut {
        emit(&mut b, pc, r, b0, air_z)?;
    }
    let mut path = b.finish();
    if !path.all_finite() {
        return Err(GenError::Invalid("multi-axis deburr path left the finite horizon".into()));
    }
    path.breaks = breaks.into_iter().flatten().filter(EdgeBreak::is_sane).collect();
    Ok(path)
}

/// The pass's centre path: each segment's centre line, joined to the
/// next where it continues it or meets it within `r` of both ends, cut
/// into stations; a new piece where they do not meet. Also the segments
/// whose joint before them is joined.
fn centre_path(segs: &[Seg], closed: bool, r: f64, sk: f64) -> (Vec<Vec<Station>>, Vec<usize>) {
    let n = segs.len();
    let (mut t0, mut t1, mut joined) = (vec![0.0; n], vec![1.0; n], vec![false; n]);
    // A loop's closing joint goes first, so the others see its trims.
    for k in usize::from(!closed)..n {
        let j = (k + n - 1) % n;
        if let Some((ta, tb)) = meet(&segs[j], &segs[k], t0[j], t1[k], r) {
            (t1[j], t0[k], joined[k]) = (ta, tb, true);
        }
    }
    let mut pieces: Vec<Vec<Station>> = vec![Vec::new()];
    for (k, sg) in segs.iter().enumerate() {
        if k > 0 && !joined[k] {
            pieces.push(Vec::new());
        }
        let cur = pieces.last_mut().expect("a piece");
        let (ta, tb) = (t0[k], t1[k]);
        let m = ((dist(sg.at(ta), sg.at(tb)) / STATION_MM).ceil() as usize).max(1);
        for i in 0..=m {
            let t = if i == m { tb } else { ta + (tb - ta) * i as f64 / m as f64 };
            if i == 0 && k > 0 && joined[k] && let Some(last) = cur.last_mut() {
                last.join(sg, sk);
                (last.e, last.seg, last.joint) = (sg.p, k, true);
                continue;
            }
            let mut st = Station::new(sg.at(t), sg, lerp(sg.p, sg.q, t.clamp(0.0, 1.0)), k, sk);
            if closed && joined[0] && ((k == 0 && i == 0) || (k == n - 1 && i == m)) {
                st.join(&segs[if k == 0 { n - 1 } else { 0 }], sk);
                (st.e, st.seg, st.joint) = (segs[0].p, 0, true);
            }
            cur.push(st);
        }
    }
    (pieces, (0..n).filter(|&k| joined[k]).collect())
}

/// Where the centre lines of `a` and then `b` join: their own ends when
/// the offsets agree, else the lines' crossing within `r` of both ends
/// that leaves each segment some length.
fn meet(a: &Seg, b: &Seg, a_t0: f64, b_t1: f64, r: f64) -> Option<(f64, f64)> {
    if dist(a.q, b.p) > 1e-9 {
        return None;
    }
    if dist(a.off, b.off) < 1e-6 {
        return Some((1.0, 0.0));
    }
    let (d1, d2, w0) = (sub(a.q, a.p), sub(b.q, b.p), sub(a.at(0.0), b.at(0.0)));
    let (aa, bb, cc, dd, ee) = (dot(d1, d1), dot(d1, d2), dot(d2, d2), dot(d1, w0), dot(d2, w0));
    let den = aa * cc - bb * bb;
    if den <= 1e-12 * aa * cc {
        return None;
    }
    let (s, u) = ((bb * ee - cc * dd) / den, (aa * ee - bb * dd) / den);
    (dist(a.at(s), b.at(u)) <= 1e-6 && dist(a.at(s), a.at(1.0)) <= r && dist(b.at(u), b.at(0.0)) <= r && s > a_t0 + 1e-9 && u < b_t1 - 1e-9)
        .then_some((s, u))
}

/// Candidate axes on rings round `base` out to `cap` degrees, each ring
/// nearest the natural axis first, then nearest the chamfer normal.
fn rings(base: Point3, st: &Station, cap: f64) -> impl Iterator<Item = Point3> + '_ {
    let (v, side) = frame(base);
    let key = move |a: &Point3| deg(*a, st.nat) + 1e-3 * deg(*a, st.n);
    RINGS_DEG.into_iter().filter(move |&d| d <= cap).flat_map(move |d| {
        let (s, c) = d.to_radians().sin_cos();
        let mut ring: Vec<Point3> = (0..RING_STEPS)
            .filter_map(|k| {
                let psi = std::f64::consts::TAU * k as f64 / RING_STEPS as f64;
                unit(add(scale(base, c), scale(add(scale(v, psi.cos()), scale(side, psi.sin())), s)))
            })
            .collect();
        ring.sort_by(|x, y| key(x).total_cmp(&key(y)));
        ring
    })
}

/// The axis that puts the cut arc's middle 45 degrees up the ball: the
/// chamfer normal turned 45 degrees toward +Z (across the edge where the
/// normal is vertical), then leaned along the travel.
fn natural(cr: &Cross, t: Point3, lean: f64) -> Point3 {
    let z = Point3::new(0.0, 0.0, 1.0);
    let u = unit(sub(z, scale(cr.n, cr.n.z))).unwrap_or(cr.c);
    let nat = unit(add(cr.n, u)).unwrap_or(z);
    match unit(sub(t, scale(nat, dot(t, nat)))) {
        Some(w) if lean != 0.0 => unit(add(scale(nat, lean.cos()), scale(w, lean.sin()))).unwrap_or(nat),
        _ => nat,
    }
}

/// Ride one posed piece: in down the axis and along the normal, along
/// the centre path turning at most a step a move, out the same way.
fn emit(b: &mut PathBuilder, piece: &[(Station, Point3)], r: f64, p: &DeburrParams, air_z: f64) -> Result<(), GenError> {
    let (Some((s0, a0)), Some((sl, al))) = (piece.first(), piece.last()) else {
        return Ok(());
    };
    let tip = |c: Point3, a: Point3| sub(c, scale(a, r));
    let e0 = add(s0.c, scale(s0.n, s0.lead));
    b.set_axis(Some(arr(*a0)));
    b.push(MoveKind::Rapid, above(tip(e0, *a0), *a0, p.clearance_z, r)?, None);
    let low = above(tip(e0, *a0), *a0, air_z, r)?;
    if dot(sub(low, b.at()), sub(low, b.at())) > 1e-18 {
        b.push(MoveKind::Plunge, low, Some(p.plunge_feed));
    }
    b.push(MoveKind::Plunge, tip(e0, *a0), Some(p.plunge_feed));
    b.push(MoveKind::Feed, tip(s0.c, *a0), Some(p.feed));
    for w in piece.windows(2) {
        let ((sa, aa), (sb, ab)) = (&w[0], &w[1]);
        let m = ((deg(*aa, *ab) / (BALL_TURN_DEG - 1e-6)).ceil() as usize).max(1);
        for i in 1..=m {
            let f = i as f64 / m as f64;
            let a = slerp(*aa, *ab, f);
            b.set_axis(Some(arr(a)));
            b.push(MoveKind::Feed, tip(lerp(sa.c, sb.c, f), a), Some(p.feed));
        }
    }
    let el = add(sl.c, scale(sl.n, sl.lead));
    b.push(MoveKind::Feed, tip(el, *al), Some(p.feed));
    b.push(MoveKind::Feed, above(tip(el, *al), *al, air_z, r)?, Some(p.plunge_feed));
    b.push(MoveKind::Rapid, above(tip(el, *al), *al, p.clearance_z, r)?, None);
    Ok(())
}

/// The break one piece was asked to cut, framed as the cone's (#1891):
/// the cove the ball of radius `r` leaves, full depth mid-chord.
fn declared(piece: &[(Station, Point3)], segs: &[Seg], s: f64, r: f64) -> Option<EdgeBreak> {
    let (first, _) = piece.first()?;
    let mut edge = vec![first.e];
    let mut frames = Vec::new();
    for w in piece.windows(2) {
        let (x, y) = (&w[0].0, &w[1].0);
        if dist(y.e, *edge.last()?) < 1e-9 {
            continue;
        }
        let cr = &segs[if y.joint { x.seg } else { y.seg }].cr;
        edge.push(y.e);
        frames.push(BreakFrame { outward: arr(cr.n), across: arr(cr.c) });
    }
    let cr = first.crs.first()?;
    Some(EdgeBreak {
        edge,
        depth: cr.depth(s),
        slope: 0.0,
        volume: Some(EdgeBreakVolume { width: cr.chord(s), frames, profile: BreakProfile::ConcaveBall { radius: r } }),
    })
}

/// How far along each face the ball's arc reaches, as a share of the
/// chamfer's leg `s`: the circle about the centre `r - depth` out along
/// the chamfer normal, met on a face at `t` from the edge.
fn leg_reach(cr: &Cross, s: f64, r: f64) -> f64 {
    let h = 0.5 * cr.wedge_deg.to_radians();
    let d = cr.depth(s) - r;
    (h.cos() * d + (r * r - (h.sin() * d).powi(2)).max(0.0).sqrt()) / s
}

/// The point on the axis line through `tip` at height `z`.
fn above(tip: Point3, a: Point3, z: f64, r: f64) -> Result<Point3, GenError> {
    deburr_clear::above(tip, arr(a), z, 2.0 * r).ok_or_else(|| {
        GenError::Invalid("multi-axis deburr: an axis is too flat to leave to the clearance plane within the tool reach".into())
    })
}

/// The unit legs from an edge into its two faces: `o1 -+ c sin(w/2)`.
fn legs(cr: &Cross) -> (Point3, Point3) {
    let h = scale(cr.c, (0.5 * cr.wedge_deg.to_radians()).sin());
    (sub(cr.o1, h), add(cr.o1, h))
}

/// The wedge one edge segment's chamfer cuts at setback `sk`: the corner
/// side of the chamfer plane, inside both faces, between the segment's
/// ends; with its box.
fn prism(cr: &Cross, (e0, e1): (Point3, Point3), sk: f64) -> Option<([f64; 6], Vec<Plane>)> {
    let t = unit(sub(e1, e0))?;
    let (da, db) = legs(cr);
    let cw = dot(da, db);
    let (na, nb) = (unit(sub(scale(da, cw), db))?, unit(sub(scale(db, cw), da))?);
    let m = add(e0, scale(cr.o1, sk));
    let pl = vec![
        Plane { n: scale(cr.n, -1.0), d: -dot(cr.n, m) },
        Plane { n: na, d: dot(na, e0) },
        Plane { n: nb, d: dot(nb, e0) },
        Plane { n: scale(t, -1.0), d: -dot(t, e0) },
        Plane { n: t, d: dot(t, e1) },
    ];
    let corners: Vec<Point3> = [e0, e1].into_iter().flat_map(|e| [e, add(e, scale(da, sk)), add(e, scale(db, sk))]).collect();
    Some((bounds(&corners), pl))
}

/// The convex hull of a few points as planes, with its box; `None` when
/// the points are flat.
fn hull(pts: &[Point3]) -> Option<([f64; 6], Vec<Plane>)> {
    let (mut pl, mut solid) = (Vec::new(), false);
    for (i, &pi) in pts.iter().enumerate() {
        for j in i + 1..pts.len() {
            for &pk in &pts[j + 1..] {
                let Some(n) = unit(sub(pts[j], pi).cross(sub(pk, pi))) else {
                    continue;
                };
                let d = dot(n, pi);
                let (lo, hi) = pts.iter().fold((0.0f64, 0.0f64), |(lo, hi), q| (lo.min(dot(n, *q) - d), hi.max(dot(n, *q) - d)));
                solid |= hi - lo > 1e-9;
                if hi <= 1e-9 && lo < -1e-9 {
                    pl.push(Plane { n, d });
                } else if lo >= -1e-9 && hi > 1e-9 {
                    pl.push(Plane { n: scale(n, -1.0), d: -d });
                }
            }
        }
    }
    (solid && !pl.is_empty()).then(|| (bounds(pts), pl))
}

/// The parts of convex `rest` outside the convex `region` grown by TOL;
/// a region it misses leaves it whole, not cut along planes that bound
/// nothing there.
fn outside(mut rest: Vec<Point3>, region: &[Plane]) -> Vec<Vec<Point3>> {
    let grown: Vec<Plane> = region.iter().map(|pl| Plane { n: pl.n, d: pl.d + TOL }).collect();
    if clip(rest.clone(), &grown).is_some_and(|q| q.len() < 3) {
        return vec![rest];
    }
    let mut out = Vec::new();
    for pl in region {
        let away = Plane { n: scale(pl.n, -1.0), d: -pl.d - TOL };
        let inside = Plane { n: pl.n, d: pl.d + TOL };
        let (Some(o), Some(i)) = (clip(rest.clone(), &[away]), clip(rest.clone(), &[inside])) else {
            out.push(rest);
            return out;
        };
        if o.len() >= 3 {
            out.push(o);
        }
        if i.len() < 3 {
            return out;
        }
        rest = i;
    }
    out
}

fn deg(a: Point3, b: Point3) -> f64 {
    dot(a, b).clamp(-1.0, 1.0).acos().to_degrees()
}

fn dist(a: Point3, b: Point3) -> f64 {
    let d = sub(a, b);
    dot(d, d).sqrt()
}

fn lerp(a: Point3, b: Point3, f: f64) -> Point3 {
    add(a, scale(sub(b, a), f))
}

fn arr(a: Point3) -> [f64; 3] {
    [a.x, a.y, a.z]
}

/// The great-circle turn from unit `a` to unit `b`.
fn slerp(a: Point3, b: Point3, f: f64) -> Point3 {
    let th = dot(a, b).clamp(-1.0, 1.0).acos();
    if th < 1e-12 || f <= 0.0 {
        return a;
    }
    if f >= 1.0 {
        return b;
    }
    let s = th.sin();
    unit(add(scale(a, ((1.0 - f) * th).sin() / s), scale(b, (f * th).sin() / s))).unwrap_or(a)
}

/// Two unit vectors square to unit `a` and to each other.
fn frame(a: Point3) -> (Point3, Point3) {
    let h = if a.x.abs() < 0.9 { Point3::new(1.0, 0.0, 0.0) } else { Point3::new(0.0, 1.0, 0.0) };
    let v = unit(sub(h, scale(a, dot(h, a)))).unwrap_or(Point3::new(0.0, 0.0, 1.0));
    (v, a.cross(v))
}

/// The box holding band `b` swept `cs -> ce` on axis `a` with every
/// plane grown by `grow`: the polygon's corners stand 1.005 r out, a
/// grown corner moves under 1.42 `grow`, and a swept corner slides at
/// most the move's length.
fn band_box((cs, ce): (Point3, Point3), a: Point3, b: &Band, grow: f64) -> (Point3, Point3) {
    let ends = [add(cs, scale(a, b.lo)), add(cs, scale(a, b.hi)), add(ce, scale(a, b.lo)), add(ce, scale(a, b.hi))];
    let bx = bounds(&ends);
    let e = |k: f64| 1.01 * b.r * (1.0 - k * k).max(0.0).sqrt() + 2.0 * grow + dist(cs, ce);
    let (ex, ey, ez) = (e(a.x), e(a.y), e(a.z));
    (Point3::new(bx[0] - ex, bx[1] - ey, bx[2] - ez), Point3::new(bx[3] + ex, bx[4] + ey, bx[5] + ez))
}

/// The box round a move, grown by `g`.
fn span(c0: Point3, c1: Point3, g: f64) -> (Point3, Point3) {
    (
        Point3::new(c0.x.min(c1.x) - g, c0.y.min(c1.y) - g, c0.z.min(c1.z) - g),
        Point3::new(c0.x.max(c1.x) + g, c0.y.max(c1.y) + g, c0.z.max(c1.z) + g),
    )
}

fn meets(b: &[f64; 6], lo: Point3, hi: Point3) -> bool {
    b[0] <= hi.x && b[3] >= lo.x && b[1] <= hi.y && b[4] >= lo.y && b[2] <= hi.z && b[5] >= lo.z
}

fn bounds(pts: &[Point3]) -> [f64; 6] {
    let inf = f64::INFINITY;
    pts.iter().fold([inf, inf, inf, -inf, -inf, -inf], |b, p| [b[0].min(p.x), b[1].min(p.y), b[2].min(p.z), b[3].max(p.x), b[4].max(p.y), b[5].max(p.z)])
}
