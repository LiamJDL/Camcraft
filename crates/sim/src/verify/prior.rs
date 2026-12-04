//! Issue #96 review: law (d)'s vertical dives read the stock the setup's earlier operations left standing (the re-machining rest grid), not only the raw block - our own reading of the shop rule "never traverse through uncut stock" on the dexel model; no vendor material consulted.

use super::reach_points::{reach_points, reach_step};
use super::types::{VerifyContext, Warning};
use super::upright::is_upright;

use crate::cl::{MoveKind, Toolpath};
use crate::geo2d::Point2;
use crate::stock_sim::Columns;

/// `warns` without the convictions of vertical rapids DOWN that the
/// program ahead of this operation already made safe. Law (d) judges a
/// vertical dive against `min(this op's own cuts before it, the stock
/// top)` at its column; the operations ahead of it in the same setup
/// have cut too, and their rest grid `prior` is the third term of that
/// min. So a conviction stands exactly while the dive also ends below
/// the prior surface - an acquittal by the prior is the same verdict
/// the column law would give with the prior in its min.
///
/// Read conservatively: the prior surface under a dive is the HIGHEST
/// grid column the tool's disc of radius `tool_r` covers (the whole
/// footprint must have been cut, not just the centre); cells off the
/// grid are outside the stock (air); a disc that covers no cell, or a
/// cell whose height is not a number, leaves the conviction standing -
/// an unknown prior is the raw stock. Lateral rapids keep every
/// conviction: only the vertical dive's verdict is re-read here.
pub fn acquit_by_prior(path: &Toolpath, prior: &Columns<'_>, tool_r: f64, z_tol: f64, warns: &mut Vec<Warning>) {
    warns.retain(|w| {
        let Warning::RapidInStock { at } = *w else { return true };
        let Some(m) = path.moves.get(at) else { return true };
        let (dx, dy) = (m.to.x - m.from.x, m.to.y - m.from.y);
        let vertical_down = m.kind == MoveKind::Rapid && dx * dx + dy * dy <= z_tol * z_tol && m.to.z < m.from.z;
        if !vertical_down {
            return true;
        }
        match prior_surface(prior, Point2::new(m.to.x, m.to.y), tool_r) {
            Some(top) => m.to.z < top - z_tol,
            None => true,
        }
    });
}

/// `warns` without the convictions of law (d3), the feed plunge depth
/// (#3679), that the program ahead of this operation already made
/// safe. Law (d3) judges a feed descent against this op's own rest
/// floor - the surface its cuts before the dive left, capped at the
/// raw stock top - and the operations ahead of it in the same setup
/// have cut too: their grid `prior` is a third term of that floor's
/// min, the same acquittal [`acquit_by_prior`] gives a dive. A
/// conviction stands exactly while the dive's own bite also reaches
/// deeper than one stepdown below the prior surface.
///
/// Read conservatively, the dive's own rules: the prior surface under
/// the disc is the HIGHEST grid column the tool's full radius covers
/// (the whole footprint must have been cut), and a dive whose tip
/// ends within one stepdown of that surface cannot convict at any
/// sample - the bite's floor is the lesser of the move's start, the
/// op's own floor and the prior's, and `lift_at` is never negative.
/// A prior that cannot be read (`None`) leaves the conviction
/// standing, and `!(.. <= ..)` reads a limit no number can read as no
/// acquittal - the law's own fail-closed form.
pub fn acquit_plunge_by_prior(path: &Toolpath, prior: &Columns<'_>, tool_r: f64, z_tol: f64, warns: &mut Vec<Warning>) {
    warns.retain(|w| {
        let Warning::PlungeTooDeep { at, limit_mm, .. } = *w else { return true };
        let Some(m) = path.moves.get(at) else { return true };
        let (dx, dy) = (m.to.x - m.from.x, m.to.y - m.from.y);
        let feed_descent = m.kind != MoveKind::Rapid
            && dx * dx + dy * dy <= z_tol * z_tol
            && m.to.z < m.from.z - z_tol;
        if !feed_descent {
            return true; // not the plunge law's shape: keep the word
        }
        // The `partial_cmp` form is the law's own fail-closed
        // `!(.. <= ..)`: a limit no number can read is no acquittal.
        match prior_surface(prior, Point2::new(m.to.x, m.to.y), tool_r) {
            Some(top) => (top - m.to.z).partial_cmp(&(limit_mm + z_tol)).is_none_or(|o| o.is_gt()),
            None => true,
        }
    });
}

/// `warns` without law (c)'s shank and holder convictions that the
/// material standing before this operation cannot make. Law (c) holds a
/// part sample as material up to the stock top - it cannot know how high
/// the part stands there - so beside any wall a band below that top
/// convicts on every pass, whatever the program ahead cleared over it: a
/// deep bore under air an earlier rough (or a carried stock) already
/// cleared convicted on every level. The program ahead's grid `prior`
/// bounds every material from above, the part's included: at each point
/// law (c) reads ([`reach_points`]), a band whose bottom stands over the
/// HIGHEST prior column under its whole disc - the flutes' own kerf
/// included - meets nothing there. A conviction stands while any band at
/// any point does not, on a rapid or a leaning move, on a cycle's first
/// move (the cycle depth law's word, not the band law's), and wherever
/// [`prior_surface`] cannot read a disc that stands over columns - an
/// unknown prior is the raw stock. A disc wholly past the stock is not
/// unknown ([`past_the_stock`]): out there no column holds material, raw
/// or cut, so a contour that runs off the block's edge keeps its
/// acquittal for the stretch where its holder is over what the program
/// ahead cleared. The grid reads as the rapid law's acquittal reads it: a
/// sliver thinner than a cell between two cut column centres is below it.
///
/// Law (c4)'s bands in the kerf (#5448) read this path's own rest, raw
/// stock wherever the path did not cut, so they are read again with each
/// column's top the lower of that rest and the prior's column there
/// (`bodies` as the verdict read them): a conviction stands while they
/// still meet a top above the flutes. A point off the prior's grid is
/// read as law (c)'s re-read reads a disc there: wholly past the stock
/// it is air, at the grid's rim the boundary column answers - a body
/// carried in smaller than the declared block leaves air round it. A
/// grid carried through a turn reads a turned face up to a cell and a
/// half outside the real stock, so where the grid still convicts,
/// `exact(q, lo, hi)` reads the column again from the stock's own mesh
/// and each setup's own moves: the top standing between `lo` and `hi`,
/// `lo` when nothing does, `hi` when it cannot read.
pub fn acquit_reach_by_prior(
    path: &Toolpath,
    cx: &VerifyContext,
    bodies: &[std::ops::Range<usize>],
    prior: &Columns<'_>,
    exact: Option<&dyn Fn(Point2, f64, f64) -> f64>,
    z_tol: f64,
    warns: &mut Vec<Warning>,
) {
    let cutter = super::Cutter::judged(cx.tool, cx.cutter);
    let r = cx.tool.radius;
    // The bands law (c) judges upright: a length, and wider than the cutter.
    let bands: Vec<(f64, f64, f64)> =
        cutter.shank_bands().into_iter().chain(cutter.holder_bands()).filter(|b| b.2 > 0.0 && b.1 > r).collect();
    let (chord_tol, grow) = (cx.gouge_tol, cx.band_growth());
    let step = reach_step(r, &bands, chord_tol);
    let kerf = super::kerf_reach::kerf_bands(cx);
    let kerf_step = reach_step(r, &kerf, chord_tol);
    let rest = (!kerf.is_empty() && warns.iter().any(|w| matches!(w, Warning::ShankHit { .. })))
        .then(|| super::rest::Rest::new(path, cx, chord_tol, bodies));
    warns.retain(|w| {
        let Warning::ShankHit { at, .. } = *w else { return true };
        let Some(m) = path.moves.get(at) else { return true };
        if m.kind == MoveKind::Rapid || m.axis.is_some_and(|a| !is_upright(&a)) || path.cycles.iter().any(|c| c.first_move == at) {
            return true;
        }
        let over = reach_points(m, chord_tol, step).iter().all(|&(p, z)| {
            bands.iter().all(|&(above, band_r, _)| {
                let rad = band_r + grow;
                let over = |top: f64| z + above >= top + z_tol;
                match prior_surface(prior, p, rad) {
                    Some(top) => over(top),
                    // No column centre under the disc. Wholly past the
                    // stock it is over air; with its rim in a boundary
                    // cell it answers to that cell, read one cell out.
                    None => past_the_stock(prior, p, rad) || prior_surface(prior, p, rad + prior.cell()).is_some_and(over),
                }
            })
        });
        !over
            || rest.as_ref().is_some_and(|rest| {
                let top = |q: Point2| {
                    let own = rest.surface_before(q, at);
                    let ahead = match prior_surface(prior, q, 0.0) {
                        None if past_the_stock(prior, q, 0.0) => Some(f64::NEG_INFINITY),
                        None => prior_surface(prior, q, prior.cell()),
                        t => t,
                    };
                    ahead.map_or(own, |t| own.min(t))
                };
                let exact = |q: Point2, lo: f64, hi: f64| exact.map_or(hi, |f| f(q, lo, hi));
                super::kerf_reach::buried(m, cx, &kerf, (chord_tol, kerf_step), &top, &|q| rest.in_stock(q), &exact)
            })
    });
}

/// Whether the disc (q, r) stands wholly past the prior's columns: q's
/// own cell is not one, and no column's centre lies within a cell of
/// the disc. Cells off the grid are outside the stock (air), so a band
/// over such a disc has nothing under it to meet - which is not the
/// same word as a disc [`prior_surface`] cannot read. The cell of
/// margin keeps the edge conservative: a disc whose rim stands in a
/// boundary cell short of its centre is not past the stock, and the
/// acquittal reads that cell instead. Input that is not a number is not
/// air either: `false`, the conviction's side.
fn past_the_stock(dex: &Columns<'_>, q: Point2, r: f64) -> bool {
    let cell = dex.cell();
    if !(r.is_finite() && r >= 0.0 && cell > 0.0 && q.x.is_finite() && q.y.is_finite()) {
        return false;
    }
    if dex.col(q).is_some() {
        return false;
    }
    let o = dex.origin();
    let reach = r + cell;
    let rr = reach + cell * 0.5;
    let lo = |v: f64, o: f64| ((v - rr - o) / cell).floor().max(0.0);
    let hi = |v: f64, o: f64, n: usize| ((v + rr - o) / cell).ceil().min(n as f64);
    let (ix0, ix1) = (lo(q.x, o.x), hi(q.x, o.x, dex.nx()));
    let (iy0, iy1) = (lo(q.y, o.y), hi(q.y, o.y, dex.ny()));
    let r2 = reach * reach;
    let (mut iy, mut ix);
    iy = iy0;
    while iy < iy1 {
        ix = ix0;
        while ix < ix1 {
            let c = dex.center(ix as usize, iy as usize);
            let (ex, ey) = (c.x - q.x, c.y - q.y);
            if ex * ex + ey * ey <= r2 && dex.col(c).is_some() {
                return false;
            }
            ix += 1.0;
        }
        iy += 1.0;
    }
    true
}

/// The highest material the prior stock holds under the disc (q, r):
/// `None` when the disc covers no column or a height is unreadable.
/// Issue #89: drilling's reach, R-plane and holder laws read the same
/// conservative surface the rapid law does. Read through the column
/// seam (#585, M7.3): a rest grid or a field stock answers alike.
pub fn prior_surface(dex: &Columns<'_>, q: Point2, r: f64) -> Option<f64> {
    let cell = dex.cell();
    if !(r.is_finite() && r >= 0.0 && cell > 0.0 && q.x.is_finite() && q.y.is_finite()) {
        return None;
    }
    let o = dex.origin();
    // Every cell whose centre lies in the disc, plus q's own cell (a
    // disc narrower than a cell still stands on one).
    let rr = r + cell * 0.5;
    let lo = |v: f64, o: f64| ((v - rr - o) / cell).floor().max(0.0);
    let hi = |v: f64, o: f64, n: usize| ((v + rr - o) / cell).ceil().min(n as f64);
    let (ix0, ix1) = (lo(q.x, o.x), hi(q.x, o.x, dex.nx()));
    let (iy0, iy1) = (lo(q.y, o.y), hi(q.y, o.y, dex.ny()));
    let mut top: Option<f64> = dex.col(q).map(|(ix, iy)| dex.top_at(ix, iy));
    let r2 = r * r;
    let (mut iy, mut ix);
    iy = iy0;
    while iy < iy1 {
        ix = ix0;
        while ix < ix1 {
            let c = dex.center(ix as usize, iy as usize);
            let (ex, ey) = (c.x - q.x, c.y - q.y);
            if ex * ex + ey * ey <= r2
                && let Some((cx, cy)) = dex.col(c)
            {
                let z = dex.top_at(cx, cy);
                top = Some(top.map_or(z, |t| t.max(z)));
                if z.is_nan() {
                    return None;
                }
            }
            ix += 1.0;
        }
        iy += 1.0;
    }
    top.filter(|t| !t.is_nan())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cl::Move;
    use crate::geometry::Point3;
    use crate::stock_sim::Dexel;

    fn dive(z0: f64, z1: f64) -> Toolpath {
        let mv = |kind, a: f64, b: f64| Move {
            rotary: None,
            kind,
            from: Point3::new(0.0, 0.0, a),
            to: Point3::new(0.0, 0.0, b),
            feed: if kind == MoveKind::Rapid { None } else { Some(80.0) },
            arc: None,
            axis: None,
        };
        Toolpath {
            moves: vec![mv(MoveKind::Rapid, z0, z1), mv(MoveKind::Plunge, z1, z1 - 4.0)],
            cycles: Vec::new(),
            notes: Vec::new(),
            comps: Vec::new(),
            threads: Vec::new(),
            probes: Vec::new(),
            breaks: Vec::new(),
            plasma: None,
        }
    }

    /// A 40 x 40 block, top Z 25, with a 10 x 10 pocket at the origin
    /// cleared to Z 15 by an earlier operation.
    fn pocketed() -> Dexel {
        let mut d = match Dexel::block(-20.0, -20.0, 20.0, 20.0, 25.0, 0.25) {
            Ok(d) => d,
            Err(e) => panic!("block: {e:?}"),
        };
        for iy in 0..d.ny {
            for ix in 0..d.nx {
                let c = d.center(ix, iy);
                if c.x.abs() < 5.0
                    && c.y.abs() < 5.0
                    && let Some(k) = d.col(c)
                {
                    d.lower(k, 15.0);
                }
            }
        }
        d
    }

    #[test]
    fn a_dive_into_a_pocket_an_earlier_op_cleared_is_acquitted() {
        // A drill rapids 35 -> 16 over the pocket floor (Z 15): its own
        // law convicts it against the raw top Z 25; the prior says air.
        let mut w = vec![Warning::RapidInStock { at: 0 }];
        acquit_by_prior(&dive(35.0, 16.0), &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
        assert!(w.is_empty(), "{w:?}");
    }

    #[test]
    fn a_dive_past_the_prior_floor_still_stands() {
        let mut w = vec![Warning::RapidInStock { at: 0 }];
        acquit_by_prior(&dive(35.0, 14.0), &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
        assert_eq!(w, vec![Warning::RapidInStock { at: 0 }]);
    }

    #[test]
    fn a_tool_wider_than_the_cleared_pocket_still_stands() {
        // A 12 mm disc over a 10 mm pocket: its rim meets the raw top.
        let mut w = vec![Warning::RapidInStock { at: 0 }];
        acquit_by_prior(&dive(35.0, 16.0), &Columns::of_grid(&pocketed()), 6.0, 1e-3, &mut w);
        assert_eq!(w, vec![Warning::RapidInStock { at: 0 }]);
    }

    /// A rapid to `z0` over the station, then a feed plunge `z0` -> `z1`.
    fn feed_dive(z0: f64, z1: f64) -> Toolpath {
        let mv = |kind, a: f64, b: f64| Move {
            rotary: None,
            kind,
            from: Point3::new(0.0, 0.0, a),
            to: Point3::new(0.0, 0.0, b),
            feed: if kind == MoveKind::Rapid { None } else { Some(80.0) },
            arc: None,
            axis: None,
        };
        Toolpath {
            moves: vec![mv(MoveKind::Rapid, 35.0, z0), mv(MoveKind::Plunge, z0, z1)],
            cycles: Vec::new(),
            notes: Vec::new(),
            comps: Vec::new(),
            threads: Vec::new(),
            probes: Vec::new(),
            breaks: Vec::new(),
            plasma: None,
        }
    }

    #[test]
    fn a_plunge_conviction_over_stock_the_prior_cleared_within_one_stepdown_is_acquitted() {
        // The earlier op left Z 15 under the disc; the feed to Z 11
        // takes 4 mm of what stands - one stepdown, no conviction.
        let mut w = vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }];
        acquit_plunge_by_prior(&feed_dive(35.0, 11.0), &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
        assert!(w.is_empty(), "{w:?}");
    }

    #[test]
    fn a_plunge_below_the_prior_floor_still_stands() {
        // To Z 9 the feed takes 6 mm of what stands: over one stepdown.
        let mut w = vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }];
        acquit_plunge_by_prior(&feed_dive(35.0, 9.0), &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
        assert_eq!(w, vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }]);
    }

    #[test]
    fn a_plunge_conviction_a_wider_tool_cannot_clear_stands() {
        // A 12 mm disc over the 10 mm pocket: its rim meets the raw top.
        let mut w = vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }];
        acquit_plunge_by_prior(&feed_dive(35.0, 11.0), &Columns::of_grid(&pocketed()), 6.0, 1e-3, &mut w);
        assert_eq!(w, vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }]);
    }

    #[test]
    fn a_lateral_feed_keeps_its_plunge_conviction() {
        // Only the feed descent's verdict is re-read here.
        let mut p = feed_dive(35.0, 11.0);
        if let Some(m) = p.moves.get_mut(1) {
            m.to.x = 3.0;
        }
        let mut w = vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }];
        acquit_plunge_by_prior(&p, &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
        assert_eq!(w, vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: 4.0 }]);
    }

    #[test]
    fn a_limit_no_number_can_read_keeps_the_plunge_conviction() {
        // The law's own fail-closed form: an unreadable limit is no
        // acquittal, the prior's word included.
        let mut w = vec![Warning::PlungeTooDeep { at: 1, mm: 9.0, limit_mm: f64::NAN }];
        acquit_plunge_by_prior(&feed_dive(35.0, 11.0), &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
        // A NaN limit cannot be compared: the conviction stands as is.
        assert_eq!(w.len(), 1, "an unreadable limit acquits nothing: {w:?}");
        assert!(matches!(w[0], Warning::PlungeTooDeep { at: 1, .. }), "{w:?}");
    }

    #[test]
    fn a_lateral_conviction_is_never_re_read() {
        let mut p = dive(35.0, 16.0);
        if let Some(m) = p.moves.get_mut(0) {
            m.to.x = 3.0;
        }
        let mut w = vec![Warning::RapidInStock { at: 0 }];
        acquit_by_prior(&p, &Columns::of_grid(&pocketed()), 2.0, 1e-3, &mut w);
        assert_eq!(w, vec![Warning::RapidInStock { at: 0 }]);
    }

    /// A 40 x 40 block, top Z 25, that an earlier operation faced to
    /// `z` right across.
    fn faced(z: f64) -> Dexel {
        let mut d = match Dexel::block(-20.0, -20.0, 20.0, 20.0, 25.0, 0.25) {
            Ok(d) => d,
            Err(e) => panic!("block: {e:?}"),
        };
        for iy in 0..d.ny {
            for ix in 0..d.nx {
                if let Some(k) = d.col(d.center(ix, iy)) {
                    d.lower(k, z);
                }
            }
        }
        d
    }

    /// One feed along Y -30, 10 mm in front of the block's front face,
    /// tip at Z 8, from X `x0` to X 0. The 6 mm cutter carries a 30 mm
    /// holder from 10 mm over its tip: bottom at Z 18, rim 5 mm over
    /// the block at the move's end.
    fn pass_in_front(x0: f64) -> Toolpath {
        Toolpath {
            moves: vec![Move {
                rotary: None,
                kind: MoveKind::Feed,
                from: Point3::new(x0, -30.0, 8.0),
                to: Point3::new(0.0, -30.0, 8.0),
                feed: Some(500.0),
                arc: None,
                axis: None,
            }],
            cycles: Vec::new(),
            notes: Vec::new(),
            comps: Vec::new(),
            threads: Vec::new(),
            probes: Vec::new(),
            breaks: Vec::new(),
            plasma: None,
        }
    }

    fn reach_after(path: &Toolpath, prior: &Dexel) -> Vec<Warning> {
        use super::super::types::ToolGeom;
        let tool = ToolGeom {
            radius: 3.0,
            nose_radius: 0.0,
            flute_len: 10.0,
            shank_radius: 3.0,
            shank_len: 0.0,
            holder_radius: 15.0,
            holder_len: 30.0,
        };
        let cx = VerifyContext { tool: &tool, stock_top_z: 25.0, gouge_tol: 0.01, z_tol: 1e-6, ..Default::default() };
        let mut w = vec![Warning::ShankHit { at: 0, part: false }];
        acquit_reach_by_prior(path, &cx, &[], &Columns::of_grid(prior), None, 1e-3, &mut w);
        w
    }

    #[test]
    fn a_holder_over_cleared_stock_is_acquitted_on_a_move_that_starts_past_the_block() {
        // The pass starts 40 mm to the left of the block: there the
        // holder's disc covers no column at all. Over the block it
        // stands 3 mm above what the facing left (Z 15). Out past the
        // stock is air, not an unknown prior.
        assert_eq!(reach_after(&pass_in_front(-60.0), &faced(15.0)), Vec::new());
    }

    #[test]
    fn the_same_move_over_stock_still_standing_keeps_its_conviction() {
        // Faced only to Z 20: the holder's bottom (Z 18) is in it.
        assert_eq!(reach_after(&pass_in_front(-60.0), &faced(20.0)), vec![Warning::ShankHit { at: 0, part: false }]);
    }

    #[test]
    fn a_move_wholly_over_the_block_reads_as_before() {
        // No point of this pass is past the stock: cleared acquits,
        // standing convicts, as the law already read it.
        assert_eq!(reach_after(&pass_in_front(-10.0), &faced(15.0)), Vec::new());
        assert_eq!(reach_after(&pass_in_front(-10.0), &faced(20.0)), vec![Warning::ShankHit { at: 0, part: false }]);
    }

    #[test]
    fn a_disc_whose_rim_is_within_a_cell_of_the_block_is_not_past_it() {
        let d = faced(15.0);
        let cols = Columns::of_grid(&d);
        // Rim 0.1 mm short of the front face: no column centre under
        // the disc, yet the block is right there.
        assert!(prior_surface(&cols, Point2::new(0.0, -35.1), 15.0).is_none());
        assert!(!past_the_stock(&cols, Point2::new(0.0, -35.1), 15.0));
        // There the acquittal reads the boundary cells one cell out.
        assert_eq!(prior_surface(&cols, Point2::new(0.0, -35.1), 15.25), Some(15.0));
        // A clear 5 mm out it is air.
        assert!(past_the_stock(&cols, Point2::new(0.0, -40.0), 15.0));
        // Over the block it never is, and a radius that is not a number
        // is not air.
        assert!(!past_the_stock(&cols, Point2::new(0.0, 0.0), 15.0));
        assert!(!past_the_stock(&cols, Point2::new(0.0, -40.0), f64::NAN));
    }
}
