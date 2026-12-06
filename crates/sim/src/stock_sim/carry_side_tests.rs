//! The side-on carry's budget fallback: past the exact read's budgets a
//! side-on turn takes the column hull, and that hull holds everything
//! the exact read would hold - the module law's "never smaller".
//! Provenance: our own block and slot fixtures, cut through `simulate`.

use super::super::carried::CarriedStock;
use super::super::cut::SimOp;
use super::*;
use crate::cl::{Move, MoveKind};

fn side() -> SideTurn {
    SideTurn::from_matrix(
        [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]],
        [0.0; 3],
    )
    .expect("side turn")
}

fn feed(a: (f64, f64, f64), b: (f64, f64, f64)) -> Move {
    Move::new(
        MoveKind::Feed,
        Point3::new(a.0, a.1, a.2),
        Point3::new(b.0, b.1, b.2),
        Some(300.0),
    )
}

/// A 20 x 12 x 10 block with a slot across it, a pocket in one end and a
/// step along its y = 0 face: cut columns, and retained cuts the exact read
/// can still answer. Turned, the slot and pocket are cavities the hull
/// fills; the step opens onto a face, so the hull must show it.
fn machined() -> Body {
    let mut stock = CarriedStock::Column(Body::on_floor(
        Dexel::block(0.0, 0.0, 20.0, 12.0, 10.0, 0.5).expect("block"),
        0.0,
    ));
    let slot = [feed((-5.0, 6.0, 6.0), (25.0, 6.0, 6.0))];
    let step = [feed((-5.0, 0.0, 5.0), (25.0, 0.0, 5.0))];
    let pocket = [
        feed((3.0, 3.0, 4.0), (3.0, 9.0, 4.0)),
        feed((3.0, 9.0, 4.0), (6.0, 9.0, 4.0)),
    ];
    for moves in [&slot[..], &pocket[..], &step[..]] {
        stock
            .simulate(&[SimOp {
                moves,
                radius: 2.0,
                ball: false,
                cone: None,
                corner: None,
            }])
            .expect("cut");
    }
    stock.into_body().expect("column body")
}

/// The floor of the column holding new point (`x`, `y`).
fn floor_at(b: &Body, x: f64, y: f64) -> f64 {
    let d = &b.dex;
    let (ix, iy) = ((x - d.x0) / d.cell, (y - d.y0) / d.cell);
    assert!(
        ix >= 0.0 && iy >= 0.0 && (ix as usize) < d.nx && (iy as usize) < d.ny,
        "({x}, {y}) is off the lattice"
    );
    b.floor_at(ix as usize + iy as usize * d.nx)
}

#[test]
fn the_column_hull_carries_the_cut_not_the_uncut_block() {
    let body = machined();
    let exact = body
        .exact_side(&side())
        .expect("retained cuts")
        .expect("inside the budgets");
    let hull = body.column_side(&side()).expect("column hull");
    // The step opens onto a face: the hull shows it, the uncut block
    // (2400) would not. The turned slot and pocket are cavities it fills.
    assert!(
        hull.volume() < 2400.0 - 100.0,
        "the hull lost the step: {}",
        hull.volume()
    );
    assert!(
        hull.volume() >= exact.volume(),
        "hull {} under exact {}",
        hull.volume(),
        exact.volume()
    );
    // Clear of the pocket (old x 10.25, old z 9.75 = new y -9.75) the
    // step's face is old y 2; the hull's lands within a cell under it.
    let (e, h) = (
        floor_at(&exact, 10.25, -9.75),
        floor_at(&hull, 10.25, -9.75),
    );
    assert!((e - 2.0).abs() < 1e-6, "exact floor {e}");
    assert!(
        h <= e + 1e-9 && h >= e - 0.5 - 1e-9,
        "hull floor {h} against exact {e}"
    );
}

#[test]
fn past_the_read_budget_a_side_turn_takes_the_column_hull() {
    let body = machined();
    // The same body, its retained cuts repeated past the whole-lattice budget.
    let mut over = body.clone();
    let h = std::sync::Arc::make_mut(over.dex.history.as_mut().expect("retained cuts"));
    let cuts = h.cuts.clone();
    // The turned lattice is 40 x 20 columns, and each cut reaches at most
    // 640 of them through its tiles: 60,000 cuts pass the 10 million pairs.
    while h.cuts.len() <= 60_000 {
        h.cuts.extend(cuts.iter().cloned());
    }
    assert_eq!(
        over.exact_side(&side())
            .expect("retained cuts")
            .err()
            .as_deref(),
        Some(READ_BUDGET)
    );
    let carried = over
        .carry_side(&side())
        .expect("the column hull, not a refusal");
    let hull = body.column_side(&side()).expect("column hull");
    assert_eq!(carried.dex.nx, hull.dex.nx);
    assert_eq!(carried.dex.ny, hull.dex.ny);
    assert!(
        (carried.volume() - hull.volume()).abs() < 1e-9,
        "{} against {}",
        carried.volume(),
        hull.volume()
    );
}

#[test]
fn past_the_read_budget_a_turned_body_cuts_its_columns() {
    // Turned exactly, then one program whose sweeps pass the whole-lattice
    // budget (each skim reaches 640 of the 40 x 20 columns through its
    // tiles: 40,000 of them pass 10 million pairs): the columns take the
    // cut instead of the read refusing the program.
    let turned = machined()
        .exact_side(&side())
        .expect("retained cuts")
        .expect("inside the budgets");
    // What the fallback cuts: the columns the read wrote, which fill the
    // turned slot and pocket (cavities) as the turn's hull does.
    let mut columns = turned.clone();
    std::sync::Arc::make_mut(columns.dex.history.as_mut().expect("retained cuts")).active = false;
    let before = columns.volume();
    let mut stock = CarriedStock::Column(turned);
    // A 4 wide skim 1 deep across the turned top (new z 12).
    let moves = vec![feed((-5.0, -5.0, 11.0), (25.0, -5.0, 11.0)); 40_000];
    stock
        .simulate(&[SimOp {
            moves: &moves,
            radius: 2.0,
            ball: false,
            cone: None,
            corner: None,
        }])
        .expect("the columns take the cut");
    let after = stock.into_body().expect("column body");
    assert!(
        !after.dex.history.as_ref().is_some_and(|h| h.active),
        "the history is still read exactly"
    );
    assert!(
        after.volume() < before - 60.0,
        "the skim is lost: {before} -> {}",
        after.volume()
    );
    // Under the skim's middle the top is down from 12 to 11.
    let d = &after.dex;
    let k = ((10.25 - d.x0) / d.cell) as usize + ((-5.25 - d.y0) / d.cell) as usize * d.nx;
    assert!((d.top_at(k) - 11.0).abs() < 1e-6, "top under the skim {}", d.top_at(k));
}

/// The top of the column holding point (`x`, `y`).
fn top_at(b: &Body, x: f64, y: f64) -> f64 {
    let d = &b.dex;
    let k = d.col(crate::geo2d::Point2::new(x, y)).unwrap_or_else(|| panic!("({x}, {y}) is off the lattice"));
    if b.empty_at(k) { f64::NEG_INFINITY } else { d.top_at(k) }
}

/// Material never comes back: a hole drilled before a side-on turn whose
/// read takes the column hull is open again when the part turns back,
/// though the turned hull filled it (it lay across the turned columns).
#[test]
fn a_hole_drilled_before_the_turn_is_open_when_the_part_turns_back() {
    let mut stock = CarriedStock::Column(Body::on_floor(
        Dexel::block(0.0, 0.0, 20.0, 12.0, 10.0, 0.5).expect("block"),
        0.0,
    ));
    // A D4 hole from the top at (10, 6), its floor at z 4.
    let drill = [feed((10.0, 6.0, 12.0), (10.0, 6.0, 4.0))];
    stock.simulate(&[SimOp { moves: &drill, radius: 2.0, ball: false, cone: None, corner: None }]).expect("drill");
    let mut body = stock.into_body().expect("column body");
    assert!(top_at(&body, 10.25, 6.25) <= 4.0 + 1e-9, "the drill missed");
    // No retained cuts: both turns take the column hull.
    body.dex.history = None;
    let back = SideTurn::from_matrix([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]], [0.0; 3]).expect("turn back");
    let turned = CarriedStock::Column(body).carry_through(&CarryTurn::Side(side())).expect("side-on");
    let home = turned.carry_through(&CarryTurn::Side(back)).expect("back").into_body().expect("column body");
    // Inside the hole (a cell clear of its rim) nothing stands over its floor.
    for (x, y) in [(10.25, 6.25), (9.25, 5.25), (10.75, 6.75), (9.25, 6.75), (10.75, 5.25)] {
        let t = top_at(&home, x, y);
        assert!(t <= 4.0 + 1e-9, "the hole is filled at ({x}, {y}): top {t}");
    }
    // Beside it the block stands whole, floor to top.
    for (x, y) in [(3.25, 3.25), (16.75, 9.25), (10.25, 1.25), (5.25, 6.25)] {
        let t = top_at(&home, x, y);
        assert!((t - 10.0).abs() < 1e-9, "the block lost material at ({x}, {y}): top {t}");
    }
    assert!(home.volume() > 20.0 * 12.0 * 10.0 - 4.0 * 4.0 * 6.0 - 1e-6, "more went than the hole: {}", home.volume());
}

/// The turned-back read lays its grid where the kept body's was. A side
/// read centres its slabs on the material, so after an edge is trimmed
/// the turn back lands its columns part of a cell off the drill's; read
/// that way, the cells round a hole's rim held the columns over it full.
#[test]
fn a_hole_stays_open_when_the_turned_read_lands_off_the_drills_cells() {
    let mut stock = CarriedStock::Column(Body::on_floor(
        Dexel::block(0.0, 0.0, 20.0, 12.0, 10.0, 0.5).expect("block"),
        0.0,
    ));
    // The last row of cells (y 11.5 to 12) cut away, then a D3.8 hole at
    // (10, 6) with its floor at z 4.
    let trim = [feed((-2.0, 12.5, -1.0), (22.0, 12.5, -1.0))];
    stock.simulate(&[SimOp { moves: &trim, radius: 1.0, ball: false, cone: None, corner: None }]).expect("trim");
    let drill = [feed((10.0, 6.0, 12.0), (10.0, 6.0, 4.0))];
    stock.simulate(&[SimOp { moves: &drill, radius: 1.9, ball: false, cone: None, corner: None }]).expect("drill");
    let mut body = stock.into_body().expect("column body");
    body.dex.history = None;
    let back = SideTurn::from_matrix([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]], [0.0; 3]).expect("turn back");
    let turned = CarriedStock::Column(body).carry_through(&CarryTurn::Side(side())).expect("side-on");
    // The premise: the turned body's own read back sits off the block's cells.
    let CarriedStock::Column(t) = &turned else { panic!("a column body") };
    let hull = t.column_side(&back).expect("hull back");
    let off = |v: f64| ((v / 0.5) - (v / 0.5).round()).abs() > 0.1;
    assert!(off(hull.dex.x0) || off(hull.dex.y0), "the read back lands on the block's cells: {} {}", hull.dex.x0, hull.dex.y0);
    let home = turned.carry_through(&CarryTurn::Side(back)).expect("back").into_body().expect("column body");
    // Every column a tap's reading would take (centre within the radius,
    // less a cell, plus half a cell's diagonal) is open to the floor.
    let d = &home.dex;
    let reach = 1.9 - d.cell + 0.5 * d.cell * std::f64::consts::SQRT_2;
    let mut read = 0;
    for jy in 0..d.ny {
        for jx in 0..d.nx {
            let c = d.center(jx, jy);
            if (c.x - 10.0).hypot(c.y - 6.0) > reach {
                continue;
            }
            read += 1;
            let k = jx + jy * d.nx;
            let t = if home.empty_at(k) { f64::NEG_INFINITY } else { d.top_at(k) };
            assert!(t <= 4.0 + 1e-9, "the hole is filled at ({}, {}): top {t}", c.x, c.y);
        }
    }
    assert!(read >= 30, "only {read} columns read in the hole");
    for (x, y) in [(3.25, 3.25), (16.75, 9.25), (10.25, 1.25), (5.25, 6.25)] {
        let t = top_at(&home, x, y);
        assert!((t - 10.0).abs() < 1e-9, "the block lost material at ({x}, {y}): top {t}");
    }
}

/// A read laid on a kept body's cells keeps its walls where they are. The
/// read's cells sit an eighth of a cell off the kept body's, with a wall at
/// y = 6 (5 tall below it, 10 above), and each kept column takes the read's
/// column under its centre. Taking the highest of the read's columns its
/// cell overlaps stood the column at y 5.75 at 10: the wall moved into the
/// air by up to a cell, and a shank over it read stock that is not there.
#[test]
fn a_read_laid_on_the_kept_cells_keeps_its_walls_where_they_are() {
    use super::super::carry_exact::Frame;
    let kept = Body::on_floor(Dexel::block(0.0, 0.0, 20.0, 12.0, 10.0, 0.5).expect("kept block"), 0.0);
    let mut read = Body::on_floor(Dexel::block(0.0, -0.125, 20.0, 12.375, 10.0, 0.5).expect("read block"), 0.0);
    read.dex.history = None;
    for jy in 0..read.dex.ny {
        for jx in 0..read.dex.nx {
            if read.dex.center(jx, jy).y < 6.0 {
                read.dex.lower(jx + jy * read.dex.nx, 5.0);
            }
        }
    }
    let out = read.remember(kept.memory_through(Frame::IDENTITY, true));
    let d = &out.dex;
    assert!(d.x0.abs() < 1e-12 && d.y0.abs() < 1e-12, "not laid on the kept cells: {} {}", d.x0, d.y0);
    for jy in 0..d.ny {
        for jx in 0..d.nx {
            let (c, k) = (d.center(jx, jy), jx + jy * d.nx);
            let want = if c.y < 6.0 { 5.0 } else { 10.0 };
            let t = d.top_at(k);
            assert!((t - want).abs() < 1e-9, "the wall moved: the column at ({}, {}) stands {t}, not {want}", c.x, c.y);
        }
    }
}

/// A kept column that holds no material can still carry a top: the
/// last the column store wrote there, its floor above it or none at
/// all. Laid on the kept cells, such a column must not stand higher
/// than the read under its centre, nor at all where the read has none:
/// the checks read tops, and a stale top beside the part reads as a
/// wall the holder meets.
#[test]
fn a_kept_column_that_holds_no_material_stands_no_higher_than_the_read() {
    use super::super::carry_exact::Frame;
    let mut kept = Body::on_floor(Dexel::block(0.0, 0.0, 20.0, 13.0, 10.0, 0.5).expect("kept block"), 0.0);
    let mut read = Body::on_floor(Dexel::block(0.0, 0.0, 20.0, 12.0, 10.0, 0.5).expect("read block"), 0.0);
    read.dex.history = None;
    // The kept body's last row (beyond the read) and its row at y 1.25
    // hold no material: no floor under a top of 10.
    for jy in 0..kept.dex.ny {
        for jx in 0..kept.dex.nx {
            let y = kept.dex.center(jx, jy).y;
            if (y - 12.75).abs() < 1e-9 || (y - 1.25).abs() < 1e-9 {
                kept.floor[jx + jy * kept.dex.nx] = f64::INFINITY;
            }
        }
    }
    // The read stands at 7 along y 1.25, over the kept body's empty row:
    // what the read holds there was gone before the turn.
    for jy in 0..read.dex.ny {
        for jx in 0..read.dex.nx {
            if (read.dex.center(jx, jy).y - 1.25).abs() < 1e-9 {
                read.dex.lower(jx + jy * read.dex.nx, 7.0);
            }
        }
    }
    let out = read.remember(kept.memory_through(Frame::IDENTITY, true));
    let d = &out.dex;
    assert!(d.x0.abs() < 1e-12 && d.y0.abs() < 1e-12, "not laid on the kept cells: {} {}", d.x0, d.y0);
    for jy in 0..d.ny {
        for jx in 0..d.nx {
            let (c, k) = (d.center(jx, jy), jx + jy * d.nx);
            let t = d.top_at(k);
            if c.y > 12.0 || (c.y - 1.25).abs() < 1e-9 {
                assert!(t < -1e9, "the column at ({}, {}) held no material before the turn yet stands {t}", c.x, c.y);
            } else {
                assert!((t - 10.0).abs() < 1e-9, "the column at ({}, {}) stands {t}, not 10", c.x, c.y);
            }
        }
    }
}

#[test]
fn a_column_the_memory_clears_stays_air_when_the_part_is_turned_over() {
    use super::super::carry_exact::Frame;
    let kept = Body::on_floor(Dexel::block(0.0, 0.0, 20.0, 13.0, 10.0, 0.5).expect("kept block"), 0.0);
    let mut read = Body::on_floor(Dexel::block(0.0, 0.0, 20.0, 12.0, 10.0, 0.5).expect("read block"), 0.0);
    read.dex.history = None;
    let out = read.remember(kept.memory_through(Frame::IDENTITY, true));
    // End for end about X: y to 13 - y, z to 10 - z. The kept rows past
    // the read (y 12 to 13) land at y 0 to 1.
    let turn = LatticeTurn::from_matrix([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], [0.0, 13.0, 10.0])
        .expect("end for end");
    let over = out.carry(&turn).expect("turned over");
    let d = &over.dex;
    for jy in 0..d.ny {
        for jx in 0..d.nx {
            let (c, k) = (d.center(jx, jy), jx + jy * d.nx);
            let t = d.top_at(k);
            if c.y < 1.0 {
                assert!(t < -1e9, "the cleared column at ({}, {}) stands {t} turned over, not air", c.x, c.y);
            } else {
                assert!((t - 10.0).abs() < 1e-9, "the column at ({}, {}) stands {t}, not 10", c.x, c.y);
            }
        }
    }
}

/// The turn back from `side`: the old y onto the tool axis again.
fn back() -> SideTurn {
    SideTurn::from_matrix(
        [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]],
        [0.0; 3],
    )
    .expect("turn back")
}

fn cut_with(stock: &mut CarriedStock, moves: &[Move], radius: f64, ball: bool, cone: Option<f64>) {
    stock
        .simulate(&[SimOp {
            moves,
            radius,
            ball,
            cone: cone.map(crate::stock_sim::Cone::sharp),
            corner: None,
        }])
        .expect("cut");
}

#[test]
fn the_broad_phase_reads_what_every_cut_reads() {
    // Every reach rule on the machined block: straight moves, an XY arc,
    // an XZ arc, a ball and a cone. Turned side-on, each column the read
    // wrote (each column testing only its tile's cuts) is the column read
    // against every cut.
    let mut stock = CarriedStock::Column(machined());
    let xy = feed((16.0, 4.0, 7.0), (12.0, 8.0, 7.0)).with_arc(crate::geo2d::Point2::new(16.0, 8.0), false);
    // A quarter of a vertical circle, down from z 9 to z 7 (a vertical
    // arc never passes a z extreme inside its sweep).
    let xz = feed((14.0, 2.0, 9.0), (16.0, 2.0, 7.0)).with_arc_in(
        crate::geo2d::Point2::new(16.0, 9.0),
        false,
        crate::cl::ArcPlane::Xz,
    );
    cut_with(&mut stock, &[xy, xz], 1.0, false, None);
    cut_with(&mut stock, &[feed((15.0, 10.0, 8.0), (19.0, 10.0, 6.0))], 1.5, true, None);
    cut_with(&mut stock, &[feed((2.0, 10.0, 10.5), (2.0, 10.0, 7.0))], 1.0, false, Some(0.6));
    let body = stock.into_body().expect("column body");
    let exact = body
        .exact_side(&side())
        .expect("retained cuts")
        .expect("inside the budgets");
    let h = exact.dex.history.as_ref().expect("retained cuts");
    let d = &exact.dex;
    let mut culled = 0;
    for iy in 0..d.ny {
        for ix in 0..d.nx {
            let (x, y) = (d.x0 + (ix as f64 + 0.5) * d.cell, d.y0 + (iy as f64 + 0.5) * d.cell);
            culled += h
                .cuts
                .iter()
                .filter(|c| {
                    let b = c.reach();
                    x < b[0] || x > b[1] || y < b[2] || y > b[3]
                })
                .count();
            let all = h.spans(x, y).expect("every cut");
            let k = ix + iy * d.nx;
            match (all.first(), all.last()) {
                (Some(f), Some(t)) => {
                    assert_eq!(exact.floor_at(k), f.0, "floor at ({x}, {y})");
                    assert_eq!(d.top_at(k), t.1, "top at ({x}, {y})");
                }
                _ => assert!(exact.empty_at(k), "({x}, {y}) is air against every cut"),
            }
        }
    }
    assert!(culled > 0, "no cut was ever skipped: the broad phase was not tested");
}

#[test]
fn past_the_read_budget_the_hull_keeps_the_cuts_for_the_turn_back() {
    // A 20 x 12 x 10 block on a 0.1 lattice: 800 passes along X beside
    // one edge, 2 to 3.9 high, then a 2 mm drill at (10, 6) to z 3.
    // Turned side-on, each pass reaches up the new lattice through 70 to
    // 90 of its 100 rows, across all 200 columns: past ten million
    // pairs, so the turn takes the column hull, which fills the hole (it
    // runs across the new tool axis). The hull keeps the cuts, unread, and
    // a cut made in its own setup joins them. Turned back, each pass
    // reaches only the rows beside its edge: the read is exact, the hole
    // is open to its floor and the side hole is a cavity again.
    let mut stock = CarriedStock::Column(Body::on_floor(
        Dexel::block(0.0, 0.0, 20.0, 12.0, 10.0, 0.1).expect("block"),
        0.0,
    ));
    let passes: Vec<Move> = (0..800)
        .map(|i| {
            let z = 2.0 + f64::from(i % 20) * 0.1;
            feed((-5.0, 1.0, z), (25.0, 1.0, z))
        })
        .collect();
    cut_with(&mut stock, &passes, 1.0, false, None);
    let drill = Move::new(
        MoveKind::Plunge,
        Point3::new(10.0, 6.0, 12.0),
        Point3::new(10.0, 6.0, 3.0),
        Some(100.0),
    );
    cut_with(&mut stock, &[drill], 1.0, false, None);
    let body = stock.into_body().expect("column body");
    assert_eq!(
        body.exact_side(&side())
            .expect("retained cuts")
            .err()
            .as_deref(),
        Some(READ_BUDGET)
    );
    let hull = body.carry_side(&side()).expect("the column hull");
    let kept = hull.dex.history.as_ref().expect("the hull keeps the cuts");
    assert!(!kept.active, "the hull's cuts wait for the next turn");
    assert_eq!(kept.cuts.len(), body.dex.history.as_ref().expect("retained cuts").cuts.len());
    // A 2 mm drill into the face the turn put up, at the old (15, z 5),
    // 4 deep: the columns take it and so do the kept cuts.
    let mut stock = CarriedStock::Column(hull);
    let side_drill = Move::new(
        MoveKind::Plunge,
        Point3::new(15.0, -5.0, 14.0),
        Point3::new(15.0, -5.0, 8.0),
        Some(100.0),
    );
    cut_with(&mut stock, &[side_drill], 1.0, false, None);
    let back = stock
        .into_body()
        .expect("column body")
        .carry_side(&back())
        .expect("turned back");
    assert!(back.dex.history.as_ref().is_some_and(|h| h.active), "read exactly");
    let d = &back.dex;
    let k = ((10.05 - d.x0) / d.cell) as usize + ((6.05 - d.y0) / d.cell) as usize * d.nx;
    assert!((d.top_at(k) - 3.0).abs() < 1e-6, "top in the hole {}", d.top_at(k));
    // The side hole crosses the column at (15, 10) from z 4 to z 6.
    let k = ((15.05 - d.x0) / d.cell) as usize + ((10.05 - d.y0) / d.cell) as usize * d.nx;
    let spans = back.material_spans_at(k).expect("exact spans");
    assert!(
        spans.len() == 2 && (spans[0].1 - 4.0).abs() < 0.01 && (spans[1].0 - 6.0).abs() < 0.01,
        "the side hole at (15, 10): {spans:?}"
    );
}

#[test]
fn a_hole_across_the_turn_comes_back_past_the_old_budget() {
    // A 20 x 12 x 10 block on a 0.1 lattice: 600 face passes over its top,
    // then a 2 mm drill at (10, 6) to z 3. Turned side-on, the read has
    // 200 x 100 columns: every column against every cut is over ten
    // million, and the column hull filled the hole, which runs across the
    // new tool axis. Each column reading only its tile's cuts, the read
    // stays exact and the cuts ride on: turned back, the hole is open to
    // its floor.
    let mut stock = CarriedStock::Column(Body::on_floor(
        Dexel::block(0.0, 0.0, 20.0, 12.0, 10.0, 0.1).expect("block"),
        0.0,
    ));
    let passes: Vec<Move> = (0..600)
        .map(|i| {
            let y = f64::from(i % 60) * 0.2;
            feed((-5.0, y, 9.9), (25.0, y, 9.9))
        })
        .collect();
    cut_with(&mut stock, &passes, 1.0, false, None);
    let drill = Move::new(
        MoveKind::Plunge,
        Point3::new(10.0, 6.0, 12.0),
        Point3::new(10.0, 6.0, 3.0),
        Some(100.0),
    );
    cut_with(&mut stock, &[drill], 1.0, false, None);
    let body = stock.into_body().expect("column body");
    let cuts = body.dex.history.as_ref().expect("retained cuts").cuts.len();
    let turned = body
        .exact_side(&side())
        .expect("retained cuts")
        .expect("inside the budget");
    assert!(
        turned.dex.nx * turned.dex.ny * (cuts + 1) > 10_000_000,
        "{} x {} columns and {cuts} cuts were inside the old budget",
        turned.dex.nx,
        turned.dex.ny
    );
    let back = turned.carry_side(&back()).expect("turned back");
    let d = &back.dex;
    let k = ((10.05 - d.x0) / d.cell) as usize + ((6.05 - d.y0) / d.cell) as usize * d.nx;
    assert!((d.top_at(k) - 3.0).abs() < 1e-6, "the hole stands at {}", d.top_at(k));
}
