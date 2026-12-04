//! #5448: law (c4) judges an upright band no wider than the cutter above
//! the flutes. Law (c) excuses such a band as standing in the flutes'
//! kerf, but the kerf reaches only the flute length above the tip. A D10
//! cutter with 15 mm of flute and a D10 shank runs an outside contour
//! round a made-up 40 x 30 part, 25 mm below the top of an 80 x 60 block:
//! in one level the shank runs in 10 mm of solid stock and every contour
//! move is a shank hit; in 5 mm levels, with a 25 mm flute, or as a plunge
//! (a hole cut all the way down) it is clear. A ramp that goes deeper
//! into the block than the flutes reach, and an arbor narrower than its
//! head, are read the same way. The program ahead that faced the block below the flutes' reach
//! acquits the hit; one that left the block above it does not. A program ahead whose grid covers
//! less than the block (a body carried in from an earlier setup, cut smaller) leaves air past its
//! edge, as law (c)'s re-read reads it: the hit is acquitted there, and a tall column on the grid
//! still convicts.
//!
//! Provenance: our own fixtures, specced from the #5448 report and the
//! shop rule that the axial depth of cut stays within the flute length;
//! no vendor material.
//!
//! Gate map: covers camcraft_sim::verify (kerf_reach, reach,
//! prior::acquit_reach_by_prior).

use camcraft_sim::cl::{Move, MoveKind, Toolpath};
use camcraft_sim::geo2d::{Loop, Point2, Region};
use camcraft_sim::geometry::Point3;
use camcraft_sim::stock_sim::{Columns, Dexel};
use camcraft_sim::verify::{Mode, ToolGeom, VerifyContext, Warning, acquit_reach_by_prior, verify};

/// The block's top.
const TOP: f64 = 40.0;

/// The block's bounds (x0, y0, x1, y1).
const BLOCK: [f64; 4] = [-40.0, -30.0, 40.0, 30.0];

fn sq(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    let pts = vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)];
    match Loop::new(pts) {
        Ok(l) => l,
        Err(e) => panic!("loop: {e:?}"),
    }
}

fn reg(loops: Vec<Loop>) -> Region {
    match Region::new(loops) {
        Ok(r) => r,
        Err(e) => panic!("region: {e:?}"),
    }
}

fn mv(kind: MoveKind, a: (f64, f64, f64), b: (f64, f64, f64)) -> Move {
    let feed = (kind != MoveKind::Rapid).then_some(500.0);
    Move::new(kind, Point3::new(a.0, a.1, a.2), Point3::new(b.0, b.1, b.2), feed)
}

/// A D10 end mill with `flute` mm of flute, a shank of radius `shank_r`
/// 35 long and a D40 holder.
fn mill(flute: f64, shank_r: f64) -> ToolGeom {
    ToolGeom { radius: 5.0, nose_radius: 0.0, flute_len: flute, shank_radius: shank_r, shank_len: 35.0, holder_radius: 20.0, holder_len: 40.0 }
}

/// The outside contour of the 40 x 30 part at `z`: four feeds round
/// X +-25, Y +-20 from the corner (25, -20).
fn ring(m: &mut Vec<Move>, z: f64) {
    let c = [(25.0, -20.0), (25.0, 20.0), (-25.0, 20.0), (-25.0, -20.0), (25.0, -20.0)];
    for k in 0..4 {
        m.push(mv(MoveKind::Feed, (c[k].0, c[k].1, z), (c[k + 1].0, c[k + 1].1, z)));
    }
}

/// A rapid over the corner, a plunge to the first level, each level's
/// ring, a feed down to the next.
fn contour(levels: &[f64]) -> Vec<Move> {
    let mut m = vec![mv(MoveKind::Rapid, (25.0, -20.0, 50.0), (25.0, -20.0, 45.0))];
    let mut z0 = 45.0;
    for &z in levels {
        m.push(mv(MoveKind::Plunge, (25.0, -20.0, z0), (25.0, -20.0, z)));
        ring(&mut m, z);
        z0 = z;
    }
    m
}

fn path(moves: Vec<Move>) -> Toolpath {
    Toolpath { moves, ..Toolpath::default() }
}

/// `moves` with `tool` in `mode`: round the part (`part`) or over the
/// whole block.
/// `prior`: the program ahead's grid, its top and its bounds (x0, y0, x1, y1).
/// `exact`: the program ahead read again where the grid convicts.
fn judge_with(
    moves: &[Move],
    tool: &ToolGeom,
    mode: Mode,
    part: bool,
    prior: Option<(f64, [f64; 4])>,
    exact: Option<&dyn Fn(Point2, f64, f64) -> f64>,
) -> Vec<Warning> {
    let block = || sq(-40.0, -30.0, 40.0, 30.0);
    let region = if part { reg(vec![block(), sq(-20.0, -15.0, 20.0, 15.0)]) } else { reg(vec![block()]) };
    let stock = reg(vec![block()]);
    let cx = VerifyContext {
        region: &region,
        stock: Some(&stock),
        tool,
        mode,
        stock_top_z: TOP,
        clearance_z: 50.0,
        gouge_tol: 0.01,
        z_tol: 0.05,
        ..Default::default()
    };
    let p = path(moves.to_vec());
    let mut w = verify(&p, &cx);
    if let Some((top, [x0, y0, x1, y1])) = prior {
        let dex = match Dexel::block(x0, y0, x1, y1, top, 0.5) {
            Ok(d) => d,
            Err(e) => panic!("prior: {e:?}"),
        };
        acquit_reach_by_prior(&p, &cx, &[], &Columns::of_grid(&dex), exact, 0.05, &mut w);
    }
    w
}

fn judge(moves: &[Move], tool: &ToolGeom) -> Vec<Warning> {
    judge_with(moves, tool, Mode::Boundary, true, None, None)
}

/// The moves the shank law named on stock, in order.
fn shank_hits(w: &[Warning]) -> Vec<usize> {
    w.iter()
        .filter_map(|w| match *w {
            Warning::ShankHit { at, part } => {
                assert!(!part, "the band's disc is inside the cutter's: stock, never the part: {w:?}");
                Some(at)
            }
            _ => None,
        })
        .collect()
}

#[test]
fn one_level_deeper_than_the_flutes_puts_the_shank_in_stock() {
    let w = judge(&contour(&[15.0]), &mill(15.0, 5.0));
    // The plunge (1) cut its own column; every ring move runs the shank
    // through the 10 mm of block the flutes left above Z 30.
    assert_eq!(shank_hits(&w), vec![2, 3, 4, 5], "{w:?}");
    assert!(w.iter().any(Warning::blocks_post), "a shank in stock holds the post: {w:?}");
}

#[test]
fn levels_within_the_flute_keep_the_shank_clear() {
    let w = judge(&contour(&[35.0, 30.0, 25.0, 20.0, 15.0]), &mill(15.0, 5.0));
    assert_eq!(shank_hits(&w), Vec::<usize>::new(), "{w:?}");
}

#[test]
fn a_flute_that_reaches_the_level_keeps_the_shank_clear() {
    // 25 mm of flute: exactly the depth.
    let w = judge(&contour(&[15.0]), &mill(25.0, 5.0));
    assert_eq!(shank_hits(&w), Vec::<usize>::new(), "{w:?}");
}

#[test]
fn a_plunge_cuts_its_own_column_all_the_way_down() {
    let moves = [mv(MoveKind::Rapid, (30.0, 0.0, 50.0), (30.0, 0.0, 45.0)), mv(MoveKind::Plunge, (30.0, 0.0, 45.0), (30.0, 0.0, 15.0))];
    assert_eq!(shank_hits(&judge(&moves, &mill(15.0, 5.0))), Vec::<usize>::new());
}

#[test]
fn a_ramp_deeper_than_the_flutes_reach_puts_the_shank_in_stock() {
    let ramp = |z1: f64| [mv(MoveKind::Rapid, (-30.0, 0.0, 50.0), (-30.0, 0.0, TOP)), mv(MoveKind::Feed, (-30.0, 0.0, TOP), (10.0, 0.0, z1))];
    let tool = mill(15.0, 5.0);
    // Down 30 in one pass: from Z 25 the block ahead stands over the flutes.
    assert_eq!(shank_hits(&judge_with(&ramp(10.0), &tool, Mode::Area, false, None, None)), vec![1]);
    // Down 12: within the flutes the whole way.
    assert_eq!(shank_hits(&judge_with(&ramp(28.0), &tool, Mode::Area, false, None, None)), Vec::<usize>::new());
}

#[test]
fn an_arbor_narrower_than_its_head_is_read_the_same_way() {
    let arbor = mill(15.0, 3.0);
    assert_eq!(shank_hits(&judge(&contour(&[15.0]), &arbor)), vec![2, 3, 4, 5]);
    assert_eq!(shank_hits(&judge(&contour(&[35.0, 30.0, 25.0, 20.0, 15.0]), &arbor)), Vec::<usize>::new());
}

#[test]
fn the_program_ahead_that_faced_below_the_flutes_reach_acquits_the_hit() {
    let (moves, tool) = (contour(&[15.0]), mill(15.0, 5.0));
    // Faced to Z 28: under the flutes' reach (Z 30) everywhere.
    let w = judge_with(&moves, &tool, Mode::Boundary, true, Some((28.0, BLOCK)), None);
    assert_eq!(shank_hits(&w), Vec::<usize>::new(), "{w:?}");
    // Faced only to Z 35: 5 mm still stands over the flutes.
    let w = judge_with(&moves, &tool, Mode::Boundary, true, Some((35.0, BLOCK)), None);
    assert_eq!(shank_hits(&w), vec![2, 3, 4, 5], "{w:?}");
}

#[test]
fn past_a_program_ahead_smaller_than_the_block_is_air() {
    let (moves, tool) = (contour(&[15.0]), mill(15.0, 5.0));
    // The body carried in stands only to X +-27, Y +-22: the shank's disc
    // round the ring reaches X +-30, Y +-25, over the block the setup
    // declares but past every column the program ahead holds.
    let carried = [-27.0, -22.0, 27.0, 22.0];
    let w = judge_with(&moves, &tool, Mode::Boundary, true, Some((28.0, carried)), None);
    assert_eq!(shank_hits(&w), Vec::<usize>::new(), "{w:?}");
    // Its columns 5 mm over the flutes' reach still meet the shank.
    let w = judge_with(&moves, &tool, Mode::Boundary, true, Some((35.0, carried)), None);
    assert_eq!(shank_hits(&w), vec![2, 3, 4, 5], "{w:?}");
}

#[test]
fn a_grid_that_still_convicts_is_read_again_exactly() {
    let (moves, tool) = (contour(&[15.0]), mill(15.0, 5.0));
    // The grid says the program ahead left the block at Z 35, 5 mm over
    // the flutes' reach (Z 30); read again, it took everything to Z 28.
    let asked = std::cell::Cell::new(f64::INFINITY);
    let cut: &dyn Fn(Point2, f64, f64) -> f64 = &|_, lo, _| {
        asked.set(asked.get().min(lo));
        lo
    };
    let w = judge_with(&moves, &tool, Mode::Boundary, true, Some((35.0, BLOCK)), Some(cut));
    assert_eq!(shank_hits(&w), Vec::<usize>::new(), "{w:?}");
    // Asked only over the flutes' reach, where the grid convicts.
    assert!(asked.get() >= 30.0 && asked.get() < 35.0, "asked from Z {}", asked.get());
    // Read again, Z 33 still stands: the shank meets it.
    let stands: &dyn Fn(Point2, f64, f64) -> f64 = &|_, lo, hi| hi.min(33.0).max(lo);
    let w = judge_with(&moves, &tool, Mode::Boundary, true, Some((35.0, BLOCK)), Some(stands));
    assert_eq!(shank_hits(&w), vec![2, 3, 4, 5], "{w:?}");
    // A column it cannot read keeps the grid's word.
    let unread: &dyn Fn(Point2, f64, f64) -> f64 = &|_, _, hi| hi;
    let w = judge_with(&moves, &tool, Mode::Boundary, true, Some((35.0, BLOCK)), Some(unread));
    assert_eq!(shank_hits(&w), vec![2, 3, 4, 5], "{w:?}");
}
