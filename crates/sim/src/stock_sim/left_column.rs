//! One column of the program ahead, read exactly (#5448): law (c4)'s
//! re-read. The prior grid is a column grid carried through each turn
//! between setups, and a turned face reads up to a cell and a half
//! outside the real stock, so a band can convict on material the
//! program ahead already took. A conviction is read again on one column
//! of voxels at its point: the stock's own mesh, each setup's own moves.

use super::{standing, Bits, Grid, Point2, Point3, SetupCut, StockError, Within};

/// The top of the material standing at `q` between `lo` and `hi`, read
/// on a column of `edge` voxels with each setup's envelope on half that:
/// `None` when nothing stands there. A voxel stands by its centre and an
/// envelope column by its own, so the top read is the highest standing
/// voxel's centre plus a voxel and a half: never under the material's
/// own top. A point within half an envelope column of a wall the program
/// ahead cut reads either side of it. A long column turned on its side
/// in a setup's frame is cut there on a coarser envelope (its length
/// over a thousand), so read the short span that matters.
///
/// # Errors
/// The column or a setup's envelope is invalid (not finite, empty).
pub fn top_at(within: &[Within], setups: &[SetupCut], q: Point2, (lo, hi): (f64, f64), edge: f64) -> Result<Option<f64>, StockError> {
    let e = edge / 2.0;
    let bx = (Point3::new(q.x - e, q.y - e, lo), Point3::new(q.x + e, q.y + e, hi));
    let g = Grid::of(bx.0, bx.1, edge)?;
    let rest = standing(within, setups, &g, e, &Bits::new(g.len()), &vec![false; g.nx * g.ny])?;
    Ok(rest.ones().map(|v| g.ijk(v)).map(|(i, j, k)| g.centre(i, j, k).z + 1.5 * g.h).reduce(f64::max))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cl::{Move, MoveKind};
    use crate::geometry::Triangle;
    use crate::stock_sim::{Body, Dexel, Rigid, SimOp};

    /// An 80 x 60 x 40 block's mesh, outward, on Z 0..40.
    fn block() -> Vec<Triangle> {
        let (x0, y0, z0, x1, y1, z1) = (-40.0, -30.0, 0.0, 40.0, 30.0, 40.0);
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        let quad = |a: Point3, b: Point3, c: Point3, d: Point3| [Triangle::new(a, b, c), Triangle::new(a, c, d)];
        let mut f = Vec::new();
        f.extend(quad(p(x0, y0, z0), p(x0, y1, z0), p(x1, y1, z0), p(x1, y0, z0)));
        f.extend(quad(p(x0, y0, z1), p(x1, y0, z1), p(x1, y1, z1), p(x0, y1, z1)));
        f.extend(quad(p(x0, y0, z0), p(x1, y0, z0), p(x1, y0, z1), p(x0, y0, z1)));
        f.extend(quad(p(x0, y1, z0), p(x0, y1, z1), p(x1, y1, z1), p(x1, y1, z0)));
        f.extend(quad(p(x0, y0, z0), p(x0, y0, z1), p(x0, y1, z1), p(x0, y1, z0)));
        f.extend(quad(p(x1, y0, z0), p(x1, y1, z0), p(x1, y1, z1), p(x1, y0, z1)));
        f
    }

    fn feed(a: (f64, f64, f64), b: (f64, f64, f64)) -> Move {
        Move::new(MoveKind::Feed, Point3::new(a.0, a.1, a.2), Point3::new(b.0, b.1, b.2), Some(500.0))
    }

    /// The first setup takes the block's +X end down to Z 30 with a D10
    /// flat (one pass along Y at X 40, so X 35..45 is cut). The block is
    /// then turned a quarter about Y: the second setup's frame maps the
    /// first's (x, y, z) to (40 - z, y, x), its top the old +X end.
    #[test]
    fn a_column_reads_what_the_setups_ahead_left_through_a_turn() {
        let mesh = block();
        let body = match Dexel::block(-40.0, -30.0, 40.0, 30.0, 40.0, 10.0) {
            Ok(d) => Body::on_floor(d, 0.0),
            Err(e) => panic!("{e:?}"),
        };
        let pass = [feed((40.0, -40.0, 30.0), (40.0, 40.0, 30.0))];
        let ops = [SimOp { moves: &pass, radius: 5.0, ball: false, cone: None, corner: None }];
        // The second setup's frame from the first's, and back.
        let turn = Rigid { r: [[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]], t: [40.0, 0.0, 0.0] };
        let back = turn.inverse();
        let within = [Within { body: &body, to_setup: back, facets: &mesh }];
        let setups = [SetupCut { to_setup: back, ops: &ops }];
        let top = |x: f64, y: f64| match top_at(&within, &setups, Point2::new(x, y), (30.0, 45.0), 0.05) {
            Ok(t) => t,
            Err(e) => panic!("{e:?}"),
        };
        // Second-frame (x, y) = first-frame z 40 - x: x 5 is the old Z 35,
        // which stood above the pass; the old +X end is now the top,
        // first-frame X 40 at second-frame Z 40, cut back to X 35.
        let near = |t: Option<f64>, want: f64| t.is_some_and(|t| t >= want && t <= want + 0.1);
        assert!(near(top(5.0, 0.0), 35.0), "over the pass, the end stands to X 35: {:?}", top(5.0, 0.0));
        assert!(near(top(15.0, 0.0), 40.0), "below the pass, the block's end: {:?}", top(15.0, 0.0));
        // Past the block's side (second-frame y 30) nothing stands.
        assert_eq!(top(15.0, 31.0), None);
        // Over the old Z 40 face (second-frame x < 0) is air.
        assert_eq!(top(-1.0, 0.0), None);
        // The same column through the plain grid's frame: no turn.
        let plain = [Within { body: &body, to_setup: Rigid::IDENTITY, facets: &mesh }];
        let flat = [SetupCut { to_setup: Rigid::IDENTITY, ops: &ops }];
        let t = top_at(&plain, &flat, Point2::new(38.0, 0.0), (0.0, 50.0), 0.05);
        assert!(t.as_ref().is_ok_and(|t| near(*t, 30.0)), "under the pass the block is cut to Z 30: {t:?}");
    }

    /// A column's box, one voxel across, can round to two: 5 +- 0.025 is
    /// 1.0000000000000142 voxels of 0.05. The second column sits past each
    /// setup's envelope cut over the box as asked, and read there it was
    /// never cut: the block stood whole over a pass that took it.
    #[test]
    fn a_column_box_rounded_to_two_columns_is_read_under_the_cuts() {
        let mesh = block();
        let body = match Dexel::block(-40.0, -30.0, 40.0, 30.0, 40.0, 10.0) {
            Ok(d) => Body::on_floor(d, 0.0),
            Err(e) => panic!("{e:?}"),
        };
        // A D20 takes the block down to Z 30 along X 5, Y -10..20.
        let pass = [feed((5.0, -10.0, 30.0), (5.0, 20.0, 30.0))];
        let ops = [SimOp { moves: &pass, radius: 10.0, ball: false, cone: None, corner: None }];
        let within = [Within { body: &body, to_setup: Rigid::IDENTITY, facets: &mesh }];
        let setups = [SetupCut { to_setup: Rigid::IDENTITY, ops: &ops }];
        let t = top_at(&within, &setups, Point2::new(5.0, 5.0), (30.5, 45.0), 0.05);
        assert!(matches!(t, Ok(None)), "nothing stands over Z 30 under the pass: {t:?}");
    }

    #[test]
    fn then_composes_in_order() {
        let a = Rigid { r: [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]], t: [1.0, 2.0, 3.0] };
        let b = Rigid { r: [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]], t: [-4.0, 0.5, 7.0] };
        let p = Point3::new(0.3, -1.7, 2.9);
        let (one, two) = (a.then(&b).apply(p), b.apply(a.apply(p)));
        assert!((one.x - two.x).abs() + (one.y - two.y).abs() + (one.z - two.z).abs() < 1e-12, "{one:?} {two:?}");
        let id = a.then(&a.inverse()).apply(p);
        assert!((id.x - p.x).abs() + (id.y - p.y).abs() + (id.z - p.z).abs() < 1e-12, "{id:?}");
    }
}
