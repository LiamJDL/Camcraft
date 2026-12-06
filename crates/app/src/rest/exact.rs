//! The program ahead read again exactly at one column (#5448): law (c4)'s
//! re-read where the prior grid still convicts. The grid is carried
//! through each turn between setups, and a turned face reads up to a
//! cell and a half outside the real stock; the column is read from the
//! origin setup's own stock mesh and each setup's own moves in that
//! setup's frame (`stock_sim::top_at`), as the program's leftover
//! reading does (#5449).
//!
//! Provenance: our own design (a voxel column over the stock mesh and
//! each setup's swept envelope); no vendor material consulted.

use super::across::Chain;
use super::ahead::Ahead;
use crate::geo2d::Point2;
use crate::geometry::Triangle;
use crate::stock_sim::{top_at, Body, Dexel, Rigid, SetupCut, SimOp, Within};
use flecs_ecs::prelude::World;

/// The column's voxel edge, mm; each setup's envelope is cut on half.
const EDGE: f64 = 0.05;

/// The origin setup's stock and each segment's frame from the origin's,
/// taken from the world with the plan.
pub(super) struct Frames {
    stock: Vec<Triangle>,
    body: Body,
    frames: Vec<Rigid>,
}

/// The program ahead, kept after its grid is cut, for the exact re-read.
pub struct ExactAhead {
    frames: Frames,
    ops: Vec<Vec<Ahead>>,
}

/// The origin's stock mesh and every segment's frame, or `None` when the
/// stock has no mesh to read or a frame cannot be found.
pub(super) fn frames_of(world: &World, chain: &Chain, origin: &Option<String>) -> Option<Frames> {
    let stock = crate::stock_view::stock_facets(world, origin.as_deref()).ok().filter(|f| !f.is_empty())?;
    let frames = chain.segments.iter().map(|s| crate::stock_sim::left::rigid(world, origin, &s.setup)).collect::<Result<Vec<_>, _>>().ok()?;
    // A column the mesh does not close stands anywhere in the mesh's box:
    // more material, never less.
    let (lo, hi) = crate::stock_view::bounds(&stock)?;
    let cell = (hi.x - lo.x).max(hi.y - lo.y) / 16.0;
    let body = Body::on_floor(Dexel::block(lo.x, lo.y, hi.x, hi.y, hi.z, cell).ok()?, lo.z);
    Some(Frames { stock, body, frames })
}

impl Frames {
    /// With the plan's cut operations, segment by segment; `None` when a
    /// turning insert is among them (its nose is not swept here).
    pub(super) fn with_ops(self, ops: Vec<Vec<Ahead>>) -> Option<ExactAhead> {
        (ops.len() == self.frames.len() && ops.iter().flatten().all(|a| a.nose.is_none())).then_some(ExactAhead { frames: self, ops })
    }
}

impl ExactAhead {
    /// The top the program ahead leaves standing at `q` between `lo` and
    /// `hi`: `lo` when nothing stands there, `hi` when the column cannot
    /// be read. `q` is in the consumer's frame, turned about Z by `yaw`
    /// when its operation is generated in a turned frame (#760).
    pub fn top(&self, yaw: Option<(Point2, f64)>, q: Point2, lo: f64, hi: f64) -> f64 {
        let f = &self.frames;
        let Some(consumer) = f.frames.last() else { return hi };
        let back = yaw_back(yaw).then(&consumer.inverse());
        let ops: Vec<Vec<SimOp>> = self
            .ops
            .iter()
            .map(|s| s.iter().map(|a| SimOp { moves: &a.moves, radius: a.radius, ball: a.ball, cone: crate::stock_sim::Cone::of(a.cone, a.flat), corner: a.corner }).collect())
            .collect();
        let setups: Vec<SetupCut> = f.frames.iter().zip(&ops).map(|(r, o)| SetupCut { to_setup: back.then(r), ops: o }).collect();
        let within = [Within { body: &f.body, to_setup: back, facets: &f.stock }];
        match top_at(&within, &setups, q, (lo, hi), EDGE) {
            Ok(t) => t.map_or(lo, |t| t.min(hi)),
            Err(e) => {
                tracing::debug!("the program ahead could not be read again at ({:.3}, {:.3}): {e}", q.x, q.y);
                hi
            }
        }
    }
}

/// The map from a generator frame turned by `angle` about `o` (the prior
/// grid's `rotated_z_conservative`) back to the setup's frame.
fn yaw_back(yaw: Option<(Point2, f64)>) -> Rigid {
    let Some((o, angle)) = yaw else { return Rigid::IDENTITY };
    let (s, c) = angle.sin_cos();
    Rigid { r: [[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]], t: [o.x - (c * o.x + s * o.y), o.y - (-s * o.x + c * o.y), 0.0] }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Point3;

    #[test]
    fn yaw_back_undoes_the_grids_turn() {
        let (o, a) = (Point2::new(12.0, -3.0), 0.7_f64);
        // The grid's turn: o + R(a) (p - o).
        let (s, c) = a.sin_cos();
        let p = Point2::new(-4.5, 9.25);
        let turned = Point2::new(o.x + (p.x - o.x) * c - (p.y - o.y) * s, o.y + (p.x - o.x) * s + (p.y - o.y) * c);
        let back = yaw_back(Some((o, a))).apply(Point3::new(turned.x, turned.y, 5.0));
        assert!((back.x - p.x).abs() + (back.y - p.y).abs() + (back.z - 5.0).abs() < 1e-12, "{back:?}");
    }
}
