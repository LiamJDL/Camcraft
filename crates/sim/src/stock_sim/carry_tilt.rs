//! The machined body carried through any rigid turn (#5435): a setup
//! that tilts the part - a trunnion's 30 degrees, an angle plate - takes
//! the body the setup before it left, read again along the new tool axis.
//!
//! Provenance: our own design on #5435, after #874's side-on carry. The
//! exact read is interval CSG along a slanted line: the slab method, a
//! line-cylinder quadratic and the swept tools' distance bounds
//! (`carry_history`). No vendor material consulted.
//!
//! ## The laws here
//!
//! - **Any rigid turn.** Rows orthonormal to 1e-9 and a determinant of
//!   +1; a mirror is refused in the lattice turn's words. The quarter
//!   turns stay `LatticeTurn`'s and `SideTurn`'s: `CarryTurn::from_matrix`
//!   tries them first.
//! - **Retained cuts are read exactly.** Each new column's line, back in
//!   the old frame, runs slanted; the stock box, a bar's wall, every
//!   swept tool and every clip are read along it. A stock mesh is read
//!   along an axis only and is refused by name, as the read budgets are.
//! - **The tilted body keeps its columns, not the turned history.** The
//!   sub-pitch boundary reads (#1580) take quarter-turn frames, so the
//!   carried body is the exact read's floor and top per column: a cavity
//!   inside a column is filled, never dropped.
//! - **The floor is not judged after the turn**, as after a side-on turn.
//! - **The field engine does not carry a tilt yet**
//!   ([`FIELD_TILT_CARRY_REFUSAL`]).

use super::carry::Body;
use super::carry_exact::Frame;
use crate::geometry::Point3;

/// The field arm's refusal of a tilted turn (the module law).
pub const FIELD_TILT_CARRY_REFUSAL: &str =
    "the field engine does not carry machined stock through a tilted turn yet - the column engine carries it";

/// How far a rotation's rows may sit from orthonormal and still be rigid.
const RIGID_EPS: f64 = 1e-9;

/// A rigid transform `p' = r * p + t` with any rotation (the module law).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TiltTurn {
    pub(super) r: [[f64; 3]; 3],
    pub(super) t: [f64; 3],
}

impl TiltTurn {
    /// Read a rotation matrix (row-major, `p' = r * p + t`) as a rigid
    /// turn, or refuse by name.
    ///
    /// # Errors
    /// A non-finite transform, rows that are not orthonormal, or a mirror.
    pub fn from_matrix(r: [[f64; 3]; 3], t: [f64; 3]) -> Result<Self, String> {
        if r.iter().flatten().chain(t.iter()).any(|v| !v.is_finite()) {
            return Err("the transform between the setups is not finite".into());
        }
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        for i in 0..3 {
            for j in 0..3 {
                let want = if i == j { 1.0 } else { 0.0 };
                if (dot(r[i], r[j]) - want).abs() > RIGID_EPS {
                    return Err("the transform between the setups is not a rigid turn".into());
                }
            }
        }
        let (a, b) = (r[1], r[2]);
        if dot(r[0], [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]) < 0.0 {
            return Err("the transform between the setups mirrors the part - no rigid re-clamp does that".into());
        }
        Ok(TiltTurn { r, t })
    }

    /// Map a point.
    #[must_use]
    pub fn apply(&self, p: Point3) -> Point3 {
        let at = |i: usize| self.r[i][0] * p.x + self.r[i][1] * p.y + self.r[i][2] * p.z + self.t[i];
        Point3::new(at(0), at(1), at(2))
    }
}

impl Body {
    /// The same body seen through any rigid turn (the module law): the
    /// retained cuts read exactly along each new column's slanted line,
    /// the turned history not kept.
    ///
    /// # Errors
    /// A body without retained cuts, or an exact read that cannot finish,
    /// by name.
    pub fn carry_tilted(&self, turn: &TiltTurn) -> Result<Body, String> {
        let mut body = self
            .exact_turned(Frame::tilted(turn))
            .unwrap_or_else(|| Err("the tilted carry reads the retained cuts, and this body keeps none".into()))?;
        body.dex.history = None;
        Ok(body)
    }
}

#[cfg(test)]
#[path = "carry_tilt_tests.rs"]
mod tests;
