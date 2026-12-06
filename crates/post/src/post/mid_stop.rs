//! The optional stop inside a long operation. A script that states `midStopRecords`, a whole number of moves, has
//! `onMidStop` called after the clearance retract nearest the middle of every section of more moves than that: a rapid at
//! the section's highest rapid Z, with at least `MARGIN` moves before and after it. The tool is lifted there, so the cut
//! can be looked at and the run go on; the script writes the stop and what the control must be given back after it.
//! Provenance: our own rule - a long finishing pass otherwise runs to its end before anyone can see the surface.

use super::cnc::Record;
use super::js::{is_true, Script};
use super::PostError;
use crate::cl::MoveKind;
use std::collections::BTreeSet;

/// Moves kept between a stop and either end of its section.
const MARGIN: usize = 50;

/// The records after which the engine calls `onMidStop`; none when the script states no `midStopRecords`.
pub(super) fn plan(s: &mut Script, records: &[Record]) -> Result<BTreeSet<usize>, PostError> {
    if is_true(&s.eval_src("typeof midStopRecords === \"undefined\"")?) {
        return Ok(BTreeSet::new());
    }
    let n = match s.number_global("midStopRecords")? {
        Some(n) if n.is_finite() && n >= 0.0 && n.fract() == 0.0 => n as usize,
        _ => return Err(PostError::Refused("this post script states midStopRecords, but not as a whole number of moves".into())),
    };
    let mut out = BTreeSet::new();
    if n == 0 {
        return Ok(out);
    }
    if !s.hook_exists("onMidStop") {
        return Err(PostError::Refused("this post script states midStopRecords, but no onMidStop writes the stop".into()));
    }
    let mut moves: Vec<(usize, MoveKind, f64)> = Vec::new();
    for (i, r) in records.iter().enumerate() {
        match r {
            Record::Section { begin: true } => moves.clear(),
            Record::Move(m) => moves.push((i, m.kind, m.z)),
            Record::Section { begin: false } => {
                out.extend(pick(&moves, n));
                moves.clear();
            }
            _ => {}
        }
    }
    Ok(out)
}

/// The rapid at the section's highest rapid Z nearest the middle of its moves, at least `MARGIN` moves from either end.
fn pick(moves: &[(usize, MoveKind, f64)], n: usize) -> Option<usize> {
    if moves.len() <= n {
        return None;
    }
    let clear = moves.iter().filter(|m| m.1 == MoveKind::Rapid).map(|m| m.2).fold(f64::NEG_INFINITY, f64::max);
    let mid = moves.len() as f64 / 2.0;
    (MARGIN..moves.len().saturating_sub(MARGIN))
        .filter(|&k| moves[k].1 == MoveKind::Rapid && (moves[k].2 - clear).abs() <= 1e-6)
        .min_by(|&a, &b| (a as f64 - mid).abs().total_cmp(&(b as f64 - mid).abs()))
        .map(|k| moves[k].0)
}
