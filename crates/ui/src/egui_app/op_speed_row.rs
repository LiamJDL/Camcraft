//! The Feeds tab's own spindle speed for one operation (#5172). Blank, the
//! operation runs its tool's speed (the row above, shared by every op that
//! names the tool). Ticked, it runs its own, shown and typed in the unit the
//! tool's row shows (rpm or surface speed) and committed as one undoable
//! `EditOperationRpm` on release, Enter or focus loss, never once per frame.
//! Provenance: our own UI over `spindle_row`'s relation Vc = pi D n.

use egui::{Id, Ui};

use camcraft_app::schema::Operation;
use camcraft_app::tools::Tool;
use camcraft_app::units::Unit;

use super::layout::prop_row_hint;
use super::spindle_row::{hold_to_machine, refusal, rpm_for, surface_speed};
use crate::state::{CommandKind, ErrorScope, State};

impl State {
    /// The row's commit: one undoable `EditOperationParams` (here, so the
    /// state module keeps its size budget).
    pub(crate) fn edit_operation_rpm(&mut self, name: &str, rpm: Option<f64>) {
        match camcraft_app::commands::EditOperationParams::with_rpm(&self.world, name, rpm) {
            Ok(command) => {
                self.history.execute(&self.world, command);
                self.doc_version += 1;
                self.status = rpm.map_or_else(|| format!("{name} runs its tool's spindle speed"), |r| format!("{name} runs its own spindle speed, {r:.0} rpm"));
            }
            Err(err) => self.refuse(ErrorScope::Operation, format!("spindle speed not changed: {err}")),
        }
    }
}

/// The row, for operation `name` on `tool`. A tool that turns no spindle,
/// or an operation on constant surface speed, offers none.
pub(super) fn row(ui: &mut Ui, state: &mut State, name: &str, op: &Operation, tool: &Tool) {
    if camcraft_app::posting::turns_no_spindle(tool) || camcraft_app::cutting_turn::css_of(&op.params, tool).is_some() {
        return;
    }
    let u = state.units();
    let as_vc = state.spindle_as_vc;
    let spindle_max = camcraft_app::machine::of(&state.world).1.and_then(|m| m.spindle_max);
    let help = format!("this operation only; unticked it runs the speed of tool '{}'", op.tool);
    let mut own = op.rpm.is_some();
    let mut next: Option<Option<f64>> = None;
    let mut typed = None;
    prop_row_hint(ui, "Operation speed", &help, |ui| {
        if ui.checkbox(&mut own, "own").changed() {
            // Ticked, it starts from the tool's speed; unticked, it is blank.
            next = Some(own.then_some(tool.rpm));
        }
        let Some(rpm) = op.rpm else {
            ui.weak(format!("tool's {:.0} rpm", tool.rpm));
            return;
        };
        let shown = if as_vc { surface_speed(rpm, tool.diameter, u) } else { rpm };
        let suffix = match (as_vc, u) {
            (false, _) => " rpm",
            (true, Unit::Millimeters) => " m/min",
            (true, Unit::Inches) => " SFM",
        };
        // A draft rides egui's temp memory while the field is held (the
        // tool row's law), so a drag is not a command per frame.
        let id = Id::unique(("op_speed", name, as_vc));
        let mut v = ui.data(|d| d.get_temp::<f64>(id)).unwrap_or(shown);
        let field = super::fields::numeric::Field { suffix, max_decimals: Some(1), ..super::fields::numeric::Field::new(10.0) };
        let resp = super::fields::numeric::add(ui, &mut v, 0.0..=200_000.0, field);
        let resp = super::layout::name_by_row(ui, resp);
        if resp.dragged() || resp.has_focus() {
            ui.data_mut(|d| d.insert_temp(id, v));
        }
        if resp.drag_stopped() || (resp.changed() && !resp.dragged() && !resp.has_focus()) {
            ui.data_mut(|d| d.remove::<f64>(id));
            if v.to_bits() != shown.to_bits() {
                typed = Some(v);
            }
        }
        if !resp.has_focus() && !resp.dragged() {
            ui.data_mut(|d| d.remove::<f64>(id));
        }
    });
    if let Some(v) = typed {
        let rpm = if as_vc { rpm_for(v, tool.diameter, u) } else { Some(v) };
        if let Some(why) = refusal(rpm, as_vc, tool.diameter) {
            state.status = String::from(why);
        } else if let Some(r) = rpm {
            let (r, held) = hold_to_machine(r, spindle_max);
            if op.rpm != Some(r) {
                next = Some(Some(r));
            }
            if let Some(note) = held {
                state.status = note;
            }
        }
    }
    if let Some(rpm) = next {
        state.pending.push_back(CommandKind::EditOperationRpm { name: name.to_owned(), rpm });
    }
}
