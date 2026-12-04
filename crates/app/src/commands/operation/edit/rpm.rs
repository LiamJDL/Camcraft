//! An operation's own spindle speed (#5172): its edit door and the check a
//! speed passes wherever it enters (the op page, MCP, a new operation). A
//! speed shapes the post's S word and nothing the generator cuts, so the
//! stamp survives (the coolant's law, #112). Provenance: our own domain
//! law, over the tool's speed law in `camcraft_tools::tool_sanity`.

use flecs_ecs::prelude::World;

use super::EditOperationParams;
use crate::commands::CommandError;
use crate::model;
use crate::schema::Operation;

impl EditOperationParams {
    /// Change only the operation's own spindle speed: one undo unit;
    /// `None` runs its tool's speed again.
    pub fn with_rpm(world: &World, name: &str, rpm: Option<f64>) -> Result<Self, CommandError> {
        let prev = Self::current(world, name)?;
        let next = Operation { rpm: own_rpm(world, &prev, rpm)?, ..prev.clone() };
        Ok(EditOperationParams { name: name.to_string(), prev, next })
    }

    /// The same change riding a parameter edit (an MCP `params` patch
    /// that names both): still one undo unit.
    pub fn and_rpm(mut self, world: &World, rpm: Option<f64>) -> Result<Self, CommandError> {
        self.next.rpm = own_rpm(world, &self.next, rpm)?;
        Ok(self)
    }
}

/// `rpm` checked as `op`'s own speed: a finite speed over 0, on a tool in
/// the library that turns a spindle, in an operation that does not run
/// constant surface speed (there the speed follows the diameter). `None`
/// always passes: it is the tool's speed.
pub(crate) fn own_rpm(world: &World, op: &Operation, rpm: Option<f64>) -> Result<Option<f64>, CommandError> {
    let Some(r) = rpm else { return Ok(None) };
    if !(r.is_finite() && r > 0.0) {
        return Err(CommandError::Invalid(format!("spindle speed {r} rpm must be over 0")));
    }
    let Some(tool) = model::find_by_name(world, &op.tool).and_then(|t| model::tool_of(world, &t)) else {
        return Err(CommandError::Invalid(format!("no spindle speed: tool '{}' is not in the library", op.tool)));
    };
    if crate::posting::turns_no_spindle(&tool) {
        return Err(CommandError::Invalid(format!("tool '{}' is a {} and turns no spindle: it takes no spindle speed", op.tool, tool.kind)));
    }
    if crate::cutting_turn::css_of(&op.params, &tool).is_some() {
        return Err(CommandError::Invalid(format!(
            "this operation runs constant surface speed from the turning data of tool '{}': its spindle speed follows the diameter",
            op.tool
        )));
    }
    Ok(Some(r))
}
