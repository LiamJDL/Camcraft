//! `SetSetupHoldsOn`: say which setup's hardware holds this setup's part
//! (`SetupDef::holds_on`, [`crate::setup_hold`]), or that the part sits
//! on the setup's own fixtures.
//!
//! Provenance: our own design; no vendor material consulted.
//!
//! ## The laws this command keeps
//!
//! - **Validated and snapshotted at construction** (the refusals of
//!   [`crate::setup_hold::refusal`], and a change from what is stored);
//!   `apply`/`invert` are pure writes, undo restores the stored hold.
//! - **Nothing else moves.** Only the link is written; the fixtures it
//!   brings in are read through it.

use flecs_ecs::core::EntityViewGet; // try_get is not re-exported in prelude (0.2.2)
use flecs_ecs::prelude::World;

use crate::commands::{Command, CommandError};
use crate::model;
use crate::schema::SetupDef;
use crate::setup_hold;

/// Set or clear a setup's hold.
pub struct SetSetupHoldsOn {
    setup: String,
    prev: Option<String>,
    next: Option<String>,
}

impl SetSetupHoldsOn {
    /// Hold `name`'s part on `on`'s hardware; `None`: on its own fixtures.
    pub fn new(world: &World, name: &str, on: Option<String>) -> Result<Self, CommandError> {
        let entity = model::find_by_name(world, name).ok_or_else(|| CommandError::NotFound(name.to_string()))?;
        let prev = entity
            .entity_view(world)
            .try_get::<&SetupDef>(|d| d.holds_on.clone())
            .ok_or_else(|| CommandError::Invalid(format!("'{name}' is not a setup")))?;
        if let Some(on) = on.as_deref()
            && let Some(why) = setup_hold::refusal(world, name, on)
        {
            return Err(CommandError::Invalid(why));
        }
        if prev == on {
            return Err(CommandError::Invalid(match on {
                Some(o) => format!("'{name}' already holds the part on '{o}'"),
                None => format!("'{name}' already holds the part on its own fixtures"),
            }));
        }
        Ok(SetSetupHoldsOn { setup: name.to_string(), prev, next: on })
    }

    fn write(&self, world: &World, on: Option<String>) {
        if let Some(entity) = model::find_by_name(world, &self.setup) {
            let view = entity.entity_view(world);
            if let Some(mut def) = view.try_get::<&SetupDef>(|d| d.clone()) {
                def.holds_on = on;
                view.set(def);
            }
        }
    }
}

impl Command for SetSetupHoldsOn {
    fn apply(&self, world: &World) {
        self.write(world, self.next.clone());
    }

    fn invert(&self, world: &World) {
        self.write(world, self.prev.clone());
    }
}
