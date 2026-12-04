//! A setup that holds the part on another setup's hardware (`holds_on`).
//! The machine turns the part - a trunnion position, a rotary index - and
//! nobody re-clamps it, so the hold (plate, riser, clamps, vise) is
//! described once, on the setup at the end of the chain: the hold's ROOT.
//!
//! ## The laws
//!
//! - **A forest on one machine.** A setup holds on another setup on the
//!   same machine, never on itself or through a loop: refused by name
//!   ([`refusal`]); a file that breaks it is corrupt
//!   (`project::setup_links`).
//! - **Absent is unchanged.** `None` - the default and every earlier
//!   file - holds the part on the setup's own fixtures.
//!
//! Provenance: our own design; no vendor material consulted.

use flecs_ecs::core::EntityViewGet; // try_get is not re-exported in prelude (0.2.2)
use flecs_ecs::prelude::World;

use crate::model;
use crate::schema::SetupDef;
use crate::setup;
use crate::setup_mount::{machine_label, machine_of};

/// The setup `name`'s part is held on, as stored (`None`: its own fixtures).
#[must_use]
pub fn stored(world: &World, name: &str) -> Option<String> {
    model::find_by_name(world, name)?.entity_view(world).try_get::<&SetupDef>(|d| d.holds_on.clone())?
}

/// `name`, the setup it holds on, and so on to the root. A link to no
/// setup, or back into the chain, ends it.
#[must_use]
pub fn chain(world: &World, name: &str) -> Vec<String> {
    let mut out = vec![name.to_string()];
    while let Some(next) = out.last().and_then(|at| stored(world, at)) {
        if out.contains(&next) || !setup::exists(world, &next) {
            break;
        }
        out.push(next);
    }
    out
}

/// The setup whose fixtures hold `name`'s part: `holds_on` followed to its end.
#[must_use]
pub fn root(world: &World, name: &str) -> String {
    chain(world, name).pop().unwrap_or_else(|| name.to_string())
}

/// The setups that hold their part on `name`'s hardware directly.
#[must_use]
pub fn held_on(world: &World, name: &str) -> Vec<String> {
    setup::setups(world).into_iter().map(|(s, _)| s).filter(|s| stored(world, s).as_deref() == Some(name)).collect()
}

/// Why setup `here` cannot hold its part on `on`'s hardware, or `None`.
#[must_use]
pub fn refusal(world: &World, here: &str, on: &str) -> Option<String> {
    if on == here {
        return Some(format!("'{here}' cannot hold the part on itself"));
    }
    if !setup::exists(world, on) {
        return Some(format!("'{on}' is not a setup - '{here}' cannot hold the part on it"));
    }
    let c = chain(world, on);
    if let Some(i) = c.iter().position(|s| s == here) {
        return Some(format!(
            "'{here}' cannot hold the part on '{on}': the holds would loop ({} -> {on})",
            c[..=i].join(" -> ")
        ));
    }
    let (m_on, m_here) = (machine_of(world, Some(on)), machine_of(world, Some(here)));
    if m_on != m_here {
        return Some(format!(
            "'{here}' cannot hold the part on '{on}': they are on different machines ('{on}' on {}, '{here}' on {})",
            machine_label(&m_on),
            machine_label(&m_here)
        ));
    }
    None
}
