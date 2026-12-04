//! #5172: the Feeds tab offers the selected operation its own spindle
//! speed under the tool's row - ticked it starts from the tool's speed,
//! unticked it runs the tool's again, and the tool keeps its own speed
//! either way. Provenance: our own page law.

use super::*;

/// The selected operation's own speed and its tool's speed.
fn speeds(state: &State) -> (Option<f64>, f64) {
    let w = &state.world;
    let name = state.selected_operation().expect("the demo selects an operation");
    let op = camcraft_app::model::find_by_name(w, &name)
        .and_then(|e| camcraft_app::model::operation_of(w, &e))
        .expect("the operation exists");
    let tool = camcraft_app::model::find_by_name(w, &op.tool)
        .and_then(|e| camcraft_app::model::tool_of(w, &e))
        .expect("its tool");
    (op.rpm, tool.rpm)
}

#[test]
fn the_feeds_tab_offers_an_operation_its_own_speed() {
    let mut harness = shell_harness();
    harness.run();
    harness.get_by_label("Feeds").click();
    harness.run();
    assert!(harness.query_by_label("Operation speed").is_some(), "the row stands on the Feeds tab");
    let (own, tool) = speeds(&harness.state().state);
    assert_eq!(own, None, "blank: the operation runs its tool's speed");
    harness.get_by_label("own").click_accesskit();
    harness.run();
    assert_eq!(speeds(&harness.state().state), (Some(tool), tool), "ticked, it starts from the tool's speed");
    harness.get_by_label("own").click_accesskit();
    harness.run();
    assert_eq!(speeds(&harness.state().state), (None, tool), "unticked, the tool's speed again; the tool unchanged");
}
