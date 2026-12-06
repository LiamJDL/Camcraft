## #5730 - A stand-in dive into solid on any planar ladder is an advisory warning that Verify returns

**What was decided.** The recommended option of the issue. Where the selected entry of a planar ladder does not
fit at a level and a centre-cutting tool dives axially into solid at the plunge feed in its place
(`descent_dive::substituted_dive`), the operation carries one advisory warning, `Warning::StandInDive`, that names
the plunge. A start-side pass keeps its own warning for the same dive (`EntryStandIn`, #3884), so the dive is
named once. The posted motion does not change.

**Why.** The motion is legal for a centre-cutting tool, but it is not what the user asked for. Before, a plain
pocket kept it as a note only: Verify returned ok, and the post was written. #3884 made the same rule for
start-side passes. A refusal would stop operations that cut correctly today. The warning's text gives the user
the fixes: a smaller helix radius (or a minimum radius), a pre-drilled start hole, or a smaller tool.

**How.** `entry_warn::marked_dive` picks the dive point (as `substituted_dive` did) and marks the dive. On a
start-side pass it calls `mark_stand_in`, as before, for every substituted dive. On any other ladder it writes the
marker note `STAND_IN_DIVE_NOTE` where the dive goes into solid (`plunge_law::into_solid`: below the material's
top, in a column that the path has not cut). `entry_warnings` turns the marker into the warning. All three ways
into `substituted_dive` take the mark: the descent `Descent::Sub`, the bore side of a 2D Contour
(`contour_bore`), and the helix that crosses an earlier cut (`helix_cross_fallback`). The UI's entry status lines
skip the marker, as they skip the start-side markers: the operation's warning says it.

**A new warning kind, not `EntryStandIn`.** `EntryStandIn` says "Pass starts at" and advises an Arc from the air
outside the stock or a smaller stepover. That is not true of a plain pocket. The new kind is advisory
(`blocks_post` is false), has its own line in the operations panel (key 231), is named `stand_in_dive` in the MCP
job report, and frames no move (the notes name each dive), as `EntryStandIn` does.

**Not changed.** The 3D Pocket's own substituted dive (`machining3d::level_ctx`): this issue is about the planar
ladder.

**Considered and dropped.**
- Stand down to a helix and else refuse by name, as #5742 does for a Ramp with no angle: it would refuse
  operations that are legal and verified today, and the issue recommends the warning for the centre-cutting dive.
- Reuse `EntryStandIn`: its text names "Pass starts at" (above).
- Count the dives in the warning: the dive note is the same with and without solid under it, so the warning says
  that the notes name each one.
- Mark only the `Descent::Sub` arm in `descent::push`: the bore side and the crossing-helix fallback post the same
  dive.

**Cost to change later.** To hold the post on this warning: one line in `Warning::blocks_post`. To refuse in place
of the dive: the three callers of `substituted_dive`.
