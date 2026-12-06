## #5776 - One chamfer mill spots a hole and chamfers its rim

Decisions taken without the maintainer:

- **The chamfer mill joins the hole cycles; no new tool kind.** A 90 degree
  head that spots and chamfers is one tool in the machine. A Drill refused
  the chamfer mill, a 2D Chamfer refused the drill, and two tools cannot
  share a number, so no project could state it. The hole cycles' family
  (`tool_law::HOLE_CYCLES`) now takes `Taper`. Dropped: a spot drill kind
  that both operations take (#897's sketch). It is a new word in the project
  file, with a catalog, an icon and a settings row. This change needs none of
  them and does not stand in its way.
- **It spots and nothing else.** On Auto a chamfer mill spots: the tool's
  kind speaks first, as a tap taps. Spot is a choice in every law that reads
  one, so Auto becomes that choice once (`hole::chamfer_mill_choice`), for
  the axial kernel, the cross kernel and the operation layer. Every other
  stated cycle is refused by name at the hole
  (`cycle::refuse_chamfer_mill_cycle`), before the tap door asks a chamfer
  mill for a pitch. Dropped: the Drill cycle to a stated depth as a
  countersink. That is #897's countersink, with a diameter to state.
- **Spot stays a choice for a drill.** A drill on Auto drills, pecks or goes
  deep by its depth, as before. No drill's path changes.
- **The tip rule is the chamfer mill's own.** A flat or ball tip is refused
  at the tool door for the Drill row, as for every chamfer mill row (#3368).
  The row is in that test's loop now.
- **A new Drill is still offered a hole tool.** The quick-add mounts the last
  fitting tool. A chamfer mill is listed before the hole tools whatever its
  name, as a ball is for a Slot (#4741), so that pick is a hole tool when the
  library has one. Alone, the chamfer mill is the pick, and it spots.
- **One sentence changes.** A Drill "cuts with a drill, tap, boring bar,
  reamer, counterbore or chamfer mill".
- **Cost to change later.** Low: one entry in the family, one function for
  the choice and one refusal. No document format changes, and no path of an
  existing project changes.
