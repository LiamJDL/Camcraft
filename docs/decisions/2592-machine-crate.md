## #2592 - camcraft-machine: a posted program played on the machine file's model

**Decided.** A new crate, `camcraft-machine`, plays a posted program on a
machine file's URDF model (#3640) with the tool and its holder, the part, its
fixtures and the stock, and names every hit and near miss by NC line, pair
and clearance. It is a library with one optional binary (`camcraft-machine`,
feature `view`: the playback window and its off-screen pictures). The app
uses the library with no window: the `check_machine` MCP tool, and the
machine in Simulate. This is the slice of #2592 for a table-table machine
whose rotaries turn the work and that runs without tool-centre control: A
tilts about X and carries a platter B.

**What it reads.**
- The program: the Haas classic dialect, into straight pieces of axis motion
  in machine coordinates (`nc.rs`): X Y Z A B, G0 as the dog-leg of axes at
  their own rapid rates, G28 and G53, G43 lengths, G93, G54-G59 and G154, the
  canned cycles. A G word it does not read is named in the result's notes
  with its line, and is not played: the notes say what the verdict did not
  judge.
- The scene: the machine file's URDF bodies, each on its joint, and on them
  a set-up's tools (a stack of pieces), fixtures, part and stock, from a job
  file or from a CAM project (`scene.rs`). The machine file's
  `machine_checks` block names the pairs that touch by design (`quiet`), the
  bodies whose place is assumed (`warn_only`: they warn and never refuse) and
  the tool changer's own bodies and trip (`change_only`, `tool_change`).
- The gaps: each pair of bodies along each piece, in steps no longer than a
  tenth of the gap last read there, so no step passes over a contact
  (`clash.rs`). Convex solids are read signed (`solid.rs`); a pair with
  triangles reads 0 once it touches or crosses (`mesh.rs`).
- The stock: one height map for each run of one tool axis, on
  `camcraft-sim`'s column stock, and the metal every run so far leaves
  (`stock.rs`, `nets.rs`).

**The edges** (**No new dependency between our crates without a decision**).
- `camcraft-machine` uses `camcraft-simview` (`check::urdf::{UrdfModel, load,
  head_side}`: the URDF load and the head and table split of
  `camcraft-sim check`), `camcraft-sim` (`machine_model::urdf::{read_urdf,
  UrdfJointType, UrdfOrigin, UrdfShape}`, `stock_sim::{Dexel, auto_cell}`,
  `geometry::{Point, Triangle}`, `field_view::DEFAULT_TEXELS`),
  `camcraft-post` (`machine::parse_mch_tree`) and `camcraft-geometry`
  (`mesh_read::stl::parse_file`). The last two are one item each: the
  command line reads a machine file and STL models by path, and the library's
  `Scene::build` takes the same paths. A caller that already holds the parsed
  machine could pass it in, and that would drop those two edges from the
  library; the binary would keep them.
- `camcraft-app` uses `camcraft-machine` with `default-features = false`:
  `scene::{Inputs, Piece, Role, Scene, Shape, ToolSpec, WorkBody, Body}`,
  `nc::{Kind, Read}`, `clash::{Finding, describe}`, `report`,
  `stock::{Live, Plan}`, `timeline::Clocks`, `mesh::{Tri, Xf}`. The app
  supplies a set-up's inputs and gets findings, a time line and the cut
  stock back; none of that is a value it could compute and pass in.
- `camcraft-ui` uses it the same way to draw the posed scene:
  `scene::{Role, Scene, Side}`, `mesh::{Tri, Xf, sub, norm, nearest_on_tri}`,
  and in tests the made-up machine `toy::Toy`.
- What rebuilds: a change in `camcraft-machine` rebuilds `camcraft-app` and
  `camcraft-ui`. The crate rebuilds on a change in geometry, post, sim or
  simview. The gate's lists name it after motion and before app.

**Considered and dropped.**
- Extending `camcraft-sim check` in place. Its program comes through
  `camcraft-gcode`, which reads X Y Z and an indexed A and no B, no G93 and
  no G154 (#2224 is open). The machines this was written for run those
  words, so the crate reads the dialect itself. When `camcraft-gcode` reads
  them, `nc.rs` can go, and the scene, the gap reading and the stock can sit
  behind `camcraft-sim check`.
- Judging a move at its end points, or at fixed steps. A fixed step can pass
  over a thin contact; the step here follows the gap last read.
- Refusing on a body whose place is not known. A nozzle drawn where it
  probably is would refuse good programs, so such a body warns.

**Cost to change.** The scene's inputs are one struct (`scene::Inputs`), so
a second source (a different CAM project format) is one constructor. A
machine with tool-centre control needs the forward kinematics of
`camcraft_post::kinematics` in `nc.rs`, or the move to `camcraft-gcode`
above. A tilting head needs the tool's side of the scene posed by its
joints, as the table's side is now.
