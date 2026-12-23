# 3D Scene Models & Assets (`models/`)

Simulation Description Format (`.sdf`), 3D visual/collision meshes (`.glb`),
and Intrinsic Scene Object manifests (`.textproto`) bundled into
`//:omts_solution` and `//:rebot_solution`.

## Assets

| Directory | Asset ID | Description |
| :--- | :--- | :--- |
| [`camera_mount/`](camera_mount/) | `ai.intrinsic.camera_mount` | Wrist bracket mounting the Orbbec Gemini 3D camera to the robot flange. |
| [`cell_wall/`](cell_wall/) | `ai.omts.cell_wall` | A plain 2 x 1 m wall, an obstacle for the planner. Not in any solution since the real cell's wall left the cell (2026-12-18). |
| [`cnc_enclosure/`](cnc_enclosure/) | `ai.intrinsic.cnc_enclosure` | CNC machine tool enclosure with actuated sliding safety door joint. Not used by any cell since the printer replaced it in `omts`. |
| [`omts_enclosure/`](omts_enclosure/) | `ai.intrinsic.omts_enclosure` | Main robot cell safety enclosure and worktable geometry. |
| [`printer/`](printer/) | `ai.intrinsic.printer` | Prusa Core One printer: frame meshes with box collisions for its walls, front bezels and rail, internal towers, X-axis rail and hotend, and a separate heatbed link (bed top at z = 0.1434). In the `omts` cell (where the CNC stood) and the reBot cell. Door: hinge, and the design G handle (blue-green CAD meshes, box collisions) on the door link, with a turning bar (`crank_handle` on `crank_pivot`) and a marker plate carrying the ArUco tile (id 1). Bazel flags `//models/printer:door=open\|closed`, `:hinge=held\|passive\|self_closing`, `:layout=default\|door_test\|cube40\|real_cell\|unload`, `:bed=core_one\|mockup` (the real cell's mockup bed), `:collision=detailed\|safe_box` (collision around a safe box, the real runs'); `bed` and `collision` rewrite the shared SDF, so they apply to `omts_solution` too; see [Printer notes](#printer-notes). |
| [`raw_stock_2x3x5/`](raw_stock_2x3x5/) | `ai.intrinsic.raw_stock_2x3x5` | 2" × 3" × 5" raw stock billet used for pose estimation and manipulation. |
| [`rebot_b601_rs/`](rebot_b601_rs/) | `ai.intrinsic.rebot_b601_rs` | Seeed reBot Arm B601-RS (6 DoF, no gripper) as an ICON hardware device, generated from Seeed's URDF by `//tools/models:urdf_to_sdf` and matched to the real arm; used by `//:rebot_solution`, with Gazebo's stub module in simulation and the actuator_chain module on the real arm (`--//:rebot_hardware=real`). |
| [`rebot_b601_rs_gripper/`](rebot_b601_rs_gripper/) | `ai.intrinsic.rebot_b601_rs_gripper` | The reBot B601-RS two-finger gripper, mounted on the arm's flange by `configs/rebot/`. |
| [`rebot_ground/`](rebot_ground/) | `ai.intrinsic.rebot_ground` | Ground slab the reBot cell stands on; also the drop-off surface behind the robot. |
| [`rebot_printed_part/`](rebot_printed_part/) | `ai.intrinsic.rebot_printed_part` | 40 × 40 × 30 mm printed part the reBot cell finds and unloads from the printer's bed. |
| [`schunk_egp_64nnb/`](schunk_egp_64nnb/) | `ai.intrinsic.schunk_egp_64nnb` | Schunk EGP 64 pneumatic 2-finger parallel vise with articulated jaw joints (`jaw_l`, `jaw_r`). Not used by any cell since the printer replaced the CNC in `omts`. |
| [`test_benchy/`](test_benchy/) | `ai.intrinsic.test_benchy` | A low-poly 3DBenchy (900 triangles, 60 × 31 × 48 mm), a real print for the same trials; also only with `--//:test_parts`. |
| [`test_cuboids/`](test_cuboids/) | `ai.intrinsic.test_cuboid_<x>x<y>x<z>` | Five box-shaped parts (sizes in mm) for the reBot graspability trials (`research/tools/README.md`); in `//:rebot_solution` only with `--//:test_parts`. |
| [`test_grid/`](test_grid/) | `ai.intrinsic.test_grid` | A static 100 mm square plate with 10 × 10 small cubes: a dense scene for the same trials; also only with `--//:test_parts`. |
| [`test_cylinders/`](test_cylinders/) | `ai.intrinsic.test_cylinder_<diameter>x<length>` | A cylinder, 30 mm in diameter and 60 mm long, with a 1 mm flat along one side so it does not roll when lying down, for the same trials; also only with `--//:test_parts`. |

## Printer notes

**Flags.** `door` and `layout` only select world updates of `//:rebot_solution`;
they have no effect in `//:omts_solution`. With `hinge=held` (the default),
Intrinsic Core gives every revolute joint of a model that has no Gazebo joint
plugin a position controller (`world_object_plugin.cc` in Core), so Gazebo
holds both `door_hinge` and `crank_pivot`: the handle's bar does not turn
freely. `hinge=passive` adds a `JointStatePublisher` plugin, after which Core
adds no controller to any joint of the printer, so the door and the bar turn
freely under contact. The printer asset is shared by both solutions, so
`hinge=passive` changes the `omts` cell too.

**Door range (UNRESOLVED).** The hinge allows 0 to 180 deg, but from
136.3 deg (q 0.762) the pane's hinge end runs into the frame's right wall; the door demo
stops at 130 deg (the handle's clearance, below). See the note at `door_hinge` in `printer/3d_printer.sdf`.

**Mass.** `base_link`'s inertia is an estimate (25 kg as a uniform box over its
collision boxes, centre of mass at the box's centre), not a measurement. It is
not re-checked in the simulator for the `omts` cell or the reBot cell's
default (unanchored) layout; the door-test layout welds the printer to the
ground.

**Handle.** Design G (`printer/doorHandle/`, its README: the design plus
an ArUco marker plate; simulation numbers in
the simulation numbers in `src/core/door.py`), one print: a
rail threaded from above onto the stock handle's strip and held by its shape (a
cap on the strip's top end, a lip round its U-bend, spring-tongue pimples; no
screws), two straight 12 x 16 mm arms, a straight 40 x 16 x 140.9 mm bar
(`crank_handle`) turning on a printed core, 0.10 m beyond the pane's free edge,
and a 100 x 100 x 1 mm plate on the rail's front face that carries the door's
ArUco marker (id 1, 74 mm; the label with its white quiet zone is 99.2 mm). The
gizmo runs from z 0.0822 up to the cap, 2.5 mm above the door's top (door
frame). The marker is on the plate, no longer on the glass, so it moves with
the door and sits 0.18 m from the bar (`door.MARKER_TO_GRASP`). The bar's
visual and collision are not turned in its link; the closed-door world updates
start `crank_pivot` at 1.0999 rad, where its 40 mm side lies along the robot's
approach. Visuals are the CAD meshes
`printer/doorHandle/e_handle_{block,arms,hardware,bar}.obj` (metres, door_link frame; the
plate is in the block mesh, the "hardware" is the felt pad), generated once
from the CAD and checked in (the generator is not in the repository; see
`printer/doorHandle/README.md`), in blue-green shades, plus the black and white ArUco tile on
the plate; collisions are boxes (the rail as four boxes following its profile,
two arms, the plate, the bar). E was drawn on the real pane face (y 0.005); the
simulated pane's outer face is at y 0.0075, so the whole gizmo sits 2.5 mm
further out (`E_SIM_OFFSET_Y` in `src/core/door.py`). The door link's mass
(0.928 kg) and the bar's (0.045 kg) include the gizmo. **Pull only, no lift:**
the arm pulls the bar to open and pushes it only along the closing arc
(`close_door_bt`, released at 20 deg, and `unload_printer`, released at about
6 deg; never pressed shut), never pushes it anywhere else towards the
printer, never lifts it and never brushes the plate (on the real door a push
loads the pane's edge and the stock flange, a lift slides the rail off the
strip; the simulation cannot show that).

**Known issue: `printer/frame.obj` is over the polycount guideline.** It has
367,450 triangles (367,330 faces, counted from the file; 29 MB), above the
"< 200k triangles for enclosures" guideline in
`.github/instructions/sdf-models.instructions.md`. It is only a visual (the
collisions are boxes), so nothing in the simulation depends on its detail.
The risk is load time, GPU memory and render cost in Gazebo and in anything
that loads the mesh: `research/HANDOFF.md` records a 16 GB GPU running out of
memory at 225,706 triangles (the pose estimator's reference mesh, a different
consumer; whether Gazebo's renderer has a limit at this size is not measured).
The remedy is a decimated `.glb` (target under 200k triangles, checked against
the original's outline); the mesh is deliberately not changed yet.

**Mesh provenance.** What git records; nothing else is known. The meshes come
from the original Prusa Core One, while the project is tested with the Core
One+ (Gen 2).

| File | Added | Later changes | Source and licence |
| :--- | :--- | :--- | :--- |
| `printer/frame.obj` | `accfc54`, Elias Bertinat, 2026-10-28, "feat: pruse core model added with accurate collisions" (Blender 5.2.2 export) | `96fd9d6`, Gonzalo de Pedro, 2026-11-13, "drop reference to deleted .mtl files" | Source not recorded: confirm the licence before redistributing. |
| `printer/heatbed.obj` | `accfc54`, as above (Blender 5.2.2 export) | `96fd9d6`, as above | Source not recorded: confirm the licence before redistributing. |
| `printer/door.obj` | `09b0100`, Elias Bertinat, 2026-11-02, "feat: added door with hinge joint" (Blender 5.2.2 export) | none | Source not recorded: confirm the licence before redistributing. |
| `printer/doorHandle/aruco_1.glb` | `d2131f8`, Elias Bertinat, 2026-11-19; regenerated in `2682a5d`, 2026-11-19, and for the 74 mm marker of design G, 2026-12-10 | none | Generated in this repository by `//models/printer_markers:make_markers` (OpenCV's ArUco `DICT_4X4_50`). |
| `printer/doorHandle/e_handle_{block,arms,hardware,bar}.obj` | design G door handle, 2026-12-10 (not yet committed) | none | Generated once from this project's own CAD of the handle (`printer/doorHandle/README.md`); the generator is kept outside the repository. |

The `.obj` files replaced `printer/3d_printer.glb` (added in `fb4be74`,
2026-10-23, removed in `accfc54`), whose source is not recorded either.
