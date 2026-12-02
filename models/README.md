# 3D Scene Models & Assets (`models/`)

Simulation Description Format (`.sdf`), 3D visual/collision meshes (`.glb`),
and Intrinsic Scene Object manifests (`.textproto`) bundled into
`//:omts_solution` and `//:rebot_solution`.

## Assets

| Directory | Asset ID | Description |
| :--- | :--- | :--- |
| [`camera_mount/`](camera_mount/) | `ai.intrinsic.camera_mount` | Wrist bracket mounting the Orbbec Gemini 3D camera to the robot flange. |
| [`cnc_enclosure/`](cnc_enclosure/) | `ai.intrinsic.cnc_enclosure` | CNC machine tool enclosure with actuated sliding safety door joint. Not used by any cell since the printer replaced it in `omts`. |
| [`omts_enclosure/`](omts_enclosure/) | `ai.intrinsic.omts_enclosure` | Main robot cell safety enclosure and worktable geometry. |
| [`printer/`](printer/) | `ai.intrinsic.printer` | Prusa Core One printer: frame meshes with box collisions for its walls, front bezels and rail, internal towers, X-axis rail and hotend, and a separate heatbed link (bed top at z = 0.1434). In the `omts` cell (where the CNC stood) and the reBot cell. Door: hinge, a purple D handle on the door link with a light-blue bar (`crank_handle` on `crank_pivot`), and an ArUco tile (id 1). Bazel flags `//models/printer:door=open\|closed`, `:hinge=held\|passive`, `:layout=default\|door_test`; see [Printer notes](#printer-notes). |
| [`raw_stock_2x3x5/`](raw_stock_2x3x5/) | `ai.intrinsic.raw_stock_2x3x5` | 2" × 3" × 5" raw stock billet used for pose estimation and manipulation. |
| [`rebot_b601_rs/`](rebot_b601_rs/) | `ai.intrinsic.rebot_b601_rs` | Seeed reBot Arm B601-RS (6 DoF, no gripper) as a simulation-only ICON hardware device, generated from Seeed's URDF by `//tools/models:urdf_to_sdf`; used by `//:rebot_solution`. |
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
stops at 135 deg. See the note at `door_hinge` in `printer/3d_printer.sdf`.

**Mass.** `base_link`'s inertia is an estimate (25 kg as a uniform box over its
collision boxes, centre of mass at the box's centre), not a measurement. It is
not re-checked in the simulator for the `omts` cell or the reBot cell's
default (unanchored) layout; the door-test layout welds the printer to the
ground.

**Handle.** The bar (`crank_handle`) is 0.100 m long in both its visual and
its collision. The open gripper clears the printer by only a few millimetres
around the grasp and the swing (see `HANDLE_STANDOFF_M` in
`src/core/door.py`).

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
| `printer/aruco_1.glb` | `d2131f8`, Elias Bertinat, 2026-11-19; regenerated in `2682a5d`, 2026-11-19 | none | Generated in this repository by `//models/printer_markers:make_markers` (OpenCV's ArUco `DICT_4X4_50`). |

The `.obj` files replaced `printer/3d_printer.glb` (added in `fb4be74`,
2026-10-23, removed in `accfc54`), whose source is not recorded either.
