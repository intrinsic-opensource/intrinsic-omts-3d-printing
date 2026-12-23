# World Management & Inspection Tools (`tools/world/`)

CLI utilities for applying live `ObjectWorldUpdates`, interactively editing
frames and transforms in RViz, and inspecting kinematic trees and transforms.

## CLI Targets & Modules

| Target / Module | Source File | Description |
| :--- | :--- | :--- |
| `//tools/world:apply_scene_updates` | [`apply_scene_updates.py`](apply_scene_updates.py) | Parses `.pbtxt` `ObjectWorldUpdates` files, adapts `create_frame` to `update_transform` when frames already exist, applies updates to `solution.world` (and optionally `init_world` via `--update_init_world`), and optionally resets Gazebo (`--reset_sim` / `--no-reset_sim`). |
| `//tools/world:edit_frames_rviz` | [`edit_frames_rviz.py`](edit_frames_rviz.py) | Publishes 6-DoF ROS 2 `InteractiveMarker` controls (`/omts_frame_editor/update`) directly into RViz for every frame and transform in `.updates.pbtxt`, streaming live `ObjectWorldUpdates` (`/tf`) while dragging and auto-saving to `.updates.pbtxt` on mouse release. |
| `//tools/world:inspect_world` | [`inspect_world.py`](inspect_world.py) | Connects to `solution.world` and prints all active scene objects, joint configurations, installed skills/resources, and key frame transforms (`flange`, `tool_frame`, `view`, `pre_grasp`, `grasp`). |
| `//tools/world:compare_worlds` | [`compare_worlds.py`](compare_worlds.py) | Compares the belief world with Gazebo's per object (presence, mm, deg) and the door angle; `--watch`, and `--markers` draws belief objects as ghosts in a running Gazebo GUI. |
| `//tools/world:sync_joints_from_icon` | [`sync_joints_from_icon.py`](sync_joints_from_icon.py) | Sets the belief world's joints to what ICON senses (each `--part icon_part=world_object`; default `arm=rebot`, `gripper=gripper`), after a preview, an E-stop or the arm moved by hand; prints only, unless `--write`. Commands nothing. Pure helpers in [`joint_fit.py`](joint_fit.py). |
| `tools/world/view_worlds.sh` | [`view_worlds.sh`](view_worlds.sh) | Opens the Gazebo GUI and runs `compare_worlds --markers --watch 1`: belief and Gazebo in one window. |
| `//tools/world:pbtxt_pose_store_lib` | [`pbtxt_pose_store.py`](pbtxt_pose_store.py) | `.updates.pbtxt` parsing, persistence, CWE-22 path safety validation, and live `ObjectWorld` synchronization (`PoseEntry`, `update_pose_in_pbtxt`, `snap_entry_to_tool_pose`). `update_pose_in_pbtxt` updates pose entries in-place while preserving header and inline `#` comments in `.updates.pbtxt` files. |
| `//tools/world:rviz_marker_controller_lib` | [`rviz_marker_controller.py`](rviz_marker_controller.py) | 6-DoF `InteractiveMarker` feedback state machine (`RvizFrameEditorController`) and descendant marker pose synchronization. |
| `//tools/world:rviz_marker_node_lib` | [`rviz_marker_node.py`](rviz_marker_node.py) | Standalone ROS 2 `rclpy` `InteractiveMarkerServer` node and 6-DoF `InteractiveMarker` builder (`build_6dof_interactive_marker`) bridged over JSON-lines stdio or run in-process. |

## Usage Examples

```bash
# Apply default OMTS .pbtxt scene updates and synchronize Gazebo sim_world:
bazel run //tools/world:apply_scene_updates -- \
  --address=localhost:17080 \
  --reset_sim

# Inspect live objects, resources, and frame transforms:
bazel run //tools/world:inspect_world -- --address=localhost:17080
```

Without `--files`, `apply_scene_updates` applies every
`configs/<setup>/*.updates.pbtxt` (`--setup`, default `omts`) in alphabetical
order, except `NON_DEFAULT_FILES`: the reBot cell's layout files
(`cube40.updates.pbtxt`, `printer_door_test.updates.pbtxt`,
`printer_unload.updates.pbtxt`) and the closed-door state
(`printer_door_closed.updates.pbtxt`). It prints the files it skipped;
name them with `--files` to apply them. Other files the default deploy does not
load are still applied, such as `test_parts.updates.pbtxt`, whose rules for
objects that are not deployed are skipped. Before applying, it prints a
`WARNING:` to stderr when `--files` names files that override each other: two
layout files (the last one sets the printer's pose) or both door states (the
last one wins). It still applies them. Put the layout file after
`printer.updates.pbtxt` and `printed_part.updates.pbtxt`, which it overrides.

## Belief and Gazebo side by side (`view_worlds.sh`, `//tools/world:compare_worlds`)

`tools/world/view_worlds.sh` opens the Gazebo GUI (`gz sim -g`) on the
cluster's simulation and runs `compare_worlds --markers --watch 1`, which draws
every belief object into that window as a magenta ghost (its name, an axis
triad and, for the test parts, their box) and prints, every second, which
objects each world has and how far apart they are (mm, deg), plus the door
angle in belief and in Gazebo. An object spawned in belief gets a ghost within
a second; one deleted from belief loses it while Gazebo's model stays. Both are
read-only. `compare_worlds` alone (no `--markers`) prints the table once, or
every `--watch` seconds; `--only_differences` hides matching objects.

Gazebo's side is the solution's `sim_world`. Its object poses follow the
simulator, but its joint values keep what the last simulation reset wrote, so
joints are not compared and the door angle is read from Gazebo's pose stream
(`gz topic`). Needs `gz` on the PATH and, for the markers, a running GUI with
the same `GZ_PARTITION`, `GZ_IP` and `GZ_RELAY` (the script sets them).

## RViz 6-DoF Interactive Frame Editor (`//tools/world:edit_frames_rviz`)

### Prerequisites

ROS 2 (providing `rclpy`, `interactive_markers`, `visualization_msgs`, and
`rmw_zenoh_cpp`) must be installed and sourced in your active shell environment
(`python3` on `PATH`, or specified via `--ros_python`), as it is required by the
`InteractiveMarkerServer` node (`rviz_marker_node.py`).

### Running the Interactive Frame Editor

With your ROS 2 environment sourced in the shell:

```bash
bazel run //tools/world:edit_frames_rviz -- \
  --address=localhost:17080 \
  --zenoh_endpoint=tcp/127.0.0.1:7447

# For the lab_bb_01 cell setup (or pass explicit --files):
bazel run //tools/world:edit_frames_rviz -- \
  --setup=lab_bb_01 \
  --address=localhost:17080 \
  --zenoh_endpoint=tcp/127.0.0.1:7447

# Enable interactive markers only for specific frames/transforms (--frame / --frames):
bazel run //tools/world:edit_frames_rviz -- \
  --setup=lab_bb_01 \
  --frame view place_vise
```

### Connecting RViz (Local or Remote over SSH)

1. Ensure the cluster's Zenoh router port (`7447`) and solution gRPC port (`17080`) are reachable (forward `-L 7447:127.0.0.1:7447 -L 17080:127.0.0.1:17080` if connecting from a remote workstation over SSH), and launch RViz with `rmw_zenoh_cpp`:
   ```bash
   export RMW_IMPLEMENTATION=rmw_zenoh_cpp
   export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/127.0.0.1:7447"]'
   rviz2
   ```
2. In RViz:
   - Set **Global Options -> Fixed Frame** to `root`.
   - Click **Add** -> **By display type** -> **rviz_default_plugins/InteractiveMarkers** (or **By topic** -> `/omts_frame_editor/update` -> **InteractiveMarkers**).
   - Set **Update Topic** to `/omts_frame_editor/update`.
   - Select **Interact** in the top RViz toolbar.
3. **Interactive Controls**:
   - **Drag 6-DoF arrows/rings**: Translates or rotates the frame/object along X, Y, Z axes, streaming `/tf` and `solution.world` updates live during drag and **auto-saving to `.updates.pbtxt` on mouse release**.
   - **Right-click a marker**: Opens the context menu to **Save Pose to .pbtxt Now**, **Snap to Gripper TCP (`tool_frame`)**, **Toggle Control Axes (Local `INHERIT` / Parent `FIXED`)**, **Revert Pose from `.pbtxt`**, or **Reset Gazebo Simulation**.
