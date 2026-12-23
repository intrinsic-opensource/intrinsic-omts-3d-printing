# Behavior Trees & Motion Subtrees (`src/behaviors/`)

Composable SBL Behavior Tree builders and motion primitives orchestrating the
end-to-end machine tending cycle.

## Modules

| Module | Entrypoint Function | Role in Machine Tending Cycle |
| :--- | :--- | :--- |
| [`machine_tending_bt.py`](machine_tending_bt.py) | `build_machine_tending_behavior_tree` | Assembles all 5 subtrees into a single `bt.Sequence` and wraps it in `bt.Loop(max_times=...)` for multi-cycle (`> 1`) or continuous (`<= 0`) execution. |
| [`motions.py`](motions.py) | `create_move_to_frame_task`, `create_compliant_touchdown_task`, `create_relative_retract_task` | Reusable building blocks for Cartesian frame alignment, force-controlled contact (`move_to_contact`), and linear `-Z` tool retracts (`RelativePoseEquality`). |
| [`pick.py`](pick.py) | `build_pick_from_infeed_subtree` | **Subtree 1**: Optional CNC door/vise prep, view pose alignment, 3D vision pose estimation & dynamic grasp frame update, optional grasp planner step, compliant touchdown, 3 cm `-Z` retract, grasp, world attach, and linear lift. |
| [`load_machine.py`](load_machine.py) | `build_load_machine_subtree` | **Subtree 2**: Door/vise open verification, blended/direct approach to CNC entry & vise, compliant seating into jaws, vise clamp, release, world detach, and linear exit. |
| [`machining.py`](machining.py) | `build_machining_handshake_subtree` | **Subtree 3**: Robot standby outside enclosure, CNC door close, 0.5 s cycle-start DIO pulse, and cycle-complete wait/timeout. |
| [`unload_machine.py`](unload_machine.py) | `build_unload_machine_subtree` | **Subtree 4**: Door/vise open, machine & vise approach, compliant touchdown to machined part, 3 cm `-Z` retract, grasp, world attach, 3 cm `-Z` lift clear of vise jaws, and linear extraction. |
| [`return_infeed.py`](return_infeed.py) | `build_return_to_infeed_subtree` | **Subtree 5**: Blended/direct approach to infeed placement frame, compliant table touchdown, release, world detach, linear retract, and return to `view` frame. |
| [`open_door.py`](open_door.py) | `build_open_door_tree` | **Not part of the cycle**: opens the printer's door (reBot cell, in simulation and on the real arm) with one tree of installed skills: gripper open, then a Fallback over the look poses (`door.look_joints`, then `door.look_joints_fallbacks`; each try: look move, marker detection, printer pose write; none locating the printer fails the tree before any approach), `ai.omts.generate_arc_frames`, grasp of the handle's bar (design G; opening only pulls it), one Selector over blended JOINT swings, longest first (each runs only if its `ai.intrinsic.preplan_motion`, a close proxy for `move_robot`'s own plan, passes, then sets the belief door angle; a swing whose `move_robot` then fails releases, backs off and fails the tree), release and retreat. Built from the `door:` config section; run by `//tools/printer:open_door_bt` (`research/HANDOFF.md` 5f.9). Also, for `unload_printer`'s closing: `build_approach_handle_tree` (closing arcs for a few waypoint layouts that keep clear of the arm's shoulder singularity on the arc, then the pre-grasp), `build_plan_guide_tree` (one layout's LINEAR grasp and JOINT arc, planned only, as exactly the two `move_robot` calls the guide runs), `build_guide_door_tree` (grasp, close, guide to a few degrees before closed), `build_release_door_tree` (let go, back off, park) and `build_leave_handle_tree` (nothing was grasped: back by the handle looks and park, no back-off). `build_close_door_tree` closes it from the 90 deg stop for `//tools/printer:close_door_bt` (the real arm): the opening's arc in reverse, released at `door.close_release_deg`. |
| [`explore_unload.py`](explore_unload.py) | `build_scan_tree`, `build_spawn_printer_tree`, `build_spawn_object_task`, `build_look_at_bed_tree`, `build_pick_part_tree`, `build_find_handle_tree` | **Not part of the cycle**: the operations of `//tools/printer:unload_printer` (simulation only), each run alone with host checks in between. |

## Key Orchestration Rules

* **Single Executive Submission**: All subtrees are composed into one
  `bt.BehaviorTree` executed via a single `solution.executive.run(tree)` call.
* **Optional CNC Hardware (`machine=None`)**: When `config.machine` is `None`
  (e.g., `lab_bb_01`), door, vise, and cycle handshake nodes are automatically
  omitted without branching at runtime.
* **Segment-Scoped Collision Rules**: Contact and close-proximity segments attach
  targeted `CollisionRule` exclusions (e.g., excluding `[gripper, workpiece]`
  during `-Z` linear retracts or `[gripper, vise]` during vise approach) rather
  than disabling collision checking globally.
* **Optional Grasp Planner (`grasp_planner=None`)**: `None` selects the built-in
  cuboid-center behaviour, where the perception pipeline publishes `pre_grasp` /
  `grasp` itself and no extra node is emitted. A supplied
  `GraspPlannerInterface` adds one node immediately after the perception
  pipeline, so it refines a pose perception has already established, and
  perception is built with `publish_grasp_frames=False` so exactly one component
  writes those frames; a planner failure can never leave a stale heuristic
  grasp behind. Passing a planner with a non-perception infeed mode is a
  `ValueError` rather than a silent no-op.
