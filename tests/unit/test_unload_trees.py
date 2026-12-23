# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


"""The unload flow's trees, built against fake skills and a mock robot."""

import dataclasses
import math
import types
from typing import Any
from unittest import mock

from absl.testing import absltest
from google.protobuf import struct_pb2
from intrinsic.executive.proto import behavior_call_pb2, behavior_tree_pb2
from intrinsic.solutions import behavior_tree as bt

from src.behaviors import explore_unload, open_door, pick
from src.core import door, poses
from src.core.config import RobotConfig, load_app_config
from src.hardware.gripper import GripperInterface
from src.hardware.robot import Robot

_CONFIG = "configs/rebot/app_config_unload.yaml"
_CONTACT = [("gripper", "printer/crank_handle")]
_PRINTER = poses.yaw_pose(0.75, -0.0064, 0.0, 90.0)


def _fake_action(skill_id: str) -> mock.MagicMock:
  action = mock.MagicMock(spec=bt.ActionBase)
  action.proto = behavior_call_pb2.BehaviorCall(skill_id=skill_id)
  if skill_id == "ai.intrinsic.move_robot":
    action.proto.parameters.Pack(struct_pb2.Struct())
  return action


def _fake_solution() -> mock.MagicMock:
  solution = mock.MagicMock()
  solution.resources.__getitem__.side_effect = lambda name: f"resource:{name}"
  solution.calls = {}
  for package, names in (
    ("intrinsic", ("create_object", "update_world", "control_pinch_gripper")),
    (
      "omts",
      (
        "detect_aruco_markers",
        "generate_arc_frames",
        "plan_cuboid_grasp",
        "locate_known_part",
        "locate_door_handle",
      ),
    ),
  ):
    for name in names:
      skill_id = f"ai.{package}.{name}"
      solution.calls[skill_id] = []

      def side_effect(*args, _id=skill_id, **kwargs):
        del args
        solution.calls[_id].append(kwargs)
        return _fake_action(_id)

      getattr(
        getattr(solution.skills.ai, package), name
      ).side_effect = side_effect
  return solution


def _named(*args, **kwargs) -> bt.Node:
  del args
  return bt.Sequence(name=kwargs.get("name", "mock"), children=[])


def _robot() -> mock.MagicMock:
  robot = mock.MagicMock(spec=Robot)
  for builder in (
    robot.build_move_joint_task,
    robot.build_move_cartesian_task,
    robot.build_move_blended_cartesian_task,
    robot.build_move_relative_cartesian_task,
    robot.build_preplan_task,
    robot.build_attach_object_task,
    robot.build_detach_object_task,
  ):
    builder.side_effect = _named
  return robot


def _gripper() -> mock.MagicMock:
  gripper = mock.MagicMock(spec=GripperInterface)
  gripper.build_open_task.side_effect = _named
  gripper.build_close_task.side_effect = _named
  # The sim's pinch gripper cannot tell whether it holds the part.
  gripper.build_check_hold_task.return_value = None
  return gripper


def _walk(node: behavior_tree_pb2.BehaviorTree.Node):
  yield node
  children = list(node.sequence.children) + [
    t.node for t in node.fallback.tries
  ]
  children += [b.node for b in node.selector.branches]
  if node.HasField("loop"):
    children.append(node.loop.do)
  if node.HasField("branch"):
    children += [node.branch.then, getattr(node.branch, "else")]
  for child in children:
    yield from _walk(child)


def _proto(node: bt.Node) -> behavior_tree_pb2.BehaviorTree.Node:
  tree = bt.BehaviorTree(name="t", root=node)
  tree.validate_id_uniqueness()
  return tree.proto.root


class UnloadTreesTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.config = load_app_config(_CONFIG)
    self.solution = _fake_solution()
    self.robot = _robot()
    self.gripper = _gripper()

  def _no_branch(self, node: bt.Node) -> behavior_tree_pb2.BehaviorTree.Node:
    root = _proto(node)
    self.assertFalse(any(n.HasField("branch") for n in _walk(root)))
    return root

  def _exclusions(self, builder) -> list[Any]:
    return [
      c.kwargs.get("excluded_collision_pairs") for c in builder.call_args_list
    ]

  def test_scan_a_failed_move_stops_and_a_failed_detection_tries_on(self):
    root = self._no_branch(
      explore_unload.build_scan_tree(self.solution, self.robot, self.config)
    )
    count = len(self.config.unload.scan_joints)
    joints = [
      list(c.args[0].joints)
      for c in self.robot.build_move_joint_task.call_args_list
    ]
    self.assertEqual(joints, [list(j) for j in self.config.unload.scan_joints])
    # Every move is a Sequence's first child, never a Fallback's try: its
    # failure fails the whole tree.
    node = root
    for index in range(count):
      self.assertTrue(node.HasField("sequence"))
      move, rest = node.sequence.children
      self.assertEqual(
        move.name, f"Scan: move to scan pose ({index + 1}/{count})"
      )
      self.assertTrue(rest.HasField("fallback"))
      detect, node = [t.node for t in rest.fallback.tries]
      self.assertIn("detect", detect.name)
    self.assertTrue(node.HasField("fail"))
    detections = self.solution.calls["ai.omts.detect_aruco_markers"]
    self.assertLen(detections, count)
    for call in detections:
      self.assertEqual(call["return_value_key"], explore_unload.SCAN_RESULT)
      self.assertEqual(call["camera"], "resource:wrist_camera")
    # No exclusion at all while the printer is not in the world.
    self.assertEqual(
      self._exclusions(self.robot.build_move_joint_task), [None] * count
    )

  def test_spawn_printer_creates_it_closed_and_writes_view(self):
    self._no_branch(
      explore_unload.build_spawn_printer_tree(
        self.solution, self.config, _PRINTER
      )
    )
    (create,) = self.solution.calls["ai.intrinsic.create_object"]
    self.assertEqual(create["object_names"], ["printer"])
    self.assertEqual(create["object_to_create"].name, "printer")
    self.assertEqual(create["object_to_create"].package, "ai.intrinsic")
    self.assertFalse(create["attach_to_create_at_frame"])
    self.assertAlmostEqual(create["poses"][0].position.x, 0.75)
    updates = [
      c["update"] for c in self.solution.calls["ai.intrinsic.update_world"]
    ]
    joints = {
      u.update_object_joint.joint_name: u.update_object_joint.joint_position
      for u in updates
      if u.HasField("update_object_joint")
    }
    self.assertAlmostEqual(joints["door_hinge"], 1.5708)  # closed
    self.assertAlmostEqual(joints["crank_pivot"], 1.0999)
    frames = {
      u.update_transform.node_b.by_name.frame.frame_name: u.update_transform
      for u in updates
      if u.HasField("update_transform")
    }
    self.assertEqual(set(frames), {"view", "outfeed_transit"})
    view = frames["view"].a_t_b.position
    # bed_view_A's root_t_tool in geometry.json.
    self.assertAlmostEqual(view.x, 0.33876, places=4)
    self.assertAlmostEqual(view.y, -0.03219, places=4)
    self.assertAlmostEqual(view.z, 0.4267, places=4)
    transit = frames["outfeed_transit"].a_t_b.position
    self.assertAlmostEqual(
      math.hypot(transit.x, transit.y), math.hypot(view.x, view.y)
    )

  def test_spawn_object_rejects_bad_ids_and_poses(self):
    with self.assertRaises(ValueError):
      explore_unload.build_spawn_object_task(
        self.solution,
        asset_id="printer",
        object_name="p",
        root_t_object=_PRINTER,
      )
    with self.assertRaises(ValueError):
      explore_unload.build_spawn_object_task(
        self.solution,
        asset_id="ai.intrinsic.printer",
        object_name="p",
        root_t_object=((math.nan, 0, 0), (0, 0, 0, 1)),
      )

  def test_look_at_bed_locates_the_configured_parts(self):
    self._no_branch(
      explore_unload.build_look_at_bed_tree(
        self.solution, self.robot, self.config
      )
    )
    calls = self.solution.calls["ai.omts.locate_known_part"]
    self.assertLen(calls, 2)  # view A, then bed view B
    for call in calls:
      self.assertEqual(call["return_value_key"], explore_unload.PART_RESULT)
      self.assertEqual(call["min_score"], 0.85)
      self.assertEqual(call["ignore_rows_from"], 480)
      self.assertLen(call["candidates"], 3)
    (move,) = self.robot.build_move_cartesian_task.call_args_list
    self.assertEqual(move.kwargs["target_frame_name"], "view")
    self.assertIsNone(move.kwargs["excluded_collision_pairs"])
    (joints,) = self.robot.build_move_joint_task.call_args_list
    self.assertEqual(
      tuple(joints.args[0].joints),
      self.config.unload.bed_view_fallback_joints[0],
    )

  def test_pick_excludes_only_the_part_contacts_and_leaves_up_and_level(
    self,
  ):
    part = self.config.unload.parts[1]  # 80 x 20 x 40
    root_t_part = ((0.7, 0.0, 0.1634), (0, 0, 0, 1))
    root = self._no_branch(
      explore_unload.build_pick_part_tree(
        self.solution,
        self.robot,
        self.gripper,
        self.config,
        part,
        root_t_part,
        _PRINTER,
        spot_index=2,
      )
    )
    names = [c.name for c in root.sequence.children]
    self.assertEqual(
      names[:6],
      [
        "Write frame outfeed_2_place",
        "Write frame outfeed_2_preplace",
        "Write frame outfeed_2_approach",
        "Write frame unload_lift",
        "Write frame unload_retract",
        "Plan the grasp of test_cuboid_80x20x40",
      ],
    )
    self.assertFalse(any("Lift the Part" in n for n in names))
    self.assertFalse(any("Pre-Grasp" in n and "Retract" in n for n in names))
    # The last two moves: LINEAR to the lift, then to the retract.
    last = self.robot.build_move_cartesian_task.call_args_list[-2:]
    self.assertEqual(
      [c.kwargs["target_frame_name"] for c in last],
      ["unload_lift", "unload_retract"],
    )
    for c in last:
      self.assertEqual(c.kwargs["motion_type"], "LINEAR")
    frames = explore_unload.exit_frames(
      self.config, part, root_t_part, _PRINTER
    )
    grasp = explore_unload.part_grasp(self.config, part, root_t_part)
    lift, retract = frames["unload_lift"], frames["unload_retract"]
    up = [a - b for a, b in zip(lift[0], grasp.grasp_position, strict=True)]
    for got, want in zip(up, (0.0, 0.0, 0.02), strict=True):
      self.assertAlmostEqual(got, want, places=9)
    out = [a - b for a, b in zip(retract[0], lift[0], strict=True)]
    # The printer's +y is the root's -x at yaw 90.
    for got, want in zip(out, (-0.2, 0.0, 0.0), strict=True):
      self.assertAlmostEqual(got, want, places=9)
    self.assertEqual(lift[1], grasp.orientation)
    self.assertEqual(retract[1], grasp.orientation)
    (plan,) = self.solution.calls["ai.omts.plan_cuboid_grasp"]
    self.assertEqual(plan["camera_name"], "root")
    self.assertEqual(plan["target_scene_object_id"], "")
    self.assertEqual(plan["yaw_symmetry_degrees"], 180.0)
    place = self.solution.calls["ai.intrinsic.update_world"][0]["update"]
    self.assertAlmostEqual(
      place.update_transform.a_t_b.position.z, part.half_height_m, places=4
    )
    want = {
      ("gripper", "unload_part"),
      ("printer/heatbed_link", "unload_part"),
      ("rebot_ground", "unload_part"),
    }
    for pairs in self._exclusions(self.robot.build_move_cartesian_task):
      self.assertEqual(set(pairs), want)
    self.robot.build_attach_object_task.assert_called_once_with(
      object_name="unload_part", name="Attach unload_part to Gripper"
    )

  def test_every_written_frame_is_created_first(self):
    created = set(explore_unload.written_frames(self.config))
    self.assertLen(created, len(explore_unload.written_frames(self.config)))
    trees = [
      explore_unload.build_spawn_printer_tree(
        self.solution, self.config, _PRINTER
      ),
      explore_unload.build_look_at_bed_tree(
        self.solution, self.robot, self.config
      ),
      explore_unload.build_find_handle_tree(
        self.solution, self.robot, self.config
      ),
    ]
    for spot in range(len(self.config.outfeed.spots)):
      for part in self.config.unload.parts:
        trees.append(
          explore_unload.build_pick_part_tree(
            self.solution,
            self.robot,
            self.gripper,
            self.config,
            part,
            ((0.72, 0.0, 0.1434 + part.half_height_m), (0, 0, 0, 1)),
            _PRINTER,
            spot_index=spot,
          )
        )
    written = set()
    for tree in trees:
      for node in _walk(_proto(tree)):
        if node.name.startswith("Write frame "):
          written.add(node.name.removeprefix("Write frame "))
      # And every update_world that moves a root frame names one of them.
    for call in self.solution.calls["ai.intrinsic.update_world"]:
      update = call["update"]
      if update.HasField("update_transform"):
        ref = update.update_transform.node_to_update
        if ref.HasField("by_name") and ref.by_name.HasField("frame"):
          written.add(ref.by_name.frame.frame_name)
    self.assertNotEmpty(written)
    self.assertContainsSubset(written, created)
    self.assertIn(explore_unload.LIFT_FRAME, written)
    self.assertIn(explore_unload.RETRACT_FRAME, written)

  def test_find_handle_looks_in_turn_and_moves_stop(self):
    # The committed cell has no look (none sees the bar at the 90 deg stop);
    # a cell that has some tries them in turn.
    looks = ((0.1,) * 6, (0.2,) * 6)
    config = dataclasses.replace(
      self.config,
      unload=dataclasses.replace(self.config.unload, handle_look_joints=looks),
    )
    root = self._no_branch(
      explore_unload.build_find_handle_tree(self.solution, self.robot, config)
    )
    self.assertTrue(root.sequence.children[0].HasField("sequence"))
    calls = self.solution.calls["ai.omts.locate_door_handle"]
    self.assertLen(calls, len(looks))
    for call in calls:
      self.assertEqual(
        (call["min_theta_deg"], call["max_theta_deg"]),
        (75.0, door.THETA_MAX_DEG),
      )
      self.assertEqual(call["ignore_rows_from"], 480)
      self.assertEqual(call["return_value_key"], explore_unload.HANDLE_RESULT)

  def test_closing_approach_writes_the_opening_arcs_and_touches_nothing(self):
    for start in (80.0, 85.0, 89.3, 90.0):
      with self.subTest(start=start):
        solution, robot, gripper = _fake_solution(), _robot(), _gripper()
        layouts = door.reverse_layouts(start, 6.0)
        root = open_door.build_approach_handle_tree(
          solution,
          robot,
          gripper,
          self.config.door,
          start_deg=start,
          release_deg=6.0,
          layouts=layouts,
        )
        self._no_branch(root)
        arcs = solution.calls["ai.omts.generate_arc_frames"]
        self.assertEqual([a["num_waypoints"] for a in arcs], layouts)
        for arc, n in zip(arcs, layouts, strict=True):
          # The opening's arc, from the closed door to the measured angle,
          # with the opening's capped grip turn.
          self.assertAlmostEqual(arc["total_angle_deg"], -start)
          self.assertLessEqual(start / n, 2.5)
          self.assertEqual(arc["frame_prefix"], f"door_close_n{n}")
        orientation = solution.skills.ai.omts.generate_arc_frames.omts.motion
        for call in orientation.ToolOrientation.call_args_list:
          self.assertEqual(
            call.kwargs["end_angle_to_radius_deg"],
            self.config.door.end_angle_to_radius_deg,
          )
        # Belief door closed for the frames, then back at the measured angle;
        # the fallback puts it back too.
        doors = [
          u["update"].update_object_joint.joint_position
          for u in solution.calls["ai.intrinsic.update_world"]
        ]
        self.assertAlmostEqual(doors[0], door.theta_to_q(0.0))
        self.assertAlmostEqual(doors[1], door.theta_to_q(start))
        self.assertAlmostEqual(doors[2], door.theta_to_q(start))
        (pregrasp,) = robot.build_move_cartesian_task.call_args_list
        self.assertEqual(
          pregrasp.kwargs["target_frame_name"],
          f"door_close_n{layouts[0]}_retreat",
        )
        self.assertIsNone(pregrasp.kwargs["excluded_collision_pairs"])
        gripper.build_close_task.assert_not_called()
        robot.build_move_blended_cartesian_task.assert_not_called()

  def test_closing_plan_is_of_the_guides_two_moves(self):
    planner, runner = _robot(), _robot()
    open_door.build_plan_guide_tree(
      planner, self.config.door, start_deg=89.0, release_deg=6.0, waypoints=41
    )
    open_door.build_guide_door_tree(
      _fake_solution(),
      runner,
      _gripper(),
      self.config.door,
      start_deg=89.0,
      release_deg=6.0,
      waypoints=41,
    )
    # The same builder calls, with the same arguments, for plan and run.
    for builder in (
      "build_move_cartesian_task",
      "build_move_blended_cartesian_task",
    ):
      self.assertEqual(
        getattr(planner, builder).call_args_list,
        getattr(runner, builder).call_args_list,
        builder,
      )
    (grasp,) = planner.build_move_cartesian_task.call_args_list
    self.assertEqual(grasp.kwargs["motion_type"], "LINEAR")
    (grasp_call,) = planner.build_move_cartesian_task.call_args_list
    self.assertEqual(
      grasp_call.kwargs["target_frame_name"], "door_close_n41_wp_40"
    )
    (arc,) = planner.build_move_blended_cartesian_task.call_args_list
    index, _ = door.reverse_release(89.0, 6.0, 41)
    # Waypoints 39 down to the release, the grasp at 40 excluded.
    self.assertLen(arc.args[0], 40 - index)
    self.assertEqual(arc.kwargs["motion_type"], "JOINT")
    (plan,) = planner.build_preplan_task.call_args_list
    self.assertEqual(
      [t.name for t in plan.args[0]],
      ["Door: move to the handle (LINEAR)", arc.kwargs["name"]],
    )

  def test_closing_guide_grasps_and_swings_the_planned_layout(self):
    solution, robot, gripper = _fake_solution(), _robot(), _gripper()
    root = open_door.build_guide_door_tree(
      solution,
      robot,
      gripper,
      self.config.door,
      start_deg=89.0,
      release_deg=6.0,
      waypoints=41,
    )
    self._no_branch(root)
    self.assertEmpty(solution.calls["ai.omts.generate_arc_frames"])
    (swing,) = robot.build_move_blended_cartesian_task.call_args_list
    index, let_go = door.reverse_release(89.0, 6.0, 41)
    self.assertAlmostEqual(let_go, 89.0 * (index + 1) / 41)
    self.assertLen(swing.args[0], 40 - index)
    self.assertEqual(swing.args[0][0], ("root", "door_close_n41_wp_39"))
    self.assertEqual(
      swing.args[0][-1], ("root", f"door_close_n41_wp_{index:02d}")
    )
    self.assertEqual(swing.kwargs["excluded_collision_pairs"], _CONTACT)
    self.assertEqual(
      [c.name for c in root.children],
      [
        "Door: move to the handle (LINEAR)",
        "Door: close on the handle",
        swing.kwargs["name"],
      ],
    )
    (grasp,) = robot.build_move_cartesian_task.call_args_list
    self.assertEqual(grasp.kwargs["excluded_collision_pairs"], _CONTACT)
    with self.assertRaises(ValueError):
      open_door.build_guide_door_tree(
        solution,
        robot,
        gripper,
        self.config.door,
        start_deg=89.0,
        release_deg=6.0,
      )

  def test_leave_handle_only_records_and_parks(self):
    root = open_door.build_leave_handle_tree(
      self.solution,
      self.robot,
      self.config.door,
      measured_deg=89.0,
      park_joints=self.config.unload.start_joints,
    )
    self.assertEqual(
      [c.name for c in root.children],
      [
        "Door: record the measured angle (best effort)",
        "Park, else stay at the handle look",
      ],
    )
    via = open_door.build_leave_handle_tree(
      self.solution,
      self.robot,
      self.config.door,
      measured_deg=85.0,
      park_joints=self.config.unload.start_joints,
      via_joints=[(0.2,) * 6, (0.1,) * 6],
    )
    self.assertEqual(
      [c.name for c in via.children][1:],
      [f"Back by handle look {i}" for i in (1, 2)]
      + ["Park, else stay at the handle look"],
    )
    self.gripper.build_open_task.assert_not_called()
    self.robot.build_move_relative_cartesian_task.assert_not_called()

  def test_closing_rejects_bad_angles(self):
    for start, release in ((6.0, 6.0), (5.0, 6.0), (181.0, 6.0), (90.0, 0.0)):
      with self.assertRaises(ValueError):
        open_door.build_guide_door_tree(
          self.solution,
          self.robot,
          self.gripper,
          self.config.door,
          start_deg=start,
          release_deg=release,
        )

  def test_held_correction_only_continues_the_arc(self):
    root = open_door.build_guide_door_tree(
      self.solution,
      self.robot,
      self.gripper,
      self.config.door,
      start_deg=14.0,
      release_deg=6.0,
      held=True,
    )
    self.assertLen(root.children, 2)
    self.gripper.build_open_task.assert_not_called()
    self.gripper.build_close_task.assert_not_called()
    (arc,) = self.solution.calls["ai.omts.generate_arc_frames"]
    self.assertEqual(arc["frame_prefix"], "door_close_held_n4")
    self.assertAlmostEqual(arc["total_angle_deg"], 8.0)

  def test_release_opens_backs_off_and_parks(self):
    root = open_door.build_release_door_tree(
      self.solution,
      self.robot,
      self.gripper,
      self.config.door,
      measured_deg=6.2,
      park_joints=self.config.unload.start_joints,
    )
    self._no_branch(root)
    self.assertEqual(
      [c.name for c in root.children],
      [
        "Door: release the handle",
        "Door: let the fingers clear the bar",
        "Door: record the measured angle (best effort)",
        "Door: back off 6.0 cm (-Z tool)",
        "Park, else stay backed off",
      ],
    )
    (back,) = self.robot.build_move_relative_cartesian_task.call_args_list
    self.assertEqual(back.kwargs["excluded_collision_pairs"], _CONTACT)
    # The straight park, else one planned around the open door.
    straight, planned = self.robot.build_move_joint_task.call_args_list
    for park in (straight, planned):
      self.assertEqual(
        list(park.args[0].joints), list(self.config.unload.start_joints)
      )
    self.assertNotIn("motion_type", straight.kwargs)
    self.assertEqual(planned.kwargs["motion_type"], "ANY")
    without = open_door.build_release_door_tree(
      self.solution,
      self.robot,
      self.gripper,
      self.config.door,
      measured_deg=None,
      park_joints=self.config.unload.start_joints,
    )
    self.assertEqual(
      [c.name for c in without.children],
      [
        "Door: release the handle",
        "Door: let the fingers clear the bar",
        "Door: back off 6.0 cm (-Z tool)",
      ],
    )

  def test_open_door_swings_are_a_selector_without_branch(self):
    door_cfg = dataclasses.replace(self.config.door)
    root = self._no_branch(
      open_door.build_open_door_tree(
        self.solution, self.robot, self.gripper, door_cfg
      )
    )
    selectors = [n for n in _walk(root) if n.HasField("selector")]
    self.assertLen(selectors, 1)
    (selector,) = selectors
    # 90 (the door's stop, no fallback), then the give-up, always true.
    self.assertLen(selector.selector.branches, 2)
    self.assertEqual(
      selector.selector.branches[-1].condition.blackboard.cel_expression,
      "true",
    )


class PickLiftTest(absltest.TestCase):
  def _names(self, config) -> list[str]:
    return [
      n.name
      for n in pick.build_grasp_and_retract_tasks(
        _robot(), _gripper(), config, lift_m=config.cycle.lift_after_grasp_m
      )
    ]

  def test_existing_cells_have_no_lift(self):
    for path in (
      "configs/rebot/app_config.yaml",
      "configs/rebot/app_config_cube40.yaml",
      "configs/omts/app_config.yaml",
      "configs/lab_bb_01/app_config.yaml",
    ):
      config = load_app_config(path)
      self.assertEqual(config.cycle.lift_after_grasp_m, 0.0)
      self.assertNotIn("Lift", " ".join(self._names(config)), msg=path)

  def test_lift_offset_is_world_up_in_the_tilted_tool(self):
    for tilt in (0.0, 30.0, 75.0):
      x, y, z = pick.lift_offset(0.01, tilt, 0.06)
      t = math.radians(tilt)
      # The tool's z axis points down, tilted by t about its y axis: world-up
      # in the tool frame is (sin t, 0, -cos t).
      self.assertAlmostEqual(x, 0.01 * math.sin(t))
      self.assertEqual(y, 0.0)
      self.assertAlmostEqual(z, -0.01 * math.cos(t))

  def test_lift_above_the_pregrasp_height_is_rejected(self):
    self.assertIsNotNone(pick.lift_offset(0.0155, 75.0, 0.06))
    for bad in (0.016, -0.001, math.nan):
      with self.assertRaises(ValueError):
        pick.lift_offset(bad, 75.0, 0.06)

  def test_lift_needs_the_cuboid_center_planner(self):
    config = load_app_config(_CONFIG)
    moveit = dataclasses.replace(
      config, grasp=dataclasses.replace(config.grasp, planner="moveit")
    )
    with self.assertRaises(ValueError):
      pick.build_grasp_and_retract_tasks(
        _robot(), _gripper(), moveit, lift_m=0.01
      )

  def test_lift_is_linear_to_the_grasp_after_attach(self):
    config = load_app_config(_CONFIG)
    robot = _robot()
    names = [
      n.name
      for n in pick.build_grasp_and_retract_tasks(
        robot, _gripper(), config, lift_m=0.015
      )
    ]
    self.assertEqual(
      names[-3:],
      [
        "Attach unload_part to Gripper",
        "Lift the Part 15 mm Straight Up",
        "Retract to Dynamic Pre-Grasp (root/pre_grasp)",
      ],
    )
    lift = robot.build_move_cartesian_task.call_args_list[-2]
    self.assertEqual(lift.kwargs["motion_type"], "LINEAR")
    self.assertEqual(lift.kwargs["target_frame_name"], "grasp")
    (x, _, z), _ = lift.kwargs["target_frame_offset"]
    self.assertAlmostEqual(math.hypot(x, z), 0.015)

  def test_exit_frames_replace_the_retract(self):
    config = load_app_config(_CONFIG)
    robot = _robot()
    names = [
      n.name
      for n in pick.build_grasp_and_retract_tasks(
        robot, _gripper(), config, exit_frames=["up", "out"]
      )
    ]
    self.assertEqual(
      names[-3:],
      [
        "Attach unload_part to Gripper",
        "Leave with the Part (root/up, LINEAR)",
        "Leave with the Part (root/out, LINEAR)",
      ],
    )
    with self.assertRaises(ValueError):
      pick.build_grasp_and_retract_tasks(
        robot, _gripper(), config, lift_m=0.01, exit_frames=["up"]
      )

  def test_exit_frames_need_a_tilted_grasp_and_a_level_printer(self):
    config = load_app_config(_CONFIG)
    part = config.unload.parts[0]
    flat = dataclasses.replace(
      config,
      grasp=dataclasses.replace(config.grasp, approach_tilt_degrees=0.0),
    )
    pose = ((0.72, 0.0, 0.164), (0, 0, 0, 1))
    with self.assertRaises(ValueError):
      explore_unload.exit_frames(flat, part, pose, _PRINTER)
    on_its_back = (_PRINTER[0], (0.7071068, 0.0, 0.0, 0.7071068))
    with self.assertRaises(ValueError):
      explore_unload.exit_frames(config, part, pose, on_its_back)


class StrictRobotTest(absltest.TestCase):
  def _robot(self, strict: bool) -> tuple[Robot, Any]:
    solution = mock.MagicMock()
    solution.world.list_object_names.return_value = ["root", "rebot", "gripper"]
    solution.skills.ai.intrinsic.move_robot.return_value = bt.PythonScript(
      function_body="pass"
    )
    solution.world.get_object.return_value.proto.entities = {
      "e0": types.SimpleNamespace(name="crank_handle")
    }
    robot = Robot(
      solution=solution,
      config=RobotConfig(
        arm_part_name="rebot",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
      ),
      require_excluded_objects=strict,
    )
    return robot, solution

  def test_missing_object_is_skipped_by_default_and_raises_when_strict(self):
    lenient, _ = self._robot(False)
    lenient.build_move_relative_cartesian_task(
      (0.0, 0.0, -0.06), excluded_collision_pairs=_CONTACT
    )
    strict, _ = self._robot(True)
    with self.assertRaisesRegex(ValueError, "printer"):
      strict.build_move_relative_cartesian_task(
        (0.0, 0.0, -0.06), excluded_collision_pairs=_CONTACT
      )

  def test_strict_accepts_present_objects(self):
    strict, solution = self._robot(True)
    solution.world.list_object_names.return_value = [
      "root",
      "rebot",
      "gripper",
      "printer",
    ]
    strict.build_move_relative_cartesian_task(
      (0.0, 0.0, -0.06), excluded_collision_pairs=_CONTACT
    )


if __name__ == "__main__":
  absltest.main()
