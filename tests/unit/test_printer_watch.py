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

"""Tests for the printer watch loop (src/behaviors/printer_watch.py).

The tree is built against fake skills: this checks its shape (one skill call
per printer, bound to that printer's instance; each printer's own marker id;
the handled-job memory), not that the executive runs it. The run in the
simulator is in research/HANDOFF.md 5f.12.
"""

import dataclasses
from typing import Any
from unittest import mock

from absl.testing import absltest
from google.protobuf import struct_pb2
from intrinsic.executive.proto import behavior_call_pb2, behavior_tree_pb2
from intrinsic.solutions import behavior_tree as bt

from src.behaviors import printer_watch
from src.core.config import load_app_config
from src.core.printer_profiles import PrinterRef
from src.hardware.gripper import GripperInterface
from src.hardware.robot import Robot

_REBOT_CONFIG = "configs/rebot/app_config.yaml"
_A = PrinterRef("lab", "printer_lab", 1)
_B = PrinterRef("garage", "printer_garage", 2)


class _Path:
  """What a blackboard value prints as in a CEL expression."""

  def __init__(self, path: str):
    self._path = path

  def __getattr__(self, name: str) -> "_Path":
    return _Path(f"{self._path}.{name}")

  def __str__(self) -> str:
    return self._path


def _fake_action(skill_id: str, index: int) -> mock.MagicMock:
  action = mock.MagicMock(spec=bt.ActionBase)
  action.proto = behavior_call_pb2.BehaviorCall(skill_id=skill_id)
  if skill_id == "ai.intrinsic.move_robot":
    action.proto.parameters.Pack(struct_pb2.Struct())
  action.result = _Path(f"{skill_id.split('.')[-1]}_{index}")
  return action


def _fake_solution() -> mock.MagicMock:
  solution = mock.MagicMock()
  solution.resources.__getitem__.side_effect = lambda name: f"resource:{name}"
  ids = {
    "ai.omts.read_printer_status": solution.skills.ai.omts.read_printer_status,
    "ai.omts.lower_printer_bed": solution.skills.ai.omts.lower_printer_bed,
    "ai.omts.detect_aruco_markers": (
      solution.skills.ai.omts.detect_aruco_markers
    ),
    "ai.omts.generate_arc_frames": solution.skills.ai.omts.generate_arc_frames,
    "ai.intrinsic.update_world": solution.skills.ai.intrinsic.update_world,
    "ai.intrinsic.move_robot": solution.skills.ai.intrinsic.move_robot,
    "ai.intrinsic.preplan_motion": solution.skills.ai.intrinsic.preplan_motion,
  }
  solution.calls = {skill_id: [] for skill_id in ids}

  def make(skill_id):
    def side_effect(*args, **kwargs):
      del args
      solution.calls[skill_id].append(kwargs)
      return _fake_action(skill_id, len(solution.calls[skill_id]))

    return side_effect

  for skill_id, skill in ids.items():
    skill.side_effect = make(skill_id)
  solution.skills.ai.intrinsic.preplan_motion.intrinsic_proto.skills.MoveRobotParams.wrapped_type = struct_pb2.Struct
  solution.world.list_object_names.return_value = ["gripper", "printer"]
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
  ):
    builder.side_effect = _named
  return robot


def _gripper() -> mock.MagicMock:
  gripper = mock.MagicMock(spec=GripperInterface)
  gripper.build_open_task.side_effect = _named
  gripper.build_close_task.side_effect = _named
  return gripper


def _walk(node: behavior_tree_pb2.BehaviorTree.Node):
  yield node
  children = list(node.sequence.children) + [
    t.node for t in node.fallback.tries
  ]
  if node.HasField("loop"):
    children.append(node.loop.do)
  if node.HasField("branch"):
    children += [node.branch.then, getattr(node.branch, "else")]
  for child in children:
    yield from _walk(child)


def _door_cfg():
  return dataclasses.replace(
    load_app_config(_REBOT_CONFIG).door, look_joints_fallbacks=()
  )


class WatchTreeTest(absltest.TestCase):
  def build(self, printers=(_A, _B), **kwargs) -> tuple[Any, bt.Node]:
    solution = _fake_solution()
    root = printer_watch.build_watch_printers_tree(
      solution, _robot(), _gripper(), _door_cfg(), list(printers), **kwargs
    )
    bt.BehaviorTree(name="watch", root=root).validate_id_uniqueness()
    return solution, root

  def test_one_status_read_per_printer_bound_to_its_instance(self):
    solution, _ = self.build()
    reads = solution.calls["ai.omts.read_printer_status"]
    self.assertEqual(
      [r["printer"] for r in reads],
      ["resource:printer_lab", "resource:printer_garage"],
    )
    for read in reads:
      self.assertFalse(read["_with_recommended_config"])
      # The skill takes no list and no printer id: one equipment, one printer.
      self.assertEqual(set(read), {"printer", "_with_recommended_config"})

  def test_each_printer_looks_for_its_own_marker_at_the_configured_pose(self):
    solution, _ = self.build()
    configured = _door_cfg().markers[0]
    detects = solution.calls["ai.omts.detect_aruco_markers"]
    self.assertEqual([d["marker_ids"] for d in detects], [[1], [2]])
    self.assertEqual(
      len({repr(d["printer_t_marker"]) for d in detects}), 1, "same pose"
    )
    self.assertEqual(configured.id, 1)

  def test_a_marker_id_the_door_config_does_not_have_is_still_used(self):
    cfg = _door_cfg()
    changed = printer_watch.door_config_for(
      cfg, PrinterRef("x", "printer_x", 7)
    )
    self.assertEqual([m.id for m in changed.markers], [7])
    self.assertEqual(changed.markers[0].position, cfg.markers[0].position)

  def test_the_loop_is_forever_unless_asked_and_pauses_between_passes(self):
    _, root = self.build(poll_seconds=2.5, max_cycles=0)
    proto = bt.BehaviorTree(name="watch", root=root).proto
    loops = [n for n in _walk(proto.root) if n.HasField("loop")]
    self.assertLen(loops, 1)
    self.assertEqual(loops[0].loop.max_times, 0)
    scripts = [
      n.task.execute_code.python_code.function_body
      for n in _walk(proto.root)
      if n.HasField("task") and n.task.HasField("execute_code")
    ]
    self.assertTrue(any("time.sleep(2.5)" in s for s in scripts))
    _, counted = self.build(max_cycles=3)
    proto = bt.BehaviorTree(name="watch", root=counted).proto
    loop = next(n for n in _walk(proto.root) if n.HasField("loop"))
    self.assertEqual(loop.loop.max_times, 3)

  def test_every_printer_starts_with_no_job_handled(self):
    _, root = self.build()
    proto = bt.BehaviorTree(name="watch", root=root).proto
    data = [
      n.data.create_or_update
      for n in proto.root.sequence.children
      if n.HasField("data")
    ]
    self.assertEqual(
      [d.blackboard_key for d in data],
      ["handled_job_printer_lab", "handled_job_printer_garage"],
    )
    for d in data:
      self.assertEqual(d.cel_expression, "-1")

  def test_the_unload_condition_needs_connection_readiness_and_a_new_job(self):
    _, root = self.build()
    proto = bt.BehaviorTree(name="watch", root=root).proto
    branches = [n.branch for n in _walk(proto.root) if n.HasField("branch")]
    conditions = [
      getattr(b, "if").blackboard.cel_expression
      for b in branches
      if getattr(b, "if").HasField("blackboard")
    ]
    lab = next(
      c
      for c in conditions
      if "handled_job_printer_lab" in c and "ready_for_unload" in c
    )
    self.assertEqual(
      lab,
      "read_printer_status_1.connected && read_printer_status_1.ready_for_unload"
      " && read_printer_status_1.printer_status.job_id"
      " != handled_job_printer_lab",
    )

  def test_a_finished_print_gets_its_bed_lowered_first_hot_or_not(self):
    solution, root = self.build(printers=(_A,))
    calls = [
      {k: str(v) if k == "expected_job_id" else v for k, v in c.items()}
      for c in solution.calls["ai.omts.lower_printer_bed"]
    ]
    self.assertEqual(
      calls,
      [
        {
          "printer": "resource:printer_lab",
          "expected_job_id": "read_printer_status_1.printer_status.job_id",
          "_with_recommended_config": False,
        }
      ],
    )
    proto = bt.BehaviorTree(name="watch", root=root).proto
    branches = [n.branch for n in _walk(proto.root) if n.HasField("branch")]
    conditions = [getattr(b, "if").blackboard.cel_expression for b in branches]
    s = "read_printer_status_1"
    self.assertIn(
      f"{s}.connected && {s}.printer_status.print_finished"
      f" && has({s}.printer_status.job_id)"
      f" && {s}.printer_status.unload_bed_z_mm > 0.0"
      f" && !{s}.printer_status.bed_at_unload_height"
      f" && {s}.printer_status.job_id != handled_job_printer_lab",
      conditions,
    )
    names = [n.name for n in _walk(proto.root)]
    # The bed comes before the unload decision, in the same pass.
    self.assertLess(
      names.index("lab: bed to lower?"),
      names.index("lab: ready and not yet handled?"),
    )

  def test_a_finished_unload_and_a_failed_one_both_remember_the_job(self):
    _, root = self.build(printers=(_A,))
    proto = bt.BehaviorTree(name="watch", root=root).proto
    updates = [
      n.data.create_or_update
      for n in _walk(proto.root)
      if n.HasField("data")
      and n.data.create_or_update.blackboard_key == "handled_job_printer_lab"
      and n.data.create_or_update.cel_expression != "-1"
    ]
    self.assertLen(updates, 3)  # unloaded, unload failed, bed move failed
    for u in updates:
      self.assertEqual(
        u.cel_expression, "read_printer_status_1.printer_status.job_id"
      )

  def test_an_unreadable_printer_is_skipped_not_fatal(self):
    _, root = self.build(printers=(_A,))
    proto = bt.BehaviorTree(name="watch", root=root).proto
    names = [n.name for n in _walk(proto.root)]
    self.assertIn("lab: unreadable, skipped", names)
    self.assertIn("lab: nothing to do", names)

  def test_bad_inputs(self):
    solution, cfg = _fake_solution(), _door_cfg()

    def build(**kwargs):
      args = dict(
        solution=solution,
        robot=_robot(),
        gripper=_gripper(),
        door_cfg=cfg,
        printers=[_A],
      )
      args.update(kwargs)
      return printer_watch.build_watch_printers_tree(**args)

    for bad, text in (
      (dict(printers=[]), "no printers"),
      (dict(poll_seconds=0), "poll_seconds"),
      (dict(poll_seconds=float("nan")), "poll_seconds"),
      (dict(poll_seconds=7200), "poll_seconds"),
      (dict(max_cycles=-1), "max_cycles"),
      (dict(door_cfg=dataclasses.replace(cfg, detect=False)), "door.detect"),
      (dict(printers=[_A, PrinterRef("x", "printer_x", 1)]), "marker id"),
      (dict(printers=[_A, PrinterRef("x", "printer_lab", 5)]), "instance"),
      (dict(printers=[_A, PrinterRef("lab", "printer_x", 5)]), "name"),
    ):
      with self.assertRaisesRegex(ValueError, text, msg=repr(bad)):
        build(**bad)


if __name__ == "__main__":
  absltest.main()
