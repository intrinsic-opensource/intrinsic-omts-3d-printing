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


"""The unload flow's helpers: door angle from the bar, poses, config, Gazebo
reading, and running one operation until it SUCCEEDED."""

import dataclasses
import math
import os
import pathlib
import re
import signal
import tempfile
from unittest import mock

import yaml
from absl.testing import absltest
from intrinsic.executive.proto import run_metadata_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import execution

from src.core import door, poses
from src.core.config import load_app_config
from src.hardware import gripper as gripper_lib
from src.utils import execution_utils
from tests.unit.unload_fake_cell import unload_config
from tools.printer import sync_door, unload_printer

_CONFIG = "configs/rebot/app_config_unload.yaml"
_ARM_LIMITS = "models/rebot_b601_rs/rebot_b601_rs_limits.updates.pbtxt"
_STATE = run_metadata_pb2.RunMetadata


class DoorFromBarTest(absltest.TestCase):
  def test_round_trip(self):
    for theta in (0.0, 6.0, 45.0, 85.0, 90.0):
      got = door.theta_from_bar(door.knob_in_printer(theta))
      self.assertAlmostEqual(got, theta, places=6)

  def test_points_off_the_circle_or_height_are_rejected(self):
    x, y, z = door.knob_in_printer(100.0)
    hx, hy, _ = door.HINGE_IN_PRINTER
    scale = 1.05  # about 23 mm out on a 0.46 m radius
    with self.assertRaisesRegex(ValueError, "circle"):
      door.theta_from_bar((hx + (x - hx) * scale, hy + (y - hy) * scale, z))
    with self.assertRaisesRegex(ValueError, "height"):
      door.theta_from_bar((x, y, z + 0.02))
    with self.assertRaises(ValueError):
      door.theta_from_bar((math.nan, y, z))
    # A point on the circle where the door cannot be.
    with self.assertRaisesRegex(ValueError, "range"):
      door.theta_from_bar(door.point_in_printer(door.KNOB_POS, 250.0))
    # Past the door's 90 deg stop.
    with self.assertRaisesRegex(ValueError, "range"):
      door.theta_from_bar(door.knob_in_printer(115.0))


class ClosingLayoutsTest(absltest.TestCase):
  def test_layouts_keep_the_step_and_clear_the_singularity(self):
    for start in (90.0, 95.0, 100.0, 105.0, 110.0, 114.2, 115.0, 120.0, 122.0):
      layouts = door.closing_layouts(start, 6.0, 85.2, 1.0)
      self.assertLen(layouts, 3)
      self.assertLen(set(layouts), 3)
      clear = [
        min(abs(a - 85.2) for a in door.closing_angles(start, 6.0, n))
        for n in layouts
      ]
      for n in layouts:
        angles = door.closing_angles(start, 6.0, n)
        self.assertAlmostEqual(angles[-1], 6.0)
        self.assertLessEqual((start - 6.0) / n, 2.5 + 1e-9)
      # The first clears 1 deg, or is the clearest one can get with steps of
      # at most 2.5 deg (about 0.9 deg near 90).
      self.assertGreaterEqual(clear[0], min(1.0, max(clear)), start)
      self.assertGreaterEqual(clear[0], 0.9, start)

  def test_without_an_angle_to_avoid_the_fewest_waypoints_come_first(self):
    self.assertEqual(door.closing_layouts(114.0, 6.0), [44, 45, 46])
    self.assertEqual(door.closing_layouts(50.0, 6.0, 85.2), [18, 19, 20])


class PosesTest(absltest.TestCase):
  def test_compose_inverse(self):
    a = poses.yaw_pose(0.75, -0.0064, 0.0, 90.0)
    b = ((0.1, 0.2, 0.3), (0.0, 0.0, 0.0, 1.0))
    ab = poses.compose(a, b)
    self.assertSequenceAlmostEqual(ab[0], (0.75 - 0.2, -0.0064 + 0.1, 0.3))
    back = poses.compose(poses.inverse(a), ab)
    self.assertSequenceAlmostEqual(back[0], b[0])
    self.assertAlmostEqual(poses.yaw_degrees(a[1]), 90.0)
    self.assertAlmostEqual(poses.rotation_degrees(a[1], b[1]), 90.0)
    self.assertAlmostEqual(poses.angle_difference(10.0, 95.0, 90.0), 5.0)


class UnloadConfigTest(absltest.TestCase):
  def _load(self, change) -> None:
    raw = yaml.safe_load(pathlib.Path(_CONFIG).read_text(encoding="utf-8"))
    change(raw)
    with tempfile.TemporaryDirectory() as tmp:
      path = pathlib.Path(tmp) / "c.yaml"
      path.write_text(yaml.safe_dump(raw), encoding="utf-8")
      return load_app_config(path)

  def test_every_joint_pose_is_within_the_arms_application_limits(self):
    # The motion planner refuses a goal outside them, in simulation too.
    text = pathlib.Path(_ARM_LIMITS).read_text(encoding="utf-8")
    limits = {
      int(joint): (float(low), float(high))
      for joint, low, high in re.findall(
        r'joint_application_limits: \{\s*key: "joint(\d)"\s*value: \{\s*'
        r"min_position: (\S+)\s*max_position: (\S+)",
        text,
      )
    }
    self.assertEqual(sorted(limits), [1, 2, 3, 4, 5, 6])
    config = load_app_config(_CONFIG)
    unload = config.unload
    named = {
      "door.look_joints": [config.door.look_joints],
      "unload.start_joints": [unload.start_joints],
      "unload.scan_joints": unload.scan_joints,
      "unload.bed_view_fallback_joints": unload.bed_view_fallback_joints,
      "unload.handle_look_joints": unload.handle_look_joints,
    }
    for name, poses_ in named.items():
      for index, pose in enumerate(poses_):
        self.assertLen(pose, 6)
        for joint, q in enumerate(pose, start=1):
          low, high = limits[joint]
          with self.subTest(pose=f"{name}[{index}]", joint=joint):
            self.assertBetween(q, low, high)

  def test_committed_config_has_the_geometry_values(self):
    config = load_app_config(_CONFIG)
    unload = config.unload
    self.assertLen(unload.parts, 3)
    self.assertEqual(unload.start_joints[0], -1.5708)
    self.assertEmpty(unload.placeholders)
    self.assertEmpty(unload_printer.placeholders(config))
    self.assertEqual(unload.nominal_printer_position, (0.75, -0.0064, 0.0))
    self.assertLen(unload.scan_joints, 4)
    # No handle look: none sees the bar at the 90 deg stop (the config).
    self.assertEmpty(unload.handle_look_joints)
    self.assertLen(unload.bed_view_fallback_joints, 1)
    self.assertEqual(unload.close_release_deg, 6.0)
    self.assertEqual((unload.lift_m, unload.retract_m), (0.02, 0.2))
    self.assertEqual(unload.ignore_rows_from, 480)
    self.assertEqual(config.cycle.lift_after_grasp_m, 0.0)
    self.assertEqual(config.door.target_deg, 90.0)
    self.assertEqual(config.door.target_deg, door.THETA_MAX_DEG)
    self.assertEqual(config.door.fallback_deg, ())
    self.assertFalse(config.door.detect)
    self.assertLen(config.unload.outfeed_positions, len(config.outfeed.spots))

  def test_bad_values_fail_at_load(self):
    for change in (
      lambda r: r["unload"].pop("scan_joints"),
      lambda r: r["unload"].update(typo=1),
      lambda r: r["unload"].update(close_release_deg=2.0),
      lambda r: r["unload"].update(close_release_deg=12.0),
      lambda r: r["unload"].update(scan_joints=[[0.0] * 5]),
      lambda r: r["unload"].update(min_score=0.0),
      lambda r: r["unload"]["parts"][0].update(size_m=[0.04, 0.04, 0.02]),
      lambda r: r["unload"]["parts"][0].update(yaw_symmetry_degrees=45.0),
      lambda r: r["unload"]["parts"][1].update(name="test_cuboid_40x40x40"),
      lambda r: r["unload"].update(printer_t_view_quaternion=[0, 0, 0, 2]),
      lambda r: r["unload"].update(lift_m=0.0),
      lambda r: r["unload"].update(lift_m=0.04),
      lambda r: r["unload"].update(retract_m=0.01),
      lambda r: r["unload"].update(ignore_rows_from=-1),
      lambda r: r["unload"].update(ignore_rows_from=480.5),
      lambda r: r["unload"].update(bed_view_fallback_joints=[[0.0] * 5]),
      lambda r: r["unload"].pop("close_low_origin_position"),
      lambda r: r["unload"].update(close_low_below_deg=0.0),
      lambda r: r["unload"].update(close_low_origin_position=[0.1, 0.9]),
      lambda r: r["unload"].update(close_low_avoid_deg=180.0),
      lambda r: r["door"].update(radial_origin_frame_name=""),
    ):
      with self.assertRaises((KeyError, ValueError)):
        self._load(change)

  def test_closing_near_90_uses_the_low_origin(self):
    unload = load_app_config(_CONFIG).unload
    # Every door up to the 90 deg stop closes from the low origin.
    self.assertTrue(unload.closing_uses_low_origin(80.0))
    self.assertTrue(unload.closing_uses_low_origin(90.0))
    self.assertFalse(unload.closing_uses_low_origin(90.5))
    self.assertEqual(unload.closing_avoid_deg(90.0), 52.05)
    self.assertEqual(unload.closing_avoid_deg(91.0), 85.2)
    off = self._load(
      lambda r: [
        r["unload"].pop(k)
        for k in ("close_low_below_deg", "close_low_origin_position")
      ]
    ).unload
    self.assertFalse(off.closing_uses_low_origin(90.0))
    self.assertEqual(off.closing_avoid_deg(90.0), 85.2)

  def test_other_cells_have_no_unload_section(self):
    for path in (
      "configs/rebot/app_config.yaml",
      "configs/omts/app_config.yaml",
      "configs/lab_bb_01/app_config.yaml",
    ):
      self.assertIsNone(load_app_config(path).unload)

  def test_fake_cell_config_is_valid(self):
    self.assertEqual(unload_config().close_release_deg, 6.0)


def _msg(door_yaw: float, stamp: dict | None = None, **extra) -> dict:
  def pose(name, x=0.0, yaw=0.0):
    return {
      "name": name,
      "position": {"x": x},
      "orientation": {"z": math.sin(yaw / 2), "w": math.cos(yaw / 2)},
    }

  msg = {
    "header": {"stamp": stamp or {"sec": "2", "nsec": 546000000}},
    "pose": [
      pose("rebot_ground", 0.0),
      pose("printer", 0.75, math.pi / 2),
      pose("door_link", 0.0, door_yaw),
      pose("crank_handle", 0.0, door_yaw + 1.0999),
      pose("test_cuboid_40x40x40", 0.72),
      pose("visual"),
      pose("visual"),
    ],
  }
  msg.update(extra)
  return msg


class GazeboStateTest(absltest.TestCase):
  def test_state_from_a_pose_message(self):
    state = sync_door.state_from_poses(_msg(math.radians(-30.0)))
    self.assertAlmostEqual(state.stamp_s, 2.546)
    self.assertAlmostEqual(state.door_deg, 30.0, places=6)
    self.assertAlmostEqual(state.crank_q, 1.0999, places=6)
    self.assertNotIn("visual", state.models)  # not unique
    reading = unload_printer.reading_from_state(
      state, ["test_cuboid_40x40x40", "test_benchy"]
    )
    self.assertAlmostEqual(reading.printer[0][0], 0.75)
    self.assertEqual(set(reading.parts), {"test_cuboid_40x40x40"})

  def test_untrustworthy_messages_are_none(self):
    self.assertIsNone(sync_door.state_from_poses(_msg(0.0, header={})))
    nan = _msg(0.0)
    nan["pose"][4]["position"]["x"] = "nan"
    self.assertIsNone(sync_door.state_from_poses(nan))
    no_door = _msg(0.0)
    del no_door["pose"][2]
    self.assertIsNone(sync_door.state_from_poses(no_door))


class _Operation:
  def __init__(self, name: str, states: list[int]):
    self.name = name
    self._states = states
    self.metadata = mock.MagicMock()

  @property
  def done(self) -> bool:
    return self._states[0] in (_STATE.SUCCEEDED, _STATE.FAILED, _STATE.CANCELED)

  def state(self) -> int:
    return self._states[0]


class _Executive:
  """Runs to the given final state; records cancels."""

  def __init__(self, final: int, raise_in_block: BaseException | None = None):
    self.final = final
    self.raise_in_block = raise_in_block
    self.cancels = 0
    self._op: _Operation | None = None
    self.started = 0

  @property
  def has_operation(self) -> bool:
    return self._op is not None

  @property
  def operation(self) -> _Operation:
    self._op.metadata.operation_state = self._op.state()
    return self._op

  def run_async(self, tree, **kwargs) -> None:
    self.started += 1
    self.kwargs = kwargs
    self._op = _Operation(f"op{self.started}", [_STATE.RUNNING])

  def block_until_completed(self) -> None:
    if self.raise_in_block is not None:
      raise self.raise_in_block
    self._op._states[0] = self.final
    if self.final == _STATE.FAILED:
      raise execution.ExecutionFailedError("Execution failed")

  def cancel_async(self) -> None:
    self.cancels += 1
    self._op._states[0] = _STATE.CANCELED


class RunOperationTest(absltest.TestCase):
  def _run(self, executive, **kwargs):
    solution = mock.MagicMock()
    solution.executive = executive
    tree = mock.MagicMock()
    tree.name = "t"
    execution_utils.run_operation(solution, tree, **kwargs)

  def test_succeeded_returns_and_passes_the_world_state(self):
    executive = _Executive(_STATE.SUCCEEDED)
    self._run(executive, start_from_world_state="init_world")
    self.assertEqual(executive.kwargs, {"start_from_world_state": "init_world"})
    self.assertEqual(executive.cancels, 0)

  def test_every_other_end_state_raises(self):
    for final in (_STATE.FAILED, _STATE.CANCELED, _STATE.SUSPENDED):
      with self.subTest(_STATE.State.Name(final)):
        executive = _Executive(final)
        with self.assertRaises(execution_utils.OperationError) as ctx:
          self._run(executive)
        self.assertEqual(ctx.exception.state, _STATE.State.Name(final))
        # A suspended operation is cancelled, never left to be resumed.
        self.assertEqual(executive.cancels, final == _STATE.SUSPENDED)

  def test_interrupt_cancels_and_reraises(self):
    executive = _Executive(_STATE.SUCCEEDED, KeyboardInterrupt())
    with self.assertRaises(KeyboardInterrupt):
      self._run(executive)
    self.assertEqual(executive.cancels, 1)

  def test_lost_connection_cancels(self):
    executive = _Executive(_STATE.SUCCEEDED, RuntimeError("UNAVAILABLE"))
    with self.assertRaises(execution_utils.OperationError):
      self._run(executive)
    self.assertEqual(executive.cancels, 1)

  def test_refuses_while_another_operation_runs(self):
    executive = _Executive(_STATE.SUCCEEDED)
    executive._op = _Operation("other", [_STATE.RUNNING])
    with self.assertRaisesRegex(execution_utils.OperationError, "another"):
      self._run(executive)
    self.assertEqual(executive.started, 0)

  def test_skill_reports_skip_the_executive_wrappers(self):
    text = (
      "StatusCode: ai.intrinsic.executive:13001\n"
      "Context\n***** Context 0 *****\n"
      "StatusCode: ai.intrinsic.executive:31100\n"
      "Timestamp:  Fri Dec 18 01:43:32 2026\n"
      "User Report:\n  All children failed\n\n"
      "StatusCode: ai.omts.locate_known_part:2004\n"
      "Timestamp:  Fri Dec 18 01:43:29 2026\n"
      "User Report:\n  nothing on the support plane\n  (100% seen)\n\n"
      "StatusCode: ai.omts.locate_known_part:2004\n"
      "User Report:\n  nothing on the support plane\n  (100% seen)\n"
    )
    self.assertEqual(
      execution_utils.skill_reports(text),
      [
        "ai.omts.locate_known_part:2004: nothing on the support plane (100% seen)"
      ],
    )
    self.assertEqual(execution_utils.skill_reports("Execution failed"), [])

  def test_fail_messages_come_from_the_failed_fail_nodes(self):
    tree = bt.BehaviorTree(
      name="t",
      root=bt.Sequence(
        name="outer",
        children=[
          bt.Fail(failure_message="No door swing could be planned", name="a"),
          bt.Fail(failure_message="never reached", name="b"),
        ],
      ),
    ).proto
    failed = tree.root.sequence.children[0]
    failed.state = (
      failed.DESCRIPTOR.fields_by_name["state"]
      .enum_type.values_by_name["FAILED"]
      .number
    )
    self.assertEqual(
      execution_utils.fail_messages(tree), ["No door swing could be planned"]
    )

  def test_deferred_signals_let_an_uninterruptible_operation_end(self):
    executive = _Executive(_STATE.SUCCEEDED)
    block = executive.block_until_completed

    def block_with_ctrl_c():
      os.kill(os.getpid(), signal.SIGINT)
      os.kill(os.getpid(), signal.SIGTERM)
      block()

    executive.block_until_completed = block_with_ctrl_c
    with execution_utils.deferred_interrupts("noted") as noted:
      self.assertFalse(noted())
      self._run(executive, interruptible=False)
      self.assertTrue(noted())
    self.assertEqual(executive.cancels, 0)
    # Interruptible operations inside still cancel, and give the handler back.
    executive = _Executive(_STATE.SUCCEEDED)
    executive.block_until_completed = block_with_ctrl_c
    with execution_utils.deferred_interrupts("noted") as noted:
      with self.assertRaises(KeyboardInterrupt):
        self._run(executive)
      self.assertFalse(noted())
      os.kill(os.getpid(), signal.SIGINT)
      self.assertTrue(noted())

  def test_signal_handlers_are_restored(self):
    before = signal.getsignal(signal.SIGTERM)
    self._run(_Executive(_STATE.SUCCEEDED))
    self.assertIs(signal.getsignal(signal.SIGTERM), before)


class CliTest(absltest.TestCase):
  def test_placeholders_refuse_before_connecting(self):
    raw = yaml.safe_load(pathlib.Path(_CONFIG).read_text(encoding="utf-8"))
    raw["unload"]["placeholders"] = ["unload.outfeed_positions"]
    with tempfile.TemporaryDirectory() as tmp:
      path = pathlib.Path(tmp) / "c.yaml"
      path.write_text(yaml.safe_dump(raw), encoding="utf-8")
      with mock.patch.object(unload_printer.deployments, "connect") as connect:
        code = unload_printer.main(["--config", str(path)])
    self.assertEqual(code, 3)
    connect.assert_not_called()

  def test_bad_spot_is_a_flag_error(self):
    self.assertEqual(
      unload_printer.main(["--config", _CONFIG, "--outfeed_spot", "9"]), 2
    )

  def test_drift_without_effect_is_a_flag_error(self):
    with mock.patch.object(unload_printer.deployments, "connect") as connect:
      for extra in (
        ["--skip_close"],
        ["--stop_after", "place"],
        ["--real_arm"],
      ):
        self.assertEqual(
          unload_printer.main(
            ["--config", _CONFIG, "--test_door_drift_deg", "100", *extra]
          ),
          2,
        )
    connect.assert_not_called()

  def test_refusals(self):
    config = load_app_config(_CONFIG)
    del config
    solution = mock.MagicMock()
    solution.is_simulated = False
    code, why = unload_printer.refusal(solution)
    self.assertEqual(code, 4)
    self.assertIn("--real_arm", why)
    solution.executive.has_operation = False
    self.assertIsNone(unload_printer.refusal(solution, real_arm=True))
    solution.is_simulated = True
    solution.executive.has_operation = True
    solution.executive.operation.done = False
    self.assertEqual(unload_printer.refusal(solution)[0], 4)
    solution.executive.operation.done = True
    del solution.skills.ai.omts.locate_door_handle
    code, why = unload_printer.refusal(solution)
    self.assertEqual(code, 6)
    self.assertIn("ai.omts.locate_door_handle", why)

  def test_a_run_without_placeholders_drives_the_flow(self):
    config = load_app_config(_CONFIG)
    config = dataclasses.replace(
      config, unload=dataclasses.replace(config.unload, placeholders=())
    )
    solution = mock.MagicMock()
    solution.is_simulated = True
    solution.executive.has_operation = False
    with (
      mock.patch.object(unload_printer, "load_app_config", return_value=config),
      mock.patch.object(
        unload_printer.deployments, "connect", return_value=solution
      ),
      mock.patch.object(unload_printer, "ClusterCell"),
      mock.patch.object(unload_printer.flow, "run", return_value=17) as run,
      mock.patch.object(unload_printer.signal, "signal"),
    ):
      code = unload_printer.main(["--stop_after", "pick", "--skip_status"])
    self.assertEqual(code, 17)
    options = run.call_args.args[2]
    self.assertEqual(options.stop_after, unload_printer.flow.Phase.PICK)
    self.assertTrue(options.skip_status)

  def test_the_cluster_cell_builds_from_the_unload_config(self):
    # The other runs patch ClusterCell out; this builds it, so a helper it
    # calls that was renamed or changed its signature fails here.
    solution = mock.MagicMock()
    cell = unload_printer.ClusterCell(solution, load_app_config(_CONFIG))
    self.assertIsInstance(cell._gripper, gripper_lib.PinchGripper)


if __name__ == "__main__":
  absltest.main()
