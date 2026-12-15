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

"""Tests for the Gazebo door angle to belief joint sync."""

import contextlib
import io
import json
import math
import subprocess
import time
from unittest import mock

import grpc
from absl.testing import absltest

from src.core import door
from tools.printer import sync_door


def _quat_z(yaw: float) -> dict:
  return {"x": 0.0, "y": 0.0, "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)}


def _msg(door_yaw: float, crank_yaw: float) -> dict:
  return {
    "pose": [
      {"name": "door_link", "orientation": _quat_z(door_yaw)},
      {"name": "crank_handle", "orientation": _quat_z(crank_yaw)},
    ]
  }


class SyncDoorTest(absltest.TestCase):
  def test_open_door_angle(self):
    q, _ = sync_door.joints_from_poses(_msg(math.radians(-90), 0.0))
    self.assertAlmostEqual(door.q_to_theta(q), 90.0, places=4)

  def test_closed_door_is_clamped_not_an_error(self):
    # A door resting a hair past the hinge limit must not raise.
    q, _ = sync_door.joints_from_poses(_msg(3e-6, 0.0))
    self.assertAlmostEqual(q, door.Q_UPPER, places=4)

  def test_fully_open_door_past_the_limit_is_still_open(self):
    q, _ = sync_door.joints_from_poses(_msg(-math.pi - 1e-3, 0.0))
    self.assertAlmostEqual(door.q_to_theta(q), 180.0, places=4)

  def test_crank_angle_is_relative_to_the_door(self):
    _, pivot = sync_door.joints_from_poses(
      _msg(math.radians(-30), math.radians(-30) + 1.0)
    )
    self.assertAlmostEqual(pivot, 1.0, places=6)

  def test_missing_links_give_none(self):
    self.assertIsNone(sync_door.joints_from_poses({"pose": []}))

  def test_slightly_past_either_limit_clamps_to_the_limit(self):
    # theta is minus the door's yaw; the wrap is at -90 and 270 deg.
    cases = ((-1.0, 0.0), (-5.0, 0.0), (181.0, 180.0), (185.0, 180.0))
    for theta, want in cases:
      with self.subTest(theta=theta):
        q, _ = sync_door.joints_from_poses(_msg(math.radians(-theta), 0.0))
        self.assertAlmostEqual(door.q_to_theta(q), want, places=3)

  def test_non_finite_angles_give_none(self):
    self.assertIsNone(sync_door.joints_from_poses(_msg(math.nan, 0.0)))
    self.assertIsNone(sync_door.joints_from_poses(_msg(0.0, math.nan)))


class GazeboDoorTest(absltest.TestCase):
  def test_reads_one_pose_message(self):
    out = "garbage\n" + json.dumps(_msg(math.radians(-40), 0.0)) + "\n"
    with mock.patch.object(
      sync_door.subprocess,
      "run",
      return_value=subprocess.CompletedProcess([], 0, stdout=out),
    ) as run:
      self.assertAlmostEqual(sync_door.gazebo_door_deg(), 40.0, places=4)
    self.assertIn("-n", run.call_args.args[0])

  def test_no_gz_or_no_message_gives_none(self):
    for effect in (
      FileNotFoundError("gz"),
      subprocess.TimeoutExpired("gz", 5),
      subprocess.CompletedProcess([], 0, stdout=""),
    ):
      with self.subTest(effect=effect):
        kw = (
          {"return_value": effect}
          if isinstance(effect, subprocess.CompletedProcess)
          else {"side_effect": effect}
        )
        with mock.patch.object(sync_door.subprocess, "run", **kw):
          self.assertIsNone(sync_door.gazebo_door_deg())


class _FakePrinter:
  def __init__(self, names: list[str], positions: list[float]) -> None:
    self.joint_entity_names = list(names)
    self.joint_positions = list(positions)


class _FakeWorld:
  """The belief printer, as the world service returns it (a fresh copy)."""

  def __init__(
    self,
    positions: list[float],
    names: tuple[str, ...] = ("door_hinge", "crank_pivot"),
  ) -> None:
    self.names = list(names)
    self.positions = list(positions)
    self.writes = 0

  def get_kinematic_object(self, name: str) -> _FakePrinter:
    assert name == "printer"
    return _FakePrinter(self.names, self.positions)

  def update_joint_positions(self, printer, positions) -> None:
    del printer
    self.positions = list(positions)
    self.writes += 1


class DoorSyncTest(absltest.TestCase):
  def test_writes_only_when_gazebo_differs_from_the_belief(self):
    world = _FakeWorld([door.Q_UPPER, 0.0])
    sync = sync_door.DoorSync(world, min_change_deg=0.2)
    self.assertFalse(sync.step((door.Q_UPPER, 0.0)))
    self.assertTrue(sync.step((door.theta_to_q(30.0), 0.5)))
    self.assertAlmostEqual(door.q_to_theta(world.positions[0]), 30.0)
    self.assertAlmostEqual(world.positions[1], 0.5)
    self.assertFalse(sync.step((door.theta_to_q(30.1), 0.5)))
    self.assertEqual(world.writes, 1)

  def test_a_belief_write_by_someone_else_is_put_back_to_gazebo(self):
    world = _FakeWorld([door.Q_UPPER, 0.0])
    sync = sync_door.DoorSync(world, min_change_deg=0.2)
    gazebo = (door.Q_UPPER, 0.0)
    sync.step(gazebo)
    # The tree's update_world sets the angle it planned for; the door slipped
    # and Gazebo still shows it closed.
    world.positions[0] = door.theta_to_q(135.0)
    self.assertTrue(sync.step(gazebo))
    self.assertAlmostEqual(world.positions[0], door.Q_UPPER)

  def test_without_a_crank_joint_only_the_door_is_compared(self):
    world = _FakeWorld([door.Q_UPPER], names=("door_hinge",))
    sync = sync_door.DoorSync(world, min_change_deg=0.2)
    self.assertFalse(sync.step((door.Q_UPPER, 1.0)))


class _FlakyWorld(_FakeWorld):
  """Its first belief write fails, as when it races the tree's world lock."""

  failed = False

  def update_joint_positions(self, printer, positions) -> None:
    if not self.failed:
      self.failed = True
      raise grpc.RpcError("world locked")
    super().update_joint_positions(printer, positions)


class SyncMainTest(absltest.TestCase):
  def _main(
    self, simulated: bool, echo: list[str], *argv: str, world=None
  ) -> tuple[int, str]:
    solution = mock.MagicMock()
    solution.is_simulated = simulated
    solution.world = world or _FakeWorld([door.Q_UPPER, 0.0])
    out = io.StringIO()
    with (
      mock.patch.object(
        sync_door.deployments, "connect", return_value=solution
      ),
      mock.patch.object(sync_door, "GZ_ECHO", echo),
    ):
      with contextlib.redirect_stdout(out):
        return sync_door.main(list(argv)), out.getvalue()

  def test_refuses_a_real_cell(self):
    self.assertEqual(self._main(False, ["true"])[0], 1)

  def test_duration_holds_when_gazebo_sends_nothing(self):
    procs = []
    popen = subprocess.Popen

    def record(*args, **kwargs):
      procs.append(popen(*args, **kwargs))
      return procs[-1]

    start = time.monotonic()
    with mock.patch.object(sync_door.subprocess, "Popen", side_effect=record):
      code, _ = self._main(True, ["sleep", "30"], "--duration=0.5")
    self.assertEqual(code, 0)
    self.assertLess(time.monotonic() - start, 5.0)
    # The gz CLI is stopped, not left running.
    self.addCleanup(procs[0].kill)
    self.assertEqual(procs[0].wait(timeout=5), -15)

  def test_a_failed_belief_write_is_retried_and_gz_eof_is_an_error(self):
    line = json.dumps(_msg(math.radians(-30), 0.0))
    world = _FlakyWorld([door.Q_UPPER, 0.0])
    # printf prints each message on its own line, then gz "stops".
    code, out = self._main(
      True, ["printf", "%s\n", line, line], "--rate_hz=1000", world=world
    )
    self.assertIn("Belief write failed", out)
    self.assertEqual(world.writes, 1)
    self.assertAlmostEqual(door.q_to_theta(world.positions[0]), 30.0)
    self.assertIn("gz topic stopped", out)
    self.assertEqual(code, 1)


if __name__ == "__main__":
  absltest.main()
