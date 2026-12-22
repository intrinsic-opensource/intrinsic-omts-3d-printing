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

"""sync_icon_jaws against a fake ICON client and world."""

import types
from unittest import mock

from absl.testing import absltest
from intrinsic.assets.proto.v1 import resolved_dependency_pb2
from intrinsic.skills.python import skill_interface

from skills.gripper import icon_jaws
from skills.gripper import sync_icon_jaws as skill
from skills.gripper import sync_icon_jaws_pb2 as pb


class _Client:
  """ICON with one part, its fingers at `setpoint` (commanded) and `sensed`."""

  def __init__(self, setpoint, sensed, part="gripper"):
    self.setpoint = setpoint
    self.sensed = sensed
    self._part = part
    self.sessions = []

  def get_config(self):
    config = types.SimpleNamespace(
      name=self._part,
      generic_config=types.SimpleNamespace(
        joint_position_config=types.SimpleNamespace(
          num_joints=len(self.setpoint)
        )
      ),
    )
    return types.SimpleNamespace(part_configs=[config])

  def start_session(self, parts):
    self.sessions.append(list(parts))
    raise AssertionError("sync_icon_jaws must not move the jaws")

  def get_status(self):
    states = [
      types.SimpleNamespace(position_sensed=v, position_commanded_last_cycle=c)
      for v, c in zip(self.sensed, self.setpoint, strict=True)
    ]
    return types.SimpleNamespace(
      part_status={self._part: types.SimpleNamespace(joint_states=states)}
    )


class _World:
  def __init__(self, positions=(-0.0247, -0.0247)):
    self.gripper = types.SimpleNamespace(joint_positions=list(positions))
    self.written = []

  def get_kinematic_object(self, name):
    assert name == "gripper"
    return self.gripper

  def update_joint_positions(self, obj, positions):
    self.written.append((obj, list(positions)))


def _params(**overrides):
  fields = {"gripper_part": "gripper", "gripper_object": "gripper"}
  fields["icon"] = resolved_dependency_pb2.ResolvedDependency(name="icon")
  fields.update(overrides)
  return pb.SyncIconJawsParams(**fields)


class SyncIconJawsTest(absltest.TestCase):
  def _execute(self, client, world, params):
    context = types.SimpleNamespace(object_world=world)
    with mock.patch.object(
      skill.resolved_dependency_utils,
      "connect_to_icon_resolved_dependency",
      return_value=types.SimpleNamespace(client=client),
    ):
      return skill.SyncIconJaws().execute(
        types.SimpleNamespace(params=params), context
      )

  def test_records_icon_setpoint_and_moves_nothing(self):
    # The case that faulted ICON (2026-12-21): the belief at the sensed
    # 49.4 mm, ICON's setpoint at 50, the claw parked short of it.
    client = _Client(setpoint=[-0.025, -0.025], sensed=[-0.0247, -0.0247])
    world = _World(positions=(-0.0247, -0.0247))

    result = self._execute(client, world, _params())

    self.assertEqual(world.written, [(world.gripper, [-0.025, -0.025])])
    self.assertEqual(client.sessions, [])
    self.assertAlmostEqual(result.setpoint_width_m, 0.050)
    self.assertAlmostEqual(result.sensed_width_m, 0.0494)
    self.assertAlmostEqual(result.previous_width_m, 0.0494)

  def test_one_joint_part_on_two_fingers(self):
    client = _Client(setpoint=[-0.05], sensed=[-0.049])
    world = _World()
    self._execute(client, world, _params())
    self.assertEqual(world.written, [(world.gripper, [-0.05, -0.05])])

  def test_unknown_part(self):
    client = _Client(setpoint=[0.0, 0.0], sensed=[0.0, 0.0], part="other")
    world = _World()
    with self.assertRaisesRegex(skill_interface.SkillError, "no part"):
      self._execute(client, world, _params())
    self.assertEqual(world.written, [])

  def test_bad_parameters(self):
    for params, message in (
      (_params(gripper_part=""), "gripper_part"),
      (_params(gripper_object=""), "gripper_object"),
      (pb.SyncIconJawsParams(gripper_part="g", gripper_object="g"), "icon"),
    ):
      with self.assertRaisesRegex(skill_interface.SkillError, message):
        self._execute(
          _Client(setpoint=[0.0, 0.0], sensed=[0.0, 0.0]), _World(), params
        )

  def test_preview_leaves_the_belief(self):
    world = _World(positions=(-0.02, -0.02))
    context = mock.MagicMock()
    context.object_world = world

    result = skill.SyncIconJaws().preview(
      types.SimpleNamespace(params=_params()), context
    )

    self.assertEqual(world.written, [])
    context.record_world_update.assert_not_called()
    self.assertAlmostEqual(result.setpoint_width_m, 0.04)

  def test_footprint_reserves_the_gripper(self):
    footprint = skill.SyncIconJaws().get_footprint(
      types.SimpleNamespace(params=_params()), None
    )
    (reservation,) = footprint.object_reservation
    self.assertEqual(reservation.object.object_name, "gripper")

  def test_record_setpoint_rejects_a_finger_count_mismatch(self):
    world = _World()
    with self.assertRaisesRegex(skill_interface.SkillError, "3 finger joints"):
      icon_jaws.record_setpoint(world, world.gripper, [0.0, 0.0, 0.0], 9)
    self.assertEqual(world.written, [])


if __name__ == "__main__":
  absltest.main()
