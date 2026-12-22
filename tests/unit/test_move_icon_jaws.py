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

"""move_icon_jaws against a fake ICON client and world."""

import types
from unittest import mock

from absl.testing import absltest
from intrinsic.assets.proto.v1 import resolved_dependency_pb2
from intrinsic.skills.python import skill_interface

from skills.gripper import move_icon_jaws as skill
from skills.gripper import move_icon_jaws_pb2 as pb


class _Session:
  def __init__(self, client):
    self._client = client

  def __enter__(self):
    return self

  def __exit__(self, *args):
    return False

  def add_action(self, action):
    self._client.actions.append(action)
    return action

  def start_action_and_wait(self, action, timeout_s=None):
    del action
    self._client.timeouts.append(timeout_s)
    return self._client.done


class _Client:
  """ICON with one part; `sensed` is what its joints report afterwards and
  `setpoint` its last setpoint (the sensed values if not given)."""

  def __init__(
    self, sensed, done=True, part="gripper", num_joints=2, setpoint=None
  ):
    self.sensed = sensed
    self.setpoint = sensed if setpoint is None else setpoint
    self.done = done
    self.actions = []
    self.timeouts = []
    self.sessions = []
    self._part = part
    self._num_joints = num_joints

  def get_config(self):
    config = types.SimpleNamespace(
      name=self._part,
      generic_config=types.SimpleNamespace(
        joint_position_config=types.SimpleNamespace(num_joints=self._num_joints)
      ),
    )
    return types.SimpleNamespace(part_configs=[config])

  def start_session(self, parts):
    self.sessions.append(list(parts))
    return _Session(self)

  def get_status(self):
    states = [
      types.SimpleNamespace(position_sensed=v, position_commanded_last_cycle=c)
      for v, c in zip(self.sensed, self.setpoint, strict=True)
    ]
    return types.SimpleNamespace(
      part_status={self._part: types.SimpleNamespace(joint_states=states)}
    )


class _World:
  def __init__(self, positions=(-0.017, -0.017)):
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
  fields["width_m"] = 0.070
  fields.update(overrides)
  return pb.MoveIconJawsParams(**fields)


class MoveIconJawsTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.enter_context(mock.patch.object(skill.time, "sleep"))

  def _execute(self, client, params, world=None):
    context = types.SimpleNamespace(object_world=world or _World())
    with mock.patch.object(
      skill.resolved_dependency_utils,
      "connect_to_icon_resolved_dependency",
      return_value=types.SimpleNamespace(client=client),
    ) as connect:
      result = skill.MoveIconJaws().execute(
        types.SimpleNamespace(params=params), context
      )
    connect.assert_called_once_with(params.icon)
    return result

  def test_moves_from_icon_point_to_point(self):
    # The claw parked short of the goal: sensed 69.6 mm, ICON's setpoint 70.
    client = _Client(sensed=[-0.0348, -0.0348], setpoint=[-0.035, -0.035])
    world = _World()

    result = self._execute(client, _params(timeout_s=5.0), world)

    self.assertAlmostEqual(result.sensed_width_m, 0.0696)
    self.assertAlmostEqual(result.setpoint_width_m, 0.070)
    self.assertEqual(client.sessions, [["gripper"]])
    (action,) = client.actions
    self.assertEqual(action.proto.action_type_name, skill._ACTION)
    fixed = action.proto.fixed_parameters
    goal = skill.point_to_point_move_pb2.PointToPointMoveFixedParams()
    self.assertTrue(fixed.Unpack(goal))
    self.assertSequenceAlmostEqual(goal.goal_position.joints, [-0.035, -0.035])
    self.assertSequenceAlmostEqual(goal.goal_velocity.joints, [0.0, 0.0])
    self.assertEqual(action.proto.part_name, "gripper")
    self.assertEqual(client.timeouts, [5.0])
    # ICON keeps the belief fingers in step: the skill writes nothing.
    self.assertEqual(world.written, [])

  def test_goal_per_finger(self):
    self.assertEqual(skill.finger_goal(0.07, 2), [-0.035, -0.035])
    self.assertEqual(skill.finger_goal(0.07, 1), [-0.07])
    self.assertAlmostEqual(skill.sensed_width([-0.03, -0.031]), 0.061)

  def test_short_of_the_width_fails(self):
    client = _Client(sensed=[-0.030, -0.030], setpoint=[-0.035, -0.035])
    with self.assertRaisesRegex(skill_interface.SkillError, "60.0 mm apart"):
      self._execute(client, _params())

  def test_a_close_onto_a_part_may_stop_short(self):
    # The 40 mm cube, closed to 36 (2026-12-22): the fingers stop on it at
    # 41.2 mm (ICON's map) and the setpoint sits inside it.
    client = _Client(sensed=[-0.0206, -0.0206], setpoint=[-0.018, -0.018])

    result = self._execute(client, _params(width_m=0.036, may_stop_short=True))

    self.assertAlmostEqual(result.sensed_width_m, 0.0412)
    self.assertAlmostEqual(result.setpoint_width_m, 0.036)

  def test_a_close_to_zero_is_allowed(self):
    client = _Client(sensed=[0.0, 0.0])
    result = self._execute(client, _params(width_m=0.0, may_stop_short=True))
    self.assertAlmostEqual(result.sensed_width_m, 0.0)

  def test_unfinished_move_fails_even_if_it_may_stop_short(self):
    client = _Client(sensed=[-0.035, -0.035], done=False)
    with self.assertRaisesRegex(skill_interface.SkillError, "did not finish"):
      self._execute(client, _params(may_stop_short=True))

  def test_unknown_part(self):
    client = _Client(sensed=[0.0, 0.0], part="other")
    with self.assertRaisesRegex(skill_interface.SkillError, "no part"):
      self._execute(client, _params())
    self.assertEqual(client.sessions, [])

  def test_bad_parameters(self):
    for params, message in (
      (_params(gripper_part=""), "gripper_part"),
      (pb.MoveIconJawsParams(gripper_part="g", gripper_object="g"), "icon"),
      (_params(width_m=-0.001), "width_m"),
      (_params(tolerance_m=0.0), "tolerance_m"),
      (_params(timeout_s=-1.0), "timeout_s"),
    ):
      with self.assertRaisesRegex(skill_interface.SkillError, message):
        self._execute(_Client(sensed=[0.0, 0.0]), params)

  def test_footprint_reserves_the_gripper(self):
    footprint = skill.MoveIconJaws().get_footprint(
      types.SimpleNamespace(params=_params()), None
    )
    (reservation,) = footprint.object_reservation
    self.assertEqual(reservation.object.object_name, "gripper")

  def test_preview_records_the_goal(self):
    world = _World()
    context = mock.MagicMock()
    context.object_world = world

    result = skill.MoveIconJaws().preview(
      types.SimpleNamespace(params=_params()), context
    )

    self.assertAlmostEqual(result.sensed_width_m, 0.070)
    self.assertEqual(world.written, [])
    (update,), _ = context.record_world_update.call_args
    joints = update.update_object_joints
    self.assertEqual(joints.object.by_name.object_name, "gripper")
    self.assertSequenceAlmostEqual(joints.joint_positions, [-0.035, -0.035])


if __name__ == "__main__":
  absltest.main()
