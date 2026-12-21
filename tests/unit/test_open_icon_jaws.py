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

"""open_icon_jaws against a fake ICON client and world."""

import types
from unittest import mock

from absl.testing import absltest
from intrinsic.assets.proto.v1 import resolved_dependency_pb2
from intrinsic.skills.python import skill_interface

from skills.gripper import open_icon_jaws as skill
from skills.gripper import open_icon_jaws_pb2 as pb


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
  """ICON with one part; `sensed` is what its joints report afterwards, or
  `readings`, one per status read, the last one repeated."""

  def __init__(
    self, sensed=None, done=True, part="gripper", num_joints=2, readings=()
  ):
    self.readings = list(readings) or [sensed]
    self.status_reads = 0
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
    sensed = self.readings[min(self.status_reads, len(self.readings) - 1)]
    self.status_reads += 1
    states = [types.SimpleNamespace(position_sensed=v) for v in sensed]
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
  return pb.OpenIconJawsParams(**fields)


class OpenIconJawsTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.enter_context(mock.patch.object(skill.time, "sleep"))

  def _execute(self, client, world, params):
    context = types.SimpleNamespace(object_world=world)
    with mock.patch.object(
      skill.resolved_dependency_utils,
      "connect_to_icon_resolved_dependency",
      return_value=types.SimpleNamespace(client=client),
    ) as connect:
      result = skill.OpenIconJaws().execute(
        types.SimpleNamespace(params=params), context
      )
    connect.assert_called_once_with(params.icon)
    return result

  def test_opens_from_icon_and_syncs_the_world(self):
    client = _Client(sensed=[-0.0349, -0.0351])
    world = _World()

    result = self._execute(client, world, _params(timeout_s=5.0))

    self.assertAlmostEqual(result.sensed_width_m, 0.070)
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
    # The world takes what ICON senses, not the goal.
    self.assertEqual(world.written, [(world.gripper, [-0.0349, -0.0351])])

  def test_goal_per_finger(self):
    self.assertEqual(skill.finger_goal(0.07, 2), [-0.035, -0.035])
    self.assertEqual(skill.finger_goal(0.07, 1), [-0.07])
    self.assertAlmostEqual(skill.sensed_width([-0.03, -0.031]), 0.061)

  def test_one_joint_part_on_two_fingers(self):
    client = _Client(sensed=[-0.035], num_joints=1)
    world = _World()
    self._execute(client, world, _params(width_m=0.035))
    self.assertEqual(world.written, [(world.gripper, [-0.035, -0.035])])

  def test_short_of_the_width_fails_after_syncing(self):
    client = _Client(sensed=[-0.030, -0.030])
    world = _World()
    with self.assertRaisesRegex(skill_interface.SkillError, "60.0 mm apart"):
      self._execute(client, world, _params())
    self.assertLen(world.written, 1)

  def test_unfinished_move_fails_short_of_the_width(self):
    client = _Client(sensed=[-0.030, -0.030], done=False)
    with self.assertRaisesRegex(
      skill_interface.SkillError, "stopped there; ICON's move did not finish"
    ):
      self._execute(client, _World(), _params())

  def test_waits_for_jaws_that_arrive_after_icon_reports_done(self):
    """Step 7e: the move reported done at 40.7 mm, and the jaws reached 70.2
    mm a moment later. The open succeeds once they are there."""
    widths = [0.0407, 0.048, 0.056, 0.063, 0.068, 0.0702]
    client = _Client(readings=[[-w / 2, -w / 2] for w in widths])
    world = _World()
    result = self._execute(client, world, _params())
    self.assertAlmostEqual(result.sensed_width_m, 0.0702)
    self.assertEqual(world.written, [(world.gripper, [-0.0351, -0.0351])])

  def test_jaws_still_moving_at_the_timeout_fail(self):
    # 1 mm more each read, never reaching 70 mm within 1 s of reads.
    widths = [0.030 + 0.001 * i for i in range(20)]
    client = _Client(readings=[[-w / 2, -w / 2] for w in widths])
    with self.assertRaisesRegex(skill_interface.SkillError, "still moving"):
      self._execute(client, _World(), _params(timeout_s=1.0))

  def test_unknown_part(self):
    client = _Client(sensed=[0.0, 0.0], part="other")
    with self.assertRaisesRegex(skill_interface.SkillError, "no part"):
      self._execute(client, _World(), _params())
    self.assertEqual(client.sessions, [])

  def test_bad_parameters(self):
    for params, message in (
      (_params(gripper_part=""), "gripper_part"),
      (pb.OpenIconJawsParams(gripper_part="g", gripper_object="g"), "icon"),
      (_params(width_m=0.0), "width_m"),
      (_params(tolerance_m=0.0), "tolerance_m"),
      (_params(timeout_s=-1.0), "timeout_s"),
    ):
      with self.assertRaisesRegex(skill_interface.SkillError, message):
        self._execute(_Client(sensed=[0.0, 0.0]), _World(), params)

  def test_footprint_reserves_the_gripper(self):
    footprint = skill.OpenIconJaws().get_footprint(
      types.SimpleNamespace(params=_params()), None
    )
    (reservation,) = footprint.object_reservation
    self.assertEqual(reservation.object.object_name, "gripper")

  def test_preview_records_the_goal(self):
    world = _World()
    context = mock.MagicMock()
    context.object_world = world

    result = skill.OpenIconJaws().preview(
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
