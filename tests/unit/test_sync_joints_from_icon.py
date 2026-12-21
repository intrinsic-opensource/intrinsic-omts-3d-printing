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

"""sync_joints_from_icon against a fake ICON client and world."""

import types
from unittest import mock

from absl.testing import absltest
from intrinsic.assets.proto.v1 import resolved_dependency_pb2
from intrinsic.skills.python import skill_interface

from skills.world import sync_joints_from_icon as skill
from skills.world import sync_joints_from_icon_pb2 as pb

_ARM_SENSED = [0.1, -0.5, 0.4, 0.0, 0.2, -0.1]


def _states(values):
  return types.SimpleNamespace(
    joint_states=[types.SimpleNamespace(position_sensed=v) for v in values]
  )


class _Client:
  def __init__(self, parts):
    self.parts = parts

  def get_status(self):
    return types.SimpleNamespace(
      part_status={k: _states(v) for k, v in self.parts.items()}
    )


class _World:
  def __init__(self):
    self.objects = {
      "rebot": types.SimpleNamespace(joint_positions=[0.0] * 6),
      "gripper": types.SimpleNamespace(joint_positions=[-0.035, -0.035]),
    }
    self.written = []

  def get_kinematic_object(self, name):
    return self.objects[name]

  def update_joint_positions(self, obj, positions):
    self.written.append((obj, list(positions)))


def _params(*parts):
  parts = parts or (("arm", "rebot"), ("gripper", "gripper"))
  return pb.SyncJointsFromIconParams(
    icon=resolved_dependency_pb2.ResolvedDependency(name="icon"),
    parts=[pb.PartToObject(icon_part=p, world_object=o) for p, o in parts],
  )


def _client():
  return _Client({"arm": _ARM_SENSED, "gripper": [-0.0197, -0.0197]})


class SyncJointsFromIconTest(absltest.TestCase):
  def _execute(self, client, world, params):
    with mock.patch.object(
      skill.resolved_dependency_utils,
      "connect_to_icon_resolved_dependency",
      return_value=types.SimpleNamespace(client=client),
    ):
      return skill.SyncJointsFromIcon().execute(
        types.SimpleNamespace(params=params),
        types.SimpleNamespace(object_world=world),
      )

  def _code(self, client, params, world=None) -> int:
    try:
      self._execute(client, world or _World(), params)
    except skill_interface.SkillError as exc:
      return exc.status_code[1]
    raise AssertionError("expected a SkillError")

  def test_writes_each_part_to_its_object(self):
    world = _World()
    result = self._execute(_client(), world, _params())
    arm, gripper = world.written
    self.assertIs(arm[0], world.objects["rebot"])
    self.assertSequenceAlmostEqual(arm[1], _ARM_SENSED)
    self.assertIs(gripper[0], world.objects["gripper"])
    self.assertSequenceAlmostEqual(gripper[1], [-0.0197, -0.0197])
    self.assertEqual(
      [(p.icon_part, p.world_object) for p in result.parts],
      [("arm", "rebot"), ("gripper", "gripper")],
    )
    self.assertAlmostEqual(result.parts[0].max_change, 0.5)
    self.assertAlmostEqual(result.parts[1].max_change, 0.0153)

  def test_one_joint_gripper_part_on_two_fingers(self):
    world = _World()
    client = _Client({"gripper": [-0.02]})
    self._execute(client, world, _params(("gripper", "gripper")))
    self.assertEqual(world.written[0][1], [-0.02, -0.02])

  def test_nothing_written_when_a_part_does_not_match(self):
    world = _World()
    client = _Client({"arm": _ARM_SENSED[:5], "gripper": [-0.02]})
    params = _params(("gripper", "gripper"), ("arm", "rebot"))
    self.assertEqual(self._code(client, params, world), skill.MISMATCH)
    self.assertEmpty(world.written)

  def test_unknown_part(self):
    world = _World()
    params = _params(("arm", "rebot"), ("wrist", "gripper"))
    self.assertEqual(self._code(_client(), params, world), skill.MISMATCH)
    self.assertEmpty(world.written)

  def test_bad_parameters(self):
    for params in (
      _params(("", "rebot")),
      _params(("arm", "")),
      _params(("arm", "rebot"), ("gripper", "rebot")),
      pb.SyncJointsFromIconParams(
        icon=resolved_dependency_pb2.ResolvedDependency(name="icon")
      ),
      pb.SyncJointsFromIconParams(parts=_params().parts),
    ):
      with self.subTest(params=str(params)):
        self.assertEqual(self._code(_client(), params), skill.INVALID_INPUT)

  def test_preview_changes_nothing(self):
    world = _World()
    result = skill.SyncJointsFromIcon().preview(
      types.SimpleNamespace(params=_params()),
      types.SimpleNamespace(object_world=world),
    )
    self.assertEmpty(result.parts)
    self.assertEmpty(world.written)

  def test_footprint_writes_each_object(self):
    footprint = skill.SyncJointsFromIcon().get_footprint(
      types.SimpleNamespace(params=_params()), None
    )
    self.assertEqual(
      [r.object.object_name for r in footprint.object_reservation],
      ["rebot", "gripper"],
    )


if __name__ == "__main__":
  absltest.main()
