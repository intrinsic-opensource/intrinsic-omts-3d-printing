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

"""check_icon_jaws against a fake ICON client and world."""

import types
from unittest import mock

from absl.testing import absltest
from intrinsic.assets.proto.v1 import resolved_dependency_pb2
from intrinsic.skills.python import skill_interface

from skills.gripper import check_icon_jaws as skill
from skills.gripper import check_icon_jaws_pb2 as pb


class _Client:
  """ICON with a `gripper` part whose width is `widths`, one per status read
  after the first (which only checks the part), the last one repeated."""

  def __init__(self, widths):
    self.widths = list(widths)
    self.reads = 0

  def get_status(self):
    width = self.widths[min(max(self.reads - 1, 0), len(self.widths) - 1)]
    self.reads += 1
    states = [
      types.SimpleNamespace(
        position_sensed=-width / 2, position_commanded_last_cycle=-0.018
      )
    ] * 2
    return types.SimpleNamespace(
      part_status={"gripper": types.SimpleNamespace(joint_states=states)}
    )


class _World:
  def __init__(self):
    self.gripper = types.SimpleNamespace(joint_positions=[-0.018, -0.018])
    self.written = []

  def get_kinematic_object(self, name):
    assert name == "gripper"
    return self.gripper

  def update_joint_positions(self, obj, positions):
    self.written.append((obj, list(positions)))


def _params(**overrides):
  fields = {
    "icon": resolved_dependency_pb2.ResolvedDependency(name="icon"),
    "gripper_part": "gripper",
    "min_width_m": 0.0375,
    "max_width_m": 0.042,
  }
  fields.update(overrides)
  return pb.CheckIconJawsParams(**fields)


class CheckIconJawsTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.sleep = self.enter_context(mock.patch.object(skill.time, "sleep"))

  def _execute(self, client, world, params):
    with mock.patch.object(
      skill.resolved_dependency_utils,
      "connect_to_icon_resolved_dependency",
      return_value=types.SimpleNamespace(client=client),
    ):
      return skill.CheckIconJaws().execute(
        types.SimpleNamespace(params=params),
        types.SimpleNamespace(object_world=world),
      )

  def _code(self, client, params=None) -> int:
    try:
      self._execute(client, _World(), params or _params())
    except skill_interface.SkillError as exc:
      return exc.status_code[1]
    raise AssertionError("expected a SkillError")

  def test_holds_the_cube_once_the_jaws_stop(self):
    # Step 7e: closing to 36 mm on the 40 mm cube, the jaws stopped at 39.4.
    client = _Client([0.070, 0.060, 0.050, 0.042, 0.0395] + [0.0394] * 6)
    world = _World()
    result = self._execute(client, world, _params())
    self.assertAlmostEqual(result.sensed_width_m, 0.0394)
    # ICON keeps the belief fingers in step; the check writes nothing.
    self.assertEmpty(world.written)
    # It waited for them to stop rather than reading at once.
    self.assertGreater(self.sleep.call_count, 5)

  def test_nothing_between_the_jaws(self):
    client = _Client([0.070, 0.050, 0.036])
    with self.assertRaisesRegex(skill_interface.SkillError, "nothing between"):
      self._execute(client, _World(), _params())
    self.assertEqual(self._code(_Client([0.036])), skill.NOT_HELD)

  def test_something_wider_or_a_jam(self):
    client = _Client([0.070, 0.050])
    with self.assertRaisesRegex(skill_interface.SkillError, "jammed"):
      self._execute(client, _World(), _params())

  def test_still_moving_at_the_timeout(self):
    client = _Client([0.070 - 0.001 * i for i in range(40)])
    with self.assertRaisesRegex(skill_interface.SkillError, "still moving"):
      self._execute(client, _World(), _params(timeout_s=1.0))

  def test_writes_nothing_even_when_they_hold_nothing(self):
    world = _World()
    with self.assertRaises(skill_interface.SkillError):
      self._execute(_Client([0.036]), world, _params())
    self.assertEmpty(world.written)
    footprint = skill.CheckIconJaws().get_footprint(
      types.SimpleNamespace(params=_params()), None
    )
    self.assertEmpty(footprint.object_reservation)

  def test_bad_parameters(self):
    for overrides in (
      {"min_width_m": 0.0},
      {"min_width_m": 0.05, "max_width_m": 0.04},
      {"max_width_m": float("nan")},
      {"timeout_s": 0.0},
      {"gripper_part": ""},
    ):
      with self.subTest(**{k: str(v) for k, v in overrides.items()}):
        self.assertEqual(
          self._code(_Client([0.04]), _params(**overrides)),
          skill.INVALID_INPUT,
        )
    params = _params()
    params.ClearField("icon")
    self.assertEqual(self._code(_Client([0.04]), params), skill.INVALID_INPUT)

  def test_unknown_part(self):
    self.assertEqual(
      self._code(_Client([0.04]), _params(gripper_part="other")),
      skill.INVALID_INPUT,
    )

  def test_verdict(self):
    self.assertIsNone(skill.verdict(0.040, 0.0375, 0.042))
    self.assertIn("nothing", skill.verdict(0.036, 0.0375, 0.042))
    self.assertIn("jammed", skill.verdict(0.050, 0.0375, 0.042))


if __name__ == "__main__":
  absltest.main()
