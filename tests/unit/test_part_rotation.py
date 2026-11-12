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


"""Unit tests for the part rotation: its config and the parts' placement."""

import pathlib
import tempfile
from unittest import mock

import yaml
from absl.testing import absltest

from src.core.config import load_app_config
from src.utils.part_rotation import part_configs, place_parts

_PARTS = [
  {
    "workpiece_id": "snail",
    "scene_object_id": "ai.intrinsic.snail",
    "pose_estimator_id": "ai.intrinsic.snail_est",
    "bed_pose": [0.56, 0.0, 0.18, -90.0],
    "parked_pose": [-0.85, -0.6, 0.04, -90.0],
  },
  {
    "workpiece_id": "dog",
    "scene_object_id": "ai.intrinsic.dog",
    "pose_estimator_id": "ai.intrinsic.dog_est",
    "bed_pose": [0.56, 0.0, 0.19, -90.0],
    "parked_pose": [-0.85, -0.4, 0.05, -90.0],
  },
]


def _config_with(parts):
  data = yaml.safe_load(
    pathlib.Path("configs/rebot/app_config.yaml").read_text()
  )
  if parts is not None:
    data["parts"] = parts
  tmp = tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False)
  yaml.safe_dump(data, tmp)
  tmp.close()
  return load_app_config(tmp.name)


class PartRotationTest(absltest.TestCase):
  def test_parts_are_optional(self):
    self.assertEqual(_config_with(None).parts, ())
    with self.assertRaises(ValueError):
      part_configs(_config_with(None))

  def test_parts_are_loaded(self):
    config = _config_with(_PARTS)
    self.assertEqual([p.workpiece_id for p in config.parts], ["snail", "dog"])
    self.assertEqual(config.parts[1].bed_pose, (0.56, 0.0, 0.19, -90.0))

  def test_malformed_parts_fail_loudly(self):
    with self.assertRaises(KeyError):
      _config_with([{"workpiece_id": "snail"}])
    with self.assertRaises(ValueError):
      _config_with([dict(_PARTS[0], bed_pose=[0.56, 0.0])])
    with self.assertRaises(ValueError):
      _config_with([_PARTS[0], _PARTS[0]])

  def test_part_configs_give_each_part_its_estimator_and_one_cycle(self):
    config = _config_with(_PARTS)
    configs = part_configs(config)
    self.assertEqual(
      [c.vision.pose_estimator_id for c in configs],
      ["ai.intrinsic.snail_est", "ai.intrinsic.dog_est"],
    )
    self.assertEqual([c.cycle.workpiece_id for c in configs], ["snail", "dog"])
    self.assertEqual([c.cycle.num_cycles for c in configs], [1, 1])
    self.assertTrue(all(c.cycle.place_in_place for c in configs))

  def test_place_parts_puts_the_current_part_on_the_bed(self):
    parts = _config_with(_PARTS).parts
    world = mock.MagicMock()
    world.get_object.side_effect = lambda name: f"obj:{name}"
    place_parts(world, "root", parts, current=1)
    poses = {
      call.kwargs["node_b"]: call.kwargs["a_t_b"].translation
      for call in world.update_transform.call_args_list
    }
    self.assertEqual(list(poses["obj:dog"]), [0.56, 0.0, 0.19])
    self.assertEqual(list(poses["obj:snail"]), [-0.85, -0.6, 0.04])

  def test_place_parts_names_a_missing_part(self):
    world = mock.MagicMock()
    world.get_object.side_effect = RuntimeError("not found")
    with self.assertRaisesRegex(KeyError, "snail"):
      place_parts(world, "root", _config_with(_PARTS).parts, current=0)


if __name__ == "__main__":
  absltest.main()
