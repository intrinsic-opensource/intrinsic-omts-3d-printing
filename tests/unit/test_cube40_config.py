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

"""Checks of the cube cell: configs/rebot/app_config_cube40.yaml.

It is a copy of app_config.yaml with a few keys changed (YAML has no includes,
and load_app_config no override), so the copy must not drift: every difference
is on an explicit allow-list. Every name the config and cube40.updates.pbtxt
use must exist in the world that //:rebot_solution --//models/printer:layout=
cube40 builds.
"""

import pathlib
import re

import yaml
from absl.testing import absltest

from src.core.config import load_app_config
from tests.unit import root_build

_CONFIGS = pathlib.Path("configs/rebot")
_BASE = _CONFIGS / "app_config.yaml"
_CUBE = _CONFIGS / "app_config_cube40.yaml"
_CUBE_UPDATES = _CONFIGS / "cube40.updates.pbtxt"
_CUBE_ASSET = "ai.intrinsic.test_cuboid_40x40x40"

# The keys (dotted paths) where the cube config differs from app_config.yaml,
# and why. A key is allowed to differ, not required to: but each must differ
# today, so an entry that no longer does is removed (test below).
_ALLOWED_DIFFERENCES = {
  "vision.pose_estimator_id": "registered for the cube, not the printed part",
  "vision.scene_object_id": "the cube's asset",
  "vision.min_safe_z": "the cube is on the ground, the part on the bed",
  "cycle.workpiece_id": "the cube's world object",
  "cycle.workpiece_support_objects": "the ground only: no printer bed",
}
# Top-level sections only in app_config.yaml: the printer stands out of reach
# in the cube cell and its door is not opened.
_BASE_ONLY_SECTIONS = {"door"}


def _flatten(node, prefix=""):
  """Leaves of a YAML tree by dotted path (lists are leaves)."""
  if isinstance(node, dict):
    flat = {}
    for key, value in node.items():
      flat.update(_flatten(value, f"{prefix}{key}."))
    return flat
  return {prefix[:-1]: node}


def _load(path):
  return _flatten(yaml.safe_load(path.read_text(encoding="utf-8")))


def _differences():
  base, cube = _load(_BASE), _load(_CUBE)
  return {
    key
    for key in base.keys() | cube.keys()
    if key.split(".")[0] not in _BASE_ONLY_SECTIONS
    and base.get(key, "<missing>") != cube.get(key, "<missing>")
  }, cube


def _sections(path):
  return set(yaml.safe_load(path.read_text(encoding="utf-8")))


class Cube40ConfigDriftTest(absltest.TestCase):
  def test_differs_from_app_config_only_on_the_allow_list(self):
    differences, _ = _differences()
    unexpected = sorted(differences - set(_ALLOWED_DIFFERENCES))
    self.assertEmpty(
      unexpected,
      f"{_CUBE} differs from {_BASE} at {unexpected}, which are not on the"
      " allow-list of this test. If the difference is wanted, add the key to"
      " _ALLOWED_DIFFERENCES with the reason; if app_config.yaml changed,"
      f" make the same change in {_CUBE}.",
    )

  def test_every_allowed_difference_still_differs(self):
    differences, _ = _differences()
    stale = sorted(set(_ALLOWED_DIFFERENCES) - differences)
    self.assertEmpty(
      stale,
      f"{stale} are on the allow-list but {_CUBE} no longer differs from"
      f" {_BASE} there: remove them from _ALLOWED_DIFFERENCES.",
    )

  def test_only_the_door_section_is_missing(self):
    self.assertEqual(_sections(_BASE) - _sections(_CUBE), _BASE_ONLY_SECTIONS)
    self.assertEmpty(_sections(_CUBE) - _sections(_BASE))

  def test_loads(self):
    config = load_app_config(_CUBE)
    self.assertIsNone(config.machine)
    self.assertIsNotNone(config.outfeed)


class Cube40NamesTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.config = load_app_config(_CUBE)
    self.objects = root_build.instance_names() | {"root"}
    self.frames = self._frames()

  def _frames(self):
    """Frames created on the world, by scene.updates.pbtxt."""
    text = (_CONFIGS / "scene.updates.pbtxt").read_text(encoding="utf-8")
    return set(re.findall(r'new_frame_name:\s*"(\w+)"', text))

  def test_the_cube_asset_is_on_the_scene_object_and_its_estimator(self):
    vision = self.config.vision
    self.assertEqual(vision.scene_object_id, _CUBE_ASSET)
    self.assertStartsWith(vision.pose_estimator_id, _CUBE_ASSET + "_")
    # The scene object is the world object the instance of that asset has.
    instances = [
      i for i in root_build.instances() if i.get("asset") == _CUBE_ASSET
    ]
    self.assertLen(instances, 1)
    self.assertEqual(
      self.config.cycle.workpiece_id, instances[0]["instance_name"]
    )
    # The estimator id is the one configure_cell and targets.yaml give it.
    targets = yaml.safe_load(
      (_CONFIGS / "targets.yaml").read_text(encoding="utf-8")
    )["targets"]
    self.assertEqual(
      targets[self.config.cycle.workpiece_id]["pose_estimator_id"],
      vision.pose_estimator_id,
    )

  def test_the_solution_adds_the_cube_for_the_layout(self):
    # Without --//:test_parts, which has it already.
    solution = root_build.read()
    self.assertIn(
      '":cube40_without_test_parts": ["//models/test_cuboids:'
      'test_cuboid_40x40x40"]',
      solution,
    )
    self.assertIn(
      '":cube40_without_test_parts": [":test_cuboid_40x40x40"]', solution
    )
    self.assertEqual(
      root_build.parts_by_package()["test_cuboid_40x40x40"],
      "//models/test_cuboids",
    )

  def test_support_objects_exist(self):
    for name in self.config.cycle.workpiece_support_objects:
      self.assertIn(name.split("/")[0], self.objects, name)

  def test_frames_exist(self):
    frames = self.config.frames
    names = {
      frames.view_frame,
      frames.pregrasp_frame,
      frames.grasp_frame,
      frames.machine_approach_frame,
      frames.preplace_vise_frame,
      frames.place_vise_frame,
      frames.transit_frame,
      self.config.outfeed.transit_frame,
    }
    for spot in self.config.outfeed.spots:
      names |= {spot.place_frame, spot.preplace_frame, spot.approach_frame}
    # pre_grasp and grasp are made by the grasp planner at run time.
    names -= {frames.pregrasp_frame, frames.grasp_frame}
    self.assertIn(frames.parent_object, self.objects)
    self.assertEmpty(names - self.frames, "frames missing from scene.updates")

  def test_cube40_updates_use_existing_names(self):
    text = _CUBE_UPDATES.read_text(encoding="utf-8")
    text = "\n".join(
      line for line in text.splitlines() if not line.startswith("#")
    )
    for name in set(re.findall(r'object_name:\s*"([^"]+)"', text)):
      self.assertIn(name, self.objects, name)
    for name in set(re.findall(r'frame_name:\s*"([^"]+)"', text)):
      self.assertIn(name, self.frames, name)
    # The updates move the cube the config picks.
    self.assertIn(f'"{self.config.cycle.workpiece_id}"', text)
    self.assertIn(f'"{self.config.frames.view_frame}"', text)
    self.assertIn("rebot_ground", text)


if __name__ == "__main__":
  absltest.main()
