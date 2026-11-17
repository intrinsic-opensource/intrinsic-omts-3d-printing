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

"""The standalone Gazebo viewer of the import service's meshes."""

import xml.etree.ElementTree as ET
from pathlib import Path

from absl.testing import absltest

from research.tools import mesh_viewer

_FILES = {
  "raw": Path("/m/raw.glb"),
  "alpha_wrap": Path("/m/alpha_wrap.glb"),
  "convex_hull": Path("/m/convex_hull.glb"),
}


class MeshViewerTest(absltest.TestCase):
  def test_the_world_lays_the_meshes_out_in_a_row_with_the_hull_around_the_wrap(
    self,
  ):
    root = ET.fromstring(mesh_viewer.world_sdf(_FILES, 0.025))
    models = {m.get("name"): m for m in root.iter("model")}
    self.assertEqual(
      list(models),
      [
        "ground",
        "raw",
        "alpha_wrap",
        "convex_hull",
        "wrap_in_hull_wrap",
        "wrap_in_hull_hull",
      ],
    )
    uris = {
      n: m.find(".//uri").text
      for n, m in models.items()
      if m.find(".//uri") is not None
    }
    self.assertEqual(uris["raw"], "file:///m/raw.glb")
    self.assertEqual(uris["alpha_wrap"], "file:///m/alpha_wrap.glb")
    self.assertEqual(uris["convex_hull"], "file:///m/convex_hull.glb")
    self.assertEqual(uris["wrap_in_hull_wrap"], uris["alpha_wrap"])
    self.assertEqual(uris["wrap_in_hull_hull"], uris["convex_hull"])

  def test_models_are_static_and_rest_on_the_ground(self):
    root = ET.fromstring(mesh_viewer.world_sdf(_FILES, 0.025))
    for model in root.iter("model"):
      self.assertEqual(model.find("static").text, "true")
    pose = root.find(".//model[@name='raw']/pose").text.split()
    self.assertAlmostEqual(float(pose[2]), 0.025 / 2 + 0.002)

  def test_the_hull_overlay_is_transparent_and_the_wrap_inside_it_is_not(self):
    root = ET.fromstring(mesh_viewer.world_sdf(_FILES, 0.025))

    def transparency(name):
      return float(root.find(f".//model[@name='{name}']//transparency").text)

    self.assertAlmostEqual(transparency("wrap_in_hull_hull"), 0.65)
    self.assertAlmostEqual(transparency("wrap_in_hull_wrap"), 0.0)

  def test_the_overlay_is_at_the_same_place_as_the_wrap_it_encloses(self):
    root = ET.fromstring(mesh_viewer.world_sdf(_FILES, 0.025))
    wrap = root.find(".//model[@name='wrap_in_hull_wrap']/pose").text
    hull = root.find(".//model[@name='wrap_in_hull_hull']/pose").text
    self.assertEqual(wrap, hull)

  def test_the_camera_looks_along_y_and_down_at_the_row(self):
    request = mesh_viewer.camera_request()
    values = [
      float(x.strip("},"))
      for x in request.replace(":", " ").split()
      if x.strip("},").replace(".", "").replace("-", "").isdigit()
    ]
    qx, qy, qz, qw = values[3:7]
    forward = (
      1 - 2 * (qy * qy + qz * qz),
      2 * (qx * qy + qz * qw),
      2 * (qx * qz - qy * qw),
    )
    self.assertGreater(forward[1], 0.8)  # toward +y, where the row is
    self.assertLess(forward[2], -0.3)  # down
    self.assertLess(abs(forward[0]), 0.05)  # not off to the side


if __name__ == "__main__":
  absltest.main()
