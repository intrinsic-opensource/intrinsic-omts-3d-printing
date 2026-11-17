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

"""Geometry-processing steps for the import service (research/tools/part_asset)."""

from absl.testing import absltest

from research.tools import part_asset


class PipelineStepTest(absltest.TestCase):
  def test_lengths_are_given_in_millimetres_and_sent_in_metres(self):
    step = part_asset.pipeline_step("alpha_wrap:1.5")
    self.assertAlmostEqual(step.alpha_wrap.alpha, 0.0015)
    step = part_asset.pipeline_step("simplify:0.3")
    self.assertAlmostEqual(
      step.mesh_simplification.max_hausdorff_distance, 3e-4
    )

  def test_convex_hull_and_decomposition_and_remeshing(self):
    self.assertTrue(
      part_asset.pipeline_step("convex_hull").HasField("convex_hull")
    )
    coacd = part_asset.pipeline_step("coacd:0.05:8").coacd
    self.assertAlmostEqual(coacd.threshold, 0.05)
    self.assertEqual(coacd.max_convex_hull, 8)
    remesh = part_asset.pipeline_step("remesh:0.5:3").isotropic_remeshing
    self.assertAlmostEqual(remesh.edge_reduction_factor, 0.5)
    self.assertEqual(remesh.num_iterations, 3)

  def test_unknown_and_malformed_steps_fail(self):
    for spec in ("shrink:2", "alpha_wrap", "alpha_wrap:x", "coacd:0.05"):
      with self.assertRaises(ValueError, msg=spec):
        part_asset.pipeline_step(spec)

  def test_a_mesh_that_is_not_closed_gets_its_mass_from_the_bounding_box(self):
    open_mesh = part_asset.Imported(
      scene_object=None,
      volume_m3=0.0,
      centroid_m=None,
      triangles=1,
      closed=False,
    )
    box = (0.05, 0.04, 0.02)
    mass = part_asset.print_mass(open_mesh, box)
    self.assertAlmostEqual(
      mass,
      part_asset.PLA_DENSITY
      * part_asset.PRINT_FILL
      * part_asset.BOX_FILL
      * 4e-5,
    )
    closed = part_asset.Imported(
      scene_object=None,
      volume_m3=1e-5,
      centroid_m=None,
      triangles=1,
      closed=True,
    )
    self.assertAlmostEqual(
      part_asset.print_mass(closed, box),
      part_asset.PLA_DENSITY * part_asset.PRINT_FILL * 1e-5,
    )


if __name__ == "__main__":
  absltest.main()
