# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests of ai.omts.locate_known_part on ray-cast D415 depth images.

The images come from tests/unit/testdata/depth_scene.py, which shares no code
with the skill: a printer of boxes, the bed, a part, D415 noise. The broader
benchmark (hundreds of poses, harsher noise) is in research notes; these cases
pin down the behaviour the flow relies on.
"""

import math

import numpy as np
from absl.testing import absltest
from intrinsic.math.python import data_types, proto_conversion
from intrinsic.skills.python import skill_interface

from skills.perception import depth_capture, locate_known_part
from skills.perception import known_part_pose as kp
from skills.perception import locate_known_part_pb2 as pb
from tests.unit.testdata import depth_scene as ds

# The printer in root and the visible bed top in root (sim cell, d 0.75).
PRINTER = ds.pose(0.75, -0.0064, 0, 90)
BED = ds.pose(0.72, 0.0, 0.1434)
_PRINTER_BOXES = [
  ((0, 0, 0.069), (0.376, 0.384, 0.138)),
  ((-0.198, 0, 0.277), (0.02, 0.416, 0.554)),
  ((0.198, 0, 0.277), (0.02, 0.416, 0.554)),
  ((0, -0.202, 0.277), (0.376, 0.02, 0.554)),
  ((0, 0.198, 0.525), (0.376, 0.02, 0.058)),
  ((0, 0.01, 0.42), (0.34, 0.055, 0.04)),
]
SIZES = {
  "cube40": (0.04, 0.04, 0.04),
  "block80": (0.08, 0.02, 0.04),
  "part30": (0.04, 0.04, 0.03),
}
SYMMETRY = {"cube40": 4, "block80": 2, "part30": 4}


def _printer():
  boxes = [ds.Box(PRINTER @ ds.pose(*c), s) for c, s in _PRINTER_BOXES]
  # The bed plate: its top is BED.
  boxes.append(
    ds.Box(PRINTER @ ds.pose(0.006, 0.0295, 0.1384), (0.252, 0.241, 0.01))
  )
  return boxes


def _parts(names=tuple(SIZES)):
  return [kp.box_part(n, SIZES[n]) for n in names]


def _image(objects, seed, distance=0.55, elevation=35, azimuth=0, noise=True):
  """root_t_camera and the depth image of the printer plus objects."""
  rng = np.random.default_rng(seed)
  target = BED[:3, 3] + (0, 0, 0.02)
  camera = ds.look_at(target, distance, elevation, azimuth)
  corners = np.array(
    [
      BED[:3, 3] + (a * 0.125, b * 0.125, c)
      for a in (-1, 1)
      for b in (-1, 1)
      for c in (-0.01, 0.13)
    ]
  )
  window = ds.window_around(corners, camera, margin=30)
  depth = ds.render(
    _printer() + objects, camera, stereo_shadow=True, window=window
  )
  if noise:
    depth = ds.d415_noise(depth, rng)
  return camera, depth


def _box(name, x, y, yaw_deg, size=None):
  size = size or SIZES[name]
  return BED @ ds.pose(x, y, size[2] / 2, yaw_deg), ds.Box(
    BED @ ds.pose(x, y, size[2] / 2, yaw_deg), size
  )


def _yaw_error(found, true, symmetry):
  yaw = math.atan2(found[1, 0], found[0, 0]) - math.atan2(
    true[1, 0], true[0, 0]
  )
  return abs(math.degrees(kp.wrap_yaw(yaw, symmetry)))


def _search(**kwargs):
  return kp.Search(0.115, 0.105, **kwargs)


class KnownPartPoseTest(absltest.TestCase):
  def test_finds_each_part_and_its_pose(self):
    for i, (name, x, y, yaw) in enumerate(
      [
        ("cube40", 0.03, -0.02, 17),
        ("block80", -0.04, 0.03, 63),
        ("part30", 0.0, 0.05, -38),
        ("block80", 0.05, -0.04, 151),
      ]
    ):
      with self.subTest(name=name):
        truth, box = _box(name, x, y, yaw)
        camera, depth = _image([box], seed=i, azimuth=15 * i - 20)
        found = kp.locate(
          depth, ds.K, np.linalg.inv(BED) @ camera, _parts(), _search()
        )
        best = found.best
        self.assertEqual(best.name, name)
        root_t_part = BED @ best.plane_t_part
        error = np.linalg.norm(root_t_part[:3, 3] - truth[:3, 3])
        self.assertLess(error, 0.0015)
        self.assertLess(_yaw_error(root_t_part, truth, SYMMETRY[name]), 2.0)
        self.assertGreater(best.score, 0.95)
        self.assertLess(found.fits[1].score, best.score - 0.2)

  def test_a_wrong_plane_prior_is_corrected(self):
    truth, box = _box("cube40", 0.02, 0.02, 30)
    camera, depth = _image([box], seed=7)
    prior = BED @ ds.pose(0.003, -0.002, -0.003, 0, 0.5, -0.4)
    found = kp.locate(
      depth, ds.K, np.linalg.inv(prior) @ camera, _parts(), _search()
    )
    root_t_part = prior @ found.best.plane_t_part
    self.assertEqual(found.best.name, "cube40")
    self.assertLess(np.linalg.norm(root_t_part[:3, 3] - truth[:3, 3]), 0.0015)

  def test_empty_bed_is_not_a_failure_to_see(self):
    camera, depth = _image([], seed=8)
    with self.assertRaises(kp.LocateError) as ctx:
      kp.locate(depth, ds.K, np.linalg.inv(BED) @ camera, _parts(), _search())
    self.assertEqual(ctx.exception.failure, kp.Failure.NO_OBJECT)

  def test_no_depth_is_plane_not_seen(self):
    camera, depth = _image([], seed=9)
    with self.assertRaises(kp.LocateError) as ctx:
      kp.locate(
        np.zeros_like(depth),
        ds.K,
        np.linalg.inv(BED) @ camera,
        _parts(),
        _search(),
      )
    self.assertEqual(ctx.exception.failure, kp.Failure.PLANE_NOT_SEEN)

  def test_unknown_objects_are_refused(self):
    for i, size in enumerate([(0.025, 0.025, 0.025), (0.06, 0.031, 0.048)]):
      with self.subTest(size=size):
        _, box = _box(None, 0.01, -0.01, 20, size)
        camera, depth = _image([box], seed=10 + i)
        with self.assertRaises(kp.LocateError) as ctx:
          kp.locate(
            depth, ds.K, np.linalg.inv(BED) @ camera, _parts(), _search()
          )
        self.assertEqual(ctx.exception.failure, kp.Failure.NO_FIT)

  def test_two_objects_are_refused(self):
    _, a = _box("cube40", -0.05, -0.03, 0)
    _, b = _box("part30", 0.05, 0.04, 45)
    camera, depth = _image([a, b], seed=12)
    with self.assertRaises(kp.LocateError) as ctx:
      kp.locate(depth, ds.K, np.linalg.inv(BED) @ camera, _parts(), _search())
    self.assertEqual(ctx.exception.failure, kp.Failure.SEVERAL_OBJECTS)

  def test_a_prior_excludes_poses_far_from_it(self):
    truth, box = _box("block80", 0.03, 0.0, 10)
    camera, depth = _image([box], seed=13)
    far = _search(prior_xy=(-0.06, 0.0), prior_radius=0.02)
    with self.assertRaises(kp.LocateError):
      kp.locate(depth, ds.K, np.linalg.inv(BED) @ camera, _parts(), far)
    near = _search(prior_xy=(0.035, 0.0), prior_radius=0.02)
    found = kp.locate(depth, ds.K, np.linalg.inv(BED) @ camera, _parts(), near)
    self.assertEqual(found.best.name, "block80")
    root_t_part = BED @ found.best.plane_t_part
    self.assertLess(np.linalg.norm(root_t_part[:3, 3] - truth[:3, 3]), 0.0015)

  def test_a_part_half_outside_the_image_is_not_a_confident_pose(self):
    # The camera is close and looks past the block, whose far end is out of
    # the image: either the pose is right or the skill says it cannot tell.
    truth, box = _box("block80", 0.07, 0.0, 0)
    rng = np.random.default_rng(14)
    camera = ds.look_at(BED[:3, 3] + (-0.06, 0, 0.0), 0.35, 50, 180)
    depth = ds.d415_noise(
      ds.render(_printer() + [box], camera, stereo_shadow=True), rng
    )
    try:
      found = kp.locate(
        depth, ds.K, np.linalg.inv(BED) @ camera, _parts(), _search()
      )
    except kp.LocateError:
      return
    root_t_part = BED @ found.best.plane_t_part
    self.assertEqual(found.best.name, "block80")
    self.assertLess(np.linalg.norm(root_t_part[:3, 3] - truth[:3, 3]), 0.003)


class LocateKnownPartSkillTest(absltest.TestCase):
  def _params(self, **kwargs):
    params = pb.LocateKnownPartParams(
      plane=pb.SupportPlane(half_extent_x_m=0.115, half_extent_y_m=0.105),
      **kwargs,
    )
    for name, size in SIZES.items():
      c = params.candidates.add(name=name)
      c.box_size_m.x, c.box_size_m.y, c.box_size_m.z = size
      c.scene_object.package = "ai.omts"
      c.scene_object.name = name
    return params

  def test_result_is_in_root(self):
    truth, box = _box("part30", -0.02, 0.01, 72)
    camera, depth = _image([box], seed=20)
    image = depth_capture.checked(depth, ds.K, camera)
    result = locate_known_part.locate(image, BED, self._params())
    self.assertEqual(result.name, "part30")
    self.assertEqual(result.scene_object.name, "part30")
    root_t_part = proto_conversion.pose_from_proto(
      result.root_t_object
    ).matrix4x4()
    self.assertLess(np.linalg.norm(root_t_part[:3, 3] - truth[:3, 3]), 0.0015)
    self.assertLess(_yaw_error(root_t_part, truth, 4), 2.0)
    self.assertGreater(result.margin, 0.2)
    self.assertLen(result.candidates, 3)
    self.assertEqual(result.candidates[0].name, "part30")

  def test_errors_have_codes(self):
    camera, depth = _image([], seed=21)
    image = depth_capture.checked(depth, ds.K, camera)
    with self.assertRaises(skill_interface.SkillError) as ctx:
      locate_known_part.locate(image, BED, self._params())
    self.assertEqual(ctx.exception.status_code[1], locate_known_part.NO_OBJECT)

  def test_bad_params_are_refused_before_anything_else(self):
    camera, depth = _image([], seed=22, noise=False)
    image = depth_capture.checked(depth, ds.K, camera)
    bad = [
      pb.LocateKnownPartParams(),
      self._params(min_score=1.5),
      pb.LocateKnownPartParams(
        candidates=[pb.KnownPart(name="x", bundled_mesh="nope")],
        plane=pb.SupportPlane(half_extent_x_m=0.1, half_extent_y_m=0.1),
      ),
      pb.LocateKnownPartParams(
        candidates=[pb.KnownPart(name="x")],
        plane=pb.SupportPlane(half_extent_x_m=0.1, half_extent_y_m=0.1),
      ),
    ]
    with_prior = self._params()
    with_prior.prior.root_t_object.CopyFrom(
      proto_conversion.pose_to_proto(data_types.Pose3())
    )
    bad.append(with_prior)  # a prior needs a radius
    for params in bad:
      with self.subTest(params=str(params)[:60]):
        with self.assertRaises(skill_interface.SkillError) as ctx:
          locate_known_part.locate(image, BED, params)
        self.assertEqual(
          ctx.exception.status_code[1], locate_known_part.INVALID_INPUT
        )

  def test_bundled_benchy_is_found(self):
    mesh = ds.read_stl(locate_known_part.BUNDLED_MESHES["test_benchy"])
    truth = BED @ ds.pose(0.01, -0.02, -mesh[:, :, 2].min(), 120)
    camera, depth = _image([ds.Mesh(truth, mesh)], seed=23)
    params = self._params()
    params.candidates.add(name="benchy", bundled_mesh="test_benchy")
    result = locate_known_part.locate(
      depth_capture.checked(depth, ds.K, camera), BED, params
    )
    self.assertEqual(result.name, "benchy")
    root_t_part = proto_conversion.pose_from_proto(
      result.root_t_object
    ).matrix4x4()
    self.assertLess(np.linalg.norm(root_t_part[:3, 3] - truth[:3, 3]), 0.0015)
    self.assertLess(_yaw_error(root_t_part, truth, 1), 2.0)

  def test_depth_checks(self):
    _, depth = _image([], seed=24, noise=False)
    for args in [
      (depth.astype(np.uint16), ds.K, np.eye(4)),
      (depth, np.eye(3) * 0, np.eye(4)),
      (depth[:10], ds.K, np.eye(4), (1280, 720)),
    ]:
      with self.assertRaises(skill_interface.SkillError):
        depth_capture.checked(*args)


if __name__ == "__main__":
  absltest.main()
