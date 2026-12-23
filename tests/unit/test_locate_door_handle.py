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

"""Tests of ai.omts.locate_door_handle on ray-cast D415 depth images.

The door's collision boxes (models/printer, door_link) are drawn at an angle
theta about the hinge of src/core/door.py, with the handle's bar turned
anywhere; the skill must find theta, or say that it cannot.
"""

import math

import numpy as np
from absl.testing import absltest
from intrinsic.math.python import proto_conversion
from intrinsic.skills.python import skill_interface

from skills.perception import depth_capture, locate_door_handle
from skills.perception import door_handle_pose as dh
from skills.perception import locate_door_handle_pb2 as pb
from src.core import door
from tests.unit.testdata import depth_scene as ds

PRINTER = ds.pose(0.75, -0.0064, 0, 90)
# door_link's collision boxes (centre, size, yaw rad) without the pane, as
# drawn on the mesh's hinge: _scene moves them by door.DOOR_SHIFT, as the
# model (models/printer/3d_printer.sdf) does.
_DOOR = [
  ((-0.302975, 0.02475, 0.166445), (0.04795, 0.0315, 0.16849), 0.0),
  ((-0.33812, 0.02084, 0.166445), (0.04359, 0.012, 0.16849), 0.78556),
  ((-0.337475, 0.014, 0.166445), (0.02105, 0.01, 0.16849), 0.0),
  ((-0.4025, 0.0325, 0.24469), (0.119, 0.016, 0.012), 0.0),
  ((-0.4025, 0.0325, 0.0882), (0.119, 0.016, 0.012), 0.0),
  ((-0.27695, 0.04, 0.20069), (0.1, 0.001, 0.1), 0.0),
]
_PANE = ((-0.174, 0.005, 0.02), (0.36, 0.005, 0.46), 0.0)
_FRAME = [
  ((0, 0, 0.069), (0.376, 0.384, 0.138)),
  ((-0.198, 0, 0.277), (0.02, 0.416, 0.554)),
  ((0.198, 0, 0.277), (0.02, 0.416, 0.554)),
  ((0, -0.202, 0.277), (0.376, 0.02, 0.554)),
]


def _scene(theta, turn_deg, pane=False, handle=True):
  hinge = PRINTER @ ds.pose(*door.HINGE_IN_PRINTER) @ ds.pose(yaw_deg=-theta)
  out = [ds.Box(PRINTER @ ds.pose(*c), s) for c, s in _FRAME]
  boxes = (_DOOR if handle else []) + ([_PANE] if pane else [])
  dx, dy = door.DOOR_SHIFT
  for (x, y, z), s, yaw in boxes:
    centre = (x + dx, y + dy, z)
    out.append(ds.Box(hinge @ ds.pose(*centre, yaw_deg=math.degrees(yaw)), s))
  if handle:
    bar = hinge @ ds.pose(*door.KNOB_POS, yaw_deg=turn_deg)
    out.append(ds.Box(bar, (0.04, 0.016, 0.14089)))
  return out


def _bar(theta):
  return (PRINTER @ np.append(door.knob_in_printer(theta), 1))[:3]


def _image(theta, seed, distance=0.6, **kwargs):
  rng = np.random.default_rng(seed)
  target = _bar(theta)
  # A little above the bar, facing its side of the door at the 75..90 deg
  # the skill searches (from straight across, 180, the bar is edge-on).
  camera = ds.look_at(target, distance, 30, 120 + rng.uniform(-30, 30))
  depth = ds.render(_scene(theta, **kwargs), camera, stereo_shadow=True)
  return camera, ds.d415_noise(depth, rng)


class DoorHandlePoseTest(absltest.TestCase):
  def test_finds_the_door_angle(self):
    for i, (theta, turn, pane) in enumerate(
      [(78, 10, False), (84, -70, True), (89, 150, False)]
    ):
      with self.subTest(theta=theta):
        camera, depth = _image(theta, seed=i, turn_deg=turn, pane=pane)
        fits = dh.locate(
          depth, ds.K, np.linalg.inv(PRINTER) @ camera, dh.Search()
        )
        self.assertLess(abs(fits[0].theta - theta), 1.0)
        bar = (PRINTER @ fits[0].printer_t_bar)[:3, 3]
        self.assertLess(np.linalg.norm(bar[:2] - _bar(theta)[:2]), 0.003)

  def test_no_handle_is_not_found(self):
    # The pane and the printer, but no handle: never a wall or the pane.
    camera, depth = _image(85, seed=5, turn_deg=0, pane=True, handle=False)
    with self.assertRaises(dh.HandleError) as ctx:
      dh.locate(depth, ds.K, np.linalg.inv(PRINTER) @ camera, dh.Search())
    self.assertEqual(ctx.exception.failure, dh.Failure.NOT_FOUND)

  def test_a_board_where_the_handle_would_be_is_not_found(self):
    theta = 85
    camera, _ = _image(theta, seed=6, turn_deg=0)
    hinge = PRINTER @ ds.pose(*door.HINGE_IN_PRINTER) @ ds.pose(yaw_deg=-theta)
    board = ds.Box(hinge @ ds.pose(-0.42, 0.03, 0.17), (0.2, 0.03, 0.3))
    scene = _scene(theta, 0, handle=False) + [board]
    depth = ds.d415_noise(
      ds.render(scene, camera, stereo_shadow=True), np.random.default_rng(6)
    )
    with self.assertRaises(dh.HandleError) as ctx:
      dh.locate(depth, ds.K, np.linalg.inv(PRINTER) @ camera, dh.Search())
    self.assertEqual(ctx.exception.failure, dh.Failure.NOT_FOUND)


class LocateDoorHandleSkillTest(absltest.TestCase):
  def test_result_and_masked_rows(self):
    theta = 87
    camera, depth = _image(theta, seed=7, turn_deg=30)
    image = depth_capture.checked(depth, ds.K, camera)
    result = locate_door_handle.locate(
      image, PRINTER, pb.LocateDoorHandleParams(ignore_rows_from=480)
    )
    self.assertLess(abs(result.theta_deg - theta), 1.0)
    self.assertAlmostEqual(
      result.door_hinge_rad,
      door.theta_to_q(result.theta_deg),
    )
    bar = proto_conversion.pose_from_proto(result.root_t_bar).matrix4x4()
    self.assertLess(np.linalg.norm(bar[:2, 3] - _bar(theta)[:2]), 0.003)
    # Ignoring every row leaves nothing to see.
    with self.assertRaises(skill_interface.SkillError) as ctx:
      locate_door_handle.locate(
        image, PRINTER, pb.LocateDoorHandleParams(ignore_rows_from=1)
      )
    self.assertEqual(ctx.exception.status_code[1], locate_door_handle.NOT_FOUND)

  def test_bad_params(self):
    camera, depth = _image(85, seed=8, turn_deg=0)
    image = depth_capture.checked(depth, ds.K, camera)
    for params in [
      pb.LocateDoorHandleParams(min_theta_deg=85, max_theta_deg=80),
      # Past the door's 90 deg stop.
      pb.LocateDoorHandleParams(max_theta_deg=120),
      pb.LocateDoorHandleParams(min_score=2),
      pb.LocateDoorHandleParams(ignore_rows_from=-1),
    ]:
      with self.assertRaises(skill_interface.SkillError) as ctx:
        locate_door_handle.locate(image, PRINTER, params)
      self.assertEqual(
        ctx.exception.status_code[1], locate_door_handle.INVALID_INPUT
      )


if __name__ == "__main__":
  absltest.main()
