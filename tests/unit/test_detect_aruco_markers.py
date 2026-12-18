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

"""Tests for the detect_aruco_markers skill's maths on synthetic images."""

import dataclasses
import math
import types
from unittest import mock

import numpy as np
from absl.testing import absltest
from intrinsic.assets.proto.v1 import resolved_dependency_pb2
from intrinsic.math.python import data_types, proto_conversion
from intrinsic.skills.python import skill_interface

from skills.perception import aruco_pose, aruco_skills
from skills.perception import detect_aruco_markers_pb2 as pb
from src.core import door

W, H = 1280, 800
K = np.array([[597.0, 0, 640.0], [0, 593.0, 400.0], [0, 0, 1.0]])
SIZE = door.MARKER_SIZE_M


def printer_t_marker(marker_id: int) -> np.ndarray:
  pos, rot = door.marker_in_printer(marker_id, 0.0)
  m = np.eye(4)
  m[:3, :3] = np.array(rot)
  m[:3, 3] = pos
  return m


def pose(matrix):
  return proto_conversion.pose_to_proto(data_types.Pose3.from_matrix4x4(matrix))


def scene(root_t_printer: np.ndarray, root_t_camera: np.ndarray):
  """A synthetic image of the marker (id 1) on the closed door."""
  root_t_marker = root_t_printer @ printer_t_marker(1)
  cam_t_marker = np.linalg.inv(root_t_camera) @ root_t_marker
  return aruco_pose.render_marker(
    (W, H), K, cam_t_marker[:3, :3], cam_t_marker[:3, 3], 1, SIZE
  )


def look_at(eye, target):
  """camera_T: z toward target, x right, y down (z-up world)."""
  z = np.array(target, float) - eye
  z /= np.linalg.norm(z)
  x = np.cross(z, [0, 0, 1.0])
  x /= np.linalg.norm(x)
  y = np.cross(z, x)
  m = np.eye(4)
  m[:3, :3] = np.stack([x, y, z], axis=1)
  m[:3, 3] = eye
  return m


def printer_at(x, y, yaw_deg):
  a = math.radians(yaw_deg)
  m = np.eye(4)
  m[:3, :3] = [
    [math.cos(a), -math.sin(a), 0],
    [math.sin(a), math.cos(a), 0],
    [0, 0, 1],
  ]
  m[:3, 3] = [x, y, 0]
  return m


def handle_error_m(got: np.ndarray, truth: np.ndarray) -> float:
  """Distance between the handle's grip point in two printer poses."""
  grip = np.array(door.knob_in_printer(0.0) + (1.0,))
  return float(np.linalg.norm((got @ grip - truth @ grip)[:3]))


def printer_pose(result) -> np.ndarray:
  return proto_conversion.pose_from_proto(result.root_t_printer).matrix4x4()


# The door tree's look pose (configs/rebot/app_config.yaml door.look_joints,
# rebot model forward kinematics) with the printer of the door-test layout:
# the camera 0.40 m from the marker on the handle's plate (design G) at about
# 19.6 deg incidence (it was 0.42 m and 15.7 deg, the angle Gazebo measured,
# for the old marker on the pane; research/HANDOFF.md 5f.5, 5f.13).
LOOK_PRINTER = printer_at(0.80, -0.0064, 90.0)
LOOK_CAMERA = np.eye(4)
LOOK_CAMERA[:3, :3] = np.stack([[0, 0, 1.0], [0, -1.0, 0], [1.0, 0, 0]], 1)
LOOK_CAMERA[:3, 3] = [0.182, -0.012, 0.389]


class _Fixture(absltest.TestCase):
  """The printer and the camera of the tests, and the skill's parameters."""

  def setUp(self):
    super().setUp()
    self.root_t_printer = printer_at(0.675, 0.0, 90.0)
    # 0.32 m in front of the marker, 0.15 m to the side (about 25 deg).
    target = (self.root_t_printer @ printer_t_marker(1))[:3, 3]
    self.root_t_camera = look_at(target + [-0.32, 0.15, 0.02], target)
    self.image = scene(self.root_t_printer, self.root_t_camera)

  def params(self, with_printer=True):
    p = pb.DetectArucoMarkersParams(
      camera=resolved_dependency_pb2.ResolvedDependency(name="orbbec_camera"),
      marker_ids=[1],
      marker_size_m=SIZE,
      rgb_sensor="rgb",
    )
    if with_printer:
      p.printer_t_marker.append(pose(printer_t_marker(1)))
    return p


class DetectSkillTest(_Fixture):
  def test_printer_pose_from_one_marker(self):
    result = aruco_skills.detect(
      self.image, K, self.root_t_camera, self.params()
    )
    got = proto_conversion.pose_from_proto(result.root_t_printer).matrix4x4()
    # The marker's position is 0.5 mm off here and its yaw 0.5 deg; that
    # yaw over the marker's 0.2 m horizontal offset gives about 2 mm at the
    # printer's origin. Composing the marker's full pose instead swung the
    # origin by the marker's tilt over 0.46 m: 7 mm.
    self.assertLess(
      np.linalg.norm(got[:3, 3] - self.root_t_printer[:3, 3]), 0.004
    )
    np.testing.assert_allclose(got[2, :3], [0, 0, 1], atol=1e-9)
    yaw = math.atan2(got[1, 0], got[0, 0])
    self.assertAlmostEqual(math.degrees(yaw), 90.0, delta=2.0)
    self.assertLess(result.joint_reprojection_px, 1.0)
    self.assertLen(result.markers, 1)

  def test_missing_marker_raises(self):
    blank = np.full_like(self.image, 128)
    with self.assertRaises(skill_interface.SkillError) as cm:
      aruco_skills.detect(blank, K, self.root_t_camera, self.params())
    self.assertIn(str(aruco_skills.NOT_FOUND), str(cm.exception))

  def test_viewing_rule_failure_raises(self):
    p = self.params()
    p.min_side_px = 5000.0
    with self.assertRaises(skill_interface.SkillError) as cm:
      aruco_skills.detect(self.image, K, self.root_t_camera, p)
    self.assertIn(str(aruco_skills.VIEWING_RULE), str(cm.exception))

  def test_face_on_view_is_rejected(self):
    # Face-on one marker's pose can flip; the default minimum incidence
    # rejects the view (this one is about 3 deg).
    target = (self.root_t_printer @ printer_t_marker(1))[:3, 3]
    camera = look_at(target + [-0.32, 0.015, 0.0], target)
    image = scene(self.root_t_printer, camera)
    with self.assertRaises(skill_interface.SkillError) as cm:
      aruco_skills.detect(image, K, camera, self.params())
    self.assertIn(str(aruco_skills.VIEWING_RULE), str(cm.exception))
    self.assertIn("face-on", str(cm.exception))

  def test_non_finite_pose_is_a_viewing_rule_error(self):
    nan = aruco_pose.Detection(
      marker_id=1,
      rotation=np.full((3, 3), np.nan),
      translation=np.full(3, np.nan),
      reprojection_px=float("nan"),
      ippe_ratio=float("nan"),
      incidence_deg=float("nan"),
      side_px=120.0,
    )
    with mock.patch.object(aruco_pose, "solve_marker", return_value=nan):
      with self.assertRaises(skill_interface.SkillError) as cm:
        aruco_skills.detect(self.image, K, self.root_t_camera, self.params())
    self.assertIn(str(aruco_skills.VIEWING_RULE), str(cm.exception))
    self.assertIn("non-finite", str(cm.exception))

  def test_missing_intrinsics_is_a_capture_error(self):
    for k in (np.asarray(None, dtype=np.float64), np.zeros((3, 3))):
      with self.assertRaises(skill_interface.SkillError) as cm:
        aruco_skills.detect(self.image, k, self.root_t_camera, self.params())
      self.assertIn(str(aruco_skills.CAPTURE_FAILED), str(cm.exception))

  def test_bad_parameters_raise(self):
    p = self.params()
    p.marker_size_m = 0.0
    with self.assertRaises(skill_interface.SkillError):
      aruco_skills.detect(self.image, K, self.root_t_camera, p)
    p = self.params()
    p.printer_t_marker.append(pose(printer_t_marker(1)))  # two poses, one id
    with self.assertRaises(skill_interface.SkillError):
      aruco_skills.detect(self.image, K, self.root_t_camera, p)

  def test_without_printer_poses_no_printer_pose(self):
    result = aruco_skills.detect(
      self.image, K, self.root_t_camera, self.params(with_printer=False)
    )
    self.assertFalse(result.HasField("root_t_printer"))

  def test_marker_turned_in_its_plane(self):
    # The door marker's rotation in the printer is a symmetric matrix (a
    # 180 deg turn), so R and R.T are the same; a tile stuck at 30 deg is
    # not, and the printer's yaw needs root_R_marker @ printer_R_marker.T.
    turn = np.eye(4)
    turn[:3, :3] = [
      [math.cos(0.5236), -math.sin(0.5236), 0],
      [math.sin(0.5236), math.cos(0.5236), 0],
      [0, 0, 1],
    ]
    p_t_m = printer_t_marker(1) @ turn
    self.assertFalse(np.allclose(p_t_m[:3, :3], p_t_m[:3, :3].T))
    cam_t_marker = (
      np.linalg.inv(self.root_t_camera) @ self.root_t_printer @ p_t_m
    )
    image = aruco_pose.render_marker(
      (W, H), K, cam_t_marker[:3, :3], cam_t_marker[:3, 3], 1, SIZE
    )
    p = self.params(with_printer=False)
    p.printer_t_marker.append(pose(p_t_m))
    got = printer_pose(aruco_skills.detect(image, K, self.root_t_camera, p))
    yaw = math.degrees(math.atan2(got[1, 0], got[0, 0]))
    self.assertAlmostEqual(yaw, 90.0, delta=2.0)
    self.assertLess(handle_error_m(got, self.root_t_printer), 0.010)


class ViewingRuleTest(_Fixture):
  """The default thresholds, and overrides that would switch a check off."""

  def _detect_with(self, **changes):
    real = aruco_pose.solve_marker(
      1, aruco_pose.detect_corners(self.image)[1], SIZE, K
    )
    fake = dataclasses.replace(real, **changes)
    with mock.patch.object(aruco_pose, "solve_marker", return_value=fake):
      return aruco_skills.detect(
        self.image, K, self.root_t_camera, self.params()
      )

  def test_default_ratio_and_reprojection_limits(self):
    self._detect_with(ippe_ratio=3.1, reprojection_px=0.9)
    for changes, why in (
      ({"ippe_ratio": 2.7}, "ambiguous"),
      ({"reprojection_px": 1.5}, "reprojection"),
    ):
      with self.assertRaises(skill_interface.SkillError) as cm:
        self._detect_with(**changes)
      self.assertIn(str(aruco_skills.VIEWING_RULE), str(cm.exception))
      self.assertIn(why, str(cm.exception))

  def test_bad_thresholds_are_invalid_input(self):
    for field in aruco_skills._RULE_FIELDS:
      for value in (float("nan"), float("inf"), -1.0):
        p = self.params()
        setattr(p, field, value)
        with self.assertRaises(skill_interface.SkillError, msg=field) as cm:
          aruco_skills.detect(self.image, K, self.root_t_camera, p)
        self.assertIn(str(aruco_skills.INVALID_INPUT), str(cm.exception))
    p = self.params()
    p.min_incidence_deg = 70.0  # above the default maximum of 60
    with self.assertRaises(skill_interface.SkillError) as cm:
      aruco_skills.detect(self.image, K, self.root_t_camera, p)
    self.assertIn(str(aruco_skills.INVALID_INPUT), str(cm.exception))


class LookPoseTest(absltest.TestCase):
  """The door tree's real look-pose geometry, and the error at the handle.

  The arm grasps the handle's bar 0.18 m sideways from the marker on the
  handle's plate (door.MARKER_TO_GRASP; 0.36 m from the old marker on the
  pane), so the printer's yaw error moves the grip point by about 3 mm per
  degree.
  """

  def setUp(self):
    super().setUp()
    self.image = scene(LOOK_PRINTER, LOOK_CAMERA)
    self.params = _Fixture.params(None)

  def test_look_pose_passes_the_viewing_rule(self):
    result = aruco_skills.detect(self.image, K, LOOK_CAMERA, self.params)
    m = result.markers[0]
    # 10 deg above the 10 deg minimum (the old pane marker: 15.7 deg).
    self.assertBetween(m.incidence_deg, 18.5, 21.0)
    got = printer_pose(result)
    # The printer's origin is 0.55 m from the marker (3.5 mm off with the
    # measured door, 2.4 mm before); what matters is the handle, 0.18 m from
    # it.
    self.assertLess(np.linalg.norm(got[:3, 3] - LOOK_PRINTER[:3, 3]), 0.004)
    self.assertLess(handle_error_m(got, LOOK_PRINTER), 0.002)

  def test_error_at_the_handle_with_corner_noise(self):
    # 0.3 px of corner noise (Monte Carlo, fixed seed): p95 3.5 mm at the
    # grip point, which is 0.18 m from the marker (10.3 mm with the old
    # marker on the pane, 0.36 m away), inside design G's +-10 mm sideways
    # grasp zone (handle CAD).
    clean = aruco_pose.detect_markers(self.image)
    rng = np.random.default_rng(0)
    origin, grip = [], []
    for _ in range(300):
      noisy = [(i, c + rng.normal(0, 0.3, c.shape)) for i, c in clean]
      with mock.patch.object(aruco_pose, "detect_markers", return_value=noisy):
        got = printer_pose(
          aruco_skills.detect(self.image, K, LOOK_CAMERA, self.params)
        )
      origin.append(np.linalg.norm(got[:3, 3] - LOOK_PRINTER[:3, 3]))
      grip.append(handle_error_m(got, LOOK_PRINTER))
    self.assertLess(np.percentile(origin, 95), 0.009)
    self.assertBetween(np.percentile(grip, 95), 0.002, 0.005)


class ImageTest(_Fixture):
  """What a real camera can send, beyond the 8-bit grey image of the sim."""

  def _code(self, image, k=K, **kwargs):
    with self.assertRaises(skill_interface.SkillError) as cm:
      aruco_skills.detect(image, k, self.root_t_camera, self.params(), **kwargs)
    return str(cm.exception)

  def test_images_that_are_not_8_bit_are_capture_errors(self):
    grey16 = self.image.astype(np.uint16) * 257
    for image in (
      grey16,  # a raw cast to 8 bits wraps around
      np.dstack([grey16] * 3),
      self.image.astype(np.float32) / 255.0,  # a depth sensor's type
      np.zeros((0, 0), np.uint8),
      np.zeros((H, W, 2), np.uint8),
      np.zeros((1, H, W, 3), np.uint8),
    ):
      msg = self._code(image)
      self.assertIn(str(aruco_skills.CAPTURE_FAILED), msg, image.shape)

  def test_colour_layouts_give_the_same_pose(self):
    want = printer_pose(
      aruco_skills.detect(self.image, K, self.root_t_camera, self.params())
    )
    # Channels that differ, so a channel-order mistake would change the grey.
    rgb = np.dstack([self.image, self.image // 2, self.image // 4])
    rgba = np.dstack([rgb, np.zeros_like(self.image)])
    for image in (rgb, rgb[:, :, ::-1], rgba, self.image[:, :, None]):
      got = printer_pose(
        aruco_skills.detect(image, K, self.root_t_camera, self.params())
      )
      np.testing.assert_allclose(got, want, atol=1e-3)
    # The grey itself: the same for either channel order, alpha ignored.
    grey = aruco_skills._gray(rgb)
    np.testing.assert_array_equal(aruco_skills._gray(rgb[:, :, ::-1]), grey)
    np.testing.assert_array_equal(aruco_skills._gray(rgba), grey)

  def test_intrinsics_of_another_resolution_are_capture_errors(self):
    msg = self._code(self.image, intrinsic_size=(640, 400))
    self.assertIn(str(aruco_skills.CAPTURE_FAILED), msg)
    double = K * np.array([[2.0], [2.0], [1.0]])  # cx 1280 on a 1280 image
    msg = self._code(self.image, k=double)
    self.assertIn(str(aruco_skills.CAPTURE_FAILED), msg)
    self.assertIn("principal point", msg)
    for size in ((W, H), (0, 0)):  # (0, 0): the camera did not say
      aruco_skills.detect(
        self.image, K, self.root_t_camera, self.params(), intrinsic_size=size
      )

  def test_dark_image_reports_its_brightness(self):
    msg = self._code(np.full_like(self.image, 3))
    self.assertIn(str(aruco_skills.NOT_FOUND), msg)
    self.assertIn("100.0% black", msg)

  def test_marker_seen_twice_is_a_viewing_rule_error(self):
    # A second tile with the same id 0.15 m to the side.
    shifted = self.root_t_printer.copy()
    shifted[1, 3] += 0.15
    other = scene(shifted, self.root_t_camera)
    msg = self._code(np.minimum(self.image, other))
    self.assertIn(str(aruco_skills.VIEWING_RULE), msg)
    self.assertIn("seen 2 times", msg)


class ExecuteTest(_Fixture):
  """execute(): the camera comes from the camera parameter."""

  def _camera(self, sensor="rgb", pose_matrix=None):
    camera = mock.NonCallableMock()
    camera.sensor_names = ["depth", sensor]
    camera.capture.return_value = types.SimpleNamespace(
      sensor_images={
        sensor: types.SimpleNamespace(
          intrinsic_matrix=K, array=self.image, dimensions=(W, H)
        )
      }
    )
    camera.world_t_sensor.return_value = (
      None
      if pose_matrix is None
      else data_types.Pose3.from_matrix4x4(pose_matrix)
    )
    return camera

  def _execute(self, params, camera=None):
    camera = camera or self._camera(pose_matrix=self.root_t_camera)
    context = mock.NonCallableMock()
    with mock.patch.object(
      aruco_skills.cameras.Camera,
      "create_from_resolved_dependency",
      return_value=camera,
    ) as create:
      result = aruco_skills.DetectArucoMarkers().execute(
        types.SimpleNamespace(params=params), context
      )
    return result, create, context

  def test_execute_uses_the_camera_parameter(self):
    params = self.params()
    result, create, context = self._execute(params)
    create.assert_called_once_with(
      params.camera, world_client=context.object_world
    )
    self.assertTrue(result.HasField("root_t_printer"))

  def test_execute_without_camera_raises(self):
    params = self.params()
    params.ClearField("camera")
    with self.assertRaises(skill_interface.SkillError) as cm:
      self._execute(params)
    self.assertIn(str(aruco_skills.INVALID_INPUT), str(cm.exception))

  def test_execute_captures_only_the_named_sensor(self):
    params = self.params()
    params.rgb_sensor = "color"
    camera = self._camera("color", self.root_t_camera)
    result, _, _ = self._execute(params, camera)
    camera.capture.assert_called_once_with(sensor_names=["color"])
    camera.world_t_sensor.assert_called_once_with("color")
    self.assertTrue(result.HasField("root_t_printer"))

  def test_execute_unknown_sensor_fails_before_capture(self):
    params = self.params()
    params.rgb_sensor = "colour"
    camera = self._camera("color", self.root_t_camera)
    with self.assertRaises(skill_interface.SkillError) as cm:
      self._execute(params, camera)
    self.assertIn(str(aruco_skills.INVALID_INPUT), str(cm.exception))
    camera.capture.assert_not_called()

  def test_execute_without_sensor_pose_is_a_capture_error(self):
    camera = self._camera(pose_matrix=None)
    with self.assertRaises(skill_interface.SkillError) as cm:
      self._execute(self.params(), camera)
    self.assertIn(str(aruco_skills.CAPTURE_FAILED), str(cm.exception))

  def test_execute_checks_the_intrinsics_resolution(self):
    camera = self._camera(pose_matrix=self.root_t_camera)
    camera.capture.return_value.sensor_images["rgb"].dimensions = (640, 400)
    with self.assertRaises(skill_interface.SkillError) as cm:
      self._execute(self.params(), camera)
    self.assertIn(str(aruco_skills.CAPTURE_FAILED), str(cm.exception))


if __name__ == "__main__":
  absltest.main()
