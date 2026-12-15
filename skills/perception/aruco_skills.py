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

"""Skill: find ArUco markers with a camera and return their poses.

Stateless and read-only: it captures one frame and never moves a robot or
writes the world. The pose maths is in skills/perception/aruco_pose.py.
"""

import logging
import math

import numpy as np
from intrinsic.math.python import data_types, proto_conversion
from intrinsic.perception.client.v1.python.camera import cameras
from intrinsic.skills.proto import footprint_pb2
from intrinsic.skills.python import skill_interface

from skills.perception import aruco_pose
from skills.perception import detect_aruco_markers_pb2 as pb

INVALID_INPUT = 2001
CAPTURE_FAILED = 2002
NOT_FOUND = 2003
VIEWING_RULE = 2004


_RULE_FIELDS = (
  "max_incidence_deg",
  "min_incidence_deg",
  "min_side_px",
  "max_reprojection_px",
  "min_ippe_ratio",
)


def _rule(params: pb.DetectArucoMarkersParams) -> aruco_pose.ViewingRule:
  """The viewing rule, 0 meaning the default for each threshold.

  NaN would pass `x or default` and then fail every comparison, and a
  negative value would switch a check off, so both are rejected.
  """
  d = aruco_pose.ViewingRule()
  values = {}
  for name in _RULE_FIELDS:
    value = getattr(params, name)
    if not math.isfinite(value) or value < 0:
      raise skill_interface.SkillError(
        INVALID_INPUT, f"{name} must be finite and >= 0, got {value}"
      )
    values[name] = value or getattr(d, name)
  rule = aruco_pose.ViewingRule(**values)
  if rule.min_incidence_deg >= rule.max_incidence_deg:
    raise skill_interface.SkillError(
      INVALID_INPUT,
      f"min_incidence_deg {rule.min_incidence_deg} >= max_incidence_deg"
      f" {rule.max_incidence_deg}",
    )
  return rule


def _gray(image) -> np.ndarray:
  """The 8-bit grey image the detector needs, or CAPTURE_FAILED.

  The camera service sends intensity images as 8-bit mono or RGB (its ROS
  bridge converts RGBA); a depth sensor gives float32. Anything else means
  the wrong sensor or a driver change, so it fails with a code instead of an
  OpenCV error or a silent wrap-around (a 16-bit image cast to 8 bits). The
  channel mean does not depend on the channel order, so RGB and BGR give the
  same grey.
  """
  image = np.asarray(image)
  shape = image.shape
  channels = 1 if image.ndim == 2 else (shape[2] if image.ndim == 3 else 0)
  if image.size == 0 or channels not in (1, 3, 4):
    raise skill_interface.SkillError(
      CAPTURE_FAILED, f"the camera gave an image of shape {shape}"
    )
  if image.dtype != np.uint8:
    raise skill_interface.SkillError(
      CAPTURE_FAILED,
      f"the camera gave a {image.dtype} image; an 8-bit intensity image is"
      " needed (is rgb_sensor a depth sensor?)",
    )
  if image.ndim == 2:
    return image
  if channels == 1:
    return image[:, :, 0]
  # The alpha channel (4 channels) is not intensity.
  return np.round(image[:, :, :3].mean(axis=2)).astype(np.uint8)


def _check_intrinsics(
  k: np.ndarray, gray: np.ndarray, intrinsic_size: tuple[int, int] | None
) -> None:
  """CAPTURE_FAILED unless k is a usable matrix for this image.

  Intrinsics of another resolution give a wrong pose with no other sign.
  """
  h, w = gray.shape
  if (
    k.shape != (3, 3)
    or not np.all(np.isfinite(k))
    or min(k[0, 0], k[1, 1]) <= 0
  ):
    raise skill_interface.SkillError(
      CAPTURE_FAILED, "the camera gave no valid intrinsic matrix"
    )
  # An unset size reads as 0 x 0: unknown, not a mismatch.
  if intrinsic_size and all(intrinsic_size) and tuple(intrinsic_size) != (w, h):
    raise skill_interface.SkillError(
      CAPTURE_FAILED,
      f"the intrinsics are for {intrinsic_size[0]}x{intrinsic_size[1]} px,"
      f" the image is {w}x{h}",
    )
  if not (0 < k[0, 2] < w and 0 < k[1, 2] < h):
    raise skill_interface.SkillError(
      CAPTURE_FAILED,
      f"principal point ({k[0, 2]:.1f}, {k[1, 2]:.1f}) is outside the"
      f" {w}x{h} image",
    )


def _image_stats(gray: np.ndarray) -> str:
  """For a missing marker: tells a dark or saturated image from no marker."""
  return (
    f"image {gray.shape[1]}x{gray.shape[0]}, mean {gray.mean():.0f},"
    f" {100.0 * np.mean(gray >= 250):.1f}% saturated,"
    f" {100.0 * np.mean(gray <= 5):.1f}% black"
  )


def _matrix(pose_proto) -> np.ndarray:
  return proto_conversion.pose_from_proto(pose_proto).matrix4x4()


def _pose_proto(matrix: np.ndarray):
  return proto_conversion.pose_to_proto(data_types.Pose3.from_matrix4x4(matrix))


def _yaw_only(matrix: np.ndarray) -> np.ndarray:
  """The rotation about z of matrix's yaw (roll and pitch dropped)."""
  yaw = math.atan2(matrix[1, 0], matrix[0, 0])
  c, s = math.cos(yaw), math.sin(yaw)
  return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _upright(matrix: np.ndarray) -> np.ndarray:
  """Keeps position and yaw; roll and pitch are zeroed."""
  out = np.eye(4)
  out[:3, :3] = _yaw_only(matrix[:3, :3])
  out[:3, 3] = matrix[:3, 3]
  return out


def _printer_from_marker(
  root_t_marker: np.ndarray, printer_t_marker: np.ndarray
) -> np.ndarray:
  """root_t_printer, upright, from one marker.

  The printer stands upright, so only the marker's yaw is used: the marker's
  position is accurate but its tilt is noisy, and composing the full pose
  would swing the printer's origin (about 0.5 m away) by that tilt. The yaw
  error remains and moves every point away from the marker: the handle's
  grip point, 0.36 m to its side, by 6.4 mm per degree. At the look pose
  with 0.3 px of corner noise that is p95 10.3 mm at the grip point against
  6.5 mm at the origin, about the same as the full pose gives at the grip
  (tests/unit/test_detect_aruco_markers LookPoseTest).
  """
  rz = _yaw_only(root_t_marker[:3, :3] @ printer_t_marker[:3, :3].T)
  out = np.eye(4)
  out[:3, :3] = rz
  out[:3, 3] = root_t_marker[:3, 3] - rz @ printer_t_marker[:3, 3]
  return out


def detect(
  image: np.ndarray,
  k: np.ndarray,
  root_t_camera: np.ndarray,
  params: pb.DetectArucoMarkersParams,
  intrinsic_size: tuple[int, int] | None = None,
) -> pb.DetectArucoMarkersResult:
  """The skill's maths, on one image (also used by the tests).

  intrinsic_size is the (width, height) the intrinsics were given for, when
  the camera says so.
  """
  ids = list(params.marker_ids)
  if not ids:
    raise skill_interface.SkillError(INVALID_INPUT, "marker_ids is required")
  if len(set(ids)) != len(ids):
    raise skill_interface.SkillError(INVALID_INPUT, "marker_ids has duplicates")
  if not math.isfinite(params.marker_size_m) or params.marker_size_m <= 0:
    raise skill_interface.SkillError(INVALID_INPUT, "marker_size_m <= 0")
  if params.printer_t_marker and len(params.printer_t_marker) != len(ids):
    raise skill_interface.SkillError(
      INVALID_INPUT, "printer_t_marker needs one pose per marker id"
    )
  rule = _rule(params)
  gray = _gray(image)
  # A missing intrinsic matrix arrives as NaN (np.asarray(None, float)).
  k = np.asarray(k, dtype=np.float64)
  _check_intrinsics(k, gray, intrinsic_size)
  found = aruco_pose.detect_markers(gray)
  corners = dict(found)
  result = pb.DetectArucoMarkersResult()
  for marker_id in ids:
    if marker_id not in corners:
      raise skill_interface.SkillError(
        NOT_FOUND,
        f"marker {marker_id} not found (saw {sorted(corners)};"
        f" {_image_stats(gray)})",
      )
    seen = sum(1 for i, _ in found if i == marker_id)
    if seen > 1:
      # A second tile or a reflection: either could be the one on the door.
      raise skill_interface.SkillError(
        VIEWING_RULE, f"marker {marker_id} seen {seen} times"
      )
    try:
      det = aruco_pose.solve_marker(
        marker_id, corners[marker_id], params.marker_size_m, k
      )
    except ValueError as exc:
      raise skill_interface.SkillError(VIEWING_RULE, str(exc)) from exc
    why = aruco_pose.check_viewing_rule(det, rule)
    logging.info(
      "marker %d: incidence %.1f deg (min %.1f, max %.1f), ippe ratio %.1f"
      " (min %.1f), side %.0f px (min %.0f), reprojection %.2f px (max %.2f):"
      " %s",
      marker_id,
      det.incidence_deg,
      rule.min_incidence_deg,
      rule.max_incidence_deg,
      det.ippe_ratio,
      rule.min_ippe_ratio,
      det.side_px,
      rule.min_side_px,
      det.reprojection_px,
      rule.max_reprojection_px,
      why or "accepted",
    )
    if why:
      raise skill_interface.SkillError(
        VIEWING_RULE, f"marker {marker_id}: {why}"
      )
    camera_t_marker = np.eye(4)
    camera_t_marker[:3, :3] = det.rotation
    camera_t_marker[:3, 3] = det.translation
    result.markers.append(
      pb.MarkerPose(
        id=marker_id,
        root_t_marker=_pose_proto(root_t_camera @ camera_t_marker),
        camera_t_marker=_pose_proto(camera_t_marker),
        reprojection_px=det.reprojection_px,
        side_px=det.side_px,
        ippe_ratio=det.ippe_ratio,
        incidence_deg=det.incidence_deg,
      )
    )
  if params.printer_t_marker:
    printer_t_marker = {
      i: _matrix(p) for i, p in zip(ids, params.printer_t_marker, strict=True)
    }
    if len(ids) == 1:
      m = result.markers[0]
      root_t_printer = _printer_from_marker(
        _matrix(m.root_t_marker), printer_t_marker[ids[0]]
      )
      result.joint_reprojection_px = m.reprojection_px
    else:
      obj = {}
      local = aruco_pose.marker_object_points(params.marker_size_m)
      for i, t in printer_t_marker.items():
        obj[i] = (t[:3, :3] @ local.T).T + t[:3, 3]
      rot, tr, rms = aruco_pose.solve_joint(
        {i: corners[i] for i in ids}, obj, k
      )
      camera_t_printer = np.eye(4)
      camera_t_printer[:3, :3] = rot
      camera_t_printer[:3, 3] = tr
      if not rms <= rule.max_reprojection_px:  # also rejects NaN
        raise skill_interface.SkillError(
          VIEWING_RULE, f"joint reprojection {rms:.2f} px"
        )
      root_t_printer = _upright(root_t_camera @ camera_t_printer)
      result.joint_reprojection_px = rms
    result.root_t_printer.CopyFrom(_pose_proto(root_t_printer))
    logging.info(
      "printer at %s, yaw %.1f deg",
      np.round(root_t_printer[:3, 3], 4).tolist(),
      math.degrees(math.atan2(root_t_printer[1, 0], root_t_printer[0, 0])),
    )
  return result


class DetectArucoMarkers(skill_interface.Skill):
  """The camera is a ResolvedDependency parameter, not an equipment slot."""

  def get_footprint(self, request, context) -> footprint_pb2.Footprint:
    return footprint_pb2.Footprint(lock_the_universe=False)

  def preview(self, request, context):
    raise NotImplementedError("Detecting markers needs a live camera image")

  def execute(
    self,
    request: skill_interface.ExecuteRequest[pb.DetectArucoMarkersParams],
    context: skill_interface.ExecuteContext,
  ) -> pb.DetectArucoMarkersResult:
    params = request.params
    sensor = params.rgb_sensor or "rgb"
    if not params.HasField("camera"):
      raise skill_interface.SkillError(INVALID_INPUT, "camera is required")
    try:
      camera = cameras.Camera.create_from_resolved_dependency(
        params.camera, world_client=context.object_world
      )
      names = list(camera.sensor_names)
    except Exception as exc:  # pylint: disable=broad-exception-caught
      logging.error("camera connection failed: %s", exc)
      raise skill_interface.SkillError(
        CAPTURE_FAILED, f"camera connection failed: {exc}"
      ) from exc
    # An empty list means the camera could not be described; capture() then
    # reports the sensor itself.
    if names and sensor not in names:
      raise skill_interface.SkillError(
        INVALID_INPUT, f"the camera has no sensor {sensor!r} (has {names})"
      )
    try:
      # Only this sensor's image is transferred, not every sensor's.
      capture = camera.capture(sensor_names=[sensor])
      image = capture.sensor_images[sensor]
      k = np.asarray(image.intrinsic_matrix, dtype=np.float64)
      size = image.dimensions
      pose = camera.world_t_sensor(sensor)
      array = np.asarray(image.array)
    except Exception as exc:  # pylint: disable=broad-exception-caught
      logging.error("capture failed: %s", exc)
      raise skill_interface.SkillError(
        CAPTURE_FAILED, f"capture of {sensor!r} failed: {exc}"
      ) from exc
    if pose is None:
      raise skill_interface.SkillError(
        CAPTURE_FAILED, f"no world pose for sensor {sensor!r}"
      )
    return detect(array, k, pose.matrix4x4(), params, intrinsic_size=size)
