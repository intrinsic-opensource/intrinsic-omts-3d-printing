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

"""Pose maths for estimate_box and calibration_to_scene.

Pure numpy, no `intrinsic.*`. Conventions: a rotation matrix `a_R_b` maps
coordinates in frame b to frame a. The camera frame is the optical frame (x
right, y down, z forward); the table frame is calibrate_scene's (origin on the
table under the camera, z up, x towards the wall). An object's own axes are its
mesh axes; for the perception boxes and the test cuboids, z is the height.
"""

import math

import numpy as np


def quaternion_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
  """The rotation matrix of a quaternion (x, y, z, w); normalised first."""
  n = math.sqrt(x * x + y * y + z * z + w * w)
  if n < 1e-12:
    raise ValueError("zero quaternion")
  x, y, z, w = x / n, y / n, z / n, w / n
  return np.array(
    [
      [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
  )


def yaw_quaternion(yaw_deg: float) -> tuple[float, float, float, float]:
  """(x, y, z, w) of a rotation about z."""
  half = math.radians(yaw_deg) / 2
  return (0.0, 0.0, math.sin(half), math.cos(half))


def wrap(angle_deg: float, period_deg: float) -> float:
  """`angle_deg` in [0, period_deg)."""
  return angle_deg % period_deg


def camera_axis_azimuth_deg(cam_r_obj: np.ndarray, axis: int = 0) -> float:
  """The angle of an object axis in the camera's x-z plane, from the optical
  axis towards +x (right), in [0, 360). NOT a heading about the table normal:
  it is only that when the camera looks straight along the table; for a
  camera pitched by p it is off by up to a few degrees (4 deg at 30 deg)."""
  a = cam_r_obj[:, axis]
  return math.degrees(math.atan2(a[0], a[2])) % 360.0


def heading_deg(
  table_r_obj: np.ndarray, symmetry: int = 1, axis: int = 0
) -> float:
  """The heading of an object axis about the table normal (z): the angle of its
  projection on the table from the table's x axis, counter-clockwise seen from
  above, in [0, 360 / symmetry). `symmetry` is the object's rotational
  symmetry about z (1: none, 2: a box with unequal sides, 4: a cube)."""
  if symmetry < 1:
    raise ValueError("symmetry must be at least 1")
  a = table_r_obj[:, axis]
  return wrap(math.degrees(math.atan2(a[1], a[0])), 360.0 / symmetry)


def tilt_deg(table_r_obj: np.ndarray, axis: int = 2) -> float:
  """The angle between an object axis (default its z) and the table normal."""
  return math.degrees(math.acos(max(-1.0, min(1.0, table_r_obj[2, axis]))))


def angle_between_deg(a: np.ndarray, b: np.ndarray) -> float:
  """The angle of the rotation taking rotation matrix a to b."""
  cos = (np.trace(a.T @ b) - 1.0) / 2.0
  return math.degrees(math.acos(max(-1.0, min(1.0, cos))))


def rotation_z(degrees: float) -> np.ndarray:
  """The rotation matrix of `degrees` about z."""
  c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
  return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def nearest_symmetric(
  rotation: np.ndarray, reference: np.ndarray, symmetry: int = 1
) -> np.ndarray:
  """Of the `symmetry` equivalent copies of `rotation` (turned about the
  object's own z by k 360 / symmetry), the one nearest `reference`. A pose
  estimator may return any copy for a symmetric object (a cube at 47.6 and
  -42.1 deg is the same cube)."""
  if symmetry < 1:
    raise ValueError("symmetry must be at least 1")
  copies = [
    rotation @ rotation_z(k * 360.0 / symmetry) for k in range(symmetry)
  ]
  return min(copies, key=lambda c: angle_between_deg(reference, c))


def symmetric_angle_deg(
  a: np.ndarray, b: np.ndarray, symmetry: int = 1
) -> float:
  """The angle between rotations a and b, up to the object's symmetry about its
  z: the smallest over b's equivalent copies."""
  return angle_between_deg(a, nearest_symmetric(b, a, symmetry))


def mean_rotation(rotations: list[np.ndarray]) -> np.ndarray:
  """The chordal mean of rotation matrices (projection of their sum)."""
  u, _, vt = np.linalg.svd(np.sum(rotations, axis=0))
  return u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt


def circular_stats_deg(angles_deg, period_deg: float = 360.0):
  """(mean, max deviation from the mean) of angles with the given period."""
  scale = 2 * math.pi / period_deg
  theta = np.asarray(angles_deg, float) * scale
  mean = math.atan2(np.sin(theta).mean(), np.cos(theta).mean())
  deviation = (theta - mean + math.pi) % (2 * math.pi) - math.pi
  return (mean / scale) % period_deg, float(np.abs(deviation).max() / scale)


def pose_statistics(
  rotations: list[np.ndarray],
  translations: list[np.ndarray],
  symmetry: int = 1,
) -> dict:
  """Mean and spread of repeated estimates of the same pose: the mean
  translation, the per-axis standard deviation and range (metres), the mean
  rotation, and the largest rotation between any two estimates (degrees).

  `symmetry` is the object's rotational symmetry about its z: each estimate is
  first turned to its copy nearest the first estimate (nearest_symmetric), so
  that the mean and the largest rotation are not those of different copies."""
  if not rotations or len(rotations) != len(translations):
    raise ValueError(
      "need at least one pose, and as many rotations as positions"
    )
  rotations = [nearest_symmetric(r, rotations[0], symmetry) for r in rotations]
  t = np.asarray(translations, float)
  largest = max(
    (
      symmetric_angle_deg(a, b, symmetry)
      for i, a in enumerate(rotations)
      for b in rotations[i + 1 :]
    ),
    default=0.0,
  )
  return {
    "count": len(rotations),
    "mean_translation": t.mean(axis=0).tolist(),
    "std_translation": t.std(axis=0).tolist(),
    "range_translation": (t.max(axis=0) - t.min(axis=0)).tolist(),
    "mean_rotation": mean_rotation(rotations).tolist(),
    "max_pairwise_rotation_deg": largest,
  }


# body = _BODY_FROM_OPTICAL @ optical: the optical frame (x right, y down, z
# forward) in the REP 103 body frame (x forward, y left, z up). Same matrix as
# calibrate_scene's; box_pose is independent of it so that both can be tested
# against synthetic data without sharing a constant.
_BODY_FROM_OPTICAL = np.array(
  [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]
)


def matrix_quaternion(r: np.ndarray) -> tuple[float, float, float, float]:
  """(x, y, z, w), w >= 0, of a rotation matrix."""
  trace = r[0, 0] + r[1, 1] + r[2, 2]
  if trace > 0:
    s = 2 * math.sqrt(trace + 1.0)
    x, y, z, w = (
      (r[2, 1] - r[1, 2]) / s,
      (r[0, 2] - r[2, 0]) / s,
      (r[1, 0] - r[0, 1]) / s,
      s / 4,
    )
  elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
    s = 2 * math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
    x, y, z, w = (
      s / 4,
      (r[0, 1] + r[1, 0]) / s,
      (r[0, 2] + r[2, 0]) / s,
      (r[2, 1] - r[1, 2]) / s,
    )
  elif r[1, 1] > r[2, 2]:
    s = 2 * math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
    x, y, z, w = (
      (r[0, 1] + r[1, 0]) / s,
      s / 4,
      (r[1, 2] + r[2, 1]) / s,
      (r[0, 2] - r[2, 0]) / s,
    )
  else:
    s = 2 * math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
    x, y, z, w = (
      (r[0, 2] + r[2, 0]) / s,
      (r[1, 2] + r[2, 1]) / s,
      s / 4,
      (r[1, 0] - r[0, 1]) / s,
    )
  if w < 0:
    x, y, z, w = -x, -y, -z, -w
  return (float(x), float(y), float(z), float(w))


def table_from_optical(calibration: dict) -> tuple[np.ndarray, np.ndarray]:
  """(rotation, translation) of the camera's optical frame in the table frame,
  from a calibrate_scene JSON. Reads `world_t_camera_optical`; a file from
  before schema 2 has only `world_t_camera_link` (the body frame), which is
  converted."""
  if "world_t_camera_optical" in calibration:
    pose = calibration["world_t_camera_optical"]
    rotation = np.asarray(pose["rotation_matrix"], float)
  elif "world_t_camera_link" in calibration:
    pose = calibration["world_t_camera_link"]
    rotation = np.asarray(pose["rotation_matrix"], float) @ _BODY_FROM_OPTICAL
  else:
    raise ValueError(
      "not a calibrate_scene JSON: no world_t_camera_optical (or "
      "world_t_camera_link)"
    )
  if rotation.shape != (3, 3):
    raise ValueError("rotation_matrix must be 3 x 3")
  return rotation, np.asarray(pose["translation"], float)
