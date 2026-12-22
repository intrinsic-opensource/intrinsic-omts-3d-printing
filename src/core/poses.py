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


"""Rigid poses as plain tuples (math only).

A pose is (position, quaternion): (x, y, z) in metres and (x, y, z, w), the form
`src/core/drop_off.py` and `src/core/outfeed.py` use.
"""

import math

Vec = tuple[float, float, float]
Quat = tuple[float, float, float, float]
Pose = tuple[Vec, Quat]


def is_finite(pose: Pose) -> bool:
  """Whether every number of `pose` is finite."""
  return all(math.isfinite(v) for part in pose for v in part)


def quat_multiply(a: Quat, b: Quat) -> Quat:
  ax, ay, az, aw = a
  bx, by, bz, bw = b
  return (
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  )


def rotate(q: Quat, v: Vec) -> Vec:
  """`v` turned by the unit quaternion `q`."""
  x, y, z, _ = quat_multiply(
    quat_multiply(q, (*v, 0.0)), (-q[0], -q[1], -q[2], q[3])
  )
  return (x, y, z)


def compose(a: Pose, b: Pose) -> Pose:
  """a_t_c for a_t_b and b_t_c, with a unit quaternion."""
  p = rotate(a[1], b[0])
  q = quat_multiply(a[1], b[1])
  norm = math.sqrt(sum(v * v for v in q))
  return (
    (a[0][0] + p[0], a[0][1] + p[1], a[0][2] + p[2]),
    (q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm),
  )


def inverse(a: Pose) -> Pose:
  """b_t_a for a_t_b."""
  x, y, z, w = a[1]
  q = (-x, -y, -z, w)
  p = rotate(q, a[0])
  return ((-p[0], -p[1], -p[2]), q)


def yaw_pose(x: float, y: float, z: float, yaw_degrees: float) -> Pose:
  """A pose turned about the vertical only."""
  half = math.radians(yaw_degrees) / 2
  return ((x, y, z), (0.0, 0.0, math.sin(half), math.cos(half)))


def yaw_degrees(q: Quat) -> float:
  """The heading of a pose's x axis, in (-180, 180]."""
  x, y, z, w = q
  return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def tilt_degrees(q: Quat) -> float:
  """How far a pose's z axis leans from the vertical, in [0, 180]."""
  z = rotate(q, (0.0, 0.0, 1.0))[2]
  return math.degrees(math.acos(max(-1.0, min(1.0, z))))


def rotation_degrees(a: Quat, b: Quat) -> float:
  """The angle between two orientations, in [0, 180]."""
  x, y, z, w = quat_multiply((-a[0], -a[1], -a[2], a[3]), b)
  return math.degrees(2 * math.atan2(math.hypot(x, y, z), abs(w)))


def angle_difference(a: float, b: float, period: float = 360.0) -> float:
  """a - b in degrees, wrapped to half a `period` either side of 0."""
  return (a - b + period / 2) % period - period / 2


def distance(a: Vec, b: Vec) -> float:
  return math.dist(a, b)
