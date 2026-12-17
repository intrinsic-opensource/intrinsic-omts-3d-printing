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

"""A synthetic depth renderer for the calibrate_scene tests and experiments.

Deliberately shares nothing with research/tools/calibrate_scene.py: its own
intrinsics (not the D415 sim's), and the camera axes are built from the
forward direction, not from rotation matrices and the optical-to-body
constant. World: z up, the table is z = 0, the wall is a plane (by default
x = wall_distance, facing the camera). The camera sits `height` above the
origin. Poses use the REP 103 body frame (x forward, y left, z up):

  forward = (cos(pitch) cos(yaw), cos(pitch) sin(yaw), -sin(pitch)),

yaw about z, pitch below the horizontal, then roll about forward (positive
roll turns the left axis towards up).
"""

import math

import numpy as np

# Intrinsics that are not any real camera's: fx != fy, off-centre principal
# point, 640 x 360.
WIDTH, HEIGHT = 640, 360
K = np.array([[467.0, 0.0, 325.0], [0.0, 470.0, 175.0], [0.0, 0.0, 1.0]])


def body_axes(pitch_deg: float, yaw_deg: float, roll_deg: float):
  """The body frame's (forward, left, up) in the world, as unit vectors."""
  p, y, r = (math.radians(a) for a in (pitch_deg, yaw_deg, roll_deg))
  forward = np.array(
    [math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), -math.sin(p)]
  )
  left0 = np.array([-math.sin(y), math.cos(y), 0.0])
  up0 = np.cross(forward, left0)
  left = math.cos(r) * left0 + math.sin(r) * up0
  up = -math.sin(r) * left0 + math.cos(r) * up0
  return forward, left, up


def render(
  pitch_deg: float,
  yaw_deg: float = 0.0,
  roll_deg: float = 0.0,
  height: float = 0.32,
  wall_distance: float = 0.45,
  wall_normal=(-1.0, 0.0, 0.0),
  slabs=(),
  patches=(),
  noise_m: float = 0.0,
  dropout: float = 0.0,
  seed: int = 1,
  k: np.ndarray = K,
  size: tuple[int, int] = (WIDTH, HEIGHT),
  has_wall: bool = True,
) -> np.ndarray:
  """A depth image (metres, 0 where nothing is seen) of the table and wall.

  Args:
    wall_normal: the wall's normal, pointing at the camera; the wall passes
      through (wall_distance, 0, 0).
    slabs: (x0, x1, y0, y1, top) boxes on the table, seen from above only.
    patches: (row0, row1, col0, col1, depth) rectangles of the image forced to
      a depth, as an occluder or a bad reading.
    noise_m: sigma of Gaussian noise added to the depth.
    dropout: share of pixels set to 0 (no reading) at random.
  """
  width, rows = size
  forward, left, up = body_axes(pitch_deg, yaw_deg, roll_deg)
  v, u = np.mgrid[0:rows, 0:width]
  # Pinhole rays, from the optical axes written in the body frame: right is
  # -left, down is -up, forward is forward.
  ray = (
    forward[None, None]
    + ((u - k[0, 2]) / k[0, 0])[..., None] * -left
    + ((v - k[1, 2]) / k[1, 1])[..., None] * -up
  )
  origin = np.array([0.0, 0.0, height])
  depth = np.full(u.shape, np.inf)

  def hit(t, ok=None):
    nonlocal depth
    good = np.isfinite(t) & (t > 0)
    if ok is not None:
      good &= ok
    depth = np.where(good & (t < depth), t, depth)

  with np.errstate(divide="ignore", invalid="ignore"):
    hit(-origin[2] / ray[..., 2])
    if has_wall:
      n = np.asarray(wall_normal, float)
      n = n / np.linalg.norm(n)
      point = np.array([wall_distance, 0.0, 0.0])
      hit(((point - origin) @ n) / (ray @ n))
    for x0, x1, y0, y1, top in slabs:
      t = (top - origin[2]) / ray[..., 2]
      x = origin[0] + t * ray[..., 0]
      y = origin[1] + t * ray[..., 1]
      hit(t, (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1))
  # The rays have a component of exactly 1 along `forward` (the other two are
  # perpendicular to it), so t is the depth along the optical axis.
  depth = np.where(np.isfinite(depth), depth, 0.0)
  for r0, r1, c0, c1, d in patches:
    depth[r0:r1, c0:c1] = d
  rng = np.random.default_rng(seed)
  if noise_m:
    depth = np.where(depth > 0, depth + rng.normal(0, noise_m, depth.shape), 0)
  if dropout:
    depth[rng.random(depth.shape) < dropout] = 0.0
  return depth
