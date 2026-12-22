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

"""Draws models into a depth image and measures how well they agree.

Numpy and OpenCV only, no Intrinsic imports. Used by known_part_pose.py and
door_handle_pose.py.
"""

import dataclasses
import math

import cv2
import numpy as np

# A surface seen at a grazing angle has a small perpendicular distance to
# points far behind it; this share of the distance along the ray counts too.
GRAZING = 0.2


@dataclasses.dataclass(frozen=True)
class Agreement:
  """DepthView.grade's result; the pixels along drawn edges are left out."""

  # Agreeing pixels over all pixels with evidence: the model was drawn and
  # something was measured, or the thing was measured and no model is there.
  score: float
  coverage: float  # share of the model's visible surface with evidence
  explained: float  # share of the thing's points that lie on the model
  rms: float  # of the agreeing points' distances to the model, m
  mismatch: float  # largest patch of disagreement, as the camera sees it, m2


def box_triangles(size) -> np.ndarray:
  """The 12 triangles of a box centred on its origin."""
  hx, hy, hz = (s / 2 for s in size)
  quads = (
    ((-1, -1, -1), (-1, 1, -1), (1, 1, -1), (1, -1, -1)),
    ((-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)),
    ((-1, -1, -1), (1, -1, -1), (1, -1, 1), (-1, -1, 1)),
    ((-1, 1, -1), (-1, 1, 1), (1, 1, 1), (1, 1, -1)),
    ((-1, -1, -1), (-1, -1, 1), (-1, 1, 1), (-1, 1, -1)),
    ((1, -1, -1), (1, 1, -1), (1, 1, 1), (1, -1, 1)),
  )
  q = np.array(quads, dtype=np.float64) * (hx, hy, hz)
  return np.concatenate([q[:, [0, 1, 2]], q[:, [0, 2, 3]]])


def rot_z(angle: float) -> np.ndarray:
  c, s = math.cos(angle), math.sin(angle)
  return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def wrap_yaw(yaw: float, symmetry: int = 1) -> float:
  """yaw in [-180, 180) / symmetry degrees, as radians."""
  turn = 2 * math.pi / symmetry
  return (yaw + turn / 2) % turn - turn / 2


def median3(depth: np.ndarray) -> np.ndarray:
  """3 x 3 median of the valid (> 0) neighbours; invalid pixels stay 0."""
  h, w = depth.shape
  padded = np.pad(np.where(depth > 0, depth, np.inf), 1, constant_values=np.inf)
  stack = np.stack(
    [padded[i : i + h, j : j + w] for i in range(3) for j in range(3)], -1
  )
  count = np.isfinite(stack).sum(axis=-1)
  stack.sort(axis=-1)
  middle = np.maximum(count - 1, 0) // 2
  out = np.take_along_axis(stack, middle[..., None], axis=-1)[..., 0]
  return np.where((depth > 0) & (count >= 3), out, 0.0)


class DepthView:
  """The depth image on a pixel grid, with where its points are in a frame.

  Coordinates are kept as separate x, y, z arrays and rotated by hand: a
  matrix product of this size wakes up BLAS's threads, which costs more than
  it saves and much more on a busy computer.
  """

  def __init__(self, depth, k, frame_t_camera, stride=1):
    self.depth = depth[::stride, ::stride]
    self.shape = self.depth.shape
    self.k = k / stride
    self.k[2, 2] = 1.0
    self._k_inverse = np.linalg.inv(self.k)
    self.rotation = frame_t_camera[:3, :3]
    self.origin = frame_t_camera[:3, 3]
    v, u = np.mgrid[0 : self.shape[0], 0 : self.shape[1]]
    self.valid = self.depth > 0
    self.xyz = self.to_frame(u, v, self.depth)
    self._owner = np.zeros(self.depth.size, np.int64)

  def rays(self, u, v):
    """x and y of the pixels' rays, whose z is 1, in the camera's frame."""
    return (
      (u - self.k[0, 2]) / self.k[0, 0],
      (v - self.k[1, 2]) / self.k[1, 1],
    )

  def to_frame(self, u, v, depth) -> np.ndarray:
    """(3, ...) frame coordinates of the pixels' points at `depth`."""
    x, y = self.rays(u, v)
    return np.stack(
      [
        (r[0] * x + r[1] * y + r[2]) * depth + o
        for r, o in zip(self.rotation, self.origin, strict=True)
      ]
    )

  def draw(self, triangles: np.ndarray):
    """The nearest surface of `triangles` (in the frame) per pixel it covers.

    Returns (pixel index, depth, |normal . ray|, z in the frame).
    """
    tri = (triangles - self.origin) @ self.rotation
    tri = tri[tri[:, :, 2].min(axis=1) > 0.01]
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    normal = np.cross(b - a, c - a)
    length = np.linalg.norm(normal, axis=1)
    # The inverse of the matrix [a b c]: its product with a pixel's ray gives
    # the ray's weights on a, b and c, over the depth. A ray is linear in the
    # pixel, so each weight is too: weight = plane . (u, v, 1).
    planes = np.stack([np.cross(b, c), np.cross(c, a), np.cross(a, b)], 1)
    det = np.einsum("ij,ij->i", a, planes[:, 0])
    seen = np.abs(det) > 1e-6 * length  # not edge-on
    seen &= length > 1e-12
    planes[seen] /= det[seen, None, None]
    planes = planes @ self._k_inverse
    uv = tri[:, :, :2] / tri[:, :, 2:]
    uv = uv * (self.k[0, 0], self.k[1, 1]) + (self.k[0, 2], self.k[1, 2])
    h, w = self.shape
    lo = np.ceil(np.maximum(uv.min(axis=1), 0)).astype(np.int64)
    hi = np.floor(np.minimum(uv.max(axis=1), (w - 1, h - 1))).astype(np.int64)
    size = np.maximum(hi - lo + 1, 0)
    size[~seen] = 0
    # Every pixel of every triangle's bounding rectangle.
    count = size[:, 0] * size[:, 1]
    owner = np.repeat(np.arange(len(tri)), count)
    step = np.arange(len(owner)) - np.repeat(np.cumsum(count) - count, count)
    row, col = np.divmod(step, size[owner, 0])
    u, v = lo[owner, 0] + col, lo[owner, 1] + row
    inverse = np.zeros(len(owner))
    inside = np.ones(len(owner), bool)
    for corner in range(3):
      p = planes[:, corner]
      weight = p[owner, 0] * u + p[owner, 1] * v + p[owner, 2]
      inside &= weight >= -1e-9
      inverse += weight
    (inside,) = np.nonzero(inside)
    index = v[inside] * w + u[inside]
    # Far to near, so that the nearest is written last and stays.
    order = np.argsort(inverse[inside])
    index, inside = index[order], inside[order]
    rank = np.arange(len(index))
    self._owner[index] = rank
    top = self._owner[index] == rank
    index, inside = index[top], inside[top]
    depth, owner = 1.0 / inverse[inside], owner[inside]
    x, y = self.rays(u[inside], v[inside])
    unit = normal / np.maximum(length, 1e-12)[:, None]
    facing = np.abs(unit[owner, 0] * x + unit[owner, 1] * y + unit[owner, 2])
    up = self.rotation[2]
    height = (up[0] * x + up[1] * y + up[2]) * depth + self.origin[2]
    return index, depth, facing, height

  def grade(self, index, distance, evidence, visible, measured, tolerance):
    """How well what was drawn agrees with what was measured.

    Args:
      index: the pixels the model covers; the next three are per such pixel.
      distance: between the measured point and the model.
      evidence: the measurement says something about the model.
      visible: the pixel counts as the model's visible surface.
      measured: image of the pixels where the thing itself was measured.
      tolerance: the distance at which they still agree.
    """
    h, w = self.shape
    measured = measured.ravel()
    drawn = np.zeros(h * w, np.uint8)
    drawn[index] = 1
    kernel = np.ones((3, 3), np.uint8)
    inner = cv2.erode(
      drawn.reshape(h, w), kernel, borderType=cv2.BORDER_REPLICATE
    ).ravel()
    outer = cv2.dilate(drawn.reshape(h, w), kernel, iterations=2).ravel()
    inside = inner[index] > 0
    used = evidence & inside
    good = used & (distance <= tolerance)
    missed = measured & (outer == 0)
    explained = int(good.sum())
    lost = int(missed.sum())
    core = int((measured[index] & used).sum()) + lost
    # Noise is scattered; a wrong shape leaves a patch. The opening removes
    # what is less than 3 px wide.
    wrong = missed.astype(np.uint8)
    wrong[index[used & ~good]] = 1
    wrong = cv2.morphologyEx(wrong.reshape(h, w), cv2.MORPH_OPEN, kernel)
    _, _, stats, _ = cv2.connectedComponentsWithStats(wrong, connectivity=8)
    patch = int(stats[1:, cv2.CC_STAT_AREA].max(initial=0))
    near = self.depth.ravel()[measured]
    pixel = float(near.mean()) if near.size else 0.0
    pixel *= pixel / (self.k[0, 0] * self.k[1, 1])
    return Agreement(
      score=explained / max(int(used.sum()) + lost, 1),
      coverage=int(used.sum()) / max(int((visible & inside).sum()), 1),
      explained=int((measured[index] & good).sum()) / max(core, 1),
      rms=float(np.sqrt(np.mean(distance[good] ** 2))) if explained else 0.0,
      mismatch=patch * pixel,
    )

  def distances(self, index, depth, facing):
    """(signed gap along the ray, distance to the model) of drawn pixels."""
    gap = self.depth.ravel()[index] - depth
    return gap, np.abs(gap) * np.maximum(facing, GRAZING)


def descend(function, start, step, stop, allowed):
  """Compass search: tries +-step on each axis, halves it when none helps.

  allowed(pose) says whether a pose may be tried.
  """
  best = np.asarray(start, float)
  value = function(best)
  step = np.asarray(step, float)
  while np.any(step > stop):
    moved = best.copy()
    for axis in range(len(best)):
      for sign in (1, -1):
        trial = moved.copy()
        trial[axis] += sign * step[axis]
        if not allowed(trial):
          continue
        v = function(trial)
        if v < value:
          moved, value = trial, v
          break
    if np.array_equal(moved, best):
      step = step / 2
    else:
      best = moved
  return best, value
