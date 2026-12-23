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

"""Where the printer door's handle is, and so the door angle, from one depth
image.

Numpy and OpenCV only, no Intrinsic imports. The handle is the part of design G
(src/core/door.py) beyond the pane's free edge: two arms and a bar that turns
about its own axis. It moves on a known circle about the hinge, so the unknown
is mostly one number, the door angle theta. Every angle of the search is drawn
into the depth image; the best ones are then moved freely by a few millimetres
and degrees (the printer's pose in the world is not exact) and the bar is
turned, until the drawn and the measured depth agree.

The pane, the rail and the marker plate are not drawn and not counted: the
pane is clear and may give no depth, and the rail is behind it. What tells the
handle from a wall is the box around it (CLEAR): nothing else may be measured
in it, neither between the arms and the bar nor around them.

Frame: the printer's base_link, which must be upright (z up).
"""

import dataclasses
import enum
import math

import numpy as np

from skills.perception.depth_view import (
  Agreement,
  DepthView,
  box_triangles,
  descend,
  median3,
  rot_z,
  wrap_yaw,
)
from src.core import door


class Failure(enum.Enum):
  """Why there is no door angle."""

  NOT_FOUND = "not found"
  AMBIGUOUS = "ambiguous"


class HandleError(Exception):
  """No door angle can be given. `fits` holds what was tried, for the log."""

  def __init__(self, failure: Failure, message: str, fits=()):
    super().__init__(message)
    self.failure = failure
    self.fits = tuple(fits)


@dataclasses.dataclass(frozen=True)
class Search:
  """Degrees and metres."""

  min_theta: float = 75.0
  max_theta: float = door.THETA_MAX_DEG
  min_score: float = 0.8
  min_coverage: float = 0.4
  max_arc_error: float = 0.015


@dataclasses.dataclass(frozen=True)
class HandleFit:
  """The handle at one of its best places."""

  theta: float  # door angle, deg: where the bar is on its circle
  printer_t_bar: np.ndarray  # x along the 40 mm side, z along the axis
  bar_turn: float  # crank_pivot, rad, within half a turn
  radial_error: float  # of the bar axis from the circle, outward, m
  height_error: float  # m, up
  score: float
  coverage: float  # measured share of the visible surface
  agreement: Agreement
  points: int  # measured on the handle


# In front of the pane's free edge and the rail's lip, by this much.
_EDGE_GAP = 0.006
_ARM_END = door.HANDLE_BLOCK_X[0] - _EDGE_GAP - door.KNOB_POS[0]
_ARM_START = door.HANDLE_ARM_X_END - door.KNOB_POS[0]
# The box, about the bar's centre in the door's axes, that holds nothing but
# the handle: (least, greatest) x, y, z.
CLEAR = np.array(
  [
    (-0.045, _ARM_END),
    (-0.035, 0.035),
    (-door.HANDLE_ARM_DZ_M - 0.03, door.HANDLE_ARM_DZ_M + 0.03),
  ]
)
# Coarse search: steps in theta, headings of the bar.
_THETA_STEP = 1.0
_BAR_STEPS = 4
_COARSE_CLIP = 0.020
_FINE_CLIP = 0.006
# Angles further apart than this are different answers, deg.
MODE_THETA = 5.0
_MODES = 3
MIN_MARGIN = 0.1
# Share of the handle that must be inside the image to try an angle.
_MIN_IN_VIEW = 0.5
MIN_POINTS = 300
# Largest patch of disagreement, m2 (known_part_pose.Search.max_mismatch).
MAX_MISMATCH = 8e-5
# The door's heading may differ from what the bar's place gives, rad.
_MAX_TWIST = math.radians(4.0)


def _tolerance(distance: float) -> float:
  """Depth noise grows with the square of the distance."""
  return float(np.clip(0.006 * distance**2, 0.0025, 0.0045))


def _arms() -> np.ndarray:
  """The arms' triangles about the bar's centre, in the door's axes."""
  y0, y1 = (y - door.HANDLE_PLANE_Y for y in door.HANDLE_ARM_Y)
  size = (_ARM_END - _ARM_START, y1 - y0, door.HANDLE_ARM_T_M)
  arm = box_triangles(size)
  x, y = (_ARM_START + _ARM_END) / 2, (y0 + y1) / 2
  dz = door.HANDLE_ARM_DZ_M
  return np.concatenate([arm + (x, y, dz), arm + (x, y, -dz)])


_ARMS = _arms()
_BAR = box_triangles(
  (door.HANDLE_BAR_LONG_M, door.HANDLE_BAR_THIN_M, door.HANDLE_BAR_LENGTH_M)
)


def _place(pose):
  """(bar centre, door heading, bar heading) in the printer's frame.

  pose: theta (deg), outward and upward error (m), twist of the door against
  the circle (rad), the bar's turn on the door (rad).
  """
  theta, out, up, twist, turn = pose
  centre = np.array(door.knob_in_printer(theta))
  arm = centre[:2] - door.HINGE_IN_PRINTER[:2]
  centre[:2] += out * arm / np.linalg.norm(arm)
  centre[2] += up
  heading = twist - math.radians(theta)
  return centre, heading, heading + turn


class _HandleView(DepthView):
  """The depth image in the printer's frame, near the handle's circle."""

  def __init__(self, depth, k, printer_t_camera, stride):
    super().__init__(depth, k, printer_t_camera, stride)
    x, y, z = self.xyz
    hinge = door.HINGE_IN_PRINTER
    radius = math.hypot(*door.KNOB_POS[:2])
    off = np.abs(np.hypot(x - hinge[0], y - hinge[1]) - radius)
    near = self.valid & (off < 0.12)
    near &= np.abs(z - hinge[2] - door.KNOB_POS[2]) < CLEAR[2, 1] + 0.03
    self.near = np.flatnonzero(near)
    self.near_xyz = self.xyz.reshape(3, -1)[:, self.near]

  def in_clear(self, centre, heading) -> np.ndarray:
    """Image of the pixels measured in the handle's box."""
    x, y, z = self.near_xyz
    x, y, z = x - centre[0], y - centre[1], z - centre[2]
    c, s = math.cos(heading), math.sin(heading)
    ok = np.abs(z) <= CLEAR[2, 1]
    for value, (least, most) in (
      (c * x + s * y, CLEAR[0]),
      (c * y - s * x, CLEAR[1]),
    ):
      ok &= (value >= least) & (value <= most)
    out = np.zeros(self.depth.size, bool)
    out[self.near[ok]] = True
    return out

  def in_view(self, centre, heading) -> float:
    """Share of the handle's corners that are inside the image."""
    points = np.concatenate([_ARMS, _BAR]).reshape(-1, 3) @ rot_z(heading).T
    cam = (points + centre - self.origin) @ self.rotation
    front = cam[:, 2] > 0.05
    z = np.where(front, cam[:, 2], 1.0)
    u = cam[:, 0] / z * self.k[0, 0] + self.k[0, 2]
    v = cam[:, 1] / z * self.k[1, 1] + self.k[1, 2]
    h, w = self.shape
    return float((front & (u >= 0) & (u < w) & (v >= 0) & (v < h)).mean())

  def compare(self, pose, tolerance):
    """(pixel, distance, evidence, image of what was measured there)."""
    centre, heading, bar = _place(pose)
    triangles = np.concatenate([_ARMS @ rot_z(heading).T, _BAR @ rot_z(bar).T])
    index, depth, facing, _ = self.draw(triangles + centre)
    gap, distance = self.distances(index, depth, facing)
    measured = self.in_clear(centre, heading)
    hidden = (gap < 0) & (distance > tolerance) & ~measured[index]
    evidence = self.valid.ravel()[index] & ~hidden
    return index, distance, evidence, measured

  def cost(self, pose, tolerance, clip) -> float:
    """Share of the drawn handle that was not found, plus what is in the way.

    A pixel without evidence counts as not found here (not in the score): an
    angle is worth something only if the handle was seen there.
    """
    index, distance, evidence, measured = self.compare(pose, tolerance)
    if not len(index):
      return 2.0
    off = np.minimum(distance[evidence] / clip, 1.0)
    missing = len(index) - int(evidence.sum())
    others = int(measured.sum()) - int(measured[index].sum())
    return float((off @ off + missing + others) / len(index))


def _refined(view, pose, tolerance, clip, step, stop, limit):
  def allowed(p):
    return max(abs(p[1]), abs(p[2])) <= limit and abs(p[3]) <= _MAX_TWIST

  return descend(
    lambda p: view.cost(p, tolerance, clip), pose, step, stop, allowed
  )


def _fit(view: _HandleView, pose, tolerance) -> HandleFit:
  index, distance, evidence, measured = view.compare(pose, tolerance)
  agreement = view.grade(
    index,
    distance,
    evidence,
    np.ones(len(index), bool),
    measured,
    tolerance,
  )
  centre, heading, bar = _place(pose)
  printer_t_bar = np.eye(4)
  # The bar looks the same after half a turn: keep crank_pivot in +-90 deg.
  turn = wrap_yaw(bar + math.radians(pose[0]), 2)
  printer_t_bar[:3, :3] = rot_z(turn - math.radians(pose[0]))
  printer_t_bar[:3, 3] = centre
  return HandleFit(
    theta=float(pose[0]),
    printer_t_bar=printer_t_bar,
    bar_turn=turn,
    radial_error=float(pose[1]),
    height_error=float(pose[2]),
    score=agreement.score,
    coverage=agreement.coverage * view.in_view(centre, heading),
    agreement=agreement,
    points=int(measured.sum()),
  )


def _describe(fits) -> str:
  return ", ".join(
    f"{f.theta:.0f} deg {f.score:.2f} (depth on {f.coverage:.0%} of it)"
    for f in fits
  )


def locate(
  depth: np.ndarray,
  k: np.ndarray,
  printer_t_camera: np.ndarray,
  search: Search = Search(),
) -> tuple[HandleFit, ...]:
  """The handle's places, best first; HandleError when it is not certain.

  Args:
    depth: depth image along the optical axis, metres; 0, negative or
      non-finite where there is none.
    k: the image's 3 x 3 intrinsic matrix (no lens distortion).
    printer_t_camera: the optical frame (z forward, x right, y down) in the
      printer's base_link frame.
    search: the angles to try and what to accept.
  """
  depth = np.asarray(depth, np.float64)
  depth = median3(np.where(np.isfinite(depth) & (depth > 0), depth, 0.0))
  k = np.asarray(k, np.float64)
  coarse, middle, fine = (
    _HandleView(depth, k, printer_t_camera, stride) for stride in (4, 2, 1)
  )
  count = int(math.ceil((search.max_theta - search.min_theta) / _THETA_STEP))
  thetas = np.linspace(search.min_theta, search.max_theta, count + 1)
  costs = np.full(len(thetas), np.inf)
  turns = np.zeros(len(thetas))
  for i, theta in enumerate(thetas):
    centre, heading, _ = _place((theta, 0.0, 0.0, 0.0, 0.0))
    if coarse.in_view(centre, heading) < _MIN_IN_VIEW:
      continue
    if coarse.in_clear(centre, heading).sum() < MIN_POINTS / 4 / 16:
      continue  # nothing there
    distance = float(np.linalg.norm(centre - coarse.origin))
    for turn in np.arange(_BAR_STEPS) * math.pi / _BAR_STEPS:
      cost = coarse.cost(
        (theta, 0.0, 0.0, 0.0, turn), _tolerance(distance), _COARSE_CLIP
      )
      if cost < costs[i]:
        costs[i], turns[i] = cost, turn
  if not np.isfinite(costs).any():
    raise HandleError(
      Failure.NOT_FOUND,
      f"nothing was measured where the handle would be between"
      f" {search.min_theta:.0f} and {search.max_theta:.0f} deg",
    )
  starts = []
  for i in np.argsort(costs):
    if not np.isfinite(costs[i]) or len(starts) == _MODES:
      break
    if all(abs(thetas[i] - thetas[j]) >= MODE_THETA for j in starts):
      starts.append(i)
  found = []
  for i in starts:
    pose = np.array([thetas[i], 0.0, 0.0, 0.0, turns[i]])
    centre, _, _ = _place(pose)
    tolerance = _tolerance(float(np.linalg.norm(centre - coarse.origin)))
    pose, _ = _refined(
      coarse,
      pose,
      tolerance,
      _COARSE_CLIP,
      (0.5, 0.004, 0.004, math.radians(1.5), math.radians(20)),
      (0.2, 0.002, 0.002, math.radians(0.7), math.radians(8)),
      search.max_arc_error,
    )
    # The bar's heading: the coarse steps may have missed its best turn.
    turns_tried = pose[4] + np.arange(12) * math.pi / 12
    pose[4] = min(
      turns_tried,
      key=lambda t, p=pose, tol=tolerance: middle.cost(
        (*p[:4], t), tol, _FINE_CLIP
      ),
    )
    pose, cost = _refined(
      middle,
      pose,
      tolerance,
      _FINE_CLIP,
      (0.3, 0.002, 0.002, math.radians(1), math.radians(6)),
      (0.05, 0.0004, 0.0004, math.radians(0.2), math.radians(1)),
      search.max_arc_error,
    )
    found.append((cost, pose, tolerance))
  found.sort(key=lambda f: f[0])
  cost, pose, tolerance = found[0]
  pose, cost = _refined(
    fine,
    pose,
    tolerance,
    _FINE_CLIP,
    (0.06, 0.0005, 0.0005, math.radians(0.3), math.radians(2)),
    (0.01, 0.0001, 0.0001, math.radians(0.05), math.radians(0.4)),
    search.max_arc_error,
  )
  found[0] = (cost, pose, tolerance)
  fits = [_fit(fine, pose, tolerance) for _, pose, tolerance in found]
  best = fits[0]
  others = [f for f in fits[1:] if abs(f.theta - best.theta) >= MODE_THETA]
  fits = (best, *sorted(others, key=lambda f: -f.score))
  if (
    best.score < search.min_score
    or best.coverage < search.min_coverage
    or best.points < MIN_POINTS
    or best.agreement.mismatch > MAX_MISMATCH
  ):
    raise HandleError(
      Failure.NOT_FOUND,
      f"no door angle between {search.min_theta:.0f} and"
      f" {search.max_theta:.0f} deg fits (a score of {search.min_score:.2f}"
      f" and depth on {search.min_coverage:.0%} are needed): {_describe(fits)};"
      f" {best.points} points, mismatch"
      f" {best.agreement.mismatch * 1e6:.0f} mm2",
      fits,
    )
  rivals = [f for f in fits[1:] if f.coverage >= search.min_coverage]
  if rivals and best.score - rivals[0].score < MIN_MARGIN:
    raise HandleError(
      Failure.AMBIGUOUS, f"two door angles fit: {_describe(fits)}", fits
    )
  return fits
