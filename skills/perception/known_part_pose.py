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

"""Which known part stands on a plane, and where, from one depth image.

Numpy and OpenCV only, no Intrinsic imports, so the skill, host tools and
hermetic tests can share it.

Analysis by synthesis. The support plane (the printer's bed) is known to a few
millimetres: its real offset and tilt are fitted from the bed's own points.
What rises above it is the part. Each candidate is drawn into the same camera
(so self-occlusion is exact) and moved over the plane (x, y, yaw, and a few
millimetres up, see Search.max_standoff) until the drawn and the measured depth
agree. A pixel then is one of:

  explained    the model is drawn here and the measured surface is on it
  contradicted the model is drawn here and the camera measured something else
  unexplained  the part was measured here and the model is not drawn
  unknown      no depth, or something in front of the part: no evidence

score = explained / (explained + contradicted + unexplained), which is 1 only
if the model covers all that was measured AND all of the model that should be
visible was measured. The pixels along the drawn edges are left out of it,
because depth there is torn.

Frames: `plane` is the given support frame (origin on the plane, z up), `bed`
is the fitted one (same origin and heading, moved along z and tilted).
"""

import dataclasses
import enum
import math

import cv2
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


class Failure(enum.Enum):
  """Why there is no pose."""

  PLANE_NOT_SEEN = "plane not seen"
  NO_OBJECT = "no object"
  NO_FIT = "no candidate fits"
  AMBIGUOUS = "ambiguous"
  SEVERAL_OBJECTS = "several objects"


class LocateError(Exception):
  """No pose can be given. `fits` holds what was tried, for the log."""

  def __init__(self, failure: Failure, message: str, fits=()):
    super().__init__(message)
    self.failure = failure
    self.fits = tuple(fits)


@dataclasses.dataclass(frozen=True)
class Part:
  """A candidate: triangles (n, 3, 3) in its own frame, metres.

  rests: the rotations bed_R_part it can stand in (yaw 0). yaw_symmetry: the
  number of turns about the bed's normal, over 360 deg, that look the same.
  """

  name: str
  triangles: np.ndarray
  rests: tuple[np.ndarray, ...] = (np.eye(3),)
  yaw_symmetry: int = 1


@dataclasses.dataclass(frozen=True)
class Search:
  """Where to look, in the plane frame (metres, radians), and what to accept."""

  half_x: float
  half_y: float
  min_height: float = 0.004
  max_height: float = 0.12
  # The plane's own offset is fitted up to this far from the given plane.
  plane_tolerance: float = 0.008
  # How far above the fitted plane the part may stand. In the simulation the
  # parts rest on the bed's collision shape, 2 to 3 mm above what is seen.
  max_standoff: float = 0.004
  # Where the part should be: (x, y) within prior_radius, and, if
  # prior_yaw_tolerance > 0, its yaw within that. None: anywhere.
  prior_xy: tuple[float, float] | None = None
  prior_radius: float = 0.0
  prior_yaw: float = 0.0
  prior_yaw_tolerance: float = 0.0
  min_score: float = 0.85
  min_margin: float = 0.10
  # Largest patch of disagreement, as the camera sees it, m2.
  max_mismatch: float = 4e-5
  # Least share of the part's drawn surface that must have been measured.
  min_coverage: float = 0.4


@dataclasses.dataclass(frozen=True)
class Fit:
  """One candidate at its best pose."""

  name: str
  plane_t_part: np.ndarray
  score: float  # the agreement's, or 0 if it is not where the prior says
  agreement: Agreement
  yaw: float  # about the bed's normal, within the part's symmetry
  standoff: float  # of the part's lowest point above the fitted plane, m
  # Least rise of the cost for a nudge of NUDGE m or NUDGE_YAW rad.
  firmness: float


@dataclasses.dataclass(frozen=True)
class Located:
  """The accepted candidate, and the others, best first."""

  fits: tuple[Fit, ...]
  points: int
  plane_offset: float  # of the fitted plane at the plane frame's origin, m
  plane_tilt: float  # rad
  depth_sigma: float  # noise of the depth, from the plane's points, m

  @property
  def best(self) -> Fit:
    return self.fits[0]


# The perpendicular distance between a measured point and the model at which
# they still agree: MIN_TOLERANCE, or more in a noisy image.
MIN_TOLERANCE = 0.0025
MAX_TOLERANCE = 0.0045
TOLERANCE_SIGMAS = 2.5
# Distances beyond this count as a full mismatch while moving the model.
CLIP = 0.006
# Less visible surface than this (m2) is noise or crumbs, not an object.
MIN_OBJECT_AREA = 6e-5
MIN_PLANE_POINTS = 500
# Share of the search region that must be seen to call it empty.
MIN_EMPTY_VIEW = 0.6
MAX_TILT = math.radians(2.0)
# The fitted plane may come out this much too high under the part.
MIN_STANDOFF = -0.002
# Two poses of one part further apart than this are different answers.
MODE_YAW = math.radians(20.0)
MODE_DISTANCE = 0.010
FINE_PIXELS = 3000
# The pose must be pinned down: moving the part this much must cost at least
# MIN_FIRMNESS (a share of the part's pixels, see _View.cost). An unseen end
# of a long block gave 0.0001; seen parts gave 0.002 or more, also with noisy
# and torn depth (tests/unit/test_locate_known_part.py, the benchmark).
NUDGE = 0.003
NUDGE_YAW = math.radians(3)
MIN_FIRMNESS = 0.001
_NUDGES = [
  (
    sign * NUDGE * (axis == 0),
    sign * NUDGE * (axis == 1),
    sign * NUDGE_YAW * (axis == 2),
    0.0,
  )
  for axis in range(3)
  for sign in (1, -1)
]
LOST_COST = 0.25
_SIZE_LIMIT = 4000  # triangles


def box_part(name: str, size, rests=None) -> Part:
  """A box candidate; its yaw symmetry is that of its least symmetric rest."""
  rests = tuple(rests or (np.eye(3),))
  symmetry = 4
  for r in rests:
    across = np.abs(r @ np.diag(size)).sum(axis=1)
    if abs(across[0] - across[1]) > 1e-4:
      symmetry = 2
  return Part(name, box_triangles(size), rests, symmetry)


def stl_triangles(data: bytes) -> np.ndarray:
  """Triangles of a binary STL; raises ValueError if it is not one."""
  if len(data) < 84:
    raise ValueError("not a binary STL")
  n = int(np.frombuffer(data, "<u4", 1, 80)[0])
  if n == 0 or len(data) != 84 + 50 * n:
    raise ValueError("not a binary STL")
  rows = np.frombuffer(data, np.uint8, 50 * n, 84).reshape(n, 50)
  floats = np.frombuffer(rows[:, 12:48].tobytes(), "<f4")
  return floats.reshape(n, 3, 3).astype(np.float64)


def check_triangles(triangles: np.ndarray) -> None:
  """ValueError unless the mesh is usable: finite, part-sized, not huge."""
  if triangles.ndim != 3 or triangles.shape[1:] != (3, 3) or not triangles.size:
    raise ValueError("the mesh has no triangles")
  if not np.all(np.isfinite(triangles)):
    raise ValueError("the mesh has non-finite vertices")
  if len(triangles) > _SIZE_LIMIT:
    raise ValueError(
      f"the mesh has {len(triangles)} triangles (at most {_SIZE_LIMIT}):"
      " simplify it"
    )
  size = np.ptp(triangles.reshape(-1, 3), axis=0)
  if not (size.max() <= 0.5 and np.sort(size)[1] >= 0.002):
    raise ValueError(
      f"the mesh measures {np.round(size, 4).tolist()} m: is it in metres?"
    )


class _View(DepthView):
  """A DepthView in the bed's frame that knows which pixels are the part."""

  def set_object(self, mask: np.ndarray, low: float, high: float):
    """mask: the part's pixels. low, high: the heights that count."""
    self.object = mask
    self.count = max(int(mask.sum()), 1)
    self.low, self.high = low, high

  def compare(self, triangles: np.ndarray, tolerance: float):
    """(pixel, distance, part measured here, evidence, in the height band)."""
    index, depth, facing, height = self.draw(triangles)
    gap, distance = self.distances(index, depth, facing)
    part = self.object.ravel()[index]
    band = (height >= self.low) & (height <= self.high)
    # Something nearer that is not the part: the gripper, the door.
    hidden = (gap < 0) & (distance > tolerance) & ~part
    evidence = self.valid.ravel()[index] & ~hidden & band
    return index, distance, part, evidence, band

  def cost(self, triangles: np.ndarray, tolerance: float) -> float:
    """Contradicted and unexplained pixels per pixel of the part."""
    _, distance, part, evidence, _ = self.compare(triangles, tolerance)
    off = np.minimum(distance[evidence] / CLIP, 1.0)
    return float((off @ off + self.count - part.sum()) / self.count)

  def score(self, triangles: np.ndarray, tolerance: float) -> Agreement:
    index, distance, _, evidence, band = self.compare(triangles, tolerance)
    return self.grade(index, distance, evidence, band, self.object, tolerance)


def _fit_plane(points, facing, search: Search):
  """(plane_t_bed, offset, tilt, depth sigma) from points (3, n) near it."""
  x, y, z = points
  bins = np.arange(-search.plane_tolerance, search.plane_tolerance, 5e-4)
  counts, _ = np.histogram(z, bins)
  counts = np.convolve(counts, np.ones(3), "same")
  centre = bins[int(np.argmax(counts))] + 2.5e-4
  keep = np.abs(z - centre) < 0.004
  spread = min(np.ptp(x[keep]), np.ptp(y[keep])) if keep.any() else 0.0
  a = np.column_stack([np.ones_like(x), x, y])
  if spread < 0.04:
    a[:, 1:] = 0.0  # too narrow a strip to tell its tilt
  coefficients = np.array([centre, 0.0, 0.0])
  for _ in range(8):
    if keep.sum() < MIN_PLANE_POINTS:
      break
    coefficients = np.linalg.lstsq(a[keep], z[keep], rcond=None)[0]
    off = z - a @ coefficients
    sigma = 1.4826 * np.median(np.abs(off[keep]))
    keep = np.abs(off) < max(2.5 * sigma, 0.0008)
  if keep.sum() < MIN_PLANE_POINTS:
    raise LocateError(
      Failure.PLANE_NOT_SEEN,
      f"only {int(keep.sum())} depth points on the support plane",
    )
  offset, bx, by = coefficients
  off = (z - a @ coefficients)[keep] / facing[keep]
  sigma = 1.4826 * float(np.median(np.abs(off)))
  normal = np.array([-bx, -by, 1.0])
  normal /= np.linalg.norm(normal)
  tilt = math.acos(min(1.0, normal[2]))
  if tilt > MAX_TILT or abs(offset) > search.plane_tolerance:
    raise LocateError(
      Failure.PLANE_NOT_SEEN,
      f"the support plane was measured {offset * 1e3:.1f} mm and"
      f" {math.degrees(tilt):.1f} deg from where it should be",
    )
  x_axis = np.array([1.0, 0.0, 0.0]) - normal[0] * normal
  x_axis /= np.linalg.norm(x_axis)
  plane_t_bed = np.eye(4)
  plane_t_bed[:3, :3] = np.column_stack(
    [x_axis, np.cross(normal, x_axis), normal]
  )
  plane_t_bed[2, 3] = offset
  return plane_t_bed, float(offset), tilt, sigma


def _seen_share(view: _View, search: Search, inside) -> float:
  """Share of the search region (5 mm grid) whose surface was measured."""
  xs = np.arange(-search.half_x, search.half_x + 1e-9, 0.005)
  ys = np.arange(-search.half_y, search.half_y + 1e-9, 0.005)
  grid = np.stack(np.meshgrid(xs, ys, [0.0]), -1).reshape(-1, 3)
  if search.prior_xy is not None:
    grid = grid[inside(grid[:, 0], grid[:, 1])]
  cam = (grid - view.origin) @ view.rotation
  front = cam[:, 2] > 0.01
  uv = np.full((len(grid), 2), -1.0)
  uv[front] = cam[front, :2] / cam[front, 2:]
  uv[front] *= (view.k[0, 0], view.k[1, 1])
  uv[front] += (view.k[0, 2], view.k[1, 2])
  u, v = np.round(uv).astype(np.int64).T
  h, w = view.shape
  ok = front & (u >= 0) & (u < w) & (v >= 0) & (v < h)
  z = np.zeros(len(grid))
  z[ok] = view.depth[v[ok], u[ok]]
  on = np.abs(z - cam[:, 2]) < 0.012
  return float((on & ok).mean()) if len(grid) else 0.0


def _clusters(points: np.ndarray, area: np.ndarray, search: Search):
  """Labels of the points' (3, n) clumps, gaps over 1.5 cm part them."""
  cell = 0.005
  i = np.maximum((points[0] + search.half_x) / cell, 0).astype(np.int64)
  j = np.maximum((points[1] + search.half_y) / cell, 0).astype(np.int64)
  grid = np.zeros((i.max() + 1, j.max() + 1))
  np.add.at(grid, (i, j), area)
  # One stray pixel per 25 mm2 cell is a flying pixel, not a surface.
  filled = (grid > 3 * np.median(area)).astype(np.uint8)
  joined = cv2.dilate(filled, np.ones((3, 3), np.uint8))
  count, labels = cv2.connectedComponents(joined, connectivity=8)
  label = np.where(filled > 0, labels, 0)[i, j]
  areas = np.bincount(label, weights=area, minlength=count)
  areas[0] = 0.0
  order = [n for n in np.argsort(-areas) if areas[n] >= MIN_OBJECT_AREA]
  return label, order, areas


class _Candidate:
  """One part in one rest, ready to be placed on the bed.

  A pose is (x, y, yaw, standoff) in the bed frame.
  """

  def __init__(self, part: Part, rest: np.ndarray):
    self.part = part
    self.rest = rest
    self.triangles = part.triangles @ rest.T
    self.height = -float(self.triangles[:, :, 2].min())

  def place(self, pose) -> np.ndarray:
    x, y, yaw, standoff = pose
    return self.triangles @ rot_z(yaw).T + (x, y, self.height + standoff)

  def matrix(self, pose) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = rot_z(pose[2]) @ self.rest
    out[:3, 3] = (pose[0], pose[1], self.height + pose[3])
    return out


def _starts(candidate: _Candidate, view: _View, centroid, tolerance):
  """(cost, pose) per heading, the drawn part's centroid on the measured's."""
  turn = 2 * math.pi / candidate.part.yaw_symmetry
  count = max(int(round(turn / math.radians(10))), 1)
  out = []
  for i in range(count):
    yaw = turn * i / count
    pose = np.array([centroid[0], centroid[1], yaw, 0.0])
    for _ in range(2):
      index, depth, _, height = view.draw(candidate.place(pose))
      use = (height >= view.low) & (height <= view.high)
      if not use.any():
        break
      row, col = np.divmod(index[use], view.shape[1])
      drawn = view.to_frame(col, row, depth[use])
      pose[:2] += (centroid - drawn.mean(axis=1))[:2]
    out.append((view.cost(candidate.place(pose), tolerance), pose))
  return out


def _modes(part: Part, views, centroid, tolerance, max_standoff):
  """The part's distinct poses as (cost, candidate, pose), best first."""
  coarse, middle = views
  starts = []
  for rest in part.rests:
    candidate = _Candidate(part, rest)
    found = _starts(candidate, coarse, centroid, tolerance)
    n = len(found)
    for i, (cost, pose) in enumerate(found):
      if n < 3 or cost <= min(found[i - 1][0], found[(i + 1) % n][0]):
        starts.append((cost, candidate, pose))
  starts.sort(key=lambda s: s[0])
  refined = []
  for _, candidate, pose in starts[:4]:
    pose, cost = descend(
      lambda p, c=candidate: middle.cost(c.place(p), tolerance),
      pose,
      (0.004, 0.004, math.radians(5), 0.002),
      (0.0005, 0.0005, math.radians(0.6), 0.0005),
      lambda p: MIN_STANDOFF <= p[3] <= max_standoff,
    )
    refined.append((cost, candidate, pose))
  refined.sort(key=lambda s: s[0])
  modes = []
  for cost, candidate, pose in refined:
    if any(
      candidate is other
      and abs(wrap_yaw(pose[2] - q[2], part.yaw_symmetry)) < MODE_YAW
      and np.linalg.norm(pose[:2] - q[:2]) < MODE_DISTANCE
      for _, other, q in modes
    ):
      continue
    modes.append((cost, candidate, pose))
  return modes[:2]


def _finish(mode, refine, fine, full, tolerance, search, plane_t_bed) -> Fit:
  """The mode's Fit, its pose first refined on the finer grid if asked."""
  _, candidate, pose = mode
  part = candidate.part
  if refine:
    pose, _ = descend(
      lambda p: fine.cost(candidate.place(p), tolerance),
      pose,
      (0.001, 0.001, math.radians(1), 0.0005),
      (0.0001, 0.0001, math.radians(0.1), 0.0001),
      lambda p: MIN_STANDOFF <= p[3] <= search.max_standoff,
    )
  yaw = wrap_yaw(pose[2], part.yaw_symmetry)
  pose = (pose[0], pose[1], yaw, pose[3])
  agreement = full.score(candidate.place(pose), tolerance)
  score = agreement.score
  # How much worse the fit gets when the part is moved a little: near 0 if
  # what pins the pose down (an end, an edge) was not seen.
  base = fine.cost(candidate.place(pose), tolerance)
  firmness = min(
    fine.cost(candidate.place(np.add(pose, step)), tolerance) - base
    for step in _NUDGES
  )
  if search.prior_xy is not None:
    off = math.hypot(pose[0] - search.prior_xy[0], pose[1] - search.prior_xy[1])
    if off > search.prior_radius:
      score = 0.0
    # Of the headings that look the same, the one nearest the prior's.
    turned = wrap_yaw(yaw - search.prior_yaw, part.yaw_symmetry)
    if 0 < search.prior_yaw_tolerance < abs(turned):
      score = 0.0
    yaw = search.prior_yaw + turned
    pose = (pose[0], pose[1], yaw, pose[3])
  return Fit(
    part.name,
    plane_t_bed @ candidate.matrix(pose),
    score,
    agreement,
    float(yaw),
    float(pose[3]),
    float(firmness),
  )


def _describe(fits) -> str:
  return ", ".join(
    f"{f.name} {f.score:.2f} (depth on {f.agreement.coverage:.0%} of it)"
    for f in fits
  )


def locate(
  depth: np.ndarray,
  k: np.ndarray,
  plane_t_camera: np.ndarray,
  parts,
  search: Search,
) -> Located:
  """Finds the one part on the plane; LocateError when that is not certain.

  Args:
    depth: depth image along the optical axis, metres; 0, negative or
      non-finite where there is none.
    k: the image's 3 x 3 intrinsic matrix (no lens distortion).
    plane_t_camera: the optical frame (z forward, x right, y down) in the
      support plane's frame (origin on the plane, z up).
    parts: the candidates, with distinct names.
    search: where to look and what to accept.
  """
  k = np.asarray(k, np.float64)
  depth, k = _crop(depth, k, plane_t_camera, search)
  depth = median3(depth)

  def inside(x, y):
    ok = (np.abs(x) <= search.half_x) & (np.abs(y) <= search.half_y)
    if search.prior_xy is not None:
      reach = max(
        np.linalg.norm(p.triangles.reshape(-1, 3), axis=1).max() for p in parts
      )
      px, py = search.prior_xy
      ok &= np.hypot(x - px, y - py) <= search.prior_radius + reach
    return ok

  view = _View(depth, k, plane_t_camera)
  x, y, z = view.xyz
  near = view.valid & (np.abs(x) <= search.half_x)
  near &= (np.abs(y) <= search.half_y) & (np.abs(z) < search.plane_tolerance)
  points = view.xyz[:, near]
  if points.shape[1] < MIN_PLANE_POINTS:
    raise LocateError(
      Failure.PLANE_NOT_SEEN,
      f"only {points.shape[1]} depth points on the support plane",
    )
  # How much a point's height changes with its depth.
  facing = np.abs(points[2] - view.origin[2]) / view.depth[near]
  thin = slice(None, None, max(points.shape[1] // 20000, 1))
  plane_t_bed, offset, tilt, sigma = _fit_plane(
    points[:, thin], facing[thin], search
  )
  tolerance = min(max(MIN_TOLERANCE, TOLERANCE_SIGMAS * sigma), MAX_TOLERANCE)
  bed_t_camera = np.linalg.inv(plane_t_bed) @ plane_t_camera
  view = _View(depth, k, bed_t_camera)
  x, y, z = view.xyz
  mask = view.valid & inside(x, y)
  mask &= (z >= search.min_height) & (z <= search.max_height)
  points = view.xyz[:, mask]
  label, order = np.zeros(0, np.int64), []
  if points.size:
    area = (view.depth[mask] ** 2) / (k[0, 0] * k[1, 1])
    label, order, areas = _clusters(points, area, search)
  if not order:
    seen = _seen_share(view, search, inside)
    if seen < MIN_EMPTY_VIEW:
      raise LocateError(
        Failure.PLANE_NOT_SEEN,
        f"nothing found, but only {seen:.0%} of the search region was seen",
      )
    raise LocateError(
      Failure.NO_OBJECT,
      f"nothing on the support plane ({seen:.0%} of it seen,"
      f" {points.shape[1]} stray points)",
    )
  if len(order) > 1:
    where = [
      f"{np.round(points[:2, label == i].mean(axis=1), 3).tolist()}"
      f" ({areas[i] * 1e6:.0f} mm2)"
      for i in order
    ]
    raise LocateError(
      Failure.SEVERAL_OBJECTS,
      f"{len(order)} separate objects on the support plane, at (x, y) m:"
      f" {', '.join(where)}",
    )
  mask[mask] = label == order[0]
  centroid = view.xyz[:, mask].mean(axis=1)
  # Grids with a few thousand pixels on the part, then coarser ones.
  finest = int(np.clip(round(math.sqrt(mask.sum() / FINE_PIXELS)), 1, 3))
  views = []
  for stride in (3 * finest, 2 * finest, finest, 1):
    v = view if stride == 1 else _View(depth, k, bed_t_camera, stride)
    v.set_object(mask[::stride, ::stride], search.min_height, search.max_height)
    views.append(v)
  modes = [
    _modes(part, views[:2], centroid, tolerance, search.max_standoff)
    for part in parts
  ]
  # A pose whose cost is far from the best one's has lost: score it as it is.
  limit = min(m[0][0] for m in modes) + LOST_COST
  per_part = [
    sorted(
      (
        _finish(
          mode, mode[0] < limit, *views[2:], tolerance, search, plane_t_bed
        )
        for mode in part_modes
      ),
      key=lambda f: -f.score,
    )
    for part_modes in modes
  ]
  fits = sorted((f[0] for f in per_part), key=lambda f: -f.score)
  best = fits[0]
  if best.score < search.min_score:
    raise LocateError(
      Failure.NO_FIT,
      f"no candidate fits the object at"
      f" {np.round(centroid[:2], 3).tolist()} m on the plane (minimum score"
      f" {search.min_score:.2f}): {_describe(fits)}",
      fits,
    )
  if best.agreement.mismatch > search.max_mismatch:
    raise LocateError(
      Failure.NO_FIT,
      f"{best.name} fits best, but a patch of"
      f" {best.agreement.mismatch * 1e6:.0f} mm2 (at most"
      f" {search.max_mismatch * 1e6:.0f}) has another shape:"
      f" {_describe(fits)}",
      fits,
    )
  if best.agreement.coverage < search.min_coverage:
    raise LocateError(
      Failure.NO_FIT,
      f"too little of the part was measured to be sure: {_describe(fits)}",
      fits,
    )
  if len(fits) > 1 and best.score - fits[1].score < search.min_margin:
    raise LocateError(
      Failure.AMBIGUOUS,
      f"{best.name} and {fits[1].name} fit about equally well:"
      f" {_describe(fits)}",
      fits,
    )
  if best.firmness < MIN_FIRMNESS:
    raise LocateError(
      Failure.AMBIGUOUS,
      f"{best.name} fits ({best.score:.2f}), but its pose is not pinned"
      f" down: moving it {NUDGE * 1e3:.0f} mm or"
      f" {math.degrees(NUDGE_YAW):.0f} deg changes the fit by only"
      f" {best.firmness:.3f} (at least {MIN_FIRMNESS} is needed). Part of it"
      " is probably hidden or outside the image.",
      fits,
    )
  modes = next(f for f in per_part if f[0] is best)
  if len(modes) > 1 and best.score - modes[1].score < search.min_margin / 2:
    raise LocateError(
      Failure.AMBIGUOUS,
      f"two poses of {best.name} fit about equally well: yaw"
      f" {math.degrees(best.yaw):.0f} deg ({best.score:.2f}) and"
      f" {math.degrees(modes[1].yaw):.0f} deg ({modes[1].score:.2f})",
      fits,
    )
  return Located(tuple(fits), int(mask.sum()), offset, tilt, sigma)


def _crop(depth, k, plane_t_camera, search: Search):
  """The image around the search volume, invalid depth as 0."""
  z = np.asarray(depth, np.float64)
  h, w = z.shape
  corners = np.array(
    [
      (sx * search.half_x, sy * search.half_y, height)
      for sx in (-1, 1)
      for sy in (-1, 1)
      for height in (-search.plane_tolerance, search.max_height)
    ]
  )
  cam = (corners - plane_t_camera[:3, 3]) @ plane_t_camera[:3, :3]
  u0, v0, u1, v1 = 0, 0, w, h
  if cam[:, 2].min() > 0.02:  # else the camera is inside or beside it
    uv = cam[:, :2] / cam[:, 2:]
    uv = uv * (k[0, 0], k[1, 1]) + (k[0, 2], k[1, 2])
    u0, v0 = np.clip(np.floor(uv.min(axis=0)) - 8, 0, (w, h)).astype(int)
    u1, v1 = np.clip(np.ceil(uv.max(axis=0)) + 9, 0, (w, h)).astype(int)
  if u1 - u0 < 20 or v1 - v0 < 20:
    raise LocateError(
      Failure.PLANE_NOT_SEEN, "the search region is outside the image"
    )
  z = z[v0:v1, u0:u1]
  z = np.where(np.isfinite(z) & (z > 0), z, 0.0)
  k = k.copy()
  k[0, 2] -= u0
  k[1, 2] -= v0
  return z, k
