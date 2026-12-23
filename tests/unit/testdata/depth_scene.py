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

"""A ray-cast depth camera over boxes and meshes, for locate_known_part tests.

It shares no code with skills/perception/known_part_pose.py on purpose: that
module draws its models by projecting triangles, this one intersects one ray
per pixel with the scene (slabs for boxes, Moller-Trumbore for meshes). The
intrinsics are models/realsense_d415/realsense_d415.sdf's. `d415_noise` then
spoils the image the way the real camera does; its magnitudes are assumptions,
not measurements.
"""

import dataclasses
import math

import cv2
import numpy as np

# models/realsense_d415/realsense_d415.sdf, sensor "depth" (aligned to colour).
WIDTH, HEIGHT = 1280, 720
K = np.array([[920.455, 0, 644.994], [0, 919.851, 360.502], [0, 0, 1.0]])
# The infrared imagers along the camera's x (m): depth exists only where both
# see the surface.
IR_OFFSETS = (0.0152, 0.0702)


@dataclasses.dataclass(frozen=True)
class Box:
  """A box of `size`, centred on root_t_box's origin."""

  root_t_box: np.ndarray
  size: tuple[float, float, float]


@dataclasses.dataclass(frozen=True)
class Mesh:
  """Triangles (n, 3, 3) in the object's frame."""

  root_t_mesh: np.ndarray
  triangles: np.ndarray


def pose(x=0.0, y=0.0, z=0.0, yaw_deg=0.0, pitch_deg=0.0, roll_deg=0.0):
  """Rz(yaw) Ry(pitch) Rx(roll), then the translation."""
  c, s = (
    np.cos(np.radians([yaw_deg, pitch_deg, roll_deg])),
    np.sin(np.radians([yaw_deg, pitch_deg, roll_deg])),
  )
  rz = np.array([[c[0], -s[0], 0], [s[0], c[0], 0], [0, 0, 1.0]])
  ry = np.array([[c[1], 0, s[1]], [0, 1.0, 0], [-s[1], 0, c[1]]])
  rx = np.array([[1.0, 0, 0], [0, c[2], -s[2]], [0, s[2], c[2]]])
  out = np.eye(4)
  out[:3, :3] = rz @ ry @ rx
  out[:3, 3] = (x, y, z)
  return out


def look_at(target, distance, elevation_deg, azimuth_deg, roll_deg=0.0):
  """root_t_camera: optical axis through target, from `elevation_deg` above.

  azimuth 0 puts the camera on target's -x side, where the robot stands.
  """
  e, a = math.radians(elevation_deg), math.radians(azimuth_deg)
  forward = np.array(
    [math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), -math.sin(e)]
  )
  right = np.array([forward[1], -forward[0], 0.0])
  right /= np.linalg.norm(right)
  down = np.cross(forward, right)
  r = math.radians(roll_deg)
  out = np.eye(4)
  out[:3, 0] = math.cos(r) * right + math.sin(r) * down
  out[:3, 1] = -math.sin(r) * right + math.cos(r) * down
  out[:3, 2] = forward
  out[:3, 3] = np.asarray(target, float) - distance * forward
  return out


def read_stl(path: str) -> np.ndarray:
  """Triangles (n, 3, 3) of a binary STL."""
  with open(path, "rb") as f:
    data = f.read()
  n = int(np.frombuffer(data, "<u4", 1, 80)[0])
  rows = np.frombuffer(data, np.uint8, n * 50, 84).reshape(n, 50)
  floats = np.frombuffer(rows[:, :48].tobytes(), "<f4").reshape(n, 4, 3)
  return floats[:, 1:].astype(np.float64)


def _cast_box(box: Box, origin: np.ndarray, rays: np.ndarray) -> np.ndarray:
  """Ray parameter of the first hit per ray (inf: none)."""
  inv = np.linalg.inv(box.root_t_box)
  o = inv[:3, :3] @ origin + inv[:3, 3]
  d = rays @ inv[:3, :3].T
  half = np.asarray(box.size) / 2
  with np.errstate(divide="ignore", invalid="ignore"):
    a, b = (-half - o) / d, (half - o) / d
  # fmax and fmin skip the NaN of a ray lying in a face's plane.
  near = np.fmax.reduce(np.minimum(a, b).T)
  far = np.fmin.reduce(np.maximum(a, b).T)
  return np.where((near <= far) & (near > 1e-6), near, np.inf)


def _cast_mesh(mesh: Mesh, origin: np.ndarray, rays: np.ndarray) -> np.ndarray:
  inv = np.linalg.inv(mesh.root_t_mesh)
  o = inv[:3, :3] @ origin + inv[:3, 3]
  d = rays @ inv[:3, :3].T
  t = np.full(len(d), np.inf)
  # Only the rays that meet the mesh's bounding sphere.
  centre = (mesh.triangles.min((0, 1)) + mesh.triangles.max((0, 1))) / 2
  radius = np.linalg.norm(mesh.triangles - centre, axis=2).max()
  length = np.linalg.norm(d, axis=1)
  along = d @ (centre - o) / length
  miss2 = np.sum((centre - o) ** 2) - along**2
  (hit,) = np.nonzero((miss2 < radius**2) & (along > 0))
  a = mesh.triangles[:, 0]
  e1, e2 = mesh.triangles[:, 1] - a, mesh.triangles[:, 2] - a
  s = o - a
  q = np.cross(s, e1)
  tq = np.einsum("ij,ij->i", e2, q)
  normal = np.cross(e1, e2)
  for part in np.array_split(hit, max(1, len(hit) // 2000)):
    r = d[part]
    with np.errstate(divide="ignore", invalid="ignore"):
      f = -1.0 / (r @ normal.T)  # e1 . (r x e2) = -r . (e1 x e2)
      u = f * (r @ np.cross(e2, s).T)
      v = f * (r @ q.T)
      w = f * tq
      good = (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (w > 1e-6)
    t[part] = np.where(good, w, np.inf).min(axis=1)
  return t


def cast(objects, origin: np.ndarray, rays: np.ndarray) -> np.ndarray:
  """First hit of each ray on any object, as the multiple of the ray."""
  t = np.full(len(rays), np.inf)
  for o in objects:
    hit = _cast_box if isinstance(o, Box) else _cast_mesh
    t = np.minimum(t, hit(o, origin, rays))
  return t


def render(
  objects,
  root_t_camera: np.ndarray,
  k: np.ndarray = K,
  size: tuple[int, int] = (WIDTH, HEIGHT),
  stereo_shadow: bool = False,
  window: tuple[int, int, int, int] | None = None,
) -> np.ndarray:
  """The depth image (m, 0 where nothing is hit), float32.

  stereo_shadow also blanks what either infrared imager cannot see. window:
  only draw columns u0 to u1 and rows v0 to v1 (it saves time).
  """
  w, h = size
  u0, v0, u1, v1 = window or (0, 0, w, h)
  v, u = np.mgrid[v0:v1, u0:u1]
  rays = np.stack(
    [(u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1], np.ones(u.shape)], -1
  ).reshape(-1, 3)
  rays = rays @ root_t_camera[:3, :3].T
  origin = root_t_camera[:3, 3]
  z = cast(objects, origin, rays)
  if stereo_shadow:
    (seen,) = np.nonzero(np.isfinite(z))
    points = origin + rays[seen] * z[seen, None]
    ok = np.ones(len(seen), bool)
    for offset in IR_OFFSETS:
      imager = origin + offset * root_t_camera[:3, 0]
      ok &= cast(objects, imager, points - imager) > 1 - 2e-3
    z[seen[~ok]] = np.inf
  image = np.zeros((h, w), np.float32)
  image[v0:v1, u0:u1] = np.where(np.isfinite(z), z, 0.0).reshape(u.shape)
  return image


def window_around(
  points: np.ndarray,
  root_t_camera: np.ndarray,
  k: np.ndarray = K,
  size: tuple[int, int] = (WIDTH, HEIGHT),
  margin: int = 10,
) -> tuple[int, int, int, int]:
  """render's window that holds root-frame points (n, 3)."""
  cam = (np.asarray(points) - root_t_camera[:3, 3]) @ root_t_camera[:3, :3]
  uv = cam[:, :2] / cam[:, 2:] * (k[0, 0], k[1, 1]) + (k[0, 2], k[1, 2])
  lo = np.clip(uv.min(axis=0) - margin, 0, size).astype(int)
  hi = np.clip(uv.max(axis=0) + margin, 0, size).astype(int)
  return int(lo[0]), int(lo[1]), int(hi[0]), int(hi[1])


def d415_noise(
  depth: np.ndarray,
  rng: np.random.Generator,
  sigma: float = 0.0015,
  correlated: float = 0.0005,
  quantum: float = 0.001,
  dropout: float = 0.01,
  holes: int = 60,
  edges: bool = True,
) -> np.ndarray:
  """Depth noise (m): white, patchy, 1 mm steps, holes and torn edges.

  edges: within 2 px of a depth step of 8 mm or more, half of the pixels are
  lost and a fifth become flying pixels between the two surfaces.
  """
  valid = depth > 0
  out = depth + rng.normal(0, sigma, depth.shape) * (depth / 0.55) ** 2
  if correlated:
    patchy = cv2.GaussianBlur(rng.normal(0, 1, depth.shape), (0, 0), 6)
    out += patchy / patchy.std() * correlated
  if edges:
    kernel = np.ones((3, 3), np.uint8)
    far = np.where(valid, depth, 10.0).astype(np.float32)
    hi, lo = cv2.dilate(far, kernel), cv2.erode(far, kernel)
    band = cv2.dilate(((hi - lo) > 0.008).astype(np.uint8), kernel) > 0
    dice = rng.random(depth.shape)
    fly = band & (dice < 0.2) & (hi < 5)
    out = np.where(fly, lo + rng.random(depth.shape) * (hi - lo), out)
    valid &= ~(band & (dice > 0.5))
  valid &= rng.random(depth.shape) >= dropout
  mask = np.zeros(depth.shape, np.uint8)
  for _ in range(holes):
    centre = (
      int(rng.integers(0, depth.shape[1])),
      int(rng.integers(0, depth.shape[0])),
    )
    cv2.circle(mask, centre, int(rng.integers(3, 12)), 1, -1)
  valid &= mask == 0
  if quantum:
    out = np.round(out / quantum) * quantum
  return np.where(valid, out, 0.0).astype(np.float32)
