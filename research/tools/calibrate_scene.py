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

"""Finds the camera's pose relative to the table and a wall from one depth image.

For the tripod setup of research/REALSENSE_PERCEPTION_PLAN.md: a table in front
of the camera and a flat wall behind it. Fits a plane to each (RANSAC on the
depth image, objects on the table fall out as outliers) and reports, in a world
whose origin is on the table under the camera, with z up and x along the wall's
horizontal normal (towards the wall):

  * the camera's height above the table and its distance to the wall,
  * the pitch below horizontal, the roll and the yaw to the wall,
  * the angle between the two planes (90 degrees if the wall is square to the
    table: the check on the fit).

Aim the camera so the wall fills the upper part of the image and the table the
lower strip (--wall_rows, --ground_rows), clear of the objects. Writes the
result as JSON (--out) for the RViz scene.

  bazel run //research/tools:calibrate_scene -- --out /tmp/calibration.json
"""

import argparse
import json
import math
from pathlib import Path

import numpy as np

# The D415 model's intrinsics (models/realsense_d415/realsense_d415.sdf), used
# only if the camera service gives none.
_D415_1280X720 = np.array(
  [[920.455, 0.0, 644.994], [0.0, 919.851, 360.502], [0.0, 0.0, 1.0]]
)
# The optical frame (z forward, x right, y down) in the REP 103 body frame
# (x forward, y left, z up), as a rotation matrix: body = R @ optical.
_BODY_FROM_OPTICAL = np.array(
  [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]
)


def back_project(depth: np.ndarray, k: np.ndarray) -> np.ndarray:
  """Points (h, w, 3) in the optical frame from a depth image in metres."""
  v, u = np.mgrid[0 : depth.shape[0], 0 : depth.shape[1]]
  x = (u - k[0, 2]) / k[0, 0] * depth
  y = (v - k[1, 2]) / k[1, 1] * depth
  return np.stack([x, y, depth], axis=-1)


def _fit(points: np.ndarray) -> tuple[np.ndarray, float]:
  """The plane through points: unit normal towards the camera, and distance."""
  centre = points.mean(axis=0)
  normal = np.linalg.svd(points - centre, full_matrices=False)[2][2]
  if normal @ centre > 0:
    normal = -normal
  return normal, float(-(normal @ centre))


def fit_plane(
  points: np.ndarray, tolerance: float = 0.006, iterations: int = 400
) -> tuple[np.ndarray, float, np.ndarray]:
  """RANSAC plane fit. Returns the normal (towards the camera), the distance
  from the camera and the inlier mask over `points`."""
  rng = np.random.default_rng(0)
  best = None
  for _ in range(iterations):
    sample = points[rng.choice(len(points), 3, replace=False)]
    normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
    norm = np.linalg.norm(normal)
    if norm < 1e-9:
      continue
    inliers = np.abs((points - sample[0]) @ (normal / norm)) < tolerance
    if best is None or inliers.sum() > best.sum():
      best = inliers
  if best is None or best.sum() < 3:
    raise ValueError("no plane found")
  normal, distance = _fit(points[best])
  inliers = np.abs(points @ normal + distance) < tolerance
  normal, distance = _fit(points[inliers])
  return normal, distance, inliers


def _rows(depth, k, first, last, near, far):
  height = depth.shape[0]
  mask = np.isfinite(depth) & (depth > near) & (depth < far)
  mask[: int(height * first)] = False
  mask[int(height * last) :] = False
  return back_project(depth, k)[mask]


def calibrate(
  depth: np.ndarray,
  k: np.ndarray,
  wall_rows: tuple[float, float] = (0.0, 0.5),
  ground_rows: tuple[float, float] = (0.82, 1.0),
  near: float = 0.3,
  far: float = 2.5,
) -> dict:
  """The camera's pose in the table-and-wall world; see the module doc."""
  wall_n, wall_d, wall_in = fit_plane(_rows(depth, k, *wall_rows, near, far))
  ground_n, ground_d, ground_in = fit_plane(
    _rows(depth, k, *ground_rows, near, far)
  )
  z_w = ground_n / np.linalg.norm(ground_n)  # up, in the optical frame
  x_w = -wall_n - (-wall_n @ z_w) * z_w  # towards the wall, level
  x_w /= np.linalg.norm(x_w)
  y_w = np.cross(z_w, x_w)
  world_from_optical = np.stack([x_w, y_w, z_w])
  r = world_from_optical @ _BODY_FROM_OPTICAL.T  # camera_link in the world
  return {
    "height_m": ground_d,
    "wall_distance_m": wall_d,
    "pitch_below_horizontal_deg": math.degrees(-math.asin(r[2, 0])),
    "roll_deg": math.degrees(math.atan2(r[2, 1], r[2, 2])),
    "yaw_to_wall_deg": math.degrees(math.atan2(r[1, 0], r[0, 0])),
    "wall_ground_angle_deg": math.degrees(
      math.acos(min(1.0, abs(float(wall_n @ ground_n))))
    ),
    "wall_inliers": int(wall_in.sum()),
    "ground_inliers": int(ground_in.sum()),
    "up_in_optical": ground_n.tolist(),
    "wall_normal_in_optical": wall_n.tolist(),
    "world_t_camera_link": {
      "translation": [0.0, 0.0, ground_d],
      "rotation_matrix": r.tolist(),
    },
  }


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument("--camera", default="perception_camera")
  parser.add_argument("--out", type=Path, default=Path("calibration.json"))
  parser.add_argument(
    "--depth_npy",
    type=Path,
    help="use this depth image (metres), not a capture",
  )
  parser.add_argument(
    "--wall_rows",
    type=float,
    nargs=2,
    default=(0.0, 0.5),
    help="rows of the image (0 top, 1 bottom) that show the wall",
  )
  parser.add_argument(
    "--ground_rows",
    type=float,
    nargs=2,
    default=(0.82, 1.0),
    help="rows of the image that show the table, clear of objects",
  )
  args = parser.parse_args(argv)

  if args.depth_npy:
    depth = np.load(args.depth_npy).astype(np.float64)
    k = _D415_1280X720
  else:
    import datetime

    from intrinsic.perception.client.v1.python.camera import cameras
    from intrinsic.solutions import deployments

    solution = deployments.connect(address=args.address)
    handle = solution.resources[args.camera]
    handle = getattr(handle, "proto", handle)
    camera = cameras.Camera.create_from_resource_handle(
      handle, channel=solution.grpc_channel
    )
    result = camera.capture(timeout=datetime.timedelta(seconds=5.0))
    image = next(
      i for i in result.sensor_images.values() if i.sensor_name == "depth"
    )
    depth = image.array.astype(np.float64)
    k = camera.intrinsic_matrix("depth")
    if k is None:
      k = _D415_1280X720

  result = calibrate(depth, k, tuple(args.wall_rows), tuple(args.ground_rows))
  args.out.write_text(json.dumps(result, indent=2))
  print(
    f"camera {result['height_m']:.3f} m above the table, "
    f"{result['pitch_below_horizontal_deg']:.1f} deg below horizontal, "
    f"roll {result['roll_deg']:+.1f}, yaw to the wall "
    f"{result['yaw_to_wall_deg']:+.1f} deg; wall "
    f"{result['wall_distance_m']:.3f} m ahead"
  )
  print(
    f"wall-table angle {result['wall_ground_angle_deg']:.1f} deg "
    f"(90 if the wall is square); inliers: wall {result['wall_inliers']}, "
    f"table {result['ground_inliers']}; wrote {args.out}"
  )
  if abs(result["wall_ground_angle_deg"] - 90.0) > 2.0:
    print(
      "WARNING: the planes are not 90 deg apart: check --wall_rows and "
      "--ground_rows, or whether an object fills the table strip."
    )
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
