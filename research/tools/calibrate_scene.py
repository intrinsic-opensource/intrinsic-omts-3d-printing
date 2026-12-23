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

For a tripod setup: a table in front of the camera and a flat wall behind it.
Fits a plane to each (RANSAC on the depth image, objects on the table fall out
as outliers) and reports the camera's pose in a "table frame": origin on the
table directly under the camera, z up (the table's normal), x horizontal and
towards the wall (the wall's normal, flattened onto the table), y = z x x (to
the left when facing the wall).

Aim the camera so the wall fills the upper part of the image and the table the
lower strip (--wall_rows, --ground_rows), clear of the objects.

Choosing the strips. Each strip must show one surface only. --wall_rows (default
0 0.5: the upper half) must stop above the corner where the wall meets the
table, and start below anything over the wall (its top edge, a shelf). A camera
low and pitched down can see the corner well above the middle of the image: on
the D415 rig (0.32 m up, 30 deg down) the default strip held table too, and
only about 56 % of it fit one plane. Look at the captured image
(capture_camera writes a PNG per sensor) and narrow it, e.g. --wall_rows
0 0.3. --ground_rows (default 0.82 1: the bottom strip) must be clear of
objects and of the sensor's minimum range (a D415 reads nothing nearer than
about 0.39 m, so a strip that ends at 1 may have its bottom rows empty; the
valid-fraction check reports that). A low inlier fraction names the strip.

  bazel run //research/tools:capture_camera -- --out /tmp/capture
  bazel run //research/tools:calibrate_scene -- \\
    --depth_npy /tmp/capture/depth.npy --out /tmp/calibration.json

Inputs. Depth in metres (a captured depth.npy; --depth_unit m|mm|auto converts a
millimetre or uint16 image) and the camera matrix of the same image: the
depth.intrinsics.json next to the .npy (capture_camera writes it), or
--intrinsics FILE, or `--intrinsics sim_d415` for the simulated D415's
(models/realsense_d415, 1280 x 720). A depth image whose size does not match
the intrinsics is refused. A live capture (no --depth_npy) takes both from the
camera service. Relative paths are taken from the directory you ran the tool
in (also under `bazel run`).

Checks. The fit is only trusted when (thresholds in the constants below, and
the experiments that chose them in tests/unit/test_calibrate_scene.py):

  * enough of each strip has a reading and fits its plane (inlier fraction): a
    box, a slab or a hand in the strip fails it;
  * the planes are square: wall_ground_angle_deg within MAX_ANGLE_ERROR_DEG
    (1) of 90 (no wall in view gives about 0; a wrong table strip a large
    error). One image cannot tell a wall that leans from a table that slopes
    towards it: both give the same depth image. A leaning wall leaves the
    pose right (it comes from the table and the wall's heading; only
    wall_distance_m moves, by a few millimetres), but a sloping table is the
    pose's "up", so its tilt goes straight into pitch and height. So 1 deg is
    a hard limit unless you have checked the table is level (a spirit level)
    and say so with --level_table: then the error is taken to be the wall's,
    and 1 to MAX_WALL_LEAN_DEG (5) deg off square is only reported, in
    "notes". A table tilted sideways (about the axis towards the wall) does
    not change the angle at all and is not detected.

The planes are fitted with a tolerance that grows with the square of the
depth, as a stereo camera's noise does (point_tolerance), so a far wall is not
refused for its noise.

A failed check prints the problems on stderr, writes nothing and exits 1;
--force writes the JSON anyway (with "forced": true and the problems listed).

Output JSON (--out, schema_version 2). Lengths in metres, angles in degrees,
all in the table frame above unless a key says otherwise:

  schema_version             2
  depth_unit_assumed         "m" or "mm": what the input depth was read as
  intrinsics                 {"k": 3 x 3, "width", "height", "source"} used
  height_m                   camera origin above the table plane
  wall_distance_m            camera origin to the wall plane (along its normal)
  pitch_below_horizontal_deg optical axis below the horizontal, positive down
  roll_deg                   rotation about the optical axis; positive turns
                             the camera's left side up (right-handed about
                             the body x axis)
  yaw_to_wall_deg            heading of the optical axis relative to the wall
                             normal (x), positive to the left (counter-
                             clockwise seen from above); 0 = square to the wall
  wall_ground_angle_deg      angle between the two fitted planes (90 = square)
  wall_inliers, ground_inliers                pixels on each plane
  wall_inlier_fraction, ground_inlier_fraction inliers / pixels with a reading
                             in the strip
  wall_rms_m, ground_rms_m   RMS distance of the inliers to their plane
  up_in_optical, wall_normal_in_optical  unit vectors in the optical frame
                             (the table normal towards the camera, and the
                             wall normal towards the camera)
  camera_position            [0, 0, height_m]
  world_t_camera_body        pose of the camera's REP 103 BODY frame (x forward,
                             y left, z up) in the table frame:
                             {"translation": [3], "rotation_matrix": 3 x 3}
  world_t_camera_optical     pose of the camera's OPTICAL frame (x right, y
                             down, z forward) in the table frame. The D415
                             model's body link (models/realsense_d415) is this
                             optical frame, not the REP 103 one, so a scene
                             update for it uses this pose. Same translation;
                             rotation_matrix = rotation_matrix(body) @
                             [[0,0,1],[-1,0,0],[0,-1,0]]
  world_t_camera_link        the same as world_t_camera_body (the name older
                             consumers read)
  problems                   the failed checks (empty unless "forced")
  notes                      things worth knowing that do not fail a check
                             (with --level_table: a wall 1 to 5 deg off
                             square)
  forced                     true if --force overrode a failed check

research/tools/calibration_to_scene.py turns this into the numbers of a scene
update.
"""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

from research.tools import tool_io

# The D415 model's intrinsics (models/realsense_d415/realsense_d415.sdf,
# 1280 x 720). Used only for `--intrinsics sim_d415`: a real camera's differ.
_D415_1280X720 = np.array(
  [[920.455, 0.0, 644.994], [0.0, 919.851, 360.502], [0.0, 0.0, 1.0]]
)
_D415_SIZE = (1280, 720)
# The optical frame (z forward, x right, y down) in the REP 103 body frame
# (x forward, y left, z up), as a rotation matrix: body = R @ optical.
_BODY_FROM_OPTICAL = np.array(
  [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]
)

# Thresholds of check(). Chosen from synthetic experiments, written up as the
# ThresholdExperiments tests in tests/unit/test_calibrate_scene.py:
#  * A depth noise sigma of 1 / 2 / 3 mm biases the wall-table angle by about -0.1 /
#    -0.3 / -0.6 to -1.1 deg (a plane fit to a narrow strip is biased by noise), so
#    a 1 deg limit tolerates about 3 mm of noise. The D415 rig's wall measured
#    88.9 deg; a leaning wall changes none of the pose's angles (only
#    wall_distance_m, by about 6 mm at 1.1 deg), but a table sloping by the
#    same angle gives the same image and moves pitch by all of it. So the
#    limit stays 1 deg, and only --level_table (the user has checked the
#    table) raises it to 5 deg for the wall, which still flags a missing wall
#    (about 0) and a wrong strip (tens of degrees); 1 to 5 deg is then
#    reported as a note.
#  * A plane tolerance of 3 mm (3 sigma of 1 mm) near the camera: at 6 mm a
#    slab of up to 12 mm in the table rows is absorbed into a tilted plane that
#    every reading "fits" (RMS under 3 mm), and no check can see it. Further
#    away it grows as 3 sigma of the D415's noise, sigma = DEPTH_SIGMA_PER_M2
#    * z^2 (subpixel 0.08 / (f 920 px * baseline 0.055 m) at 1280 x 720), which
#    passes 3 mm only past 0.79 m: the table strip keeps 3 mm, a wall at 1.2 m
#    gets 6.9 mm (with 3 mm, 3.6 mm of noise there left 61 % inliers).
#  * A box in the rows shows as inliers under 80 %: a 10 mm slab over half the
#    strip gives 72 %, a 12 mm one 63 %, a 20 mm one 52 %; sigma 2.5 mm gives
#    79-88 %, 3 mm 70-80 %.
#  * The RMS of the inliers is reported but not checked: inliers lie within
#    the tolerance, so it stays under about 0.6 of it for any scene.
# Not detectable from one image: an object under about 8 mm tall in the table
# rows (up to 7 mm of height error and 1.4 deg of roll), or one covering all
# of them.
PLANE_TOLERANCE_M = 0.003
DEPTH_SIGMA_PER_M2 = 0.0016
MAX_ANGLE_ERROR_DEG = 1.0
MAX_WALL_LEAN_DEG = 5.0
MIN_INLIER_FRACTION = 0.8
MIN_VALID_FRACTION = 0.25
MIN_INLIERS = 2000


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


def point_tolerance(
  points: np.ndarray, floor: float = PLANE_TOLERANCE_M
) -> np.ndarray:
  """Each point's distance from a plane that still counts as on it: 3 sigma of
  the depth noise at its depth (sigma = DEPTH_SIGMA_PER_M2 * z^2), and at
  least `floor`."""
  z = points[:, 2]
  return np.maximum(floor, 3.0 * DEPTH_SIGMA_PER_M2 * z**2)


def fit_plane(
  points: np.ndarray,
  tolerance=PLANE_TOLERANCE_M,
  iterations: int = 400,
  sample_size: int = 20000,
) -> tuple[np.ndarray, float, np.ndarray]:
  """RANSAC plane fit. Returns the normal (towards the camera), the distance
  from the camera and the inlier mask over `points`. `tolerance` is one
  distance or one per point (point_tolerance). Hypotheses are scored on a
  random subset of `sample_size` points (for speed), then the best is refit on
  all of them."""
  if len(points) < 3:
    raise ValueError("no plane found: fewer than 3 points")
  tolerance = np.broadcast_to(np.asarray(tolerance, float), (len(points),))
  rng = np.random.default_rng(0)
  scored, scored_tolerance = points, tolerance
  if len(points) > sample_size:
    chosen = rng.choice(len(points), sample_size, replace=False)
    scored, scored_tolerance = points[chosen], tolerance[chosen]
  best, best_count = None, 0
  for _ in range(iterations):
    sample = points[rng.choice(len(points), 3, replace=False)]
    normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
    norm = np.linalg.norm(normal)
    if norm < 1e-9:
      continue
    normal /= norm
    count = int(
      (np.abs((scored - sample[0]) @ normal) < scored_tolerance).sum()
    )
    if count > best_count:
      best, best_count = (sample[0], normal), count
  if best is None or best_count < 3:
    raise ValueError("no plane found")
  origin, normal = best
  inliers = np.abs((points - origin) @ normal) < tolerance
  normal, distance = _fit(points[inliers])
  inliers = np.abs(points @ normal + distance) < tolerance
  normal, distance = _fit(points[inliers])
  inliers = np.abs(points @ normal + distance) < tolerance
  return normal, distance, inliers


def _strip(depth, k, first, last, near, far):
  """The points in rows [first, last) (fractions of the height) with a
  reading in (near, far), and the number of pixels in the strip."""
  height = depth.shape[0]
  mask = np.isfinite(depth) & (depth > near) & (depth < far)
  mask[: int(height * first)] = False
  mask[int(height * last) :] = False
  pixels = (int(height * last) - int(height * first)) * depth.shape[1]
  return back_project(np.where(mask, depth, 0.0), k)[mask], pixels


def _plane_stats(points, normal, distance, inliers, pixels):
  residual = points[inliers] @ normal + distance
  return {
    "inliers": int(inliers.sum()),
    "inlier_fraction": float(inliers.sum() / max(len(points), 1)),
    "valid_fraction": float(len(points) / max(pixels, 1)),
    "rms_m": float(np.sqrt(np.mean(residual**2))) if residual.size else 0.0,
  }


def calibrate(
  depth: np.ndarray,
  k: np.ndarray,
  wall_rows: tuple[float, float] = (0.0, 0.5),
  ground_rows: tuple[float, float] = (0.82, 1.0),
  near: float = 0.3,
  far: float = 2.5,
  tolerance: float = PLANE_TOLERANCE_M,
) -> dict:
  """The camera's pose in the table-and-wall frame; see the module doc. `depth`
  in metres; zeros and NaNs are readings that are missing. `tolerance` is the
  plane tolerance near the camera; it grows with depth (point_tolerance)."""
  wall_pts, wall_px = _strip(depth, k, *wall_rows, near, far)
  ground_pts, ground_px = _strip(depth, k, *ground_rows, near, far)
  wall_n, wall_d, wall_in = fit_plane(
    wall_pts, point_tolerance(wall_pts, tolerance)
  )
  ground_n, ground_d, ground_in = fit_plane(
    ground_pts, point_tolerance(ground_pts, tolerance)
  )
  wall = _plane_stats(wall_pts, wall_n, wall_d, wall_in, wall_px)
  ground = _plane_stats(ground_pts, ground_n, ground_d, ground_in, ground_px)
  z_w = ground_n / np.linalg.norm(ground_n)  # up, in the optical frame
  x_w = -wall_n - (-wall_n @ z_w) * z_w  # towards the wall, level
  x_w /= np.linalg.norm(x_w)
  y_w = np.cross(z_w, x_w)
  world_from_optical = np.stack([x_w, y_w, z_w])
  r = world_from_optical @ _BODY_FROM_OPTICAL.T  # camera body in the world
  translation = [0.0, 0.0, ground_d]
  body = {"translation": translation, "rotation_matrix": r.tolist()}
  return {
    "schema_version": 2,
    "height_m": ground_d,
    "wall_distance_m": wall_d,
    "pitch_below_horizontal_deg": math.degrees(-math.asin(r[2, 0])),
    "roll_deg": math.degrees(math.atan2(r[2, 1], r[2, 2])),
    "yaw_to_wall_deg": math.degrees(math.atan2(r[1, 0], r[0, 0])),
    "wall_ground_angle_deg": math.degrees(
      math.acos(min(1.0, abs(float(wall_n @ ground_n))))
    ),
    "wall_inliers": wall["inliers"],
    "ground_inliers": ground["inliers"],
    "wall_inlier_fraction": wall["inlier_fraction"],
    "ground_inlier_fraction": ground["inlier_fraction"],
    "wall_valid_fraction": wall["valid_fraction"],
    "ground_valid_fraction": ground["valid_fraction"],
    "wall_rms_m": wall["rms_m"],
    "ground_rms_m": ground["rms_m"],
    "up_in_optical": ground_n.tolist(),
    "wall_normal_in_optical": wall_n.tolist(),
    "camera_position": translation,
    "world_t_camera_body": body,
    "world_t_camera_optical": {
      "translation": translation,
      "rotation_matrix": (r @ _BODY_FROM_OPTICAL).tolist(),
    },
    "world_t_camera_link": body,
  }


def check(result: dict, level_table: bool = False) -> list[str]:
  """The reasons not to trust a `calibrate` result (empty if it is fine).
  `level_table`: the user has checked that the table is level, so a wall-table
  angle off square is the wall's and is allowed up to MAX_WALL_LEAN_DEG; else
  the hard limit is MAX_ANGLE_ERROR_DEG (a sloping table looks the same)."""
  problems = []
  error = abs(result["wall_ground_angle_deg"] - 90.0)
  limit = MAX_WALL_LEAN_DEG if level_table else MAX_ANGLE_ERROR_DEG
  if error > limit:
    cause = (
      "or a wall that is not square to the table"
      if level_table
      else "a wall that is not square to the table, or a table that is not "
      "level, which one image cannot tell apart (a sloping table moves the "
      "pitch and height by the same angle). If the table is level (check "
      f"with a spirit level), --level_table allows a wall up to "
      f"{MAX_WALL_LEAN_DEG:g} deg off square"
    )
    problems.append(
      f"the wall and table planes are {result['wall_ground_angle_deg']:.1f} "
      f"deg apart, {error:.1f} off square (limit {limit:g} deg): "
      "no wall in the wall rows, an object in the table rows, a strip that "
      f"holds two surfaces (--wall_rows, --ground_rows), {cause}"
    )
  for name in ("wall", "ground"):
    where = "upper" if name == "wall" else "lower"
    if result[f"{name}_inliers"] < MIN_INLIERS:
      problems.append(
        f"only {result[f'{name}_inliers']} pixels on the {name} plane "
        f"(need {MIN_INLIERS}): is the {name} in the {where} rows?"
      )
    if result[f"{name}_valid_fraction"] < MIN_VALID_FRACTION:
      problems.append(
        f"only {result[f'{name}_valid_fraction']:.0%} of the {name} rows have "
        f"a depth reading (need {MIN_VALID_FRACTION:.0%}): too close, too far, "
        "or out of the sensor's range"
      )
    if result[f"{name}_inlier_fraction"] < MIN_INLIER_FRACTION:
      problems.append(
        f"only {result[f'{name}_inlier_fraction']:.0%} of the readings in the "
        f"{name} rows lie on one plane (need {MIN_INLIER_FRACTION:.0%}): an "
        "object or a second surface is in the rows (narrow "
        f"--{name}_rows to the {name} only; see the tool's doc)"
      )
  return problems


def notes(result: dict, level_table: bool = False) -> list[str]:
  """Things about a `calibrate` result worth reporting that do not fail
  check(): with `level_table`, a wall MAX_ANGLE_ERROR_DEG to MAX_WALL_LEAN_DEG
  off square (without it, check() refuses that)."""
  error = abs(result["wall_ground_angle_deg"] - 90.0)
  if level_table and MAX_ANGLE_ERROR_DEG < error <= MAX_WALL_LEAN_DEG:
    return [
      f"the wall is {error:.1f} deg off square to the table "
      f"({result['wall_ground_angle_deg']:.1f} deg): with the table level "
      "(--level_table), the pose comes from the table and the wall's heading "
      "and is unaffected, but wall_distance_m is measured to a leaning plane"
    ]
  return []


def _intrinsics(args, depth_shape) -> tuple[np.ndarray, str]:
  """The camera matrix for an offline depth image, and where it came from.
  Raises SystemExit if there is none or it does not fit the image."""
  height, width = depth_shape
  if args.intrinsics == "sim_d415":
    k, size, source = _D415_1280X720, _D415_SIZE, "built-in sim D415"
  else:
    path = (
      tool_io.resolve_path(args.intrinsics)
      if args.intrinsics
      else tool_io.intrinsics_path_for(tool_io.resolve_path(args.depth_npy))
    )
    if not path.exists():
      raise SystemExit(
        f"no camera intrinsics: {path} does not exist. Pass --intrinsics "
        "FILE (the .intrinsics.json that capture_camera writes next to "
        "depth.npy), or --intrinsics sim_d415 for the simulated D415 at "
        "1280 x 720."
      )
    k, w, h, source = tool_io.read_intrinsics(path)
    size, source = (w, h), f"{path} ({source})"
  if (width, height) != tuple(size):
    raise SystemExit(
      f"the depth image is {width} x {height} but the intrinsics ({source}) "
      f"are for {size[0]} x {size[1]}: they are of another camera mode"
    )
  return k, source


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument("--camera", default="perception_camera")
  parser.add_argument("--out", type=Path, default=Path("calibration.json"))
  parser.add_argument(
    "--depth_npy",
    type=Path,
    help="use this saved depth image (capture_camera's depth.npy), not a "
    "live capture",
  )
  parser.add_argument(
    "--depth_unit",
    choices=("auto", "m", "mm"),
    default="auto",
    help="unit of --depth_npy (auto: integers are mm, floats m unless their "
    "median is over 20)",
  )
  parser.add_argument(
    "--intrinsics",
    help="camera matrix JSON of --depth_npy (default: <depth>.intrinsics.json "
    "next to it), or 'sim_d415' for the simulated D415 at 1280 x 720",
  )
  parser.add_argument(
    "--wall_rows",
    type=float,
    nargs=2,
    default=(0.0, 0.5),
    help="rows of the image (0 top, 1 bottom) that show the wall and nothing "
    "else: stop above the wall-table corner (a low camera pitched down sees "
    "it above the middle; try 0 0.3)",
  )
  parser.add_argument(
    "--ground_rows",
    type=float,
    nargs=2,
    default=(0.82, 1.0),
    help="rows of the image that show the table, clear of objects and "
    "farther than the sensor's minimum range (D415: about 0.39 m)",
  )
  parser.add_argument(
    "--level_table",
    action="store_true",
    help="the table is level (checked with a spirit level): a wall-table "
    f"angle up to {MAX_WALL_LEAN_DEG:g} deg off square is then the wall's and "
    f"only noted (default limit {MAX_ANGLE_ERROR_DEG:g} deg: a sloping table "
    "gives the same image and tilts the pose)",
  )
  parser.add_argument(
    "--force",
    action="store_true",
    help="write the JSON even if the checks fail",
  )
  args = parser.parse_args(argv)
  out = tool_io.resolve_path(args.out)

  try:
    if args.depth_npy:
      raw = np.load(tool_io.resolve_path(args.depth_npy))
      depth, unit = tool_io.to_metres(raw, args.depth_unit)
      k, source = _intrinsics(args, depth.shape)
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
      depth, unit = tool_io.to_metres(image.array, args.depth_unit)
      k = camera.intrinsic_matrix("depth")
      if k is None:
        raise SystemExit("the camera service gave no depth intrinsics")
      width, height = camera.sensor_dimensions["depth"]
      if depth.shape != (height, width):
        raise SystemExit(
          f"the depth image is {depth.shape[::-1]} but the camera reports "
          f"{width} x {height}"
        )
      source = f"camera {args.camera}"
    print(f"intrinsics: {source}; depth read as {unit}")
    result = calibrate(depth, k, tuple(args.wall_rows), tuple(args.ground_rows))
  except ValueError as error:
    print(f"calibration failed: {error}", file=sys.stderr)
    return 1

  problems = check(result, args.level_table)
  result["notes"] = notes(result, args.level_table)
  result["intrinsics"] = {
    "k": np.asarray(k).tolist(),
    "width": depth.shape[1],
    "height": depth.shape[0],
    "source": source,
  }
  result["depth_unit_assumed"] = unit
  result["problems"] = problems
  result["forced"] = bool(problems and args.force)
  print(
    f"camera {result['height_m']:.3f} m above the table, "
    f"{result['pitch_below_horizontal_deg']:.1f} deg below horizontal, "
    f"roll {result['roll_deg']:+.1f}, yaw to the wall "
    f"{result['yaw_to_wall_deg']:+.1f} deg; wall "
    f"{result['wall_distance_m']:.3f} m ahead"
  )
  print(
    f"wall-table angle {result['wall_ground_angle_deg']:.1f} deg "
    f"(90 if the wall is square); inliers: wall {result['wall_inliers']} "
    f"({result['wall_inlier_fraction']:.0%}, rms "
    f"{result['wall_rms_m'] * 1000:.1f} mm), table "
    f"{result['ground_inliers']} ({result['ground_inlier_fraction']:.0%}, rms "
    f"{result['ground_rms_m'] * 1000:.1f} mm)"
  )
  for note in result["notes"]:
    print(f"NOTE: {note}")
  if problems:
    for problem in problems:
      print(f"CHECK FAILED: {problem}", file=sys.stderr)
    if not args.force:
      print(
        f"Nothing written. Fix the scene, or --force to write {out} anyway.",
        file=sys.stderr,
      )
      return 1
    print("--force: writing it anyway.", file=sys.stderr)
  out.write_text(json.dumps(result, indent=2))
  print(f"wrote {out}")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
