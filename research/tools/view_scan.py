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

"""Scans view poses of the real arm's wrist D415 at a target (step 7d).

Places the D415's colour lens --distance from the target, on a line --elevation
degrees below the horizontal and --azimuth degrees about the vertical (0: the
camera between the robot's base and the target; positive: to the robot's
left), looking at the target with the image upright, and turns that into the
tool pose through the measured mount (configs/rebot/real_arm/
realsense_mount.updates.pbtxt). For each it reports whether research/tools/
kin.py's IK reaches it within the joint limits, the best solution's joint
margin, and the lowest point of the arm's link frames and of the tool. It is
offline: no cluster, and no collision checking beyond those heights.

With --straight the base, the wrist's sideways turn and its roll (joints 1, 5
and 6) stay at 0 and only the three pitch joints (2, 3, 4) are solved: the lens is --distance from the target's x-z line at --elevation,
looking straight ahead, and --azimuth is ignored. The lens is beside the tool
axis, so the target is that far off the image's centre (34 mm right with the
measured mount).

With one distance, elevation and azimuth it also prints that tool pose (root
position and xyzw quaternion), for a `view` frame.

  bazel run //research/tools:view_scan -- --target 0.56,0,0.158
  bazel run //research/tools:view_scan -- --distance 0.5 --elevation 40 \\
    --azimuth 0
"""

import argparse
import itertools
import math
import sys

import numpy as np
from scipy.optimize import least_squares

from research.tools import box_pose, cell, kin

MOUNT = cell.REPO / "configs/rebot/real_arm/realsense_mount.updates.pbtxt"


def tool_t_camera(flange_t_camera: np.ndarray) -> np.ndarray:
  """The camera's pose in the tool frame (the tool is TOOL_Z along the
  flange's z)."""
  flange_t_tool = np.eye(4)
  flange_t_tool[2, 3] = kin.TOOL_Z
  return np.linalg.inv(flange_t_tool) @ flange_t_camera


def camera_pose(
  target, distance: float, elevation_deg: float, azimuth_deg: float
) -> np.ndarray:
  """root_t_camera (optical: x right, y down, z forward) looking at `target`
  from `distance`, the line elevation_deg below horizontal, image upright."""
  e, a = math.radians(elevation_deg), math.radians(azimuth_deg)
  forward = np.array(
    [math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), -math.sin(e)]
  )
  right = np.cross(forward, [0.0, 0.0, 1.0])
  right /= np.linalg.norm(right)
  down = np.cross(forward, right)
  t = np.eye(4)
  t[:3, :3] = np.column_stack([right, down, forward])
  t[:3, 3] = np.asarray(target, float) - distance * forward
  return t


def evaluate(goal: np.ndarray, seeds: int, rng) -> dict | None:
  """The best (largest margin) IK solution for the tool pose `goal`, with the
  lowest link-frame and tool heights; None if unreachable."""
  solutions = kin.ik(goal, seeds, rng)
  if not solutions:
    return None
  q = max(solutions, key=kin.limit_margin)
  tool, frames = kin.fk(q)
  return {
    "q": q,
    "margin": kin.limit_margin(q),
    "lowest_link": min(f[2, 3] for f in frames),
    "tool_z": tool[2, 3],
  }


def straight_view(
  target, distance: float, elevation_deg: float, cam_t_tool: np.ndarray
) -> np.ndarray | None:
  """Joints (1, 5, 6 at 0) that put the lens `distance` behind the target's
  x-z position at `elevation_deg`, looking straight ahead; None if none
  within the limits."""
  e = math.radians(elevation_deg)
  want = np.array(
    [
      target[0] - distance * math.cos(e),
      target[2] + distance * math.sin(e),
      -math.sin(e),
    ]
  )
  tool_t_cam = np.linalg.inv(cam_t_tool)
  free = [1, 2, 3]  # joints 2, 3, 4: the pitch joints

  def joints(x):
    q = np.zeros(6)
    q[free] = x
    return q

  def residual(x):
    tool, _ = kin.fk(joints(x))
    cam = tool @ tool_t_cam
    return np.array([cam[0, 3], cam[2, 3], cam[2, 2]]) - want

  lower, upper = kin.LOWER[free], kin.UPPER[free]
  best = None
  for x0 in np.random.default_rng(0).uniform(lower, upper, (30, 3)):
    fit = least_squares(residual, x0, bounds=(lower, upper))
    if np.linalg.norm(fit.fun) < 1e-5:
      q = joints(fit.x)
      if best is None or kin.limit_margin(q) > kin.limit_margin(best):
        best = q
  return best


def floats(text: str) -> list[float]:
  return [float(v) for v in text.split(",")]


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument(
    "--target", default="0.56,0,0.158", help="x,y,z in root (m)"
  )
  parser.add_argument("--distance", default="0.45,0.5,0.55,0.6")
  parser.add_argument("--elevation", default="20,30,40,50,60,70")
  parser.add_argument("--azimuth", default="-30,-15,0,15,30")
  parser.add_argument("--seeds", type=int, default=30)
  parser.add_argument(
    "--straight",
    action="store_true",
    help="keep joints 1, 5 and 6 at 0 (see above)",
  )
  parser.add_argument(
    "--min_height",
    type=float,
    default=0.05,
    help="lowest allowed link-frame and tool height (m)",
  )
  args = parser.parse_args(argv)
  try:
    target = floats(args.target)
    if len(target) != 3:
      raise ValueError("--target needs x,y,z")
    grid = list(
      itertools.product(
        floats(args.distance), floats(args.elevation), floats(args.azimuth)
      )
    )
  except ValueError as error:
    print(f"error: {error}", file=sys.stderr)
    return 2

  t_cam = tool_t_camera(cell.object_pose(MOUNT, "realsense_camera"))
  cam_t_tool = np.linalg.inv(t_cam)
  rng = np.random.default_rng(0)
  print("dist  elev  azim  reach  margin  low_link  tool_z  joints")
  if args.straight:
    grid = sorted({(d, e, 0.0) for d, e, _ in grid})
  for distance, elevation, azimuth in grid:
    if args.straight:
      q = straight_view(target, distance, elevation, cam_t_tool)
      goal = kin.fk(q)[0] if q is not None else None
      best = None
      if q is not None:
        tool, frames = kin.fk(q)
        best = {
          "q": q,
          "margin": kin.limit_margin(q),
          "lowest_link": min(f[2, 3] for f in frames),
          "tool_z": tool[2, 3],
        }
    else:
      goal = camera_pose(target, distance, elevation, azimuth) @ cam_t_tool
      best = evaluate(goal, args.seeds, rng)
    head = f"{distance:4.2f}  {elevation:4.0f}  {azimuth:4.0f}"
    if best is None:
      print(f"{head}  no")
      continue
    clear = min(best["lowest_link"], best["tool_z"]) >= args.min_height
    print(
      f"{head}  {'yes' if clear else 'low'}  {best['margin']:6.2f}  "
      f"{best['lowest_link']:8.3f}  {best['tool_z']:6.3f}  "
      + " ".join(f"{v:+.3f}" for v in best["q"])
    )
    if len(grid) == 1:
      x, y, z = goal[:3, 3]
      qx, qy, qz, qw = box_pose.matrix_quaternion(goal[:3, :3])
      print(
        f"tool pose in root: position {x:.4f} {y:.4f} {z:.4f}, "
        f"quaternion xyzw {qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}"
      )
      print("joints: " + " ".join(f"{v:.4f}" for v in best["q"]))
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
