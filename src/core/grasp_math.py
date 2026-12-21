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

"""Grasp frames for a cuboid, from its pose: the math, without any world.

The "cuboid center" grasp: the gripper takes the part by its centre, aligned
with the part's long axis, optionally pitched so the approach leans away from
the robot, with a pre-grasp backed off along the approach.

This is the rule `src/utils/dynamic_frame_calculator.py` runs as a
`bt.PythonScript` inside the executive, made a plain function so the
`ai.omts.plan_cuboid_grasp` skill (`skills/grasp/`) and tests can call it.
`tests/unit/test_grasp_math.py` checks the two give the same frames; the script
cannot import this module (it ships as one source file), so keep them in step
until the script is retired. Must not import `intrinsic.*` (`CLAUDE.md`).

Quaternions are (x, y, z, w); positions are (x, y, z) in the parent frame.
"""

import dataclasses
import math

Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]


def quat_multiply(a: Quat, b: Quat) -> Quat:
  """Hamilton product of (x, y, z, w) quaternions."""
  ax, ay, az, aw = a
  bx, by, bz, bw = b
  return (
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  )


def quat_rotate(q: Quat, v: Vec3) -> Vec3:
  """Rotates vector v by the (x, y, z, w) quaternion q."""
  rotated = quat_multiply(
    quat_multiply(q, (v[0], v[1], v[2], 0.0)), (-q[0], -q[1], -q[2], q[3])
  )
  return rotated[0], rotated[1], rotated[2]


@dataclasses.dataclass(frozen=True)
class CuboidGrasp:
  """The grasp and pre-grasp of a cuboid.

  Attributes:
      grasp_position: Where the tool goes, at the part's centre.
      pregrasp_position: The grasp backed off along the approach.
      orientation: The tool's orientation at both.
  """

  grasp_position: Vec3
  pregrasp_position: Vec3
  orientation: Quat


def cuboid_grasp(
  target_position: Vec3,
  target_orientation: Quat,
  approach_offset: float,
  tool_orientation: Quat | None = None,
  approach_tilt_degrees: float = 0.0,
  yaw_symmetry_degrees: float = 180.0,
) -> CuboidGrasp:
  """The grasp for a cuboid at the given pose, in the frame of that pose.

  The part's local X is its longest axis, local Z the medium one. The grasp is
  on the short side, aligned with the long axis in the XY plane (the medium
  axis, if the part is stood on its end).

  Args:
      target_position: The part's centre.
      target_orientation: The part's orientation.
      approach_offset: Distance of the pre-grasp back along the approach.
      tool_orientation: The tool's current orientation, if known. For a
        vertical grasp, of the four top-down candidates the one closest to it
        is taken, so the wrist turns as little as possible.
      approach_tilt_degrees: Pitch of the grasp about the jaw axis, so the
        approach leans away from the origin of the frame (the robot base) and
        the pre-grasp backs off along it. 0 is a vertical grasp. Of the
        candidates, the one whose tool X points most directly away from the
        origin is taken, whatever the tool's current orientation.
      yaw_symmetry_degrees: How far the part can turn about the vertical and
        look the same: 180 for a box, 90 for a square footprint, which lets a
        tilted grasp also take the other pair of faces.
  """
  ax = quat_rotate(target_orientation, (1.0, 0.0, 0.0))
  az = quat_rotate(target_orientation, (0.0, 0.0, 1.0))
  if abs(ax[2]) < 0.7:
    vx, vy = ax[0], ax[1]
  else:
    vx, vy = az[0], az[1]

  psi = math.atan2(vy, vx)
  half_psi = psi / 2.0
  c1: Quat = (math.cos(half_psi), math.sin(half_psi), 0.0, 0.0)
  c2: Quat = (-math.sin(half_psi), math.cos(half_psi), 0.0, 0.0)
  candidates: list[Quat] = [
    c1,
    (-c1[0], -c1[1], 0.0, 0.0),
    c2,
    (-c2[0], -c2[1], 0.0, 0.0),
  ]

  if tool_orientation is not None:
    grasp_ori = max(
      candidates,
      key=lambda c: sum(c[i] * tool_orientation[i] for i in range(4)),
    )
  else:
    grasp_ori = c1

  approach: Vec3 = (0.0, 0.0, -1.0)
  tilt = math.radians(approach_tilt_degrees)
  if tilt:
    radial = (target_position[0], target_position[1])
    tilt_candidates: list[Quat] = [c1, c2]
    if yaw_symmetry_degrees == 90.0:
      quarter: Quat = (0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5))
      tilt_candidates += [
        quat_multiply(c1, quarter),
        quat_multiply(c2, quarter),
      ]
    grasp_ori = max(
      tilt_candidates,
      key=lambda c: (
        quat_rotate(c, (1.0, 0.0, 0.0))[0] * radial[0]
        + quat_rotate(c, (1.0, 0.0, 0.0))[1] * radial[1]
      ),
    )
    grasp_ori = quat_multiply(
      grasp_ori, (0.0, math.sin(tilt / 2.0), 0.0, math.cos(tilt / 2.0))
    )
    approach = quat_rotate(grasp_ori, (0.0, 0.0, 1.0))

  grasp_position = (
    float(target_position[0]),
    float(target_position[1]),
    float(target_position[2]),
  )
  pregrasp_position = (
    grasp_position[0] - approach_offset * approach[0],
    grasp_position[1] - approach_offset * approach[1],
    grasp_position[2] - approach_offset * approach[2],
  )
  return CuboidGrasp(grasp_position, pregrasp_position, grasp_ori)


@dataclasses.dataclass(frozen=True)
class TargetLimits:
  """Where an estimated part may be for the arm to grasp it.

  An estimate outside these is refused before the arm moves, so the
  perception retry estimates again: the wrong object (in 7e the estimator
  chose a print at the back of the printer, 0.81 m out) or a part the arm
  cannot hold (the reBot's shoulder stalls beyond about 0.50 m). Each limit is
  off when unset. Positions are in the parent frame.

  Attributes:
      workspace_min: The part's centre must be at or above this corner.
      workspace_max: The part's centre must be at or below this corner.
      reach_origin: The point reach is measured from, horizontally: the arm's
        base axis, in the parent frame.
      max_reach_m: The largest horizontal distance of the part's centre from
        `reach_origin`.
      max_tilt_degrees: The largest angle between the vertical and the part's
        axis nearest to it: a cuboid lying on one of its faces is upright.
  """

  workspace_min: Vec3 | None = None
  workspace_max: Vec3 | None = None
  reach_origin: Vec3 = (0.0, 0.0, 0.0)
  max_reach_m: float | None = None
  max_tilt_degrees: float | None = None


def reach(position: Vec3, origin: Vec3) -> float:
  """The horizontal distance of `position` from the vertical through
  `origin`."""
  return math.hypot(position[0] - origin[0], position[1] - origin[1])


def tilt_degrees(orientation: Quat) -> float:
  """The angle between the vertical and whichever of the part's axes (either
  way along it) is nearest to it, in degrees: 0 for a cuboid resting on a
  face, at most about 54.7 (a cube on a corner)."""
  nearest = max(
    abs(quat_rotate(orientation, axis)[2])
    for axis in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
  )
  return math.degrees(math.acos(min(1.0, nearest)))


def target_violations(
  position: Vec3, orientation: Quat, limits: TargetLimits
) -> list[str]:
  """Each limit the part's pose breaks, described; empty if it breaks none."""
  violations = []
  if limits.workspace_min is not None and limits.workspace_max is not None:
    outside = [
      f"{axis} {value:.3f} not in [{low:.3f}, {high:.3f}]"
      for axis, value, low, high in zip(
        "xyz",
        position,
        limits.workspace_min,
        limits.workspace_max,
        strict=True,
      )
      if not low <= value <= high
    ]
    if outside:
      violations.append("outside the workspace: " + ", ".join(outside))
  if limits.max_reach_m is not None:
    distance = reach(position, limits.reach_origin)
    if distance > limits.max_reach_m:
      violations.append(
        f"{distance:.3f} m from the arm's base axis, beyond its reach of "
        f"{limits.max_reach_m:.3f} m"
      )
  if limits.max_tilt_degrees is not None:
    tilt = tilt_degrees(orientation)
    if tilt > limits.max_tilt_degrees:
      violations.append(
        f"tilted {tilt:.1f} deg from upright, more than "
        f"{limits.max_tilt_degrees:.1f} deg"
      )
  return violations
