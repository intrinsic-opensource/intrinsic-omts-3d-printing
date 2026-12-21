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

"""Tool frames that swing a grip point along a circular arc (numpy only).

The maths of ai.omts.generate_arc_frames, kept free of Intrinsic imports so it
can be tested on its own. All poses are 4x4 matrices in the root frame.

The grip point at angle phi (degrees, right-hand about the pivot's +z) is
G(phi) = P + Rot(axis, phi) (G0 - P). The tool's z axis is the approach
direction; the tool sits at G + (grip_depth_m - back_off) * z. The rotation is
that of src/core/door.py knob_tool_rotation_world, and RADIAL mode is the
azimuth rule of the retired scripted tool (knob_matrix, kept as the reference
in tests/unit/test_arc_frames_math.py).

The tool's orientation depends only on the mode and the pitch: it does not turn
with the pivot and has no roll about the approach axis (the tool's y axis stays
horizontal). Relative to the swinging part the grip therefore turns through the
swing (by -total in FIXED_AZIMUTH; in RADIAL, by the azimuth change minus the
total), so the grip must be free to turn on the part, like a free-spinning bar,
knob or crank. A rigid handle cannot be held through the swing. In RADIAL,
end_angle_to_radius_deg ends that turn at a set angle to the part: past it the
tool turns with the part.
"""

import dataclasses
import enum
import math

import numpy as np

# Below this, a length counts as zero (meters).
EPS_M = 1e-6
MAX_WAYPOINTS = 100
# Largest angle between neighbouring waypoints. A held grip moves along the
# chord between frames, which leaves the arc by r (1 - cos(step / 2)): at
# r = 0.454 m, 1.7 mm for 10 deg steps (0.2 mm for 3 deg, 280 mm for one 135
# deg step), small enough not to fight the pivot.
MAX_STEP_DEG = 10.0
# RADIAL: largest tool azimuth change between neighbouring frames. Near the
# radial origin's vertical the azimuth swings fast (a wrist flip, up to 180
# deg). The 135 deg door arc in 3 deg steps (r = 0.454 m, printer at d 0.80
# m, origin the robot base) peaks at 8.3 deg per step (19.3 at d 0.70, 26.0 in
# 9.6 deg steps at d 0.80), so 45 deg leaves margin and still catches flips.
# The bound is per step, not per degree of swing: the same geometry passes with
# more waypoints (smaller steps), and fails with fewer. Check it against the
# waypoint count you use, e.g. a door arc that fits at d 0.80 can fail at d 0.70
# with 14 waypoints (52 deg in the worst step).
MAX_AZIMUTH_STEP_DEG = 45.0


class Mode(enum.IntEnum):
  """Values match omts.motion.ToolOrientation.Mode."""

  RADIAL = 0
  FIXED_AZIMUTH = 1


class GripOnAxisError(ValueError):
  """The grip point lies on the pivot axis, so the arc has no radius."""


class UndefinedAzimuthError(ValueError):
  """RADIAL: the grip point is (nearly) straight above or below the origin.

  Raised when it is exactly there, or when the tool azimuth would change by
  more than MAX_AZIMUTH_STEP_DEG between neighbouring frames.
  """


@dataclasses.dataclass(frozen=True)
class ArcFrame:
  name: str
  angle_deg: float
  root_t_tool: np.ndarray  # 4x4


def tool_rotation(az_deg: float, pitch_deg: float) -> np.ndarray:
  """Tool rotation (columns x, y, z = approach) in the root frame.

  z = (cos p cos az, cos p sin az, -sin p), y = normalise(z x up) =
  normalise((z1, -z0, 0)) and x = y x z: the tool's y axis stays horizontal and
  a positive pitch points the tool down.
  """
  if not -90.0 < pitch_deg < 90.0:
    raise ValueError(f"pitch_deg {pitch_deg} is not in (-90, 90)")
  az = math.radians(az_deg)
  pitch = math.radians(pitch_deg)
  z = np.array(
    [
      math.cos(pitch) * math.cos(az),
      math.cos(pitch) * math.sin(az),
      -math.sin(pitch),
    ]
  )
  y = np.array([z[1], -z[0], 0.0])
  y /= math.hypot(y[0], y[1])
  x = np.cross(y, z)
  return np.column_stack([x, y, z])


def axis_rotation(axis: np.ndarray, angle_deg: float) -> np.ndarray:
  """Right-hand rotation by angle_deg about axis (Rodrigues)."""
  k = np.asarray(axis, dtype=np.float64)
  k = k / np.linalg.norm(k)
  a = math.radians(angle_deg)
  cross = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
  return np.eye(3) + math.sin(a) * cross + (1.0 - math.cos(a)) * (cross @ cross)


def grip_point(
  root_t_pivot: np.ndarray, grip_start: np.ndarray, angle_deg: float
) -> np.ndarray:
  """The grip point after turning by angle_deg about the pivot's +z."""
  p = root_t_pivot[:3, 3]
  r = axis_rotation(root_t_pivot[:3, 2], angle_deg)
  return p + r @ (np.asarray(grip_start, dtype=np.float64) - p)


def arc_radius(root_t_pivot: np.ndarray, grip_start: np.ndarray) -> float:
  """Distance of the grip point from the pivot axis, meters."""
  k = root_t_pivot[:3, 2] / np.linalg.norm(root_t_pivot[:3, 2])
  d = np.asarray(grip_start, dtype=np.float64) - root_t_pivot[:3, 3]
  return float(np.linalg.norm(d - (d @ k) * k))


def radial_azimuth(grip: np.ndarray, radial_origin: np.ndarray) -> float:
  """Azimuth (degrees, root frame) of the grip point seen from radial_origin."""
  dx = grip[0] - radial_origin[0]
  dy = grip[1] - radial_origin[1]
  if math.hypot(dx, dy) < EPS_M:
    raise UndefinedAzimuthError(
      "the grip point is straight above or below the radial origin"
    )
  return math.degrees(math.atan2(dy, dx))


def tool_pose(
  grip: np.ndarray,
  mode: Mode,
  azimuth_deg: float,
  pitch_deg: float,
  grip_depth_m: float,
  back_m: float,
  radial_origin: np.ndarray,
) -> np.ndarray:
  """Root-frame 4x4 of the tool holding the grip point `grip`.

  RADIAL: the approach azimuth is that of the grip point seen from
  radial_origin; FIXED_AZIMUTH: azimuth_deg. back_m backs the tool off along
  its approach axis.
  """
  grip = np.asarray(grip, dtype=np.float64)
  if mode == Mode.RADIAL:
    az = radial_azimuth(grip, radial_origin)
  else:
    az = azimuth_deg
  m = np.eye(4)
  m[:3, :3] = tool_rotation(az, pitch_deg)
  m[:3, 3] = grip + (grip_depth_m - back_m) * m[:3, 2]
  return m


def _wrap_deg(angle: float) -> float:
  """The angle wrapped into [-180, 180)."""
  return (angle + 180.0) % 360.0 - 180.0


def capped_grip_turn(
  tool_azimuths: list[float],
  radius_azimuths: list[float],
  end_angle_to_radius_deg: float,
) -> list[float]:
  """RADIAL, ending at an angle to the part: the tool azimuths (degrees) along
  the arc, the grip's turn on the part stopped where the tool's azimuth
  relative to the part's radius reaches end_angle_to_radius_deg.

  The turn at frame i is the tool's azimuth change since frame 0 minus the
  part's (its radius at the grip), each step wrapped into [-180, 180) and
  summed, so the turn is followed through the frames rather than wrapped. Its
  direction is that of the whole arc's turn; the end angle is reached after
  turning that way from the start's angle (rel0), by (end - rel0) mod 360.
  Past it the tool keeps the end angle relative to the radius: it turns with
  the part. An arc that never turns that far is unchanged. The end does not
  depend on where the radial origin is relative to the part, only the turn
  before it does.
  """
  turns = [0.0]
  for i in range(1, len(tool_azimuths)):
    turns.append(
      turns[-1]
      + _wrap_deg(
        (tool_azimuths[i] - tool_azimuths[i - 1])
        - (radius_azimuths[i] - radius_azimuths[i - 1])
      )
    )
  rel0 = _wrap_deg(tool_azimuths[0] - radius_azimuths[0])
  if turns[-1] > 0.0:
    cap = (end_angle_to_radius_deg - rel0) % 360.0
  elif turns[-1] < 0.0:
    cap = -((rel0 - end_angle_to_radius_deg) % 360.0)
  else:
    return list(tool_azimuths)
  out = [tool_azimuths[0]]
  for i in range(1, len(tool_azimuths)):
    turn = turns[i]
    capped = min(turn, cap) if cap >= 0.0 else max(turn, cap)
    if capped == turn:
      out.append(tool_azimuths[i])
    else:
      out.append(_wrap_deg(radius_azimuths[i] + rel0 + capped))
  return out


def waypoint_angles(total_angle_deg: float, num_waypoints: int) -> list[float]:
  """Waypoint i (0-based) is at total * (i + 1) / N."""
  n = num_waypoints
  return [total_angle_deg * (i + 1) / n for i in range(n)]


def frame_names(prefix: str, num_waypoints: int) -> list[str]:
  """pregrasp, grasp, wp_00 .. wp_(N-1), retreat."""
  return (
    [f"{prefix}_pregrasp", f"{prefix}_grasp"]
    + [f"{prefix}_wp_{i:02d}" for i in range(num_waypoints)]
    + [f"{prefix}_retreat"]
  )


def arc_frames(
  root_t_pivot: np.ndarray,
  grip_start: np.ndarray,
  total_angle_deg: float,
  num_waypoints: int,
  *,
  mode: Mode = Mode.RADIAL,
  azimuth_deg: float = 0.0,
  pitch_deg: float = 0.0,
  grip_depth_m: float = 0.0,
  approach_offset_m: float = 0.0,
  radial_origin: np.ndarray | None = None,
  prefix: str = "arc",
  end_angle_to_radius_deg: float | None = None,
) -> list[ArcFrame]:
  """All frames of the arc, in the order of frame_names().

  The tool does not turn with the pivot (see the module docstring): the grip
  must be free to turn on the swinging part. RADIAL only:
  end_angle_to_radius_deg (degrees in [-180, 180], or None) is where the grip's
  turn on the part ends (capped_grip_turn).

  Raises:
    ValueError: num_waypoints is outside 1..MAX_WAYPOINTS, the step
      |total_angle_deg| / num_waypoints exceeds MAX_STEP_DEG, a value or pose
      is not finite, the pitch is not in (-90, 90), or end_angle_to_radius_deg
      is set with FIXED_AZIMUTH or is not in [-180, 180].
    GripOnAxisError: the grip point lies on the pivot axis.
    UndefinedAzimuthError: RADIAL, and a grip point is straight above or below
      radial_origin, or the tool azimuth changes by more than
      MAX_AZIMUTH_STEP_DEG between neighbouring frames.
  """
  if not 1 <= num_waypoints <= MAX_WAYPOINTS:
    raise ValueError(f"num_waypoints {num_waypoints} not in 1..{MAX_WAYPOINTS}")
  values = (
    total_angle_deg,
    azimuth_deg,
    pitch_deg,
    grip_depth_m,
    approach_offset_m,
  )
  if not all(math.isfinite(v) for v in values):
    raise ValueError("angles and distances must be finite")
  if end_angle_to_radius_deg is not None:
    if mode != Mode.RADIAL:
      raise ValueError("end_angle_to_radius_deg is for RADIAL mode only")
    if not -180.0 <= end_angle_to_radius_deg <= 180.0:  # False for NaN
      raise ValueError(
        f"end_angle_to_radius_deg is {end_angle_to_radius_deg}; it must be in"
        " [-180, 180]"
      )
  step = abs(total_angle_deg) / num_waypoints
  if step > MAX_STEP_DEG:
    raise ValueError(
      f"the waypoint step |total_angle_deg| / num_waypoints is {step:g} deg;"
      f" it must be at most {MAX_STEP_DEG:g} (use more waypoints)"
    )
  root_t_pivot = np.asarray(root_t_pivot, dtype=np.float64)
  grip_start = np.asarray(grip_start, dtype=np.float64)
  origin = (
    np.zeros(3)
    if radial_origin is None
    else np.asarray(radial_origin, dtype=np.float64)
  )
  poses = {
    "pivot pose": root_t_pivot,
    "grip point": grip_start,
    "radial origin": origin,
  }
  for what, value in poses.items():
    if not np.all(np.isfinite(value)):
      raise ValueError(f"the {what} is not finite: {value.tolist()}")
  if arc_radius(root_t_pivot, grip_start) < EPS_M:
    raise GripOnAxisError("the grip point lies on the pivot axis")

  angles = (
    [0.0, 0.0]
    + waypoint_angles(total_angle_deg, num_waypoints)
    + [total_angle_deg]
  )
  backs = [approach_offset_m, 0.0] + [0.0] * num_waypoints + [approach_offset_m]
  azimuths = [azimuth_deg] * len(angles)
  if mode == Mode.RADIAL:
    azimuths = [
      radial_azimuth(grip_point(root_t_pivot, grip_start, a), origin)
      for a in angles
    ]
    if end_angle_to_radius_deg is not None:
      pivot = root_t_pivot[:3, 3]
      radius_azimuths = [
        radial_azimuth(grip_point(root_t_pivot, grip_start, a), pivot)
        for a in angles
      ]
      azimuths = capped_grip_turn(
        azimuths, radius_azimuths, end_angle_to_radius_deg
      )
    for i in range(1, len(azimuths)):
      # The % 360 wraps the azimuth difference into -180..180: a grip point
      # passing behind the origin (azimuth crossing +-180) is a small step, not
      # a 358 deg jump.
      change = abs((azimuths[i] - azimuths[i - 1] + 180.0) % 360.0 - 180.0)
      if change > MAX_AZIMUTH_STEP_DEG:
        raise UndefinedAzimuthError(
          f"the tool azimuth changes by {change:.1f} deg between frames"
          f" {i - 1} and {i} (at most {MAX_AZIMUTH_STEP_DEG:g}): the arc passes"
          " close to the radial origin's vertical"
        )
  names = frame_names(prefix, num_waypoints)
  return [
    ArcFrame(
      name=n,
      angle_deg=a,
      root_t_tool=tool_pose(
        grip_point(root_t_pivot, grip_start, a),
        Mode.FIXED_AZIMUTH,
        az,
        pitch_deg,
        grip_depth_m,
        b,
        origin,
      ),
    )
    for n, a, b, az in zip(names, angles, backs, azimuths, strict=True)
  ]
