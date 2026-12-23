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

"""The printer door's geometry and hinge angle (math only).

theta is the door angle: 0 closed, 90 deg fully open (the real door's
stop, where it rests). The SDF joint is q = pi/2 - theta (closed = pi/2,
open = 0); that convention lives only here.
Door-frame points are in door_link's frame at q = pi/2 (door closed): x = 0
at the hinge, x < 0 toward the free edge, y out of the printer's front, z up.
Printer-frame points are in the printer's base_link frame.
"""

import math

Vec = tuple[float, float, float]
Mat = tuple[Vec, Vec, Vec]

# The real door, measured by hand (2026-12-18; research/REAL_ARM_DOOR.md
# 8a): its hinge pin is 283 mm across the door from the marker's centre and
# 32 mm behind the marker's face, and the marker's centre is 476 mm above the
# printer's bottom. The Core One mesh had the pin 276.95 and 40.7 mm from it
# (the marker 479.69 mm up). The pane and the handle keep their place in the
# printer and the pin moves: DOOR_SHIFT is added to every door-frame x and y
# below (the pane, the handle and the marker, as drawn on the mesh's hinge),
# and the hinge moves by minus it. The 3.7 mm in z lowers the whole door
# (the handle sits on the stock strip's top end, so it moves with the pane).
DOOR_SHIFT: tuple[float, float] = (-0.00605, -0.0087)
# door_link's origin (the hinge axis, +Z) in the printer's base_link frame.
HINGE_IN_PRINTER: Vec = (
  0.174 - DOOR_SHIFT[0],
  0.205 - DOOR_SHIFT[1],
  0.476 - 0.20069,
)
# Hinge joint limits, radians: open 90 deg (the real door's stop) to closed.
Q_LOWER = 0.0
Q_UPPER = 1.5708
# The door angle at Q_LOWER, degrees.
THETA_MAX_DEG = 90.0
# SIMULATION ONLY: the self-closing hinge variant
# (--//models/printer:hinge=self_closing, for tools/printer/unload_printer)
# keeps the door model's former 180 deg range, past the real door's stop: its
# lower limit, and the door angle there. Its config says so with
# door.hinge_open_q; the real door stops at THETA_MAX_DEG
# (research/HANDOFF.md 5i, open items).
Q_LOWER_WIDE = -1.5708
THETA_MAX_WIDE_DEG = 180.0
# The door handle is design G (models/printer/doorHandle/README.md: E
# rev 5 plus an ArUco marker plate; sim numbers from its CAD), ONE
# print: a rail threaded from above onto the stock handle's strip and held
# by its shape (a cap on the strip's top end, a lip round its U-bend, two
# spring-tongue pimples; no screws, nothing pierces the pane), two straight
# arms parallel to the pane out to a straight vertical bar HANDLE_STANDOFF_M
# beyond the pane's free edge (a plain '|]'), and a 100 x 100 x 1 mm plate on
# the rail's front face that carries the door's ArUco marker (MARKERS). The
# bar (the link crank_handle) turns freely about its own axis on the joint
# crank_pivot (in the print, on a 10 mm core from arm to arm). The door hinge
# is the fixed axis: the arms swing the bar on a circle about it, and because
# the bar turns, the gripper holding it never has to twist. Being beyond the
# free edge, the bar is not behind the pane, seen from the robot's base, at
# any door angle (tested for the door-test layout).
#
# NEVER PRESS, NEVER LIFT: the robot pulls the bar to open the door. It must
# never press the closed door (a 12 N push loads the pane's edge with about
# 77 N and the stock flange's root with about 51 MPa; 30 N reaches the
# flange's yield), and it must never lift the bar upward (the rail is held
# down only by its weight and the pimples' friction, about 8..37 N, and would
# slide up off the strip). To close the door it may guide the held bar, level,
# along the door's own arc only, and lets go BEFORE the closed position; after
# that release it never touches the door again. Pull to open, push only to
# close, and only along the closing arc (research/REAL_ARM_DOOR_CLOSE.md).
# Two trees close it: the closing tree (src/behaviors/open_door.py
# build_close_door_tree, tools/printer/close_door_bt, run on the real arm)
# lets go at door.close_release_deg (20 deg) and the magnet shuts the rest;
# the simulated unload flow (tools/printer/unload_printer) lets go at
# unload.close_release_deg (about 6 deg) and the self-closing hinge shuts the
# rest. The simulation cannot show a press's or a lift's damage (both cost
# nothing there); opening and closing swings stay level. The marker
# plate is a fragile 1 mm flag: nothing may brush or lean on it (the open
# gripper passes 17.7 mm from it at the grasp).
PANE_EDGE_X = -0.354 + DOOR_SHIFT[0]  # the pane's free edge, door frame
# E was drawn on the real pane's outer face, y 0.005 (as the door mesh); the
# simulation's pane collision has its outer face at OUTER_FACE_Y (0.0075).
# The whole handle (collisions, meshes, bar) is moved by this offset so the
# rail keeps its gap to the simulated pane: every E number in y below is
# E's CAD value plus E_SIM_OFFSET_Y.
E_DESIGN_PANE_FACE_Y = 0.005 + DOOR_SHIFT[1]
E_SIM_OFFSET_Y = 0.0025  # = OUTER_FACE_Y - E_DESIGN_PANE_FACE_Y
# Bar axis beyond the free edge (x -0.454, from the CAD check of the sim
# gripper's clearances).
HANDLE_STANDOFF_M = 0.10
HANDLE_PLANE_Y = (
  0.030 + E_SIM_OFFSET_Y + DOOR_SHIFT[1]
)  # bar axis, in front of the pane
# Bar centre height (E's z 166.445 mm), the nominal grasp; E allows a grasp
# anywhere within +-0.028 m of it along the bar.
HANDLE_GRIP_Z = 0.166445
HANDLE_BAR_LENGTH_M = 0.14089  # bar length along its axis
# The bar is a straight rectangular prism (E2, 1 mm chamfers not modelled in
# the collision), 0.040 m along crank_handle's x and 0.016 m along its y: in
# the SDF its visual and collision are not turned (yaw 0, the 40 mm side
# along the door's x at crank_pivot = 0). The fingers close across the
# 0.016 m thickness when the 0.040 m side lies along the approach, which is
# crank_pivot = HANDLE_BAR_REST_Q_RAD: the closed-door world updates start
# the joint there (within 1 deg of the approach, KNOB_APPROACH_AZ_DEG). The
# bar turns freely, so it also aligns itself when the fingers close.
HANDLE_BAR_LONG_M = 0.040
HANDLE_BAR_THIN_M = 0.016
# The radial approach's angle about the bar axis in the door-test layout
# with the bar at HANDLE_PLANE_Y (63.02 deg; E's CAD, without the y offset,
# has 63.12).
HANDLE_BAR_REST_Q_RAD = 1.0999
# Bar end to arm: a 1.6 mm DIN 125 M8 thrust washer plus 0.2 mm play.
HANDLE_GAP_M = 0.0018
# The arms: 12 mm tall and 16 mm deep (y G's 22..38 mm: the bar's 16 mm
# lies on the print bed with them), from their rounded end round the core
# (HANDLE_ARM_X_END) into the rail. Their front face y 38 mm is the whole
# gizmo's front face (the print's bed face).
HANDLE_ARM_T_M = 0.012
HANDLE_ARM_Y: tuple[float, float] = (
  0.022 + E_SIM_OFFSET_Y + DOOR_SHIFT[1],
  0.038 + E_SIM_OFFSET_Y + DOOR_SHIFT[1],
)
HANDLE_ARM_X_END = -0.462 + DOOR_SHIFT[0]
# Arm centre height above and below the bar centre (0.078245: arm faces at
# z 0.0822..0.0942 and 0.23869..0.25069).
HANDLE_ARM_DZ_M = HANDLE_BAR_LENGTH_M / 2 + HANDLE_GAP_M + HANDLE_ARM_T_M / 2
# The rail (E1): its overall extent, x from its outboard end (the lip round
# the stock handle's U-bend) to the felt pad's end, z from the bottom arm's
# lower face to the top of the cap, HANDLE_CAP_M above the strip's top end
# (the door mesh's top). Its collision follows its plan profile (build_E.json
# block_profile) with four boxes: the block inboard of the 45 deg front face
# (HANDLE_RAIL_SLOPE, outboard end to inboard end), a slab of
# HANDLE_RAIL_SLOPE_T_M under that face, a filler under the slab, and the lip
# (just outboard of the pane's edge). A single hull box
# fills the empty triangle outboard of the 45 deg face, where the
# open gripper's right finger reaches at the grasp; the planner rejected the
# grasp with it. The block's flat underside stands HANDLE_BLOCK_PANE_GAP_M off
# the pane's outer face (the felt pad bridges it).
HANDLE_BLOCK_X: tuple[float, float] = (
  -0.3595 + DOOR_SHIFT[0],
  -0.279 + DOOR_SHIFT[0],
)
HANDLE_BLOCK_Z: tuple[float, float] = (0.0822, 0.25069)
HANDLE_BLOCK_PANE_GAP_M = 0.0015
HANDLE_RAIL_SLOPE: tuple[tuple[float, float], tuple[float, float]] = (
  (-0.35777 + DOOR_SHIFT[0], 0.00717 + E_SIM_OFFSET_Y + DOOR_SHIFT[1]),
  (-0.32695 + DOOR_SHIFT[0], 0.038 + E_SIM_OFFSET_Y + DOOR_SHIFT[1]),
)
HANDLE_RAIL_SLOPE_T_M = 0.012
HANDLE_LIP_X: tuple[float, float] = (
  -0.3595 + DOOR_SHIFT[0],
  -0.354 + DOOR_SHIFT[0],
)
HANDLE_LIP_Y: tuple[float, float] = (
  0.0034 + E_SIM_OFFSET_Y + DOOR_SHIFT[1],
  0.0065 + E_SIM_OFFSET_Y + DOOR_SHIFT[1],
)
HANDLE_CAP_M = 0.0025
# The open gripper body is +-40.7 mm tall, so the arms must clear it.
GRIPPER_HALF_HEIGHT_M = 0.0407
# The bar axis (centre of the pivot), door frame.
CRANK_PIVOT_POS: Vec = (
  PANE_EDGE_X - HANDLE_STANDOFF_M,
  HANDLE_PLANE_Y,
  HANDLE_GRIP_Z,
)
# The grip point is the bar centre. The tool goes GRIP_DEPTH_M past it so the
# bar sits on the fingers' flat pads, not on their tips.
KNOB_POS: Vec = CRANK_PIVOT_POS
GRIP_DEPTH_M = 0.015
# Fixed tool orientation: level, azimuth in the world frame, the fingers
# closing horizontally across the bar. The behavior tree's generate_arc_frames
# skill points the tool from the robot's base at the grip point instead (the
# bar turns, so the wrist need not). The value is that radial azimuth at the
# closed door in the door-test layout (printer at x 0.80, y -0.0064, yaw +90
# deg; configs/rebot/printer_door_test.updates.pbtxt).
KNOB_APPROACH_AZ_DEG = -27.0
KNOB_APPROACH_PITCH_DEG = 0.0
# Faces of the pane in the door frame (outer faces the robot).
OUTER_FACE_Y = 0.0075 + DOOR_SHIFT[1]
# The marker plate (G.1): 1 mm thick, on the gizmo's front face, from the
# rail's front corner towards the hinge, its top flush with the cap's top.
# x, y, z extents in the door frame.
MARKER_PLATE_X: tuple[float, float] = (
  -0.32695 + DOOR_SHIFT[0],
  -0.22695 + DOOR_SHIFT[0],
)
MARKER_PLATE_Y: tuple[float, float] = (
  0.037 + E_SIM_OFFSET_Y + DOOR_SHIFT[1],
  0.038 + E_SIM_OFFSET_Y + DOOR_SHIFT[1],
)
MARKER_PLATE_Z: tuple[float, float] = (0.15069, 0.25069)
# ArUco marker side (black square), meters. The plate dictates it: the
# label is the marker plus a white quiet zone of MARKER_QUIET x the side on
# each edge (setup_printer, make_markers), 0.0992 m for 0.074, and must fit
# the 0.100 m plate (an 0.080 marker's label is 0.1072).
MARKER_SIZE_M = 0.074
MARKER_QUIET = 0.17
# The label (paper and tape) on the plate's front face, meters.
MARKER_LABEL_T_M = 0.0002

# The marker frame in the door frame: origin on the face, OpenCV convention
# (x right and y down in the image, z into the marker) seen from the viewer.
_OUTER_ROT: Mat = ((-1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, -1.0, 0.0))
# id -> (position in the door frame, rotation, columns = marker axes). The
# marker is on the gizmo's plate, centred on it, upright
# with the door closed; it moves with the door and is no longer on the
# glass. It identifies the printer and gives the printer's pose as a whole.
MARKERS: dict[int, tuple[Vec, Mat]] = {
  1: (
    (
      (MARKER_PLATE_X[0] + MARKER_PLATE_X[1]) / 2,
      MARKER_PLATE_Y[1] + MARKER_LABEL_T_M,
      (MARKER_PLATE_Z[0] + MARKER_PLATE_Z[1]) / 2,
    ),
    _OUTER_ROT,
  ),
}
# The bar's grasp point (KNOB_POS) from the marker's centre, door frame: the
# CAD offset (to 0.01 mm), so the grasp can be computed
# from the detected marker alone. A one-time per-printer calibration of it
# is recommended for a real cell (not built).
MARKER_TO_GRASP: Vec = tuple(KNOB_POS[i] - MARKERS[1][0][i] for i in range(3))


def knob_tool_rotation_world(az_deg: float | None = None) -> Mat:
  """Tool rotation (columns x, y, z = approach) in the world frame.

  The approach is level, at azimuth az_deg (default: KNOB_APPROACH_AZ_DEG).
  """
  az = math.radians(KNOB_APPROACH_AZ_DEG if az_deg is None else az_deg)
  pitch = math.radians(KNOB_APPROACH_PITCH_DEG)
  z = (
    math.cos(pitch) * math.cos(az),
    math.cos(pitch) * math.sin(az),
    -math.sin(pitch),
  )
  y = (z[1], -z[0], 0.0)  # z cross up, normalised
  n = math.hypot(y[0], y[1])
  y = (y[0] / n, y[1] / n, 0.0)
  x = (
    y[1] * z[2] - y[2] * z[1],
    y[2] * z[0] - y[0] * z[2],
    y[0] * z[1] - y[1] * z[0],
  )
  return tuple((x[i], y[i], z[i]) for i in range(3))


def knob_in_printer(theta_deg: float) -> Vec:
  """The handle bar's grip point (bar centre) in the printer frame at theta."""
  return point_in_printer(KNOB_POS, theta_deg)


def theta_from_bar(p_printer: Vec, tolerance_m: float = 0.015) -> float:
  """The door angle (deg) at which the handle bar's grip point is `p_printer`.

  The inverse of `knob_in_printer`, for a measured bar.

  Args:
      p_printer: The bar's centre in the printer frame, metres.
      tolerance_m: How far the point may be off the bar's circle about the
        hinge, and off the bar's height.

  Raises:
      ValueError: The point is not finite, is off the circle or the height, or
        is at an angle the door cannot have: it is not the handle, or the
        printer's pose is wrong.
  """
  if not all(math.isfinite(v) for v in p_printer):
    raise ValueError(f"the bar's position is not finite: {p_printer}")
  x, y, z = (p_printer[i] - HINGE_IN_PRINTER[i] for i in range(3))
  radial = math.hypot(x, y) - math.hypot(KNOB_POS[0], KNOB_POS[1])
  height = z - KNOB_POS[2]
  if abs(radial) > tolerance_m or abs(height) > tolerance_m:
    raise ValueError(
      f"the point is {radial * 1000:+.1f} mm off the bar's circle about the"
      f" hinge and {height * 1000:+.1f} mm off its height (limit"
      f" {tolerance_m * 1000:g} mm): not the door's handle, or the printer is"
      " not where it is thought to be"
    )
  theta = math.degrees(math.atan2(KNOB_POS[1], KNOB_POS[0]) - math.atan2(y, x))
  theta = (theta + 90.0) % 360.0 - 90.0
  # A measured bar may read a hair outside the hinge's range.
  slack = math.degrees(tolerance_m / math.hypot(KNOB_POS[0], KNOB_POS[1]))
  if not -slack <= theta <= THETA_MAX_WIDE_DEG + slack:
    raise ValueError(f"the bar is at {theta:.1f} deg, outside the door's range")
  return min(max(theta, 0.0), THETA_MAX_WIDE_DEG)


def theta_to_q(theta_deg: float, q_lower: float = Q_LOWER) -> float:
  """Hinge joint position (rad) for a door angle (deg).

  `q_lower` is the hinge's open limit: Q_LOWER (the real door's stop, 90 deg)
  or, for the self-closing simulated hinge, Q_LOWER_WIDE (180 deg).
  """
  q = Q_UPPER - math.radians(theta_deg)
  if q < q_lower - 1e-4 or q > Q_UPPER + 1e-4:
    raise ValueError(
      f"theta {theta_deg} deg is outside 0..{q_to_theta(q_lower):.0f}"
    )
  return min(max(q, q_lower), Q_UPPER)


def q_to_theta(q: float) -> float:
  """Door angle (deg) for a hinge joint position (rad)."""
  return math.degrees(Q_UPPER - q)


def rot_z(angle: float) -> Mat:
  c, s = math.cos(angle), math.sin(angle)
  return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _mat_vec(m: Mat, v: Vec) -> Vec:
  return tuple(sum(m[i][j] * v[j] for j in range(3)) for i in range(3))


def _mat_mat(a: Mat, b: Mat) -> Mat:
  return tuple(
    tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
    for i in range(3)
  )


def point_in_printer(p_door: Vec, theta_deg: float) -> Vec:
  """A door-frame point in the printer frame at door angle theta.

  door_link turns by -theta about the hinge axis (yaw = q - pi/2).
  """
  r = _mat_vec(rot_z(-math.radians(theta_deg)), p_door)
  return tuple(r[i] + HINGE_IN_PRINTER[i] for i in range(3))


def frame_in_printer(
  p_door: Vec, rot_door: Mat, theta_deg: float
) -> tuple[Vec, Mat]:
  """A door-frame pose in the printer frame at door angle theta."""
  r = rot_z(-math.radians(theta_deg))
  return point_in_printer(p_door, theta_deg), _mat_mat(r, rot_door)


def marker_in_printer(marker_id: int, theta_deg: float) -> tuple[Vec, Mat]:
  """Marker pose (OpenCV axes) in the printer frame at door angle theta."""
  p, rot = MARKERS[marker_id]
  return frame_in_printer(p, rot, theta_deg)


def mat_to_rpy(m: Mat) -> Vec:
  """SDF roll, pitch, yaw (x-y-z extrinsic) of a rotation matrix."""
  pitch = math.asin(-max(-1.0, min(1.0, m[2][0])))
  if abs(m[2][0]) < 1 - 1e-9:
    roll = math.atan2(m[2][1], m[2][2])
    yaw = math.atan2(m[1][0], m[0][0])
  else:
    roll = math.atan2(-m[1][2], m[1][1])
    yaw = 0.0
  return roll, pitch, yaw


# Closing arcs step at most this far between waypoints (open_door's guide).
CLOSE_MAX_STEP_DEG = 2.5


def closing_angles(start_deg: float, release_deg: float, n: int) -> list[float]:
  """The door angles of a closing arc's n waypoints (the last is the release)."""
  total = start_deg - release_deg
  return [start_deg - total * (i + 1) / n for i in range(n)]


def closing_layouts(
  start_deg: float,
  release_deg: float,
  avoid_deg: float | None = None,
  clear_deg: float = 1.0,
  count: int = 3,
) -> list[int]:
  """Waypoint counts for a closing arc, in the order to try them.

  Every layout steps at most CLOSE_MAX_STEP_DEG. Without an angle to avoid, or
  when the arc does not pass it, the fewest waypoints come first. Otherwise
  the layouts whose waypoints all stay `clear_deg` from `avoid_deg` come first
  (fewest waypoints first), then the clearest of the rest; `count` in all.
  """
  total = start_deg - release_deg
  fewest = max(1, math.ceil(total / CLOSE_MAX_STEP_DEG - 1e-9))
  candidates = range(fewest, 3 * fewest + 1)
  if avoid_deg is None or not release_deg < avoid_deg < start_deg:
    return list(candidates[:count])

  def clearance(n: int) -> float:
    return min(
      abs(a - avoid_deg) for a in closing_angles(start_deg, release_deg, n)
    )

  clear = [n for n in candidates if clearance(n) >= clear_deg]
  rest = sorted(
    (n for n in candidates if n not in clear), key=lambda n: -clearance(n)
  )
  return (clear + rest)[:count]
