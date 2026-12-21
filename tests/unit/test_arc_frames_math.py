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

"""generate_arc_frames' maths against the retired scripted tool (knob_matrix).

The door-test layout: the printer at world (0.80, -0.0064, 0), yaw +90 deg; the
hinge frame at door.HINGE_IN_PRINTER in the printer frame (axes of the printer);
the grip point at door.KNOB_POS in the door frame. Opening the door by theta is
a rotation of -theta about the hinge's +z (door.point_in_printer).
"""

import math
from unittest import mock

import numpy as np
from absl.testing import absltest

from skills.motion import arc_math
from src.core import door

ATOL = 1e-12
PREGRASP_M = 0.06


def knob_matrix(
  root_t_printer: np.ndarray,
  theta_deg: float,
  back_m: float = 0.0,
  az_mode: str = "radial",
) -> np.ndarray:
  """The retired scripted tool's pose, kept here as the reference maths."""
  centre = (root_t_printer @ np.append(door.knob_in_printer(theta_deg), 1.0))[
    :3
  ]
  az = None
  if az_mode == "radial":
    az = math.degrees(math.atan2(centre[1], centre[0]))
  m = np.eye(4)
  m[:3, :3] = np.array(door.knob_tool_rotation_world(az))
  m[:3, 3] = centre + (door.GRIP_DEPTH_M - back_m) * m[:3, 2]
  return m


def printer_at(x: float, y: float, yaw_deg: float) -> np.ndarray:
  a = math.radians(yaw_deg)
  m = np.eye(4)
  m[:3, :3] = [
    [math.cos(a), -math.sin(a), 0],
    [math.sin(a), math.cos(a), 0],
    [0, 0, 1],
  ]
  m[:3, 3] = [x, y, 0]
  return m


ROOT_T_PRINTER = printer_at(0.80, -0.0064, 90.0)
PRINTER_T_HINGE = np.eye(4)
PRINTER_T_HINGE[:3, 3] = door.HINGE_IN_PRINTER
ROOT_T_PIVOT = ROOT_T_PRINTER @ PRINTER_T_HINGE
# The grip frame: door.KNOB_POS in the door (hinge) frame, door closed.
GRIP_START = (ROOT_T_PIVOT @ np.append(door.KNOB_POS, 1.0))[:3]
THETAS = list(range(0, 136, 3))  # 0 .. 135 deg, step 3


def door_arc(mode=arc_math.Mode.RADIAL, azimuth_deg=0.0, pitch_deg=0.0):
  """The skill's frames for opening the door 0 -> 135 deg in 3 deg steps."""
  return arc_math.arc_frames(
    ROOT_T_PIVOT,
    GRIP_START,
    -135.0,
    45,
    mode=mode,
    azimuth_deg=azimuth_deg,
    pitch_deg=pitch_deg,
    grip_depth_m=door.GRIP_DEPTH_M,
    approach_offset_m=PREGRASP_M,
  )


class DoorEquivalenceTest(absltest.TestCase):
  def assert_same_as_knob_matrix(self, frames, az_mode):
    by_name = {f.name: f for f in frames}

    def want(theta, back=0.0):
      return knob_matrix(ROOT_T_PRINTER, theta, back, az_mode)

    np.testing.assert_allclose(
      by_name["arc_grasp"].root_t_tool, want(0), atol=ATOL
    )
    np.testing.assert_allclose(
      by_name["arc_pregrasp"].root_t_tool, want(0, PREGRASP_M), atol=ATOL
    )
    for i, theta in enumerate(THETAS[1:]):
      frame = by_name[f"arc_wp_{i:02d}"]
      self.assertAlmostEqual(frame.angle_deg, -theta, places=9)
      np.testing.assert_allclose(
        frame.root_t_tool, want(theta), atol=ATOL, err_msg=f"theta {theta}"
      )
    np.testing.assert_allclose(
      by_name["arc_retreat"].root_t_tool, want(135, PREGRASP_M), atol=ATOL
    )

  def test_grip_point_follows_the_door(self):
    for theta in THETAS:
      got = arc_math.grip_point(ROOT_T_PIVOT, GRIP_START, -theta)
      want = (ROOT_T_PRINTER @ np.append(door.knob_in_printer(theta), 1.0))[:3]
      np.testing.assert_allclose(got, want, atol=ATOL, err_msg=f"{theta}")

  def test_radial_from_root_matches_knob_matrix(self):
    self.assert_same_as_knob_matrix(door_arc(), "radial")

  def test_every_theta_one_at_a_time(self):
    for theta in THETAS:
      g = arc_math.grip_point(ROOT_T_PIVOT, GRIP_START, -theta)
      got = arc_math.tool_pose(
        g,
        arc_math.Mode.RADIAL,
        0.0,
        0.0,
        door.GRIP_DEPTH_M,
        0.0,
        np.zeros(3),
      )
      np.testing.assert_allclose(
        got,
        knob_matrix(ROOT_T_PRINTER, theta),
        atol=ATOL,
        err_msg=f"theta {theta}",
      )

  def test_fixed_azimuth_matches_knob_matrix(self):
    for az in (door.KNOB_APPROACH_AZ_DEG, 40.0, -150.0):
      with mock.patch.object(door, "KNOB_APPROACH_AZ_DEG", az):
        frames = door_arc(arc_math.Mode.FIXED_AZIMUTH, azimuth_deg=az)
        self.assert_same_as_knob_matrix(frames, "fixed")

  def test_pitch_matches_knob_matrix(self):
    # the retired tool's --pitch set door.KNOB_APPROACH_PITCH_DEG for both
    # modes.
    for pitch in (20.0, -15.0, 60.0):
      with mock.patch.object(door, "KNOB_APPROACH_PITCH_DEG", pitch):
        self.assert_same_as_knob_matrix(door_arc(pitch_deg=pitch), "radial")
        self.assert_same_as_knob_matrix(
          door_arc(
            arc_math.Mode.FIXED_AZIMUTH,
            azimuth_deg=door.KNOB_APPROACH_AZ_DEG,
            pitch_deg=pitch,
          ),
          "fixed",
        )

  def test_rotation_matches_door_py(self):
    for az in np.linspace(-180.0, 180.0, 37):
      np.testing.assert_allclose(
        arc_math.tool_rotation(az, 0.0),
        np.array(door.knob_tool_rotation_world(az)),
        atol=ATOL,
      )


class ArcMathTest(absltest.TestCase):
  def test_frame_names_and_angles(self):
    frames = arc_math.arc_frames(
      ROOT_T_PIVOT, GRIP_START, 30.0, 3, prefix="door"
    )
    self.assertEqual(
      [f.name for f in frames],
      [
        "door_pregrasp",
        "door_grasp",
        "door_wp_00",
        "door_wp_01",
        "door_wp_02",
        "door_retreat",
      ],
    )
    self.assertEqual(
      [f.angle_deg for f in frames], [0.0, 0.0, 10.0, 20.0, 30.0, 30.0]
    )

  def test_one_waypoint_is_the_final_angle(self):
    self.assertEqual(arc_math.waypoint_angles(-40.0, 1), [-40.0])

  def test_right_hand_about_the_pivot_z(self):
    pivot = np.eye(4)
    pivot[:3, :3] = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]  # +z = root -y
    # (1, 0, 0) turned +90 deg about -y goes to (0, 0, 1).
    got = arc_math.grip_point(pivot, np.array([1.0, 0, 0]), 90.0)
    np.testing.assert_allclose(got, [0, 0, 1.0], atol=ATOL)
    up = np.eye(4)
    got = arc_math.grip_point(up, np.array([1.0, 0, 0]), 90.0)
    np.testing.assert_allclose(got, [0, 1.0, 0], atol=ATOL)

  def test_radial_origin_and_back_off(self):
    pivot = np.eye(4)
    origin = np.array([0.0, -1.0, 0.0])
    frames = arc_math.arc_frames(
      pivot,
      np.array([1.0, 0.0, 0.5]),
      90.0,
      9,
      grip_depth_m=0.01,
      approach_offset_m=0.1,
      radial_origin=origin,
    )
    pre, grasp, wp, retreat = (frames[i].root_t_tool for i in (0, 1, -2, -1))
    # Start grip (1, 0, 0.5) seen from (0, -1): azimuth 45 deg.
    z = grasp[:3, 2]
    np.testing.assert_allclose(
      z, [math.sqrt(0.5), math.sqrt(0.5), 0], atol=ATOL
    )
    np.testing.assert_allclose(grasp[:3, 3], [1, 0, 0.5] + 0.01 * z, atol=ATOL)
    np.testing.assert_allclose(pre[:3, 3], grasp[:3, 3] - 0.1 * z, atol=ATOL)
    # Final grip (0, 1, 0.5) seen from (0, -1): azimuth 90 deg.
    np.testing.assert_allclose(wp[:3, 2], [0, 1, 0], atol=ATOL)
    np.testing.assert_allclose(wp[:3, 3], [0, 1.01, 0.5], atol=ATOL)
    np.testing.assert_allclose(retreat[:3, 3], [0, 0.91, 0.5], atol=ATOL)

  def test_rotation_is_proper_with_a_level_y(self):
    for az, pitch in ((0.0, 0.0), (33.0, 45.0), (-120.0, -30.0), (179.0, 89.0)):
      r = arc_math.tool_rotation(az, pitch)
      np.testing.assert_allclose(r.T @ r, np.eye(3), atol=ATOL)
      self.assertAlmostEqual(np.linalg.det(r), 1.0, places=12)
      self.assertAlmostEqual(r[2, 1], 0.0, places=12)  # y is horizontal
      self.assertAlmostEqual(r[2, 2], -math.sin(math.radians(pitch)), places=12)

  def test_errors(self):
    with self.assertRaises(arc_math.GripOnAxisError):
      arc_math.arc_frames(ROOT_T_PIVOT, ROOT_T_PIVOT[:3, 3] + [0, 0, 0.2], 9, 3)
    with self.assertRaises(arc_math.UndefinedAzimuthError):
      arc_math.arc_frames(
        np.eye(4), np.array([1.0, 0, 0]), 90, 9, radial_origin=[1.0, 0, -1]
      )
    for n in (0, -1, arc_math.MAX_WAYPOINTS + 1):
      with self.assertRaises(ValueError):
        arc_math.arc_frames(ROOT_T_PIVOT, GRIP_START, 90, n)
    with self.assertRaises(ValueError):
      arc_math.arc_frames(ROOT_T_PIVOT, GRIP_START, 90, 9, pitch_deg=90.0)
    with self.assertRaises(ValueError):
      arc_math.arc_frames(ROOT_T_PIVOT, GRIP_START, math.nan, 3)

  def test_end_angle_turns_the_tool_with_the_part(self):
    # A radial origin 1 km away: the uncapped tool azimuth stays ~0 while the
    # part's radius turns by the swing angle, so the grip turns by -angle
    # from an angle of 0 to the radius.
    far = np.array([-1000.0, 0.0, 0.0])
    grip = np.array([1.0, 0.0, 0.5])

    def azimuths(total, cap):
      frames = arc_math.arc_frames(
        np.eye(4),
        grip,
        total,
        9,
        radial_origin=far,
        end_angle_to_radius_deg=cap,
      )
      return [
        math.degrees(math.atan2(f.root_t_tool[1, 2], f.root_t_tool[0, 2]))
        for f in frames
      ]

    uncapped = azimuths(90.0, None)
    self.assertLess(max(abs(a) for a in uncapped), 0.1)
    # Ending at -30 to the radius: unchanged up to 30 deg of swing, then the
    # tool turns with the part (its azimuth is the swing angle minus 30).
    capped = azimuths(90.0, -30.0)
    for frame, want in zip(
      capped,
      [None, None, None, None, None]
      + [a - 30.0 for a in (40.0, 50.0, 60.0, 70.0, 80.0, 90.0, 90.0)],
      strict=True,
    ):
      if want is not None:
        self.assertAlmostEqual(frame, want, places=6)
    np.testing.assert_allclose(capped[:5], uncapped[:5], atol=1e-9)
    # The other way round, ending at +30: the radius ends at -90.
    back = azimuths(-90.0, 30.0)
    self.assertAlmostEqual(back[-2], -60.0, places=6)
    # An end the swing never reaches changes nothing.
    np.testing.assert_allclose(azimuths(90.0, -120.0), uncapped, atol=1e-9)
    # Positions are the uncapped ones' grip points: only the azimuth changes.
    frames = arc_math.arc_frames(
      np.eye(4), grip, 90.0, 9, radial_origin=far, end_angle_to_radius_deg=-30.0
    )
    np.testing.assert_allclose(
      frames[-2].root_t_tool[:3, 3], [0.0, 1.0, 0.5], atol=ATOL
    )

  def test_the_turn_is_followed_through_the_wrap(self):
    # The tool's azimuth crosses +-180 while the grip keeps turning one way:
    # the turn is summed step by step, not wrapped.
    tool = [170.0, 179.0, -172.0, -163.0]
    radius = [0.0, 0.0, 0.0, 0.0]
    self.assertEqual(
      arc_math.capped_grip_turn(tool, radius, -170.0),
      [170.0, 179.0, -172.0, -170.0],
    )

  def test_end_angle_does_not_depend_on_the_radial_origin(self):
    # The same door seen from different robot positions: the start differs,
    # the end is the same angle to the door's radius.
    pivot = np.eye(4)
    pivot[:3, 3] = [0.25, 0.5, 0.3]
    grip = np.array([0.25, 0.05, 0.45])
    for origin in ([0.0, 0.0, 0.0], [-0.03, 0.03, 0.0], [0.03, -0.03, 0.0]):
      with self.subTest(origin=origin):
        frames = arc_math.arc_frames(
          pivot,
          grip,
          -90.0,
          36,
          radial_origin=np.array(origin),
          end_angle_to_radius_deg=-87.0,
        )
        end = frames[-2].root_t_tool
        tool_az = math.degrees(math.atan2(end[1, 2], end[0, 2]))
        g = arc_math.grip_point(pivot, grip, -90.0)
        radius_az = math.degrees(math.atan2(g[1] - 0.5, g[0] - 0.25))
        self.assertAlmostEqual(
          (tool_az - radius_az + 180.0) % 360.0 - 180.0, -87.0, places=6
        )

  def test_end_angle_errors(self):
    for cap in (-180.5, 181.0, math.nan, math.inf):
      with self.subTest(cap=cap), self.assertRaises(ValueError):
        arc_math.arc_frames(
          ROOT_T_PIVOT, GRIP_START, 90, 9, end_angle_to_radius_deg=cap
        )
    with self.assertRaisesRegex(ValueError, "RADIAL"):
      arc_math.arc_frames(
        ROOT_T_PIVOT,
        GRIP_START,
        90,
        9,
        mode=arc_math.Mode.FIXED_AZIMUTH,
        end_angle_to_radius_deg=30.0,
      )

  def test_waypoint_count_and_step_limits(self):
    n = arc_math.MAX_WAYPOINTS
    self.assertEqual(n, 100)
    frames = arc_math.arc_frames(ROOT_T_PIVOT, GRIP_START, -360.0, n)
    self.assertLen(frames, n + 3)
    self.assertEqual(frames[-2].name, "arc_wp_99")
    self.assertEqual(arc_math.MAX_STEP_DEG, 10.0)
    # Exactly 10 deg per step passes, either sign; a hair more does not.
    for total in (100.0, -100.0):
      arc_math.arc_frames(ROOT_T_PIVOT, GRIP_START, total, 10)
      with self.assertRaisesRegex(ValueError, "step"):
        arc_math.arc_frames(ROOT_T_PIVOT, GRIP_START, total * 1.0001, 10)
    with self.assertRaisesRegex(ValueError, "step"):
      arc_math.arc_frames(ROOT_T_PIVOT, GRIP_START, -135.0, 1)

  def test_non_finite_poses(self):
    nan_pivot = ROOT_T_PIVOT.copy()
    nan_pivot[0, 3] = math.nan
    nan_axis = ROOT_T_PIVOT.copy()
    nan_axis[2, 2] = math.nan
    cases = [
      (nan_pivot, GRIP_START, None),
      (nan_axis, GRIP_START, None),
      (ROOT_T_PIVOT, GRIP_START + [math.nan, 0, 0], None),
      (ROOT_T_PIVOT, GRIP_START, np.array([0.0, math.inf, 0.0])),
    ]
    for pivot, grip, origin in cases:
      with self.assertRaisesRegex(ValueError, "not finite"):
        arc_math.arc_frames(pivot, grip, 30.0, 3, radial_origin=origin)

  def test_small_radius_is_still_an_arc(self):
    # 0.5 mm from the axis: tiny, but defined (EPS_M only catches zero).
    frames = arc_math.arc_frames(
      np.eye(4),
      np.array([0.0005, 0.0, 0.3]),
      90.0,
      9,
      mode=arc_math.Mode.FIXED_AZIMUTH,
    )
    np.testing.assert_allclose(
      frames[-2].root_t_tool[:3, 3], [0, 0.0005, 0.3], atol=ATOL
    )

  def test_radial_azimuth_jump_near_the_origin_vertical(self):
    # The arc passes 0.5 mm from the origin's vertical at its 180 deg point:
    # neighbouring waypoints 10 deg apart see ~95 deg of azimuth change.
    pivot = np.eye(4)
    pivot[:3, 3] = [1.0, 0.0, 0.0]
    r = 1.0005
    start = math.radians(200.0)
    grip = np.array([1.0 + r * math.cos(start), r * math.sin(start), 0.2])
    with self.assertRaisesRegex(arc_math.UndefinedAzimuthError, "changes by"):
      arc_math.arc_frames(pivot, grip, -40.0, 4)
    # FIXED_AZIMUTH has no such limit.
    arc_math.arc_frames(pivot, grip, -40.0, 4, mode=arc_math.Mode.FIXED_AZIMUTH)
    # The door arc stays well inside the limit (8.3 deg per 3 deg step).
    az = [
      math.degrees(math.atan2(f.root_t_tool[1, 2], f.root_t_tool[0, 2]))
      for f in door_arc()
    ]
    steps = [
      abs((b - a + 180.0) % 360.0 - 180.0)
      for a, b in zip(az[:-1], az[1:], strict=True)
    ]
    self.assertLess(max(steps), 10.0)
    self.assertGreater(max(steps), 5.0)

  def _near_origin_arc(self, start_deg, total_deg, n):
    # Pivot at (1, 0); the circle passes 0.5 mm from the origin's vertical at
    # polar angle 180 deg about the pivot. The grip starts at start_deg.
    pivot = np.eye(4)
    pivot[:3, 3] = [1.0, 0.0, 0.0]
    r = 1.0005
    s = math.radians(start_deg)
    grip = np.array([1.0 + r * math.cos(s), r * math.sin(s), 0.2])
    return arc_math.arc_frames(pivot, grip, total_deg, n)

  def test_azimuth_guard_covers_the_first_and_the_last_step(self):
    # Each arc has one azimuth flip (~170 deg) and 10 deg waypoint steps; the
    # flip is in the step grasp -> wp_00 (frames 1 and 2) or wp_02 -> wp_03,
    # the last waypoint step (frames 4 and 5), and nowhere else.
    with self.assertRaisesRegex(
      arc_math.UndefinedAzimuthError, "frames 1 and 2"
    ):
      self._near_origin_arc(185.0, -40.0, 4)
    with self.assertRaisesRegex(
      arc_math.UndefinedAzimuthError, "frames 4 and 5"
    ):
      self._near_origin_arc(145.0, 40.0, 4)
    # Control: the same circle, with the flip outside the swept arc.
    self._near_origin_arc(165.0, -40.0, 4)
    self._near_origin_arc(125.0, 40.0, 4)


if __name__ == "__main__":
  absltest.main()
