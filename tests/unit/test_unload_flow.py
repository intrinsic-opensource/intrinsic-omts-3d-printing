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


"""The unload flow's order, checks and exit codes, against a fake cell."""

import dataclasses
import math
from unittest import mock

from absl.testing import absltest, parameterized

from src.core import door, poses
from tests.unit.unload_fake_cell import PART, FakeCell, unload_config
from tools.printer import unload_flow as flow

_HAPPY = [
  "restore",
  "delete printer",
  f"delete {PART}",
  "scan",
  "spawn_printer",
  "read_status",
  "open_door",
  "look_at_bed",
  "spawn_part",
  "pick",
  "place",
  "find_handle",
  "approach_handle",
  "plan_guide",
  "guide_door",
  "release_door",
]


class FlowTest(parameterized.TestCase):
  def run_flow(self, cell: FakeCell, **options) -> tuple[int, list[str]]:
    lines: list[str] = []
    code = flow.run(
      cell, unload_config(), flow.Options(**options), say=lines.append
    )
    return code, lines

  def test_happy_path_runs_every_step_in_order(self):
    cell = FakeCell()
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_DONE, "\n".join(lines))
    self.assertEqual(cell.calls, _HAPPY)
    self.assertTrue(any("closed" in line for line in lines))

  def test_without_a_handle_look_the_door_comes_from_the_world(self):
    # No pose sees the bar at the 90 deg stop: the cell's config has no look.
    for assume in (False, True):
      with self.subTest(assume=assume):
        cell = FakeCell()
        cell.assume = assume
        cfg = unload_config(handle_look_joints=())
        lines: list[str] = []
        code = flow.run(cell, cfg, flow.Options(), say=lines.append)
        self.assertEqual(code, flow.EXIT_DONE, "\n".join(lines))
        self.assertNotIn("find_handle", cell.calls)
        self.assertEqual(cell.calls, [c for c in _HAPPY if c != "find_handle"])
        self.assertIn("no handle look: door at 89.0 deg", "\n".join(lines))
        self.assertIn(89.0, cell.door_writes)

  def test_without_a_handle_look_an_unparked_arm_is_said_so(self):
    cell = FakeCell()
    cell.fail["approach_handle"] = flow.OperationFailed("no IK")
    cell.leave_parks = False
    cell.leave_arm = (0.5,) * 6
    cfg = unload_config(handle_look_joints=())
    lines: list[str] = []
    code = flow.run(cell, cfg, flow.Options(), say=lines.append)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.GUIDE_DOOR], lines)
    self.assertIn("The arm is not parked", "\n".join(lines))

  def test_without_a_handle_look_a_drifted_door_is_not_touched(self):
    cell = FakeCell()
    cfg = unload_config(handle_look_joints=())
    lines: list[str] = []
    code = flow.run(
      cell, cfg, flow.Options(test_door_drift_deg=60.0), say=lines.append
    )
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.FIND_HANDLE], lines)
    self.assertNotIn("approach_handle", cell.calls)

  def test_exit_codes_are_distinct_per_phase(self):
    codes = list(flow.EXIT_CODES.values())
    self.assertLen(set(codes), len(flow.Phase))
    others = {
      flow.EXIT_DONE,
      flow.EXIT_BAD_ARGS,
      flow.EXIT_PLACEHOLDERS,
      flow.EXIT_REFUSED,
      flow.EXIT_SETUP_FAILED,
      flow.EXIT_DOOR_LEFT_OPEN,
      flow.EXIT_INTERRUPTED,
    }
    self.assertEmpty(set(codes) & others)
    self.assertEqual(flow.EXIT_CODES[flow.Phase.RESTORE], 10)
    self.assertEqual(flow.EXIT_CODES[flow.Phase.RELEASE_DOOR], 21)

  def test_each_failed_operation_stops_with_its_code(self):
    for method, phase in (
      ("restore", flow.Phase.RESTORE),
      ("scan", flow.Phase.SCAN),
      ("spawn_printer", flow.Phase.SPAWN_PRINTER),
      ("read_status", flow.Phase.STATUS),
      ("open_door", flow.Phase.OPEN_DOOR),
      ("look_at_bed", flow.Phase.LOOK),
      ("spawn_part", flow.Phase.SPAWN_PART),
      ("pick", flow.Phase.PICK),
      ("place", flow.Phase.PLACE),
      ("find_handle", flow.Phase.FIND_HANDLE),
      ("release_door", flow.Phase.RELEASE_DOOR),
    ):
      with self.subTest(method):
        cell = FakeCell()
        cell.fail[method] = flow.OperationFailed("ended CANCELED")
        code, _ = self.run_flow(cell)
        self.assertEqual(code, flow.EXIT_CODES[phase])
        # Nothing after it but the clean-up (delete, detach) and, for the
        # opening and from the guide on, the release.
        later = _HAPPY[_HAPPY.index(method) + 1 :]
        if method == "open_door":
          later.remove("release_door")
        self.assertEmpty(
          set(cell.calls[cell.calls.index(method) + 1 :]) & set(later)
        )

  def test_suspended_or_canceled_operations_stop_the_flow(self):
    for state in ("CANCELED", "SUSPENDED", "FAILED"):
      with self.subTest(state):
        cell = FakeCell()
        cell.fail["open_door"] = flow.OperationFailed(
          f"ended {state}", state=state
        )
        code, lines = self.run_flow(cell)
        self.assertEqual(code, flow.EXIT_CODES[flow.Phase.OPEN_DOOR])
        self.assertNotIn("look_at_bed", cell.calls)
        self.assertTrue(any(state in line for line in lines))

  def test_preflight_failures_leave_the_belief_alone(self):
    for change in (
      lambda c: setattr(c, "arm", (0.0,) * 6),
      lambda c: setattr(c, "door_deg", 5.0),
      lambda c: setattr(c, "gazebo_ok", False),
      lambda c: c.gz_parts.update({PART: ((0.3, -0.5, 0.02), (0, 0, 0, 1))}),
      lambda c: setattr(
        c, "gz_printer", poses.yaw_pose(0.78, -0.0064, 0.0, 90.0)
      ),
    ):
      cell = FakeCell()
      change(cell)
      code, _ = self.run_flow(cell)
      self.assertEqual(code, flow.EXIT_CODES[flow.Phase.RESTORE])
      self.assertEqual(cell.calls, ["restore"])  # nothing deleted

  def test_printer_pose_bounds(self):
    for x, y, z, yaw, ok in (
      (0.75, -0.0064, 0.0, 90.0, True),
      (0.725, -0.0064, 0.0, 90.0, True),
      (0.715, -0.0064, 0.0, 90.0, False),  # 35 mm closer
      (0.765, -0.0064, 0.0, 90.0, False),  # 15 mm further
      (0.75, 0.025, 0.0, 90.0, False),
      (0.75, -0.0064, 0.012, 90.0, False),
      (0.75, -0.0064, 0.0, 92.5, True),
      (0.75, -0.0064, 0.0, 93.5, False),
      (float("nan"), -0.0064, 0.0, 90.0, False),
    ):
      with self.subTest(x=x, y=y, z=z, yaw=yaw):
        cell = FakeCell()
        cell.scan_pose = poses.yaw_pose(x, y, z, yaw)
        code, _ = self.run_flow(cell, stop_after=flow.Phase.SCAN)
        self.assertEqual(
          code, flow.EXIT_DONE if ok else flow.EXIT_CODES[flow.Phase.SCAN]
        )
        self.assertNotIn("spawn_printer", cell.calls)

  def test_a_printer_not_read_back_is_deleted_again(self):
    cell = FakeCell()
    cell.spawn_offset = 0.005
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.SPAWN_PRINTER])
    self.assertEqual(cell.calls[-1], "delete printer")
    self.assertNotIn("printer", cell.belief)

  def test_status_gate_and_skip(self):
    cell = FakeCell()
    cell.status = flow.PrinterStatus(True, False, "PRINTING")
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.STATUS])
    self.assertNotIn("open_door", cell.calls)
    cell = FakeCell()
    cell.status = flow.PrinterStatus(True, False, "PRINTING")
    code, _ = self.run_flow(cell, skip_status=True)
    self.assertEqual(code, flow.EXIT_DONE)
    self.assertNotIn("read_status", cell.calls)

  def test_the_bed_is_lowered_before_the_door_opens(self):
    cell = FakeCell()
    cell.status = flow.PrinterStatus(True, False, "WAITING_FOR_BED", True)
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_DONE, "\n".join(lines))
    at = cell.calls.index("lower_bed")
    self.assertEqual(
      cell.calls[at - 1 : at + 3],
      ["read_status", "lower_bed", "read_status", "open_door"],
    )

  def test_a_real_arm_runs_every_step_on_assumed_doors(self):
    cell = FakeCell()
    cell.assume = True
    cell.gazebo_ok = False  # never read
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_DONE, "\n".join(lines))
    self.assertEqual(cell.calls, _HAPPY)
    text = "\n".join(lines)
    for skipped in (
      "the located part against the world",
      "that the part rose with the gripper",
      "where the part was left",
    ):
      self.assertIn(skipped, text)
    # The camera's handle angle, the waypoint the guide lets go at (the one
    # nearest 6 deg on the opening's arc), then shut by the hinge.
    n = door.reverse_layouts(89.0, 6.0)[0]
    at = cell.door_writes.index(door.reverse_release(89.0, 6.0, n)[1])
    self.assertIn(89.0, cell.door_writes[:at])
    self.assertEqual(cell.door_writes[-1], 0.0)
    self.assertIn("closed, door at 0.0 deg (assumed", text)

  def test_a_real_arm_takes_the_door_angle_from_the_camera(self):
    cell = FakeCell()
    cell.assume = True
    original = cell.find_handle

    def drifted():  # the real door swung back to 80 deg after the opening
      cell.door_deg = 80.0
      return original()

    cell.find_handle = drifted
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_DONE, "\n".join(lines))
    self.assertIn(80.0, cell.door_writes)
    self.assertNotIn(89.0, cell.release_measured)

  def test_a_real_arm_stops_when_the_bar_and_handle_disagree(self):
    cell = FakeCell()
    cell.assume = True
    original = cell.find_handle

    def odd():
      found = original()
      return flow.HandleFound(found.theta_deg + 5.0, found.bar, found.score)

    cell.find_handle = odd
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.FIND_HANDLE])
    self.assertNotIn("approach_handle", cell.calls)

  def test_it_waits_for_a_printing_then_cooling_printer(self):
    cell = FakeCell()
    printing = flow.PrinterStatus(True, False, "WAITING_FOR_PRINT")
    cooling = flow.PrinterStatus(True, False, "WAITING_FOR_COOLING")
    cell.statuses = [printing, printing, cooling, cell.status]
    code, lines = self.run_flow(cell, wait_ready_s=3600)
    self.assertEqual(code, flow.EXIT_DONE, "\n".join(lines))
    self.assertEqual(cell.calls.count("read_status"), 4)
    at = cell.calls.index("open_door")
    self.assertEqual(cell.calls[at - 1], "read_status")
    self.assertTrue(any("waiting for the printer" in line for line in lines))

  def test_the_wait_ends_and_the_door_stays_shut(self):
    cell = FakeCell()
    cell.status = flow.PrinterStatus(True, False, "WAITING_FOR_PRINT")
    code, _ = self.run_flow(cell, wait_ready_s=60)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.STATUS])
    # Read at 0, 15, 30, 45 and 60 s, then given up.
    self.assertEqual(cell.calls.count("read_status"), 5)
    self.assertNotIn("open_door", cell.calls)

  @parameterized.parameters("PRINTER_BLOCKED", "JOB_UNKNOWN", "JOB_MISMATCH")
  def test_a_printer_that_needs_a_person_is_not_waited_for(self, decision):
    cell = FakeCell()
    cell.status = flow.PrinterStatus(True, False, decision)
    code, _ = self.run_flow(cell, wait_ready_s=3600)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.STATUS])
    self.assertEqual(cell.calls.count("read_status"), 1)

  def test_an_unreachable_printer_is_read_three_times(self):
    cell = FakeCell()
    cell.status = flow.PrinterStatus(False, False, "PRINTER_UNREACHABLE")
    code, _ = self.run_flow(cell, wait_ready_s=3600)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.STATUS])
    self.assertEqual(cell.calls.count("read_status"), flow.UNREACHABLE_READS)

  def test_the_bed_is_lowered_once_while_waiting(self):
    cell = FakeCell()
    hot = flow.PrinterStatus(True, False, "WAITING_FOR_COOLING", True)
    cell.statuses = [hot, hot, cell.status]
    cell.lower_bed = lambda: cell._call("lower_bed")
    code, lines = self.run_flow(cell, wait_ready_s=3600)
    self.assertEqual(code, flow.EXIT_DONE, "\n".join(lines))
    self.assertEqual(cell.calls.count("lower_bed"), 1)

  def test_a_failed_bed_move_stops_before_the_door(self):
    cell = FakeCell()
    cell.status = flow.PrinterStatus(True, False, "WAITING_FOR_BED", True)
    cell.fail["lower_bed"] = flow.OperationFailed("ended FAILED")
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.STATUS])
    self.assertNotIn("open_door", cell.calls)

  def test_door_not_open_enough_stops(self):
    cell = FakeCell()
    original = cell.open_door

    def half_open():
      original()
      cell.door_deg = 80.0

    cell.open_door = half_open
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.OPEN_DOOR])

  def test_low_score_stops_before_spawning_the_part(self):
    cell = FakeCell()
    cell.found_score = 0.5
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.LOOK])
    self.assertNotIn("spawn_part", cell.calls)

  def _part_at(
    self, lateral: float, depth: float, yaw_deg: float, tilt_deg: float = 0.0
  ) -> FakeCell:
    cell = FakeCell()
    half = math.radians(tilt_deg) / 2
    leaning = (math.sin(half), 0.0, 0.0, math.cos(half))
    # The cube's bottom on the bed (tilt only in the leaning test).
    on_bed = (
      (0.006 + lateral, 0.0295 + depth, 0.1434 + 0.02),
      poses.quat_multiply(poses.yaw_pose(0, 0, 0, yaw_deg)[1], leaning),
    )
    pose = poses.compose(cell.gz_printer, on_bed)
    cell.gz_parts[PART] = pose
    cell.belief[PART] = pose
    return cell

  def test_part_where_the_arm_can_take_it_is_taken(self):
    for lateral, depth, yaw in (
      (0.0, 0.0, 0.0),
      (0.0, 0.0, 7.0),
      (0.02, 0.05, 8.0),
      (-0.029, -0.029, -12.0),
      (0.0, 0.0, 90.0 + 5.0),  # a cube looks the same a quarter turn on
    ):
      cell = self._part_at(lateral, depth, yaw)
      code, lines = self.run_flow(cell)
      self.assertEqual(code, flow.EXIT_DONE, f"{lateral, depth, yaw}: {lines}")

  def test_part_the_arm_cannot_take_is_refused_before_spawning(self):
    for lateral, depth, yaw, tilt, why in (
      (0.05, 0.0, 20.0, 0.0, "lateral"),
      (0.0, -0.05, 0.0, 0.0, "depth"),
      (0.0, 0.10, 0.0, 0.0, "depth"),
      (0.0, 0.0, 20.0, 0.0, "grasp would head"),
      (0.029, 0.0, -10.0, 0.0, "grasp would head"),
      (0.0, 0.0, 0.0, 20.0, "leans"),
    ):
      cell = self._part_at(lateral, depth, yaw, tilt)
      code, lines = self.run_flow(cell)
      self.assertEqual(code, flow.EXIT_CODES[flow.Phase.LOOK], why)
      self.assertNotIn("spawn_part", cell.calls)
      self.assertIn(why, "\n".join(lines))

  def test_door_too_wide_to_close_stops_before_touching_it(self):
    # The door stops at 90, where the arm can close it; the check guards a
    # reach shorter than the stop.
    cell = FakeCell()
    with mock.patch.object(flow, "CLOSE_MAX_DEG", 85.0):
      code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_DOOR_OUT_OF_REACH, lines)
    self.assertEqual(cell.calls[-1], "find_handle")
    self.assertIn("close it by hand", "\n".join(lines))
    self.assertNotIn("guide_door", cell.calls)
    self.assertNotIn("release_door", cell.calls)

  def test_door_just_in_reach_is_closed(self):
    cell = FakeCell()
    cell.door_after_open = door.THETA_MAX_DEG  # at its stop
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_DONE, lines)

  def test_grasp_heading_follows_the_symmetry_towards_the_part(self):
    q = poses.yaw_pose(0, 0, 0, 100.0)[1]
    self.assertAlmostEqual(
      flow.grasp_heading_degrees(((0.7, 0.0, 0.1), q), 90.0), 10.0
    )
    self.assertAlmostEqual(
      flow.grasp_heading_degrees(((0.7, 0.0, 0.1), q), 180.0), -80.0
    )
    self.assertAlmostEqual(
      flow.grasp_heading_degrees(((0.0, 0.7, 0.1), q), 180.0), 100.0
    )

  def test_part_that_did_not_rise_is_detached_and_stops(self):
    cell = FakeCell()
    cell.pick_rise = 0.004
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.PICK])
    self.assertEqual(cell.calls[-1], "detach_part")
    self.assertFalse(cell.attached)

  def test_misplaced_part_stops_before_closing(self):
    cell = FakeCell()
    cell.place_error = 0.03
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.PLACE])
    self.assertNotIn("find_handle", cell.calls)

  def test_handle_disagreeing_with_gazebo_stops_before_touching(self):
    cell = FakeCell()
    cell.handle_offset_deg = 3.0
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.FIND_HANDLE])
    self.assertNotIn("guide_door", cell.calls)

  def test_release_always_follows_the_guide(self):
    for failure, code in (
      (flow.OperationFailed("ended FAILED"), 20),
      (flow.OperationFailed("ended CANCELED"), 20),
      (KeyboardInterrupt(), flow.EXIT_INTERRUPTED),
    ):
      with self.subTest(type(failure).__name__):
        cell = FakeCell()
        cell.fail["guide_door"] = failure
        result, _ = self.run_flow(cell)
        self.assertEqual(result, code)
        self.assertEqual(cell.calls[-2:], ["guide_door", "release_door"])

  def test_release_follows_when_the_door_cannot_be_read_while_held(self):
    cell = FakeCell()
    original = cell.guide_door

    def guide(start_deg, held, waypoints=None):
      original(start_deg, held, waypoints)
      cell.gazebo_ok = False

    cell.guide_door = guide
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.GUIDE_DOOR])
    self.assertEqual(cell.calls[-1], "release_door")

  def test_unreadable_gazebo_at_release_lets_go_but_does_not_park(self):
    cell = FakeCell()
    original = cell.guide_door

    def guide(start_deg, held, waypoints=None):
      original(start_deg, held, waypoints)
      cell.gazebo_ok = False

    cell.guide_door = guide
    code, lines = self.run_flow(cell)
    self.assertEqual(cell.calls[-1], "release_door")
    self.assertEqual(cell.release_measured, [None])  # the cell: no park
    self.assertIn("not parked", "\n".join(lines))
    self.assertNotEqual(code, flow.EXIT_DONE)

  def test_interrupt_in_a_deferred_gazebo_read_stops_before_the_next_step(
    self,
  ):
    for after, next_call in (
      ("open_door", "look_at_bed"),
      ("look_at_bed", "spawn_part"),
      ("pick", "place"),
      ("place", "find_handle"),
    ):
      cell = FakeCell()
      cell.interrupt_reading_after = after
      code, lines = self.run_flow(cell)
      self.assertEqual(code, flow.EXIT_INTERRUPTED, (after, lines))
      self.assertNotIn(next_call, cell.calls, after)
      self.assertNotIn("guide_door", cell.calls)

  def test_interrupt_with_skip_close_or_stop_after_still_exits_130(self):
    for options in ({"skip_close": True}, {"stop_after": flow.Phase.PLACE}):
      cell = FakeCell()
      cell.interrupt_reading_after = "place"
      code, _ = self.run_flow(cell, **options)
      self.assertEqual(code, flow.EXIT_INTERRUPTED, options)

  def test_interrupt_after_find_handle_does_not_touch_the_door(self):
    cell = FakeCell()
    cell.interrupt_reading_after = "find_handle"
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_INTERRUPTED)
    self.assertEqual(cell.calls[-1], "find_handle")

  def test_an_unfinished_opening_lets_go_of_the_handle(self):
    for failure, code in (
      (flow.OperationFailed("ended FAILED"), 14),
      (KeyboardInterrupt(), flow.EXIT_INTERRUPTED),
    ):
      with self.subTest(type(failure).__name__):
        cell = FakeCell()
        cell.fail["open_door"] = failure
        result, lines = self.run_flow(cell)
        self.assertEqual(result, code)
        self.assertEqual(cell.calls[-2:], ["open_door", "release_door"])
        self.assertEqual(cell.release_measured, [0.0])
        self.assertIn("Letting go of the handle", "\n".join(lines))

  def test_an_opening_that_never_started_does_not_release(self):
    cell = FakeCell()
    original = cell.spawn_printer

    def spawn(root_t_printer):
      original(root_t_printer)
      cell.gazebo_ok = False  # the opening's first door reading fails

    cell.spawn_printer = spawn
    code, _ = self.run_flow(cell, skip_status=True)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.OPEN_DOOR])
    self.assertNotIn("open_door", cell.calls)
    self.assertNotIn("release_door", cell.calls)

  def test_closing_tries_layouts_until_one_plans(self):
    cell = FakeCell()
    cfg = unload_config()
    first, second, *_ = door.reverse_layouts(89.0, 6.0)
    cell.unplannable = {first}
    lines: list[str] = []
    code = flow.run(cell, cfg, flow.Options(), say=lines.append)
    self.assertEqual(code, flow.EXIT_DONE, lines)
    self.assertEqual(cell.layouts, [door.reverse_layouts(89.0, 6.0)])
    self.assertEqual(cell.planned, [first, second])
    self.assertEqual(cell.guided_with, [second])

  def test_no_plannable_layout_parks_without_touching(self):
    cell = FakeCell()
    cell.unplannable = set(range(1, 200))
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.GUIDE_DOOR])
    self.assertNotIn("guide_door", cell.calls)
    self.assertNotIn("release_door", cell.calls)
    self.assertEqual(cell.calls[-1], "leave_handle")
    self.assertEqual(cell.release_measured, [89.0])
    text = "\n".join(lines)
    self.assertIn("did not touch the door", text)
    self.assertIn("close it by hand", text)
    self.assertIn("Parked.", text)
    self.assertNotIn("may still hold", text)
    cell = FakeCell()
    cell.unplannable = set(range(1, 200))
    cell.leave_parks = False
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.GUIDE_DOOR])
    self.assertIn("stays at the handle look pose", "\n".join(lines))

  def test_failed_approach_parks_without_touching(self):
    cell = FakeCell()
    cell.fail["approach_handle"] = flow.OperationFailed("no IK")
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.GUIDE_DOOR])
    self.assertEqual(cell.calls[-2:], ["approach_handle", "leave_handle"])

  def test_interrupt_before_the_grasp_does_not_move_the_arm(self):
    cell = FakeCell()
    cell.fail["plan_guide"] = KeyboardInterrupt()
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_INTERRUPTED)
    self.assertEqual(cell.calls[-1], "plan_guide")

  def test_failure_after_the_grasp_still_backs_off(self):
    cell = FakeCell()
    cell.fail["guide_door"] = flow.OperationFailed("ended FAILED")
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.GUIDE_DOOR])
    self.assertEqual(cell.calls[-1], "release_door")
    self.assertNotIn("leave_handle", cell.calls)

  def test_test_door_drift_sets_the_door_before_the_search(self):
    for drift, code in (
      (
        60.0,
        flow.EXIT_CODES[flow.Phase.FIND_HANDLE],
      ),  # below 75: not looked for
      (80.0, 0),
    ):
      with self.subTest(drift):
        cell = FakeCell()
        result, _ = self.run_flow(cell, test_door_drift_deg=drift)
        self.assertEqual(result, code)
        i = cell.calls.index("set_test_door")
        self.assertEqual(cell.calls[i + 1], "find_handle")
    cell = FakeCell()
    self.run_flow(cell)
    self.assertNotIn("set_test_door", cell.calls)

  def test_interrupt_during_the_guide_still_releases(self):
    cell = FakeCell()
    cell.interrupt_reading_after = "guide_door"
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_INTERRUPTED)
    self.assertEqual(cell.calls[-1], "release_door")

  def test_a_stopped_plan_is_not_a_missing_plan(self):
    # An operator's cancel (or a suspend, or a lost connection) during a
    # plan stops the flow: no other layout is tried and nothing is grasped.
    for state in ("CANCELED", "SUSPENDED", "UNKNOWN"):
      with self.subTest(state):
        cell = FakeCell()
        cell.fail["plan_guide"] = flow.OperationFailed(
          f"ended {state}", state=state
        )
        code, lines = self.run_flow(cell)
        self.assertEqual(code, flow.EXIT_CODES[flow.Phase.GUIDE_DOOR])
        self.assertLen(cell.planned, 1)
        self.assertNotIn("guide_door", cell.calls)
        self.assertNotIn("release_door", cell.calls)
        # Someone wants the arm to stop: it is not parked either.
        self.assertNotIn("leave_handle", cell.calls)
        self.assertIn("stays where it is", "\n".join(lines))

  def test_a_signal_during_the_release_waits_for_its_end(self):
    for failure, code in (
      (None, flow.EXIT_INTERRUPTED),
      (KeyboardInterrupt(), flow.EXIT_INTERRUPTED),
      (flow.OperationFailed("ended FAILED"), flow.EXIT_INTERRUPTED),
    ):
      with self.subTest(repr(failure)):
        cell = FakeCell()
        if failure is not None:
          cell.fail["guide_door"] = failure
        cell.signal_during = "release_door"
        result, lines = self.run_flow(cell)
        self.assertEqual(result, code, lines)
        # The release ran to its end (the fake cell sets the door then).
        self.assertEqual(cell.calls[-1], "release_door")
        self.assertEqual(cell.door_deg, cell.door_after_release)
        self.assertEqual(cell.shielded, 0)
        self.assertNotIn("may still hold", "\n".join(lines))

  def test_a_release_without_a_park_says_so(self):
    cell = FakeCell()
    cell.release_parks = False
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.RELEASE_DOOR])
    text = "\n".join(lines)
    self.assertIn("no park could be planned", text)
    self.assertNotIn("may still hold", text)
    # After a failed guide its failure is the one reported.
    cell = FakeCell()
    cell.release_parks = False
    cell.fail["guide_door"] = KeyboardInterrupt()
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_INTERRUPTED)
    self.assertIn("no park could be planned", "\n".join(lines))

  def test_a_signal_during_the_openings_release_waits_for_its_end(self):
    cell = FakeCell()
    cell.fail["open_door"] = KeyboardInterrupt()
    cell.signal_during = "release_door"
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_INTERRUPTED)
    self.assertEqual(cell.calls[-2:], ["open_door", "release_door"])

  def test_a_signal_noted_between_operations_stops_before_the_grasp(self):
    cell = FakeCell()
    cell.signal_during = "approach_handle"
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_INTERRUPTED)
    self.assertEqual(cell.calls[-1], "approach_handle")
    self.assertNotIn("leave_handle", cell.calls)

  def test_a_door_that_moved_before_the_grasp_is_not_touched(self):
    cell = FakeCell()
    cell.door_after_approach = cell.door_after_open + 0.8
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.GUIDE_DOOR])
    self.assertNotIn("guide_door", cell.calls)
    self.assertNotIn("release_door", cell.calls)
    self.assertEqual(cell.calls[-1], "leave_handle")
    self.assertIn("just before the grasp", "\n".join(lines))
    cell = FakeCell()
    cell.door_after_approach = cell.door_after_open + 0.4
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_DONE, lines)

  def test_an_untouched_stop_is_exit_20_even_if_the_park_fails(self):
    cell = FakeCell()
    cell.unplannable = set(range(1, 200))
    cell.fail["leave_handle"] = flow.OperationFailed("ended FAILED")
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.GUIDE_DOOR])
    text = "\n".join(lines)
    self.assertIn("Could not park", text)
    self.assertIn("neither parked nor at the handle look", text)
    self.assertIn("no closing arc could be planned", text.splitlines()[-2])

  def test_the_arm_is_only_said_to_be_at_the_look_when_it_is(self):
    cell = FakeCell()
    cell.unplannable = set(range(1, 200))
    cell.leave_parks = False
    cell.leave_arm = (0.5,) * 6  # stopped on its way to the start
    _, lines = self.run_flow(cell)
    text = "\n".join(lines)
    self.assertNotIn("stays at the handle look pose", text)
    self.assertIn("neither parked nor at the handle look", text)

  def test_drift_option_is_refused_where_it_cannot_act(self):
    drift = {"test_door_drift_deg": 80.0}
    self.assertIn(
      "--skip_close",
      flow.options_error(flow.Options(skip_close=True, **drift)),
    )
    self.assertIn(
      "stop_after=place",
      flow.options_error(flow.Options(stop_after=flow.Phase.PLACE, **drift)),
    )
    for ok in (
      flow.Options(**drift),
      flow.Options(stop_after=flow.Phase.FIND_HANDLE, **drift),
      flow.Options(skip_close=True),
    ):
      self.assertIsNone(flow.options_error(ok))

  def test_any_object_at_the_outfeed_spot_blocks_the_start(self):
    cell = FakeCell()
    cell.gz_others = {"rebot_printed_part": ((0.32, -0.5, 0.01), (0, 0, 0, 1))}
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.RESTORE])
    self.assertIn("rebot_printed_part", "\n".join(lines))
    cell = FakeCell()
    cell.gz_others = {"rebot_printed_part": ((0.0, 0.5, 0.01), (0, 0, 0, 1))}
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_DONE)

  def test_door_above_ten_degrees_gets_one_correction(self):
    cell = FakeCell()
    cell.door_after_guide = 14.0
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_DONE)
    self.assertEqual(
      cell.calls[-3:], ["guide_door", "guide_door_held", "release_door"]
    )

  def test_door_left_open_has_its_own_code(self):
    cell = FakeCell()
    cell.door_after_release = 5.0
    code, lines = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_DOOR_LEFT_OPEN)
    self.assertTrue(any("left at 5.0 deg" in line for line in lines))

  def test_belief_door_is_measured_before_and_after_door_operations(self):
    cell = FakeCell()
    cell.fail["look_at_bed"] = flow.OperationFailed("ended FAILED")
    self.run_flow(cell)
    # before open_door (0), after it (89), before and after the look (89)
    self.assertEqual(cell.door_writes, [0.0, 89.0, 89.0, 89.0])

  def test_stop_after_and_skip_close(self):
    cell = FakeCell()
    code, _ = self.run_flow(cell, stop_after=flow.Phase.PLACE)
    self.assertEqual(code, flow.EXIT_DONE)
    self.assertEqual(cell.calls[-1], "place")
    cell = FakeCell()
    code, _ = self.run_flow(cell, skip_close=True)
    self.assertEqual(code, flow.EXIT_DONE)
    self.assertNotIn("find_handle", cell.calls)
    self.assertNotIn(flow.Phase.GUIDE_DOOR, flow.STOP_PHASES)
    self.assertNotIn(flow.Phase.RELEASE_DOOR, flow.STOP_PHASES)

  def test_unexpected_errors_stop_with_the_current_phase(self):
    cell = FakeCell()
    cell.fail["place"] = RuntimeError("connection lost")
    code, _ = self.run_flow(cell)
    self.assertEqual(code, flow.EXIT_CODES[flow.Phase.PLACE])

  def test_spot_errors(self):
    cfg = unload_config()
    self.assertIsNone(flow.spot_count_error(cfg, 1))
    self.assertIn("0..1", flow.spot_count_error(cfg, 2))
    same = dataclasses.replace(cfg, outfeed_positions=((0.3, -0.5),) * 2)
    self.assertIn("coincides", flow.spot_count_error(same, 0))


if __name__ == "__main__":
  absltest.main()
