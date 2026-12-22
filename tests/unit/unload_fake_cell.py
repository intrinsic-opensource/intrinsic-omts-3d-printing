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


"""A scripted cell for the unload flow's tests: no cluster, no simulation."""

import contextlib
import dataclasses
from typing import Any

from src.core import door, poses
from src.core.config import UnloadConfig, UnloadPartConfig
from tools.printer import unload_flow as flow

START = (1.5708, -0.05, -0.05, 0.0, 0.0, 0.0)
# Where approach_handle leaves the arm, and a release that did not park.
PREGRASP = (0.7,) * 6
BACKED_OFF = (0.6,) * 6
PRINTER = poses.yaw_pose(0.75, -0.0064, 0.0, 90.0)


def unload_config(**changes: Any) -> UnloadConfig:
  cfg = UnloadConfig(
    start_joints=START,
    printer_asset_id="ai.intrinsic.printer",
    nominal_printer_position=(0.75, -0.0064, 0.0),
    nominal_printer_yaw_degrees=90.0,
    scan_joints=((0.1,) * 6, (0.2,) * 6),
    printer_t_view_position=(-0.02579, 0.41124, 0.4267),
    printer_t_view_quaternion=(0.56743, -0.56743, 0.421928, 0.421928),
    bed_centre=(0.006, 0.0295, 0.1434),
    bed_half_extents=(0.115, 0.105),
    parts=(
      UnloadPartConfig(
        name="test_cuboid_40x40x40",
        asset_id="ai.intrinsic.test_cuboid_40x40x40",
        size_m=(0.04, 0.04, 0.04),
        yaw_symmetry_degrees=90.0,
      ),
    ),
    handle_look_joints=((0.3,) * 6,),
    close_release_deg=6.0,
    outfeed_positions=((0.3, -0.5), (0.2, -0.5)),
    outfeed_yaw_degrees=-90.0,
  )
  return dataclasses.replace(cfg, **changes)


PART = "test_cuboid_40x40x40"


class FakeCell:
  """The happy path; tests change attributes to break one step.

  `fail` names cell methods that raise OperationFailed (or the given
  exception). Gazebo's clock advances 1.5 s per reading.
  """

  def __init__(self) -> None:
    self.calls: list[str] = []
    self.fail: dict[str, BaseException] = {}
    self.clock = 0.0
    self.arm = START
    self.door_deg = 0.0
    self.gazebo_ok = True
    # A real arm: world() is the belief world (assumed, not measured), and
    # the trees write the belief door as the deployed ones do.
    self.assume = False
    self.door_after_open = 115.0
    self.door_after_guide = 6.0
    self.door_after_release = 0.0
    self.scan_pose = PRINTER
    self.found_score = 0.95
    self.status = flow.PrinterStatus(True, True, "UNLOAD")
    self.statuses: list[flow.PrinterStatus] = []
    self.slept = 0.0
    self.spawn_offset = 0.0
    self.pick_rise = 0.015
    self.place_error = 0.0
    self.handle_offset_deg = 0.0
    self.door_writes: list[float] = []
    # Other objects standing in the world, by name.
    self.gz_others: dict[str, poses.Pose] = {}
    # A Ctrl-C during the first Gazebo read right after this call.
    self.interrupt_reading_after: str | None = None
    self.release_measured: list[float | None] = []
    self.layouts: list[list[int]] = []
    self.planned: list[int] = []
    self.unplannable: set[int] = set()
    self.guided_with: list[int | None] = []
    self.leave_parks = True
    self.release_parks = True
    # Where a leave that does not park leaves the arm (the handle look).
    self.leave_arm: tuple[float, ...] = (0.3,) * 6
    # The door after the approach (it drifted while the arm came).
    self.door_after_approach: float | None = None
    # A signal the shield noted while this call ran.
    self.signal_during: str | None = None
    self.noted = False
    self.shielded = 0
    bed = poses.compose(PRINTER, ((0.006, 0.0295, 0.1434 + 0.02), (0, 0, 0, 1)))
    self.gz_parts = {PART: bed}
    self.gz_printer = PRINTER
    self.belief: dict[str, poses.Pose] = {"printer": PRINTER, PART: bed}
    self.belief_door = 0.0
    self.belief_crank = door.HANDLE_BAR_REST_Q_RAD
    self.attached = False

  def _call(self, name: str) -> None:
    self.calls.append(name)
    if name == self.signal_during:
      if not self.shielded:
        raise KeyboardInterrupt
      self.noted = True
    if name in self.fail:
      raise self.fail[name]

  @contextlib.contextmanager
  def shield(self):
    self.shielded += 1
    try:
      yield lambda: self.noted
    finally:
      self.shielded -= 1

  def sleep(self, seconds: float) -> None:
    self.slept += seconds

  def restore(self) -> None:
    self._call("restore")

  def scan(self) -> poses.Pose:
    self._call("scan")
    return self.scan_pose

  def spawn_printer(self, root_t_printer: poses.Pose) -> None:
    self.belief["printer"] = root_t_printer
    if self.spawn_offset:
      self.belief["printer"] = (
        (root_t_printer[0][0] + self.spawn_offset, *root_t_printer[0][1:]),
        root_t_printer[1],
      )
    self.belief_door = 0.0
    self._call("spawn_printer")

  def read_status(self) -> flow.PrinterStatus:
    self._call("read_status")
    if self.statuses:  # a sequence, one per read; the last one stays
      self.status = self.statuses.pop(0)
    return self.status

  def lower_bed(self) -> None:
    self._call("lower_bed")
    self.status = flow.PrinterStatus(True, True, "READY_TO_UNLOAD")

  def open_door(self) -> None:
    self._call("open_door")
    self.door_deg = self.door_after_open
    self.belief_door = self.door_after_open  # the swing's update_world

  def look_at_bed(self) -> flow.PartFound:
    self._call("look_at_bed")
    return flow.PartFound(PART, self.gz_parts[PART], self.found_score, 0.5, 0.8)

  def spawn_part(self, part: UnloadPartConfig, pose: poses.Pose) -> None:
    self._call("spawn_part")
    self.belief["unload_part"] = pose

  def pick(self, part: UnloadPartConfig, pose: poses.Pose, spot: int) -> None:
    self.attached = True
    self._call("pick")
    (x, y, z), q = self.gz_parts[PART]
    self.gz_parts[PART] = ((x, y, z + self.pick_rise), q)
    self.belief["unload_part"] = self.gz_parts[PART]

  def place(self, part: UnloadPartConfig, spot: int) -> None:
    self._call("place")
    self.attached = False
    x, y = (0.3, -0.5) if spot == 0 else (0.2, -0.5)
    self.gz_parts[PART] = ((x + self.place_error, y, 0.02), (0, 0, 0, 1))

  def find_handle(self) -> flow.HandleFound:
    self._call("find_handle")
    theta = self.door_deg + self.handle_offset_deg
    bar = poses.compose(PRINTER, (door.knob_in_printer(theta), (0, 0, 0, 1)))
    return flow.HandleFound(theta, bar[0], 0.9)

  def approach_handle(self, start_deg: float, layouts: list[int]) -> None:
    self.layouts.append(list(layouts))
    self._call("approach_handle")
    self.arm = PREGRASP
    if self.door_after_approach is not None:
      self.door_deg = self.door_after_approach

  def plan_guide(self, start_deg: float, waypoints: int) -> None:
    self.planned.append(waypoints)
    if waypoints in self.unplannable:
      self.calls.append("plan_guide")
      raise flow.OperationFailed(f"no IK ({waypoints} waypoints)")
    self._call("plan_guide")

  def guide_door(
    self, start_deg: float, held: bool, waypoints: int | None = None
  ) -> None:
    if not held:
      self.guided_with.append(waypoints)
    self._call("guide_door_held" if held else "guide_door")
    self.door_deg = 7.0 if held else self.door_after_guide

  def leave_handle(self, measured_deg: float) -> None:
    self.release_measured.append(measured_deg)
    self._call("leave_handle")
    self.belief_door = measured_deg
    self.arm = START if self.leave_parks else self.leave_arm

  def set_test_door(self, theta_deg: float) -> None:
    self._call("set_test_door")
    self.door_deg = theta_deg

  def release_door(self, measured_deg: float | None) -> None:
    self.release_measured.append(measured_deg)
    self._call("release_door")
    if measured_deg is not None:
      self.belief_door = measured_deg
    self.door_deg = self.door_after_release
    if measured_deg is not None and self.release_parks:
      self.arm = START  # parked
    else:
      self.arm = BACKED_OFF

  def arm_joints(self) -> tuple[float, ...]:
    return self.arm

  def object_names(self) -> list[str]:
    return list(self.belief)

  def object_pose(self, name: str) -> poses.Pose:
    return self.belief[name]

  def held_objects(self) -> list[str]:
    return []

  def printer_state(self) -> flow.PrinterState:
    return flow.PrinterState(
      self.belief["printer"],
      "rebot_ground",
      self.belief_door,
      self.belief_crank,
    )

  def delete_object(self, name: str) -> None:
    self.calls.append(f"delete {name}")
    del self.belief[name]

  def detach_part(self) -> None:
    self.calls.append("detach_part")
    self.attached = False

  def write_door(self, reading: flow.WorldReading) -> None:
    self.belief_door = reading.door_deg
    self.door_writes.append(reading.door_deg)

  def world(self) -> flow.WorldReading | None:
    if self.interrupt_reading_after in self.calls[-1:]:
      self.interrupt_reading_after = None
      raise KeyboardInterrupt
    if self.assume:
      if "printer" not in self.belief:
        return None
      return flow.WorldReading(
        self.clock,
        self.belief_door,
        self.belief_crank,
        self.belief["printer"],
        {PART: self.belief[PART]} if PART in self.belief else {},
        {},
        measured=False,
      )
    if not self.gazebo_ok:
      return None
    self.clock += 1.5
    return flow.WorldReading(
      self.clock,
      self.door_deg,
      door.HANDLE_BAR_REST_Q_RAD,
      self.gz_printer,
      dict(self.gz_parts),
      dict(self.gz_others),
    )
