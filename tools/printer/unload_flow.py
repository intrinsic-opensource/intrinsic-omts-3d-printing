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


"""The order, the checks and the exit codes of the explore-and-unload flow.

No cluster calls here: `run` drives a `Cell` (the real one is in
unload_printer.py, the tests use a fake) and decides between its operations
whether to go on. Every check prints one line with what was measured and the
limit. A check that cannot be made fails; the belief world is never taken in
place of a Gazebo reading.
"""

import contextlib
import dataclasses
import enum
import math
from collections.abc import Callable
from typing import Protocol

from src.core import door, outfeed, poses
from src.core.config import UnloadConfig, UnloadPartConfig

PRINTER = "printer"
PART = "unload_part"
GROUND = "rebot_ground"


class Phase(enum.StrEnum):
  """The flow's steps, in order; the values of --stop_after."""

  RESTORE = "restore"
  SCAN = "scan"
  SPAWN_PRINTER = "spawn_printer"
  STATUS = "status"
  OPEN_DOOR = "open_door"
  LOOK = "look"
  SPAWN_PART = "spawn_part"
  PICK = "pick"
  PLACE = "place"
  FIND_HANDLE = "find_handle"
  GUIDE_DOOR = "guide_door"
  RELEASE_DOOR = "release_door"


# The release always follows the guide, so neither is a place to stop.
STOP_PHASES = tuple(
  p for p in Phase if p not in (Phase.GUIDE_DOOR, Phase.RELEASE_DOOR)
)

EXIT_DONE = 0
EXIT_BAD_ARGS = 2
EXIT_PLACEHOLDERS = 3
EXIT_REFUSED = 4
EXIT_SETUP_FAILED = 6
EXIT_CODES: dict[Phase, int] = {
  phase: 10 + index for index, phase in enumerate(Phase)
}
EXIT_DOOR_LEFT_OPEN = 22
EXIT_DOOR_OUT_OF_REACH = 23
EXIT_INTERRUPTED = 130

# Limits of the checks (the plan's safety review). Lengths in m, angles in deg.
# Just over 0.05: the real arm rests with joints 2 and 3 at 0.05, off the
# shoulder's stop (configs/rebot/real_arm/README.md; unload.start_joints), and
# a simulated deployment leaves them at the model's 0.
ARM_START_TOL_RAD = 0.06
DOOR_CLOSED_BEFORE_DEG = 2.0
RESET_POSITION_TOL = 0.015
SPOT_CLEAR_RADIUS = 0.10
PRINTER_X = (-0.030, 0.010)
PRINTER_Y = (-0.030, 0.030)
PRINTER_Z = (-0.010, 0.010)
PRINTER_YAW_DEG = 3.0
PRINTER_TILT_DEG = 3.0
READBACK_POSITION_TOL = 0.001
READBACK_ANGLE_TOL_DEG = 0.1
READBACK_DOOR_DEG = 0.5
READBACK_CRANK_RAD = 0.02
STEADY_WAIT_S = 1.2
# Waiting for the printer (status step): how often it is read, which
# decisions are worth waiting for, and how many unanswered reads in a row
# stop the flow (a printer gone for good is not waited for).
STATUS_POLL_S = 15.0
WAIT_FOR = ("WAITING_FOR_PRINT", "WAITING_FOR_COOLING", "WAITING_FOR_BED")
UNREACHABLE_READS = 3
STEADY_MIN_S = 1.0
STEADY_TOL_DEG = 0.5
STEADY_TRIES = 8
# The door opens to its 90 deg stop; a swing that ends short of 88 leaves too
# little room for the pick.
DOOR_OPEN_DEG = (88.0, door.THETA_MAX_DEG)
PART_AGREE_POSITION = 0.010
PART_AGREE_YAW_DEG = 5.0
PART_STANDOFF = (-0.005, 0.010)
PART_MIN_RISE = 0.010
PART_HELD_TOL = 0.020
PART_PLACED_TOL = 0.015
PART_REST_HEIGHT_TOL = 0.005
HANDLE_DEG = (75.0, door.THETA_MAX_DEG)
HANDLE_OFF_CIRCLE = 0.015
HANDLE_AGREE_DEG = 2.0
# The door may move this much between its measurement and the grasp.
GRASP_DOOR_MOVED_DEG = 0.5
# Where a part can be taken from (plan/geometry.json lift_retract
# usable_bed_region: the gripper stays 5 mm from the towers), relative to the
# bed's centre in the printer frame: lateral is the printer's x, depth its y
# (+ towards the robot). The grasp's heading must follow the lateral offset.
GRASP_DEPTH = (-0.030, 0.090)
GRASP_LATERAL = 0.030
GRASP_HEADING_DEG_PER_CM = 4.0
GRASP_HEADING_TOL_DEG = 8.0
PART_MAX_TILT_DEG = 5.0
# The arm can grasp the bar and guide the door from at most this angle: the
# door's 90 deg stop (geometry.json closing reached 122 deg on the former
# 180 deg hinge).
CLOSE_MAX_DEG = door.THETA_MAX_DEG
RELEASE_MAX_DEG = 10.0
DOOR_CLOSED_AFTER_DEG = 1.0


def grasp_heading_degrees(
  root_t_part: poses.Pose, yaw_symmetry_degrees: float
) -> float:
  """Where the tilted cuboid grasp's tool x points, in root (degrees).

  The rule of src/core/grasp_math.cuboid_grasp with a tilt: of the part's
  headings that look the same, the one nearest the direction from the robot's
  base to the part.
  """
  period = 90.0 if yaw_symmetry_degrees == 90.0 else 180.0
  x, y, _ = root_t_part[0]
  radial = math.degrees(math.atan2(y, x))
  yaw = poses.yaw_degrees(root_t_part[1])
  return radial + poses.angle_difference(yaw, radial, period)


# How an operation ended when it ended FAILED: its tree failed. Any other
# state (CANCELED, SUSPENDED, UNKNOWN) means it was stopped or lost.
FAILED = "FAILED"


class OperationFailed(Exception):
  """A cell operation that did not succeed, or whose result is unusable.

  Attributes:
      state: How the operation ended: FAILED, or CANCELED, SUSPENDED, UNKNOWN.
  """

  def __init__(self, message: str, state: str = FAILED) -> None:
    super().__init__(message)
    self.state = state


class PhaseFailed(Exception):
  """The flow stops here, with `code` as the exit code.

  Attributes:
      state: The failed operation's end state; None for a failed check.
  """

  def __init__(self, code: int, message: str, state: str | None = None) -> None:
    super().__init__(message)
    self.code = code
    self.state = state


@dataclasses.dataclass(frozen=True)
class WorldReading:
  """The world as the flow can know it, in the world frame (root).

  In simulation it is measured: what Gazebo shows. On a real arm nothing
  measures the door or the parts, so it is assumed from the belief world (the
  door where the last tree left it, the parts where the belief has them):
  `measured` is False, and the checks that compare the belief with the world
  are skipped.
  """

  stamp_s: float
  door_deg: float
  crank_q: float
  printer: poses.Pose
  parts: dict[str, poses.Pose]
  # Every other object standing in the world (not the printer, the ground or
  # the robot).
  others: dict[str, poses.Pose] = dataclasses.field(default_factory=dict)
  measured: bool = True

  @property
  def source(self) -> str:
    return "Gazebo" if self.measured else "assumed"


@dataclasses.dataclass(frozen=True)
class PrinterState:
  """The belief world's printer."""

  root_t_printer: poses.Pose
  parent: str
  door_deg: float
  crank_q: float


@dataclasses.dataclass(frozen=True)
class PartFound:
  name: str
  root_t_part: poses.Pose
  score: float
  margin: float
  coverage: float


@dataclasses.dataclass(frozen=True)
class HandleFound:
  theta_deg: float
  bar: poses.Vec  # in root
  score: float


@dataclasses.dataclass(frozen=True)
class PrinterStatus:
  connected: bool
  ready_for_unload: bool
  decision: str
  # Finished, and the service has an unload height the bed is not at yet
  # (PrusaLink axis_z below unload_bed_z_mm).
  bed_needs_lowering: bool = False


class Cell(Protocol):
  """The cluster, as the flow needs it.

  Operations raise `OperationFailed` unless they ended SUCCEEDED, and
  KeyboardInterrupt after they were cancelled by a signal. Inside `shield`,
  SIGINT and SIGTERM are only noted, and `release_door` runs to its end;
  the other operations still cancel on a signal.
  """

  def shield(self) -> contextlib.AbstractContextManager[Callable[[], bool]]:
    """Defers SIGINT and SIGTERM; yields whether one came."""
    ...

  def sleep(self, seconds: float) -> None: ...

  # Operations.
  def restore(self) -> None: ...
  def scan(self) -> poses.Pose: ...
  def spawn_printer(self, root_t_printer: poses.Pose) -> None: ...
  def read_status(self) -> PrinterStatus: ...
  def lower_bed(self) -> None: ...
  def open_door(self) -> None: ...
  def look_at_bed(self) -> PartFound: ...
  def spawn_part(self, part: UnloadPartConfig, pose: poses.Pose) -> None: ...
  def pick(
    self, part: UnloadPartConfig, pose: poses.Pose, spot: int
  ) -> None: ...
  def place(self, part: UnloadPartConfig, spot: int) -> None: ...
  def find_handle(self) -> HandleFound: ...
  def approach_handle(self, start_deg: float, layouts: list[int]) -> None: ...
  def plan_guide(self, start_deg: float, waypoints: int) -> None: ...
  def guide_door(
    self, start_deg: float, held: bool, waypoints: int | None = None
  ) -> None: ...
  def leave_handle(self, measured_deg: float) -> None: ...
  def set_test_door(self, theta_deg: float) -> None: ...
  def release_door(self, measured_deg: float | None) -> None: ...

  # Belief world.
  def arm_joints(self) -> tuple[float, ...]: ...
  def object_names(self) -> list[str]: ...
  def object_pose(self, name: str) -> poses.Pose: ...
  def held_objects(self) -> list[str]: ...
  def printer_state(self) -> PrinterState: ...
  def delete_object(self, name: str) -> None: ...
  def detach_part(self) -> None: ...
  def write_door(self, reading: WorldReading) -> None: ...

  # The world: measured (Gazebo) in simulation, assumed from the belief world
  # on a real arm; None when it cannot be read.
  def world(self) -> WorldReading | None: ...


@dataclasses.dataclass(frozen=True)
class Options:
  """The command line's choices."""

  spot: int = 0
  skip_status: bool = False
  skip_close: bool = False
  stop_after: Phase | None = None
  # How long the status step waits for a printer that is printing or
  # cooling (seconds; 0: no wait, a printer not ready stops the flow).
  wait_ready_s: float = 0.0
  # Test aid (simulation only): the door drifts to this angle just before
  # the handle search.
  test_door_drift_deg: float | None = None


class _Stop(Exception):
  """--stop_after was reached."""


class Flow:
  """One run, from the restore to the closed door."""

  def __init__(
    self,
    cell: Cell,
    config: UnloadConfig,
    options: Options,
    say: Callable[[str], None] = print,
  ) -> None:
    self._cell = cell
    self._cfg = config
    self._opt = options
    self._say = say
    self._phase = Phase.RESTORE
    self._interrupted = False
    self._noted: Callable[[], bool] = lambda: False
    self._touched = False
    self._released_at: WorldReading | None = None

  def run(self) -> int:
    """Runs the flow; returns the exit code."""
    try:
      self._steps()
      self._obey_interrupt()
      return EXIT_DONE
    except _Stop:
      self._say(f"Stopped after {self._opt.stop_after}, as asked.")
      return EXIT_DONE
    except PhaseFailed as e:
      code, why = e.code, str(e)
    except KeyboardInterrupt:
      code, why = EXIT_INTERRUPTED, f"interrupted in {self._phase}"
    except Exception as e:  # A lost connection, say: never go on.
      code = EXIT_CODES[self._phase]
      why = f"{self._phase}: {type(e).__name__}: {e}"
    if self._interrupted and code != EXIT_INTERRUPTED:
      code, why = EXIT_INTERRUPTED, f"interrupted in {self._phase} ({why})"
    self._say(f"[!] STOPPED (exit {code}): {why}")
    reading = self._anyway("read the door", self._cell.world)
    if reading is None:
      self._say("[!] The door's angle is unknown.")
    else:
      self._say(
        f"The door is at {reading.door_deg:.1f} deg ({reading.source})."
      )
    return code

  # Steps.

  def _steps(self) -> None:
    self._operation(Phase.RESTORE, self._cell.restore)
    self._preflight()
    self._blank_belief()
    self._done(Phase.RESTORE)

    printer = self._operation(Phase.SCAN, self._cell.scan)
    self._check_printer_pose(printer)
    self._done(Phase.SCAN)

    self._spawn_printer(printer)
    self._done(Phase.SPAWN_PRINTER)

    self._status()
    self._done(Phase.STATUS)

    self._open_door()
    self._check_door_open(Phase.OPEN_DOOR)
    self._done(Phase.OPEN_DOOR)

    found = self._door_operation(Phase.LOOK, self._cell.look_at_bed)
    part, before = self._check_part(found)
    self._done(Phase.LOOK)

    self._spawn_part(part, found.root_t_part)
    self._done(Phase.SPAWN_PART)

    self._pick(part, found.root_t_part, before)
    self._done(Phase.PICK)

    self._place(part)
    self._done(Phase.PLACE)

    if self._opt.skip_close:
      self._say("The door stays open (--skip_close).")
      return
    self._close(printer)

  def _preflight(self) -> None:
    """Before the belief world is touched; a failure leaves it restored."""
    phase = Phase.RESTORE
    arm = self._cell.arm_joints()
    start = self._cfg.start_joints
    off = (
      max(abs(a - b) for a, b in zip(arm, start, strict=True))
      if len(arm) == len(start)
      else float("inf")
    )
    self._check(
      phase,
      off <= ARM_START_TOL_RAD,
      f"arm {off:.3f} rad from the start pose (limit {ARM_START_TOL_RAD}); a"
      " deployment does not park it",
    )
    held = self._cell.held_objects()
    self._check(phase, not held, f"held objects: {held or 'none'}")
    reading = self._steady_door(phase)
    self._check(
      phase,
      reading.door_deg <= DOOR_CLOSED_BEFORE_DEG,
      f"door at {reading.door_deg:.1f} deg ({reading.source}; limit"
      f" {DOOR_CLOSED_BEFORE_DEG:g})",
    )
    if not reading.measured:
      self._say(
        f"[assumed] {phase}: the real door is shut and nothing is in the"
        " gripper: check it before going on."
      )
    names = self._cell.object_names()
    self._check(
      phase,
      names.count(PRINTER) == 1 and PART not in names,
      f"{names.count(PRINTER)} '{PRINTER}' and {names.count(PART)} '{PART}' in"
      " the belief world (1 and 0 expected)",
    )
    printer = self._cell.printer_state()
    self._check(
      phase,
      printer.parent == GROUND,
      f"the printer stands on '{printer.parent}' ('{GROUND}' expected)",
    )
    # Gazebo must be where the belief is, or the restore did not reach it. It
    # also shows that no part is in the gripper. (Assumed: nothing to compare.)
    compared = {PRINTER: (reading.printer, printer.root_t_printer)}
    if not reading.measured:
      compared = {}
    for part in self._cfg.parts if reading.measured else ():
      if part.name in names:
        if part.name not in reading.parts:
          raise PhaseFailed(
            EXIT_CODES[phase], f"Gazebo does not show '{part.name}'"
          )
        compared[part.name] = (
          reading.parts[part.name],
          self._cell.object_pose(part.name),
        )
    for name, (gazebo, belief) in compared.items():
      apart = poses.distance(gazebo[0], belief[0])
      self._check(
        phase,
        apart <= RESET_POSITION_TOL,
        f"{name}: Gazebo and belief {apart * 1000:.1f} mm apart (limit"
        f" {RESET_POSITION_TOL * 1000:g})",
      )
    x, y = self._cfg.outfeed_positions[self._opt.spot]
    near = [
      name
      for name, pose in {**reading.others, **reading.parts}.items()
      if poses.distance((pose[0][0], pose[0][1], 0.0), (x, y, 0.0))
      < SPOT_CLEAR_RADIUS
    ]
    self._check(
      phase,
      not near,
      f"outfeed spot {self._opt.spot} at ({x:.2f}, {y:.2f}): objects within"
      f" {SPOT_CLEAR_RADIUS * 1000:g} mm: {near or 'none'}",
    )

  def _blank_belief(self) -> None:
    """Forgets the printer and every part; the simulation keeps them."""
    names = set(self._cell.object_names())
    forget = [PRINTER, *(p.name for p in self._cfg.parts)]
    for name in forget:
      if name in names:
        self._cell.delete_object(name)
    left = set(self._cell.object_names()) & set(forget)
    self._check(
      Phase.RESTORE,
      not left,
      f"belief world without printer and parts (left: {sorted(left) or 'none'})",
    )

  def _check_printer_pose(self, found: poses.Pose) -> None:
    phase = Phase.SCAN
    if not poses.is_finite(found):
      raise PhaseFailed(EXIT_CODES[phase], "the printer's pose is not finite")
    nominal = self._cfg.nominal_printer_position
    for axis, value, want, (low, high) in zip(
      "xyz", found[0], nominal, (PRINTER_X, PRINTER_Y, PRINTER_Z), strict=True
    ):
      off = value - want
      self._check(
        phase,
        low <= off <= high,
        f"printer {axis} {off * 1000:+.1f} mm from nominal (limit"
        f" {low * 1000:+g}..{high * 1000:+g})",
      )
    yaw = poses.angle_difference(
      poses.yaw_degrees(found[1]), self._cfg.nominal_printer_yaw_degrees
    )
    self._check(
      phase,
      abs(yaw) <= PRINTER_YAW_DEG,
      f"printer yaw {yaw:+.2f} deg from nominal (limit +-{PRINTER_YAW_DEG:g})",
    )
    tilt = poses.tilt_degrees(found[1])
    self._check(
      phase,
      tilt <= PRINTER_TILT_DEG,
      f"printer tilted {tilt:.2f} deg (limit {PRINTER_TILT_DEG:g})",
    )

  def _spawn_printer(self, pose: poses.Pose) -> None:
    phase = Phase.SPAWN_PRINTER
    before = self._cell.object_names()
    try:
      self._operation(phase, lambda: self._cell.spawn_printer(pose))
      self._check_spawned(phase, before, PRINTER, pose)
      state = self._cell.printer_state()
      self._check(
        phase,
        abs(state.door_deg) <= READBACK_DOOR_DEG,
        f"belief door at {state.door_deg:.2f} deg (limit"
        f" {READBACK_DOOR_DEG:g})",
      )
      crank = abs(state.crank_q - door.HANDLE_BAR_REST_Q_RAD)
      self._check(
        phase,
        crank <= READBACK_CRANK_RAD,
        f"belief crank {crank:.3f} rad from rest (limit {READBACK_CRANK_RAD})",
      )
    except BaseException:
      self._forget(before)
      raise

  def _status(self) -> None:
    phase = Phase.STATUS
    if self._opt.skip_status:
      self._say("status: not asked (--skip_status).")
      return
    # The arm is outside the printer (the last scan pose) and the door shut
    # while this waits: nothing moves until the service says ready.
    waited, unanswered, lowered, said = 0.0, 0, False, None
    while True:
      status = self._operation(phase, self._cell.read_status)
      if status.connected and status.bed_needs_lowering and not lowered:
        # Before the door opens: the bed never moves with the arm inside.
        self._say(
          "status: the print is finished; lowering the bed to the unload"
          " height first."
        )
        self._operation(phase, self._cell.lower_bed)
        lowered = True
        continue
      if status.connected and status.ready_for_unload:
        break
      unanswered = 0 if status.connected else unanswered + 1
      worth_waiting = (
        status.decision in WAIT_FOR
        if status.connected
        else unanswered < UNREACHABLE_READS
      )
      if not worth_waiting or waited + STATUS_POLL_S > self._opt.wait_ready_s:
        break
      if status.decision != said:
        self._say(
          f"status: {status.decision}; waiting for the printer (read every"
          f" {STATUS_POLL_S:g} s, at most {self._opt.wait_ready_s:g} s)."
        )
        said = status.decision
      self._obey_interrupt()
      self._cell.sleep(STATUS_POLL_S)
      waited += STATUS_POLL_S
    self._check(
      phase,
      status.connected and status.ready_for_unload,
      f"printer connected: {status.connected}, ready for unload:"
      f" {status.ready_for_unload} ({status.decision}, waited {waited:g} s)",
    )

  def _check_door_open(self, phase: Phase) -> None:
    reading = self._steady_door(phase)
    low, high = DOOR_OPEN_DEG
    self._check(
      phase,
      low <= reading.door_deg <= high,
      f"door at {reading.door_deg:.1f} deg ({reading.source}; limit"
      f" {low:g}..{high:g})",
    )

  def _check_part(
    self, found: PartFound
  ) -> tuple[UnloadPartConfig, WorldReading]:
    phase = Phase.LOOK
    by_name = {part.name: part for part in self._cfg.parts}
    self._check(
      phase, found.name in by_name, f"part on the bed: '{found.name}'"
    )
    part = by_name[found.name]
    for label, value, limit in (
      ("score", found.score, self._cfg.min_score),
      ("margin", found.margin, self._cfg.min_margin),
      ("coverage", found.coverage, self._cfg.min_coverage),
    ):
      self._check(
        phase, value >= limit, f"{label} {value:.2f} (at least {limit:g})"
      )
    if not poses.is_finite(found.root_t_part):
      raise PhaseFailed(EXIT_CODES[phase], "the part's pose is not finite")
    reading = self._world_reading(phase)
    tilt = poses.tilt_degrees(found.root_t_part[1])
    self._check(
      phase,
      tilt <= PART_MAX_TILT_DEG,
      f"{found.name} leans {tilt:.1f} deg (at most {PART_MAX_TILT_DEG:g}; on"
      " its side it cannot be taken)",
    )
    # On the bed of the printer as the belief has it.
    printer = self._cell.printer_state().root_t_printer
    on_bed = poses.compose(poses.inverse(printer), found.root_t_part)[0]
    centre = self._cfg.bed_centre
    half = self._cfg.bed_half_extents
    dx, dy = on_bed[0] - centre[0], on_bed[1] - centre[1]
    self._check(
      phase,
      abs(dx) <= half[0] and abs(dy) <= half[1],
      f"{dx * 1000:+.0f}, {dy * 1000:+.0f} mm from the bed's centre (limit"
      f" +-{half[0] * 1000:g}, +-{half[1] * 1000:g})",
    )
    self._check_reachable(phase, part, found.root_t_part, printer, dx, dy)
    above = on_bed[2] - centre[2] - part.half_height_m
    low, high = PART_STANDOFF
    self._check(
      phase,
      low <= above <= high,
      f"stands {above * 1000:+.1f} mm over the bed (limit {low * 1000:+g}.."
      f"{high * 1000:+g})",
    )
    if not reading.measured:
      self._skipped(phase, "the located part against the world")
      return part, reading
    truth = reading.parts.get(found.name)
    if truth is None:
      raise PhaseFailed(
        EXIT_CODES[phase], f"Gazebo does not show '{found.name}'"
      )
    apart = poses.distance(truth[0], found.root_t_part[0])
    self._check(
      phase,
      apart <= PART_AGREE_POSITION,
      f"{apart * 1000:.1f} mm from Gazebo's {found.name} (limit"
      f" {PART_AGREE_POSITION * 1000:g})",
    )
    yaw = poses.angle_difference(
      poses.yaw_degrees(found.root_t_part[1]),
      poses.yaw_degrees(truth[1]),
      part.yaw_symmetry_degrees,
    )
    self._check(
      phase,
      abs(yaw) <= PART_AGREE_YAW_DEG,
      f"yaw {yaw:+.1f} deg from Gazebo's (limit +-{PART_AGREE_YAW_DEG:g})",
    )
    return part, reading

  def _check_reachable(
    self,
    phase: Phase,
    part: UnloadPartConfig,
    root_t_part: poses.Pose,
    printer: poses.Pose,
    lateral: float,
    depth: float,
  ) -> None:
    """The part is where the gripper can take it and leave without a hit."""
    low, high = GRASP_DEPTH
    self._check(
      phase,
      low <= depth <= high and abs(lateral) <= GRASP_LATERAL,
      f"lateral {lateral * 1000:+.0f} mm, depth {depth * 1000:+.0f} mm from"
      f" the bed's centre (the arm can take it within +-"
      f"{GRASP_LATERAL * 1000:g} and {low * 1000:+g}..{high * 1000:+g})",
    )
    heading = grasp_heading_degrees(root_t_part, part.yaw_symmetry_degrees)
    into = poses.yaw_degrees(printer[1]) - 90.0
    relative = poses.angle_difference(heading, into)
    want = GRASP_HEADING_DEG_PER_CM * lateral * 100.0
    self._check(
      phase,
      abs(relative - want) <= GRASP_HEADING_TOL_DEG,
      f"the grasp would head {relative:+.1f} deg into the printer; at"
      f" {lateral * 1000:+.0f} mm the arm can take it from {want:+.1f} +-"
      f"{GRASP_HEADING_TOL_DEG:g} deg",
    )

  def _spawn_part(self, part: UnloadPartConfig, pose: poses.Pose) -> None:
    phase = Phase.SPAWN_PART
    before = self._cell.object_names()
    try:
      self._door_operation(phase, lambda: self._cell.spawn_part(part, pose))
      self._check_spawned(phase, before, PART, pose)
    except BaseException:
      self._forget(before)
      raise

  def _pick(
    self, part: UnloadPartConfig, pose: poses.Pose, before: WorldReading
  ) -> None:
    phase = Phase.PICK
    try:
      self._door_operation(
        phase, lambda: self._cell.pick(part, pose, self._opt.spot)
      )
      if not before.measured:
        self._skipped(phase, "that the part rose with the gripper")
        return
      now = self._part_in_world(phase, part)
      rise = now[0][2] - before.parts[part.name][0][2]
      self._check(
        phase,
        rise >= PART_MIN_RISE,
        f"{part.name} rose {rise * 1000:.1f} mm in Gazebo (at least"
        f" {PART_MIN_RISE * 1000:g})",
      )
      self._check_held(phase, now)
    except BaseException:
      self._lost_part()
      raise

  def _place(self, part: UnloadPartConfig) -> None:
    phase = Phase.PLACE
    spot = self._opt.spot
    measured = self._world_reading(phase).measured
    try:
      if measured:
        self._check_held(phase, self._part_in_world(phase, part))
      self._door_operation(phase, lambda: self._cell.place(part, spot))
    except BaseException:
      self._lost_part()
      raise
    if not measured:
      self._skipped(phase, "where the part was left")
      return
    now = self._part_in_world(phase, part)[0]
    x, y = self._cfg.outfeed_positions[spot]
    off = poses.distance((now[0], now[1], 0.0), (x, y, 0.0))
    self._check(
      phase,
      off <= PART_PLACED_TOL,
      f"{part.name} {off * 1000:.1f} mm from spot {spot} in Gazebo (limit"
      f" {PART_PLACED_TOL * 1000:g})",
    )
    height = now[2] - part.half_height_m
    self._check(
      phase,
      abs(height) <= PART_REST_HEIGHT_TOL,
      f"{height * 1000:+.1f} mm from its rest height (limit"
      f" +-{PART_REST_HEIGHT_TOL * 1000:g})",
    )

  def _close(self, printer: poses.Pose) -> None:
    phase = Phase.FIND_HANDLE
    drift = self._opt.test_door_drift_deg
    if drift is not None:
      self._say(
        f"[test] --test_door_drift_deg: the door is set to {drift:g} deg"
        " (belief, then Gazebo reset from it)."
      )
      self._operation(phase, lambda: self._cell.set_test_door(drift))
    if self._cfg.handle_look_joints:
      handle = self._door_operation(phase, self._cell.find_handle)
      reading = self._check_handle(handle, printer)
      widest = max(reading.door_deg, handle.theta_deg)
    else:
      reading = self._door_without_look(phase)
      widest = reading.door_deg
    self._cell.write_door(reading)
    if widest > CLOSE_MAX_DEG:
      raise PhaseFailed(
        EXIT_DOOR_OUT_OF_REACH,
        f"the door is at {widest:.1f} deg, out of reach (the arm closes it"
        f" from at most {CLOSE_MAX_DEG:g}): close it by hand. The arm has not"
        " touched it.",
      )
    self._say(
      f"[ok] {phase}: door at {widest:.1f} deg, in reach (at most"
      f" {CLOSE_MAX_DEG:g})"
    )
    self._done(phase)

    # From the grasp on the gripper may hold the bar: whatever happens, let
    # go, and an interrupt waits until it has. Before the grasp nothing was
    # touched: park without backing off.
    with self._shielded():
      self._guide_and_release(reading.door_deg)

  @contextlib.contextmanager
  def _shielded(self):
    """SIGINT and SIGTERM are noted, not raised, outside the operations.

    The operations themselves still cancel on a signal, except the release,
    which runs to its end; the flow obeys the noted signal before its next
    operation (`_obey_interrupt`) and when the block ends.
    """
    with self._cell.shield() as noted:
      self._noted = noted
      try:
        yield
      finally:
        self._noted = lambda: False
        if noted():
          self._interrupted = True

  def _guide_and_release(self, start_deg: float) -> None:
    phase = Phase.GUIDE_DOOR
    failure: BaseException | None = None
    self._touched = False
    try:
      self._guide(phase, start_deg)
    except BaseException as e:
      failure = e
      why = str(e) or type(e).__name__
      if not self._touched:
        self._untouched(why, e)
      self._say(f"[!] guide_door: {why}. Letting go of the handle.")

    phase = Phase.RELEASE_DOOR
    self._let_go(phase)
    last = self._released_at
    parked = last is not None and self._parked()
    if last is not None and not parked:
      self._say(
        "[!] The arm let go of the handle and backed off, but no park could be"
        " planned: it stays there."
      )
    if last is None:
      # The release did not park: the belief door may be stale.
      self._say(
        "[!] Gazebo could not be read: the arm let go and backed off, and"
        " stays there (not parked)."
      )
      if failure is not None:
        raise failure
      raise PhaseFailed(
        EXIT_CODES[phase],
        f"{phase}: Gazebo cannot be read; let go and backed off, not parked",
      )
    if failure is not None:
      # The guide's failure is the one to report; the door, if it can be.
      reading = self._anyway(
        "measure the door", lambda: self._steady_door(phase)
      )
      if reading is not None:
        self._anyway(
          "write the belief door", lambda: self._cell.write_door(reading)
        )
      raise failure
    reading = self._steady_door(phase)
    if not reading.measured:
      # Let go at the release angle, the self-closing hinge shuts it.
      reading = self._assume_door(0.0, "the hinge closes it once let go")
    self._record_door(reading)
    self._obey_interrupt()
    if not parked:
      raise PhaseFailed(
        EXIT_CODES[phase],
        f"{phase}: let go and backed off, not parked (no park could be"
        f" planned); the door is at {reading.door_deg:.1f} deg",
      )
    if reading.door_deg > DOOR_CLOSED_AFTER_DEG:
      raise PhaseFailed(
        EXIT_DOOR_LEFT_OPEN,
        f"the door is left at {reading.door_deg:.1f} deg (closed is at most"
        f" {DOOR_CLOSED_AFTER_DEG:g}); the arm does not touch it again",
      )
    self._say(
      f"[ok] release_door: closed, door at {reading.door_deg:.1f} deg"
      f" ({reading.source}; limit {DOOR_CLOSED_AFTER_DEG:g})"
    )

  def _open_door(self) -> None:
    """Opens the door; lets go of the handle if the swing did not end.

    A cancelled operation runs none of the door tree's own release, and a
    failure can stop the swing with the bar in the gripper: once the tree
    started, the release runs before the flow stops.
    """
    phase = Phase.OPEN_DOOR
    started = False

    def call() -> None:
      nonlocal started
      started = True
      self._cell.open_door()

    with self._shielded():
      try:
        self._door_operation(phase, call)
      except BaseException as e:
        if not started:
          raise
        self._say(f"[!] {phase}: {_first_line(e)}. Letting go of the handle.")
        self._let_go(phase)
        if self._released_at is not None and not self._parked():
          self._say(
            "[!] The arm let go of the handle and backed off, but no park"
            " could be planned: it stays there."
          )
        raise

  def _let_go(self, phase: Phase) -> None:
    """The release (open, back off, park) after the bar may have been held.

    It runs to its end even after an interrupt (inside `_shielded`, the cell
    defers further signals while it runs). Sets `_released_at`, the reading
    it was planned with (None: Gazebo unreadable, so it did not park).
    """
    last = self._anyway("read the door", self._cell.world)
    if last is not None:
      self._anyway("write the belief door", lambda: self._cell.write_door(last))
    self._released_at = last
    try:
      self._operation(
        phase,
        lambda: self._cell.release_door(
          None if last is None else last.door_deg
        ),
        release=True,
      )
    except BaseException:
      self._say("[!] The gripper may still hold the door's handle.")
      raise

  def _untouched(self, why: str, failure: BaseException) -> None:
    """The guide stopped before the grasp: park (no back-off), then stop.

    The arm stays where it is when the stop was an interrupt or a stopped
    operation (cancelled, suspended, lost): someone wants it to stop.
    """
    self._say(
      f"[!] guide_door: {why}. The arm did not touch the door (the gripper"
      " never closed on the bar)."
    )
    state = getattr(failure, "state", None)
    if isinstance(failure, KeyboardInterrupt) or state not in (None, FAILED):
      self._say("The arm stays where it is (not parked).")
      raise failure
    last = self._anyway("read the door", self._cell.world)
    if last is None:
      self._say(
        "[!] Gazebo could not be read: the arm stays at the handle's"
        " pre-grasp (not parked)."
      )
      raise failure
    self._anyway("write the belief door", lambda: self._cell.write_door(last))
    try:
      # Part of the guide: an untouched stop is exit 20 whatever happens here.
      self._operation(
        Phase.GUIDE_DOOR, lambda: self._cell.leave_handle(last.door_deg)
      )
    except KeyboardInterrupt:
      self._interrupted = True
      self._say("[!] Interrupted while parking: the arm stays where it is.")
      raise failure from None
    except Exception as e:
      self._say(f"[!] Could not park: {_first_line(e)}")
    self._say(
      f"{self._where_left()} The door stays at {last.door_deg:.1f} deg: close"
      " it by hand."
    )
    raise failure

  def _parked(self) -> bool:
    arm = self._anyway("read the arm's joints", self._cell.arm_joints)
    return arm is not None and _near(arm, self._cfg.start_joints)

  def _where_left(self) -> str:
    """Where the arm is after `leave_handle`, from its joints."""
    arm = self._anyway("read the arm's joints", self._cell.arm_joints)
    looks = self._cfg.handle_look_joints
    if arm is not None and _near(arm, self._cfg.start_joints):
      return "Parked."
    if arm is not None and looks and _near(arm, looks[0]):
      return (
        "No park could be planned: the arm stays at the handle look pose"
        " (clear of the open door)."
      )
    if not looks:
      return (
        "[!] The arm is not parked (no park could be planned past the open"
        " door, the park stopped on its way, or the joints cannot be read):"
        " check it before moving it."
      )
    return (
      "[!] The arm is neither parked nor at the handle look pose (the park"
      " stopped on its way, or the joints cannot be read): check it before"
      " moving it."
    )

  def _guide(self, phase: Phase, start_deg: float) -> None:
    """Plans a closing arc at the pre-grasp, then grasps, guides, corrects."""
    release = self._cfg.close_release_deg
    avoid = self._cfg.closing_avoid_deg(start_deg)
    if self._cfg.closing_uses_low_origin(start_deg):
      self._say(
        f"guide_door: door below {self._cfg.close_low_below_deg:g} deg: the"
        " tool points away from the low origin, not the robot's base"
      )
    layouts = door.closing_layouts(
      start_deg, release, avoid, self._cfg.close_avoid_clear_deg
    )
    if avoid is not None:
      clear = ", ".join(
        f"{n} ({_clearance(start_deg, release, n, avoid)} deg clear)"
        for n in layouts
      )
      self._say(
        f"guide_door: arc layouts, waypoints (clear of {avoid:g} deg): {clear}"
      )
    self._operation(
      phase, lambda: self._cell.approach_handle(start_deg, layouts)
    )
    chosen = None
    for n in layouts:
      try:
        self._operation(phase, lambda n=n: self._cell.plan_guide(start_deg, n))
      except PhaseFailed as e:
        if e.state != FAILED:
          # Cancelled, suspended or lost: not "no plan". Stop.
          raise
        self._say(f"guide_door: {n} waypoints: no plan ({_first_line(e)})")
        continue
      chosen = n
      break
    if chosen is None:
      raise PhaseFailed(
        EXIT_CODES[phase],
        f"{phase}: the door at {start_deg:.1f} deg cannot be guided to"
        f" {release:g} deg: no closing arc could be planned ({layouts}"
        " waypoints)",
      )
    self._say(f"[ok] {phase}: planned with {chosen} waypoints")
    # The plan was made for the door as measured; a door that moved since
    # (a real one may drift) would be driven into with the handle excluded.
    now = self._steady_door(phase)
    moved = now.door_deg - start_deg
    self._check(
      phase,
      abs(moved) <= GRASP_DOOR_MOVED_DEG,
      f"door {moved:+.2f} deg from its measured {start_deg:.1f} just before"
      f" the grasp (limit +-{GRASP_DOOR_MOVED_DEG:g})",
    )
    self._obey_interrupt()
    self._touched = True
    self._operation(
      phase,
      lambda: self._cell.guide_door(start_deg, held=False, waypoints=chosen),
    )
    reading = self._steady_door(phase)
    if not reading.measured:
      reading = self._assume_door(release, "where the closing arc ends")
    if reading.door_deg > RELEASE_MAX_DEG:
      self._say(
        f"guide_door: at {reading.door_deg:.1f} deg, above"
        f" {RELEASE_MAX_DEG:g}: one corrective step."
      )
      self._cell.write_door(reading)
      self._operation(
        phase, lambda: self._cell.guide_door(reading.door_deg, held=True)
      )
      reading = self._steady_door(phase)
    self._say(
      f"guide_door: letting go at {reading.door_deg:.1f} deg (3.."
      f"{RELEASE_MAX_DEG:g} expected)"
    )

  def _door_without_look(self, phase: Phase) -> WorldReading:
    """The door before closing when the cell has no handle look.

    With the door at its 90 deg stop the bar is beside the robot's base: no
    pose within the arm's limits sees it from beyond the D415's 0.45 m depth
    minimum above the gripper's rows. The door is then where the world
    reading puts it (Gazebo; on a real arm, where the opening left it), and
    the bar where the door model puts it.
    """
    reading = self._steady_door(phase)
    low, high = HANDLE_DEG
    self._check(
      phase,
      low <= reading.door_deg <= high,
      f"no handle look: door at {reading.door_deg:.1f} deg ({reading.source};"
      f" limit {low:g}..{high:g})",
    )
    return reading

  def _check_handle(
    self, handle: HandleFound, printer: poses.Pose
  ) -> WorldReading:
    phase = Phase.FIND_HANDLE
    low, high = HANDLE_DEG
    self._check(
      phase,
      low <= handle.theta_deg <= high,
      f"handle at {handle.theta_deg:.1f} deg, score {handle.score:.2f} (limit"
      f" {low:g}..{high:g})",
    )
    in_printer = poses.compose(
      poses.inverse(printer), (handle.bar, (0.0, 0.0, 0.0, 1.0))
    )[0]
    try:
      theta = door.theta_from_bar(in_printer, HANDLE_OFF_CIRCLE)
    except ValueError as e:
      raise PhaseFailed(EXIT_CODES[phase], f"handle: {e}") from e
    reading = self._steady_door(phase)
    if not reading.measured:
      # Nothing else measures the door: the camera's angle is the door's.
      off = theta - handle.theta_deg
      self._check(
        phase,
        abs(off) <= HANDLE_AGREE_DEG,
        f"bar {off:+.2f} deg from the handle's {handle.theta_deg:.1f} (limit"
        f" +-{HANDLE_AGREE_DEG:g}); the door is taken to be there",
      )
      return dataclasses.replace(reading, door_deg=handle.theta_deg)
    for label, angle in (("bar", theta), ("handle", handle.theta_deg)):
      off = angle - reading.door_deg
      self._check(
        phase,
        abs(off) <= HANDLE_AGREE_DEG,
        f"{label} {off:+.2f} deg from Gazebo's {reading.door_deg:.1f} (limit"
        f" +-{HANDLE_AGREE_DEG:g})",
      )
    return reading

  # Helpers.

  def _done(self, phase: Phase) -> None:
    self._obey_interrupt()
    if self._opt.stop_after == phase:
      raise _Stop

  def _check(self, phase: Phase, ok: bool, line: str) -> None:
    """Prints the check; raises when it failed. NaN comparisons are False."""
    if not ok:
      raise PhaseFailed(EXIT_CODES[phase], f"{phase}: {line}")
    self._say(f"[ok] {phase}: {line}")

  def _obey_interrupt(self) -> None:
    """An interrupt that `_anyway` or the cell's shield deferred stops here."""
    if self._noted():
      self._interrupted = True
    if self._interrupted:
      raise KeyboardInterrupt

  def _operation(self, phase: Phase, call: Callable, *, release: bool = False):
    """Runs one operation; its failure is the phase's.

    After an interrupt no operation starts, except the door's release.
    """
    if not release:
      self._obey_interrupt()
    self._phase = phase
    self._say(f"--- {phase}")
    try:
      return call()
    except OperationFailed as e:
      raise PhaseFailed(
        EXIT_CODES[phase], f"{phase}: {e}", state=e.state
      ) from e

  def _door_operation(self, phase: Phase, call: Callable):
    """`_operation`, with the belief door as measured before and after it.

    After also when it failed or was interrupted: whoever moves the arm next
    plans around this door.
    """
    self._obey_interrupt()
    self._phase = phase
    self._record_door(self._world_reading(phase))
    try:
      return self._operation(phase, call)
    finally:
      if not self._anyway("write the measured door", self._sync_door):
        self._say(
          "[!] The belief door may be wrong. Do not move the arm before the"
          " door is measured."
        )

  def _sync_door(self) -> bool:
    reading = self._cell.world()
    if reading is None:
      return False
    self._record_door(reading)
    return True

  def _anyway(self, what: str, call: Callable):
    """Best effort, for what must not keep the next step from running.

    An interrupt here is remembered, not obeyed at once: it must not skip the
    release of the door.
    """
    try:
      return call()
    except KeyboardInterrupt:
      self._interrupted = True
      self._say(f"[!] Interrupted while trying to {what}; finishing first.")
    except Exception as e:
      self._say(f"[!] Could not {what}: {type(e).__name__}: {e}")
    return None

  def _record_door(self, reading: WorldReading) -> None:
    """Writes a measured door to the belief (an assumed one is the belief)."""
    if reading.measured or reading.door_deg != self._belief_door():
      self._cell.write_door(reading)

  def _belief_door(self) -> float | None:
    if PRINTER not in self._cell.object_names():
      return None
    return self._cell.printer_state().door_deg

  def _assume_door(self, door_deg: float, why: str) -> WorldReading:
    """On a real arm: takes the door to be at `door_deg`, in the belief too."""
    reading = dataclasses.replace(
      self._world_reading(self._phase), door_deg=door_deg
    )
    self._cell.write_door(reading)
    self._say(f"[assumed] door at {door_deg:.1f} deg ({why})")
    return reading

  def _skipped(self, phase: Phase, what: str) -> None:
    self._say(f"[assumed] {phase}: {what} is not checked (nothing measures it)")

  def _world_reading(self, phase: Phase) -> WorldReading:
    reading = self._cell.world()
    if reading is None:
      raise PhaseFailed(
        EXIT_CODES[phase],
        f"{phase}: the world cannot be read (in simulation: Gazebo, the gz"
        " CLI, GZ_PARTITION, GZ_IP, GZ_RELAY; on a real arm: the belief"
        " world's printer)",
      )
    return reading

  def _steady_door(self, phase: Phase) -> WorldReading:
    """The door once it is at rest: two readings apart in time that agree.

    An assumed door is at rest by assumption.
    """
    last = self._world_reading(phase)
    if not last.measured:
      return last
    for _ in range(STEADY_TRIES):
      self._cell.sleep(STEADY_WAIT_S)
      reading = self._world_reading(phase)
      # In simulation time too: a paused simulation repeats one pose.
      if (
        reading.stamp_s - last.stamp_s >= STEADY_MIN_S
        and abs(reading.door_deg - last.door_deg) <= STEADY_TOL_DEG
      ):
        return reading
      if reading.stamp_s - last.stamp_s >= STEADY_MIN_S:
        last = reading
    raise PhaseFailed(
      EXIT_CODES[phase],
      f"{phase}: the door did not come to rest, or the simulation's time"
      f" stands still ({STEADY_TRIES} readings, {STEADY_TOL_DEG:g} deg)",
    )

  def _check_spawned(
    self, phase: Phase, before: list[str], name: str, pose: poses.Pose
  ) -> None:
    """Exactly `name` was added, where it was put."""
    after = self._cell.object_names()
    added = sorted(set(after) - set(before))
    self._check(
      phase,
      added == [name] and len(after) == len(before) + 1,
      f"objects added: {added} ('{name}' expected)",
    )
    back = self._cell.object_pose(name)
    apart = poses.distance(back[0], pose[0])
    turned = poses.rotation_degrees(back[1], pose[1])
    self._check(
      phase,
      apart <= READBACK_POSITION_TOL and turned <= READBACK_ANGLE_TOL_DEG,
      f"{name} read back {apart * 1000:.2f} mm, {turned:.2f} deg off (limit"
      f" {READBACK_POSITION_TOL * 1000:g}, {READBACK_ANGLE_TOL_DEG:g})",
    )

  def _forget(self, before: list[str]) -> None:
    """Deletes what a failed spawn left in the belief world."""

    def delete() -> None:
      for name in sorted(set(self._cell.object_names()) - set(before)):
        self._cell.delete_object(name)
        self._say(f"[!] Deleted '{name}' from the belief world again.")

    self._anyway("clean up the belief world", delete)

  def _part_in_world(self, phase: Phase, part: UnloadPartConfig) -> poses.Pose:
    pose = self._world_reading(phase).parts.get(part.name)
    if pose is None:
      raise PhaseFailed(
        EXIT_CODES[phase], f"{phase}: Gazebo does not show '{part.name}'"
      )
    return pose

  def _check_held(self, phase: Phase, gazebo: poses.Pose) -> None:
    apart = poses.distance(gazebo[0], self._cell.object_pose(PART)[0])
    self._check(
      phase,
      apart <= PART_HELD_TOL,
      f"held: Gazebo's part {apart * 1000:.1f} mm from where the gripper has"
      f" it (limit {PART_HELD_TOL * 1000:g})",
    )

  def _lost_part(self) -> None:
    """The belief no longer claims that the gripper holds the part."""
    self._anyway("detach the part in the belief world", self._cell.detach_part)
    self._say(
      "[!] The arm stays where it is; the part may still be in the gripper."
    )


def run(
  cell: Cell,
  config: UnloadConfig,
  options: Options,
  say: Callable[[str], None] = print,
) -> int:
  """Runs the flow on `cell`; returns the exit code."""
  return Flow(cell, config, options, say).run()


def spot_count_error(config: UnloadConfig, spot: int) -> str | None:
  """Why `spot` is not a usable outfeed spot, or None."""
  count = len(config.outfeed_positions)
  if not 0 <= spot < count:
    return f"--outfeed_spot must be in 0..{count - 1}, got {spot}"
  x, y = config.outfeed_positions[spot]
  others = [p for i, p in enumerate(config.outfeed_positions) if i != spot]
  if any(
    poses.distance((x, y, 0.0), (*p, 0.0)) < outfeed.MIN_SPOT_DISTANCE_M
    for p in others
  ):
    return f"outfeed spot {spot} coincides with another spot"
  return None


def options_error(options: Options) -> str | None:
  """Why the options do not go together, or None."""
  wait = options.wait_ready_s
  if not 0.0 <= wait <= 24 * 3600:  # False for NaN
    return f"the wait for the printer must be in [0, 24] h, got {wait:g} s"
  drift = options.test_door_drift_deg
  if drift is None:
    return None
  if options.skip_close:
    return "--test_door_drift_deg has no effect with --skip_close"
  phases = list(Phase)
  stop = options.stop_after
  if stop is not None and phases.index(stop) < phases.index(Phase.FIND_HANDLE):
    return (
      f"--test_door_drift_deg has no effect with --stop_after={stop}: the"
      " door is set just before find_handle"
    )
  return None


def _near(joints: tuple[float, ...], target: tuple[float, ...]) -> bool:
  return len(joints) == len(target) and all(
    abs(a - b) <= ARM_START_TOL_RAD for a, b in zip(joints, target, strict=True)
  )


def _clearance(start: float, release: float, n: int, avoid: float) -> str:
  gap = min(abs(a - avoid) for a in door.closing_angles(start, release, n))
  return f"{gap:.2f}"


def _first_line(error: BaseException) -> str:
  text = str(error).strip().splitlines()
  return text[0][:200] if text else type(error).__name__
