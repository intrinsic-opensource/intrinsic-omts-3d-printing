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

"""Cell configuration dataclasses and strict YAML loader for OMTS workcells."""

import dataclasses
import math
import pathlib
from typing import Any, TypeVar

import yaml

from src.core.types import GraspPlannerType, Touchdown

_T = TypeVar("_T")

# The machine-tending cycle's stages, in order; `cycle.stop_after` and
# `omts_app --stop_after` name one of them.
CYCLE_STAGES = ("pick", "load", "machining", "unload", "return")


@dataclasses.dataclass(frozen=True)
class SyncJointsConfig:
  """The joints the tree sets from ICON before anything else
  (`ai.omts.sync_joints_from_icon`), so planning starts from where the arm
  is after an E-stop, a fault recovery or a hand move.

  Attributes:
      icon_resource_name: The ICON instance the parts are of.
      parts: (ICON part, world object) pairs, from a YAML mapping such as
        `{arm: rebot, gripper: gripper}`; each object at most once.
  """

  icon_resource_name: str
  parts: tuple[tuple[str, str], ...]

  def __post_init__(self) -> None:
    if not isinstance(self.icon_resource_name, str) or not (
      self.icon_resource_name
    ):
      raise ValueError("robot.sync_joints.icon_resource_name must be set.")
    if not self.parts:
      raise ValueError("robot.sync_joints.parts must name at least one part.")
    for pair in self.parts:
      if not (len(pair) == 2 and all(isinstance(v, str) and v for v in pair)):
        raise ValueError(
          "robot.sync_joints.parts maps ICON part names to world object"
          f" names, got {pair!r}."
        )
    objects = [obj for _, obj in self.parts]
    if len(set(objects)) != len(objects):
      raise ValueError(
        f"robot.sync_joints.parts names a world object twice: {objects}."
      )


@dataclasses.dataclass(frozen=True)
class RobotConfig:
  """Configuration for the robot arm and moving tool frame.

  Attributes:
      arm_part_name: Name of the robot arm part in `solution.world`.
      tool_object_name: Name of the end-effector object in `solution.world`.
      tool_frame_name: Name of the TCP frame on `tool_object_name`.
      enclosure_object_name: Name of the cell enclosure object, if applicable.
      force_sensing: Whether the arm can sense contact forces. Without it,
        `move_to_contact` has no robot to bind to, so compliant touchdowns are
        replaced by linear moves to the seated pose.
      ignore_is_settled: End each `move_robot` when its trajectory does, not
        when ICON reports the arm settled. ICON's settled check wants the
        filtered joint velocities near zero; the real reBot's velocity
        feedback wanders at rest, so moves that arrived fail with "Failed to
        reach tolerance of goal within 2 seconds". Off in simulation.
      speed_scale: Factor in (0, 1] on the arm's application velocity and
        acceleration limits for every `move_robot` the Robot adapter builds
        (per-segment `joint_limits`); 1 keeps the limits as they are.
      sync_joints: If set, the machine-tending tree first sets these world
        objects' joints to what ICON senses. Real hardware only: in
        simulation the belief world follows the simulator already.
  """

  arm_part_name: str
  tool_object_name: str
  tool_frame_name: str
  enclosure_object_name: str | None = None
  force_sensing: bool = True
  ignore_is_settled: bool = False
  speed_scale: float = 1.0
  sync_joints: SyncJointsConfig | None = None

  def __post_init__(self) -> None:
    scale = self.speed_scale
    if not _is_number(scale) or not 0.0 < scale <= 1.0:  # False for NaN
      raise ValueError(f"robot.speed_scale must be in (0, 1], got {scale!r}.")


@dataclasses.dataclass(frozen=True)
class GripperConfig:
  """Configuration for the end-effector gripper adapter.

  Attributes:
      type: Gripper adapter type (`'robotiq'`, `'dio'`, `'pinch'` or
        `'icon_jaws'`).
      joint_name: Finger joint name for `RobotiqGripper`.
      open_position: Open stroke position in meters for `RobotiqGripper`.
      close_position: Closed stroke position in meters for `RobotiqGripper`.
      action_name: Optional action resource name for `RobotiqGripper`.
      dio_open_pin: Digital output index to open `DioGripper`.
      dio_close_pin: Digital output index to close `DioGripper`.
      dio_device_name: Optional ADIO device resource name for `DioGripper`.
      dio_output_block_name: Digital output block name for `DioGripper`.
      resource_name: Gripper hardware device instance commanded by
        `PinchGripper` through `ai.intrinsic.control_pinch_gripper`.
      settle_seconds: Dwell after each `PinchGripper` grasp or release.
        `control_pinch_gripper` returns once the command is sent, before the
        fingers stop, so the arm would otherwise move while they are still
        closing or opening. Defaults to `PinchGripper.DEFAULT_SETTLE_SECONDS`.
      icon_resource_name: ICON instance whose gripper part `IconJawsGripper`
        commands (`'icon_jaws'`; `resource_name` is then the gripper's world
        object).
      gripper_part: ICON gripper part for `IconJawsGripper`.
      open_width_m: Width between the fingers `IconJawsGripper` opens to.
      close_width_m: Width `IconJawsGripper` closes to. On a part, close
        inside its width so the jaws stop on its faces and press with the
        chain's grip limit.
      hold_min_width_m: `icon_jaws`, optional, with `hold_max_width_m`: the
        jaws hold the part when they stop between these widths. When set,
        the pick checks it after the close (`ai.omts.check_icon_jaws`) and
        fails if they closed on nothing or jammed.
      hold_max_width_m: See `hold_min_width_m`.
  """

  type: str
  joint_name: str | None = None
  open_position: float | None = None
  close_position: float | None = None
  action_name: str | None = None
  dio_open_pin: int | None = None
  dio_close_pin: int | None = None
  dio_device_name: str | None = None
  dio_output_block_name: str | None = None
  resource_name: str | None = None
  settle_seconds: float | None = None
  icon_resource_name: str | None = None
  gripper_part: str | None = None
  open_width_m: float | None = None
  close_width_m: float | None = None
  hold_min_width_m: float | None = None
  hold_max_width_m: float | None = None

  def __post_init__(self) -> None:
    if self.type == "robotiq":
      required = ("joint_name", "open_position", "close_position")
    elif self.type == "dio":
      required = ("dio_open_pin", "dio_close_pin", "dio_output_block_name")
    elif self.type == "pinch":
      required = ("resource_name",)
    elif self.type == "icon_jaws":
      required = (
        "resource_name",
        "icon_resource_name",
        "gripper_part",
        "open_width_m",
        "close_width_m",
      )
    else:
      return
    missing = [name for name in required if getattr(self, name) is None]
    if missing:
      raise KeyError(
        f"Missing required configuration field(s) {sorted(missing)} for "
        f"gripper type '{self.type}'"
      )
    if self.type == "icon_jaws" and not (
      0.0 <= self.close_width_m < self.open_width_m  # type: ignore[operator]
    ):
      raise ValueError(
        "icon_jaws needs 0 <= close_width_m < open_width_m, got "
        f"{self.close_width_m} and {self.open_width_m}."
      )
    hold = (self.hold_min_width_m, self.hold_max_width_m)
    if hold != (None, None):
      if self.type != "icon_jaws" or None in hold:
        raise ValueError(
          "gripper.hold_min_width_m and hold_max_width_m go together, and "
          "only with type icon_jaws."
        )
      low, high = hold
      # Closed on nothing, the jaws reach close_width_m: under the range, so
      # the check can tell. Fully open, they are over it.
      if not (
        self.close_width_m < low <= high < self.open_width_m  # type: ignore[operator]
      ):
        raise ValueError(
          "icon_jaws needs close_width_m < hold_min_width_m <= "
          "hold_max_width_m < open_width_m, got "
          f"{self.close_width_m}, {low}, {high}, {self.open_width_m}."
        )


@dataclasses.dataclass(frozen=True)
class MachineConfig:
  """Configuration for CNC enclosure door, vise, and cycle handshake DIO.

  Attributes:
      door_open_pin: Digital output index to open the CNC door.
      door_close_pin: Digital output index to close the CNC door.
      vise_open_pin: Digital output index to open the pneumatic vise.
      vise_close_pin: Digital output index to clamp the pneumatic vise.
      cycle_start_pin: Digital output index pulsed to trigger cycle start.
      cycle_complete_input_pin: Optional digital input index for cycle done.
      device_name: ADIO device resource name (e.g. `'ur_module'`).
      enclosure_object_name: Scene object name for the CNC enclosure door.
      vise_object_name: Scene object name for the pneumatic vise.
      door_open_joints: Joint position vector for open enclosure door.
      door_closed_joints: Joint position vector for closed enclosure door.
      vise_open_joints: Joint position vector for open vise jaws.
      vise_closed_joints: Joint position vector for clamped vise jaws.
      output_block_name: Digital output block name on the ADIO device.
      input_block_name: Digital input block name on the ADIO device.
  """

  door_open_pin: int
  door_close_pin: int
  vise_open_pin: int
  vise_close_pin: int
  cycle_start_pin: int
  cycle_complete_input_pin: int | None
  device_name: str
  enclosure_object_name: str | None
  vise_object_name: str | None
  door_open_joints: tuple[float, ...]
  door_closed_joints: tuple[float, ...]
  vise_open_joints: tuple[float, ...]
  vise_closed_joints: tuple[float, ...]
  output_block_name: str
  input_block_name: str


FRAME_CALCULATORS = ("script", "skill")


@dataclasses.dataclass(frozen=True)
class PoseEstimatorRegistration:
  """How to register the pose estimator, when the cell registers it itself.

  Attributes:
      train_service_name: Resource name of the IOC train service.
      text_prompt: Prompt SAM 3 segments with. A generic prompt, as in
        `configs/rebot/app_config.yaml`, finds any part.
      confidence_threshold: SAM 3 score below which a region is dropped.
      visibility_threshold: Minimum visible fraction of the part.
      refinement_iters: FoundationPose refinement iterations.
  """

  train_service_name: str = "train_service"
  text_prompt: str = "object on a table"
  confidence_threshold: float = 0.25
  visibility_threshold: float = 0.15
  refinement_iters: int = 5


@dataclasses.dataclass(frozen=True)
class TargetLimitsConfig:
  """Where an estimated part may be for the arm to grasp it, in
  `frames.parent_object` (`ai.omts.plan_cuboid_grasp` refuses it otherwise, so
  the perception retry estimates again). Each limit is off when unset.

  Attributes:
      workspace_min: Corner (x, y, z) the part's centre must be at or above.
      workspace_max: Corner (x, y, z) the part's centre must be at or below.
        Both corners or neither.
      max_reach_m: Largest horizontal distance of the part's centre from the
        vertical through `reach_origin_object`.
      reach_origin_object: World object at the arm's base; empty for the
        parent object's origin.
      max_tilt_degrees: Largest angle between the vertical and the part's axis
        nearest to it (0 for a cuboid on a face).
  """

  workspace_min: tuple[float, float, float] | None = None
  workspace_max: tuple[float, float, float] | None = None
  max_reach_m: float | None = None
  reach_origin_object: str = ""
  max_tilt_degrees: float | None = None

  def __post_init__(self) -> None:
    corners = (self.workspace_min, self.workspace_max)
    if (corners[0] is None) != (corners[1] is None):
      raise ValueError(
        "vision.target_limits: workspace_min and workspace_max go together."
      )
    for name, corner in zip(
      ("workspace_min", "workspace_max"), corners, strict=True
    ):
      if corner is not None and not (
        len(corner) == 3
        and _is_number_tuple(corner)
        and _is_finite_tuple(corner)
      ):
        raise ValueError(
          f"vision.target_limits.{name} must be three finite numbers, got "
          f"{corner!r}."
        )
    if corners[0] is not None and any(
      a > b for a, b in zip(corners[0], corners[1], strict=True)
    ):
      raise ValueError(
        "vision.target_limits.workspace_min must not exceed workspace_max."
      )
    if self.max_reach_m is not None and not (
      _is_number(self.max_reach_m)
      and math.isfinite(self.max_reach_m)
      and self.max_reach_m > 0
    ):
      raise ValueError(
        "vision.target_limits.max_reach_m must be a positive number, got "
        f"{self.max_reach_m!r}."
      )
    if self.max_tilt_degrees is not None and not (
      _is_number(self.max_tilt_degrees) and 0 <= self.max_tilt_degrees <= 90
    ):
      raise ValueError(
        "vision.target_limits.max_tilt_degrees must be in [0, 90], got "
        f"{self.max_tilt_degrees!r}."
      )
    if not isinstance(self.reach_origin_object, str):
      raise ValueError(
        "vision.target_limits.reach_origin_object must be a string."
      )


@dataclasses.dataclass(frozen=True)
class VisionConfig:
  """Configuration for 3D perception and pose estimation.

  Attributes:
      camera_name: Resource name of the RGB-D camera.
      perception_service_name: Resource name of the pose estimation service.
      pose_estimator_id: Asset ID of the registered pose estimator.
      scene_object_id: Scene object ID updated upon pose detection.
      sensor_ids: Camera sensor stream IDs (e.g. `(1, 4)` for RGB-D).
      min_num_instances: Minimum detected part instances required per capture.
      infeed_mode: Infeed localization strategy: `'perception'`, `'grid'`, or
        `'known_pose'` (the part's belief-world pose, no camera; needs no
        `cycle.return_shift`).
      min_safe_z: Minimum allowable Z coordinate in `root` frame (meters).
      registration: Optional. When set, the tree first registers
        `pose_estimator_id` for `scene_object_id`, once before the cycles and
        before the arm moves, with the `ai.omts.register_pose_estimator` skill,
        which does nothing if it is registered. A deploy removes the registration, so without this the
        estimator is registered by hand after every deploy. `None` leaves
        registration to the operator.
      frame_calculator: What turns the estimate into the part's pose and the
        grasp frames: `'script'` (a `bt.PythonScript` in the executive,
        `src/utils/dynamic_frame_calculator.py`) or `'skill'` (the
        `ai.omts.plan_cuboid_grasp` skill, `skills/grasp/`). The skill must be
        in the solution's assets; both give the same frames.
      target_limits: Optional. Where the estimated part may be for the arm to
        grasp it; the skill refuses it otherwise. Needs `frame_calculator:
        skill` (the script does not check them).
      estimate_timeout_s: Optional. Seconds after which the executive fails
        the pose estimate (the call's `execute_timeout`), so a hung estimator
        fails into the perception retry instead of holding the cycle; unset
        for the skill's own timeout.
  """

  camera_name: str
  perception_service_name: str
  pose_estimator_id: str
  scene_object_id: str
  sensor_ids: tuple[int, ...]
  min_num_instances: int
  infeed_mode: str
  min_safe_z: float
  registration: PoseEstimatorRegistration | None = None
  frame_calculator: str = "script"
  target_limits: TargetLimitsConfig | None = None
  estimate_timeout_s: float | None = None

  def __post_init__(self) -> None:
    timeout = self.estimate_timeout_s
    if timeout is not None and not (
      _is_number(timeout) and math.isfinite(timeout) and timeout > 0.0
    ):
      raise ValueError(
        f"vision.estimate_timeout_s must be a positive number, got {timeout!r}."
      )
    if self.frame_calculator not in FRAME_CALCULATORS:
      raise ValueError(
        f"vision.frame_calculator must be one of {FRAME_CALCULATORS}, got "
        f"{self.frame_calculator!r}"
      )
    if self.target_limits is not None and self.frame_calculator != "skill":
      raise ValueError(
        "vision.target_limits needs vision.frame_calculator: skill; the "
        "script does not check them."
      )


@dataclasses.dataclass(frozen=True)
class FramesConfig:
  """World transform frame names used across machine tending motions.

  Attributes:
      parent_object: World object owning the scene frames (e.g. `'root'`).
      view_frame: Camera observation pose frame name.
      pregrasp_frame: Pre-grasp approach frame name above the workpiece.
      grasp_frame: Target grasp frame name on the workpiece.
      machine_approach_frame: Entry/standby frame outside the CNC enclosure.
      preplace_vise_frame: Pre-placement approach frame above the CNC vise.
      place_vise_frame: Seated part frame inside the CNC vise.
      transit_frame: Optional intermediate waypoint frame for blended transits.
  """

  parent_object: str
  view_frame: str
  pregrasp_frame: str
  grasp_frame: str
  machine_approach_frame: str
  preplace_vise_frame: str
  place_vise_frame: str
  transit_frame: str | None = None


@dataclasses.dataclass(frozen=True)
class CycleConfig:
  """Execution, force, and motion parameters for the machine tending cycle.

  Attributes:
      num_cycles: Number of cycles to run (`1` = single, `>1` = finite loop,
        `<=0` = continuous loop).
      workpiece_id: Name of the workpiece object in `solution.world`.
      approach_offset_z: Vertical offset in meters from `grasp` to `pre_grasp`.
      standoff_distance_meters: Linear approach standoff distance in meters
        prior to compliant `move_to_contact` touchdown.
      retract_distance_meters: Tool `-Z` linear retract distance in meters.
      pick_touchdown_force_newtons: Force threshold for infeed pick contact (N).
      load_seat_force_newtons: Force threshold for seating part in vise (N).
      unload_touchdown_force_newtons: Force threshold for unload contact (N).
      return_touchdown_force_newtons: Force threshold for table placement (N).
      touchdown_timeout_seconds: Timeout for `move_to_contact` actions (s).
      machining_timeout_seconds: Maximum duration to wait for CNC cycle (s).
      return_shift: Optional configuration for applying a randomized positional
        shift when returning the workpiece. If None, the object is placed at
        the exact view frame location.
      place_press_meters: Without force sensing (`robot.force_sensing` False),
        how far past the place pose, along the approach, to move when setting
        the workpiece down (machine load and infeed return), so it is pressed
        onto its support before release. Grasps are unaffected.
      workpiece_support_objects: World objects the workpiece rests on besides
        the enclosure (e.g. the ground at a drop-off). Their contact with the
        workpiece is excluded from collision checks wherever the enclosure's
        is, so the workpiece can be set down touching them.
      stop_after: Optional last stage of each cycle (one of `CYCLE_STAGES`);
        the cycle ends after it. `None` runs the whole cycle. `omts_app
        --stop_after` overrides it.
      home_joint_configuration: Optional named joint configuration of the arm
        (e.g. `'home'`) to move to at the end of each cycle, after its last
        stage (`ANY`). `None` ends the cycle where its last stage leaves the
        arm.
      with_door: Open the printer's door before the cycles and close it
        after them, in the same tree (the `door` section's opening and
        closing trees; research/CLUSTER_DOOR_CYCLE.md). Needs a `door`
        section.
      post_grasp_lift_meters: How far the pick lifts the held part straight
        up (`frames.parent_object`'s +Z, `LINEAR`) from the grasp pose, to
        the post-grasp pose, before the next stage; it pulls a printed part
        off its bed. `0` retracts to `pre_grasp` along the approach instead.
        It excludes `lift_after_grasp_m`.
      lift_after_grasp_m: How far the held part goes straight up before the
        retract to the pre-grasp, to unstick a print from its sheet. 0 (the
        default) adds no lift. `src/behaviors/pick.py` rejects a lift above the
        pre-grasp's own height over the grasp.
  """

  num_cycles: int
  workpiece_id: str
  approach_offset_z: float
  standoff_distance_meters: float
  retract_distance_meters: float
  pick_touchdown_force_newtons: float
  load_seat_force_newtons: float
  unload_touchdown_force_newtons: float
  return_touchdown_force_newtons: float
  touchdown_timeout_seconds: float
  machining_timeout_seconds: float
  return_shift: "ReturnShiftConfig | None" = None
  place_press_meters: float = 0.0
  workpiece_support_objects: tuple[str, ...] = ()
  stop_after: str | None = None
  home_joint_configuration: str | None = None
  with_door: bool = False
  post_grasp_lift_meters: float = 0.0
  lift_after_grasp_m: float = 0.0

  def __post_init__(self) -> None:
    if not isinstance(self.with_door, bool):
      raise ValueError(
        f"cycle.with_door must be true or false, got {self.with_door!r}"
      )
    if self.post_grasp_lift_meters > 0.0 and self.lift_after_grasp_m > 0.0:
      raise ValueError(
        "cycle.post_grasp_lift_meters (a lift in place of the retract) and"
        " cycle.lift_after_grasp_m (a lift before it) exclude each other."
      )
    if self.post_grasp_lift_meters < 0.0:
      raise ValueError(
        "cycle.post_grasp_lift_meters must not be negative, got "
        f"{self.post_grasp_lift_meters!r}"
      )
    if self.stop_after is not None and self.stop_after not in CYCLE_STAGES:
      raise ValueError(
        f"cycle.stop_after must be one of {CYCLE_STAGES}, got "
        f"{self.stop_after!r}"
      )
    if self.home_joint_configuration is not None and (
      not isinstance(self.home_joint_configuration, str)
      or not self.home_joint_configuration
    ):
      raise ValueError(
        "cycle.home_joint_configuration must be a named joint configuration,"
        f" got {self.home_joint_configuration!r}"
      )


@dataclasses.dataclass(frozen=True)
class ReturnShiftConfig:
  """Parameters for randomizing the placement position of the returned workpiece."""

  center_x: float
  center_y: float
  bounds_x: float
  bounds_y: float
  bounds_rz_degrees: float = 0.0


@dataclasses.dataclass(frozen=True)
class GraspConfig:
  """Selects and tunes the grasp planning backend used during the infeed pick.

  Only `planner` and `approach_tilt_degrees` are meaningful for the built-in
  `'cuboid_center'` backend; the `moveit_*` fields are forwarded to the
  `intrinsic-moveit` integration and are ignored otherwise.

  Attributes:
      planner: Grasp planner backend (`'cuboid_center'` or `'moveit'`).
      approach_tilt_degrees: `cuboid_center` only. Pitches the grasp about the
        jaw axis so the approach leans this far from vertical, away from the
        robot base, for arms that cannot reach straight down (the reBot inside
        a printer). The pre-grasp backs off along the tilted approach. 0 keeps
        the vertical grasp.
      yaw_symmetry_degrees: `cuboid_center` only. How far the workpiece can
        turn about the vertical and look the same: 180 for a rectangular
        footprint, 90 for a square one, which lets a tilted grasp take
        whichever pair of faces leans away from the robot.
      moveit_tool_frame_name: MoveIt robot model link used as the grasp TCP.
        This is an SRDF link name, not an Object World frame.
      moveit_group_name: MoveIt planning group for the arm.
      moveit_end_effector_group: MoveIt end-effector group.
      moveit_surfaces: Workpiece surfaces to sample grasp candidates on
        (`0:+X, 1:-X, 2:+Y, 3:-Y, 4:+Z, 5:-Z`). Empty means every surface.
      moveit_num_rotations: Grasp candidates per surface, spread evenly about
        the surface normal.
      moveit_retract_dist_m: Distance in meters between the planned grasp and
        pre-grasp frames.
      moveit_timeout_ms: Grasp planning timeout in milliseconds.
      moveit_settle_seconds: Dwell before planning, letting the MoveIt planning
        scene catch up with the workpiece pose perception just published.
      preplan: Plan the whole pick (pre-grasp, approach, attach, lift) with
        `ai.intrinsic.preplan_motion` once the jaws are open and before the arm
        moves, so a grasp that cannot be planned fails at `view` rather than
        partway in. Needs `robot.force_sensing: false` (a compliant touchdown
        cannot be preplanned).
      back_out_on_failure: When any step from the move to the pre-grasp to
        the lift fails, open the jaws, back off along the tool's -Z by
        `cycle.approach_offset_z`, move to `frames.view_frame`, and fail the
        pick, instead of leaving the arm where it stopped. Needs
        `robot.force_sensing: false`.
  """

  planner: str = GraspPlannerType.CUBOID_CENTER.value
  approach_tilt_degrees: float = 0.0
  yaw_symmetry_degrees: float = 180.0
  moveit_tool_frame_name: str = "hande_tcp"
  moveit_group_name: str = "ur_manipulator"
  moveit_end_effector_group: str = "hand"
  moveit_surfaces: tuple[int, ...] = ()
  moveit_num_rotations: int = 4
  moveit_retract_dist_m: float = 0.05
  moveit_timeout_ms: float = 15000.0
  moveit_settle_seconds: float = 0.3
  preplan: bool = False
  back_out_on_failure: bool = False

  def __post_init__(self) -> None:
    for name in ("preplan", "back_out_on_failure"):
      if not isinstance(getattr(self, name), bool):
        raise ValueError(
          f"grasp.{name} must be true or false, got {getattr(self, name)!r}."
        )
    valid = sorted(member.value for member in GraspPlannerType)
    if self.planner not in valid:
      raise ValueError(
        f"Unsupported grasp planner '{self.planner}' in section 'grasp'. "
        f"Expected one of {valid}."
      )
    if not 0.0 <= self.approach_tilt_degrees < 90.0:
      raise ValueError(
        f"approach_tilt_degrees must be in [0, 90), got "
        f"{self.approach_tilt_degrees}."
      )
    if self.yaw_symmetry_degrees not in (90.0, 180.0):
      raise ValueError(
        f"yaw_symmetry_degrees must be 90 or 180, got "
        f"{self.yaw_symmetry_degrees}."
      )
    if any(not 0 <= surface <= 5 for surface in self.moveit_surfaces):
      raise ValueError(
        f"moveit_surfaces entries must be in 0..5, got "
        f"{list(self.moveit_surfaces)}."
      )
    if self.moveit_num_rotations <= 0:
      raise ValueError(
        f"moveit_num_rotations must be positive, got "
        f"{self.moveit_num_rotations}."
      )
    if self.moveit_retract_dist_m <= 0.0:
      raise ValueError(
        f"moveit_retract_dist_m must be positive, got "
        f"{self.moveit_retract_dist_m}."
      )
    if self.moveit_timeout_ms <= 0.0:
      raise ValueError(
        f"moveit_timeout_ms must be positive, got {self.moveit_timeout_ms}."
      )
    if self.moveit_settle_seconds < 0.0:
      raise ValueError(
        f"moveit_settle_seconds must not be negative, got "
        f"{self.moveit_settle_seconds}."
      )

  @property
  def planner_type(self) -> GraspPlannerType:
    """Returns `planner` as its enum member."""
    return GraspPlannerType(self.planner)


@dataclasses.dataclass(frozen=True)
class DoorMarkerConfig:
  """One ArUco marker on the printer, for `ai.omts.detect_aruco_markers`.

  Attributes:
      id: ArUco marker id.
      position: (x, y, z) of the marker frame in the printer object's base
        frame, meters, with the door closed.
      quaternion: (x, y, z, w) rotation of the marker frame (OpenCV axes: x
        right, y down, z into the marker) in the printer object's base frame.
  """

  id: int
  position: tuple[float, float, float]
  quaternion: tuple[float, float, float, float]

  def __post_init__(self) -> None:
    if not _is_int(self.id):
      raise ValueError(f"Marker id must be an integer, got {self.id!r}.")
    for key, value in (
      ("position", self.position),
      ("quaternion", self.quaternion),
    ):
      if not _is_number_tuple(value):
        raise ValueError(
          f"Marker {self.id}: {key} must be a tuple of numbers, got {value!r}."
        )
      # NaN passes every comparison below (the unit-norm check included).
      if not _is_finite_tuple(value):
        raise ValueError(
          f"Marker {self.id}: {key} must be finite, got {value!r}."
        )
    if len(self.position) != 3:
      raise ValueError(
        f"Marker {self.id}: position needs 3 values, got {self.position}."
      )
    if len(self.quaternion) != 4:
      raise ValueError(
        f"Marker {self.id}: quaternion needs 4 values (x, y, z, w), got "
        f"{self.quaternion}."
      )
    norm = sum(v * v for v in self.quaternion) ** 0.5
    if abs(norm - 1.0) > 1e-3:
      raise ValueError(
        f"Marker {self.id}: quaternion must be unit length, got norm {norm}."
      )


_DOOR_ORIENTATION_MODES = ("RADIAL", "FIXED_AZIMUTH")
_FRAME_PREFIX_CHARS = frozenset(
  "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_"
)
# Largest arc step (target_deg / num_waypoints), degrees. Mirrors
# ai.omts.generate_arc_frames' MAX_STEP_DEG, which rejects coarser arcs, so a
# config it would refuse fails at load time instead of mid-tree.
DOOR_MAX_STEP_DEG = 10.0
# The SDF's door joint limits are rounded (pi/2 to 1.5708); a target at the
# limit must still fit.
_HINGE_Q_TOLERANCE_RAD = 1e-5


def _is_int(value: Any) -> bool:
  """True for an int that is not a bool (YAML's 45.0 or true are rejected)."""
  return isinstance(value, int) and not isinstance(value, bool)


def _is_number(value: Any) -> bool:
  return isinstance(value, (int, float)) and not isinstance(value, bool)


def _is_number_tuple(value: Any) -> bool:
  return isinstance(value, tuple) and all(_is_number(v) for v in value)


def _is_finite_tuple(value: tuple[Any, ...]) -> bool:
  """True when every number of `value` is finite (YAML has .nan and .inf)."""
  return all(math.isfinite(v) for v in value)


@dataclasses.dataclass(frozen=True)
class DoorConfig:
  """Opening a printer's door by its handle (`src/behaviors/open_door.py`).

  Every geometric quantity is a world frame or a parameter of
  `ai.omts.generate_arc_frames`; the tree computes no poses itself.

  Attributes:
      printer_object_name: World object of the printer.
      hinge_frame_name: Frame of `printer_object_name` on the hinge axis, +z
        along the axis (the arc's pivot).
      grip_frame_name: Frame of `printer_object_name` at the handle's grip
        point; read at the start of the arc, so with the door closed.
      radial_origin_object_name: World object the tool points away from in
        `RADIAL` orientation mode (the robot's base, or `'root'`).
      radial_origin_frame_name: Optional frame of that object to point away
        from instead of its origin (None: the object's origin).
      hinge_joint_name: The printer's door joint.
      hinge_closed_q: The door joint's position with the door closed, rad.
        Opening by theta degrees sets it to `hinge_closed_q - radians(theta)`,
        so it must be at least `radians(target_deg)`.
      look_joints: Arm joint positions from which the wrist camera sees the
        door's marker(s), rad.
      look_joints_fallbacks: More look poses (rad, each as long as
        `look_joints`), tried in order when the marker cannot be located
        from the previous one (marker not found, ambiguous or outside the
        detector's viewing rule, or the look move fails). If none locates
        it, the tree fails before the arm approaches the door. Unused when
        `detect` is False.
      camera_name: Camera resource for the marker detection.
      rgb_sensor: The camera's RGB sensor name.
      marker_size_m: Side of the markers' black square, meters.
      markers: The markers on the printer and their poses in it.
      target_deg: How far to open the door, degrees.
      fallback_deg: Shorter swings, degrees, tried longest first (whatever
        their order here), each only when every longer swing cannot be
        planned. A swing that starts and then fails is not followed by a
        shorter one: the tree releases the handle and fails. Each snaps to
        the nearest waypoint of the full arc; angles at or beyond
        `target_deg` are skipped.
      num_waypoints: Waypoints of the full arc (1..100); waypoint i is at
        `target_deg * (i + 1) / num_waypoints`. A step
        `target_deg / num_waypoints` above `DOOR_MAX_STEP_DEG` is rejected.
      grip_depth_m: How far past the grip point the tool goes along its
        approach axis, meters.
      approach_offset_m: Pre-grasp and retreat back-off along the approach
        axis, meters.
      detect: Whether to measure the printer's pose from its marker(s) before
        opening. False keeps the configured pose.
      handle_entity_name: The printer's entity the gripper holds; its contact
        with the gripper is excluded from collision checking on the moves
        that touch it. The Robot adapter checks it exists in the world.
      orientation_mode: `'RADIAL'` (point away from the radial origin) or
        `'FIXED_AZIMUTH'` (`azimuth_deg` for the whole arc).
      azimuth_deg: `FIXED_AZIMUTH` only: the approach azimuth, degrees.
      pitch_deg: Degrees below the horizontal the tool points, in (-90, 90).
      end_angle_to_radius_deg: `RADIAL` only: where the grip's turn on the
        bar ends, as the tool's azimuth relative to the door's radius (hinge
        out to the grip), degrees in [-180, 180] (the arc skill's
        `orientation.end_angle_to_radius_deg`); from there the tool turns with
        the door. Set by the door alone, wherever the printer stands. None:
        no end.
      joint_tightness_rad: Joint blending tightness of the swing.
      frame_prefix: Prefix of the arc frames' names.
      close_width_m: `icon_jaws` only: the width the jaws close to on the
        handle's bar, instead of `gripper.close_width_m` (the part's). Inside
        the bar's thickness, so the jaws stall on it and grip with the
        module's effort limit. None keeps the gripper's own.
      open_width_m: The width between the fingers at the door: before the
        approach and at every release of the handle. At 90 deg the jaws open
        along the door, towards the rail on the stock handle, so a full
        opening reaches it (research/REAL_ARM.md#4-door-open-and-close).
        `icon_jaws`: the jaws open to it, instead of `gripper.open_width_m`
        (the part's). `pinch` (the sim): the gripper still opens to its
        limit, in Gazebo too, and the tree then sets the belief fingers to
        it, so only the plans see the narrower jaws. None keeps the
        gripper's own.
      home_joint_configuration: Named joint configuration of the arm the tree
        ends at, after its last back-off, on success and on every failure
        that releases the handle. None ends where the back-off does.
      close_release_deg: The closing tree's release angle (`build_close_door_
        tree`, the real cell's door with its magnet), degrees open: it pushes
        the door back from `target_deg` to here and lets go. Not negative.
        The closing tree also needs it on one of the arc's waypoints (a
        multiple of `target_deg / num_waypoints`), or 0 (<prefix>_grasp, the
        door closed), and below `target_deg`, and checks that itself
        (`open_door.check_close_release`), so that the opening alone may
        override `target_deg`. The real cell releases above 0 and lets its
        magnet shut the door. Not the unload flow's
        `unload.close_release_deg` (the self-closing hinge's guided closing).
      rest_after_open_deg: Where the hinge leaves the door after the opening
        tree lets go, degrees open (the real hinge is biased to its 90 deg
        stop). Written to the belief door after the release and back-off
        (the belief only: nothing syncs it to Gazebo). None keeps the angle
        the swing reached.
      rest_after_close_deg: The same after the closing tree lets go (0: the
        real cell's magnet shuts the door). None keeps the release angle.
  """

  printer_object_name: str
  hinge_frame_name: str
  grip_frame_name: str
  radial_origin_object_name: str
  hinge_joint_name: str
  hinge_closed_q: float
  look_joints: tuple[float, ...]
  camera_name: str
  rgb_sensor: str
  marker_size_m: float
  markers: tuple[DoorMarkerConfig, ...]
  target_deg: float
  fallback_deg: tuple[float, ...]
  num_waypoints: int
  grip_depth_m: float
  approach_offset_m: float
  detect: bool = True
  look_joints_fallbacks: tuple[tuple[float, ...], ...] = ()
  handle_entity_name: str = "crank_handle"
  orientation_mode: str = "RADIAL"
  azimuth_deg: float = 0.0
  pitch_deg: float = 0.0
  end_angle_to_radius_deg: float | None = None
  joint_tightness_rad: float = 0.05
  frame_prefix: str = "arc"
  close_width_m: float | None = None
  open_width_m: float | None = None
  home_joint_configuration: str | None = None
  close_release_deg: float = 0.0
  rest_after_open_deg: float | None = None
  rest_after_close_deg: float | None = None
  radial_origin_frame_name: str | None = None

  def __post_init__(self) -> None:
    self._check_types()
    if not self.look_joints:
      raise ValueError("door.look_joints must not be empty.")
    for index, pose in enumerate(self.look_joints_fallbacks):
      if len(pose) != len(self.look_joints):
        raise ValueError(
          f"door.look_joints_fallbacks[{index}] needs "
          f"{len(self.look_joints)} joints, as door.look_joints, got "
          f"{len(pose)}."
        )
    poses = (self.look_joints, *self.look_joints_fallbacks)
    if len(set(poses)) != len(poses):
      raise ValueError(
        "door.look_joints_fallbacks must differ from each other and from "
        f"door.look_joints, got {[list(p) for p in poses]}."
      )
    if not 0.0 < self.target_deg <= 180.0:
      raise ValueError(
        f"door.target_deg must be in (0, 180], got {self.target_deg}."
      )
    if any(not 0.0 < angle <= 180.0 for angle in self.fallback_deg):
      raise ValueError(
        f"door.fallback_deg entries must be in (0, 180], got "
        f"{list(self.fallback_deg)}."
      )
    if not 1 <= self.num_waypoints <= 100:
      raise ValueError(
        f"door.num_waypoints must be in 1..100, got {self.num_waypoints}."
      )
    step = self.target_deg / self.num_waypoints
    if step > DOOR_MAX_STEP_DEG:
      raise ValueError(
        f"door.target_deg / door.num_waypoints must be at most "
        f"{DOOR_MAX_STEP_DEG} deg, got {step:g} deg."
      )
    if (
      self.hinge_closed_q
      < math.radians(self.target_deg) - _HINGE_Q_TOLERANCE_RAD
    ):
      raise ValueError(
        f"door.hinge_closed_q ({self.hinge_closed_q}) must be at least "
        f"radians(door.target_deg) ({math.radians(self.target_deg):.5f}): "
        "the opened door joint would go below 0."
      )
    if self.grip_depth_m < 0.0:
      raise ValueError(
        f"door.grip_depth_m must not be negative, got {self.grip_depth_m}."
      )
    if self.approach_offset_m <= 0.0:
      raise ValueError(
        f"door.approach_offset_m must be positive, got "
        f"{self.approach_offset_m}."
      )
    if self.marker_size_m <= 0.0:
      raise ValueError(
        f"door.marker_size_m must be positive, got {self.marker_size_m}."
      )
    if self.detect and not self.markers:
      raise ValueError("door.markers must not be empty when door.detect.")
    ids = [marker.id for marker in self.markers]
    if len(set(ids)) != len(ids):
      raise ValueError(f"door.markers ids must be unique, got {ids}.")
    if self.orientation_mode not in _DOOR_ORIENTATION_MODES:
      raise ValueError(
        f"door.orientation_mode must be one of {list(_DOOR_ORIENTATION_MODES)}"
        f", got '{self.orientation_mode}'."
      )
    if not -90.0 < self.pitch_deg < 90.0:
      raise ValueError(
        f"door.pitch_deg must be in (-90, 90), got {self.pitch_deg}."
      )
    cap = self.end_angle_to_radius_deg
    if cap is not None:
      if self.orientation_mode != "RADIAL":
        raise ValueError(
          "door.end_angle_to_radius_deg needs orientation_mode 'RADIAL', got "
          f"'{self.orientation_mode}'."
        )
      if not _is_number(cap) or not -180.0 <= cap <= 180.0:
        raise ValueError(
          "door.end_angle_to_radius_deg must be an angle in [-180, 180], got "
          f"{cap!r}."
        )
    if self.joint_tightness_rad <= 0.0:
      raise ValueError(
        f"door.joint_tightness_rad must be positive, got "
        f"{self.joint_tightness_rad}."
      )
    if self.close_release_deg < 0.0:
      raise ValueError(
        "door.close_release_deg must not be negative, got "
        f"{self.close_release_deg}."
      )
    hinge_range_deg = math.degrees(self.hinge_closed_q)
    for name in ("rest_after_open_deg", "rest_after_close_deg"):
      value = getattr(self, name)
      if value is None:
        continue
      if not _is_number(value) or not 0.0 <= value <= hinge_range_deg + 1e-6:
        raise ValueError(
          f"door.{name} must be an angle in [0, {hinge_range_deg:g}] deg (the"
          f" hinge's range), got {value!r}."
        )
    if (
      not self.frame_prefix
      or not self.frame_prefix[0].isalpha()
      or not set(self.frame_prefix) <= _FRAME_PREFIX_CHARS
    ):
      raise ValueError(
        "door.frame_prefix must be letters, digits and '_', starting with a "
        f"letter, got '{self.frame_prefix}'."
      )

  def _check_types(self) -> None:
    """Rejects YAML values of the wrong type (e.g. "false", 45.0, 0.5)."""
    for name in (
      "printer_object_name",
      "hinge_frame_name",
      "grip_frame_name",
      "radial_origin_object_name",
      "hinge_joint_name",
      "camera_name",
      "rgb_sensor",
      "handle_entity_name",
      "orientation_mode",
      "frame_prefix",
    ):
      value = getattr(self, name)
      if not isinstance(value, str) or not value:
        raise ValueError(
          f"door.{name} must be a non-empty string, got {value!r}."
        )
    frame = self.radial_origin_frame_name
    if frame is not None and (not isinstance(frame, str) or not frame):
      raise ValueError(
        "door.radial_origin_frame_name must be a non-empty string or absent,"
        f" got {frame!r}."
      )
    # Joined as "object/entity" in a collision rule.
    for name in ("printer_object_name", "handle_entity_name"):
      if "/" in getattr(self, name):
        raise ValueError(f"door.{name} must not contain '/'.")
    for name in (
      "hinge_closed_q",
      "marker_size_m",
      "target_deg",
      "grip_depth_m",
      "approach_offset_m",
      "azimuth_deg",
      "pitch_deg",
      "joint_tightness_rad",
      "close_release_deg",
    ):
      value = getattr(self, name)
      if not _is_number(value):
        raise ValueError(f"door.{name} must be a number, got {value!r}.")
      # NaN fails no range check below (e.g. a NaN hinge_closed_q would
      # write the belief door fully open), and inf passes the sign checks.
      if not math.isfinite(value):
        raise ValueError(f"door.{name} must be finite, got {value!r}.")
    for name in ("look_joints", "fallback_deg"):
      value = getattr(self, name)
      if not _is_number_tuple(value):
        raise ValueError(
          f"door.{name} must be a list of numbers, got {value!r}."
        )
      if not _is_finite_tuple(value):
        raise ValueError(f"door.{name} must be finite, got {value!r}.")
    poses = self.look_joints_fallbacks
    if not isinstance(poses, tuple) or not all(
      _is_number_tuple(pose) for pose in poses
    ):
      raise ValueError(
        "door.look_joints_fallbacks must be a list of lists of numbers, got "
        f"{poses!r}."
      )
    if not all(_is_finite_tuple(pose) for pose in poses):
      raise ValueError(
        f"door.look_joints_fallbacks must be finite, got {poses!r}."
      )
    if not _is_int(self.num_waypoints):
      raise ValueError(
        f"door.num_waypoints must be an integer, got {self.num_waypoints!r}."
      )
    if not isinstance(self.detect, bool):
      raise ValueError(
        f"door.detect must be true or false, got {self.detect!r}."
      )
    if not isinstance(self.markers, tuple) or not all(
      isinstance(m, DoorMarkerConfig) for m in self.markers
    ):
      raise ValueError("door.markers must be a tuple of DoorMarkerConfig.")
    width = self.close_width_m
    if width is not None and (
      not _is_number(width) or not 0.0 <= width < math.inf
    ):
      raise ValueError(
        f"door.close_width_m must be a finite width >= 0, got {width!r}."
      )
    width = self.open_width_m
    if width is not None and (
      not _is_number(width) or not 0.0 < width < math.inf
    ):
      raise ValueError(
        f"door.open_width_m must be a finite width > 0, got {width!r}."
      )
    if (
      self.close_width_m is not None
      and self.open_width_m is not None
      and not self.close_width_m < self.open_width_m
    ):
      raise ValueError(
        "door.close_width_m must be below door.open_width_m, got "
        f"{self.close_width_m} and {self.open_width_m}."
      )
    home = self.home_joint_configuration
    if home is not None and (not isinstance(home, str) or not home):
      raise ValueError(
        "door.home_joint_configuration must be a non-empty string, got "
        f"{home!r}."
      )


@dataclasses.dataclass(frozen=True)
class OutfeedSpot:
  """One spot of the outfeed line: the frames a released part is set down at.

  Attributes:
      place_frame: Frame of the tool holding the part at its resting height.
      preplace_frame: Pre-place frame, backed off along the approach.
      approach_frame: Entry frame above `preplace_frame`.
  """

  place_frame: str
  preplace_frame: str
  approach_frame: str


@dataclasses.dataclass(frozen=True)
class OutfeedConfig:
  """The outfeed line: where finished parts are released, instead of the bed.

  When set, a cycle picks the part from the infeed and releases it at an outfeed
  spot, then goes back to `view`: no set-down at A, no machine steps, no return
  to the bed.

  Attributes:
      spots: The line's spots, in the order they are filled. Only the first is
        used for now.
      transit_frame: Optional frame the arm passes through between `view` and a
        spot, both ways: `view` turned about the robot's base so the tool faces
        the outfeed. Without it the move from `view` to a spot is planned in one
        go, which can sweep the held part past the printer's corner.
  """

  spots: tuple[OutfeedSpot, ...]
  transit_frame: str | None = None


@dataclasses.dataclass(frozen=True)
class UnloadPartConfig:
  """One known part the unload flow may find on the bed.

  The part's origin is the centre of its bounding box, as of the test parts, so
  it rests half its height above what it stands on.

  Attributes:
      name: Unique name; also its instance name in the initial world.
      asset_id: Installed scene-object asset, e.g. `ai.intrinsic.test_benchy`.
      size_m: Full extents (x, y, z), metres. The jaws close across y.
      yaw_symmetry_degrees: How far it turns and can be grasped the same: 90 for
        a square footprint, else 180.
      mesh: Name of the mesh bundled with `ai.omts.locate_known_part`, or None
        for a box of `size_m`.
  """

  name: str
  asset_id: str
  size_m: tuple[float, float, float]
  yaw_symmetry_degrees: float
  mesh: str | None = None

  def __post_init__(self) -> None:
    for key in ("name", "asset_id"):
      value = getattr(self, key)
      if not isinstance(value, str) or not value:
        raise ValueError(f"unload.parts: {key} must be a non-empty string.")
    if not all(self.asset_id.rpartition(".")[::2]):
      raise ValueError(
        f"unload.parts '{self.name}': asset_id must be <package>.<name>, got"
        f" '{self.asset_id}'."
      )
    if (
      not _is_number_tuple(self.size_m)
      or len(self.size_m) != 3
      or not _is_finite_tuple(self.size_m)
      or min(self.size_m) <= 0.0
    ):
      raise ValueError(
        f"unload.parts '{self.name}': size_m must be 3 positive numbers, got"
        f" {self.size_m!r}."
      )
    if self.size_m[2] < UNLOAD_MIN_PART_HEIGHT_M:
      raise ValueError(
        f"unload.parts '{self.name}' is {self.size_m[2]} m tall; below"
        f" {UNLOAD_MIN_PART_HEIGHT_M} m the gripper cannot take it off the bed."
      )
    if self.yaw_symmetry_degrees not in (90.0, 180.0):
      raise ValueError(
        f"unload.parts '{self.name}': yaw_symmetry_degrees must be 90 or 180,"
        f" got {self.yaw_symmetry_degrees!r}."
      )

  @property
  def half_height_m(self) -> float:
    """The part's origin above what it stands on."""
    return self.size_m[2] / 2


# A part lower than this leaves the gripper no room over the bed.
UNLOAD_MIN_PART_HEIGHT_M = 0.025


@dataclasses.dataclass(frozen=True)
class UnloadConfig:
  """Exploring and unloading a printer (`tools/printer/unload_printer`).

  Attributes:
      placeholders: Keys whose values are not settled yet. While there is any,
        the tool refuses to run.
      start_joints: Where the arm must be when the run starts, and where it
        parks at the end, rad.
      printer_asset_id: Installed scene-object asset of the printer.
      nominal_printer_position: Where the printer should be, in `root`, metres.
      nominal_printer_yaw_degrees: ... and its heading.
      scan_joints: Look poses for the printer's marker, rad, in the order they
        are visited. The moves between them are not checked against the printer
        (it is not in the world yet), so only listed, offline-checked poses.
      printer_t_view_position: `view` (the tool, looking at the bed) in the
        measured printer's frame.
      printer_t_view_quaternion: ... (x, y, z, w).
      bed_centre: Centre of the bed's surface in the printer frame, metres.
      bed_half_extents: Half the searched bed area along the printer's x and y.
      parts: The known parts.
      handle_look_joints: Look poses for the open door's handle, rad. May be
        empty: the door is then taken from the world reading (Gazebo, or
        where the opening left it on a real arm) and the bar from the door
        model (tools/printer/unload_flow.py).
      close_release_deg: The door angle the closing arc ends at, where the arm
        lets go, degrees.
      outfeed_positions: (x, y) of each of `outfeed.spots`, on the ground.
      outfeed_yaw_degrees: The direction the tool leans at the spots.
      lift_m: After the grasp, how far the part goes straight up (world +z).
      retract_m: Then how far it goes level, along the printer's +y (out of
        the printer, towards the robot). Both keep the tool's orientation.
        Not along the tool's axis: with the D415 that hits the printer's mid
        rail.
      bed_view_fallback_joints: Joint poses to look at the bed from, in turn,
        when the part is not located from `view`.
      ignore_rows_from: Image rows from this one down are what the gripper
        covers; the locate skills ignore them (0: none).
      min_score: The located part's lowest accepted score.
      min_margin: ... and lead over the next candidate.
      min_coverage: ... and measured share of its visible surface.
      settle_seconds: Dwell before an image is taken.
  """

  start_joints: tuple[float, ...]
  printer_asset_id: str
  nominal_printer_position: tuple[float, float, float]
  nominal_printer_yaw_degrees: float
  scan_joints: tuple[tuple[float, ...], ...]
  printer_t_view_position: tuple[float, float, float]
  printer_t_view_quaternion: tuple[float, float, float, float]
  bed_centre: tuple[float, float, float]
  bed_half_extents: tuple[float, float]
  parts: tuple[UnloadPartConfig, ...]
  handle_look_joints: tuple[tuple[float, ...], ...]
  close_release_deg: float
  outfeed_positions: tuple[tuple[float, float], ...]
  outfeed_yaw_degrees: float
  lift_m: float = 0.02
  retract_m: float = 0.2
  bed_view_fallback_joints: tuple[tuple[float, ...], ...] = ()
  ignore_rows_from: int = 480
  placeholders: tuple[str, ...] = ()
  min_score: float = 0.85
  min_margin: float = 0.1
  min_coverage: float = 0.4
  settle_seconds: float = 1.0

  def __post_init__(self) -> None:
    for key, length in (
      ("nominal_printer_position", 3),
      ("printer_t_view_position", 3),
      ("printer_t_view_quaternion", 4),
      ("bed_centre", 3),
      ("bed_half_extents", 2),
      ("start_joints", None),
    ):
      self._check_numbers(key, getattr(self, key), length)
    for key, length in (
      ("scan_joints", len(self.start_joints)),
      ("handle_look_joints", len(self.start_joints)),
      ("bed_view_fallback_joints", len(self.start_joints)),
      ("outfeed_positions", 2),
    ):
      rows = getattr(self, key)
      if not isinstance(rows, tuple) or (
        not rows
        and key not in ("bed_view_fallback_joints", "handle_look_joints")
      ):
        raise ValueError(f"unload.{key} must be a non-empty list.")
      for index, row in enumerate(rows):
        self._check_numbers(f"{key}[{index}]", row, length)
    for key in (
      "nominal_printer_yaw_degrees",
      "close_release_deg",
      "outfeed_yaw_degrees",
      "min_score",
      "min_margin",
      "min_coverage",
      "settle_seconds",
      "lift_m",
      "retract_m",
    ):
      value = getattr(self, key)
      if not _is_number(value) or not math.isfinite(value):
        raise ValueError(f"unload.{key} must be a number, got {value!r}.")
    norm = math.sqrt(sum(v * v for v in self.printer_t_view_quaternion))
    if abs(norm - 1.0) > 1e-3:
      raise ValueError(
        f"unload.printer_t_view_quaternion must be unit length, got {norm}."
      )
    # The hinges pull the door shut from about 15 deg; below 3 deg the arm
    # would press the closed door.
    if not 3.0 <= self.close_release_deg <= 10.0:
      raise ValueError(
        f"unload.close_release_deg must be in [3, 10], got"
        f" {self.close_release_deg}."
      )
    # 0 would mean "the skill's default" to ai.omts.locate_known_part.
    for key in ("min_score", "min_margin", "min_coverage"):
      if not 0.0 < getattr(self, key) <= 1.0:
        raise ValueError(
          f"unload.{key} must be in (0, 1], got {getattr(self, key)}."
        )
    if min(self.bed_half_extents) <= 0.0:
      raise ValueError("unload.bed_half_extents must be positive.")
    if self.ignore_rows_from < 0 or self.ignore_rows_from != int(
      self.ignore_rows_from
    ):
      raise ValueError(
        "unload.ignore_rows_from must be a whole number, not negative, got"
        f" {self.ignore_rows_from}."
      )
    if not 0.0 < self.lift_m <= 0.03:
      raise ValueError(
        f"unload.lift_m must be in (0, 0.03], got {self.lift_m}."
      )
    if not 0.05 <= self.retract_m <= 0.3:
      raise ValueError(
        f"unload.retract_m must be in [0.05, 0.3], got {self.retract_m}."
      )
    if self.settle_seconds < 0.0:
      raise ValueError("unload.settle_seconds must not be negative.")
    names = [part.name for part in self.parts]
    if not names or len(set(names)) != len(names):
      raise ValueError(f"unload.parts needs unique names, got {names}.")

  @staticmethod
  def _check_numbers(key: str, value: Any, length: int | None) -> None:
    if (
      not _is_number_tuple(value)
      or not value
      or not _is_finite_tuple(value)
      or (length is not None and len(value) != length)
    ):
      wanted = (
        "finite numbers" if length is None else f"{length} finite numbers"
      )
      raise ValueError(f"unload.{key} must be {wanted}, got {value!r}.")


@dataclasses.dataclass(frozen=True)
class AppConfig:
  """Top-level configuration for a machine tending cell deployment.

  Attributes:
      cell_name: Identifier of the configured workcell (e.g. `'omts'`).
      robot: Robot arm and tool frame configuration.
      gripper: End-effector gripper configuration.
      vision: 3D perception and pose estimation configuration.
      frames: Named world transform frames for motion planning.
      cycle: Cycle execution, force, and timeout parameters.
      machine: Optional CNC enclosure, vise, and handshake configuration.
      grasp: Grasp planner selection. Defaults to the built-in cuboid-center
        planner when the section is omitted.
      door: Optional printer door opening configuration (`None` when the
        section is omitted).
      outfeed: Optional outfeed line. `None` keeps the machine tending cycle.
      unload: Optional explore-and-unload flow. Only
        `tools/printer/unload_printer` reads it.
  """

  cell_name: str
  robot: RobotConfig
  gripper: GripperConfig
  vision: VisionConfig
  frames: FramesConfig
  cycle: CycleConfig
  machine: MachineConfig | None = None
  grasp: GraspConfig = dataclasses.field(default_factory=GraspConfig)
  door: DoorConfig | None = None
  outfeed: OutfeedConfig | None = None
  unload: UnloadConfig | None = None

  def __post_init__(self) -> None:
    # The known-pose infeed reads the part's pose once, when the tree is
    # built; a shifted return would leave later cycles grasping the old pose.
    if (
      self.vision.infeed_mode == "known_pose"
      and self.cycle.return_shift is not None
    ):
      raise ValueError(
        "vision.infeed_mode 'known_pose' needs the part returned where it was "
        "picked: remove cycle.return_shift."
      )
    if self.cycle.with_door and self.door is None:
      raise ValueError(
        "cycle.with_door needs a 'door' section: the door's opening and"
        " closing trees are built from it."
      )

  @property
  def pick_touchdown(self) -> Touchdown:
    """Returns compliant touchdown parameters for picking from the infeed."""
    return Touchdown(
      force_n=self.cycle.pick_touchdown_force_newtons,
      standoff_m=self.cycle.standoff_distance_meters,
      timeout_s=self.cycle.touchdown_timeout_seconds,
      retract_after_m=self.cycle.retract_distance_meters,
    )

  @property
  def load_touchdown(self) -> Touchdown:
    """Returns compliant touchdown parameters for seating into the CNC vise."""
    return Touchdown(
      force_n=self.cycle.load_seat_force_newtons,
      standoff_m=self.cycle.standoff_distance_meters,
      timeout_s=self.cycle.touchdown_timeout_seconds,
      retract_after_m=0.0,
    )

  @property
  def unload_touchdown(self) -> Touchdown:
    """Returns compliant touchdown parameters for grasping from the CNC vise."""
    return Touchdown(
      force_n=self.cycle.unload_touchdown_force_newtons,
      standoff_m=(
        self.cycle.standoff_distance_meters + self.cycle.retract_distance_meters
      ),
      timeout_s=self.cycle.touchdown_timeout_seconds,
      retract_after_m=self.cycle.retract_distance_meters,
    )

  @property
  def return_touchdown(self) -> Touchdown:
    """Returns compliant touchdown parameters for returning to the infeed."""
    return Touchdown(
      force_n=self.cycle.return_touchdown_force_newtons,
      standoff_m=(
        self.cycle.standoff_distance_meters + self.cycle.retract_distance_meters
      ),
      timeout_s=self.cycle.touchdown_timeout_seconds,
      retract_after_m=0.0,
    )


def _construct_section(
  cls: type[_T],
  raw_data: dict[str, Any],
  section_name: str,
  file_path: pathlib.Path,
) -> _T:
  """Validates that all fields of `cls` exist in `raw_data[section_name]` and constructs it."""
  if section_name not in raw_data or not isinstance(
    raw_data[section_name], dict
  ):
    raise KeyError(
      f"Missing required configuration section '{section_name}' in {file_path}"
    )

  section_dict = dict(raw_data[section_name])
  if section_name == "gripper":
    gripper_type = section_dict.get("type")
    if gripper_type == "robotiq":
      required_fields = {
        "type",
        "joint_name",
        "open_position",
        "close_position",
      }
    elif gripper_type == "dio":
      required_fields = {
        "type",
        "dio_open_pin",
        "dio_close_pin",
        "dio_output_block_name",
      }
    elif gripper_type == "pinch":
      required_fields = {"type", "resource_name"}
    elif gripper_type == "icon_jaws":
      required_fields = {
        "type",
        "resource_name",
        "icon_resource_name",
        "gripper_part",
        "open_width_m",
        "close_width_m",
      }
    else:
      required_fields = {"type"}
  else:
    required_fields = {
      f.name
      for f in dataclasses.fields(cls)  # type: ignore[arg-type]
      if f.default is dataclasses.MISSING
      and f.default_factory is dataclasses.MISSING
    }
  missing_fields = required_fields - set(section_dict.keys())
  if missing_fields:
    sorted_missing = sorted(missing_fields)
    raise KeyError(
      f"Missing required configuration field(s) {sorted_missing} in section "
      f"'{section_name}' of {file_path}"
    )

  if section_name == "robot" and section_dict.get("sync_joints") is not None:
    sync = dict(section_dict["sync_joints"])
    if not isinstance(sync.get("parts"), dict):
      raise ValueError(
        "robot.sync_joints.parts must map ICON part names to world object"
        f" names in {file_path}"
      )
    sync["parts"] = tuple(sync["parts"].items())
    section_dict["sync_joints"] = SyncJointsConfig(**sync)
  if section_name == "vision" and section_dict.get("registration") is not None:
    section_dict["registration"] = PoseEstimatorRegistration(
      **section_dict["registration"]
    )
  if section_name == "vision" and section_dict.get("target_limits") is not None:
    limits = dict(section_dict["target_limits"])
    for corner in ("workspace_min", "workspace_max"):
      if isinstance(limits.get(corner), list):
        limits[corner] = tuple(limits[corner])
    section_dict["target_limits"] = TargetLimitsConfig(**limits)
  if section_name == "vision" and isinstance(
    section_dict.get("sensor_ids"), list
  ):
    section_dict["sensor_ids"] = tuple(
      int(x) for x in section_dict["sensor_ids"]
    )
  elif section_name == "cycle":
    if section_dict.get("return_shift") is not None:
      section_dict["return_shift"] = ReturnShiftConfig(
        **section_dict["return_shift"]
      )
    if isinstance(section_dict.get("workpiece_support_objects"), list):
      section_dict["workpiece_support_objects"] = tuple(
        str(x) for x in section_dict["workpiece_support_objects"]
      )
  elif section_name == "machine":
    for joint_key in (
      "door_open_joints",
      "door_closed_joints",
      "vise_open_joints",
      "vise_closed_joints",
    ):
      if isinstance(section_dict.get(joint_key), list):
        section_dict[joint_key] = tuple(
          float(x) for x in section_dict[joint_key]
        )
  elif section_name == "grasp" and isinstance(
    section_dict.get("moveit_surfaces"), list
  ):
    section_dict["moveit_surfaces"] = tuple(
      int(x) for x in section_dict["moveit_surfaces"]
    )
  elif section_name == "door":
    for key in ("look_joints", "fallback_deg"):
      if isinstance(section_dict.get(key), list):
        section_dict[key] = _number_list_to_tuple(section_dict[key])
    # A list of poses; anything else is kept for the type checks.
    poses = section_dict.get("look_joints_fallbacks")
    if isinstance(poses, list):
      section_dict["look_joints_fallbacks"] = tuple(
        _number_list_to_tuple(pose) if isinstance(pose, list) else pose
        for pose in poses
      )
    section_dict["markers"] = _construct_door_markers(
      section_dict["markers"], file_path
    )

  return cls(**section_dict)


def _construct_door_markers(
  raw_markers: Any, file_path: pathlib.Path
) -> tuple[DoorMarkerConfig, ...]:
  """Builds `door.markers`, failing loudly on a missing marker field."""
  if raw_markers is None:
    return ()
  if not isinstance(raw_markers, list):
    raise ValueError(
      f"Section 'door' field 'markers' of {file_path} must be a list."
    )
  required = {f.name for f in dataclasses.fields(DoorMarkerConfig)}
  markers = []
  for index, raw in enumerate(raw_markers):
    if not isinstance(raw, dict):
      raise ValueError(
        f"Entry {index} of 'door.markers' in {file_path} must be a mapping."
      )
    missing = required - set(raw)
    if missing:
      raise KeyError(
        f"Missing required configuration field(s) {sorted(missing)} in "
        f"section 'door.markers[{index}]' of {file_path}"
      )
    # As in the other sections, an unknown (e.g. misspelled) key is an error.
    unknown = set(raw) - required
    if unknown:
      raise ValueError(
        f"Unknown field(s) {sorted(unknown)} in section "
        f"'door.markers[{index}]' of {file_path}"
      )
    position, quaternion = raw["position"], raw["quaternion"]
    markers.append(
      DoorMarkerConfig(
        id=raw["id"],
        position=(
          _number_list_to_tuple(position)
          if isinstance(position, list)
          else position
        ),
        quaternion=(
          _number_list_to_tuple(quaternion)
          if isinstance(quaternion, list)
          else quaternion
        ),
      )
    )
  return tuple(markers)


def _number_list_to_tuple(values: list[Any]) -> tuple[Any, ...]:
  """Numbers become floats; anything else is kept for the type checks."""
  return tuple(float(v) if _is_number(v) else v for v in values)


def _load_outfeed(
  raw_data: dict[str, Any], file_path: pathlib.Path
) -> OutfeedConfig | None:
  """Reads the optional `outfeed` section: a non-empty list of spots."""
  section = raw_data.get("outfeed")
  if section is None:
    return None
  spots = section.get("spots") if isinstance(section, dict) else None
  if not isinstance(spots, list) or not spots:
    raise KeyError(
      f"Section 'outfeed' of {file_path} needs a non-empty 'spots' list"
    )
  required = {f.name for f in dataclasses.fields(OutfeedSpot)}
  for index, spot in enumerate(spots):
    missing = required - set(spot) if isinstance(spot, dict) else required
    if missing:
      raise KeyError(
        f"Missing required configuration field(s) {sorted(missing)} in "
        f"outfeed spot {index} of {file_path}"
      )
  return OutfeedConfig(
    spots=tuple(
      OutfeedSpot(**{k: spot[k] for k in required}) for spot in spots
    ),
    transit_frame=section.get("transit_frame"),
  )


def _merge(base: dict[str, Any], over: dict[str, Any]) -> dict[str, Any]:
  """`over` on top of `base`: mappings merge key by key, anything else
  (scalars, lists, null) replaces the base's value."""
  merged = dict(base)
  for key, value in over.items():
    if isinstance(value, dict) and isinstance(merged.get(key), dict):
      merged[key] = _merge(merged[key], value)
    else:
      merged[key] = value
  return merged


def _read_layered(
  file_path: pathlib.Path, seen: tuple[pathlib.Path, ...]
) -> dict[str, Any]:
  """Reads a config file, merged over the file its `base` key names.

  `base` is a path relative to the file. A config can then hold only what it
  changes in another (configs/rebot/app_config_real_perception.yaml over
  app_config_real.yaml), so the two cannot drift apart.

  Raises:
      ValueError: Not a mapping, a `base` that is not a string, or a cycle.
  """
  resolved = file_path.resolve()
  if resolved in seen:
    chain = " -> ".join(str(p) for p in (*seen, resolved))
    raise ValueError(f"Configuration 'base' files form a cycle: {chain}")
  raw = yaml.safe_load(file_path.read_text(encoding="utf-8"))
  if not isinstance(raw, dict):
    raise ValueError(
      f"Configuration file {file_path} must contain a top-level mapping."
    )
  if "base" not in raw:
    return raw
  base = raw.pop("base")
  if not isinstance(base, str) or not base:
    raise ValueError(
      f"'base' in {file_path} must be a path to another configuration file."
    )
  return _merge(_read_layered(file_path.parent / base, (*seen, resolved)), raw)


def _load_unload(
  raw_data: dict[str, Any], file_path: pathlib.Path
) -> UnloadConfig | None:
  """Reads the optional `unload` section, rejecting missing and unknown keys."""
  section = raw_data.get("unload")
  if section is None:
    return None

  def tuples(value: Any) -> Any:
    if isinstance(value, list):
      return tuple(tuples(v) for v in value)
    return float(value) if _is_number(value) else value

  def build(cls: type[_T], raw: Any, where: str) -> _T:
    if not isinstance(raw, dict):
      raise ValueError(f"Section '{where}' of {file_path} must be a mapping.")
    fields = dataclasses.fields(cls)  # type: ignore[arg-type]
    missing = {
      f.name for f in fields if f.default is dataclasses.MISSING
    } - set(raw)
    if missing:
      raise KeyError(
        f"Missing required configuration field(s) {sorted(missing)} in section"
        f" '{where}' of {file_path}"
      )
    unknown = set(raw) - {f.name for f in fields}
    if unknown:
      raise ValueError(
        f"Unknown field(s) {sorted(unknown)} in section '{where}' of"
        f" {file_path}"
      )
    return cls(**{k: tuples(v) for k, v in raw.items()})

  section = dict(section) if isinstance(section, dict) else section
  if isinstance(section, dict) and "parts" in section:
    if not isinstance(section["parts"], list):
      raise ValueError(f"'unload.parts' of {file_path} must be a list.")
    section["parts"] = [
      build(UnloadPartConfig, part, f"unload.parts[{index}]")
      for index, part in enumerate(section["parts"])
    ]
  return build(UnloadConfig, section, "unload")


def load_app_config(path: str | pathlib.Path) -> AppConfig:
  """Loads and strictly validates an AppConfig from a YAML or JSON configuration file.

  Fails loudly with KeyError if any required section or field is omitted.

  Args:
      path: File path to the YAML configuration file.

  Returns:
      Populated AppConfig dataclass instance.
  """
  file_path = pathlib.Path(path)
  raw_data = _read_layered(file_path, ())
  if "cell_name" not in raw_data or not raw_data["cell_name"]:
    raise KeyError(f"Missing required field 'cell_name' in {file_path}")

  machine_config = (
    _construct_section(MachineConfig, raw_data, "machine", file_path)
    if "machine" in raw_data and raw_data["machine"] is not None
    else None
  )
  grasp_config = (
    _construct_section(GraspConfig, raw_data, "grasp", file_path)
    if "grasp" in raw_data and raw_data["grasp"] is not None
    else GraspConfig()
  )
  door_config = (
    _construct_section(DoorConfig, raw_data, "door", file_path)
    if "door" in raw_data and raw_data["door"] is not None
    else None
  )

  outfeed_config = _load_outfeed(raw_data, file_path)

  return AppConfig(
    cell_name=str(raw_data["cell_name"]),
    robot=_construct_section(RobotConfig, raw_data, "robot", file_path),
    gripper=_construct_section(GripperConfig, raw_data, "gripper", file_path),
    machine=machine_config,
    vision=_construct_section(VisionConfig, raw_data, "vision", file_path),
    frames=_construct_section(FramesConfig, raw_data, "frames", file_path),
    cycle=_construct_section(CycleConfig, raw_data, "cycle", file_path),
    grasp=grasp_config,
    door=door_config,
    outfeed=outfeed_config,
    unload=_load_unload(raw_data, file_path),
  )
