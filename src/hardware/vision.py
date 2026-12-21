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

"""Vision and 3D camera hardware interfaces and Orbbec SBL implementation."""

import abc
import datetime
from unittest import mock

from intrinsic.assets import id_utils
from intrinsic.assets.proto import id_pb2
from intrinsic.assets.proto.v1 import resolved_dependency_pb2
from intrinsic.math.proto import point_pb2
from intrinsic.perception.proto.v1 import pose_estimator_id_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments, provided
from intrinsic.solutions import proto_building as pb

from src.core.config import TargetLimitsConfig, VisionConfig
from src.utils.dynamic_frame_calculator import (
  calculate_and_update_dynamic_frames,
)
from src.utils.script_utils import create_dwell_task, load_python_script

# The solution's own installed-assets service, which the registration skill
# reads the scene object from (`ResolvedDependency` by instance name).
_RUNTIME_INSTANCE = "intrinsic_runtime"
_DEFAULT_PACKAGE = "ai.intrinsic"


def target_limit_kwargs(limits: TargetLimitsConfig | None) -> dict:
  """`ai.omts.plan_cuboid_grasp`'s parameters for `limits`: only those set,
  so an unset limit stays off in the skill."""
  if limits is None:
    return {}
  kwargs: dict = {}
  if limits.workspace_min is not None and limits.workspace_max is not None:
    kwargs["workspace_min"] = point_pb2.Point(
      x=limits.workspace_min[0],
      y=limits.workspace_min[1],
      z=limits.workspace_min[2],
    )
    kwargs["workspace_max"] = point_pb2.Point(
      x=limits.workspace_max[0],
      y=limits.workspace_max[1],
      z=limits.workspace_max[2],
    )
  if limits.max_reach_m is not None:
    kwargs["max_reach_m"] = limits.max_reach_m
  if limits.reach_origin_object:
    kwargs["reach_origin_object"] = limits.reach_origin_object
  if limits.max_tilt_degrees is not None:
    kwargs["max_tilt_degrees"] = limits.max_tilt_degrees
  return kwargs


def _asset_id(asset_id: str) -> id_pb2.Id:
  """An asset id string as a proto; a bare name is in `ai.intrinsic`."""
  if id_utils.is_id(asset_id):
    return id_pb2.Id(
      package=id_utils.package_from(asset_id), name=id_utils.name_from(asset_id)
    )
  return id_pb2.Id(package=_DEFAULT_PACKAGE, name=asset_id)


def _get_camera_resource(
  solution: deployments.Solution,
  camera_name: str,
) -> provided.ResourceHandle:
  """Resolves the camera resource handle from solution resources."""
  if isinstance(solution.resources, dict) and camera_name in solution.resources:
    return solution.resources[camera_name]
  try:
    return solution.resources[camera_name]
  except (KeyError, AttributeError, TypeError) as exc:
    raise ValueError(
      f"Camera resource '{camera_name}' not found in solution resources."
    ) from exc


def _get_perception_resource(
  solution: deployments.Solution,
  service_name: str,
) -> provided.ResourceHandle:
  """Resolves the perception service resource handle from solution resources."""
  if (
    isinstance(solution.resources, dict) and service_name in solution.resources
  ):
    return solution.resources[service_name]
  try:
    return solution.resources[service_name]
  except (KeyError, AttributeError, TypeError) as exc:
    raise ValueError(
      f"Perception service resource '{service_name}' not found in solution resources."
    ) from exc


class VisionInterface(abc.ABC):
  """Abstract interface for perception acquisition and pose estimation."""

  @abc.abstractmethod
  def build_capture_image_task(self, name: str | None = None) -> bt.Node:
    """Builds a task to trigger camera image acquisition."""
    raise NotImplementedError

  def build_registration_task(self) -> bt.Node | None:
    """Builds the task that registers the pose estimator, or None if the cell
    leaves registration to the operator.

    It is built apart from the perception step so the tree can run it once,
    before the arm moves: a failed registration should not leave the arm at
    `view`, and registering is not part of any one cycle.
    """
    return None

  @abc.abstractmethod
  def build_perception_and_spawn_task(
    self,
    approach_offset_z: float,
    parent_object: str,
    pregrasp_frame_name: str,
    grasp_frame_name: str,
    tool_object_name: str,
    tool_frame_name: str,
    publish_grasp_frames: bool = True,
    approach_tilt_degrees: float = 0.0,
    yaw_symmetry_degrees: float = 180.0,
    max_tries: int = 3,
    retry_delay_sec: float = 1.0,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a composite task to capture RGB-D, estimate 6D poses, and update world frames."""
    raise NotImplementedError


class OrbbecVision(VisionInterface):
  """Orbbec 3D camera perception adapter using Intrinsic Core SBL perception skills."""

  def __init__(
    self,
    solution: deployments.Solution,
    config: VisionConfig,
    log_debug_data: bool = True,
  ) -> None:
    """Initializes the Orbbec 3D vision adapter.

    Args:
        solution: Connected SBL deployment instance.
        config: Scoped VisionConfig defining camera, estimator, and sensor IDs.
        log_debug_data: Whether to log debug point clouds and images in SBL.
    """
    self._solution = solution
    self._camera_name = config.camera_name
    self._perception_service_name = config.perception_service_name
    self._pose_estimator_id = config.pose_estimator_id
    self._scene_object_id = config.scene_object_id
    self._sensor_ids = list(config.sensor_ids)
    self._min_num_instances = config.min_num_instances
    self._min_safe_z = config.min_safe_z
    self._registration = config.registration
    self._frame_calculator = config.frame_calculator
    self._estimate_timeout_s = config.estimate_timeout_s
    self._target_limits = config.target_limits
    self._log_debug_data = log_debug_data

    # Resolve resource handles strictly by configured name
    self._camera_resource = _get_camera_resource(solution, config.camera_name)
    self._perception_resource = _get_perception_resource(
      solution, config.perception_service_name
    )

  def build_registration_task(self) -> bt.Node | None:
    if self._registration is None:
      return None
    return self._build_registration_task()

  def _build_registration_task(self) -> bt.Node:
    """Registers the pose estimator for the scene object; a no-op if it is.

    The estimator is an installed asset that a deploy removes, so the cell
    registers it itself (`ai.omts.register_pose_estimator`) rather than by hand.
    """
    registration = self._registration
    assert registration is not None
    action = self._solution.skills.ai.omts.register_pose_estimator(
      installed_assets=resolved_dependency_pb2.ResolvedDependency(
        name=_RUNTIME_INSTANCE
      ),
      train_service=self._solution.resources[registration.train_service_name],
      scene_object=_asset_id(self._scene_object_id),
      pose_estimator=_asset_id(self._pose_estimator_id),
      text_prompt=registration.text_prompt,
      confidence_threshold=registration.confidence_threshold,
      visibility_threshold=registration.visibility_threshold,
      refinement_iters=registration.refinement_iters,
    )
    return bt.Task(action=action, name="0. Register Pose Estimator")

  def build_capture_image_task(self, name: str | None = None) -> bt.Node:
    """Builds a single image capture task."""
    task_name = name or f"Capture Image ({self._camera_name})"
    action = self._solution.skills.ai.intrinsic.capture_images(
      camera=self._camera_resource,
      sensor_ids=self._sensor_ids,
      log_debug_data=self._log_debug_data,
    )
    return bt.Task(action=action, name=task_name)

  def build_perception_and_spawn_task(
    self,
    approach_offset_z: float,
    parent_object: str,
    pregrasp_frame_name: str,
    grasp_frame_name: str,
    tool_object_name: str,
    tool_frame_name: str,
    publish_grasp_frames: bool = True,
    approach_tilt_degrees: float = 0.0,
    yaw_symmetry_degrees: float = 180.0,
    max_tries: int = 3,
    retry_delay_sec: float = 1.0,
    name: str | None = None,
  ) -> bt.Node:
    """Builds the pipeline to capture RGB-D, estimate 6D poses, and dynamically update grasp frames.

    Args:
        approach_offset_z: Vertical offset in meters from grasp to pre-grasp.
        parent_object: World object owning the output frames.
        pregrasp_frame_name: Pre-grasp frame to publish.
        grasp_frame_name: Grasp frame to publish.
        tool_object_name: World object owning the moving tool frame.
        tool_frame_name: Moving tool frame, used to pick the grasp rotation
          closest to the arm's current wrist pose.
        publish_grasp_frames: Whether the cuboid-center heuristic publishes the
          grasp and pre-grasp frames. Set to False when an external grasp
          planner owns them; the workpiece pose update and the `min_safe_z`
          check still run, since both are localization concerns.
        approach_tilt_degrees: Pitch of the published grasp from vertical,
          leaning away from the robot base; see `GraspConfig`.
        yaw_symmetry_degrees: Workpiece footprint symmetry for the tilted
          grasp (180 or 90); see `GraspConfig`.
        max_tries: Attempts before the pipeline gives up.
        retry_delay_sec: Dwell between attempts.
        name: Optional custom behavior tree task name.

    Returns:
        Behavior tree node running the perception pipeline.
    """
    task_name = name or "Perception & Dynamic Grasp Frame Update Pipeline"

    skills = self._solution.skills

    # 1. Capture RGB-D Images
    capture_action = skills.ai.intrinsic.capture_images(
      camera=self._camera_resource,
      sensor_ids=self._sensor_ids,
      log_debug_data=self._log_debug_data,
    )
    capture_task = bt.Task(
      action=capture_action, name="1. Capture RGB-D Images"
    )

    # 2. Estimate 6D Poses via Multi-View / FoundationPose
    pkg = (
      id_utils.package_from(self._pose_estimator_id)
      if id_utils.is_id(self._pose_estimator_id)
      else "ai.intrinsic"
    )
    est_name = (
      id_utils.name_from(self._pose_estimator_id)
      if id_utils.is_id(self._pose_estimator_id)
      else self._pose_estimator_id
    )

    pose_estimator_proto = pose_estimator_id_pb2.PoseEstimatorId(
      id=est_name,
      package=pkg,
    )

    estimate_action = skills.ai.intrinsic.estimate_pose_multi_view(
      perception=self._perception_resource,
      pose_estimator=pose_estimator_proto,
      capture_data=[capture_action.result.capture_data],
      min_num_instances=self._min_num_instances,
      log_debug_data=self._log_debug_data,
    )
    if self._estimate_timeout_s is not None:
      # The executive fails the call after this, so a hung estimator (7e)
      # fails into the retry below instead of holding the cycle.
      estimate_action.execute_timeout = datetime.timedelta(
        seconds=self._estimate_timeout_s
      )
    estimate_task = bt.Task(
      action=estimate_action, name="2. Estimate 6D Workpiece Poses"
    )

    # 3. Workpiece pose update, and optionally the cuboid-center grasp and
    #    pre-grasp frames, via bt.PythonScript
    build_calc = (
      self._create_frame_calc_skill_task
      if self._frame_calculator == "skill"
      else self._create_frame_calc_script_task
    )
    calc_task = build_calc(
      estimate_action=estimate_action,
      approach_offset_z=approach_offset_z,
      parent_object=parent_object,
      pregrasp_frame_name=pregrasp_frame_name,
      grasp_frame_name=grasp_frame_name,
      tool_object_name=tool_object_name,
      tool_frame_name=tool_frame_name,
      publish_grasp_frames=publish_grasp_frames,
      approach_tilt_degrees=approach_tilt_degrees,
      yaw_symmetry_degrees=yaw_symmetry_degrees,
    )

    acquisition_and_calc_seq = bt.Sequence(
      name="Perception Capture, Estimation & Frame Calculation",
      children=[
        capture_task,
        estimate_task,
        calc_task,
      ],
    )
    pipeline: bt.Node = acquisition_and_calc_seq
    if max_tries > 1:
      recovery_task = create_dwell_task(
        dwell_time_sec=retry_delay_sec,
        solution=self._solution,
        task_name=f"Perception Retry Dwell ({retry_delay_sec}s)",
      )
      pipeline = bt.Retry(
        max_tries=max_tries,
        child=acquisition_and_calc_seq,
        recovery=recovery_task,
        name=task_name,
      )
    return pipeline

  def _frame_task_name(self, publish_grasp_frames: bool) -> str:
    return (
      "3. Calculate & Update Dynamic Grasp & Pre-Grasp Frames"
      if publish_grasp_frames
      else "3. Update Detected Workpiece Pose"
    )

  def _create_frame_calc_skill_task(
    self,
    estimate_action: bt.ActionBase,
    approach_offset_z: float,
    parent_object: str,
    pregrasp_frame_name: str,
    grasp_frame_name: str,
    tool_object_name: str,
    tool_frame_name: str,
    publish_grasp_frames: bool = True,
    approach_tilt_degrees: float = 0.0,
    yaw_symmetry_degrees: float = 180.0,
  ) -> bt.Task:
    """The same step as the script, as the `ai.omts.plan_cuboid_grasp` skill."""
    action = self._solution.skills.ai.omts.plan_cuboid_grasp(
      camera_t_target=estimate_action.result.estimates[0].root_t_target,
      camera_name=self._camera_name,
      parent_object=parent_object,
      pregrasp_frame_name=pregrasp_frame_name,
      grasp_frame_name=grasp_frame_name,
      tool_object_name=tool_object_name,
      tool_frame_name=tool_frame_name,
      target_scene_object_id=self._scene_object_id,
      approach_offset_z=approach_offset_z,
      min_safe_z=self._min_safe_z,
      publish_grasp_frames=publish_grasp_frames,
      approach_tilt_degrees=approach_tilt_degrees,
      yaw_symmetry_degrees=yaw_symmetry_degrees,
      **target_limit_kwargs(self._target_limits),
    )
    return bt.Task(
      action=action, name=self._frame_task_name(publish_grasp_frames)
    )

  def _create_frame_calc_script_task(
    self,
    estimate_action: bt.ActionBase,
    approach_offset_z: float,
    parent_object: str,
    pregrasp_frame_name: str,
    grasp_frame_name: str,
    tool_object_name: str,
    tool_frame_name: str,
    publish_grasp_frames: bool = True,
    approach_tilt_degrees: float = 0.0,
    yaw_symmetry_degrees: float = 180.0,
  ) -> bt.Task:
    """Builds the bt.PythonScript task for dynamic frame calculation and world updates."""
    first_est = estimate_action.result.estimates[0].root_t_target
    if hasattr(self._solution, "proto_builder") and not isinstance(
      self._solution.proto_builder, mock.MagicMock
    ):
      signature = self._solution.proto_builder.create_signature_with_args(
        parameters=pb.MessageSpec(
          fields=[
            pb.FieldSpec(
              type="float",
              name="pos_x",
              number=1,
              arg=first_est.position.x,
            ),
            pb.FieldSpec(
              type="float",
              name="pos_y",
              number=2,
              arg=first_est.position.y,
            ),
            pb.FieldSpec(
              type="float",
              name="pos_z",
              number=3,
              arg=first_est.position.z,
            ),
            pb.FieldSpec(
              type="float",
              name="ori_x",
              number=4,
              arg=first_est.orientation.x,
            ),
            pb.FieldSpec(
              type="float",
              name="ori_y",
              number=5,
              arg=first_est.orientation.y,
            ),
            pb.FieldSpec(
              type="float",
              name="ori_z",
              number=6,
              arg=first_est.orientation.z,
            ),
            pb.FieldSpec(
              type="float",
              name="ori_w",
              number=7,
              arg=first_est.orientation.w,
            ),
            pb.FieldSpec(
              type="float",
              name="approach_offset_z",
              number=8,
              arg=approach_offset_z,
            ),
            pb.FieldSpec(
              type="string",
              name="parent_object",
              number=9,
              arg=parent_object,
            ),
            pb.FieldSpec(
              type="string",
              name="pregrasp_frame_name",
              number=10,
              arg=pregrasp_frame_name,
            ),
            pb.FieldSpec(
              type="string",
              name="grasp_frame_name",
              number=11,
              arg=grasp_frame_name,
            ),
            pb.FieldSpec(
              type="string",
              name="camera_name",
              number=12,
              arg=self._camera_name,
            ),
            pb.FieldSpec(
              type="string",
              name="target_scene_object_id",
              number=13,
              arg=self._scene_object_id,
            ),
            pb.FieldSpec(
              type="float",
              name="min_safe_z",
              number=14,
              arg=self._min_safe_z,
            ),
            pb.FieldSpec(
              type="string",
              name="tool_object_name",
              number=15,
              arg=tool_object_name,
            ),
            pb.FieldSpec(
              type="string",
              name="tool_frame_name",
              number=16,
              arg=tool_frame_name,
            ),
            pb.FieldSpec(
              type="bool",
              name="publish_grasp_frames",
              number=17,
              arg=publish_grasp_frames,
            ),
            pb.FieldSpec(
              type="float",
              name="approach_tilt_degrees",
              number=18,
              arg=approach_tilt_degrees,
            ),
            pb.FieldSpec(
              type="float",
              name="yaw_symmetry_degrees",
              number=19,
              arg=yaw_symmetry_degrees,
            ),
          ]
        ),
      )
    else:
      signature = None

    calc_script = bt.PythonScript(
      signature_with_args=signature,
      function_body=load_python_script(calculate_and_update_dynamic_frames),
    )
    return bt.Task(
      action=calc_script, name=self._frame_task_name(publish_grasp_frames)
    )
