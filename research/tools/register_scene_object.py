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

"""Registers a pose estimator for a scene object you hold, not an installed asset.

`register_using_ioc_train_service` (intrinsic-core) reads the scene object from
an installed asset. A training job only needs the scene object proto, so this
takes it directly; the rest is that tool's flow, which is a py_binary and cannot
be imported (intrinsic_perception/.../ioc_train_service/tools).
"""

import time

import grpc
from google.longrunning import operations_pb2, operations_pb2_grpc
from intrinsic.assets.proto import (
  id_pb2,
  installed_assets_pb2,
  installed_assets_pb2_grpc,
)
from intrinsic.perception.proto.v1 import (
  pose_estimation_config_pb2,
  pose_range_pb2,
  target_pb2,
  train_service_pb2,
)
from intrinsic_perception.intrinsic.perception.service.ioc_train_service.proto import (
  ioc_pose_estimator_params_pb2,
)
from intrinsic_perception.intrinsic.perception.service.ioc_train_service.service import (
  ioc_train_service,
)

_VERSION = "0.0.1"


# The pose estimator service's instance name, for the ingress's routing header.
_ESTIMATOR_SERVICE = "nvidia_pose_estimator_service"


def _varint_field(number: int, payload: bytes) -> bytes:
  assert len(payload) < 128
  return bytes([number << 3 | 2, len(payload)]) + payload


def clear_registration(solution, pose_estimator_id: str) -> bool:
  """Removes a registered pose estimator, so its id can be registered again.

  Registering under an id that already exists reports success and keeps the old
  mesh and settings, so the old registration has to go first: the installed
  asset the training job saved is uninstalled, and the estimator service's
  cached CAD model and settings for the id are evicted (its
  PoseEstimationService.DeletePoseEstimation). Safe for an id that was never
  registered.

  Returns:
    Whether an installed asset was uninstalled.
  """
  package, _, name = pose_estimator_id.rpartition(".")
  if not package or not name:
    raise ValueError(f"not a package.name id: {pose_estimator_id}")
  asset_id = id_pb2.Id(package=package, name=name)
  channel = solution.grpc_channel
  installed = installed_assets_pb2_grpc.InstalledAssetsStub(channel)
  existed = True
  try:
    installed.GetInstalledAsset(
      installed_assets_pb2.GetInstalledAssetRequest(id=asset_id)
    )
  except grpc.RpcError as e:
    if e.code() != grpc.StatusCode.NOT_FOUND:
      raise
    existed = False
  if existed:
    op = installed.DeleteInstalledAsset(
      installed_assets_pb2.DeleteInstalledAssetRequest(asset=asset_id)
    )
    operations = operations_pb2_grpc.OperationsStub(channel)
    while not op.done:
      time.sleep(0.5)
      op = operations.GetOperation(
        operations_pb2.GetOperationRequest(name=op.name)
      )
    if op.HasField("error"):
      raise RuntimeError(f"uninstalling {pose_estimator_id}: {op.error}")
  # The service keeps the mesh and settings in memory, by id, even for an asset
  # that is no longer installed.
  request = _varint_field(
    1,
    _varint_field(1, package.encode()) + _varint_field(2, name.encode()),
  )
  channel.unary_unary(
    "/intrinsic_proto.perception.v1.PoseEstimationService/DeletePoseEstimation",
    request_serializer=lambda b: b,
    response_deserializer=lambda b: b,
  )(
    request,
    metadata=(("x-resource-instance-name", _ESTIMATOR_SERVICE),),
    timeout=30,
  )
  return existed


def register(
  solution,
  scene_object,
  part_name: str,
  pose_estimator_id: str,
  refinement_iters: int = 5,
  confidence_threshold: float = 0.25,
  visibility_threshold: float = 0.15,
  text_prompt: str = "object on a table",
  poll_s: float = 1.0,
) -> None:
  """Trains and saves a pose estimator for scene_object.

  Args:
    solution: A connected deployment.
    scene_object: The SceneObject proto of the part, origin at its frame.
    part_name: The target's id.
    pose_estimator_id: Full id, package.name, of the estimator to save. An
      existing registration under this id is removed first (clear_registration),
      since the service would otherwise keep its old mesh and settings.
    refinement_iters: FoundationPose refinement iterations.
    confidence_threshold: SAM 3's threshold for the prompt.
    visibility_threshold: Minimum visibility.
    text_prompt: SAM 3's prompt.
    poll_s: Seconds between polls of the job.
  """
  package, _, name = pose_estimator_id.rpartition(".")
  if not package or not name:
    raise ValueError(f"not a package.name id: {pose_estimator_id}")
  if clear_registration(solution, pose_estimator_id):
    print(f"replaced the registration {pose_estimator_id}")
  config = pose_estimation_config_pb2.PoseEstimationConfig()
  config.targets.append(
    target_pb2.Target(
      id=part_name,
      scene_object=scene_object,
      pose_range=pose_range_pb2.PoseRange(min_distance=0.5, max_distance=1.5),
    )
  )
  params = ioc_pose_estimator_params_pb2.IocPoseEstimatorParams(
    refinement_iters=refinement_iters,
    confidence_threshold=confidence_threshold,
    visibility_threshold=visibility_threshold,
    text_prompt=text_prompt,
  )
  config.inference_params.Pack(params)
  request = train_service_pb2.CreateTrainingJobRequest(
    pose_estimation_config=config,
    pose_estimator_type=train_service_pb2.PoseEstimatorType.POSE_ESTIMATOR_TYPE_UNSPECIFIED,
    asset_metadata=train_service_pb2.AssetMetadata(
      asset_name=name,
      id_version=id_pb2.IdVersion(
        id=id_pb2.Id(package=package, name=name), version=_VERSION
      ),
    ),
  )
  stub = ioc_train_service.IocTrainService(
    assets_stub=installed_assets_pb2_grpc.InstalledAssetsStub(
      solution.grpc_channel
    )
  )
  job = stub.CreateTrainingJob(request)
  while True:
    try:
      op = stub.GetTrainingJob(
        operations_pb2.GetOperationRequest(name=job.name)
      )
    except grpc.RpcError:
      time.sleep(poll_s)
      continue
    if op.done:
      if op.HasField("error"):
        raise RuntimeError(f"training job failed: {op.error}")
      break
    time.sleep(poll_s)
  stub.SaveTrainingJob(
    train_service_pb2.SaveTrainingJobRequest(
      name=job.name, asset_id=id_pb2.Id(package=package, name=name)
    )
  )
  stub.DeleteTrainingJob(operations_pb2.DeleteOperationRequest(name=job.name))
