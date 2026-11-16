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

"""A printed part as an installed scene-object asset, and its pose estimator.

Step 5g (research/HANDOFF.md). The installed scene-object asset is the artifact
that registration and the world share, as in intrinsic-core: the `create_object`
skill and the stock registration both read a part from an installed asset. So:

1. `import_mesh`: SceneObjectImport.ImportSceneObject turns a mesh (STL or GLB)
   into a SceneObject; `set_physics` replaces the import's placeholder physics.
2. `install`: InstalledAssets.CreateInstalledAsset makes it the asset
   `ai.intrinsic.<name>`.
3. `register`: the deployed `train_service` (ai.intrinsic.ioc_train_service)
   builds and saves a pose estimator for the installed asset. The service saves
   the estimator itself, so this needs only to read the asset.

Nothing here changes the world. Import and install come from
`print-part-import`'s research/tools/import_part.py (step 4h); registration
calls the deployed service through ingress, the way a skill reaches a service,
instead of a local IocTrainService as intrinsic-core's CLI does.
"""

import dataclasses
import time

import grpc
import numpy as np
from google.longrunning import operations_pb2, operations_pb2_grpc
from google.protobuf import descriptor_pb2
from intrinsic.assets.proto import (
  documentation_pb2,
  id_pb2,
  installed_assets_pb2,
  installed_assets_pb2_grpc,
  vendor_pb2,
  view_pb2,
)
from intrinsic.assets.scene_objects.proto import scene_object_manifest_pb2
from intrinsic.perception.proto.v1 import (
  pose_estimation_config_pb2,
  pose_range_pb2,
  target_pb2,
  train_service_pb2,
  train_service_pb2_grpc,
)
from intrinsic.scene.proto.v1 import (
  scene_object_import_pb2 as import_pb2,
)
from intrinsic.scene.proto.v1 import (
  scene_object_import_pb2_grpc as import_grpc,
)
from intrinsic_perception.intrinsic.perception.service.ioc_train_service.proto import (
  ioc_pose_estimator_params_pb2,
)

# The package of installed parts and their estimators, as the cell's ids use.
PACKAGE = "ai.intrinsic"
TRAIN_SERVICE = "train_service"
# The estimator version intrinsic-core's registration tool gives.
ESTIMATOR_VERSION = "0.0.1"

# Typical PLA print: solid PLA, and the effective solid fraction of shells and
# sparse infill (the in-repo printed part is 20 g in 48 cm^3, 34 % of solid PLA).
PLA_DENSITY = 1240.0  # kg/m^3
PRINT_FILL = 0.34

MESH_TYPES = {
  ".stl": import_pb2.SceneFileData.STL,
  ".glb": import_pb2.SceneFileData.GLB,
}


@dataclasses.dataclass(frozen=True)
class Imported:
  scene_object: object
  volume_m3: float
  centroid_m: np.ndarray
  triangles: int
  closed: bool


def wait(channel, op, timeout_s: float, what: str):
  """Polls a long-running operation (the import service does not implement
  WaitOperation)."""
  stub = operations_pb2_grpc.OperationsStub(channel)
  end = time.monotonic() + timeout_s
  while not op.done and time.monotonic() < end:
    time.sleep(0.5)
    op = stub.GetOperation(
      operations_pb2.GetOperationRequest(name=op.name), timeout=30
    )
  if not op.done:
    raise RuntimeError(f"{what} timed out")
  if op.HasField("error"):
    raise RuntimeError(f"{what} failed: {op.error.message}")
  return op


def import_mesh(solution, data: bytes, file_type, name: str) -> Imported:
  """Imports a mesh (in metres) as a scene object named `name`."""
  stub = import_grpc.SceneObjectImportStub(solution.grpc_channel)
  request = import_pb2.ImportSceneObjectRequest(
    file=import_pb2.SceneFileData(data=data, file_type=file_type),
    config=import_pb2.ImportSceneObjectConfig(scene_object_name=name),
  )
  op = wait(
    solution.grpc_channel,
    stub.ImportSceneObject(request, timeout=60),
    900,
    "import",
  )
  response = import_pb2.ImportSceneObjectResponse()
  op.response.Unpack(response)
  stats = response.visual_stats
  c = stats.volumetric_centroid
  return Imported(
    scene_object=response.scene_object,
    volume_m3=stats.volume,
    centroid_m=np.array([c.x, c.y, c.z]),
    triangles=stats.num_triangles,
    closed=stats.closed,
  )


def sphere_inertia(volume: float, mass: float) -> np.ndarray:
  """Inertia of a solid sphere of the part's volume and mass, 0.4 m r^2 on each
  axis: an approximation the simulation does not mind."""
  radius = (3 * volume / (4 * np.pi)) ** (1 / 3)
  return 0.4 * mass * radius**2 * np.eye(3)


def print_mass(imported: Imported) -> float:
  return PLA_DENSITY * PRINT_FILL * imported.volume_m3


def set_print_physics(imported: Imported, mass_kg: float) -> int:
  """Replaces the import's placeholder physics (5742 kg/m^3, the centre of mass
  at the origin, 1 kg m^2 of inertia) with the print's mass, the import's
  volumetric centroid and a sphere's inertia. Returns the links set."""
  inertia = sphere_inertia(imported.volume_m3, mass_kg)
  cm = imported.centroid_m
  n = 0
  for entity in imported.scene_object.entities:
    if entity.HasField("link") and entity.link.HasField("physics_component"):
      pc = entity.link.physics_component
      pc.mass_kg = mass_kg
      pc.this_t_center_of_mass.position.x = float(cm[0])
      pc.this_t_center_of_mass.position.y = float(cm[1])
      pc.this_t_center_of_mass.position.z = float(cm[2])
      del pc.inertia.values[:]
      pc.inertia.rows = pc.inertia.cols = 3
      pc.inertia.values.extend(float(v) for v in inertia.ravel())
      n += 1
  return n


def install(solution, scene_object, name: str, source: str) -> str:
  """Installs the scene object as `ai.intrinsic.<name>`; returns its id. A
  repeat install replaces the asset while no instance uses it. A deploy
  uninstalls assets its solution does not declare."""
  stub = installed_assets_pb2_grpc.InstalledAssetsStub(solution.grpc_channel)
  manifest = scene_object_manifest_pb2.ProcessedSceneObjectManifest(
    metadata=scene_object_manifest_pb2.SceneObjectMetadata(
      id=id_pb2.Id(package=PACKAGE, name=name),
      display_name=name,
      vendor=vendor_pb2.Vendor(display_name="OMTS"),
      documentation=documentation_pb2.Documentation(
        description=f"Printed part, imported from {source}"
      ),
    ),
    assets=scene_object_manifest_pb2.ProcessedSceneObjectAssets(
      scene_object_model=scene_object,
      file_descriptor_set=descriptor_pb2.FileDescriptorSet(),
    ),
  )
  request = installed_assets_pb2.CreateInstalledAssetRequest(
    asset=installed_assets_pb2.CreateInstalledAssetRequest.Asset(
      scene_object=manifest
    ),
    policy=installed_assets_pb2.UPDATE_POLICY_UPDATE_UNUSED,
  )
  wait(
    solution.grpc_channel,
    stub.CreateInstalledAsset(request),
    120,
    "install",
  )
  return f"{PACKAGE}.{name}"


def split_id(asset_id: str) -> id_pb2.Id:
  package, _, name = asset_id.rpartition(".")
  if not package or not name:
    raise ValueError(f"not an asset id: {asset_id!r}")
  return id_pb2.Id(package=package, name=name)


def installed_scene_object(solution, asset_id: str):
  """The scene object of an installed scene-object asset."""
  stub = installed_assets_pb2_grpc.InstalledAssetsStub(solution.grpc_channel)
  asset = stub.GetInstalledAsset(
    installed_assets_pb2.GetInstalledAssetRequest(
      id=split_id(asset_id),
      view=view_pb2.AssetViewType.ASSET_VIEW_TYPE_FULL,
    )
  )
  return asset.deployment_data.scene_object.manifest.assets.scene_object_model


def training_request(
  scene_object,
  part_name: str,
  pose_estimator_id: str,
  confidence_threshold: float,
  refinement_iters: int = 5,
  visibility_threshold: float = 0.15,
  text_prompt: str = "object on a table",
  min_distance: float = 0.5,
  max_distance: float = 1.5,
) -> train_service_pb2.CreateTrainingJobRequest:
  """The training job intrinsic-core's register_using_ioc_train_service builds
  (its settings for the reBot cell, as research/tools:configure_cell passes)."""
  config = pose_estimation_config_pb2.PoseEstimationConfig()
  config.targets.append(
    target_pb2.Target(
      id=part_name,
      scene_object=scene_object,
      pose_range=pose_range_pb2.PoseRange(
        min_distance=min_distance, max_distance=max_distance
      ),
    )
  )
  config.inference_params.Pack(
    ioc_pose_estimator_params_pb2.IocPoseEstimatorParams(
      refinement_iters=refinement_iters,
      confidence_threshold=confidence_threshold,
      visibility_threshold=visibility_threshold,
      text_prompt=text_prompt,
    )
  )
  estimator = split_id(pose_estimator_id)
  return train_service_pb2.CreateTrainingJobRequest(
    pose_estimation_config=config,
    pose_estimator_type=train_service_pb2.POSE_ESTIMATOR_TYPE_UNSPECIFIED,
    asset_metadata=train_service_pb2.AssetMetadata(
      asset_name=estimator.name,
      id_version=id_pb2.IdVersion(id=estimator, version=ESTIMATOR_VERSION),
    ),
  )


def register(
  solution,
  scene_object_id: str,
  pose_estimator_id: str,
  confidence_threshold: float,
  timeout_s: float = 120,
) -> None:
  """Registers a pose estimator for an installed scene-object asset with the
  deployed train service. Fails if the estimator id is already installed (the
  service adds new assets only): uninstall it first."""
  scene_object = installed_scene_object(solution, scene_object_id)
  request = training_request(
    scene_object,
    split_id(scene_object_id).name,
    pose_estimator_id,
    confidence_threshold,
  )
  metadata = (("x-resource-instance-name", TRAIN_SERVICE),)
  stub = train_service_pb2_grpc.TrainServiceStub(solution.grpc_channel)
  op = stub.CreateTrainingJob(request, metadata=metadata, timeout=60)
  end = time.monotonic() + timeout_s
  while not op.done:
    if time.monotonic() > end:
      raise RuntimeError(f"training {op.name} timed out")
    time.sleep(0.5)
    op = stub.GetTrainingJob(
      operations_pb2.GetOperationRequest(name=op.name),
      metadata=metadata,
      timeout=30,
    )
  try:
    if op.HasField("error"):
      raise RuntimeError(f"training failed: {op.error.message}")
    stub.SaveTrainingJob(
      train_service_pb2.SaveTrainingJobRequest(
        name=op.name, asset_id=split_id(pose_estimator_id)
      ),
      metadata=metadata,
      timeout=60,
    )
  except grpc.RpcError as e:
    if e.code() == grpc.StatusCode.ALREADY_EXISTS:
      raise RuntimeError(
        f"{pose_estimator_id} is already installed: run `inctl asset "
        f"uninstall {pose_estimator_id}` first"
      ) from e
    raise
  finally:
    stub.DeleteTrainingJob(
      operations_pb2.DeleteOperationRequest(name=op.name),
      metadata=metadata,
      timeout=30,
    )
