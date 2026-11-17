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
import tempfile
import time
import urllib.request
from pathlib import Path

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
from intrinsic.assets.proto.v1 import resolved_dependency_pb2
from intrinsic.assets.scene_objects.proto import scene_object_manifest_pb2
from intrinsic.geometry.processing import pipeline_config_pb2
from intrinsic.perception.proto.v1 import (
  train_service_pb2,
  train_service_pb2_grpc,
)
from intrinsic.scene.proto.v1 import (
  scene_object_import_pb2 as import_pb2,
)
from intrinsic.scene.proto.v1 import (
  scene_object_import_pb2_grpc as import_grpc,
)

from research.tools.mesh_tools import decimate as decimate_mesh
from research.tools.mesh_tools import read_stl, write_stl
from skills.perception import train_requests

# The package of installed parts and their estimators, as the cell's ids use.
PACKAGE = "ai.intrinsic"
TRAIN_SERVICE = "train_service"
RUNTIME_INSTANCE = "intrinsic_runtime"
# Typical PLA print: solid PLA, and the effective solid fraction of shells and
# sparse infill (the in-repo printed part is 20 g in 48 cm^3, 34 % of solid PLA).
PLA_DENSITY = 1240.0  # kg/m^3
PRINT_FILL = 0.34

MESH_TYPES = {
  ".stl": import_pb2.SceneFileData.STL,
  ".glb": import_pb2.SceneFileData.GLB,
}


@dataclasses.dataclass
class Imported:
  scene_object: object
  volume_m3: float
  centroid_m: np.ndarray
  triangles: int
  closed: bool
  collision_triangles: int = 0
  collision_closed: bool = False


def fetch_job_stl(address: str, job_id: int) -> Path:
  """The service's STL of a job, saved to a file (the service's route through
  the ingress; see services/prusalink/README.md)."""
  url = f"http://{address}/ext/services/prusalink/v1/jobs/{job_id}/model.stl"
  with urllib.request.urlopen(url, timeout=120) as response:  # noqa: S310
    data = response.read()
  path = Path(tempfile.mkdtemp()) / f"job{job_id}.stl"
  path.write_bytes(data)
  print(f"fetched {url}: {len(data)} bytes")
  return path


def mesh_for_import(
  path: Path, units: str, decimate: int | None = None
) -> tuple[bytes, tuple[float, float, float] | None]:
  """The mesh to import, and its size in metres (None for a GLB)."""
  if path.suffix.lower() == ".glb":
    return path.read_bytes(), None
  tri = read_stl(path)
  if decimate and len(tri) > decimate:
    # In the file's own units: the decimation is not scale independent.
    before = len(tri)
    tri = decimate_mesh(tri, decimate)
    print(f"decimated {before} -> {len(tri)} triangles")
  tri = tri * (0.001 if units == "mm" else 1.0)
  lo, hi = tri.reshape(-1, 3).min(0), tri.reshape(-1, 3).max(0)
  tri = tri - (lo + hi) / 2
  size = (hi - lo) * 1000
  print(
    f"{path.name}: {len(tri)} triangles, "
    f"{size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} mm, origin centred"
  )
  return write_stl(tri), tuple(float(v) for v in (hi - lo))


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


# The geometry types of an imported scene object, as the import names them. The
# pose estimator and the renderer use the visual one; the planner and the
# simulator use the collision one.
VISUAL = "Intrinsic_Visual"
COLLISION = "Intrinsic_Collision"
GEOMETRY_TYPES = (VISUAL, COLLISION)


def pipeline_step(spec: str) -> pipeline_config_pb2.PipelineStep:
  """One geometry-processing step of the import service, from `name[:args]`,
  lengths in millimetres (the service takes metres):

    simplify:<hausdorff_mm>     mesh simplification within this distance
    alpha_wrap:<alpha_mm>       watertight wrap of messy geometry (CGAL)
    convex_hull                 the convex hull
    coacd:<threshold>:<hulls>   approximate convex decomposition
    remesh:<factor>:<iters>     isotropic remeshing, edges reduced by factor
  """
  name, *args = spec.split(":")
  try:
    if name == "simplify":
      return pipeline_config_pb2.PipelineStep(
        mesh_simplification=pipeline_config_pb2.MeshSimplificationProcessorConfig(
          max_hausdorff_distance=float(args[0]) / 1000
        )
      )
    if name == "alpha_wrap":
      return pipeline_config_pb2.PipelineStep(
        alpha_wrap=pipeline_config_pb2.AlphaWrapProcessorConfig(
          alpha=float(args[0]) / 1000
        )
      )
    if name == "convex_hull":
      return pipeline_config_pb2.PipelineStep(
        convex_hull=pipeline_config_pb2.ConvexHullProcessorConfig()
      )
    if name == "coacd":
      return pipeline_config_pb2.PipelineStep(
        coacd=pipeline_config_pb2.CoacdProcessorConfig(
          threshold=float(args[0]), max_convex_hull=int(args[1])
        )
      )
    if name == "remesh":
      return pipeline_config_pb2.PipelineStep(
        isotropic_remeshing=pipeline_config_pb2.IsotropicRemeshingProcessorConfig(
          edge_reduction_factor=float(args[0]), num_iterations=int(args[1])
        )
      )
  except (IndexError, ValueError) as exc:
    raise ValueError(f"bad geometry step {spec!r}: {exc}") from exc
  raise ValueError(f"unknown geometry step {name!r}")


def import_mesh(
  solution,
  data: bytes,
  file_type,
  name: str,
  pipelines: dict[str, list[str]] | None = None,
) -> Imported:
  """Imports a mesh (in metres) as a scene object named `name`.

  Args:
      pipelines: Per geometry type (`VISUAL`, `COLLISION`), the import
        service's processing steps to apply, in order (see `pipeline_step`).
  """
  stub = import_grpc.SceneObjectImportStub(solution.grpc_channel)
  config = import_pb2.ImportSceneObjectConfig(scene_object_name=name)
  for geometry_type, steps in (pipelines or {}).items():
    operation = config.geometry_operations.operations[geometry_type]
    operation.steps.extend(pipeline_step(spec) for spec in steps)
  request = import_pb2.ImportSceneObjectRequest(
    file=import_pb2.SceneFileData(data=data, file_type=file_type),
    config=config,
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
    collision_triangles=response.collision_stats.num_triangles,
    collision_closed=response.collision_stats.closed,
  )


def sphere_inertia(volume: float, mass: float) -> np.ndarray:
  """Inertia of a solid sphere of the part's volume and mass, 0.4 m r^2 on each
  axis: an approximation the simulation does not mind."""
  radius = (3 * volume / (4 * np.pi)) ** (1 / 3)
  return 0.4 * mass * radius**2 * np.eye(3)


# A part fills about this fraction of its bounding box: the volume estimate for a
# mesh that is not closed (a G-code mesh is a union of overlapping extrusion
# boxes), whose own volume the import service cannot give.
BOX_FILL = 0.3


def print_mass(
  imported: Imported, size_m: tuple[float, float, float] | None = None
) -> float:
  """The printed part's mass. From the mesh's volume; from its bounding box
  (`size_m`) when the mesh is not closed or has no volume."""
  volume = imported.volume_m3
  if (not imported.closed or volume <= 0) and size_m is not None:
    volume = BOX_FILL * size_m[0] * size_m[1] * size_m[2]
    imported.volume_m3 = volume  # the inertia uses it too
  return PLA_DENSITY * PRINT_FILL * volume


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
  request = train_requests.training_request(
    scene_object,
    split_id(scene_object_id).name,
    split_id(pose_estimator_id),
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


def register_with_skill(
  solution,
  scene_object_id: str,
  pose_estimator_id: str,
  confidence_threshold: float,
) -> None:
  """The same registration, as the skill `ai.omts.register_pose_estimator`
  run by the executive (what a behavior tree node does)."""
  from intrinsic.solutions import behavior_tree as bt  # noqa: PLC0415

  executive = solution.executive
  if executive.has_operation and not executive.operation.done:
    raise RuntimeError("The executive has an active operation; stop it first")
  action = solution.skills.ai.omts.register_pose_estimator(
    scene_object=split_id(scene_object_id),
    pose_estimator=split_id(pose_estimator_id),
    confidence_threshold=confidence_threshold,
    # The platform's own instance; it is not a solution resource.
    installed_assets=resolved_dependency_pb2.ResolvedDependency(
      name=RUNTIME_INSTANCE
    ),
    train_service=solution.resources[TRAIN_SERVICE],
  )
  executive.run(
    bt.BehaviorTree(
      name="Register pose estimator", root=bt.Task(action=action)
    ),
    silence_outputs=True,
  )
