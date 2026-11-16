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

"""Spike (step 5g): can a skill register a pose estimator?

Probes the two unknowns of a registration skill against a running cluster:

1. `world`: what the world's object proto holds for a part, which is all a
   skill's ExecuteContext can read (no InstalledAssets stub).
2. `train`: whether the deployed `train_service` instance accepts the same
   calls as the CLI, through ingress with `x-resource-instance-name`, which is
   how a skill reaches a service. The scene object is taken from
   InstalledAssets here, as the CLI does.
"""

import sys
import time

import grpc
from absl import app, flags
from google.longrunning import operations_pb2
from intrinsic.assets.proto import (
  id_pb2,
  installed_assets_pb2,
  installed_assets_pb2_grpc,
  view_pb2,
)
from intrinsic.perception.proto.v1 import train_service_pb2_grpc
from intrinsic.solutions import deployments
from intrinsic_perception.intrinsic.perception.service.ioc_train_service.tools import (
  register_using_ioc_train_service as reg,
)

_STEP = flags.DEFINE_enum("probe_step", "world", ["world", "train"], "Probe.")


def _world(solution) -> None:
  obj = solution.world._get_object_proto(
    reg.id_utils.name_from(reg._SCENE_OBJECT_ID.value)
  )  # pylint: disable=protected-access
  print("fields set on the world object proto:")
  for field, value in obj.ListFields():
    text = str(value)
    print(f"  {field.name}: {len(text)} chars")
  print("has scene-object-like data:", [f.name for f, _ in obj.ListFields()])
  print("--- entities / geometry mentions:")
  text = str(obj)
  for key in ("intcas", "geo_ref", "cas_uri", "scene_object", "mesh"):
    print(f"  {key!r} in proto text: {key in text}")


def _train(solution) -> None:
  assets = installed_assets_pb2_grpc.InstalledAssetsStub(solution.grpc_channel)
  asset = assets.GetInstalledAsset(
    installed_assets_pb2.GetInstalledAssetRequest(
      id=id_pb2.Id(
        package="ai.intrinsic",
        name=reg.id_utils.name_from(reg._SCENE_OBJECT_ID.value),
      ),
      view=view_pb2.AssetViewType.ASSET_VIEW_TYPE_FULL,
    )
  )
  scene_object = (
    asset.deployment_data.scene_object.manifest.assets.scene_object_model
  )
  request = reg.get_create_training_job_request(
    scene_object=scene_object,
    part_name=reg.id_utils.name_from(reg._SCENE_OBJECT_ID.value),
    pose_estimator_id=reg._POSE_ESTIMATOR_ID.value,
    refinement_iters=5,
    confidence_threshold=0.25,
    visibility_threshold=0.15,
    text_prompt="object on a table",
  )
  # The way a skill reaches a service: the ingress channel plus the instance
  # name header (cf. skills/printer/printer_skills.py).
  metadata = (("x-resource-instance-name", "train_service"),)
  channel = solution.grpc_channel
  stub = train_service_pb2_grpc.TrainServiceStub(channel)
  t0 = time.monotonic()
  op = stub.CreateTrainingJob(request, metadata=metadata, timeout=60)
  print("created", op.name)
  while True:
    op = stub.GetTrainingJob(
      operations_pb2.GetOperationRequest(name=op.name),
      metadata=metadata,
      timeout=30,
    )
    if op.done:
      break
    time.sleep(0.5)
  print("done, error:", op.HasField("error"), op.error.message)
  from intrinsic.perception.proto.v1 import train_service_pb2

  saved = stub.SaveTrainingJob(
    train_service_pb2.SaveTrainingJobRequest(
      name=op.name,
      asset_id=id_pb2.Id(
        package=reg.id_utils.package_from(reg._POSE_ESTIMATOR_ID.value),
        name=reg.id_utils.name_from(reg._POSE_ESTIMATOR_ID.value),
      ),
    ),
    metadata=metadata,
    timeout=60,
  )
  print("saved", saved.id_version.id.name, f"in {time.monotonic() - t0:.1f}s")
  stub.DeleteTrainingJob(
    operations_pb2.DeleteOperationRequest(name=op.name),
    metadata=metadata,
    timeout=30,
  )


def main(argv) -> None:
  del argv
  solution = deployments.connect(
    address=reg._ADDRESS.value or "localhost:17080"
  )
  try:
    {"world": _world, "train": _train}[_STEP.value](solution)
  except grpc.RpcError as exc:
    print("RPC failed:", exc.code(), exc.details())
    sys.exit(1)


if __name__ == "__main__":
  app.run(main)
