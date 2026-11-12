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

"""Imports an STL into the running cell as a part, with no redeploy.

Reads an STL (binary or ASCII), converts it to metres and moves its origin to
the centre of its bounding box, so that the mesh's frame is the part's frame
(the pose estimator's registration ignores a visual pose). Sends it to the
cluster's scene object import service, then creates the world object with the
returned scene object, on the printer's bed, named --name.

The part is also spawned into the running Gazebo (its own spawner service, in
the simulator's pod), so no `apply_scene_updates --reset_sim` is needed: a reset rebuilds
Gazebo's world and leaves a connected viewer drawing stale entities. The spawn
only adds: a name already in the simulation cannot be replaced live (use a new
name, or --no_spawn and reset), and objects moved in the belief world (--park)
do not move in the simulation until it is reset.

  bazel run //research/tools:import_part -- --stl /tmp/part.stl --name my_part
"""

import argparse
import re
import struct
import subprocess
import time
from pathlib import Path

import grpc
import numpy as np
from google.longrunning import operations_pb2, operations_pb2_grpc
from google.protobuf import descriptor_pb2, empty_pb2
from intrinsic.assets.proto import (
  documentation_pb2,
  id_pb2,
  installed_assets_pb2,
  installed_assets_pb2_grpc,
  vendor_pb2,
)
from intrinsic.assets.scene_objects.proto import scene_object_manifest_pb2
from intrinsic.math.python import data_types, proto_conversion
from intrinsic.scene.proto.v1 import (
  scene_object_import_pb2 as import_pb2,
)
from intrinsic.scene.proto.v1 import (
  scene_object_import_pb2_grpc as import_grpc,
)
from intrinsic.simulation.gazebo.proto import spawner_service_pb2 as spawner_pb2
from intrinsic.solutions import deployments

from research.tools import a_frames, cell, register_scene_object


def read_stl(path: Path) -> np.ndarray:
  """Triangles (n, 3, 3) of a binary or ASCII STL."""
  data = path.read_bytes()
  if len(data) >= 84:
    n = struct.unpack("<I", data[80:84])[0]
    if len(data) == 84 + 50 * n:
      raw = np.frombuffer(
        data[84:],
        np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
      )
      return raw["v"].astype(float)
  text = data.decode("ascii", errors="replace")
  v = re.findall(r"vertex\s+(\S+)\s+(\S+)\s+(\S+)", text)
  if not v or len(v) % 3:
    raise SystemExit(f"{path} is not a binary or ASCII STL")
  return np.array(v, float).reshape(-1, 3, 3)


def write_stl(tri: np.ndarray) -> bytes:
  n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
  norm = np.linalg.norm(n, axis=1, keepdims=True)
  n = np.divide(n, norm, out=np.zeros_like(n), where=norm > 0)
  out = bytearray(80) + struct.pack("<I", len(tri))
  for i in range(len(tri)):
    out += struct.pack("<12fH", *n[i], *tri[i].ravel(), 0)
  return bytes(out)


def mass_properties(tri: np.ndarray):
  """Volume, centre of mass and inertia (unit density, about the centre of mass,
  axes of the mesh frame) of a closed triangle mesh (Eberly, "Polyhedral mass
  properties"). A mesh wound inwards gives the same result."""
  v0, v1, v2 = tri[:, 0], tri[:, 1], tri[:, 2]

  def terms(a0, a1, a2):
    t0 = a0 + a1
    f1 = t0 + a2
    t1 = a0 * a0
    t2 = t1 + a1 * t0
    f2 = t2 + a2 * f1
    f3 = a0 * t1 + a1 * t2 + a2 * f2
    g = [f2 + a * (f1 + a) for a in (a0, a1, a2)]
    return f1, f2, f3, g

  (x0, y0, z0), (x1, y1, z1), (x2, y2, z2) = v0.T, v1.T, v2.T
  f1x, f2x, f3x, gx = terms(x0, x1, x2)
  f1y, f2y, f3y, gy = terms(y0, y1, y2)
  f1z, f2z, f3z, gz = terms(z0, z1, z2)
  d0 = (y1 - y0) * (z2 - z0) - (y2 - y0) * (z1 - z0)
  d1 = (z1 - z0) * (x2 - x0) - (z2 - z0) * (x1 - x0)
  d2 = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
  i = np.array(
    [
      np.sum(d0 * f1x),
      np.sum(d0 * f2x),
      np.sum(d1 * f2y),
      np.sum(d2 * f2z),
      np.sum(d0 * f3x),
      np.sum(d1 * f3y),
      np.sum(d2 * f3z),
      np.sum(d0 * (y0 * gx[0] + y1 * gx[1] + y2 * gx[2])),
      np.sum(d1 * (z0 * gy[0] + z1 * gy[1] + z2 * gy[2])),
      np.sum(d2 * (x0 * gz[0] + x1 * gz[1] + x2 * gz[2])),
    ]
  ) * np.array(
    [1 / 6, 1 / 24, 1 / 24, 1 / 24, 1 / 60, 1 / 60, 1 / 60] + [1 / 120] * 3
  )
  if i[0] < 0:
    i = -i
  vol = i[0]
  cm = i[1:4] / vol
  xx = i[5] + i[6] - vol * (cm[1] ** 2 + cm[2] ** 2)
  yy = i[4] + i[6] - vol * (cm[2] ** 2 + cm[0] ** 2)
  zz = i[4] + i[5] - vol * (cm[0] ** 2 + cm[1] ** 2)
  xy = -(i[7] - vol * cm[0] * cm[1])
  yz = -(i[8] - vol * cm[1] * cm[2])
  xz = -(i[9] - vol * cm[2] * cm[0])
  return vol, cm, np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])


def set_physics(scene_object, mass_kg: float, cm: np.ndarray, inertia):
  """Replaces the import's placeholder physics: it gives 1 kg m^2 of inertia and
  puts the centre of mass at the origin."""
  n = 0
  for entity in scene_object.entities:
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


# The package of the installed asset, as the rest of the cell's ids use.
ASSET_PACKAGE = "ai.intrinsic"

# Gazebo's own spawner service (xfa.simulation.SpawnerService), inside the
# simulator's pod.
SIMULATOR_POD = "rs-gazebo-simulator-0"
SPAWNER_PORT = 12395

# A, where the part is set down on the ground behind the robot, as in part_trial.
A_RADIUS, A_BEARING = 0.55, 130.0


def pose3(t: np.ndarray) -> data_types.Pose3:
  q = cell.quat(t[:3, :3])
  return data_types.Pose3(
    data_types.Rotation3(data_types.Quaternion([q[0], q[1], q[2], q[3]])),
    [float(v) for v in t[:3, 3]],
  )


def app_config(name: str, estimator: str) -> str:
  """configs/rebot/app_config.yaml with this part as the workpiece."""
  config = (cell.CONFIGS / "app_config.yaml").read_text()
  for key, value in (
    ("workpiece_id", name),
    ("scene_object_id", f"ai.intrinsic.{name}"),
    ("pose_estimator_id", estimator),
  ):
    config, n = re.subn(
      rf'^(\s*{key}:\s*)"[^"]*"', rf'\g<1>"{value}"', config, flags=re.M
    )
    if n != 1:
      raise SystemExit(f"{key} not found once in app_config.yaml")
  return config


def simulator_address(namespace: str = "app-resources") -> str:
  """The Gazebo pod's spawner, which the ingress does not expose: the host
  reaches the pod directly, as the gz tools do (research/REBOT_OMTS_APP.md)."""
  ip = subprocess.run(
    [
      "kubectl",
      "get",
      "pod",
      "-n",
      namespace,
      SIMULATOR_POD,
      "-o",
      "jsonpath={.status.podIP}",
    ],
    check=True,
    capture_output=True,
    text=True,
  ).stdout.strip()
  return f"{ip}:{SPAWNER_PORT}"


def spawn(scene_object, name: str, pose: data_types.Pose3) -> None:
  """Adds the object to the running Gazebo and its simulation world, with no
  world rebuild (what the create_object skill does after the belief world)."""
  request = spawner_pb2.SpawnObjectRequest(name=name)
  request.scene_object.CopyFrom(scene_object)
  request.parent.id = "root"
  request.parent_t_object.CopyFrom(proto_conversion.pose_to_proto(pose))
  try:
    with grpc.insecure_channel(simulator_address()) as channel:
      channel.unary_unary(
        "/xfa.simulation.SpawnerService/SpawnObject",
        request_serializer=spawner_pb2.SpawnObjectRequest.SerializeToString,
        response_deserializer=empty_pb2.Empty.FromString,
      )(request, timeout=60)
  except (grpc.RpcError, subprocess.CalledProcessError) as e:
    detail = (e.details() if isinstance(e, grpc.RpcError) else str(e)) or ""
    print(
      f"SPAWN FAILED ({detail.splitlines()[0][:200] if detail else e}). The "
      "belief world has the part; run apply_scene_updates --files "
      "--reset_sim to put it in the simulation."
    )
    return
  print(f"spawned {name} in the running simulation")


def install(solution, scene_object, name: str, source: str) -> str:
  """Installs the scene object as the asset ai.intrinsic.<name>: Intrinsic's
  standard second step (research/HANDOFF.md, step 4h). No Bazel, no deploy; a
  deploy uninstalls assets its solution does not declare.

  The stock registration tool and the create_object skill read the part from an
  installed asset. A repeat install replaces the asset while no instance uses
  it."""
  installed = installed_assets_pb2_grpc.InstalledAssetsStub(
    solution.grpc_channel
  )
  manifest = scene_object_manifest_pb2.ProcessedSceneObjectManifest(
    metadata=scene_object_manifest_pb2.SceneObjectMetadata(
      id=id_pb2.Id(package=ASSET_PACKAGE, name=name),
      display_name=name,
      vendor=vendor_pb2.Vendor(display_name="OMTS"),
      documentation=documentation_pb2.Documentation(
        description=f"Imported from {source} by research/tools:import_part"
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
  try:
    wait(solution.grpc_channel, installed.CreateInstalledAsset(request), 120)
  except grpc.RpcError as e:
    raise SystemExit(f"install failed: {e.code().name}: {e.details()}") from e
  return f"{ASSET_PACKAGE}.{name}"


def find_object(world, name: str):
  """The world object called name, or None."""
  try:
    return world.get_object(name)
  except grpc.RpcError as e:
    if e.code() == grpc.StatusCode.NOT_FOUND:
      return None
    raise


def wait(channel, op, timeout_s: float):
  """Polls the operation: the import service does not implement WaitOperation."""
  stub = operations_pb2_grpc.OperationsStub(channel)
  end = time.time() + timeout_s
  while not op.done and time.time() < end:
    time.sleep(0.5)
    op = stub.GetOperation(
      operations_pb2.GetOperationRequest(name=op.name), timeout=30
    )
  if not op.done:
    raise SystemExit("import timed out")
  if op.HasField("error"):
    raise SystemExit(f"import failed: {op.error.message}")
  return op


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--stl", type=Path, required=True)
  parser.add_argument("--name", required=True, help="the part's world object")
  parser.add_argument("--units", choices=("mm", "m"), default="mm")
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument(
    "--density",
    type=float,
    default=420.0,
    help="kg/m^3 of the print; the default is the in-repo printed part's "
    "(20 g in 48 cm^3). The import's own is 5700.",
  )
  parser.add_argument(
    "--mass_g", type=float, default=None, help="overrides --density"
  )
  parser.add_argument(
    "--park",
    nargs="*",
    default=[],
    help="objects to move off the bed first, to the ground behind the robot "
    "(belief world only: the simulation follows only after a reset)",
  )
  parser.add_argument(
    "--register",
    action="store_true",
    help="also register a pose estimator for the part (once per deploy)",
  )
  parser.add_argument(
    "--estimator_id",
    default=None,
    help="default ai.intrinsic.<name>_object_on_a_table; a new id is needed "
    "to change the threshold or prompt",
  )
  parser.add_argument("--confidence_threshold", type=float, default=0.25)
  parser.add_argument(
    "--out",
    type=Path,
    default=None,
    help="write app_config.yaml for this part here, and move A's frames to its "
    "height",
  )
  parser.add_argument(
    "--at",
    type=float,
    nargs=2,
    default=[0.0, 0.0],
    metavar=("X", "Y"),
    help="offset from the bed's centre (m), to place the part beside another",
  )
  parser.add_argument(
    "--no_spawn",
    action="store_true",
    help="only change the belief world; the simulation needs a reset",
  )
  parser.add_argument(
    "--install",
    action="store_true",
    help="also install the part as the asset ai.intrinsic.<name>, which the "
    "stock register_using_ioc_train_service and the create_object skill read",
  )
  parser.add_argument(
    "--no_replace",
    action="store_true",
    help="fail if the object exists, instead of replacing it",
  )
  parser.add_argument(
    "--no_create", action="store_true", help="import only, to see the result"
  )
  args = parser.parse_args()

  tri = read_stl(args.stl) * (0.001 if args.units == "mm" else 1.0)
  lo, hi = tri.reshape(-1, 3).min(0), tri.reshape(-1, 3).max(0)
  centre = (lo + hi) / 2
  tri = tri - centre
  size = hi - lo
  print(
    f"{args.stl.name}: {len(tri)} triangles, {size[0] * 1000:.1f} x "
    f"{size[1] * 1000:.1f} x {size[2] * 1000:.1f} mm (as {args.units}), "
    f"origin moved by {np.round(-centre * 1000, 1).tolist()} mm"
  )

  solution = deployments.connect(address=args.address)
  stub = import_grpc.SceneObjectImportStub(solution.grpc_channel)
  request = import_pb2.ImportSceneObjectRequest(
    file=import_pb2.SceneFileData(
      data=write_stl(tri), file_type=import_pb2.SceneFileData.STL
    ),
    config=import_pb2.ImportSceneObjectConfig(scene_object_name=args.name),
  )
  t0 = time.time()
  op = wait(
    solution.grpc_channel, stub.ImportSceneObject(request, timeout=60), 120
  )
  response = import_pb2.ImportSceneObjectResponse()
  op.response.Unpack(response)
  print(f"imported in {time.time() - t0:.1f} s")
  print("visual:", str(response.visual_stats).replace("\n", " "))
  print("collision:", str(response.collision_stats).replace("\n", " "))
  if not response.visual_stats.closed:
    print(
      "WARNING: the mesh is not closed, so its volume, centre of mass and "
      "inertia are not reliable: repair it first, or give --mass_g and check "
      "the result in Gazebo"
    )
  vol, cm, unit_inertia = mass_properties(tri)
  print(
    f"mesh volume {vol * 1e6:.2f} cm^3 (the service: "
    f"{response.visual_stats.volume * 1e6:.2f}), centroid "
    f"{np.round(cm * 1000, 1).tolist()} mm"
  )
  mass = args.mass_g / 1000 if args.mass_g else args.density * vol
  inertia = unit_inertia * (mass / vol)
  scene_object = response.scene_object
  placed = set_physics(scene_object, mass, cm, inertia)
  print(
    f"physics set on {placed} link(s): {mass * 1000:.1f} g, inertia diagonal "
    f"{np.round(np.diag(inertia), 9).tolist()} kg m^2 (the import's: 1)"
  )
  if args.install:
    t0 = time.time()
    asset_id = install(solution, scene_object, args.name, args.stl.name)
    print(f"installed {asset_id} in {time.time() - t0:.1f} s")
  if args.no_create:
    return

  bed = cell.bed_centre()
  pose = data_types.Pose3(
    data_types.Rotation3(),
    [bed[0] + args.at[0], bed[1] + args.at[1], bed[2] + size[2] / 2],
  )
  world = solution.world
  existing = find_object(world, args.name)
  if existing is not None and not args.no_replace:
    world.delete_object(existing)
    print(f"replaced the existing {args.name}")
  root = world.root
  for i, name in enumerate(args.park):
    obj = find_object(world, name) if name != args.name else None
    if obj is not None:
      spot = data_types.Pose3(
        data_types.Rotation3(), [-0.85, -0.75 + 0.25 * i, 0.015]
      )
      world.update_transform(node_a=root, node_b=obj, a_t_b=spot)
      print(f"parked {name} at {np.round(spot.translation, 3).tolist()}")
  world.create_object(
    object_name=args.name,
    geometry_spec=scene_object,
    parent_object_t_created_object=pose,
  )
  print(
    f"created {args.name} on the bed at {np.round(pose.translation, 4).tolist()}"
  )
  if not args.no_spawn:
    spawn(scene_object, args.name, pose)
  estimator = args.estimator_id or f"ai.intrinsic.{args.name}_object_on_a_table"
  if args.out:
    tilt = cell.app_setting("approach_tilt_degrees")
    for frame, t in a_frames.frames(
      tilt, A_RADIUS, A_BEARING, half_height=size[2] / 2
    ).items():
      world.update_transform(
        node_a=root, node_b=getattr(root, frame), a_t_b=pose3(t)
      )
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "app_config.yaml").write_text(app_config(args.name, estimator))
    print(f"A's frames at the part's height; app_config.yaml in {args.out}")
  if args.register:
    t0 = time.time()
    register_scene_object.register(
      solution,
      scene_object,
      part_name=args.name,
      pose_estimator_id=estimator,
      confidence_threshold=args.confidence_threshold,
    )
    print(f"registered {estimator} in {time.time() - t0:.1f} s")


if __name__ == "__main__":
  main()
