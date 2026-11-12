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
from intrinsic.geometry.processing import pipeline_config_pb2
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


def cluster_vertices(tri: np.ndarray, cell: float) -> np.ndarray:
  """Merges the vertices that fall in the same cubic cell of side `cell`, at
  their mean, and drops the triangles that collapse. The cheapest decimation
  there is, with no dependency; it keeps the mesh closed but not its fine
  detail."""
  points = tri.reshape(-1, 3)
  keys = np.floor((points - points.min(0)) / cell).astype(np.int64)
  _, inverse = np.unique(keys, axis=0, return_inverse=True)
  inverse = inverse.reshape(-1)
  count = inverse.max() + 1
  sums = np.zeros((count, 3))
  for axis in range(3):
    sums[:, axis] = np.bincount(inverse, points[:, axis], count)
  merged = sums / np.bincount(inverse, minlength=count)[:, None]
  faces = inverse.reshape(-1, 3)
  keep = (
    (faces[:, 0] != faces[:, 1])
    & (faces[:, 1] != faces[:, 2])
    & (faces[:, 0] != faces[:, 2])
  )
  return merged[faces[keep]]


def volume_and_centroid(tri: np.ndarray):
  """Volume and centroid of a closed mesh, from signed tetrahedra to the
  origin."""
  v0, v1, v2 = tri[:, 0], tri[:, 1], tri[:, 2]
  vol = np.einsum("ij,ij->i", v0, np.cross(v1, v2)) / 6
  centroid = (vol[:, None] * (v0 + v1 + v2) / 4).sum(0) / vol.sum()
  return abs(vol.sum()), centroid


def decimate(tri: np.ndarray, target: int) -> np.ndarray:
  """Vertex clustering with the largest cell that keeps at least `target`
  triangles (bisection on the cell size)."""
  extent = (tri.reshape(-1, 3).max(0) - tri.reshape(-1, 3).min(0)).max()
  lo, hi = extent * 1e-5, extent / 2
  best = tri
  for _ in range(14):
    mid = (lo + hi) / 2
    out = cluster_vertices(tri, mid)
    if len(out) >= target:
      best, lo = out, mid
    else:
      hi = mid
  return best


# Typical PLA print, as defaults. The simulation needs no more accuracy, so the
# part is treated as a uniform sphere of its own volume.
PLA_DENSITY = 1240.0  # kg/m^3, solid PLA
# The effective solid fraction of a typical print (shells and sparse infill): the
# in-repo printed part is 20 g in 48 cm^3, 34 % of solid PLA.
PRINT_FILL = 0.34


def sphere_inertia(volume: float, mass: float) -> np.ndarray:
  """Inertia of a solid sphere with the part's volume and mass: 0.4 m r^2 on
  every axis. Several times too small for a long part, which the simulation
  does not mind."""
  radius = (3 * volume / (4 * np.pi)) ** (1 / 3)
  return 0.4 * mass * radius**2 * np.eye(3)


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


# The geometry types of an imported scene object, as the import names them.
GEOMETRY_TYPES = ("Intrinsic_Visual", "Intrinsic_Collision")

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


# Where --park puts parts: a row along y at this x, out of the robot's reach,
# spaced so that neighbours do not touch. A part's origin is its bounding box
# centre, so its resting height is half its height: 0.048 for the tallest part
# tried (92 mm), which PARK_Z must not sink; shorter parts drop 2 to 3 cm.
PARK_X = -0.85
PARK_Z = 0.05
PARK_FIRST_Y = -0.6
PARK_SPACING = 0.2


def free_park_y(world, root, moving) -> float:
  """The first y along the parking row with no other object within
  PARK_SPACING (in the plane), so that parts parked by different runs never
  share a slot."""
  taken = []
  for name in world.list_object_names():
    other = world.get_object(name)
    if other.name == moving.name:
      continue
    t = world.get_transform(node_a=root, node_b=other).translation
    if abs(t[0] - PARK_X) < PARK_SPACING:
      taken.append(t[1])
  y = PARK_FIRST_Y
  while any(abs(y - t) < PARK_SPACING - 1e-6 for t in taken):
    y += PARK_SPACING
  return y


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
    default=PLA_DENSITY,
    help="kg/m^3 of the solid material (PLA by default; the import's own is "
    "5700, as if it were a metal)",
  )
  parser.add_argument(
    "--fill",
    type=float,
    default=PRINT_FILL,
    help="effective solid fraction of the print: shells and sparse infill "
    "(the in-repo printed part is 34 %% of solid PLA)",
  )
  parser.add_argument(
    "--mass_g", type=float, default=None, help="overrides --density and --fill"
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
    "--yaw",
    type=float,
    default=0.0,
    help="turn the part about z by this many degrees when placing it (a long "
    "part is gripped across its short side when its long axis lies along x)",
  )
  parser.add_argument(
    "--simplify",
    type=float,
    default=None,
    metavar="MM",
    help="simplify the mesh with the import service's mesh simplification, "
    "within this Hausdorff distance (mm): for meshes too big for FoundationPose",
  )
  parser.add_argument(
    "--decimate",
    type=int,
    default=None,
    metavar="N",
    help="reduce the mesh to about N triangles locally (vertex clustering) "
    "before the import: the import's own simplification did not reduce an "
    "STL in the trials, and FoundationPose runs out of memory on large meshes",
  )
  parser.add_argument(
    "--resolution",
    choices=("coarse", "fine"),
    default=None,
    help="the import's geometry resolution. Documented for non-mesh geometry "
    "(tessellating CAD), so it should not change an STL",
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
  original = None
  if args.decimate and len(tri) > args.decimate:
    original = tri
    before = len(tri)
    tri = decimate(tri, args.decimate)
    print(f"decimated {before} -> {len(tri)} triangles")
  lo, hi = tri.reshape(-1, 3).min(0), tri.reshape(-1, 3).max(0)
  centre = (lo + hi) / 2
  tri = tri - centre
  if original is not None:
    original = original - centre
  size = hi - lo
  print(
    f"{args.stl.name}: {len(tri)} triangles, {size[0] * 1000:.1f} x "
    f"{size[1] * 1000:.1f} x {size[2] * 1000:.1f} mm (as {args.units}), "
    f"origin moved by {np.round(-centre * 1000, 1).tolist()} mm"
  )

  solution = deployments.connect(address=args.address)
  stub = import_grpc.SceneObjectImportStub(solution.grpc_channel)
  import_config = import_pb2.ImportSceneObjectConfig(
    scene_object_name=args.name
  )
  if args.simplify:
    step = pipeline_config_pb2.PipelineStep(
      mesh_simplification=pipeline_config_pb2.MeshSimplificationProcessorConfig(
        max_hausdorff_distance=args.simplify / 1000
      )
    )
    for geometry_type in GEOMETRY_TYPES:
      operation = import_config.geometry_operations.operations[geometry_type]
      operation.steps.append(step)
  if args.resolution:
    import_config.geometry_import_resolution.resolution = getattr(
      import_pb2.GeometryImportResolution, args.resolution.upper()
    )
  request = import_pb2.ImportSceneObjectRequest(
    file=import_pb2.SceneFileData(
      data=write_stl(tri), file_type=import_pb2.SceneFileData.STL
    ),
    config=import_config,
  )
  t0 = time.time()
  op = wait(
    solution.grpc_channel, stub.ImportSceneObject(request, timeout=60), 900
  )
  response = import_pb2.ImportSceneObjectResponse()
  op.response.Unpack(response)
  print(f"imported in {time.time() - t0:.1f} s")
  print(
    f"triangles: visual {response.visual_stats.num_triangles}, collision "
    f"{response.collision_stats.num_triangles}"
  )
  print("visual:", str(response.visual_stats).replace("\n", " "))
  print("collision:", str(response.collision_stats).replace("\n", " "))
  if not response.visual_stats.closed:
    print(
      "WARNING: the mesh is not closed, so its volume, centre of mass and "
      "inertia are not reliable: repair it first, or give --mass_g and check "
      "the result in Gazebo"
    )
  # The import service's own volume and centroid, so nothing is integrated here.
  stats = response.visual_stats
  volume = stats.volume
  cm = np.array(
    [
      stats.volumetric_centroid.x,
      stats.volumetric_centroid.y,
      stats.volumetric_centroid.z,
    ]
  )
  if original is not None:
    # Clustering leaves the mesh open, so the service's volume is void: take
    # it from the mesh before decimation.
    volume, cm = volume_and_centroid(original)
  if args.mass_g:
    mass = args.mass_g / 1000
  else:
    mass = args.density * args.fill * volume
  inertia = sphere_inertia(volume, mass)
  scene_object = response.scene_object
  placed = set_physics(scene_object, mass, cm, inertia)
  print(
    f"physics set on {placed} link(s): {volume * 1e6:.2f} cm^3 at "
    f"{mass * 1000:.1f} g, centroid {np.round(cm * 1000, 1).tolist()} mm, "
    f"sphere inertia {inertia[0, 0]:.3e} kg m^2 (the import's: 1)"
  )
  if args.install:
    t0 = time.time()
    asset_id = install(solution, scene_object, args.name, args.stl.name)
    print(f"installed {asset_id} in {time.time() - t0:.1f} s")
  if args.no_create:
    return

  bed = cell.bed_centre()
  pose = data_types.Pose3(
    data_types.Rotation3.from_euler_angles(
      rpy_radians=[0.0, 0.0, float(np.radians(args.yaw))]
    ),
    [bed[0] + args.at[0], bed[1] + args.at[1], bed[2] + size[2] / 2],
  )
  world = solution.world
  existing = find_object(world, args.name)
  if existing is not None and not args.no_replace:
    world.delete_object(existing)
    print(f"replaced the existing {args.name}")
  root = world.root
  for name in args.park:
    obj = find_object(world, name) if name != args.name else None
    if obj is not None:
      spot = data_types.Pose3(
        data_types.Rotation3(), [PARK_X, free_park_y(world, root, obj), PARK_Z]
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
