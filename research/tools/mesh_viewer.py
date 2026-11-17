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

"""Shows the import service's meshes of a printed part in a standalone Gazebo.

Step 5g (research/HANDOFF.md). A G-code mesh is an open union of boxes; the
import service's geometry steps turn it into something usable (alpha wrap: one
closed mesh; convex hull: one convex one). This imports a part with and without
them, reads each mesh back from the geometry service as a GLB, writes a Gazebo
world that lays them side by side, and opens it in its own `gz sim`, in a
separate partition, so the cluster's simulation is untouched.

  left to right: [reference] | [raw] | alpha wrap | convex hull | the hull around
  the wrap (the reference, the designer's STL, with --reference; the raw mesh
  unless --no_raw)

  bazel run //research/tools:mesh_viewer -- --job 8 --out /tmp/viewer --launch

Nothing is installed or created in the cluster: each import only returns a scene
object whose geometry is stored in the content-addressed storage.
"""

import argparse
import math
import os
import subprocess
import tempfile
import time
from pathlib import Path

from intrinsic.geometry.proto import (
  geometry_service_pb2,
  geometry_service_pb2_grpc,
)
from intrinsic.solutions import deployments

from research.tools import part_asset

PARTITION = "mesh_viewer"
SPACING = 0.09  # m between the meshes: a printed part is a few cm


def geometry_glb(solution, scene_object, geometry_type: str) -> bytes:
  """The GLB of an imported scene object's geometry of this type (visual or
  collision), from the geometry service."""
  stub = geometry_service_pb2_grpc.GeometryServiceStub(solution.grpc_channel)
  for entity in scene_object.entities:
    if not (
      entity.HasField("link") and entity.link.HasField("geometry_component")
    ):
      continue
    named = entity.link.geometry_component.named_geometries
    if geometry_type not in named:
      continue
    for transformed in named[geometry_type].named_geometries.values():
      refs = transformed.geometry.geo_ref
      response = stub.GetRenderable(
        geometry_service_pb2.GetRenderableRequest(geometry_storage_refs=refs),
        timeout=60,
      )
      return response.renderable.glb_bytes
  raise RuntimeError(f"the scene object has no {geometry_type} geometry")


def _model(
  name: str, glb: Path, x: float, z: float, color, alpha: float
) -> str:
  r, g, b = color
  return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.4f} 0 {z:.4f} 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><mesh><uri>file://{glb}</uri></mesh></geometry>
          <material>
            <ambient>{r} {g} {b} {alpha}</ambient>
            <diffuse>{r} {g} {b} {alpha}</diffuse>
            <specular>0.3 0.3 0.3 1</specular>
          </material>
          <transparency>{1 - alpha:.2f}</transparency>
        </visual>
      </link>
    </model>
"""


def world_sdf(files: dict[str, Path], height: float) -> str:
  """A world with the meshes in a row, left to right as in the module doc.
  `files` holds `alpha_wrap` and `convex_hull`, and `raw` and `reference` when
  they are to be shown."""
  z = height / 2 + 0.002  # the mesh is centred on its bounding box
  grey, blue = (0.65, 0.65, 0.65), (0.3, 0.45, 0.85)
  green, orange = (0.25, 0.7, 0.3), (0.95, 0.5, 0.1)
  singles = [
    (name, files[name], color)
    for name, color in (
      ("reference", blue),
      ("raw", grey),
      ("alpha_wrap", green),
      ("convex_hull", orange),
    )
    if name in files
  ]
  slots = len(singles) + 1  # the last slot holds the hull around the wrap
  x = lambda index: (index - (slots - 1) / 2) * SPACING  # noqa: E731
  models = [
    _model(name, path, x(index), z, color, 1.0)
    for index, (name, path, color) in enumerate(singles)
  ]
  models += [
    _model(
      "wrap_in_hull_wrap", files["alpha_wrap"], x(slots - 1), z, green, 1.0
    ),
    _model(
      "wrap_in_hull_hull", files["convex_hull"], x(slots - 1), z, orange, 0.35
    ),
  ]
  return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="mesh_viewer">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 5 0 0 0</pose>
      <diffuse>1 1 1 1</diffuse>
      <direction>-0.4 0.3 -0.9</direction>
    </light>
    <model name="ground">
      <static>true</static>
      <link name="link">
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>2 2</size></plane></geometry>
          <material><ambient>0.85 0.85 0.85 1</ambient><diffuse>0.85 0.85 0.85 1</diffuse></material>
        </visual>
      </link>
    </model>
{"".join(models)}  </world>
</sdf>
"""


def camera_request() -> str:
  """A `gz service` request that puts the GUI camera in front of the row,
  looking along +y and a little down."""
  pitch, yaw = 0.5, math.pi / 2
  cy, sy, cp, sp = (
    math.cos(yaw / 2),
    math.sin(yaw / 2),
    math.cos(pitch / 2),
    math.sin(pitch / 2),
  )
  # Rotation: yaw about z, then pitch about y (positive pitch looks down).
  qw, qx, qy, qz = cy * cp, -sy * sp, cy * sp, sy * cp
  return (
    "pose: {position: {x: 0.0, y: -0.42, z: 0.22}, "
    f"orientation: {{x: {qx:.5f}, y: {qy:.5f}, z: {qz:.5f}, w: {qw:.5f}}}}}"
  )


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  source = parser.add_mutually_exclusive_group(required=True)
  source.add_argument("--mesh", type=Path, help="STL or GLB")
  source.add_argument(
    "--job", type=int, help="the printer service's STL of a job"
  )
  parser.add_argument(
    "--reference",
    type=Path,
    default=None,
    help="the designer's STL of the same part, shown for comparison "
    "(millimetres, in the same orientation)",
  )
  parser.add_argument(
    "--no_raw",
    action="store_true",
    help="leave out the raw mesh (a G-code mesh of millions of triangles is "
    "a GLB of hundreds of MB, too heavy for the GUI)",
  )
  parser.add_argument("--units", choices=("mm", "m"), default="mm")
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument(
    "--wrap_alpha",
    type=float,
    default=1.0,
    metavar="MM",
    help="alpha wrap's alpha",
  )
  parser.add_argument(
    "--out", type=Path, default=None, help="where to write the files"
  )
  parser.add_argument("--launch", action="store_true", help="open it in gz sim")
  parser.add_argument(
    "--check",
    action="store_true",
    help="load the world headless for a few steps, to check it",
  )
  args = parser.parse_args()

  if args.job is not None:
    mesh = part_asset.fetch_job_stl(args.address, args.job)
    args.units = "mm"
  else:
    mesh = args.mesh
    if not mesh.is_absolute() and "BUILD_WORKSPACE_DIRECTORY" in os.environ:
      mesh = Path(os.environ["BUILD_WORKSPACE_DIRECTORY"]) / mesh
  file_type = part_asset.MESH_TYPES.get(mesh.suffix.lower())
  if file_type is None:
    raise SystemExit(f"{mesh}: not an STL or GLB")
  data, size_m = part_asset.mesh_for_import(mesh, args.units)
  if size_m is None:
    raise SystemExit("a GLB has no size to place it by; give an STL")

  out = (args.out or Path(tempfile.mkdtemp(prefix="mesh_viewer_"))).resolve()
  out.mkdir(parents=True, exist_ok=True)
  solution = deployments.connect(address=args.address)

  def render(
    label: str,
    geometry_type: str,
    steps: dict[str, list[str]],
    mesh_data: bytes | None = None,
  ) -> Path:
    t0 = time.monotonic()
    imported = part_asset.import_mesh(
      solution, mesh_data or data, file_type, "viewer_probe", steps
    )
    glb = geometry_glb(solution, imported.scene_object, geometry_type)
    path = out / f"{label}.glb"
    path.write_bytes(glb)
    triangles = (
      imported.triangles
      if geometry_type == part_asset.VISUAL
      else imported.collision_triangles
    )
    closed = (
      imported.closed
      if geometry_type == part_asset.VISUAL
      else imported.collision_closed
    )
    print(
      f"{label}: {triangles} triangles, closed: {closed}, {len(glb) / 1e6:.2f} MB "
      f"({time.monotonic() - t0:.1f} s) -> {path}"
    )
    return path

  files = {}
  if args.reference is not None:
    reference_data, _ = part_asset.mesh_for_import(args.reference, "mm")
    files["reference"] = render(
      "reference", part_asset.VISUAL, {}, reference_data
    )
  if not args.no_raw:
    files["raw"] = render("raw", part_asset.VISUAL, {})
  files |= {
    "alpha_wrap": render(
      "alpha_wrap",
      part_asset.VISUAL,
      {part_asset.VISUAL: [f"alpha_wrap:{args.wrap_alpha}"]},
    ),
    "convex_hull": render(
      "convex_hull",
      part_asset.COLLISION,
      {part_asset.COLLISION: ["convex_hull"]},
    ),
  }
  world = out / "world.sdf"
  world.write_text(world_sdf(files, size_m[2]))
  (out / "legend.txt").write_text(
    "left to right: "
    + " | ".join(
      {
        "reference": "reference STL (blue)",
        "raw": "raw (grey)",
        "alpha_wrap": "alpha wrap (green)",
        "convex_hull": "convex hull (orange)",
      }[name]
      for name in files
    )
    + " | the hull, transparent, around the wrap\n"
  )
  print(f"world: {world}\n{(out / 'legend.txt').read_text().strip()}")

  env = dict(os.environ, GZ_PARTITION=PARTITION)
  if args.check:
    result = subprocess.run(
      ["gz", "sim", "-s", "-r", "--iterations", "20", str(world)],
      env=env,
      capture_output=True,
      text=True,
      timeout=120,
      check=False,
    )
    errors = [
      line
      for line in (result.stdout + result.stderr).splitlines()
      if "rror" in line
    ]
    print(
      f"headless check: exit {result.returncode}, {len(errors)} error line(s)"
    )
    for line in errors[:5]:
      print("  ", line[:200])
  if args.launch:
    subprocess.Popen(
      ["gz", "sim", "-r", str(world)], env=env, start_new_session=True
    )
    time.sleep(8)
    subprocess.run(
      [
        "gz",
        "service",
        "-s",
        "/gui/move_to/pose",
        "--reqtype",
        "gz.msgs.GUICamera",
        "--reptype",
        "gz.msgs.Boolean",
        "--timeout",
        "3000",
        "--req",
        camera_request(),
      ],
      env=env,
      check=False,
      capture_output=True,
    )
    print("opened gz sim in partition", PARTITION)


if __name__ == "__main__":
  main()
