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

"""Prepares a printed part for perception: installs it, registers its estimator.

Step 5g (research/HANDOFF.md): what runs while the printer prints. The mesh
becomes the installed scene-object asset ai.intrinsic.<name>, then the deployed
train service registers a pose estimator for that asset. Nothing is put in the
world: placing the part is a separate step, from the same asset.

An STL is converted to metres (--units) and its origin moved to its bounding
box's centre (the pose estimator's registration ignores a visual pose). A GLB
is sent as is: it must already be in metres, with the part's origin.

  bazel run //research/tools:prepare_part -- \
    --mesh models/rebot_printed_part/printed_part_visual.glb \
    --name spike_printed_part

With --job, the mesh is the STL the PrusaLink service built from that print
job's G-code (stage 2 of step 5g: the part comes from the job, not from a
library): fetched from the service through the cluster's ingress, in millimetres
and in the printer's bed coordinates, so it is moved to its own centre.
"""

import argparse
import os
import time
from pathlib import Path

import numpy as np
from intrinsic.solutions import deployments

from research.tools import part_asset


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  source = parser.add_mutually_exclusive_group(required=True)
  source.add_argument("--mesh", type=Path, help="STL or GLB")
  source.add_argument(
    "--job",
    type=int,
    help="the PrusaLink service's STL of this print job (millimetres)",
  )
  parser.add_argument(
    "--visual",
    default="",
    metavar="STEPS",
    help="geometry steps for the visual mesh (what the pose estimator sees), "
    "comma separated, lengths in mm: simplify:<mm>, alpha_wrap:<mm>, "
    "convex_hull, coacd:<threshold>:<hulls>, remesh:<factor>:<iters>",
  )
  parser.add_argument(
    "--collision",
    default="",
    metavar="STEPS",
    help="geometry steps for the collision mesh (planner, simulator); same "
    "steps. By default it is the visual mesh.",
  )
  parser.add_argument(
    "--dry_run",
    action="store_true",
    help="import and print the result's statistics, but install nothing",
  )
  parser.add_argument(
    "--decimate",
    type=int,
    default=None,
    metavar="N",
    help="reduce the mesh to about N triangles locally first (quadric edge "
    "collapse; needs fast-simplification on PYTHONPATH)",
  )
  parser.add_argument(
    "--name", required=True, help="the asset is ai.intrinsic.<name>"
  )
  parser.add_argument(
    "--units", choices=("mm", "m"), default="mm", help="an STL's units"
  )
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument(
    "--estimator_id",
    default=None,
    help="default ai.intrinsic.<name>_object_on_a_table",
  )
  parser.add_argument("--confidence_threshold", type=float, default=0.25)
  parser.add_argument("--no_register", action="store_true", help="install only")
  parser.add_argument(
    "--via_skill",
    action="store_true",
    help="register with the ai.omts.register_pose_estimator skill, run by the "
    "executive, instead of calling the train service from here",
  )
  args = parser.parse_args()

  if args.job is not None:
    mesh = part_asset.fetch_job_stl(args.address, args.job)
    args.units = "mm"  # G-code is in millimetres
  else:
    mesh = args.mesh
    if not mesh.is_absolute() and "BUILD_WORKSPACE_DIRECTORY" in os.environ:
      mesh = Path(os.environ["BUILD_WORKSPACE_DIRECTORY"]) / mesh
  file_type = part_asset.MESH_TYPES.get(mesh.suffix.lower())
  if file_type is None:
    raise SystemExit(f"{mesh}: not an STL or GLB")
  data, size_m = part_asset.mesh_for_import(mesh, args.units, args.decimate)

  solution = deployments.connect(address=args.address)
  t0 = time.monotonic()
  pipelines = {
    geometry_type: [x for x in steps.split(",") if x]
    for geometry_type, steps in (
      (part_asset.VISUAL, args.visual),
      (part_asset.COLLISION, args.collision),
    )
    if steps
  }
  imported = part_asset.import_mesh(
    solution, data, file_type, args.name, pipelines
  )
  mass = part_asset.print_mass(imported, size_m)
  links = part_asset.set_print_physics(imported, mass)
  print(
    f"imported in {time.monotonic() - t0:.1f} s: visual {imported.triangles} "
    f"triangles (closed: {imported.closed}), collision "
    f"{imported.collision_triangles} (closed: {imported.collision_closed}), "
    f"{imported.volume_m3 * 1e6:.2f} cm^3, {mass * 1000:.1f} g "
    f"on {links} link(s), centroid "
    f"{np.round(imported.centroid_m * 1000, 1).tolist()} mm"
  )
  if not imported.closed:
    print(
      "WARNING: the mesh is not closed, so its volume is unreliable: the mass "
      f"is {part_asset.BOX_FILL:.0%} of the bounding box's, as a print"
    )

  if args.dry_run:
    return
  t0 = time.monotonic()
  asset_id = part_asset.install(
    solution, imported.scene_object, args.name, mesh.name
  )
  print(f"installed {asset_id} in {time.monotonic() - t0:.1f} s")
  if args.no_register:
    return

  estimator = (
    args.estimator_id or f"{part_asset.PACKAGE}.{args.name}_object_on_a_table"
  )
  t0 = time.monotonic()
  if args.via_skill:
    part_asset.register_with_skill(
      solution, asset_id, estimator, args.confidence_threshold
    )
  else:
    part_asset.register(
      solution, asset_id, estimator, args.confidence_threshold
    )
  print(f"registered {estimator} in {time.monotonic() - t0:.1f} s")


if __name__ == "__main__":
  main()
