# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Generates a perception box scene object (research/REALSENSE_PERCEPTION_PLAN.md).

Writes the mesh (OBJ and MTL), the SDF and the manifest for a box of the given
size in millimetres, next to this script, and prints the BUILD targets to add
(the root BUILD instance is a few lines, shown too).

  python3 models/perception_box/generate_box.py 25 25 25
"""

import argparse
from pathlib import Path

_LICENSE = """Copyright 2026 Intrinsic Innovation LLC

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License."""

_FACES = """f 1 2 4
f 1 4 3
f 5 7 8
f 5 8 6
f 1 5 6
f 1 6 2
f 3 4 8
f 3 8 7
f 1 3 7
f 1 7 5
f 2 6 8
f 2 8 4
"""

# A light, cardboard-like stand-in (kg per cubic metre of the box's volume).
_DENSITY = 300.0


def generate(x_mm: int, y_mm: int, z_mm: int, out: Path) -> str:
  name = f"perception_box_{x_mm}x{y_mm}x{z_mm}"
  x, y, z = x_mm / 1000, y_mm / 1000, z_mm / 1000
  mass = _DENSITY * x * y * z
  ixx, iyy, izz = (
    mass / 12 * (y * y + z * z),
    mass / 12 * (x * x + z * z),
    mass / 12 * (x * x + y * y),
  )
  vertices = "".join(
    f"v {sx * x / 2:.4f} {sy * y / 2:.4f} {sz * z / 2:.4f}\n"
    for sx in (-1, 1)
    for sy in (-1, 1)
    for sz in (-1, 1)
  )
  (out / f"{name}.obj").write_text(
    f"# {x_mm} x {y_mm} x {z_mm} mm box, centred on its origin\n"
    f"mtllib {name}.mtl\nusemtl matte\n{vertices}{_FACES}"
  )
  (out / f"{name}.mtl").write_text(
    "newmtl matte\nKd 0.55 0.55 0.55\nKa 0.55 0.55 0.55\nKs 0.0 0.0 0.0\n"
  )
  (out / f"{name}.sdf").write_text(
    f"""<?xml version="1.0" ?>
<!--
{_LICENSE}
-->
<sdf version="1.9">
  <model name="{name}">
    <link name="base_link">
      <inertial>
        <mass>{mass:.4g}</mass>
        <inertia>
          <ixx>{ixx:.4g}</ixx>
          <iyy>{iyy:.4g}</iyy>
          <izz>{izz:.4g}</izz>
        </inertia>
      </inertial>
      <visual name="visual">
        <geometry>
          <mesh>
            <uri>{name}.obj</uri>
          </mesh>
        </geometry>
      </visual>
      <collision name="collision">
        <geometry>
          <box>
            <size>{x:g} {y:g} {z:g}</size>
          </box>
        </geometry>
      </collision>
    </link>
  </model>
</sdf>
"""
  )
  (out / f"{name}_manifest.textproto").write_text(
    f"""# proto-file: intrinsic/assets/scene_objects/proto/scene_object_manifest.proto
# proto-message: intrinsic_proto.scene_objects.SceneObjectManifest

metadata {{
  id {{
    name: "{name}"
    package: "ai.omts"
  }}
  vendor {{
    display_name: "OMTS"
  }}
  display_name: "Perception box {x_mm} x {y_mm} x {z_mm} mm"
  documentation {{
    description: "A {x_mm} x {y_mm} x {z_mm} mm box for the RealSense pose estimation check (research/REALSENSE_PERCEPTION_PLAN.md)."
  }}
}}
"""
  )
  return name


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("x_mm", type=int)
  parser.add_argument("y_mm", type=int)
  parser.add_argument("z_mm", type=int)
  args = parser.parse_args()
  name = generate(args.x_mm, args.y_mm, args.z_mm, Path(__file__).parent)
  print(
    f"""Add to models/perception_box/BUILD:

sdf_scene_object(
    name = "{name}_sdf",
    src = "{name}.sdf",
    sdf_assets = [
        "{name}.mtl",
        "{name}.obj",
    ],
)

intrinsic_scene_object(
    name = "{name}",
    manifest = "{name}_manifest.textproto",
    scene_object = ":{name}_sdf",
)

and to the root BUILD: the asset "//models/perception_box:{name}" and
intrinsic_asset_instance(asset = "ai.omts.{name}", instance_name = "{name}")
in perception_check_solution."""
  )


if __name__ == "__main__":
  main()
