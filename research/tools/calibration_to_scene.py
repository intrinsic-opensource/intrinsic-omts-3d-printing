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

"""Turns a calibrate_scene JSON (and an estimate_box JSON) into scene numbers.

Prints the quantities a scene update copies from the real camera set-up, which
were typed by hand into configs/rebot/cube40.updates.pbtxt:

  * the camera: height above the table, pitch below horizontal, roll, and
    heading (yaw to the wall, the camera's heading about the table normal
    relative to the table frame's x axis);
  * with an estimate_box JSON: the object's offset from the point under the
    camera, in the table frame (x towards the wall, y to the left, z up), its
    heading about the table normal (modulo 360/symmetry) and its tilt;

and a pbtxt `update_transform` for the object, placed at the offset from a
camera point in the scene (--camera_root_xy, the camera's x y in root).

The table frame and the JSON keys are documented in calibrate_scene.py and
estimate_box.py. The estimate is read in the camera's optical frame; it should
come from the same capture position as the calibration.

  bazel run //research/tools:calibration_to_scene -- calibration.json \\
    --estimate estimate.json --camera_root_xy 0.1953 0.0288 \\
    --object test_cuboid_40x40x40
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from research.tools import box_pose, tool_io


def scene_numbers(
  calibration: dict,
  estimate: dict | None = None,
  symmetry: int | None = None,
) -> dict:
  """The camera's numbers, and the object's if there is an estimate.

  The object's position is in the table frame, relative to the point on the
  table under the camera. `symmetry` defaults to the estimate's."""
  numbers = {
    "camera": {
      "height_m": calibration["height_m"],
      "pitch_below_horizontal_deg": calibration["pitch_below_horizontal_deg"],
      "roll_deg": calibration["roll_deg"],
      "heading_deg": calibration["yaw_to_wall_deg"],
    }
  }
  if estimate is None:
    return numbers
  symmetry = symmetry or int(estimate.get("symmetry", 1))
  table_r, table_t = box_pose.table_from_optical(calibration)
  q = estimate["quaternion_xyzw"]
  cam_r_obj = box_pose.quaternion_matrix(*q)
  position = table_r @ np.asarray(estimate["translation"], float) + table_t
  table_r_obj = table_r @ cam_r_obj
  numbers["object"] = {
    "offset_x_m": float(position[0]),
    "offset_y_m": float(position[1]),
    "centre_height_m": float(position[2]),
    "heading_deg": box_pose.heading_deg(table_r_obj, symmetry),
    "heading_period_deg": 360.0 / symmetry,
    "tilt_deg": box_pose.tilt_deg(table_r_obj),
  }
  if "size" in estimate:
    numbers["object"]["half_height_m"] = float(estimate["size"][2]) / 2.0
  return numbers


def pbtxt_snippet(
  numbers: dict,
  object_name: str,
  camera_root_xy: tuple[float, float] = (0.0, 0.0),
  parent: str = "root",
) -> str:
  """The numbers as comments and, with an object, its update_transform: the
  object at the camera point plus the table-frame offset, on the table (z the
  half height if known, else the estimated centre height), turned by the
  heading about z."""
  cam = numbers["camera"]
  lines = [
    "# Camera, from calibrate_scene: "
    f"height {cam['height_m']:.4f} m, pitch {cam['pitch_below_horizontal_deg']:.2f}"
    f" deg down, roll {cam['roll_deg']:+.2f} deg, heading "
    f"{cam['heading_deg']:+.2f} deg",
  ]
  obj = numbers.get("object")
  if obj is None:
    return "\n".join(lines) + "\n"
  x = camera_root_xy[0] + obj["offset_x_m"]
  y = camera_root_xy[1] + obj["offset_y_m"]
  z = obj.get("half_height_m", obj["centre_height_m"])
  qx, qy, qz, qw = box_pose.yaw_quaternion(obj["heading_deg"])
  lines += [
    f"# {object_name}: table offset ({obj['offset_x_m']:+.4f}, "
    f"{obj['offset_y_m']:+.4f}) m from the point under the camera, heading "
    f"{obj['heading_deg']:.1f} deg (mod {obj['heading_period_deg']:g}), tilt "
    f"{obj['tilt_deg']:.1f} deg, centre {obj['centre_height_m'] * 1000:.1f} mm "
    "above the table",
    "updates {",
    "  update_transform {",
    f'    node_a {{ by_name {{ object {{ object_name: "{parent}" }} }} }}',
    f'    node_b {{ by_name {{ object {{ object_name: "{object_name}" }} }} }}',
    "    node_to_update {",
    f'      by_name {{ object {{ object_name: "{object_name}" }} }}',
    "    }",
    "    a_t_b {",
    f"      position {{ x: {x:.4f} y: {y:.4f} z: {z:.4f} }}",
    f"      orientation {{ x: {qx:.6f} y: {qy:.6f} z: {qz:.6f} w: {qw:.6f} }}",
    "    }",
    "  }",
    "}",
  ]
  return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("calibration", type=Path, help="calibrate_scene's JSON")
  parser.add_argument(
    "--estimate", type=Path, help="estimate_box's JSON (--json)"
  )
  parser.add_argument(
    "--object",
    default="test_cuboid_40x40x40",
    help="the scene object the update moves",
  )
  parser.add_argument(
    "--camera_root_xy",
    type=float,
    nargs=2,
    default=(0.0, 0.0),
    metavar=("X", "Y"),
    help="the camera's x y in root (default 0 0)",
  )
  parser.add_argument(
    "--symmetry",
    type=int,
    default=None,
    help="override the estimate's rotational symmetry about z",
  )
  args = parser.parse_args(argv)
  try:
    calibration = json.loads(tool_io.resolve_path(args.calibration).read_text())
    estimate = (
      json.loads(tool_io.resolve_path(args.estimate).read_text())
      if args.estimate
      else None
    )
    numbers = scene_numbers(calibration, estimate, args.symmetry)
  except (OSError, KeyError, ValueError) as error:
    print(f"error: {error!r}", file=sys.stderr)
    return 2
  print(pbtxt_snippet(numbers, args.object, tuple(args.camera_root_xy)), end="")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
