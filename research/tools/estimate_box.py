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

"""Estimates an object's pose from captures (research/HANDOFF.md 5h).

Captures from --camera (default `perception_camera`), runs
`estimate_pose_multi_view` with the object's registered estimator
(`//research/tools:register_box`, whose default estimator id this uses too) and
has the skill write the pose onto the world object (--object).

The estimator returns the pose in the camera's optical frame (x right, y down,
z forward), but the skill writes it onto the object as if it were in root. So
the tool reads it back as the camera-frame pose, composes it with the camera
object's pose in root (the camera object is named like --camera, its origin is
its optical frame), and moves the object there. In perception_check_solution
the camera sits at root and nothing changes; on the reBot's wrist it puts the
object where it is. The camera's pose is read after the run, so the arm must
not move during it. Each repeat is printed in the camera frame and, when the
camera is not at root, in root too; the statistics are of the camera-frame
poses.

What is printed depends on --calibration:

  * With `--calibration calibration.json` (calibrate_scene's output) the pose
    is moved into the table frame (origin on the table under the camera, z up,
    x towards the wall) and reported as the object's position there, its
    HEADING about the table normal (the angle of the object's x axis,
    counter-clockwise seen from above, from the table's x axis) and its TILT
    (its z axis from the table normal).
  * Without it, only the CAMERA-FRAME azimuth of the x axis is given, the angle
    in the camera's x-z plane from the optical axis. It is not the heading about
    the table normal: with the camera pitched down by p it differs by a few
    degrees (up to 4 deg at 30 deg), so use it only to compare repeats.

The object's x axis is its mesh x axis; z is its height (for the Benchy mesh
too). A cube looks the same after 90 deg about z, so a heading is only defined
modulo 90: pass `--symmetry 4` (a box with unequal sides: 2) to get it modulo
360/symmetry; without --symmetry it is modulo 360.

With --repeats N it captures and estimates N times and prints the mean, the
standard deviation and range of each position axis, the largest rotation
between any two estimates (up to --symmetry: each repeat is first turned to
its symmetric copy nearest the first, as is the mean rotation), and the spread
of the heading. --json writes the mean
pose, every repeat and the statistics.

  bazel run //research/tools:estimate_box -- --repeats 10 \\
    --scene_object ai.intrinsic.test_cuboid_40x40x40 --object test_cuboid_40x40x40 \\
    --calibration calibration.json --symmetry 4
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from research.tools import box_pose, run_state, tool_io

DEFAULT_SCENE_OBJECT = "ai.omts.perception_box_140x90x50"


def parse_size(text: str) -> tuple[float, float, float]:
  """(x, y, z) in metres from "0.14,0.09,0.05"."""
  try:
    size = tuple(float(v) for v in text.split(","))
  except ValueError:
    size = ()
  if len(size) != 3 or not all(v > 0 for v in size):
    raise ValueError(
      f"--size must be three positive numbers (metres): {text!r}"
    )
  return size


def resolve_size(size_arg: str | None, scene_object: str):
  """--size if given, else the size in the scene object's name; ValueError if
  neither: the RViz JSON would otherwise carry another object's size."""
  if size_arg:
    return parse_size(size_arg)
  size = tool_io.size_from_name(scene_object)
  if size is None:
    raise ValueError(
      f"--size is needed: {scene_object} has no NxMxK size in its name "
      "(pass it in metres, e.g. --size 0.14,0.09,0.05)"
    )
  return size


def describe(
  rot: np.ndarray,
  translation,
  table: tuple[np.ndarray, np.ndarray] | None = None,
  symmetry: int = 1,
) -> str:
  """One line for a pose: `rot`/`translation` in the camera frame; `table` is
  the camera optical frame's (rotation, translation) in the table frame."""
  x, y, z = (float(v) for v in translation)
  camera = (
    f"camera frame: centre x {x:+.3f} y {y:+.3f} z {z:.3f} m, x axis "
    f"({rot[0, 0]:+.2f} {rot[1, 0]:+.2f} {rot[2, 0]:+.2f}), z axis "
    f"({rot[0, 2]:+.2f} {rot[1, 2]:+.2f} {rot[2, 2]:+.2f})"
  )
  if table is None:
    azimuth = box_pose.camera_axis_azimuth_deg(rot)
    return (
      f"{camera}; camera-frame azimuth of the x axis {azimuth:5.1f} deg "
      "(in the camera's x-z plane, NOT a heading about the table normal; "
      "pass --calibration for that)"
    )
  table_r, table_t = table
  position = table_r @ np.asarray(translation, float) + table_t
  table_r_obj = table_r @ rot
  heading = box_pose.heading_deg(table_r_obj, symmetry)
  modulo = f"mod {360 // symmetry}" if symmetry > 1 else "mod 360"
  return (
    f"table frame: position x {position[0]:+.4f} y {position[1]:+.4f} z "
    f"{position[2]:.4f} m; heading {heading:5.1f} deg ({modulo}) about the "
    f"table normal, tilt {box_pose.tilt_deg(table_r_obj):4.1f} deg"
  )


def compose(
  parent_rot: np.ndarray,
  parent_t,
  rot: np.ndarray,
  translation,
) -> tuple[np.ndarray, np.ndarray]:
  """(rotation, translation) of parent_T_child = parent_T_a * a_T_child."""
  return (
    parent_rot @ rot,
    parent_rot @ np.asarray(translation, float) + np.asarray(parent_t, float),
  )


def describe_root(rot: np.ndarray, translation) -> str:
  """One line for a pose in root."""
  x, y, z = (float(v) for v in translation)
  return (
    f"    root: centre x {x:+.4f} y {y:+.4f} z {z:+.4f} m, x axis "
    f"({rot[0, 0]:+.2f} {rot[1, 0]:+.2f} {rot[2, 0]:+.2f}), z axis "
    f"({rot[0, 2]:+.2f} {rot[1, 2]:+.2f} {rot[2, 2]:+.2f})"
  )


def summarise(
  poses: list[tuple[np.ndarray, np.ndarray]],
  table: tuple[np.ndarray, np.ndarray] | None,
  symmetry: int,
) -> dict:
  """Statistics of repeated (rotation, translation) estimates in the camera
  frame: pose_statistics (up to `symmetry`), plus the spread of the heading and
  tilt (table frame) or of the camera-frame azimuth."""
  stats = box_pose.pose_statistics(
    [r for r, _ in poses], [t for _, t in poses], symmetry
  )
  if table is None:
    angles = [box_pose.camera_axis_azimuth_deg(r) for r, _ in poses]
    stats["camera_azimuth_deg"] = dict(
      zip(
        ("mean", "max_deviation"),
        box_pose.circular_stats_deg(angles),
        strict=True,
      )
    )
  else:
    angles = [box_pose.heading_deg(table[0] @ r, symmetry) for r, _ in poses]
    period = 360.0 / symmetry
    stats["heading_deg"] = dict(
      zip(
        ("mean", "max_deviation"),
        box_pose.circular_stats_deg(angles, period),
        strict=True,
      )
    )
    stats["heading_period_deg"] = period
    tilts = [box_pose.tilt_deg(table[0] @ r) for r, _ in poses]
    stats["tilt_deg"] = {
      "mean": float(np.mean(tilts)),
      "max": float(np.max(tilts)),
    }
  return stats


def format_summary(stats: dict) -> list[str]:
  """The lines printed after the repeats."""
  mean = stats["mean_translation"]
  std = [v * 1000 for v in stats["std_translation"]]
  rng = [v * 1000 for v in stats["range_translation"]]
  lines = [
    f"mean of {stats['count']}: centre x {mean[0]:+.4f} y {mean[1]:+.4f} "
    f"z {mean[2]:.4f} m (camera frame)",
    f"  std dev x {std[0]:.2f} y {std[1]:.2f} z {std[2]:.2f} mm; range "
    f"x {rng[0]:.2f} y {rng[1]:.2f} z {rng[2]:.2f} mm; largest rotation "
    f"between two estimates {stats['max_pairwise_rotation_deg']:.2f} deg",
  ]
  if "heading_deg" in stats:
    h = stats["heading_deg"]
    lines.append(
      f"  heading {h['mean']:.2f} deg, at most {h['max_deviation']:.2f} deg "
      f"from the mean (period {stats['heading_period_deg']:g}); tilt mean "
      f"{stats['tilt_deg']['mean']:.2f}, max {stats['tilt_deg']['max']:.2f} deg"
    )
  else:
    a = stats["camera_azimuth_deg"]
    lines.append(
      f"  camera-frame azimuth {a['mean']:.2f} deg, at most "
      f"{a['max_deviation']:.2f} deg from the mean"
    )
  return lines


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument(
    "--camera",
    default="perception_camera",
    help="the camera resource; its world object has the same name",
  )
  parser.add_argument(
    "--scene_object",
    default=DEFAULT_SCENE_OBJECT,
    help="the object's asset id; gives the default estimator and --size",
  )
  parser.add_argument(
    "--estimator",
    default=None,
    help="pose estimator id, fully qualified (package.name; default: the "
    "one register_box registers for --scene_object: "
    "ai.omts.<name>_estimator)",
  )
  parser.add_argument(
    "--object", default="perception_box", help="world object to update"
  )
  parser.add_argument(
    "--size",
    default=None,
    help="object size x,y,z in metres, for the RViz JSON (default: the "
    "NxMxK millimetres in the scene object's name, or an error)",
  )
  parser.add_argument(
    "--sensor_ids",
    default="1,2",
    help="sensor ids to capture: 1,2 are the RealSense's colour and depth; the "
    "reBot cell's Orbbec camera uses 1,4",
  )
  parser.add_argument(
    "--calibration",
    type=Path,
    help="calibrate_scene's JSON: report the pose in the table frame",
  )
  parser.add_argument(
    "--symmetry",
    type=int,
    default=1,
    help="rotational symmetry about the object's z (4: cube, 2: box with "
    "unequal sides): the heading is given modulo 360/symmetry",
  )
  parser.add_argument("--repeats", type=int, default=1)
  parser.add_argument(
    "--json", type=Path, help="write the mean pose, the repeats and statistics"
  )
  args = parser.parse_args(argv)

  # Everything that can be wrong with the arguments, before the cluster.
  try:
    if args.repeats < 1:
      raise ValueError("--repeats must be at least 1")
    if args.symmetry < 1:
      raise ValueError("--symmetry must be at least 1")
    size = resolve_size(args.size, args.scene_object)
    sensor_ids = [int(v) for v in args.sensor_ids.split(",")]
    estimator = args.estimator or tool_io.estimator_id_for(args.scene_object)
    package, estimator_name = tool_io.estimator_asset_id(estimator)
    table = None
    if args.calibration:
      calibration_path = tool_io.resolve_path(args.calibration)
      table = box_pose.table_from_optical(
        json.loads(calibration_path.read_text())
      )
  except (ValueError, OSError) as error:
    print(f"error: {error}", file=sys.stderr)
    return 2

  from intrinsic.math.python import data_types
  from intrinsic.perception.proto.v1 import pose_estimator_id_pb2
  from intrinsic.perception.skills.multi_view import (
    estimate_pose_multi_view_pb2,
  )
  from intrinsic.solutions import behavior_tree as bt
  from intrinsic.solutions import deployments
  from intrinsic.world.proto import object_world_refs_pb2

  solution = deployments.connect(address=args.address)
  skills = solution.skills.ai.intrinsic
  capture = skills.capture_images(
    camera=solution.resources[args.camera],
    sensor_ids=sensor_ids,
    log_debug_data=True,
  )
  estimate = skills.estimate_pose_multi_view(
    perception=solution.resources["nvidia_pose_estimator_service"],
    pose_estimator=pose_estimator_id_pb2.PoseEstimatorId(
      package=package, id=estimator_name
    ),
    capture_data=[capture.result.capture_data],
    min_num_instances=1,
    log_debug_data=True,
    update_object_pose=estimate_pose_multi_view_pb2.UpdateObjectPose(
      update_pose=True,
      object_to_update=object_world_refs_pb2.ObjectReference(
        by_name=object_world_refs_pb2.ObjectReferenceByName(
          object_name=args.object
        )
      ),
    ),
  )
  tree = bt.BehaviorTree(
    root=bt.Sequence(
      children=[
        bt.Task(action=capture, name="Capture"),
        bt.Task(action=estimate, name="Estimate"),
      ]
    )
  )

  def read_pose(node) -> tuple[np.ndarray, np.ndarray]:
    pose = solution.world.get_transform(solution.world.root, node)
    q = pose.rotation.quaternion
    return (
      box_pose.quaternion_matrix(q.x, q.y, q.z, q.w),
      np.array([float(v) for v in pose.translation]),
    )

  poses = []
  root_poses = []
  camera_pose = None
  for i in range(args.repeats):
    solution.executive.run(tree)
    reason = run_state.unfinished_reason(solution)
    if reason:
      print(
        f"repeat {i + 1}: the operation ended {reason}; the object's pose "
        "was not updated, so nothing is reported for it",
        file=sys.stderr,
      )
      return 1
    obj = getattr(solution.world, args.object)
    # The skill put the camera-frame pose under root.
    rot, translation = read_pose(obj)
    poses.append((rot, translation))
    print(f"{i + 1:2d}: {describe(rot, translation, table, args.symmetry)}")
    camera_pose = read_pose(getattr(solution.world, args.camera))
    root_rot, root_t = compose(*camera_pose, rot, translation)
    root_poses.append((root_rot, root_t))
    solution.world.update_transform(
      node_a=solution.world.root,
      node_b=obj,
      a_t_b=data_types.Pose3(
        rotation=data_types.Rotation3.from_xyzw(
          list(box_pose.matrix_quaternion(root_rot)), normalize=True
        ),
        translation=root_t.tolist(),
      ),
    )
    camera_at_root = np.allclose(camera_pose[0], np.eye(3)) and np.allclose(
      camera_pose[1], 0.0
    )
    if not camera_at_root:
      print(describe_root(root_rot, root_t))

  stats = summarise(poses, table, args.symmetry)
  if args.repeats > 1:
    print("\n".join(format_summary(stats)))
    root_mean = np.mean([t for _, t in root_poses], axis=0)
    print(
      f"  mean in root: centre x {root_mean[0]:+.4f} y {root_mean[1]:+.4f} "
      f"z {root_mean[2]:+.4f} m"
    )
  if args.json:
    mean_rot = np.asarray(stats["mean_rotation"])
    out = {
      "frame": "camera optical (x right, y down, z forward)",
      "scene_object": args.scene_object,
      "estimator": estimator,
      "object": args.object,
      "size": list(size),
      "symmetry": args.symmetry,
      "calibration": str(calibration_path) if table is not None else None,
      "translation": stats["mean_translation"],
      "quaternion_xyzw": list(box_pose.matrix_quaternion(mean_rot)),
      "repeats": [
        {
          "translation": t.tolist(),
          "quaternion_xyzw": list(box_pose.matrix_quaternion(r)),
        }
        for r, t in poses
      ],
      "statistics": stats,
      # The same poses in root, through the camera's pose there.
      "root_t_camera": {
        "translation": camera_pose[1].tolist(),
        "quaternion_xyzw": list(box_pose.matrix_quaternion(camera_pose[0])),
      },
      "root_repeats": [
        {
          "translation": t.tolist(),
          "quaternion_xyzw": list(box_pose.matrix_quaternion(r)),
        }
        for r, t in root_poses
      ],
      "root_mean_translation": np.mean(
        [t for _, t in root_poses], axis=0
      ).tolist(),
    }
    tool_io.resolve_path(args.json).write_text(json.dumps(out, indent=2))
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
