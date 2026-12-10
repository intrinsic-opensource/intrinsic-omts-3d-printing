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

"""Estimates the perception box's pose from one capture (step 3c).

Captures from `perception_camera`, runs `estimate_pose_multi_view` with the
registered estimator (`//research/tools:register_box`) and has the skill write
the pose onto the `perception_box` world object. The pose is read back and
printed in the world frame, which is the camera's optical frame here (the
camera object sits at the world origin: x right, y down, z forward), with the
box's yaw about the table normal and its tilt.

  bazel run //research/tools:estimate_box -- --repeats 10
"""

import argparse
import json
from pathlib import Path

import numpy as np
from intrinsic.perception.proto.v1 import pose_estimator_id_pb2
from intrinsic.perception.skills.multi_view import estimate_pose_multi_view_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments
from intrinsic.world.proto import object_world_refs_pb2


def _matrix(q) -> np.ndarray:
  x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
  return np.array(
    [
      [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
  )


def _describe(rot: np.ndarray, translation) -> str:
  """The box centre, and its axes' angles from the camera's optical axes."""
  x, y, z = (float(v) for v in translation)
  # The box's longest axis (x of the mesh) in camera coordinates.
  long_axis = rot[:, 0]
  up = rot[:, 2]
  yaw = np.degrees(np.arctan2(long_axis[0], long_axis[2])) % 180.0
  return (
    f"centre x {x:+.3f} y {y:+.3f} z {z:.3f} m; long axis points "
    f"({long_axis[0]:+.2f} {long_axis[1]:+.2f} {long_axis[2]:+.2f}), "
    f"heading {yaw:5.1f} deg (mod 180) from the optical axis in the x-z plane; "
    f"short axis ({up[0]:+.2f} {up[1]:+.2f} {up[2]:+.2f})"
  )


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument("--camera", default="perception_camera")
  parser.add_argument("--estimator", default="perception_box_estimator")
  parser.add_argument("--package", default="ai.omts")
  parser.add_argument(
    "--object", default="perception_box", help="world object to update"
  )
  parser.add_argument(
    "--size",
    default="0.14,0.09,0.05",
    help="box size in metres, for the RViz JSON",
  )
  parser.add_argument("--repeats", type=int, default=1)
  parser.add_argument(
    "--json", type=Path, help="write the last pose here (for RViz)"
  )
  args = parser.parse_args(argv)

  solution = deployments.connect(address=args.address)
  skills = solution.skills.ai.intrinsic
  capture = skills.capture_images(
    camera=solution.resources[args.camera],
    sensor_ids=[1, 2],
    log_debug_data=True,
  )
  estimate = skills.estimate_pose_multi_view(
    perception=solution.resources["nvidia_pose_estimator_service"],
    pose_estimator=pose_estimator_id_pb2.PoseEstimatorId(
      package=args.package, id=args.estimator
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
  for i in range(args.repeats):
    solution.executive.run(tree)
    pose = solution.world.get_transform(
      solution.world.root, getattr(solution.world, args.object)
    )
    print(
      f"{i + 1:2d}: {_describe(_matrix(pose.rotation.quaternion), pose.translation)}"
    )
  if args.json:
    q = pose.rotation.quaternion
    args.json.write_text(
      json.dumps(
        {
          "translation": [float(v) for v in pose.translation],
          "quaternion_xyzw": [float(q.x), float(q.y), float(q.z), float(q.w)],
          "size": [float(v) for v in args.size.split(",")],
        }
      )
    )
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
