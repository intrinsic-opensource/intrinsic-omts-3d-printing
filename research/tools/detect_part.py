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

"""Detects a part on the bed with a given pose estimator, and prints the result.

Step 5g's check that a registered estimator works (research/HANDOFF.md). Moves
the arm to `view`, captures, and runs estimate_pose_multi_view with
--estimator_id, as omts_app's pick does, without picking or changing the world.

  bazel run //research/tools:detect_part -- \
    --estimator_id ai.intrinsic.spike_printed_part_object_on_a_table
"""

import argparse
import os
import time

from intrinsic.math.python import data_types
from intrinsic.perception.proto.v1 import pose_estimator_id_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments

from research.tools import part_asset
from src.behaviors.motions import create_move_to_frame_task
from src.core.config import load_app_config
from src.hardware.robot import Robot


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--estimator_id", required=True)
  parser.add_argument("--config", default="configs/rebot/app_config.yaml")
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument(
    "--truth",
    nargs="*",
    default=[],
    help="world objects whose poses to print beside the estimates",
  )
  args = parser.parse_args()

  path = args.config
  if not os.path.isabs(path) and "BUILD_WORKSPACE_DIRECTORY" in os.environ:
    path = os.path.join(os.environ["BUILD_WORKSPACE_DIRECTORY"], path)
  config = load_app_config(path)
  solution = deployments.connect(address=args.address)
  executive = solution.executive
  if executive.has_operation and not executive.operation.done:
    raise SystemExit("The executive has an active operation; stop it first")

  skills = solution.skills.ai.intrinsic
  estimator = part_asset.split_id(args.estimator_id)
  capture = skills.capture_images(
    camera=solution.resources[config.vision.camera_name],
    sensor_ids=list(config.vision.sensor_ids),
  )
  estimate = skills.estimate_pose_multi_view(
    perception=solution.resources[config.vision.perception_service_name],
    pose_estimator=pose_estimator_id_pb2.PoseEstimatorId(
      package=estimator.package, id=estimator.name
    ),
    capture_data=[capture.result.capture_data],
    min_num_instances=1,
  )
  tree = bt.BehaviorTree(
    name=f"Detect with {args.estimator_id}",
    root=bt.Sequence(
      children=[
        create_move_to_frame_task(
          Robot(solution=solution, config=config.robot),
          config.frames.view_frame,
          config=config,
        ),
        bt.Task(action=capture, name="Capture"),
        bt.Task(action=estimate, name="Estimate"),
      ]
    ),
  )
  world = solution.world
  for name in args.truth:
    t = world.get_transform(node_a=world.root, node_b=world.get_object(name))
    print(f"{name} in the world: {t}")
  t0 = time.monotonic()
  executive.run(tree)
  result = executive.operation.blackboard.get_value(estimate.result)
  # The estimates are in the camera sensor's frame despite the field's name;
  # omts_app composes them with the sensor's pose (dynamic_frame_calculator).
  camera = getattr(world, config.vision.camera_name)
  root_t_camera = world.get_transform(
    world.root, getattr(camera, "sensor", camera)
  )
  print(f"{len(result.estimates)} estimate(s) in {time.monotonic() - t0:.1f} s")
  for i, e in enumerate(result.estimates):
    p, q = e.root_t_target.position, e.root_t_target.orientation
    camera_t_target = data_types.Pose3(
      data_types.Rotation3(data_types.Quaternion([q.x, q.y, q.z, q.w])),
      [p.x, p.y, p.z],
    )
    print(
      f"estimate {i}: score {e.score:.4f}, in the world "
      f"{root_t_camera * camera_t_target}"
    )


if __name__ == "__main__":
  main()
