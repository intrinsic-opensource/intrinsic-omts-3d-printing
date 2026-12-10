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

"""Registers the pose estimator for the perception box (step 3b).

Runs the ai.omts.register_pose_estimator skill once against
perception_check_solution (research/REALSENSE_PERCEPTION_PLAN.md). Nothing
happens if the estimator is already registered; a deploy removes it.
"""

import argparse

from intrinsic.assets import id_utils
from intrinsic.assets.proto import id_pb2
from intrinsic.assets.proto.v1 import resolved_dependency_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments


def _id(asset_id: str) -> id_pb2.Id:
  return id_pb2.Id(
    package=id_utils.package_from(asset_id), name=id_utils.name_from(asset_id)
  )


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument(
    "--scene_object", default="ai.omts.perception_box_140x90x50"
  )
  parser.add_argument(
    "--pose_estimator", default="ai.omts.perception_box_estimator"
  )
  parser.add_argument("--text_prompt", default="object on a table")
  parser.add_argument("--confidence_threshold", type=float, default=0.25)
  args = parser.parse_args(argv)

  solution = deployments.connect(address=args.address)
  action = solution.skills.ai.omts.register_pose_estimator(
    installed_assets=resolved_dependency_pb2.ResolvedDependency(
      name="intrinsic_runtime"
    ),
    train_service=solution.resources["train_service"],
    scene_object=_id(args.scene_object),
    pose_estimator=_id(args.pose_estimator),
    text_prompt=args.text_prompt,
    confidence_threshold=args.confidence_threshold,
    visibility_threshold=0.15,
    refinement_iters=5,
  )
  tree = bt.BehaviorTree(root=bt.Task(action=action, name="Register"))
  solution.executive.run(tree)
  print(f"registered {args.pose_estimator} for {args.scene_object}")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
