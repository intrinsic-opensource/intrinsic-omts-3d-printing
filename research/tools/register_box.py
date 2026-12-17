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

"""Registers the pose estimator for a scene object (research/HANDOFF.md 5h).

Runs the ai.omts.register_pose_estimator skill once against
perception_check_solution. Each object gets its own estimator, named after it
(`ai.omts.<object>_estimator`, e.g. ai.omts.test_cuboid_40x40x40_estimator),
because the skill does nothing when the estimator id is already installed: a
shared id would leave the second object registered with the first's mesh. A
deploy removes the registrations.

Exits 0 when the estimator is registered (now, or already for this id), 1 if
the operation was canceled or suspended (the executive then returns normally)
or failed.

  bazel run //research/tools:register_box -- \\
    --scene_object ai.intrinsic.test_cuboid_40x40x40
"""

import argparse
import sys

from research.tools import run_state, tool_io

DEFAULT_SCENE_OBJECT = "ai.omts.perception_box_140x90x50"


def describe(
  already_registered: bool | None,
  scene_object: str,
  estimator: str,
  explicit_estimator: bool,
) -> tuple[str, bool]:
  """(message, is_warning) for the result of the register skill.

  `already_registered` is the skill's flag, None if it could not be read.
  Only an explicitly chosen estimator id can already belong to another object:
  the default id is the object's own."""
  if already_registered is None:
    return (
      f"{estimator} is registered (the skill's result could not be read, "
      "so it is not known whether it was new)",
      True,
    )
  if not already_registered:
    return f"registered {estimator} for {scene_object}", False
  if explicit_estimator:
    return (
      f"WARNING: {estimator} was already registered, so nothing changed. "
      f"The skill cannot tell which object it was made for: if that was not "
      f"{scene_object} it still detects the other object. Use another "
      "--pose_estimator id (or drop the flag: the default is per object), or "
      "redeploy to clear the registrations.",
      True,
    )
  return (
    f"{estimator} was already registered for {scene_object}: nothing to do",
    False,
  )


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument("--scene_object", default=DEFAULT_SCENE_OBJECT)
  parser.add_argument(
    "--pose_estimator",
    default=None,
    help="the estimator id (default: ai.omts.<scene object name>_estimator)",
  )
  parser.add_argument("--text_prompt", default="object on a table")
  parser.add_argument("--confidence_threshold", type=float, default=0.25)
  args = parser.parse_args(argv)
  estimator = args.pose_estimator or tool_io.estimator_id_for(args.scene_object)
  try:
    tool_io.estimator_asset_id(estimator, "--pose_estimator")
  except ValueError as error:
    print(f"error: {error}", file=sys.stderr)
    return 2

  from intrinsic.assets import id_utils
  from intrinsic.assets.proto import id_pb2
  from intrinsic.assets.proto.v1 import resolved_dependency_pb2
  from intrinsic.solutions import behavior_tree as bt
  from intrinsic.solutions import deployments

  def asset_id(text: str) -> id_pb2.Id:
    return id_pb2.Id(
      package=id_utils.package_from(text), name=id_utils.name_from(text)
    )

  solution = deployments.connect(address=args.address)
  action = solution.skills.ai.omts.register_pose_estimator(
    installed_assets=resolved_dependency_pb2.ResolvedDependency(
      name="intrinsic_runtime"
    ),
    train_service=solution.resources["train_service"],
    scene_object=asset_id(args.scene_object),
    pose_estimator=asset_id(estimator),
    text_prompt=args.text_prompt,
    confidence_threshold=args.confidence_threshold,
    visibility_threshold=0.15,
    refinement_iters=5,
  )
  tree = bt.BehaviorTree(root=bt.Task(action=action, name="Register"))
  solution.executive.run(tree)
  reason = run_state.unfinished_reason(solution)
  if reason:
    print(
      f"not registered: the operation ended {reason} before it finished",
      file=sys.stderr,
    )
    return 1
  try:
    already = bool(
      solution.executive.operation.blackboard.get_value(
        action.result
      ).already_registered
    )
  except Exception as error:  # pylint: disable=broad-exception-caught
    print(f"could not read the skill's result: {error}", file=sys.stderr)
    already = None
  message, warning = describe(
    already, args.scene_object, estimator, args.pose_estimator is not None
  )
  print(message, file=sys.stderr if warning else sys.stdout)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
