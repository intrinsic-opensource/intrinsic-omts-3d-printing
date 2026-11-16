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

"""Prepares perception for the part the printer is printing (step 5g).

While the print runs, wait until the printer service has the job's model
(`ai.omts.wait_for_job_model`), pick the preloaded target the job's file names
(`src/core/printed_targets.py`) and register its pose estimator
(`ai.omts.register_pose_estimator`, a no-op when it is registered). Every
branch writes the result under one blackboard key, so a later node (the
perception of the cycle) takes the chosen estimator from it. Nothing is put in
the world: creating the part is a later step.

The tree is built once and the file name is known only after the wait, so the
choice is a run-time `bt.Selector` over the targets, on a CEL condition of the
wait's result, ending in a `bt.Fail` for a file no target matches.
"""

from collections.abc import Mapping

from intrinsic.assets.proto import id_pb2
from intrinsic.assets.proto.v1 import resolved_dependency_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments

from src.core import printed_targets

# The platform's own instance of ai.intrinsic.runtime: not a solution resource.
RUNTIME_INSTANCE = "intrinsic_runtime"
ASSET_PACKAGE = "ai.intrinsic"


def _id(asset_id: str) -> id_pb2.Id:
  package, _, name = asset_id.rpartition(".")
  return id_pb2.Id(package=package or ASSET_PACKAGE, name=name)


def build_register_selector(
  solution: deployments.Solution,
  targets: Mapping[str, dict],
  file_name: str,
  train_service_name: str = "train_service",
  estimator_key: str = "printed_estimator",
) -> bt.Node:
  """One branch per target, taken when `file_name` (a CEL expression) names it:
  register its pose estimator and leave the result, whose `pose_estimator_id`
  `estimate_pose_multi_view` takes, under `estimator_key` on the blackboard.
  Fails for a file no target matches."""
  stems = [printed_targets.match_stem(n, e) for n, e in targets.items()]
  if len(set(stems)) != len(stems):
    raise ValueError(
      f"Several targets share a printed-file key: {sorted(stems)}"
    )
  omts = solution.skills.ai.omts
  branches = []
  for target_name, entry in targets.items():
    pattern = printed_targets.file_pattern(
      printed_targets.match_stem(target_name, entry)
    )
    register = omts.register_pose_estimator(
      installed_assets=resolved_dependency_pb2.ResolvedDependency(
        name=RUNTIME_INSTANCE
      ),
      train_service=solution.resources[train_service_name],
      scene_object=_id(f"{ASSET_PACKAGE}.{target_name}"),
      pose_estimator=_id(entry["pose_estimator_id"]),
      confidence_threshold=float(entry["confidence_threshold"]),
      return_value_key=estimator_key,
    )
    branches.append(
      bt.Selector.Branch(
        condition=bt.Blackboard(
          f"{file_name}.matches({printed_targets.cel_string(pattern)})"
        ),
        node=bt.Task(
          action=register, name=f"Register the estimator of {target_name}"
        ),
      )
    )
  branches.append(
    bt.Selector.Branch(
      condition=None,
      node=bt.Fail(
        failure_message="No target matches the printed file",
        name="No target for the printed file",
      ),
    )
  )
  return bt.Selector(branches=branches, name="Pick the target")


def build_prepare_printed_part_subtree(
  solution: deployments.Solution,
  targets: Mapping[str, dict],
  printer_name: str = "prusalink",
  train_service_name: str = "train_service",
  estimator_key: str = "printed_estimator",
  after_job_id: int | None = None,
  timeout_seconds: float = 3600.0,
  name: str = "Prepare the printed part for perception",
) -> tuple[bt.Node, object]:
  """Wait for the job's model, then register the matching target's estimator.

  Returns the subtree and the wait skill action, whose result (`.result`, with
  `model.job_id` and `model.file_name`) a following node or the caller can read
  from the operation's blackboard.

  Args:
      solution: Connected deployment, with the printer and registration skills.
      targets: The target library (`configs/rebot/targets.yaml`'s `targets`).
      printer_name: The PrusaLink service instance.
      train_service_name: The IOC train service instance.
      estimator_key: Blackboard key the registered estimator is left under.
      after_job_id: Ignore jobs up to this id (see `wait_for_job_model`).
      timeout_seconds: How long to wait for the model.
      name: Node name.
  """
  omts = solution.skills.ai.omts
  wait = omts.wait_for_job_model(
    printer=solution.resources[printer_name],
    timeout_seconds=timeout_seconds,
    poll_interval_seconds=1.0,
    _with_recommended_config=False,
    **({"after_job_id": after_job_id} if after_job_id is not None else {}),
  )
  # A Selector, not a bt.Branch: the executive could not delete a finished
  # operation whose tree held a Branch ("The node ... does not exist").
  tree = bt.Sequence(
    name=name,
    children=[
      bt.Task(action=wait, name="Wait for the job's model"),
      bt.Selector(
        name="Is the model ready",
        branches=[
          bt.Selector.Branch(
            condition=bt.Blackboard(f"{wait.result.model_ready}"),
            node=build_register_selector(
              solution,
              targets,
              f"{wait.result.model.file_name}",
              train_service_name,
              estimator_key,
            ),
          ),
          bt.Selector.Branch(
            condition=None,
            node=bt.Fail(
              failure_message="The printer's model was not ready in time",
              name="Model not ready",
            ),
          ),
        ],
      ),
    ],
  )
  return tree, wait


def build_ensure_estimator_subtree(
  solution: deployments.Solution,
  targets: Mapping[str, dict],
  job_id: int,
  printer_name: str = "prusalink",
  train_service_name: str = "train_service",
  estimator_key: str = "printed_estimator",
  name: str = "Take the printed part's pose estimator",
) -> bt.Node:
  """Reads job `job_id`'s file and leaves its target's estimator under
  `estimator_key`: the registration is a no-op for an installed estimator. For a
  second operation that needs the key the first one set."""
  read = solution.skills.ai.omts.read_job_model(
    printer=solution.resources[printer_name],
    expected_job_id=job_id,
    _with_recommended_config=False,
  )
  return bt.Sequence(
    name=name,
    children=[
      bt.Task(action=read, name="Read the job"),
      build_register_selector(
        solution,
        targets,
        f"{read.result.model.file_name}",
        train_service_name,
        estimator_key,
      ),
    ],
  )
