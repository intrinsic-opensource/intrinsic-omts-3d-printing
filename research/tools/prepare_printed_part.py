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

"""Runs the 'prepare the printed part' subtree on the executive (step 5g).

Waits for the printer service to have a print job's model, picks the preloaded
target the job's file names and registers its pose estimator, with no robot
motion and no change to the world. Send a job to the printer while it waits
(tools/mock_printer/README.md): the file name selects the target.

  bazel run //research/tools:prepare_printed_part -- --timeout=300
"""

import argparse
import os
import time

from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments

from src.behaviors.prepare_printed_part import (
  build_prepare_printed_part_subtree,
)
from src.core import printed_targets


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument("--targets", default="configs/rebot/targets.yaml")
  parser.add_argument("--timeout", type=float, default=300.0)
  parser.add_argument(
    "--after_job_id",
    type=int,
    default=None,
    help="ignore jobs up to this id: wait for a newer one",
  )
  args = parser.parse_args()

  path = args.targets
  if not os.path.isabs(path) and "BUILD_WORKSPACE_DIRECTORY" in os.environ:
    path = os.path.join(os.environ["BUILD_WORKSPACE_DIRECTORY"], path)
  targets = printed_targets.load_targets(path)
  solution = deployments.connect(address=args.address)
  executive = solution.executive
  if executive.has_operation and not executive.operation.done:
    raise SystemExit("The executive has an active operation; stop it first")
  subtree, _ = build_prepare_printed_part_subtree(
    solution,
    targets,
    after_job_id=args.after_job_id,
    timeout_seconds=args.timeout,
  )
  tree = bt.BehaviorTree(name="Prepare the printed part", root=subtree)
  print("waiting for the printer's job model...", flush=True)
  t0 = time.monotonic()
  executive.run(tree, silence_outputs=True)
  print(f"done in {time.monotonic() - t0:.1f} s")


if __name__ == "__main__":
  main()
