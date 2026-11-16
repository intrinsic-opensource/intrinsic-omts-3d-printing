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

"""Waits for the print to be done and cool, then puts the part on the bed (sim).

Step 5g (research/HANDOFF.md). Runs the wait tree on the executive: it reads the
printer's job and waits until that job's bed is below the unload threshold
(`src/behaviors/wait_printed_part_ready.py`), failing unless the wait ended
`READY`. Then, in simulation only, it stands in for the finished print: the
part the job's file names (`src/core/printed_targets.py`) is put on the bed and
the other targets are parked, in the belief world, and the simulator is reset so
Gazebo shows it. In a real cell the part is already on the bed and nothing is
placed: perception finds it.

Why outside the tree: `update_world` changes the belief world only, and a
simulation world changes only by a reset (CLAUDE.md), so no tree node can make
the part appear in Gazebo.

  bazel run //research/tools:place_printed_part -- --timeout=300
"""

import argparse
import os
import tempfile
import time
from pathlib import Path

import numpy as np
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments

from research.tools import cell, part_trial
from src.behaviors.wait_printed_part_ready import (
  build_wait_printed_part_ready_subtree,
)
from src.core import printed_targets
from tools.world import apply_scene_updates


def bed_pose(world, target: printed_targets.PrintedTarget) -> np.ndarray:
  """The target's resting pose on the bed, in the world, from the live
  printer pose (configure_cell uses the committed one)."""
  world_t_printer = world.get_transform(
    node_a=world.root, node_b=world.printer
  ).matrix4x4()
  bed = (world_t_printer @ np.append(cell.bed_top_local(), 1.0))[:3]
  sx, _, sz = target.size_m
  half_height = (sx if target.lying else sz) / 2
  rest = np.eye(3)
  if target.lying:
    rest = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])
  on_bed = np.eye(4)
  on_bed[:3, :3] = rest
  on_bed[:3, 3] = bed + [0.0, 0.0, half_height]
  return on_bed


def simulate_finished_print(
  solution, targets: dict, target: printed_targets.PrintedTarget, address: str
) -> None:
  """Puts `target` on the bed and parks the others, then resets the simulator."""
  others = [n for n in targets if n != target.name]
  text = (
    part_trial.HEADER
    + part_trial._place(target.name, bed_pose(solution.world, target))
    + part_trial.parked(others)
  )
  with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / "finished_print.updates.pbtxt"
    path.write_text(text)
    apply_scene_updates.main(
      ["--address", address, "--files", str(path), "--reset_sim"]
    )


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument("--targets", default="configs/rebot/targets.yaml")
  parser.add_argument("--job_id", type=int, default=None)
  parser.add_argument("--timeout", type=float, default=300.0)
  parser.add_argument(
    "--no_simulate_part",
    action="store_true",
    help="only wait: leave the part where it is (a real cell)",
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
  subtree, read, wait = build_wait_printed_part_ready_subtree(
    solution, job_id=args.job_id, timeout_seconds=args.timeout
  )
  print("waiting for the print to finish and cool...", flush=True)
  t0 = time.monotonic()
  executive.run(
    bt.BehaviorTree(name="Wait for the printed part", root=subtree),
    silence_outputs=True,
  )
  blackboard = executive.operation.blackboard
  job = blackboard.get_value(read.result)
  ready = blackboard.get_value(wait.result)
  print(
    f"ready after {time.monotonic() - t0:.1f} s: job {job.model.job_id} "
    f"{job.model.file_name}, bed "
    f"{ready.printer_status.bed_temperature_c:.1f} C"
  )
  if args.no_simulate_part:
    return
  target = printed_targets.target_for_file(targets, job.model.file_name)
  print(f"simulating the finished print: {target.name} onto the bed")
  simulate_finished_print(solution, targets, target, args.address)


if __name__ == "__main__":
  main()
