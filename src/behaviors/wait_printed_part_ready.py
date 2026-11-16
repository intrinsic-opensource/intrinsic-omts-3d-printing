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

"""Waits until the print job is finished and cool (step 5g).

Reads the printer service's job (`ai.omts.read_job_model`), then waits for that
job's bed to be below the unload threshold (`ai.omts.wait_for_printer_ready`),
and fails explicitly unless the wait ended `READY` with `ready_for_unload`: a
timed-out wait is a successful skill call, so the tree must test the result.

In a real cell nothing more is needed at `READY`: the part is on the bed and
perception finds it. Putting a part on the bed is a simulation stand-in, done
outside the tree (`research/tools/place_printed_part.py`).
"""

from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import cel, deployments

# omts.printer.PrinterReadiness.Outcome.READY
_OUTCOME_READY = 2


def build_wait_printed_part_ready_subtree(
  solution: deployments.Solution,
  printer_name: str = "prusalink",
  job_id: int | cel.CelExpression | None = None,
  timeout_seconds: float = 3600.0,
  name: str = "Wait until the printed part is cool",
) -> tuple[bt.Node, object, object]:
  """Returns the subtree and the read and wait skill actions, whose results
  (`.result`) the caller can read from the operation's blackboard afterwards.

  Args:
      solution: Connected deployment, with the printer skills.
      printer_name: The PrusaLink service instance.
      job_id: The job to wait for, as a number or a CEL value (the job id of
        a preceding wait's result); the newest job when None.
      timeout_seconds: How long to wait for the print to finish and cool.
      name: Node name.
  """
  omts = solution.skills.ai.omts
  printer = solution.resources[printer_name]
  read = omts.read_job_model(
    printer=printer,
    _with_recommended_config=False,
    **({"expected_job_id": job_id} if job_id is not None else {}),
  )
  wait = omts.wait_for_printer_ready(
    printer=printer,
    expected_job_id=cel.CelExpression(read.result.model.job_id),
    timeout_seconds=timeout_seconds,
    poll_interval_seconds=1.0,
    _with_recommended_config=False,
  )
  ready = bt.Blackboard(
    f"{wait.result.outcome} == {_OUTCOME_READY} && "
    f"{wait.result.ready_for_unload}"
  )
  # A Selector, not a bt.Branch (see prepare_printed_part.py).
  tree = bt.Sequence(
    name=name,
    children=[
      bt.Task(action=read, name="Read the job"),
      bt.Task(action=wait, name="Wait for the print to finish and cool"),
      bt.Selector(
        name="Is the part ready",
        branches=[
          bt.Selector.Branch(
            condition=ready, node=bt.Sequence(name="Ready", children=[])
          ),
          bt.Selector.Branch(
            condition=None,
            node=bt.Fail(
              failure_message="The printer was not ready to unload in time",
              name="Not ready",
            ),
          ),
        ],
      ),
    ],
  )
  return tree, read, wait
