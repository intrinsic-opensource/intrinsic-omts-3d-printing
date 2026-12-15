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

"""Whether the last executive operation really completed.

`executive.run` blocks until the operation reaches a final state and raises
only when it FAILED: a run that someone canceled or suspended returns normally,
as if it had succeeded (src/main.py checks the same). The tools that read a
result after a run must check first, or they report a stale one.
"""


def unfinished_reason(solution) -> str | None:
  """The state name (CANCELED or SUSPENDED) if the last operation ended that
  way, else None."""
  from intrinsic.executive.proto import run_metadata_pb2

  state = solution.executive.operation.metadata.operation_state
  if state in (
    run_metadata_pb2.RunMetadata.CANCELED,
    run_metadata_pb2.RunMetadata.SUSPENDED,
  ):
    return run_metadata_pb2.RunMetadata.State.Name(state)
  return None
