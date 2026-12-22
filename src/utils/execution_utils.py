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

"""Helpers for running trees on the Intrinsic executive."""

import contextlib
import re
import signal
import threading
import time
from collections.abc import Callable, Iterator
from typing import Any

from intrinsic.executive.proto import run_metadata_pb2
from intrinsic.solutions import execution

from src.core.types import SimulationMode

_SIMULATION_MODE_MAP: dict[
  SimulationMode, execution.Executive.SimulationMode
] = {
  SimulationMode.REALITY: execution.Executive.SimulationMode.REALITY,
  SimulationMode.PREVIEW: execution.Executive.SimulationMode.PREVIEW,
  SimulationMode.FAST_PREVIEW: execution.Executive.SimulationMode.FAST_PREVIEW,
}


def to_executive_simulation_mode(
  mode: SimulationMode | None,
) -> execution.Executive.SimulationMode | None:
  """Converts an OMTS simulation mode to the executive SDK enum.

  Args:
      mode: OMTS simulation mode, or None to keep whatever mode is currently
        set in the executive.

  Returns:
      The matching `Executive.SimulationMode`, or None if `mode` is None.

  Raises:
      ValueError: If the mode has no executive counterpart.
  """
  if mode is None:
    return None

  try:
    return _SIMULATION_MODE_MAP[mode]
  except KeyError as err:
    raise ValueError(f"Unsupported simulation mode: {mode}") from err


# How long to wait for a cancelled operation to come to rest.
CANCEL_TIMEOUT_S = 60.0
_CANCEL_POLL_S = 0.2


class OperationError(RuntimeError):
  """An operation that did not end SUCCEEDED.

  Attributes:
      state: The state it was left in, e.g. `"CANCELED"`, or `"UNKNOWN"`.
  """

  def __init__(self, name: str, state: str, detail: str = "") -> None:
    self.state = state
    super().__init__(
      f"Operation '{name}' ended {state}, not SUCCEEDED"
      + (f": {detail}" if detail else "")
    )


_REPORT = re.compile(
  r"StatusCode: (\S+)\n(?:.*\n)*?User Report:\n((?:[ \t]+.*(?:\n|$))+)"
)


def skill_reports(text: str) -> list[str]:
  """The skills' own user reports in an executive error text, in order.

  The executive's error lists its own wrappers ("All children failed") around
  the skill errors; a stopped run should name the skill's reason first.
  """
  reports: list[str] = []
  for match in _REPORT.finditer(text):
    if match.group(1).startswith("ai.intrinsic.executive"):
      continue
    report = f"{match.group(1)}: {' '.join(match.group(2).split())}"
    if match.group(2).strip() and report not in reports:
      reports.append(report)
  return reports


def fail_messages(tree: Any) -> list[str]:
  """The messages of the Fail nodes that failed in an operation's tree proto.

  A Fail node's message reaches neither the executive's error text nor the
  skill reports: it is the title of the extended status its on_failure
  decorator emits.
  """
  messages: list[str] = []

  def walk(message: Any) -> None:
    descriptor = message.DESCRIPTOR
    if (
      descriptor.name == "Node"
      and "fail" in descriptor.fields_by_name
      and message.HasField("fail")
      and descriptor.fields_by_name["state"]
      .enum_type.values_by_number[message.state]
      .name
      == "FAILED"
    ):
      title = (
        message.decorators.on_failure.emit_extended_status.extended_status.title
      )
      if title and title not in messages:
        messages.append(title)
    for field, value in message.ListFields():
      if field.type != field.TYPE_MESSAGE:
        continue
      if field.message_type.GetOptions().map_entry:
        children = list(value.values())
      elif field.label == field.LABEL_REPEATED:
        children = list(value)
      else:
        children = [value]
      for child in children:
        if hasattr(child, "DESCRIPTOR"):
          walk(child)

  walk(tree)
  return messages


def _state(solution: Any) -> str:
  return run_metadata_pb2.RunMetadata.State.Name(
    solution.executive.operation.metadata.operation_state
  )


@contextlib.contextmanager
def _signals(handler: Any) -> Iterator[None]:
  """Routes SIGINT and SIGTERM to `handler`; nothing outside the main thread."""
  if threading.current_thread() is not threading.main_thread():
    yield
    return
  numbers = (signal.SIGINT, signal.SIGTERM)
  before = [signal.signal(number, handler) for number in numbers]
  try:
    yield
  finally:
    for number, old in zip(numbers, before, strict=True):
      signal.signal(number, old if old is not None else signal.SIG_DFL)


@contextlib.contextmanager
def deferred_interrupts(note: str) -> Iterator[Callable[[], bool]]:
  """While active, SIGINT and SIGTERM only print `note` and are remembered.

  For what must finish once started, such as letting go of a handle: the
  caller acts on the signal afterwards. Yields a function that tells whether
  one came. Operations run with `run_operation(..., interruptible=False)`
  inside keep this handler; interruptible ones install their own for their
  duration and give it back after. Nothing changes outside the main thread.
  """
  noted: list[int] = []

  def remember(number: int, _frame: Any) -> None:
    noted.append(number)
    print(note, flush=True)

  with _signals(remember):
    yield lambda: bool(noted)


def _cancel_and_wait(solution: Any, name: str) -> None:
  """Cancels the current operation and waits until it is at rest.

  A further Ctrl-C only prints: leaving while the arm still moves is what this
  function exists to prevent.

  Raises:
      OperationError: It could not be cancelled, or did not stop in time.
  """

  def keep_waiting(*_: Any) -> None:
    print("[!] Still waiting for the operation to stop.", flush=True)

  with _signals(keep_waiting):
    deadline = time.monotonic() + CANCEL_TIMEOUT_S
    requested = False
    problem = "no answer"
    while time.monotonic() < deadline:
      try:
        operation = solution.executive.operation
        if operation.done:
          return
        if not requested:
          solution.executive.cancel_async()
          requested = True
      except Exception as e:  # The executive may be briefly unreachable.
        problem = f"{type(e).__name__}: {e}"
      time.sleep(_CANCEL_POLL_S)
  raise OperationError(
    name,
    "UNKNOWN",
    f"it did not stop within {CANCEL_TIMEOUT_S:g} s of the cancel request"
    f" ({problem}); THE ARM MAY STILL BE MOVING",
  )


def run_operation(
  solution: Any, tree: Any, *, interruptible: bool = True, **kwargs: Any
) -> None:
  """Runs `tree` as one operation and returns only if it SUCCEEDED.

  Unlike `executive.run`, which returns normally after a cancel or a suspend
  from elsewhere, and which on Ctrl-C only suspends, so that the operation can
  be resumed behind the caller's back:

  * SIGINT and SIGTERM cancel the operation, wait until it is at rest, and then
    raise KeyboardInterrupt;
  * a SUSPENDED operation is cancelled too, since resuming it would skip the
    checks the caller makes between operations, and counts as a failure.

  Args:
      solution: Connected SBL solution.
      tree: What `executive.run_async` takes.
      interruptible: False: SIGINT and SIGTERM keep the handler the caller
        installed (`deferred_interrupts`), so the operation runs to its end.
      **kwargs: Passed to `executive.run_async`, e.g. `start_from_world_state`.

  Raises:
      OperationError: Another operation is still running, this one ended in any
        state but SUCCEEDED, or its state could not be followed.
      KeyboardInterrupt: Interrupted; the operation has been cancelled.
  """
  executive = solution.executive
  name = str(getattr(tree, "name", None) or "unnamed")
  if executive.has_operation and not executive.operation.done:
    raise OperationError(
      name, "NOT STARTED", "the executive is running another operation"
    )
  previous = executive.operation.name if executive.has_operation else None
  try:
    with (
      _signals(signal.default_int_handler)
      if interruptible
      else contextlib.nullcontext()
    ):
      executive.run_async(tree, **kwargs)
      executive.block_until_completed()
      state = _state(solution)
  except KeyboardInterrupt:
    print(f"[!] Interrupted: cancelling '{name}'.", flush=True)
    # Only what this call started; an interrupt may come before the start.
    if executive.has_operation and executive.operation.name != previous:
      _cancel_and_wait(solution, name)
    raise
  except execution.ExecutionFailedError as e:
    detail = str(e)
    reasons = skill_reports(detail)
    try:
      reasons += fail_messages(executive.operation.metadata.behavior_tree)
    except Exception:  # pylint: disable=broad-exception-caught
      pass  # Best effort: the message only explains the failure.
    if reasons:
      detail = "; ".join(reasons) + "\n" + detail
    raise OperationError(name, "FAILED", detail) from e
  except Exception as e:  # The connection, say: the arm may still be moving.
    print(f"[!] Lost track of '{name}': cancelling it.", flush=True)
    _cancel_and_wait(solution, name)
    raise OperationError(name, "UNKNOWN", f"{type(e).__name__}: {e}") from e
  if state == "SUCCEEDED":
    return
  if not executive.operation.done:
    _cancel_and_wait(solution, name)
  raise OperationError(name, state)
