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

"""Waiting for ICON jaws to finish moving, from their sensed width.

On the real reBot the jaws' move reports done before the jaws are there: in
step 7e an open "failed" at 40.7 mm and the jaws reached 70.2 mm a moment
later (the claw takes about 4 s at 1 rad/s), and a close took about 10 s. So
the jaw skills read the sensed width until it reaches the goal or stops
changing, instead of reading it once after a fixed settle.

Counted in polls, not read from a clock, so tests drive it with a list of
readings; `poll_s` sets the real time between them.
"""

import dataclasses
import enum
import time
from collections.abc import Callable


class Ended(enum.Enum):
  REACHED = "reached"  # within the tolerance of the goal
  STOPPED = "stopped"  # no longer moving, elsewhere (on a part, or blocked)
  TIMED_OUT = "timed out"  # still moving when the time ran out


@dataclasses.dataclass(frozen=True)
class Wait:
  """When the jaws count as there, or as stopped.

  Attributes:
      timeout_s: The longest wait.
      poll_s: Time between two readings.
      still_m: The width counts as unchanged while it stays within this of
        the window's readings.
      still_s: How long it must stay unchanged to count as stopped.
  """

  timeout_s: float = 10.0
  poll_s: float = 0.1
  still_m: float = 0.0005
  still_s: float = 0.5


def wait_for_jaws(
  read_width: Callable[[], float],
  wait: Wait,
  goal_m: float | None = None,
  tolerance_m: float = 0.0,
  sleep: Callable[[float], None] = time.sleep,
) -> tuple[float, Ended]:
  """Reads the width until it is within `tolerance_m` of `goal_m`, or stops
  changing, or the time runs out.

  Args:
      read_width: The jaws' sensed width now, in metres.
      wait: When to stop waiting.
      goal_m: The width the jaws are going to; None to wait only for them to
        stop (a close onto a part, which never gets to its goal).
      tolerance_m: How close to `goal_m` counts as there.
      sleep: Waits between readings.

  Returns:
      The last width read, and why the wait ended.
  """
  window = max(1, round(wait.still_s / wait.poll_s))
  polls = max(1, round(wait.timeout_s / wait.poll_s))
  recent: list[float] = []
  width = read_width()
  for _ in range(polls):
    if goal_m is not None and abs(width - goal_m) <= tolerance_m:
      return width, Ended.REACHED
    recent = [*recent, width][-(window + 1) :]
    if len(recent) > window and max(recent) - min(recent) <= wait.still_m:
      return width, Ended.STOPPED
    sleep(wait.poll_s)
    width = read_width()
  if goal_m is not None and abs(width - goal_m) <= tolerance_m:
    return width, Ended.REACHED
  return width, Ended.TIMED_OUT
