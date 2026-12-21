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

"""jaw_wait against lists of sensed widths."""

from absl.testing import absltest

from skills.gripper import jaw_wait
from skills.gripper.jaw_wait import Ended, Wait


def _reader(widths):
  """Reads `widths` in order, then repeats the last."""
  state = {"i": 0}

  def read():
    width = widths[min(state["i"], len(widths) - 1)]
    state["i"] += 1
    return width

  return read, state


_DEFAULT_WAIT = Wait()


def _wait(widths, wait=_DEFAULT_WAIT, **kwargs):
  read, state = _reader(widths)
  sleeps = []
  width, ended = jaw_wait.wait_for_jaws(
    read, wait, sleep=sleeps.append, **kwargs
  )
  return width, ended, state["i"], sleeps


class JawWaitTest(absltest.TestCase):
  def test_reached_at_once(self):
    width, ended, reads, sleeps = _wait(
      [0.070], goal_m=0.070, tolerance_m=0.003
    )
    self.assertEqual((width, ended, reads), (0.070, Ended.REACHED, 1))
    self.assertEmpty(sleeps)

  def test_waits_for_jaws_still_on_their_way(self):
    # Step 7e: done reported at 40.7 mm, the jaws at 70.2 a moment later.
    widths = [0.0407, 0.050, 0.060, 0.068, 0.0702]
    width, ended, reads, sleeps = _wait(widths, goal_m=0.070, tolerance_m=0.003)
    self.assertEqual((width, ended, reads), (0.068, Ended.REACHED, 4))
    self.assertEqual(sleeps, [0.1] * 3)

  def test_a_close_onto_a_part_stops_on_it(self):
    # Closing to 36 mm on a 40 mm cube: the jaws stop at 39.4 mm.
    widths = [0.070, 0.060, 0.050, 0.0420, 0.0395, 0.0394]
    width, ended, _, _ = _wait(widths, goal_m=None)
    self.assertEqual(ended, Ended.STOPPED)
    self.assertAlmostEqual(width, 0.0394)

  def test_stopped_needs_the_whole_window_still(self):
    wait = Wait(poll_s=0.1, still_s=0.3, still_m=0.0005)
    # Still for two polls, then moving again, then still for three.
    widths = [0.050, 0.050, 0.050, 0.045, 0.040, 0.040, 0.040, 0.040]
    width, ended, reads, _ = _wait(widths, wait=wait)
    self.assertEqual((width, ended, reads), (0.040, Ended.STOPPED, 8))

  def test_slow_creep_below_the_threshold_counts_as_stopped(self):
    widths = [0.0400 + 0.0001 * i for i in range(30)]
    _, ended, _, _ = _wait(widths)
    self.assertEqual(ended, Ended.STOPPED)

  def test_still_moving_at_the_timeout(self):
    widths = [0.030 + 0.002 * i for i in range(100)]
    wait = Wait(timeout_s=1.0, poll_s=0.1)
    width, ended, reads, sleeps = _wait(
      widths, wait=wait, goal_m=0.5, tolerance_m=0.001
    )
    self.assertEqual(ended, Ended.TIMED_OUT)
    self.assertEqual(reads, 11)
    self.assertLen(sleeps, 10)
    self.assertAlmostEqual(width, 0.050)

  def test_reached_on_the_last_read(self):
    wait = Wait(timeout_s=0.2, poll_s=0.1)
    widths = [0.050, 0.060, 0.070]
    _, ended, _, _ = _wait(widths, wait=wait, goal_m=0.070, tolerance_m=0.001)
    self.assertEqual(ended, Ended.REACHED)


if __name__ == "__main__":
  absltest.main()
