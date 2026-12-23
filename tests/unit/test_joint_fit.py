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
"""Tests for skills/world/joint_fit.py (sync_joints_from_icon's helpers)."""

import argparse

from absl.testing import absltest

from skills.world.joint_fit import fit_to_object, parse_part


class ParsePartTest(absltest.TestCase):
  def test_splits_part_and_object(self):
    self.assertEqual(parse_part("arm=rebot"), ("arm", "rebot"))

  def test_refuses_a_spec_without_both_names(self):
    for spec in ("arm", "arm=", "=rebot", ""):
      with self.subTest(spec=spec):
        with self.assertRaises(argparse.ArgumentTypeError):
          parse_part(spec)


class FitToObjectTest(absltest.TestCase):
  def test_same_count_is_kept(self):
    self.assertEqual(fit_to_object([0.1, -0.2, 0.3], 3), [0.1, -0.2, 0.3])

  def test_one_icon_joint_is_repeated_on_both_fingers(self):
    self.assertEqual(fit_to_object([-0.02], 2), [-0.02, -0.02])

  def test_other_mismatches_are_refused(self):
    with self.assertRaisesRegex(ValueError, "ICON reports 2 joints"):
      fit_to_object([0.1, 0.2], 3)


if __name__ == "__main__":
  absltest.main()
