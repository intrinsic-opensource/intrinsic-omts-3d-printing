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

"""Unit tests for creating the printed part (src/behaviors/create_printed_part)."""

from unittest import mock

from absl.testing import absltest
from intrinsic.solutions import behavior_tree as bt

from src.behaviors.create_printed_part import build_create_printed_part_subtree
from src.core.config import load_app_config

_TARGETS = {
  "stock": {
    "size_m": [0.04, 0.04, 0.03],
    "pose_estimator_id": "ai.intrinsic.stock_object_on_a_table",
    "confidence_threshold": 0.25,
  },
  "snail": {
    "size_m": [0.0378, 0.1, 0.0746],
    "in_bed_coordinates": True,
    "pose_estimator_id": "ai.intrinsic.snail_object_on_a_table",
    "confidence_threshold": 0.25,
  },
}


class CreatePrintedPartTest(absltest.TestCase):
  def test_a_part_in_bed_coordinates_is_created_on_that_frame(self):
    config = load_app_config("configs/rebot/app_config.yaml")
    solution = mock.MagicMock()
    for skill in ("create_object", "update_world"):
      action = mock.MagicMock(spec=bt.ActionBase)
      action.proto = mock.MagicMock()
      getattr(solution.skills.ai.intrinsic, skill).return_value = action
    build_create_printed_part_subtree(solution, _TARGETS, "'x.bgcode'", config)
    frames = {
      call.kwargs["object_to_create"].name: call.kwargs[
        "create_at_frame"
      ].by_name.frame.frame_name
      for call in solution.skills.ai.intrinsic.create_object.call_args_list
    }
    self.assertEqual(frames, {"stock": "bed_top", "snail": "bed_coordinates"})


if __name__ == "__main__":
  absltest.main()
