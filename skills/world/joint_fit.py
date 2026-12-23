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
"""Pure helpers of sync_joints_from_icon, the skill and the tool: no ICON or
solution needed."""

import argparse
from collections.abc import Sequence


def parse_part(spec: str) -> tuple[str, str]:
  """`icon_part=world_object` -> (icon_part, world_object)."""
  part, sep, obj = spec.partition("=")
  if not sep or not part or not obj:
    raise argparse.ArgumentTypeError(
      f"--part wants icon_part=world_object, got {spec!r}"
    )
  return part, obj


def fit_to_object(sensed: Sequence[float], num_joints: int) -> list[float]:
  """The sensed values for an object with `num_joints` joints. A one-joint
  ICON part on a two-finger object (both fingers at the same value) is
  repeated; any other mismatch is an error."""
  values = [float(v) for v in sensed]
  if len(values) == num_joints:
    return values
  if len(values) == 1:
    return values * num_joints
  raise ValueError(
    f"ICON reports {len(values)} joints, the world object has {num_joints}"
  )
