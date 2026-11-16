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

"""Maps the file a printer job prints to a preloaded target.

The target library is `configs/rebot/targets.yaml`. PrusaLink reports the job's
file name (`ModelStatus.file_name`); the target is the entry whose
`prusalink_file` matches it, or whose own name does when it has no such key.
Matching ignores case and the G-code extension. Nothing here imports
`intrinsic.*`.
"""

import dataclasses
import math
import re
from collections.abc import Sequence
from pathlib import Path

import yaml

from src.core.config import AppConfig, PrinterConfig

_GCODE_EXTENSION = re.compile(r"\.(?:b?gcode|gco)$", re.IGNORECASE)


class UnknownPrintedFileError(KeyError):
  """No target matches the printed file."""


@dataclasses.dataclass(frozen=True)
class PrintedTarget:
  name: str
  pose_estimator_id: str
  confidence_threshold: float
  size_m: tuple[float, float, float]
  lying: bool


def file_stem(file_name: str) -> str:
  """The file name without its folder and its G-code extension."""
  return _GCODE_EXTENSION.sub("", Path(file_name.strip()).name).lower()


def file_pattern(stem: str) -> str:
  """A regular expression (RE2, for a CEL `matches`) that matches the printed
  file names `target_for_file` maps to the target whose match key is `stem`:
  any folder, any case, a G-code extension."""
  return rf"(?i)^(.*/)?{re.escape(stem)}\.(b?gcode|gco)$"


def cel_string(text: str) -> str:
  """`text` as a single-quoted CEL string literal: CEL rejects `\\.` and the
  like, so backslashes are doubled."""
  return "'" + text.replace("\\", "\\\\").replace("'", "\\'") + "'"


def match_stem(name: str, entry: dict) -> str:
  """The file stem that selects a target: `prusalink_file`, else its name."""
  return str(entry.get("prusalink_file", name)).lower()


def load_targets(path: str | Path) -> dict[str, dict]:
  with open(path, encoding="utf-8") as f:
    return yaml.safe_load(f)["targets"]


def target_for_file(targets: dict[str, dict], file_name: str) -> PrintedTarget:
  """The target for a printed file; raises if none or several match."""
  stem = file_stem(file_name)
  if not stem:
    raise UnknownPrintedFileError("the printer reported no file name")
  matches = [
    name for name, entry in targets.items() if match_stem(name, entry) == stem
  ]
  if not matches:
    raise UnknownPrintedFileError(
      f"no target for the printed file {file_name!r}; known: {sorted(targets)}"
    )
  if len(matches) > 1:
    raise UnknownPrintedFileError(
      f"the printed file {file_name!r} matches several targets: {matches}"
    )
  name = matches[0]
  entry = targets[name]
  return PrintedTarget(
    name=name,
    pose_estimator_id=entry["pose_estimator_id"],
    confidence_threshold=float(entry["confidence_threshold"]),
    size_m=tuple(float(v) for v in entry["size_m"]),
    lying=bool(entry.get("lying", False)),
  )


def config_for_target(config: AppConfig, target: PrintedTarget) -> AppConfig:
  """The cell config with the ids that follow the part: the pose estimator and
  the scene object perception updates, and the workpiece the cycle moves.

  Scene objects and world objects are named after their target, as
  `research/tools:configure_cell` names them. The return area, A's frames and
  the camera view do not change here: they follow the printer's position and
  the part's height, which `configure_cell` sets.
  """
  return dataclasses.replace(
    config,
    vision=dataclasses.replace(
      config.vision,
      pose_estimator_id=target.pose_estimator_id,
      scene_object_id=f"ai.intrinsic.{target.name}",
    ),
    cycle=dataclasses.replace(config.cycle, workpiece_id=target.name),
  )


# Pose = (position xyz, quaternion xyzw).
Pose = tuple[tuple[float, float, float], tuple[float, float, float, float]]

_IDENTITY = (0.0, 0.0, 0.0, 1.0)
# A part lying on its side: model z along the world x axis (a rotation of 90
# degrees about y), as `configure_cell` rests a `lying` target.
_LYING = (0.0, math.sin(math.pi / 4), 0.0, math.cos(math.pi / 4))


def bed_pose(
  world_t_printer: Sequence[Sequence[float]],
  config: PrinterConfig,
  target: PrintedTarget,
) -> Pose:
  """Where a target rests on the bed, in the world.

  Args:
      world_t_printer: The printer's pose, as a 4x4 matrix.
      config: Where the bed's top centre is, in the printer's frame.
      target: The part; its origin is its bounding box's centre, so it rests
        at half its height above the bed (its width when it lies).
  """
  local = config.bed_top_in_printer
  position = [
    sum(world_t_printer[row][col] * local[col] for col in range(3))
    + world_t_printer[row][3]
    for row in range(3)
  ]
  sx, _, sz = target.size_m
  position[2] += (sx if target.lying else sz) / 2
  return (
    (position[0], position[1], position[2]),
    _LYING if target.lying else _IDENTITY,
  )


def parking_pose(
  index: int, target: PrintedTarget, config: PrinterConfig
) -> Pose:
  """Where the `index`-th parked target rests: a row along y, on the ground,
  as `research/tools/part_trial.py` parks them."""
  return (
    (
      config.parking_x,
      config.parking_y0 + index * config.parking_dy,
      target.size_m[2] / 2,
    ),
    _IDENTITY,
  )
