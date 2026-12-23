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

"""Helpers shared by the camera tools (capture_camera, calibrate_scene, ...).

Pure Python and numpy: no `intrinsic.*` imports, so the unit tests can use it.
"""

import json
import os
import re
from pathlib import Path

import numpy as np

# Name of the intrinsics file capture_camera writes next to depth.npy.
INTRINSICS_SUFFIX = ".intrinsics.json"
# A depth image of these tools' scenes: the median reading, in metres, must lie
# in this range or the unit is wrong (a median of 800 read as metres is a depth
# in millimetres; a median of 0.8 read as millimetres is under a millimetre).
_PLAUSIBLE_MEDIAN_M = (0.05, 20.0)


def resolve_path(path: str | Path) -> Path:
  """An absolute path; a relative one is taken from where the user ran the tool.

  Under `bazel run` the process starts inside the runfiles tree, where a
  relative path would read or write a sandbox copy. Bazel exports the caller's
  directory as BUILD_WORKING_DIRECTORY (src/utils/world_utils.py uses it the
  same way); outside Bazel the current directory is the caller's.
  """
  path = Path(path).expanduser()
  if path.is_absolute():
    return path
  base = os.environ.get("BUILD_WORKING_DIRECTORY")
  return (Path(base) if base else Path.cwd()) / path


def intrinsics_path_for(depth_path: Path) -> Path:
  """The intrinsics file capture_camera writes for `depth_path`."""
  return depth_path.with_name(depth_path.stem + INTRINSICS_SUFFIX)


def write_intrinsics(
  path: Path, k: np.ndarray, width: int, height: int, source: str
) -> None:
  """Saves a camera matrix with the image size it belongs to."""
  path.write_text(
    json.dumps(
      {
        "width": int(width),
        "height": int(height),
        "k": np.asarray(k, float).tolist(),
        "source": source,
      },
      indent=2,
    )
  )


def read_intrinsics(path: Path) -> tuple[np.ndarray, int, int, str]:
  """(K, width, height, source) from a file `write_intrinsics` made."""
  data = json.loads(path.read_text())
  missing = [key for key in ("k", "width", "height") if key not in data]
  if missing:
    raise ValueError(
      f"{path}: no {', '.join(repr(m) for m in missing)}: not an intrinsics "
      "file that capture_camera wrote (it needs k, width and height)"
    )
  k = np.asarray(data["k"], float)
  if k.shape != (3, 3):
    raise ValueError(f"{path}: 'k' must be a 3 x 3 matrix, got {k.shape}")
  return k, int(data["width"]), int(data["height"]), str(data.get("source", ""))


def to_metres(depth: np.ndarray, unit: str = "auto") -> tuple[np.ndarray, str]:
  """Depth in metres as float64, and the unit that was assumed.

  `unit` is "m", "mm" or "auto": integer images are millimetres (a uint16 depth
  image is), float images metres unless their median is implausible as metres.
  Raises ValueError if the result is not plausible for a tabletop scene.
  """
  if unit not in ("auto", "m", "mm"):
    raise ValueError(f"depth unit must be m, mm or auto, not {unit!r}")
  array = np.asarray(depth)
  valid = array[np.isfinite(array) & (array > 0)]
  if valid.size == 0:
    raise ValueError("the depth image has no readings")
  if unit == "auto":
    if np.issubdtype(array.dtype, np.integer):
      unit = "mm"
    else:
      unit = "mm" if np.median(valid) > _PLAUSIBLE_MEDIAN_M[1] else "m"
  metres = array.astype(np.float64) * (0.001 if unit == "mm" else 1.0)
  median = float(np.median(valid)) * (0.001 if unit == "mm" else 1.0)
  low, high = _PLAUSIBLE_MEDIAN_M
  if not low <= median <= high:
    raise ValueError(
      f"the median depth is {median:.4f} m when read as {unit}: wrong "
      "--depth_unit?"
    )
  return metres, unit


def split_asset_id(asset_id: str) -> tuple[str, str]:
  """("ai.intrinsic", "test_cuboid_40x40x40") from
  "ai.intrinsic.test_cuboid_40x40x40"."""
  package, _, name = asset_id.rpartition(".")
  if not package or not name:
    raise ValueError(f"{asset_id!r} is not a package.name asset id")
  return package, name


def estimator_asset_id(
  estimator: str, flag: str = "--estimator", package: str = "ai.omts"
) -> tuple[str, str]:
  """(package, name) of a pose estimator id given on the command line. A bare
  name (no package) is refused with the fully qualified form to use instead:
  register_box registers estimators in `package`."""
  if "." not in estimator:
    raise ValueError(
      f"{flag} {estimator} has no package: give the fully qualified id, "
      f"e.g. {flag} {package}.{estimator}"
    )
  return split_asset_id(estimator)


def estimator_id_for(scene_object: str, package: str = "ai.omts") -> str:
  """The pose estimator id for a scene object: one estimator per object, named
  after it, in `package`. (A shared id would make the registration skill return
  early, doing nothing, for every object after the first: it only checks that
  the id is installed.)"""
  return f"{package}.{split_asset_id(scene_object)[1]}_estimator"


def size_from_name(scene_object: str) -> tuple[float, float, float] | None:
  """(x, y, z) in metres from a name ending in NxMxK millimetres, such as
  perception_box_140x90x50 or test_cuboid_40x40x40; None if it has none."""
  match = re.search(r"(\d+)x(\d+)x(\d+)$", scene_object)
  if match is None:
    return None
  return tuple(int(g) / 1000.0 for g in match.groups())
