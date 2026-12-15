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


"""Captures from a camera on the cluster and saves the images.

Whichever camera `perception_check_solution` carries (`--//:camera`), under the
instance name `perception_camera`. Writes each sensor's image to --out (a
timestamped capture_YYYYmmdd_HHMMSS folder in the directory you ran the tool
in, unless given). Colour and infrared are PNG. Depth, which arrives as float
metres or as 16-bit integer millimetres, is written as depth.npy (float32,
metres, 0 or NaN where there is no reading), depth.png (16-bit, millimetres)
and depth.intrinsics.json (the camera matrix and image size, which
calibrate_scene reads). It prints the sensors, their sizes and, for depth, the
share of pixels without a reading and the range, so the numbers can be checked
against a tape measure.

  bazel run //research/tools:capture_camera
  bazel run //research/tools:capture_camera -- --out /tmp/capture
"""

import argparse
import datetime
from pathlib import Path

import numpy as np
from PIL import Image

from research.tools import tool_io


def default_out(now: datetime.datetime | None = None) -> Path:
  """A new folder name under the caller's directory, so a capture never
  overwrites another or lands in a shared, guessable path."""
  now = now or datetime.datetime.now()
  return Path(f"capture_{now:%Y%m%d_%H%M%S}")


def depth_to_metres(array: np.ndarray) -> np.ndarray | None:
  """float32 metres from a 2-D depth image: float arrays are metres, integer
  arrays (uint16) are millimetres. None if `array` is not a 2-D depth image."""
  if array.ndim != 2:
    return None
  if np.issubdtype(array.dtype, np.floating):
    return array.astype(np.float32)
  if np.issubdtype(array.dtype, np.integer):
    return (array.astype(np.float32) * 0.001).astype(np.float32)
  return None


def _save(out: Path, name: str, array: np.ndarray) -> bool:
  """Writes one sensor's image. Returns True if it was a depth image."""
  metres = depth_to_metres(array) if name == "depth" else None
  if metres is None:
    Image.fromarray(array).save(out / f"{name}.png")
    return False
  np.save(out / f"{name}.npy", metres)
  millimetres = np.nan_to_num(metres * 1000.0, nan=0.0, posinf=0.0)
  Image.fromarray(np.clip(millimetres, 0, 65535).astype(np.uint16)).save(
    out / f"{name}.png"
  )
  valid = metres[np.isfinite(metres) & (metres > 0)]
  unit = "mm" if np.issubdtype(array.dtype, np.integer) else "m"
  print(f"    depth: input {array.dtype} read as {unit}")
  if valid.size:
    print(
      f"    depth: {1.0 - valid.size / metres.size:.1%} without a reading, "
      f"range {valid.min():.3f} to {valid.max():.3f} m, median "
      f"{np.median(valid):.3f} m, centre "
      f"{metres[metres.shape[0] // 2, metres.shape[1] // 2]:.3f} m"
    )
  else:
    print("    depth: no readings")
  return True


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument("--camera", default="perception_camera")
  parser.add_argument(
    "--out",
    type=Path,
    default=None,
    help="folder for the images (default: capture_<timestamp> in the "
    "directory you ran the tool in)",
  )
  parser.add_argument("--timeout_s", type=float, default=5.0)
  args = parser.parse_args(argv)

  from intrinsic.perception.client.v1.python.camera import cameras
  from intrinsic.solutions import deployments

  out = tool_io.resolve_path(args.out if args.out else default_out())
  solution = deployments.connect(address=args.address)
  handle = solution.resources[args.camera]
  handle = getattr(handle, "proto", handle)
  camera = cameras.Camera.create_from_resource_handle(
    handle, channel=solution.grpc_channel
  )
  print(f"camera {camera.identifier}: sensors {dict(camera.sensor_id_to_name)}")
  for name in camera.sensor_names:
    print(f"  {name}: {camera.sensor_dimensions[name]}")

  result = camera.capture(timeout=datetime.timedelta(seconds=args.timeout_s))
  out.mkdir(parents=True, exist_ok=True)
  for image in result.sensor_images.values():
    array = image.array
    print(f"  captured {image.sensor_name}: {array.shape} {array.dtype}")
    if _save(out, image.sensor_name, array):
      k = camera.intrinsic_matrix(image.sensor_name)
      if k is None:
        print(
          f"    no intrinsics for {image.sensor_name}: calibrate_scene needs "
          "--intrinsics"
        )
      else:
        tool_io.write_intrinsics(
          out / f"{image.sensor_name}{tool_io.INTRINSICS_SUFFIX}",
          k,
          array.shape[1],
          array.shape[0],
          f"camera {camera.identifier}, sensor {image.sensor_name}",
        )
  print(f"saved to {out}")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
