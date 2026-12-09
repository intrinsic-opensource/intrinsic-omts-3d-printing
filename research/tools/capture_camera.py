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

For step 3a of research/REALSENSE_PERCEPTION_PLAN.md: whichever camera
`perception_check_solution` carries (`--//:camera`), under the instance name
`perception_camera`. Writes each sensor's image to --out (PNG for color and
infrared, a 16-bit PNG in millimetres and an .npy in metres for depth), and
prints the sensors, their sizes and, for depth, the share of pixels without a
reading and the range, so the numbers can be checked against a tape measure.

  bazel run //research/tools:capture_camera -- --out /tmp/capture
"""

import argparse
from pathlib import Path

import numpy as np
from intrinsic.perception.client.v1.python.camera import cameras
from intrinsic.solutions import deployments
from PIL import Image


def _save(out: Path, name: str, array: np.ndarray) -> None:
  if array.ndim == 2 and array.dtype == np.float32:
    np.save(out / f"{name}.npy", array)
    millimetres = np.nan_to_num(array * 1000.0, nan=0.0, posinf=0.0)
    Image.fromarray(np.clip(millimetres, 0, 65535).astype(np.uint16)).save(
      out / f"{name}.png"
    )
    valid = array[np.isfinite(array) & (array > 0)]
    share = 1.0 - valid.size / array.size
    if valid.size:
      print(
        f"    depth: {share:.1%} without a reading, range "
        f"{valid.min():.3f} to {valid.max():.3f} m, median "
        f"{np.median(valid):.3f} m, centre "
        f"{array[array.shape[0] // 2, array.shape[1] // 2]:.3f} m"
      )
    else:
      print("    depth: no readings")
  else:
    Image.fromarray(array).save(out / f"{name}.png")


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument("--camera", default="perception_camera")
  parser.add_argument("--out", type=Path, default=Path("/tmp/capture"))
  parser.add_argument("--timeout_s", type=float, default=5.0)
  args = parser.parse_args(argv)

  solution = deployments.connect(address=args.address)
  handle = solution.resources[args.camera]
  handle = getattr(handle, "proto", handle)
  camera = cameras.Camera.create_from_resource_handle(
      handle, channel=solution.grpc_channel
  )
  print(f"camera {camera.identifier}: sensors {dict(camera.sensor_id_to_name)}")
  for name in camera.sensor_names:
    print(f"  {name}: {camera.sensor_dimensions[name]}")

  import datetime

  result = camera.capture(timeout=datetime.timedelta(seconds=args.timeout_s))
  args.out.mkdir(parents=True, exist_ok=True)
  for image in result.sensor_images.values():
    array = image.array
    print(f"  captured {image.sensor_name}: {array.shape} {array.dtype}")
    _save(args.out, image.sensor_name, array)
  print(f"saved to {args.out}")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
