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

"""One depth image of a camera, with its intrinsics and its pose in root.

Shared by the skills that measure in depth. Every failure is raised as the
caller's CAPTURE_FAILED or INVALID_INPUT code.
"""

import dataclasses
import logging

import numpy as np
from intrinsic.perception.client.v1.python.camera import cameras
from intrinsic.skills.python import skill_interface

# The same numbers in every skill that captures.
INVALID_INPUT = 2001
CAPTURE_FAILED = 2002


@dataclasses.dataclass(frozen=True)
class DepthImage:
  """Depth along the optical axis, metres; 0 where there is none."""

  depth: np.ndarray
  k: np.ndarray
  root_t_camera: np.ndarray


def checked(array, k, root_t_camera, intrinsic_size=None) -> DepthImage:
  """The DepthImage, or CAPTURE_FAILED if the input cannot be one.

  The camera service sends depth as float32 metres. Integers would be
  millimetres or an intensity image, and intrinsics of another resolution give
  a wrong pose with no other sign.
  """
  array = np.asarray(array)
  if array.ndim == 3 and array.shape[2] == 1:
    array = array[:, :, 0]
  if array.ndim != 2 or not array.size:
    raise skill_interface.SkillError(
      CAPTURE_FAILED, f"the camera gave a depth image of shape {array.shape}"
    )
  if array.dtype.kind != "f":
    raise skill_interface.SkillError(
      CAPTURE_FAILED,
      f"the camera gave a {array.dtype} image; depth as floating-point metres"
      " is needed (is depth_sensor an intensity sensor?)",
    )
  k = np.zeros((0, 0)) if k is None else np.asarray(k, dtype=np.float64)
  if (
    k.shape != (3, 3)
    or not np.all(np.isfinite(k))
    or min(k[0, 0], k[1, 1]) <= 0
  ):
    raise skill_interface.SkillError(
      CAPTURE_FAILED, "the camera gave no valid intrinsic matrix"
    )
  h, w = array.shape
  # An unset size reads as 0 x 0: unknown, not a mismatch.
  if intrinsic_size and all(intrinsic_size) and tuple(intrinsic_size) != (w, h):
    raise skill_interface.SkillError(
      CAPTURE_FAILED,
      f"the intrinsics are for {intrinsic_size[0]}x{intrinsic_size[1]} px,"
      f" the image is {w}x{h}",
    )
  good = np.isfinite(array) & (array > 0)
  if not good.any():
    raise skill_interface.SkillError(
      CAPTURE_FAILED, "the depth image is empty: no pixel has a depth"
    )
  nearest = float(np.median(array[good]))
  if nearest > 20.0:
    raise skill_interface.SkillError(
      CAPTURE_FAILED,
      f"the median depth is {nearest:.0f}: the image is not in metres",
    )
  return DepthImage(
    np.where(good, array, 0.0).astype(np.float64),
    k,
    np.asarray(root_t_camera, dtype=np.float64),
  )


def without_rows(image: DepthImage, first_row: int) -> DepthImage:
  """image with no depth from first_row down (0: unchanged)."""
  if first_row < 0:
    raise skill_interface.SkillError(
      INVALID_INPUT, f"ignore_rows_from must be >= 0, got {first_row}"
    )
  if not first_row:
    return image
  depth = image.depth.copy()
  depth[first_row:] = 0.0
  return DepthImage(depth, image.k, image.root_t_camera)


def capture(camera_dependency, sensor: str, object_world) -> DepthImage:
  """Captures one image of `sensor`; the robot must stand still."""
  if not camera_dependency.ByteSize():
    raise skill_interface.SkillError(INVALID_INPUT, "camera is required")
  try:
    camera = cameras.Camera.create_from_resolved_dependency(
      camera_dependency, world_client=object_world
    )
    names = list(camera.sensor_names)
  except Exception as exc:  # pylint: disable=broad-exception-caught
    logging.error("camera connection failed: %s", exc)
    raise skill_interface.SkillError(
      CAPTURE_FAILED, f"camera connection failed: {exc}"
    ) from exc
  if names and sensor not in names:
    raise skill_interface.SkillError(
      INVALID_INPUT, f"the camera has no sensor {sensor!r} (has {names})"
    )
  try:
    # Only this sensor's image is transferred, not every sensor's.
    image = camera.capture(sensor_names=[sensor]).sensor_images[sensor]
    pose = camera.world_t_sensor(sensor)
    array, k, size = image.array, image.intrinsic_matrix, image.dimensions
  except Exception as exc:  # pylint: disable=broad-exception-caught
    logging.error("capture failed: %s", exc)
    raise skill_interface.SkillError(
      CAPTURE_FAILED, f"capture of {sensor!r} failed: {exc}"
    ) from exc
  if pose is None:
    raise skill_interface.SkillError(
      CAPTURE_FAILED, f"no world pose for sensor {sensor!r}"
    )
  return checked(array, k, pose.matrix4x4(), size)
