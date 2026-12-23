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

"""Skill: find the printer door's handle and measure the door angle.

Read-only: it captures one depth frame and never moves a robot or writes the
world. The maths is in skills/perception/door_handle_pose.py.
"""

import logging
import math

import numpy as np
from intrinsic.math.python import data_types, proto_conversion
from intrinsic.skills.proto import footprint_pb2
from intrinsic.skills.python import skill_interface
from intrinsic.world.proto import object_world_refs_pb2

from skills.perception import depth_capture
from skills.perception import door_handle_pose as dh
from skills.perception import locate_door_handle_pb2 as pb
from src.core import door

INVALID_INPUT = 2001
CAPTURE_FAILED = 2002
NOT_FOUND = 2003
AMBIGUOUS = 2004


def _invalid(message: str):
  return skill_interface.SkillError(INVALID_INPUT, message)


def search_from_proto(params: pb.LocateDoorHandleParams) -> dh.Search:
  if params.ignore_rows_from < 0:
    raise _invalid("ignore_rows_from must be >= 0")
  values = {}
  for field, name, default, upper in (
    ("min_theta_deg", "min_theta", 85.0, 180.0),
    ("max_theta_deg", "max_theta", 180.0, 180.0),
    ("min_score", "min_score", 0.8, 1.0),
    ("min_coverage", "min_coverage", 0.4, 1.0),
    ("max_arc_error_m", "max_arc_error", 0.015, 0.05),
  ):
    value = getattr(params, field)
    if not math.isfinite(value) or not 0 <= value <= upper:
      raise _invalid(f"{field} must be in [0, {upper}], got {value}")
    values[name] = value or default
  if values["min_theta"] >= values["max_theta"]:
    raise _invalid("min_theta_deg must be below max_theta_deg")
  return dh.Search(**values)


def locate(
  image: depth_capture.DepthImage,
  root_t_printer: np.ndarray,
  params: pb.LocateDoorHandleParams,
) -> pb.LocateDoorHandleResult:
  """The skill without the camera and the world: testable offline."""
  search = search_from_proto(params)
  image = depth_capture.without_rows(image, params.ignore_rows_from)
  printer_t_camera = np.linalg.inv(root_t_printer) @ image.root_t_camera
  try:
    fits = dh.locate(image.depth, image.k, printer_t_camera, search)
  except dh.HandleError as exc:
    logging.error("locate_door_handle: %s", exc)
    code = NOT_FOUND if exc.failure == dh.Failure.NOT_FOUND else AMBIGUOUS
    raise skill_interface.SkillError(code, str(exc)) from exc
  best = fits[0]
  root_t_bar = root_t_printer @ best.printer_t_bar
  logging.info(
    "door at %.2f deg, bar at %s, score %.3f",
    best.theta,
    np.round(root_t_bar[:3, 3], 4).tolist(),
    best.score,
  )
  return pb.LocateDoorHandleResult(
    theta_deg=best.theta,
    door_hinge_rad=door.theta_to_q(
      min(max(best.theta, 0.0), door.THETA_MAX_WIDE_DEG),
      q_lower=door.Q_LOWER_WIDE,
    ),
    crank_pivot_rad=best.bar_turn,
    root_t_bar=proto_conversion.pose_to_proto(
      data_types.Pose3.from_matrix4x4(root_t_bar)
    ),
    score=best.score,
    coverage=best.coverage,
    residual_rms_mm=best.agreement.rms * 1e3,
    num_points=best.points,
    radial_error_mm=best.radial_error * 1e3,
    height_error_mm=best.height_error * 1e3,
    second_score=fits[1].score if len(fits) > 1 else 0.0,
  )


class LocateDoorHandle(skill_interface.Skill):
  """The camera is a ResolvedDependency parameter, not an equipment slot."""

  def get_footprint(self, request, context) -> footprint_pb2.Footprint:
    return footprint_pb2.Footprint(lock_the_universe=False)

  def preview(self, request, context):
    raise NotImplementedError("Locating the handle needs a live depth image")

  def execute(
    self,
    request: skill_interface.ExecuteRequest[pb.LocateDoorHandleParams],
    context: skill_interface.ExecuteContext,
  ) -> pb.LocateDoorHandleResult:
    params = request.params
    if not params.printer.ByteSize():
      raise _invalid("printer is required")
    search_from_proto(params)
    try:
      root = object_world_refs_pb2.TransformNodeReference(id="root")
      root_t_printer = context.object_world.get_transform(
        node_a=root, node_b=params.printer
      ).matrix4x4()
    except Exception as exc:  # pylint: disable=broad-exception-caught
      raise _invalid(f"cannot find the printer in the world: {exc}") from exc
    image = depth_capture.capture(
      params.camera, params.depth_sensor or "depth", context.object_world
    )
    return locate(image, root_t_printer, params)
