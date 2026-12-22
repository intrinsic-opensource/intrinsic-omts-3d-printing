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

"""Skill: which known part stands on the printer's bed, and its pose.

Read-only: it captures one depth frame and never moves a robot or writes the
world. The maths is in skills/perception/known_part_pose.py.
"""

import logging
import math
import os

import numpy as np
from intrinsic.math.python import data_types, proto_conversion
from intrinsic.skills.proto import footprint_pb2
from intrinsic.skills.python import skill_interface
from intrinsic.world.proto import object_world_refs_pb2

from skills.perception import depth_capture
from skills.perception import known_part_pose as kp
from skills.perception import locate_known_part_pb2 as pb

INVALID_INPUT = 2001
CAPTURE_FAILED = 2002
PLANE_NOT_SEEN = 2003
NO_OBJECT = 2004
NO_FIT = 2005
AMBIGUOUS = 2006
SEVERAL_OBJECTS = 2007
_CODES = {
  kp.Failure.PLANE_NOT_SEEN: PLANE_NOT_SEEN,
  kp.Failure.NO_OBJECT: NO_OBJECT,
  kp.Failure.NO_FIT: NO_FIT,
  kp.Failure.AMBIGUOUS: AMBIGUOUS,
  kp.Failure.SEVERAL_OBJECTS: SEVERAL_OBJECTS,
}
# bundled_mesh name -> file, relative to the repository root (runfiles).
BUNDLED_MESHES = {"test_benchy": "models/test_benchy/test_benchy.stl"}
_ROOT = os.path.dirname(
  os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
)


def _matrix(pose_proto) -> np.ndarray:
  return proto_conversion.pose_from_proto(pose_proto).matrix4x4()


def _pose_proto(matrix: np.ndarray):
  return proto_conversion.pose_to_proto(data_types.Pose3.from_matrix4x4(matrix))


def _invalid(message: str):
  return skill_interface.SkillError(INVALID_INPUT, message)


def _number(value: float, default: float, name: str, upper=math.inf) -> float:
  """value, or default for 0; INVALID_INPUT if negative, NaN or too large."""
  if not math.isfinite(value) or value < 0 or value > upper:
    raise _invalid(f"{name} must be in [0, {upper}], got {value}")
  return value or default


def _rotation(q) -> np.ndarray:
  v = np.array([q.x, q.y, q.z, q.w], dtype=np.float64)
  n = np.linalg.norm(v)
  if not np.isfinite(n) or n < 1e-6:
    raise _invalid("a rest quaternion is zero or not finite")
  x, y, z, w = v / n
  return np.array(
    [
      [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
  )


def part_from_proto(c: pb.KnownPart) -> kp.Part:
  """The candidate, or INVALID_INPUT."""
  if not c.name:
    raise _invalid("every candidate needs a name")
  rests = tuple(_rotation(q) for q in c.rests) or (np.eye(3),)
  kind = c.WhichOneof("geometry")
  if c.yaw_symmetry < 0:
    raise _invalid(f"{c.name}: yaw_symmetry must be >= 0")
  if kind == "box_size_m":
    size = (c.box_size_m.x, c.box_size_m.y, c.box_size_m.z)
    if not all(math.isfinite(s) and 0.002 <= s <= 0.5 for s in size):
      raise _invalid(f"{c.name}: box_size_m must be 0.002 to 0.5 m, got {size}")
    part = kp.box_part(c.name, size, rests)
  elif kind in ("bundled_mesh", "mesh"):
    try:
      if kind == "mesh":
        vertices = np.asarray(c.mesh.vertices, np.float64).reshape(-1, 3)
        faces = np.asarray(c.mesh.faces, np.int64).reshape(-1, 3)
        if faces.size and (faces.min() < 0 or faces.max() >= len(vertices)):
          raise ValueError("a face refers to a missing vertex")
        triangles = vertices[faces]
      else:
        if c.bundled_mesh not in BUNDLED_MESHES:
          raise ValueError(
            f"no bundled mesh {c.bundled_mesh!r} (has {sorted(BUNDLED_MESHES)})"
          )
        path = os.path.join(_ROOT, BUNDLED_MESHES[c.bundled_mesh])
        with open(path, "rb") as f:
          triangles = kp.stl_triangles(f.read())
      kp.check_triangles(triangles)
    except (ValueError, OSError) as exc:
      raise _invalid(f"{c.name}: {exc}") from exc
    part = kp.Part(c.name, triangles, rests, 1)
  else:
    raise _invalid(f"{c.name}: no geometry")
  if c.yaw_symmetry:
    part = kp.Part(part.name, part.triangles, part.rests, c.yaw_symmetry)
  return part


def search_from_proto(
  params: pb.LocateKnownPartParams, root_t_plane: np.ndarray
) -> kp.Search:
  """The search, or INVALID_INPUT."""
  plane = params.plane
  if params.ignore_rows_from < 0:
    raise _invalid("ignore_rows_from must be >= 0")
  if plane.half_extent_x_m <= 0 or plane.half_extent_y_m <= 0:
    raise _invalid("plane.half_extent_x_m and half_extent_y_m are required")
  for name in ("half_extent_x_m", "half_extent_y_m"):
    _number(getattr(plane, name), 0, f"plane.{name}", 0.5)
  low = _number(plane.min_height_m, 0.004, "plane.min_height_m", 0.05)
  high = _number(plane.max_height_m, 0.12, "plane.max_height_m", 0.5)
  if low >= high:
    raise _invalid("plane.min_height_m must be below plane.max_height_m")
  values = dict(
    half_x=plane.half_extent_x_m,
    half_y=plane.half_extent_y_m,
    min_height=low,
    max_height=high,
    max_standoff=_number(
      plane.max_standoff_m, 0.004, "plane.max_standoff_m", 0.02
    ),
    min_score=_number(params.min_score, 0.85, "min_score", 1.0),
    min_margin=_number(params.min_margin, 0.1, "min_margin", 1.0),
    min_coverage=_number(params.min_coverage, 0.4, "min_coverage", 1.0),
  )
  if params.HasField("prior"):
    prior = params.prior
    radius = _number(prior.radius_m, 0, "prior.radius_m", 1.0)
    if radius <= 0:
      raise _invalid("prior.radius_m is required with a prior")
    tol = _number(prior.yaw_tolerance_deg, 0, "prior.yaw_tolerance_deg", 180)
    plane_t_prior = np.linalg.inv(root_t_plane) @ _matrix(prior.root_t_object)
    values.update(
      prior_xy=(float(plane_t_prior[0, 3]), float(plane_t_prior[1, 3])),
      prior_radius=radius,
      prior_yaw=math.atan2(plane_t_prior[1, 0], plane_t_prior[0, 0]),
      prior_yaw_tolerance=math.radians(tol),
    )
  return kp.Search(**values)


def _fit_proto(fit: kp.Fit, root_t_plane) -> pb.PartFit:
  return pb.PartFit(
    name=fit.name,
    root_t_object=_pose_proto(root_t_plane @ fit.plane_t_part),
    score=fit.score,
    coverage=fit.agreement.coverage,
    explained_fraction=fit.agreement.explained,
    residual_rms_mm=fit.agreement.rms * 1e3,
    standoff_mm=fit.standoff * 1e3,
  )


def locate(
  image: depth_capture.DepthImage,
  root_t_plane: np.ndarray,
  params: pb.LocateKnownPartParams,
) -> pb.LocateKnownPartResult:
  """The skill without the camera and the world: testable offline."""
  if not params.candidates:
    raise _invalid("candidates are required")
  parts = [part_from_proto(c) for c in params.candidates]
  names = [p.name for p in parts]
  if len(set(names)) != len(names):
    raise _invalid(f"candidate names must differ: {names}")
  search = search_from_proto(params, root_t_plane)
  image = depth_capture.without_rows(image, params.ignore_rows_from)
  plane_t_camera = np.linalg.inv(root_t_plane) @ image.root_t_camera
  try:
    found = kp.locate(image.depth, image.k, plane_t_camera, parts, search)
  except kp.LocateError as exc:
    logging.error("locate_known_part: %s", exc)
    raise skill_interface.SkillError(_CODES[exc.failure], str(exc)) from exc
  best = found.best
  ids = {c.name: c.scene_object for c in params.candidates}
  result = pb.LocateKnownPartResult(
    name=best.name,
    scene_object=ids[best.name],
    root_t_object=_pose_proto(root_t_plane @ best.plane_t_part),
    score=best.score,
    margin=best.score - (found.fits[1].score if len(found.fits) > 1 else 0.0),
    num_points=found.points,
    residual_rms_mm=best.agreement.rms * 1e3,
    explained_fraction=best.agreement.explained,
    coverage=best.agreement.coverage,
    plane_offset_mm=found.plane_offset * 1e3,
    plane_tilt_deg=math.degrees(found.plane_tilt),
    depth_noise_mm=found.depth_sigma * 1e3,
  )
  result.candidates.extend(_fit_proto(f, root_t_plane) for f in found.fits)
  logging.info(
    "found %s at %s, yaw %.1f deg, score %.3f (next %.3f), plane %.1f mm",
    best.name,
    np.round((root_t_plane @ best.plane_t_part)[:3, 3], 4).tolist(),
    math.degrees(best.yaw),
    best.score,
    best.score - result.margin,
    result.plane_offset_mm,
  )
  return result


def _root_t(world, reference) -> np.ndarray:
  """The node's pose in root; the root itself if unset."""
  if not reference.ByteSize():
    return np.eye(4)
  try:
    root = object_world_refs_pb2.TransformNodeReference(id="root")
    return world.get_transform(node_a=root, node_b=reference).matrix4x4()
  except Exception as exc:  # pylint: disable=broad-exception-caught
    raise _invalid(f"cannot find plane.reference in the world: {exc}") from exc


class LocateKnownPart(skill_interface.Skill):
  """The camera is a ResolvedDependency parameter, not an equipment slot."""

  def get_footprint(self, request, context) -> footprint_pb2.Footprint:
    return footprint_pb2.Footprint(lock_the_universe=False)

  def preview(self, request, context):
    raise NotImplementedError("Locating a part needs a live depth image")

  def execute(
    self,
    request: skill_interface.ExecuteRequest[pb.LocateKnownPartParams],
    context: skill_interface.ExecuteContext,
  ) -> pb.LocateKnownPartResult:
    params = request.params
    if not params.plane.HasField("reference_t_plane"):
      raise _invalid("plane.reference_t_plane is required")
    root_t_plane = _root_t(context.object_world, params.plane.reference)
    root_t_plane = root_t_plane @ _matrix(params.plane.reference_t_plane)
    # Checked before the capture, so a bad call fails fast.
    for c in params.candidates:
      part_from_proto(c)
    search_from_proto(params, root_t_plane)
    image = depth_capture.capture(
      params.camera, params.depth_sensor or "depth", context.object_world
    )
    return locate(image, root_t_plane, params)
