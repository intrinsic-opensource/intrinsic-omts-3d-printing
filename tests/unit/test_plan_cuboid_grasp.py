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

"""plan_cuboid_grasp against a fake world."""

import math
import types

from absl.testing import absltest
from intrinsic.math.proto import point_pb2
from intrinsic.math.python import data_types
from intrinsic.math.python import proto_conversion as conv
from intrinsic.skills.python import skill_interface

from skills.grasp import plan_cuboid_grasp as skill
from skills.grasp import plan_cuboid_grasp_pb2 as pb


def _pose(position, orientation=(0.0, 0.0, 0.0, 1.0)) -> data_types.Pose3:
  return data_types.Pose3(
    data_types.Rotation3(data_types.Quaternion(list(orientation))),
    list(position),
  )


class _Node:
  """An object or frame: a name, and for an object its frames."""

  def __init__(self, name, frames=(), **children):
    self.name = name
    self.frame_names = list(frames)
    for key, value in children.items():
      setattr(self, key, value)

  def get_frame(self, name):
    return _Node(name)


class _World:
  """The few calls the skill makes. `poses` maps a node name to its pose in the
  parent, which `get_transform` returns."""

  def __init__(self, poses, **objects):
    self._objects = objects
    self.poses = poses
    self.created = []
    self.updated = []

  def __getattr__(self, name):
    try:
      return self.__dict__["_objects"][name]
    except KeyError as exc:
      raise AttributeError(name) from exc

  def get_transform(self, node_a, node_b):
    del node_a
    return self.poses.get(node_b.name)

  def update_transform(self, **kwargs):
    self.updated.append(kwargs)

  def create_frame(self, **kwargs):
    self.created.append(kwargs)


def _world(camera_offset=(0.1, 0.2, 1.5), root_frames=(), tool=None):
  root = _Node("root", frames=root_frames)
  camera = _Node("orbbec_camera", sensor=_Node("sensor"))
  gripper = _Node("gripper", tool_frame=_Node("tool_frame"))
  part = _Node("rebot_printed_part")
  poses = {"sensor": _pose(camera_offset)}
  if tool is not None:
    poses["tool_frame"] = tool
  return _World(
    poses,
    root=root,
    orbbec_camera=camera,
    gripper=gripper,
    rebot_printed_part=part,
  )


def _point(x, y, z) -> point_pb2.Point:
  return point_pb2.Point(x=x, y=y, z=z)


def _params(**overrides) -> pb.PlanCuboidGraspParams:
  values = dict(
    camera_t_target=conv.pose_to_proto(_pose((0.0, 0.0, 0.0))),
    camera_name="orbbec_camera",
    parent_object="root",
    pregrasp_frame_name="pre_grasp",
    grasp_frame_name="grasp",
    tool_object_name="gripper",
    tool_frame_name="tool_frame",
    target_scene_object_id="ai.intrinsic.rebot_printed_part",
    approach_offset_z=0.08,
    min_safe_z=0.0,
  )
  values.update(overrides)
  return pb.PlanCuboidGraspParams(**values)


def _run(world, params):
  context = types.SimpleNamespace(object_world=world)
  request = types.SimpleNamespace(params=params)
  return skill.PlanCuboidGrasp().execute(request, context)


def _error_code(world, params) -> int:
  try:
    _run(world, params)
  except skill_interface.SkillError as exc:
    return exc.status_code[1]
  raise AssertionError("expected a SkillError")


class PlanCuboidGraspTest(absltest.TestCase):
  def test_the_estimate_is_composed_with_the_camera_pose(self):
    world = _world(camera_offset=(0.1, 0.2, 1.5))
    result = _run(
      world,
      _params(camera_t_target=conv.pose_to_proto(_pose((0.0, 0.0, -1.0)))),
    )
    target = conv.pose_from_proto(result.parent_t_target)
    self.assertSequenceAlmostEqual(list(target.translation), [0.1, 0.2, 0.5])
    # The part's object is moved there, in the parent's frame.
    (update,) = [
      u for u in world.updated if u["node_b"].name == "rebot_printed_part"
    ]
    self.assertEqual(update["node_a"].name, "root")
    self.assertEqual(update["node_to_update"].name, "rebot_printed_part")

  def test_vertical_grasp_creates_both_frames(self):
    world = _world()
    result = _run(world, _params())
    frames = {c["frame_name"]: c["parent_t_frame"] for c in world.created}
    self.assertCountEqual(frames, ["pre_grasp", "grasp"])
    grasp = frames["grasp"].translation
    pregrasp = frames["pre_grasp"].translation
    self.assertSequenceAlmostEqual(list(grasp), [0.1, 0.2, 1.5])
    # Backed off straight up by the approach offset.
    self.assertAlmostEqual(float(pregrasp[2]), 1.58)
    self.assertSequenceAlmostEqual(list(pregrasp)[:2], [0.1, 0.2])
    self.assertSequenceAlmostEqual(
      list(conv.pose_from_proto(result.parent_t_grasp).translation), list(grasp)
    )

  def test_existing_frames_are_moved_not_created(self):
    world = _world(root_frames=["pre_grasp", "grasp"])
    _run(world, _params())
    self.assertEmpty(world.created)
    moved = {u["node_b"].name for u in world.updated}
    self.assertContainsSubset({"pre_grasp", "grasp"}, moved)

  def test_a_tilted_grasp_backs_off_along_the_approach(self):
    world = _world(camera_offset=(0.5, 0.0, 0.1))
    result = _run(
      world, _params(approach_tilt_degrees=75.0, approach_offset_z=0.06)
    )
    grasp = conv.pose_from_proto(result.parent_t_grasp).translation
    pregrasp = conv.pose_from_proto(result.parent_t_pregrasp).translation
    self.assertLess(float(pregrasp[0]), float(grasp[0]))
    self.assertGreater(float(pregrasp[2]), float(grasp[2]))

  def test_the_tools_orientation_picks_the_wrist_turn(self):
    # A part at identity has four top-down candidates a quarter turn apart; the
    # one nearest the tool's current orientation is taken.
    def grasp_rotation(tool_orientation):
      world = _world(tool=_pose((0.2, 0.0, 0.3), tool_orientation))
      result = _run(world, _params())
      return conv.pose_from_proto(result.parent_t_grasp).rotation.quaternion

    near_x = grasp_rotation((1.0, 0.0, 0.0, 0.0))
    near_y = grasp_rotation((0.0, 1.0, 0.0, 0.0))
    self.assertNotAlmostEqual(abs(near_x.x), abs(near_y.x))
    self.assertAlmostEqual(abs(near_x.x), 1.0)
    self.assertAlmostEqual(abs(near_y.y), 1.0)

  def test_publish_off_still_moves_the_part_and_checks_the_height(self):
    world = _world()
    result = _run(world, _params(publish_grasp_frames=False))
    self.assertEmpty(world.created)
    self.assertFalse(result.HasField("parent_t_grasp"))
    self.assertNotEmpty(world.updated)
    self.assertEqual(
      _error_code(
        _world(), _params(publish_grasp_frames=False, min_safe_z=9.0)
      ),
      skill.TARGET_TOO_LOW,
    )

  def test_a_part_below_the_minimum_height_writes_nothing(self):
    world = _world()
    self.assertEqual(
      _error_code(world, _params(min_safe_z=2.0)), skill.TARGET_TOO_LOW
    )
    self.assertEmpty(world.created)
    self.assertEmpty(world.updated)

  def test_a_missing_target_object_is_skipped(self):
    world = _world()
    del world._objects["rebot_printed_part"]
    _run(world, _params())
    self.assertCountEqual(
      [c["frame_name"] for c in world.created], ["pre_grasp", "grasp"]
    )

  def test_bad_parameters_are_refused(self):
    world = _world()
    self.assertEqual(
      _error_code(world, _params(approach_tilt_degrees=90.0)),
      skill.INVALID_INPUT,
    )
    self.assertEqual(
      _error_code(world, _params(yaw_symmetry_degrees=45.0)),
      skill.INVALID_INPUT,
    )
    self.assertEqual(
      _error_code(world, _params(approach_offset_z=-0.1)), skill.INVALID_INPUT
    )
    self.assertEqual(
      _error_code(world, _params(grasp_frame_name="")), skill.INVALID_INPUT
    )
    # NaN passes a plain `<` check, so each number is tested to be finite.
    nan, inf = float("nan"), float("inf")
    for overrides in (
      dict(approach_offset_z=nan),
      dict(approach_offset_z=inf),
      dict(min_safe_z=nan),
      dict(approach_tilt_degrees=nan),
    ):
      self.assertEqual(
        _error_code(world, _params(**overrides)),
        skill.INVALID_INPUT,
        overrides,
      )
    # A pose with a non-finite number cannot be built in Python, so it is set
    # on the request, as a caller could.
    for field, value in (
      ("position.x", nan),
      ("position.z", inf),
      ("orientation.x", nan),
    ):
      params = _params()
      message, name = field.split(".")
      setattr(getattr(params.camera_t_target, message), name, value)
      self.assertEqual(_error_code(world, params), skill.INVALID_INPUT, field)
    unset = _params()
    unset.ClearField("camera_t_target")
    self.assertEqual(_error_code(world, unset), skill.INVALID_INPUT)
    self.assertEmpty(world.created)

  def test_a_missing_camera_or_parent_is_an_error(self):
    self.assertEqual(
      _error_code(_world(), _params(camera_name="nope")),
      skill.MISSING_WORLD_ENTITY,
    )
    self.assertEqual(
      _error_code(_world(), _params(parent_object="nope")),
      skill.MISSING_WORLD_ENTITY,
    )

  def test_the_footprint_locks_the_world(self):
    footprint = skill.PlanCuboidGrasp().get_footprint(None, None)
    self.assertTrue(footprint.lock_the_universe)

  def test_preview_records_the_writes_and_changes_nothing(self):
    world = _world(root_frames=("grasp",))
    recorded = []
    context = types.SimpleNamespace(
      object_world=world,
      record_world_update=lambda update, elapsed, duration: recorded.append(
        update
      ),
    )
    request = types.SimpleNamespace(params=_params())
    preview = skill.PlanCuboidGrasp().preview(request, context)

    self.assertEqual(world.updated, [])
    self.assertEqual(world.created, [])
    self.assertEqual(preview, _run(_world(root_frames=("grasp",)), _params()))
    kinds = [update.WhichOneof("update") for update in recorded]
    self.assertEqual(
      kinds, ["update_transform", "create_frame", "update_transform"]
    )
    part, pregrasp, grasp = recorded
    self.assertEqual(
      part.update_transform.node_b.by_name.object.object_name,
      "rebot_printed_part",
    )
    self.assertEqual(
      part.update_transform.node_a.by_name.object.object_name, "root"
    )
    self.assertEqual(pregrasp.create_frame.new_frame_name, "pre_grasp")
    self.assertEqual(
      pregrasp.create_frame.parent_object_with_filter.reference.by_name.object_name,
      "root",
    )
    self.assertEqual(
      grasp.update_transform.node_b.by_name.frame.frame_name, "grasp"
    )
    self.assertAlmostEqual(
      grasp.update_transform.a_t_b.position.x, preview.parent_t_grasp.position.x
    )

  def _limited(self, part_at, orientation=(0.0, 0.0, 0.0, 1.0), **limits):
    """The skill run on a part at `part_at` in root (the camera at the
    origin), with `limits` set; the world it wrote to."""
    world = _world(camera_offset=(0.0, 0.0, 0.0))
    world.poses["rebot"] = _pose((0.0, 0.0, 0.0))
    world._objects["rebot"] = _Node("rebot")  # pylint: disable=protected-access
    params = _params(
      camera_t_target=conv.pose_to_proto(_pose(part_at, orientation)),
      **limits,
    )
    return world, params

  def test_a_part_inside_the_limits_is_planned(self):
    world, params = self._limited(
      (0.45, 0.30, 0.11),
      workspace_min=_point(0.25, 0.226, 0.09),
      workspace_max=_point(0.584, 0.488, 0.20),
      max_reach_m=0.55,
      reach_origin_object="rebot",
      max_tilt_degrees=10.0,
    )
    _run(world, params)
    self.assertLen(world.created, 2)

  def test_an_estimate_outside_the_limits_is_refused_before_any_write(self):
    # A quarter turn about x: still on a face, so upright.
    on_its_side = (math.sin(math.pi / 4), 0.0, 0.0, math.cos(math.pi / 4))
    tilted = (math.sin(math.radians(15)), 0.0, 0.0, math.cos(math.radians(15)))
    box = {
      "workspace_min": _point(0.25, 0.226, 0.09),
      "workspace_max": _point(0.584, 0.488, 0.20),
    }
    for name, part_at, orientation, limits, refused in (
      # The print at the back of the printer that 7e's estimator chose.
      ("behind the bed", (0.81, 0.30, 0.12), None, box, True),
      ("on the table", (0.45, 0.30, 0.02), None, box, True),
      ("in reach", (0.45, 0.30, 0.11), None, {"max_reach_m": 0.55}, False),
      ("out of reach", (0.55, 0.30, 0.11), None, {"max_reach_m": 0.55}, True),
      (
        "on a face",
        (0.45, 0.3, 0.1),
        on_its_side,
        {"max_tilt_degrees": 10.0},
        False,
      ),
      ("tilted", (0.45, 0.3, 0.1), tilted, {"max_tilt_degrees": 10.0}, True),
    ):
      with self.subTest(name):
        world, params = self._limited(
          part_at, orientation or (0.0, 0.0, 0.0, 1.0), **limits
        )
        if refused:
          self.assertEqual(_error_code(world, params), skill.TARGET_REFUSED)
          # Neither the part nor the frames moved.
          self.assertEmpty(world.created)
          self.assertEmpty(world.updated)
        else:
          _run(world, params)
          self.assertLen(world.created, 2)

  def test_reach_is_measured_from_the_origin_object(self):
    world, params = self._limited(
      (0.60, 0.0, 0.11), max_reach_m=0.55, reach_origin_object="rebot"
    )
    world.poses["rebot"] = _pose((0.10, 0.0, 0.0))
    _run(world, params)  # 0.50 m from the base, though 0.60 from root.
    self.assertLen(world.created, 2)

  def test_bad_limits_are_refused(self):
    for name, limits in (
      ("one corner", {"workspace_min": _point(0, 0, 0)}),
      (
        "corners swapped",
        {
          "workspace_min": _point(1, 1, 1),
          "workspace_max": _point(0, 0, 0),
        },
      ),
      (
        "NaN corner",
        {
          "workspace_min": _point(math.nan, 0, 0),
          "workspace_max": _point(1, 1, 1),
        },
      ),
      ("zero reach", {"max_reach_m": 0.0}),
      ("negative tilt", {"max_tilt_degrees": -1.0}),
    ):
      with self.subTest(name):
        world, params = self._limited((0.45, 0.3, 0.11), **limits)
        self.assertEqual(_error_code(world, params), skill.INVALID_INPUT)
    world, params = self._limited(
      (0.45, 0.3, 0.11), max_reach_m=0.5, reach_origin_object="nothing"
    )
    self.assertEqual(_error_code(world, params), skill.MISSING_WORLD_ENTITY)


if __name__ == "__main__":
  absltest.main()
