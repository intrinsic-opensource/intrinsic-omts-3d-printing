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

"""Tests for register_box, estimate_box (main), capture_camera, run_state and
calibration_to_scene."""

import io
import json
import os
import re
from contextlib import redirect_stderr, redirect_stdout
from unittest import mock

import numpy as np
from absl.testing import absltest
from intrinsic.executive.proto import run_metadata_pb2
from intrinsic.solutions import behavior_tree, deployments
from PIL import Image

from research.tools import (
  box_pose,
  calibration_to_scene,
  capture_camera,
  estimate_box,
  register_box,
  run_state,
)
from tests.unit import synthetic_depth as sd

_STATE = run_metadata_pb2.RunMetadata


def _solution(state=_STATE.SUCCEEDED, already_registered=False):
  solution = mock.MagicMock()
  solution.executive.operation.metadata.operation_state = state
  result = solution.executive.operation.blackboard.get_value.return_value
  result.already_registered = already_registered
  return solution


class RunStateTest(absltest.TestCase):
  def test_canceled_and_suspended_are_reported(self):
    for state, name in (
      (_STATE.CANCELED, "CANCELED"),
      (_STATE.SUSPENDED, "SUSPENDED"),
    ):
      self.assertEqual(run_state.unfinished_reason(_solution(state)), name)

  def test_a_finished_run_is_not(self):
    self.assertIsNone(run_state.unfinished_reason(_solution(_STATE.SUCCEEDED)))


class RegisterBoxDescribeTest(absltest.TestCase):
  def test_registered_now(self):
    message, warning = register_box.describe(
      False, "ai.omts.x", "ai.omts.e", False
    )
    self.assertEqual(message, "registered ai.omts.e for ai.omts.x")
    self.assertFalse(warning)

  def test_already_registered_default_id_is_this_objects_own(self):
    message, warning = register_box.describe(
      True, "ai.omts.x", "ai.omts.e", False
    )
    self.assertIn("already registered for ai.omts.x", message)
    self.assertFalse(warning)

  def test_an_explicit_id_that_exists_warns(self):
    message, warning = register_box.describe(
      True, "ai.omts.x", "ai.omts.e", True
    )
    self.assertTrue(warning)
    self.assertIn("nothing changed", message)
    self.assertIn("which object it was made for", message)

  def test_an_unreadable_result_is_a_warning(self):
    self.assertTrue(register_box.describe(None, "a.x", "a.e", False)[1])


class MainTestCase(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.solution = _solution()
    self.enter_context(
      mock.patch.object(deployments, "connect", return_value=self.solution)
    )
    # The mocked skills are not behavior-tree actions.
    for name in ("Task", "Sequence", "BehaviorTree"):
      self.enter_context(mock.patch.object(behavior_tree, name))

  def run_main(self, module, *argv):
    out, err = io.StringIO(), io.StringIO()
    with redirect_stdout(out), redirect_stderr(err):
      code = module.main(list(argv))
    return code, out.getvalue(), err.getvalue()


class RegisterBoxMainTest(MainTestCase):
  def _register_kwargs(self):
    return self.solution.skills.ai.omts.register_pose_estimator.call_args.kwargs

  def test_the_default_estimator_is_per_object(self):
    code, out, _ = self.run_main(
      register_box, "--scene_object", "ai.intrinsic.test_cuboid_40x40x40"
    )
    self.assertEqual(code, 0)
    self.assertEqual(
      self._register_kwargs()["pose_estimator"].name,
      "test_cuboid_40x40x40_estimator",
    )
    self.assertIn("registered ai.omts.test_cuboid_40x40x40_estimator", out)

  def test_two_objects_do_not_share_an_estimator(self):
    self.run_main(
      register_box, "--scene_object", "ai.omts.perception_box_140x90x50"
    )
    first = self._register_kwargs()["pose_estimator"].name
    self.run_main(
      register_box, "--scene_object", "ai.intrinsic.test_cuboid_40x40x40"
    )
    self.assertNotEqual(first, self._register_kwargs()["pose_estimator"].name)

  def test_a_bare_estimator_name_shows_the_qualified_form(self):
    code, _, err = self.run_main(
      register_box, "--pose_estimator", "test_benchy_estimator"
    )
    self.assertEqual(code, 2)
    self.assertIn("--pose_estimator ai.omts.test_benchy_estimator", err)
    self.solution.skills.ai.omts.register_pose_estimator.assert_not_called()

  def test_already_registered_says_so_instead_of_registered(self):
    self.solution.executive.operation.blackboard.get_value.return_value.already_registered = True
    code, out, err = self.run_main(register_box)
    self.assertEqual(code, 0)
    self.assertIn("already registered", out)
    self.assertNotIn(
      "registered ai.omts", out.replace("already registered", "")
    )

  def test_a_canceled_operation_exits_non_zero(self):
    self.solution.executive.operation.metadata.operation_state = _STATE.CANCELED
    code, out, err = self.run_main(register_box)
    self.assertEqual(code, 1)
    self.assertIn("CANCELED", err)
    self.assertEqual(out, "")

  def test_a_suspended_operation_exits_non_zero(self):
    self.solution.executive.operation.metadata.operation_state = (
      _STATE.SUSPENDED
    )
    self.assertEqual(self.run_main(register_box)[0], 1)


class EstimateBoxMainTest(MainTestCase):
  def setUp(self):
    super().setUp()
    pose = self.solution.world.get_transform.return_value
    pose.translation = [0.0, 0.1, 0.5]
    q = pose.rotation.quaternion
    q.x, q.y, q.z, q.w = 0.0, 0.0, 0.0, 1.0
    self.dir = self.create_tempdir().full_path

  def test_zero_repeats_is_refused_before_connecting(self):
    with mock.patch.object(deployments, "connect") as connect:
      code, _, err = self.run_main(
        estimate_box,
        "--repeats",
        "0",
        "--json",
        os.path.join(self.dir, "a.json"),
      )
    self.assertEqual(code, 2)
    self.assertIn("--repeats must be at least 1", err)
    connect.assert_not_called()

  def test_a_size_is_needed_for_an_object_without_one_in_its_name(self):
    code, _, err = self.run_main(
      estimate_box, "--scene_object", "ai.intrinsic.test_benchy"
    )
    self.assertEqual(code, 2)
    self.assertIn("--size is needed", err)

  def test_a_bad_size_is_refused_before_any_run(self):
    code, _, err = self.run_main(estimate_box, "--size", "1,2")
    self.assertEqual(code, 2)
    self.solution.executive.run.assert_not_called()

  def test_a_canceled_run_reports_no_pose_and_fails(self):
    self.solution.executive.operation.metadata.operation_state = _STATE.CANCELED
    out_json = os.path.join(self.dir, "pose.json")
    code, out, err = self.run_main(estimate_box, "--json", out_json)
    self.assertEqual(code, 1)
    self.assertIn("CANCELED", err)
    self.assertNotIn("centre", out)
    self.assertFalse(os.path.exists(out_json))

  def test_the_estimator_follows_the_scene_object(self):
    self.run_main(
      estimate_box, "--scene_object", "ai.intrinsic.test_cuboid_40x40x40"
    )
    kwargs = self.solution.skills.ai.intrinsic.estimate_pose_multi_view.call_args.kwargs
    self.assertEqual(
      kwargs["pose_estimator"].id, "test_cuboid_40x40x40_estimator"
    )
    self.assertEqual(kwargs["pose_estimator"].package, "ai.omts")

  def test_a_bare_estimator_name_shows_the_qualified_form(self):
    code, _, err = self.run_main(
      estimate_box,
      "--object",
      "test_benchy",
      "--scene_object",
      "ai.intrinsic.test_benchy",
      "--size",
      "0.0595,0.031,0.048",
      "--estimator",
      "test_benchy_estimator",
    )
    self.assertEqual(code, 2)
    self.assertIn("--estimator ai.omts.test_benchy_estimator", err)
    self.solution.skills.ai.intrinsic.estimate_pose_multi_view.assert_not_called()

  def test_a_qualified_estimator_is_used_as_given(self):
    self.run_main(
      estimate_box,
      "--scene_object",
      "ai.intrinsic.test_benchy",
      "--size",
      "0.0595,0.031,0.048",
      "--estimator",
      "ai.omts.test_benchy_estimator",
    )
    kwargs = self.solution.skills.ai.intrinsic.estimate_pose_multi_view.call_args.kwargs
    self.assertEqual(kwargs["pose_estimator"].package, "ai.omts")
    self.assertEqual(kwargs["pose_estimator"].id, "test_benchy_estimator")

  def test_the_sensor_ids_can_be_chosen(self):
    self.run_main(estimate_box, "--sensor_ids", "1,4")
    kwargs = self.solution.skills.ai.intrinsic.capture_images.call_args.kwargs
    self.assertEqual(kwargs["sensor_ids"], [1, 4])

  def test_repeats_print_statistics_and_write_them(self):
    out_json = os.path.join(self.dir, "pose.json")
    code, out, _ = self.run_main(
      estimate_box, "--repeats", "3", "--json", out_json
    )
    self.assertEqual(code, 0)
    self.assertEqual(self.solution.executive.run.call_count, 3)
    self.assertIn("mean of 3", out)
    self.assertIn("largest rotation", out)
    data = json.loads(open(out_json).read())
    self.assertEqual(len(data["repeats"]), 3)
    self.assertEqual(data["statistics"]["count"], 3)
    self.assertEqual(data["size"], [0.14, 0.09, 0.05])
    np.testing.assert_allclose(data["translation"], [0.0, 0.1, 0.5])
    self.assertIn("camera_azimuth_deg", data["statistics"])

  def test_the_estimate_is_composed_with_the_camera_pose(self):
    # The skill leaves the camera-frame pose under root; the camera is 1 m up,
    # turned 90 deg about z.
    obj = mock.MagicMock(name="obj")
    camera = mock.MagicMock(name="camera")
    self.solution.world.test_cuboid = obj
    self.solution.world.realsense_camera = camera

    def pose(translation, xyzw):
      p = mock.MagicMock()
      p.translation = translation
      q = p.rotation.quaternion
      q.x, q.y, q.z, q.w = xyzw
      return p

    s = 0.5**0.5
    poses = {
      id(obj): pose([0.1, 0.0, 0.5], (0.0, 0.0, 0.0, 1.0)),
      id(camera): pose([0.0, 0.0, 1.0], (0.0, 0.0, s, s)),
    }
    self.solution.world.get_transform.side_effect = lambda a, b: poses[id(b)]
    out_json = os.path.join(self.dir, "pose.json")
    code, out, _ = self.run_main(
      estimate_box,
      "--camera",
      "realsense_camera",
      "--object",
      "test_cuboid",
      "--json",
      out_json,
    )
    self.assertEqual(code, 0)
    # x of the camera is y of root: (0.1, 0, 0.5) -> (0, 0.1, 1.5).
    self.assertIn("0.0000 y +0.1000 z +1.5000", out)
    kwargs = self.solution.world.update_transform.call_args.kwargs
    self.assertIs(kwargs["node_b"], obj)
    np.testing.assert_allclose(
      list(kwargs["a_t_b"].translation), [0.0, 0.1, 1.5], atol=1e-9
    )
    data = json.loads(open(out_json).read())
    np.testing.assert_allclose(data["translation"], [0.1, 0.0, 0.5])
    np.testing.assert_allclose(
      data["root_mean_translation"], [0.0, 0.1, 1.5], atol=1e-9
    )

  def test_a_camera_at_root_prints_no_root_line(self):
    self.solution.world.get_transform.return_value.translation = [0, 0, 0]
    code, out, _ = self.run_main(estimate_box)
    self.assertEqual(code, 0)
    self.assertNotIn("root: centre", out)

  def test_with_a_calibration_the_table_heading_is_reported(self):
    forward, left, up = sd.body_axes(30.0, 0.0, 0.0)
    r = np.stack([-left, -up, forward], axis=1)
    calibration = os.path.join(self.dir, "cal.json")
    with open(calibration, "w") as f:
      json.dump(
        {
          "world_t_camera_optical": {
            "rotation_matrix": r.tolist(),
            "translation": [0, 0, 0.32],
          }
        },
        f,
      )
    out_json = os.path.join(self.dir, "pose.json")
    code, out, _ = self.run_main(
      estimate_box,
      "--calibration",
      calibration,
      "--symmetry",
      "4",
      "--json",
      out_json,
    )
    self.assertEqual(code, 0)
    self.assertIn("about the table normal", out)
    self.assertIn(
      "heading_deg", json.loads(open(out_json).read())["statistics"]
    )


class CaptureCameraTest(absltest.TestCase):
  def test_float_depth_is_metres(self):
    metres = capture_camera.depth_to_metres(np.full((2, 2), 0.5, np.float32))
    np.testing.assert_allclose(metres, 0.5)
    self.assertEqual(metres.dtype, np.float32)

  def test_uint16_depth_is_millimetres(self):
    metres = capture_camera.depth_to_metres(np.full((2, 2), 500, np.uint16))
    np.testing.assert_allclose(metres, 0.5)

  def test_other_arrays_are_not_depth(self):
    self.assertIsNone(
      capture_camera.depth_to_metres(np.zeros((2, 2, 3), np.uint8))
    )

  def test_a_uint16_depth_image_is_saved_in_both_units(self):
    out = self.create_tempdir()
    path = os.fspath(out.full_path)
    from pathlib import Path

    with redirect_stdout(io.StringIO()) as printed:
      self.assertTrue(
        capture_camera._save(
          Path(path), "depth", np.array([[0, 500], [1000, 2500]], np.uint16)
        )
      )
    saved = np.load(os.path.join(path, "depth.npy"))
    self.assertEqual(saved.dtype, np.float32)
    np.testing.assert_allclose(saved, [[0, 0.5], [1.0, 2.5]])
    png = np.array(Image.open(os.path.join(path, "depth.png")))
    np.testing.assert_array_equal(png, [[0, 500], [1000, 2500]])
    self.assertIn("read as mm", printed.getvalue())

  def test_a_colour_image_is_only_a_png(self):
    path = self.create_tempdir().full_path
    from pathlib import Path

    self.assertFalse(
      capture_camera._save(Path(path), "color", np.zeros((4, 4, 3), np.uint8))
    )
    self.assertFalse(os.path.exists(os.path.join(path, "color.npy")))

  def test_the_default_folder_is_timestamped_and_relative(self):
    import datetime

    out = capture_camera.default_out(datetime.datetime(2026, 12, 10, 11, 44, 5))
    self.assertEqual(str(out), "capture_20261210_114405")


_NUMBER = r"(-?[\d.]+)"
_POSE = re.compile(
  rf"position {{ x: {_NUMBER} y: {_NUMBER} z: {_NUMBER} }}\s*"
  rf"orientation {{ x: {_NUMBER} y: {_NUMBER} z: {_NUMBER} w: {_NUMBER} }}"
)


def _pose_in(text: str):
  """(position, quaternion xyzw) of the one pose in `text`."""
  (match,) = list(_POSE.finditer(text))
  values = [float(v) for v in match.groups()]
  return values[:3], values[3:]


def _cube40_pose():
  """The cube's pose in configs/rebot/cube40.updates.pbtxt: the
  update_transform whose node_b is test_cuboid_40x40x40."""
  text = open("configs/rebot/cube40.updates.pbtxt").read()
  blocks = [
    block
    for block in text.split("update_transform {")[1:]
    if re.search(r'node_b {[^\n]*object_name: "test_cuboid_40x40x40"', block)
  ]
  if len(blocks) != 1:
    raise AssertionError(f"{len(blocks)} cube transforms in cube40")
  return _pose_in(blocks[0].split("updates {")[0])


class CalibrationToSceneTest(absltest.TestCase):
  def _calibration(self, pitch, yaw, roll, height):
    forward, left, up = sd.body_axes(pitch, yaw, roll)
    optical = np.stack([-left, -up, forward], axis=1)
    return {
      "height_m": height,
      "pitch_below_horizontal_deg": pitch,
      "roll_deg": roll,
      "yaw_to_wall_deg": yaw,
      "world_t_camera_optical": {
        "rotation_matrix": optical.tolist(),
        "translation": [0.0, 0.0, height],
      },
    }, optical

  def _estimate(self, optical, height, position, heading, symmetry=4):
    """An estimate_box JSON for an object at a table position and heading."""
    c, s = np.cos(np.radians(heading)), np.sin(np.radians(heading))
    table_r_obj = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    cam_r_obj = optical.T @ table_r_obj
    cam_t = optical.T @ (np.asarray(position) - [0, 0, height])
    return {
      "translation": cam_t.tolist(),
      "quaternion_xyzw": list(box_pose.matrix_quaternion(cam_r_obj)),
      "size": [0.04, 0.04, 0.04],
      "symmetry": symmetry,
    }

  def test_recovers_the_camera_and_the_object(self):
    calibration, optical = self._calibration(29.6, 3.0, -1.3, 0.324)
    estimate = self._estimate(optical, 0.324, [0.4740, -0.1336, 0.0193], 137.6)
    numbers = calibration_to_scene.scene_numbers(calibration, estimate)
    cam, obj = numbers["camera"], numbers["object"]
    self.assertEqual(cam["height_m"], 0.324)
    self.assertEqual(cam["pitch_below_horizontal_deg"], 29.6)
    self.assertEqual(cam["roll_deg"], -1.3)
    self.assertEqual(cam["heading_deg"], 3.0)
    self.assertAlmostEqual(obj["offset_x_m"], 0.4740, places=6)
    self.assertAlmostEqual(obj["offset_y_m"], -0.1336, places=6)
    self.assertAlmostEqual(obj["centre_height_m"], 0.0193, places=6)
    self.assertAlmostEqual(obj["heading_deg"], 47.6, places=4)  # 137.6 mod 90
    self.assertAlmostEqual(obj["tilt_deg"], 0.0, places=3)
    self.assertAlmostEqual(obj["half_height_m"], 0.02)

  def test_symmetry_can_be_overridden(self):
    calibration, optical = self._calibration(30.0, 0.0, 0.0, 0.3)
    estimate = self._estimate(optical, 0.3, [0.3, 0.0, 0.02], 137.0, symmetry=1)
    self.assertAlmostEqual(
      calibration_to_scene.scene_numbers(calibration, estimate)["object"][
        "heading_deg"
      ],
      137.0,
      places=4,
    )
    self.assertAlmostEqual(
      calibration_to_scene.scene_numbers(calibration, estimate, 4)["object"][
        "heading_deg"
      ],
      47.0,
      places=4,
    )

  def test_the_snippet_places_the_object_from_the_camera_point(self):
    calibration, optical = self._calibration(29.6, 0.0, -1.3, 0.324)
    estimate = self._estimate(optical, 0.324, [0.4740, -0.1336, 0.0193], 137.6)
    text = calibration_to_scene.pbtxt_snippet(
      calibration_to_scene.scene_numbers(calibration, estimate),
      "test_cuboid_40x40x40",
      (0.1953, 0.0288),
    )
    self.assertIn("position { x: 0.6693 y: -0.1048 z: 0.0200 }", text)
    self.assertIn("height 0.3240 m, pitch 29.60 deg down", text)
    self.assertIn('object_name: "test_cuboid_40x40x40"', text)
    # The measured cube of configs/rebot/cube40.updates.pbtxt, which rounds
    # the snippet's position to 5 mm: they agree within 1 mm.
    position, orientation = _cube40_pose()
    snippet_position, snippet_orientation = _pose_in(text)
    np.testing.assert_allclose(snippet_position, position, atol=0.001)
    np.testing.assert_allclose(snippet_orientation, orientation, atol=1e-4)

  def test_without_an_estimate_only_the_camera_is_printed(self):
    calibration, _ = self._calibration(30.0, 0.0, 0.0, 0.3)
    text = calibration_to_scene.pbtxt_snippet(
      calibration_to_scene.scene_numbers(calibration), "cube"
    )
    self.assertNotIn("update_transform", text)
    self.assertIn("pitch 30.00", text)

  def test_main_reads_the_files(self):
    calibration, optical = self._calibration(30.0, 0.0, 0.0, 0.3)
    estimate = self._estimate(optical, 0.3, [0.3, 0.0, 0.02], 10.0)
    d = self.create_tempdir().full_path
    for name, data in (("c.json", calibration), ("e.json", estimate)):
      with open(os.path.join(d, name), "w") as f:
        json.dump(data, f)
    out = io.StringIO()
    with redirect_stdout(out):
      code = calibration_to_scene.main(
        [os.path.join(d, "c.json"), "--estimate", os.path.join(d, "e.json")]
      )
    self.assertEqual(code, 0)
    self.assertIn("update_transform", out.getvalue())

  def test_a_wrong_file_is_an_error(self):
    d = self.create_tempdir().full_path
    with open(os.path.join(d, "c.json"), "w") as f:
      json.dump({"height_m": 1}, f)
    with redirect_stderr(io.StringIO()):
      self.assertEqual(
        calibration_to_scene.main([os.path.join(d, "c.json")]), 2
      )


if __name__ == "__main__":
  absltest.main()
