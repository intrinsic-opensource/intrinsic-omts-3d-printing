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

"""Checks of the RealSense D415 wiring of perception_check_solution.

The camera's sensor ids (rgb 1, depth 2, ir_left 3, ir_right 4) are the ids
the device SDF's MultiCameraPlugin gives its sensors, as for Intrinsic's Orbbec
(rgb 1, ir_left 2, ir_right 3, depth 4). The pose estimator's sensor_routing names
them, so it must follow the SDF, and the asset ids in the manifests, the BUILD
files and the root BUILD must agree.
"""

import math
import pathlib
import re
import xml.etree.ElementTree as ET

from absl.testing import absltest
from google.protobuf import any_pb2, text_format
from intrinsic.perception.proto.v1 import camera_config_pb2
from intrinsic_perception.intrinsic.perception.service.nvidia_pose_estimator.proto import (
  nvidia_service_config_pb2,
)

from tests.unit import root_build

_D415 = pathlib.Path("models/realsense_d415")
_CHECK = pathlib.Path("configs/perception_check")
_REBOT = pathlib.Path("configs/rebot")
_ESTIMATOR = "nvidia_pose_estimator_config.textproto"


def _manifest_id(path: pathlib.Path) -> str:
  text = path.read_text(encoding="utf-8")
  match = re.search(r'id\s*\{\s*package:\s*"([^"]+)"\s*name:\s*"([^"]+)"', text)
  return f"{match.group(1)}.{match.group(2)}"


def _estimator_config(path: pathlib.Path):
  any_msg = any_pb2.Any()
  text_format.Parse(path.read_text(encoding="utf-8"), any_msg)
  config = nvidia_service_config_pb2.NvidiaPoseEstimatorServiceConfig()
  assert any_msg.Unpack(config)
  return config


def _sdf_sensors() -> dict[str, tuple[str, str]]:
  """Sensor id -> (name, type), as the SDF's MultiCameraPlugin assigns them.

  The id comes from the plugin's <sensor><id>, the type from the link's
  <sensor> of the same name, so reordering the link's sensors changes nothing.
  """
  root = ET.parse(_D415 / "realsense_d415.sdf").getroot()
  types = {s.get("name"): s.get("type") for s in root.iter("sensor")}
  plugin = next(
    p for p in root.iter("plugin") if "MultiCameraPlugin" in p.get("name", "")
  )
  return {
    s.findtext("id").strip(): (
      s.findtext("name").strip(),
      types[s.findtext("name").strip()],
    )
    for s in plugin.findall("sensor")
  }


class RealsenseSdfTest(absltest.TestCase):
  def test_sensor_ids_are_the_adapters(self):
    self.assertEqual(
      _sdf_sensors(),
      {
        "1": ("rgb", "camera"),
        "2": ("depth", "depth_camera"),
        "3": ("ir_left", "camera"),
        "4": ("ir_right", "camera"),
      },
    )

  def test_estimator_routing_names_sensors_of_the_sdf(self):
    sensors = _sdf_sensors()
    routing = _estimator_config(_CHECK / _ESTIMATOR).sensor_routing
    self.assertEqual(sensors[routing.detection_sensor][1], "camera")
    self.assertEqual(sensors[routing.detection_sensor][0], "rgb")
    self.assertGreaterEqual(len(routing.stereo_sensors), 2)
    self.assertEqual(
      [sensors[s][0] for s in routing.stereo_sensors], ["ir_left", "ir_right"]
    )
    if routing.HasField("hardware_depth_sensor"):
      self.assertEqual(sensors[routing.hardware_depth_sensor][0], "depth")


class EstimatorConfigsTest(absltest.TestCase):
  def test_the_realsense_config_overrides_and_is_not_a_copy(self):
    # The service merges it over the default config, so it carries only what
    # differs; a full copy would go stale at the next intrinsic-core bump. The
    # dependency fields are the exception: the platform resolves them from the
    # instance's own config, so they must be set here (as in git e40748c).
    config = _estimator_config(_CHECK / _ESTIMATOR)
    fields = {f.name for f, _ in config.ListFields()}
    self.assertEqual(
      fields,
      {
        "intrinsic_runtime",
        "foundationpose_model",
        "foundationstereo_model",
        "sam3_model",
        "foundation_pose",
        "sensor_routing",
      },
    )

  def test_the_realsense_config_names_the_rebot_configs_dependencies(self):
    check = _estimator_config(_CHECK / _ESTIMATOR)
    rebot = _estimator_config(_REBOT / _ESTIMATOR)
    for field in (
      "intrinsic_runtime",
      "foundationpose_model",
      "foundationstereo_model",
      "sam3_model",
    ):
      with self.subTest(field=field):
        self.assertTrue(getattr(check, field).name)
        self.assertEqual(getattr(check, field), getattr(rebot, field))

  def test_rebot_config_has_the_orbbecs_ids(self):
    # perception_check_solution --//:camera=orbbec uses it (root BUILD).
    routing = _estimator_config(_REBOT / _ESTIMATOR).sensor_routing
    self.assertEqual(routing.detection_sensor, "1")
    self.assertEqual(list(routing.stereo_sensors), ["2", "3"])

  def test_the_camera_flag_selects_the_estimator_config(self):
    self.assertEqual(
      root_build.select_branches(
        "intrinsic_asset_instance",
        "perception_check_pose_estimator_service",
        "service_config",
      ),
      {
        ":camera_realsense": f"//configs:perception_check/{_ESTIMATOR}",
        "//conditions:default": f"//configs:rebot/{_ESTIMATOR}",
      },
    )


class RealsenseAssetIdsTest(absltest.TestCase):
  def test_hardware_device_graph_uses_the_data_and_scene_object_ids(self):
    device = (
      _D415 / "realsense_d415_hardware_device_manifest.textproto"
    ).read_text(encoding="utf-8")
    self.assertIn(
      f'asset: "{_manifest_id(_D415 / "realsense_d415_data_manifest.textproto")}"',
      device,
    )
    self.assertIn(
      f'asset: "{_manifest_id(_D415 / "realsense_d415_scene_object_manifest.textproto")}"',
      device,
    )

  def test_root_build_instances_use_the_manifest_ids(self):
    camera = root_build.block(
      "intrinsic_asset_instance", "realsense_perception_camera"
    )
    self.assertIn(
      f'asset = "{_manifest_id(_D415 / "realsense_d415_hardware_device_manifest.textproto")}"',
      camera,
    )
    driver = root_build.block(
      "intrinsic_asset_instance", "realsense_driver_instance"
    )
    driver_id = _manifest_id(
      pathlib.Path("configs/common/realsense_driver_manifest.textproto")
    )
    self.assertIn(
      f'asset = "{driver_id}"',
      driver,
      "the root BUILD's driver instance and configs/common/"
      "realsense_driver_manifest.textproto name different assets",
    )

  def test_the_device_config_parses_and_the_camera_instance_uses_it(self):
    any_msg = any_pb2.Any()
    text_format.Parse(
      (_CHECK / "realsense_device_config.textproto").read_text(
        encoding="utf-8"
      ),
      any_msg,
    )
    config = camera_config_pb2.CameraConfig()
    self.assertTrue(any_msg.Unpack(config))
    self.assertEqual(config.identifier.ros.driver_type, "realsense")
    self.assertTrue(config.identifier.ros.device_id)
    camera = root_build.block(
      "intrinsic_asset_instance", "realsense_perception_camera"
    )
    self.assertIn("perception_check/realsense_device_config.textproto", camera)

  def test_the_camera_instance_is_perception_camera_for_both_cameras(self):
    names = {
      root_build.block("intrinsic_asset_instance", n).count(
        'instance_name = "perception_camera"'
      )
      for n in ("realsense_perception_camera", "orbbec_perception_camera")
    }
    self.assertEqual(names, {1})


class WristCameraTest(absltest.TestCase):
  """//:rebot_solution with --//:camera=realsense: the D415 on the wrist."""

  _ON = frozenset({":camera_realsense"})
  _SKILLS = (
    "//skills/perception:locate_door_handle_skill",
    "//skills/perception:locate_known_part_skill",
  )

  def test_the_flag_swaps_the_orbbec_for_the_wrist_camera(self):
    on = root_build.solution_instance_names("rebot_solution", self._ON)
    off = root_build.solution_instance_names("rebot_solution")
    self.assertContainsSubset({"wrist_camera", "wrist_camera_mount"}, on)
    self.assertNotIn("orbbec_camera", on)
    self.assertIn("orbbec_camera", off)
    self.assertNoCommonElements({"wrist_camera", "wrist_camera_mount"}, off)

  def test_the_depth_skills_come_only_with_the_wrist_camera(self):
    on = root_build.solution_list("rebot_solution", "assets", self._ON)
    off = root_build.solution_list("rebot_solution", "assets")
    for skill in self._SKILLS:
      self.assertIn(skill, on)
      self.assertNotIn(skill, off)

  def test_the_wrist_camera_instance_is_the_d415(self):
    camera = root_build.block("intrinsic_asset_instance", "wrist_camera")
    device = _manifest_id(
      _D415 / "realsense_d415_hardware_device_manifest.textproto"
    )
    self.assertIn(f'asset = "{device}"', camera)
    self.assertIn('instance_name = "wrist_camera"', camera)

  def test_the_mount_pose_tilts_the_optical_axis_30_7_deg(self):
    # flange frame: x up on the camera's side, z the tool axis. The colour
    # optical axis leans 30.7 deg from z toward -x; camera x is flange +y.
    text = (_REBOT / "wrist_camera_d415.updates.pbtxt").read_text(
      encoding="utf-8"
    )
    block = text[text.index('object_name: "wrist_camera" } }') :]
    pos = re.search(
      r"position \{ x: (\S+) y: (\S+) z: (\S+) \}", block
    ).groups()
    x, y, z, w = map(
      float,
      re.search(
        r"orientation \{ x: (\S+) y: (\S+) z: (\S+) w: (\S+) \}", block
      ).groups(),
    )
    self.assertAlmostEqual(x * x + y * y + z * z + w * w, 1.0, places=5)
    axis_z = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
    axis_x = (1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y))
    tilt = math.radians(30.7)
    for got, want in zip(
      axis_z, (-math.sin(tilt), 0.0, math.cos(tilt)), strict=True
    ):
      self.assertAlmostEqual(got, want, places=4)
    for got, want in zip(axis_x, (0.0, 1.0, 0.0), strict=True):
      self.assertAlmostEqual(got, want, places=4)
    self.assertEqual(
      tuple(map(float, pos)), (0.1027, -0.0322, 0.038), "geometry study"
    )


class DriverFlagTest(absltest.TestCase):
  def test_driver_without_the_realsense_camera_fails_analysis(self):
    # Both selects that use the driver flag list the valid combinations only:
    # with no default branch, the invalid one fails analysis.
    selects = root_build.selects_with_no_match_error(
      "_REALSENSE_DRIVER_NEEDS_CAMERA"
    )
    self.assertLen(selects, 2)
    for keys in selects:
      self.assertIn(":camera_realsense_with_driver", keys)
      self.assertNotIn("//conditions:default", keys)


if __name__ == "__main__":
  absltest.main()
