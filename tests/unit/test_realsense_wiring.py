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

The camera's sensor ids (rgb 1, depth 2, ir_left 3, ir_right 4) are the 1-based
positions of the sensors in the device's SDF, as for Intrinsic's Orbbec (rgb 1,
ir_left 2, ir_right 3, depth 4). The pose estimator's sensor_routing names
them, so it must follow the SDF, and the asset ids in the manifests, the BUILD
files and the root BUILD must agree.
"""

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
  """Sensor id (1-based position in the SDF) -> (name, type)."""
  root = ET.parse(_D415 / "realsense_d415.sdf").getroot()
  return {
    str(i): (s.get("name"), s.get("type"))
    for i, s in enumerate(
      (s for s in root.iter("sensor") if s.get("name")), start=1
    )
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
    # exception is the dependencies, which the platform resolves only from the
    # deployed config, not from the default merged in at startup.
    fields = {
      f.name for f, _ in _estimator_config(_CHECK / _ESTIMATOR).ListFields()
    }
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

  def test_rebot_config_has_the_orbbecs_ids(self):
    # perception_check_solution --//:camera=orbbec uses it (root BUILD).
    routing = _estimator_config(_REBOT / _ESTIMATOR).sensor_routing
    self.assertEqual(routing.detection_sensor, "1")
    self.assertEqual(list(routing.stereo_sensors), ["2", "3"])

  def test_the_camera_flag_selects_the_estimator_config(self):
    block = root_build.block(
      "intrinsic_asset_instance", "perception_check_pose_estimator_service"
    )
    self.assertRegex(
      block,
      r'":camera_realsense": "//configs:perception_check/'
      + re.escape(_ESTIMATOR)
      + r'",\s*"//conditions:default": "//configs:rebot/'
      + re.escape(_ESTIMATOR)
      + '"',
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


class DriverFlagTest(absltest.TestCase):
  def test_driver_without_the_realsense_camera_fails_analysis(self):
    # Both selects that use the driver flag list the valid combinations only.
    text = root_build.read()
    self.assertEqual(
      text.count("no_match_error = _REALSENSE_DRIVER_NEEDS_CAMERA"), 2
    )
    self.assertNotIn(
      'camera_realsense_with_driver": [":realsense_driver_asset"],\n'
      '        "//conditions:default"',
      text,
    )


if __name__ == "__main__":
  absltest.main()
