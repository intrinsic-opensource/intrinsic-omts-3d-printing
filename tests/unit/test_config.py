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

"""Unit tests for strict cell YAML configuration loading."""

import dataclasses
import pathlib
import tempfile
from unittest import mock

import yaml
from absl import app
from absl.testing import absltest
from intrinsic.executive.proto import run_metadata_pb2
from intrinsic.solutions import execution, worlds

from src import main as omts_main
from src.core.config import (
  AppConfig,
  GraspConfig,
  GripperConfig,
  SyncJointsConfig,
  load_app_config,
)
from src.core.types import GraspPlannerType, SimulationMode
from src.hardware.grasp_planners import create_grasp_planner
from src.hardware.grasping import GraspPlannerInterface


class ConfigTest(absltest.TestCase):
  def test_load_omts_app_config(self):
    config = load_app_config("configs/omts/app_config.yaml")
    self.assertIsInstance(config, AppConfig)
    self.assertEqual(config.cell_name, "omts")
    self.assertEqual(config.robot.arm_part_name, "ur_module")
    self.assertEqual(config.robot.enclosure_object_name, "enclosure")
    self.assertEqual(config.gripper.type, "robotiq")
    self.assertEqual(
      config.gripper.joint_name, "robotiq_hande_left_finger_joint"
    )
    self.assertIsNone(config.gripper.action_name)
    self.assertIsNone(config.gripper.dio_open_pin)
    self.assertIsNone(config.gripper.dio_close_pin)
    self.assertIsNone(config.gripper.dio_device_name)
    self.assertIsNone(config.gripper.dio_output_block_name)
    self.assertEqual(config.machine.enclosure_object_name, "cnc_enclosure")
    self.assertEqual(config.machine.vise_object_name, "schunk_egp_64nnb")
    self.assertEqual(config.machine.output_block_name, "standard_out")
    self.assertEqual(config.machine.input_block_name, "standard_in")
    self.assertEqual(config.frames.transit_frame, "transit")
    self.assertEqual(config.frames.preplace_vise_frame, "vise_pre_place")
    self.assertEqual(config.frames.place_vise_frame, "vise_place")
    self.assertEqual(
      config.vision.perception_service_name, "nvidia_pose_estimator_service"
    )
    self.assertEqual(
      config.vision.pose_estimator_id,
      "ai.intrinsic.raw_stock_2x3x5_estimator_text",
    )
    self.assertEqual(config.vision.sensor_ids, (1, 4))
    self.assertEqual(config.cycle.workpiece_id, "raw_stock_2x3x5")

  def test_load_lab_bb_01_app_config(self):
    config = load_app_config("configs/lab_bb_01/app_config.yaml")
    self.assertIsInstance(config, AppConfig)
    self.assertEqual(config.cell_name, "lab_bb_01")
    self.assertEqual(config.gripper.type, "robotiq")
    self.assertIsNone(config.gripper.dio_output_block_name)
    self.assertIsNone(config.machine)
    self.assertIsNone(config.frames.transit_frame)
    self.assertEqual(config.robot.enclosure_object_name, "enclosure")

  def test_rebot_cell_lists_supports_and_presses_without_force_sensing(self):
    config = load_app_config("configs/rebot/app_config.yaml")
    self.assertFalse(config.robot.force_sensing)
    self.assertIsNone(config.robot.enclosure_object_name)
    self.assertEqual(
      config.cycle.workpiece_support_objects,
      ("printer/heatbed_link", "rebot_ground"),
    )
    self.assertGreater(config.cycle.place_press_meters, 0.0)
    omts = load_app_config("configs/omts/app_config.yaml")
    self.assertTrue(omts.robot.force_sensing)
    self.assertEqual(omts.cycle.workpiece_support_objects, ())
    self.assertEqual(omts.cycle.place_press_meters, 0.0)

  def test_rebot_cell_registers_its_pose_estimator(self):
    registration = load_app_config(
      "configs/rebot/app_config.yaml"
    ).vision.registration
    assert registration is not None
    self.assertEqual(registration.train_service_name, "train_service")
    self.assertEqual(registration.text_prompt, "object on a table")
    self.assertEqual(registration.confidence_threshold, 0.25)
    # The other cells leave registration to the operator.
    self.assertIsNone(
      load_app_config("configs/omts/app_config.yaml").vision.registration
    )
    self.assertIsNone(
      load_app_config("configs/lab_bb_01/app_config.yaml").vision.registration
    )

  def test_rebot_real_arm_config(self):
    config = load_app_config("configs/rebot/app_config_real.yaml")
    self.assertEqual(config.gripper.type, "icon_jaws")
    self.assertEqual(config.gripper.icon_resource_name, "icon")
    self.assertEqual(config.gripper.close_width_m, 0.036)
    self.assertTrue(config.robot.ignore_is_settled)
    # The cube found by the wrist D415, registered before the arm moves.
    self.assertEqual(config.vision.infeed_mode, "perception")
    self.assertEqual(config.vision.camera_name, "realsense_camera")
    self.assertEqual(config.vision.sensor_ids, (1, 2))
    assert config.vision.registration is not None
    self.assertEqual(config.vision.registration.text_prompt, "black cube")
    self.assertEqual(config.cycle.workpiece_id, "test_cuboid_40x40x40")
    self.assertIsNone(config.cycle.return_shift)
    # Pick and release only, the release in the air, then home.
    self.assertEqual(config.cycle.stop_after, "load")
    self.assertEqual(config.cycle.place_press_meters, 0.0)
    self.assertEqual(config.cycle.home_joint_configuration, "home")
    # The sim cell keeps waiting for ICON's settled check, and runs the whole
    # cycle.
    sim = load_app_config("configs/rebot/app_config.yaml")
    self.assertFalse(sim.robot.ignore_is_settled)
    self.assertIsNone(sim.cycle.stop_after)
    self.assertIsNone(sim.cycle.home_joint_configuration)

  def test_cycle_home_joint_configuration_must_be_a_name(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/rebot/app_config_real.yaml").read_text(
        encoding="utf-8"
      )
    )
    for value in ("", 7):
      with self.subTest(value=value):
        raw["cycle"]["home_joint_configuration"] = value
        path = self.create_tempfile(content=yaml.safe_dump(raw)).full_path
        with self.assertRaisesRegex(
          ValueError, "cycle.home_joint_configuration"
        ):
          load_app_config(path)

  def test_rebot_real_perception_config_is_the_real_one_with_the_d415(self):
    """Step 1 of research/REAL_ARM_CLUSTER_PICK.md: the real arm's config,
    with the pick from the wrist D415 instead of the belief world."""
    real = load_app_config("configs/rebot/app_config_real.yaml")
    config = load_app_config("configs/rebot/app_config_real_perception.yaml")
    self.assertEqual(config.vision.infeed_mode, "perception")
    self.assertEqual(config.vision.camera_name, "realsense_camera")
    self.assertEqual(config.vision.sensor_ids, (1, 2))
    self.assertEqual(config.vision.frame_calculator, "skill")
    self.assertEqual(
      config.vision.pose_estimator_id,
      "ai.omts.test_cuboid_40x40x40_cube_estimator",
    )
    self.assertEqual(
      config.vision.scene_object_id, "ai.intrinsic.test_cuboid_40x40x40"
    )
    self.assertIsNotNone(config.vision.registration)
    self.assertEqual(config.vision.registration.text_prompt, "black cube")
    self.assertEqual(config.grasp.approach_tilt_degrees, 55.0)
    self.assertEqual(config.cycle.workpiece_id, "test_cuboid_40x40x40")
    # Everything else is the real arm's, from its base file.
    self.assertEqual(
      config.robot,
      dataclasses.replace(
        real.robot,
        sync_joints=SyncJointsConfig(
          icon_resource_name="icon",
          parts=(("arm", "rebot"), ("gripper", "gripper")),
        ),
      ),
    )
    self.assertEqual(
      config.gripper,
      dataclasses.replace(
        real.gripper, hold_min_width_m=0.0375, hold_max_width_m=0.042
      ),
    )
    self.assertEqual(config.frames, real.frames)
    self.assertEqual(config.door, real.door)
    self.assertEqual(
      config.grasp.yaw_symmetry_degrees, real.grasp.yaw_symmetry_degrees
    )
    self.assertEqual(config.cycle.stop_after, "load")
    self.assertEqual(
      dataclasses.replace(config.cycle, workpiece_id=real.cycle.workpiece_id),
      real.cycle,
    )

  def test_rebot_sim_known_pose_config(self):
    """The sim cell's pick without the pose estimator, in the real cell's
    layout (mockup bed, safe box), with the real arm's grasp and release."""
    sim = load_app_config("configs/rebot/app_config.yaml")
    real = load_app_config("configs/rebot/app_config_real.yaml")
    config = load_app_config("configs/rebot/app_config_sim_known_pose.yaml")
    self.assertEqual(config.vision.infeed_mode, "known_pose")
    self.assertIsNone(config.vision.registration)
    self.assertIsNone(config.cycle.return_shift)
    self.assertEqual(config.vision.min_safe_z, real.vision.min_safe_z)
    self.assertEqual(
      config.grasp.approach_tilt_degrees, real.grasp.approach_tilt_degrees
    )
    self.assertEqual(
      config.robot.enclosure_object_name, real.robot.enclosure_object_name
    )
    self.assertTrue(config.grasp.preplan)
    self.assertTrue(config.grasp.back_out_on_failure)
    # The real arm's release: at A in the air, no outfeed, no press, then
    # home (park_left, the real arm's home; the sim's own home reaches into
    # the printer in this layout).
    self.assertIsNone(config.outfeed)
    self.assertEqual(config.frames, sim.frames)
    self.assertEqual(
      config.frames.place_vise_frame, real.frames.place_vise_frame
    )
    self.assertEqual(config.cycle.place_press_meters, 0.0)
    self.assertEqual(config.cycle.stop_after, real.cycle.stop_after)
    self.assertEqual(config.cycle.home_joint_configuration, "park_left")
    # The rest is the sim cell's: its pinch gripper and no sync.
    self.assertEqual(config.gripper, sim.gripper)
    self.assertIsNone(config.robot.sync_joints)
    # The door opened before the cycle and closed after it, by the sim
    # cell's door section; no other config does that yet.
    self.assertTrue(config.cycle.with_door)
    # The real arm's lift off the bed, in place of the retract.
    self.assertEqual(
      config.cycle.post_grasp_lift_meters, real.cycle.post_grasp_lift_meters
    )
    self.assertGreater(config.cycle.post_grasp_lift_meters, 0.0)
    # The sim cell's door section, with the real hinge's rests: its 90 deg
    # stop after opening, shut by the magnet after closing.
    self.assertEqual(
      config.door,
      dataclasses.replace(
        sim.door, rest_after_open_deg=90.0, rest_after_close_deg=0.0
      ),
    )
    self.assertIsNone(sim.door.rest_after_open_deg)
    self.assertFalse(sim.cycle.with_door)
    self.assertFalse(real.cycle.with_door)

  def test_with_door_needs_a_door_section_and_a_bool(self):
    config = load_app_config("configs/rebot/app_config_sim_known_pose.yaml")
    with self.assertRaisesRegex(ValueError, "needs a 'door' section"):
      dataclasses.replace(config, door=None)
    with self.assertRaisesRegex(ValueError, "true or false"):
      dataclasses.replace(config.cycle, with_door="yes")

  def test_sync_joints(self):
    self.assertIsNone(
      load_app_config("configs/rebot/app_config_real.yaml").robot.sync_joints
    )
    raw = yaml.safe_load(
      pathlib.Path("configs/rebot/app_config.yaml").read_text(encoding="utf-8")
    )
    for name, sync, pattern in (
      ("no icon", {"parts": {"arm": "rebot"}}, "icon_resource_name"),
      ("no parts", {"icon_resource_name": "icon", "parts": {}}, "at least"),
      ("a list", {"icon_resource_name": "icon", "parts": ["arm"]}, "map"),
      (
        "empty object",
        {"icon_resource_name": "icon", "parts": {"arm": ""}},
        "maps ICON part",
      ),
      (
        "object twice",
        {"icon_resource_name": "icon", "parts": {"a": "x", "b": "x"}},
        "twice",
      ),
    ):
      with self.subTest(name):
        bad = dict(raw, robot=dict(raw["robot"], sync_joints=sync))
        path = self.create_tempfile(content=yaml.safe_dump(bad)).full_path
        with self.assertRaisesRegex((ValueError, TypeError), pattern):
          load_app_config(path)

  def test_estimate_timeout(self):
    self.assertEqual(
      load_app_config(
        "configs/rebot/app_config_real_perception.yaml"
      ).vision.estimate_timeout_s,
      60,
    )
    self.assertIsNone(
      load_app_config("configs/rebot/app_config.yaml").vision.estimate_timeout_s
    )
    raw = yaml.safe_load(
      pathlib.Path("configs/rebot/app_config.yaml").read_text(encoding="utf-8")
    )
    for bad_value in (0, -5, "60", float("inf"), True):
      with self.subTest(value=bad_value):
        bad = dict(
          raw, vision=dict(raw["vision"], estimate_timeout_s=bad_value)
        )
        path = self.create_tempfile(content=yaml.safe_dump(bad)).full_path
        with self.assertRaisesRegex(ValueError, "estimate_timeout_s"):
          load_app_config(path)

  def test_target_limits(self):
    limits = load_app_config(
      "configs/rebot/app_config_real_perception.yaml"
    ).vision.target_limits
    self.assertIsNotNone(limits)
    self.assertEqual(limits.workspace_min, (0.25, 0.226, 0.09))
    self.assertEqual(limits.workspace_max, (0.584, 0.488, 0.2))
    self.assertEqual(limits.max_reach_m, 0.55)
    self.assertEqual(limits.reach_origin_object, "rebot")
    self.assertEqual(limits.max_tilt_degrees, 10.0)
    # No other cell sets them.
    for path in (
      "configs/rebot/app_config.yaml",
      "configs/rebot/app_config_real.yaml",
      "configs/omts/app_config.yaml",
    ):
      self.assertIsNone(load_app_config(path).vision.target_limits, path)

    raw = yaml.safe_load(
      pathlib.Path("configs/rebot/app_config.yaml").read_text(encoding="utf-8")
    )
    for name, limits, pattern in (
      ("one corner", {"workspace_min": [0, 0, 0]}, "go together"),
      (
        "two numbers",
        {"workspace_min": [0, 0], "workspace_max": [1, 1]},
        "three finite numbers",
      ),
      (
        "swapped",
        {"workspace_min": [1, 1, 1], "workspace_max": [0, 0, 0]},
        "must not exceed",
      ),
      ("zero reach", {"max_reach_m": 0}, "positive"),
      ("tilt", {"max_tilt_degrees": 95}, r"\[0, 90\]"),
    ):
      with self.subTest(name):
        bad = dict(raw, vision=dict(raw["vision"], target_limits=limits))
        path = self.create_tempfile(content=yaml.safe_dump(bad)).full_path
        with self.assertRaisesRegex(ValueError, pattern):
          load_app_config(path)
    # The script does not check them, so they need the skill.
    bad = dict(
      raw,
      vision=dict(
        raw["vision"],
        frame_calculator="script",
        target_limits={"max_reach_m": 0.5},
      ),
    )
    path = self.create_tempfile(content=yaml.safe_dump(bad)).full_path
    with self.assertRaisesRegex(ValueError, "frame_calculator: skill"):
      load_app_config(path)

  def test_base_merges_mappings_and_replaces_everything_else(self):
    folder = pathlib.Path(self.create_tempdir().full_path)
    base = yaml.safe_load(
      pathlib.Path("configs/rebot/app_config.yaml").read_text(encoding="utf-8")
    )
    (folder / "base.yaml").write_text(yaml.safe_dump(base), encoding="utf-8")
    (folder / "over.yaml").write_text(
      yaml.safe_dump(
        {
          "base": "base.yaml",
          "vision": {"sensor_ids": [2], "min_safe_z": 0.5},
          "outfeed": None,
        }
      ),
      encoding="utf-8",
    )
    over = load_app_config(folder / "over.yaml")
    plain = load_app_config(folder / "base.yaml")
    # A list replaces the base's list; the rest of the section is the base's.
    self.assertEqual(over.vision.sensor_ids, (2,))
    self.assertEqual(over.vision.min_safe_z, 0.5)
    self.assertEqual(over.vision.camera_name, plain.vision.camera_name)
    self.assertEqual(over.robot, plain.robot)
    # null replaces a section too.
    self.assertIsNotNone(plain.outfeed)
    self.assertIsNone(over.outfeed)

  def test_base_cycles_and_bad_values_are_refused(self):
    folder = pathlib.Path(self.create_tempdir().full_path)
    (folder / "a.yaml").write_text("base: b.yaml\n", encoding="utf-8")
    (folder / "b.yaml").write_text("base: a.yaml\n", encoding="utf-8")
    with self.assertRaisesRegex(ValueError, "cycle"):
      load_app_config(folder / "a.yaml")
    (folder / "c.yaml").write_text("base: [a.yaml]\n", encoding="utf-8")
    with self.assertRaisesRegex(ValueError, "'base'"):
      load_app_config(folder / "c.yaml")
    (folder / "d.yaml").write_text("base: missing.yaml\n", encoding="utf-8")
    with self.assertRaises(FileNotFoundError):
      load_app_config(folder / "d.yaml")

  def test_the_post_grasp_lift_is_optional_and_never_negative(self):
    self.assertEqual(
      load_app_config(
        "configs/rebot/app_config.yaml"
      ).cycle.post_grasp_lift_meters,
      0.0,
    )
    self.assertAlmostEqual(
      load_app_config(
        "configs/rebot/app_config_real.yaml"
      ).cycle.post_grasp_lift_meters,
      0.10,
    )
    raw = yaml.safe_load(
      pathlib.Path("configs/rebot/app_config_real.yaml").read_text(
        encoding="utf-8"
      )
    )
    raw["cycle"]["post_grasp_lift_meters"] = -0.1
    path = self.create_tempfile(content=yaml.safe_dump(raw)).full_path
    with self.assertRaisesRegex(ValueError, "cycle.post_grasp_lift_meters"):
      load_app_config(path)

  def test_cycle_stop_after_must_be_a_stage(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/rebot/app_config.yaml").read_text(encoding="utf-8")
    )
    raw["cycle"]["stop_after"] = "lunch"
    path = self.create_tempfile(content=yaml.safe_dump(raw)).full_path
    with self.assertRaisesRegex(ValueError, "cycle.stop_after"):
      load_app_config(path)

  def test_known_pose_refuses_a_return_shift(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/rebot/app_config.yaml").read_text(encoding="utf-8")
    )
    raw["vision"]["infeed_mode"] = "known_pose"
    path = self.create_tempfile(content=yaml.safe_dump(raw)).full_path
    with self.assertRaisesRegex(ValueError, "return_shift"):
      load_app_config(path)

  def test_rebot_cell_has_an_outfeed_line_and_the_others_do_not(self):
    outfeed = load_app_config("configs/rebot/app_config.yaml").outfeed
    assert outfeed is not None
    self.assertEqual(outfeed.spots[0].place_frame, "outfeed_0_place")
    self.assertEqual(outfeed.transit_frame, "outfeed_transit")
    self.assertIsNone(load_app_config("configs/omts/app_config.yaml").outfeed)
    self.assertIsNone(
      load_app_config("configs/lab_bb_01/app_config.yaml").outfeed
    )

  def test_outfeed_needs_spots_with_all_three_frames(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/rebot/app_config.yaml").read_text()
    )
    for outfeed, expected in (
      ({"spots": []}, "non-empty 'spots'"),
      (
        {"spots": [{"place_frame": "a", "preplace_frame": "b"}]},
        "approach_frame",
      ),
    ):
      raw["outfeed"] = outfeed
      path = pathlib.Path(self.create_tempdir().full_path) / "app_config.yaml"
      path.write_text(yaml.safe_dump(raw))
      with self.assertRaisesRegex(KeyError, expected):
        load_app_config(path)

  def test_omitted_grasp_section_defaults_to_cuboid_center(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    del raw["grasp"]
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      yaml.safe_dump(raw, tmp)
      tmp_path = tmp.name

    config = load_app_config(tmp_path)
    self.assertEqual(config.grasp.planner_type, GraspPlannerType.CUBOID_CENTER)

  def test_grasp_section_selects_moveit(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    raw["grasp"]["planner"] = "moveit"
    raw["grasp"]["moveit_surfaces"] = [4]
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      yaml.safe_dump(raw, tmp)
      tmp_path = tmp.name

    config = load_app_config(tmp_path)
    self.assertEqual(config.grasp.planner_type, GraspPlannerType.MOVEIT)
    self.assertEqual(config.grasp.moveit_surfaces, (4,))

  def test_unsupported_grasp_planner_fails_loudly(self):
    raw = yaml.safe_load(
      pathlib.Path("configs/omts/app_config.yaml").read_text(encoding="utf-8")
    )
    raw["grasp"] = {"planner": "nonexistent_planner"}
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      yaml.safe_dump(raw, tmp)
      tmp_path = tmp.name

    with self.assertRaisesRegex(
      ValueError, "Unsupported grasp planner 'nonexistent_planner'"
    ):
      load_app_config(tmp_path)

  def test_missing_required_section_fails_loudly(self):
    yaml_content = """
cell_name: "incomplete_cell"
robot:
  arm_part_name: "ur_module"
  tool_object_name: "gripper"
  tool_frame_name: "tool_frame"
"""
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      tmp.write(yaml_content)
      tmp_path = tmp.name

    with self.assertRaisesRegex(
      KeyError, "Missing required configuration section 'gripper'"
    ):
      load_app_config(tmp_path)

  def test_missing_required_field_fails_loudly(self):
    yaml_content = """
cell_name: "incomplete_cell"
robot:
  arm_part_name: "ur_module"
  tool_object_name: "gripper"
"""
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      tmp.write(yaml_content)
      tmp_path = tmp.name

    with self.assertRaisesRegex(
      KeyError, "Missing required configuration field.*tool_frame_name"
    ):
      load_app_config(tmp_path)

  def test_missing_robotiq_gripper_field_fails_loudly(self):
    yaml_content = """
cell_name: "incomplete_cell"
robot:
  arm_part_name: "ur_module"
  tool_object_name: "gripper"
  tool_frame_name: "tool_frame"
gripper:
  type: "robotiq"
  joint_name: "robotiq_hande_left_finger_joint"
  open_position: 0.025
"""
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      tmp.write(yaml_content)
      tmp_path = tmp.name

    with self.assertRaisesRegex(
      KeyError, "Missing required configuration field.*close_position"
    ):
      load_app_config(tmp_path)

  def test_missing_dio_gripper_fields_and_invalid_yaml_root(self):
    with self.assertRaisesRegex(
      KeyError, "Missing required configuration field.*dio_output_block_name"
    ):
      GripperConfig(type="dio", dio_open_pin=0, dio_close_pin=1)

    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      tmp.write("- not_a_mapping\n")
      list_path = tmp.name
    with self.assertRaisesRegex(ValueError, "must contain a top-level mapping"):
      load_app_config(list_path)

    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
      tmp.write("robot:\n  arm_part_name: ur_module\n")
      no_cell_path = tmp.name
    with self.assertRaisesRegex(KeyError, "Missing required field 'cell_name'"):
      load_app_config(no_cell_path)

  @mock.patch("src.main.deployments.connect")
  @mock.patch("src.main.build_machine_tending_behavior_tree")
  def test_a_canceled_or_suspended_run_is_an_error(
    self, mock_build_bt: mock.MagicMock, mock_connect: mock.MagicMock
  ):
    mock_solution = mock.MagicMock()
    mock_connect.return_value = mock_solution
    config = load_app_config("configs/rebot/app_config.yaml")
    state = run_metadata_pb2.RunMetadata
    for final_state in (state.CANCELED, state.SUSPENDED):
      mock_solution.executive.operation.metadata.operation_state = final_state
      with self.assertRaisesRegex(RuntimeError, "did not complete"):
        omts_main.run_machine_tending_pipeline(
          solution_address="localhost:17080", config=config
        )
    mock_solution.executive.operation.metadata.operation_state = state.SUCCEEDED
    omts_main.run_machine_tending_pipeline(
      solution_address="localhost:17080", config=config
    )

  @mock.patch("src.main.deployments.connect")
  @mock.patch("src.main.build_machine_tending_behavior_tree")
  def test_save_process_stores_the_tree_instead_of_running_it(
    self, mock_build_bt: mock.MagicMock, mock_connect: mock.MagicMock
  ):
    """Step 6 of research/REAL_ARM_CLUSTER_PICK.md."""
    mock_solution = mock.MagicMock()
    mock_connect.return_value = mock_solution
    tree = mock_build_bt.return_value
    config = load_app_config("configs/rebot/app_config.yaml")
    omts_main.run_machine_tending_pipeline(
      solution_address="localhost:17080",
      config=config,
      save_process_id="ai.omts.rebot_pick",
    )
    kwargs = tree.set_asset_metadata.call_args.kwargs
    self.assertEqual(kwargs["id"], "ai.omts.rebot_pick")
    self.assertEqual(kwargs["vendor"], "OMTS")
    mock_solution.processes.save.assert_called_once_with(tree)
    mock_solution.executive.run.assert_not_called()

    mock_connect.reset_mock()
    for bad in (
      {"save_process_id": "rebot_pick"},
      {"save_process_id": "ai.omts.p", "reset_sim": True},
      {
        "save_process_id": "ai.omts.p",
        "simulation_mode": SimulationMode.PREVIEW,
      },
    ):
      with self.subTest(**{k: str(v) for k, v in bad.items()}):
        with self.assertRaises(ValueError):
          omts_main.run_machine_tending_pipeline(
            solution_address="localhost:17080", config=config, **bad
          )
    # Refused before connecting.
    mock_connect.assert_not_called()

  @mock.patch("src.main.deployments.connect")
  @mock.patch("src.main.build_machine_tending_behavior_tree")
  def test_run_machine_tending_pipeline_omts_and_dio_and_errors(
    self, mock_build_bt: mock.MagicMock, mock_connect: mock.MagicMock
  ):
    mock_solution = mock.MagicMock()
    mock_solution.resources = {
      "orbbec_camera": mock.MagicMock(),
      "nvidia_pose_estimator_service": mock.MagicMock(),
    }
    mock_connect.return_value = mock_solution
    mock_tree = mock.MagicMock()
    mock_build_bt.return_value = mock_tree

    omts_cfg = load_app_config("configs/omts/app_config.yaml")
    omts_main.run_machine_tending_pipeline(
      solution_address="localhost:17080",
      config=omts_cfg,
      simulation_mode=SimulationMode.PREVIEW,
      num_cycles_override=2,
    )
    mock_solution.executive.run.assert_called_once_with(
      mock_tree,
      simulation_mode=execution.Executive.SimulationMode.PREVIEW,
    )

    # Test with DIO gripper and lab_bb_01 (no CNC machine)
    lab_cfg = load_app_config("configs/lab_bb_01/app_config.yaml")
    dio_cfg = dataclasses.replace(
      lab_cfg,
      gripper=GripperConfig(
        type="dio",
        dio_open_pin=0,
        dio_close_pin=1,
        dio_device_name="ur_module",
        dio_output_block_name="standard_out",
      ),
    )
    mock_solution.executive.run.reset_mock()
    omts_main.run_machine_tending_pipeline(
      solution_address="localhost:17080",
      config=dio_cfg,
    )
    self.assertIsNone(mock_build_bt.call_args.kwargs["machine"])
    mock_solution.executive.run.assert_called_once_with(
      mock_tree, simulation_mode=None
    )

    # --reset_sim starts the run from the belief world, so Gazebo is reset to it
    # first; without the flag the run does not name a start state at all.
    mock_solution.executive.run.reset_mock()
    mock_solution.is_simulated = True
    omts_main.run_machine_tending_pipeline(
      solution_address="localhost:17080",
      config=dio_cfg,
      simulation_mode=SimulationMode.FAST_PREVIEW,
      reset_sim=True,
    )
    mock_solution.executive.run.assert_called_once_with(
      mock_tree,
      simulation_mode=execution.Executive.SimulationMode.FAST_PREVIEW,
      start_from_world_state=worlds.EditWorldId.BELIEF,
    )

    # On a cluster that is not simulated the flag is ignored, with a warning.
    mock_solution.executive.run.reset_mock()
    mock_solution.is_simulated = False
    with self.assertLogs(level="WARNING") as logs:
      omts_main.run_machine_tending_pipeline(
        solution_address="localhost:17080",
        config=dio_cfg,
        reset_sim=True,
      )
    self.assertIn("--reset_sim is ignored", logs.output[0])
    mock_solution.executive.run.assert_called_once_with(
      mock_tree, simulation_mode=None
    )

    # Unsupported infeed_mode raises ValueError
    grid_cfg = dataclasses.replace(
      lab_cfg,
      vision=dataclasses.replace(lab_cfg.vision, infeed_mode="grid"),
    )
    with self.assertRaisesRegex(ValueError, "Unsupported infeed_mode 'grid'"):
      omts_main.run_machine_tending_pipeline(
        solution_address="localhost:17080",
        config=grid_cfg,
      )

    # Extra CLI positional argument raises UsageError
    with self.assertRaises(app.UsageError):
      omts_main.main(["main.py", "unexpected_arg"])


class GraspConfigTest(absltest.TestCase):
  """Unit tests for the grasp planner selection dataclass."""

  def test_defaults_to_cuboid_center(self):
    self.assertEqual(GraspConfig().planner_type, GraspPlannerType.CUBOID_CENTER)

  def test_planner_type_returns_the_matching_enum_member(self):
    config = GraspConfig(planner="cuboid_center")
    self.assertIs(config.planner_type, GraspPlannerType.CUBOID_CENTER)

  def test_rejects_an_unknown_planner(self):
    with self.assertRaises(ValueError):
      GraspConfig(planner="nonexistent_planner")

  def test_error_names_the_section_and_the_supported_values(self):
    with self.assertRaises(ValueError) as ctx:
      GraspConfig(planner="Cuboid_Center")
    message = str(ctx.exception)
    self.assertIn("'grasp'", message)
    self.assertIn("cuboid_center", message)

  def test_is_immutable(self):
    config = GraspConfig()
    with self.assertRaises(dataclasses.FrozenInstanceError):
      config.planner = "something_else"

  def test_approach_tilt_defaults_to_vertical_and_is_range_checked(self):
    self.assertEqual(GraspConfig().approach_tilt_degrees, 0.0)
    tilted = GraspConfig(approach_tilt_degrees=35)
    self.assertEqual(tilted.approach_tilt_degrees, 35)
    for bad in (-1.0, 90.0):
      with self.assertRaisesRegex(ValueError, "approach_tilt_degrees"):
        GraspConfig(approach_tilt_degrees=bad)

  def test_yaw_symmetry_is_180_or_90(self):
    self.assertEqual(GraspConfig().yaw_symmetry_degrees, 180.0)
    square = GraspConfig(yaw_symmetry_degrees=90)
    self.assertEqual(square.yaw_symmetry_degrees, 90)
    with self.assertRaisesRegex(ValueError, "yaw_symmetry_degrees"):
      GraspConfig(yaw_symmetry_degrees=45.0)

  def test_empty_moveit_surfaces_means_every_surface(self):
    self.assertEqual(GraspConfig().moveit_surfaces, ())

  def test_rejects_out_of_range_moveit_surface(self):
    with self.assertRaisesRegex(ValueError, "moveit_surfaces"):
      GraspConfig(moveit_surfaces=(0, 6))

  def test_rejects_non_positive_moveit_numeric_fields(self):
    with self.assertRaisesRegex(ValueError, "moveit_num_rotations"):
      GraspConfig(moveit_num_rotations=0)
    with self.assertRaisesRegex(ValueError, "moveit_retract_dist_m"):
      GraspConfig(moveit_retract_dist_m=0.0)
    with self.assertRaisesRegex(ValueError, "moveit_timeout_ms"):
      GraspConfig(moveit_timeout_ms=-1.0)

  def test_rejects_negative_settle_but_allows_zero(self):
    with self.assertRaisesRegex(ValueError, "moveit_settle_seconds"):
      GraspConfig(moveit_settle_seconds=-0.1)
    self.assertEqual(
      GraspConfig(moveit_settle_seconds=0.0).moveit_settle_seconds, 0.0
    )


class GraspPlannerFactoryTest(absltest.TestCase):
  """Unit tests for `create_grasp_planner`."""

  def test_cuboid_center_needs_no_planner_object(self):
    """Its frames come from the perception pipeline, not from a planner."""
    planner = create_grasp_planner(
      planner_type=GraspPlannerType.CUBOID_CENTER,
      solution=mock.MagicMock(),
      config=GraspConfig(),
      tool_object_name="gripper",
    )
    self.assertIsNone(planner)

  def test_moveit_forwards_configuration(self):
    config = GraspConfig(
      planner=GraspPlannerType.MOVEIT.value,
      moveit_surfaces=(4,),
      moveit_num_rotations=8,
      moveit_settle_seconds=1.5,
    )

    planner = create_grasp_planner(
      planner_type=GraspPlannerType.MOVEIT,
      solution=mock.MagicMock(),
      config=config,
      tool_object_name="gripper",
    )

    self.assertIsInstance(planner, GraspPlannerInterface)
    self.assertEqual(planner.default_surfaces, (4,))
    self.assertEqual(planner.default_num_rotations, 8)
    self.assertEqual(planner.default_settle_seconds, 1.5)

  def test_moveit_without_its_skill_fails_loudly(self):
    """Fails at startup, not mid-cycle, if the solution lacks the skill."""
    solution = mock.MagicMock()
    del solution.skills.ai.intrinsic.moveit_plan_grasp_skill

    with self.assertRaisesRegex(ValueError, "moveit_plan_grasp_skill"):
      create_grasp_planner(
        planner_type=GraspPlannerType.MOVEIT,
        solution=solution,
        config=GraspConfig(planner=GraspPlannerType.MOVEIT.value),
        tool_object_name="gripper",
      )

  def test_unhandled_backend_fails_loudly(self):
    """Guards against adding an enum member without a factory branch."""
    with self.assertRaisesRegex(ValueError, "Unhandled grasp planner"):
      create_grasp_planner(
        planner_type=mock.sentinel.future_planner,
        solution=mock.MagicMock(),
        config=GraspConfig(),
        tool_object_name="gripper",
      )


class GraspPlannerSelectionTest(absltest.TestCase):
  """Tests how the entry point resolves which grasp planner to use."""

  def _run_pipeline(self, mock_build_bt, mock_connect, **kwargs):
    mock_solution = mock.MagicMock()
    mock_solution.resources = {
      "orbbec_camera": mock.MagicMock(),
      "nvidia_pose_estimator_service": mock.MagicMock(),
    }
    mock_connect.return_value = mock_solution
    mock_build_bt.return_value = mock.MagicMock()
    config = load_app_config("configs/omts/app_config.yaml")
    omts_main.run_machine_tending_pipeline(
      solution_address="localhost:17080",
      config=config,
      **kwargs,
    )
    return mock_build_bt.call_args.kwargs

  @mock.patch("src.main.deployments.connect")
  @mock.patch("src.main.build_machine_tending_behavior_tree")
  def test_cuboid_center_passes_no_planner_to_the_tree(
    self, mock_build_bt: mock.MagicMock, mock_connect: mock.MagicMock
  ):
    kwargs = self._run_pipeline(mock_build_bt, mock_connect)
    self.assertIsNone(kwargs["grasp_planner"])

  @mock.patch("src.main.deployments.connect")
  @mock.patch("src.main.build_machine_tending_behavior_tree")
  def test_cli_override_is_accepted(
    self, mock_build_bt: mock.MagicMock, mock_connect: mock.MagicMock
  ):
    """The override path must work even when it names the current default."""
    kwargs = self._run_pipeline(
      mock_build_bt,
      mock_connect,
      grasp_planner_override=GraspPlannerType.CUBOID_CENTER,
    )
    self.assertIsNone(kwargs["grasp_planner"])

  @mock.patch("src.main.create_grasp_planner")
  @mock.patch("src.main.deployments.connect")
  @mock.patch("src.main.build_machine_tending_behavior_tree")
  def test_cli_override_takes_precedence_over_config(
    self,
    mock_build_bt: mock.MagicMock,
    mock_connect: mock.MagicMock,
    mock_factory: mock.MagicMock,
  ):
    """The shipped config says cuboid_center, so MOVEIT can only be the flag."""
    planner = mock.MagicMock()
    mock_factory.return_value = planner

    kwargs = self._run_pipeline(
      mock_build_bt,
      mock_connect,
      grasp_planner_override=GraspPlannerType.MOVEIT,
    )

    factory_kwargs = mock_factory.call_args.kwargs
    self.assertIs(factory_kwargs["planner_type"], GraspPlannerType.MOVEIT)
    self.assertEqual(factory_kwargs["tool_object_name"], "gripper")
    self.assertIs(kwargs["grasp_planner"], planner)

  @mock.patch("src.main.create_grasp_planner")
  @mock.patch("src.main.deployments.connect")
  @mock.patch("src.main.build_machine_tending_behavior_tree")
  def test_config_is_used_when_no_override_is_given(
    self,
    mock_build_bt: mock.MagicMock,
    mock_connect: mock.MagicMock,
    mock_factory: mock.MagicMock,
  ):
    mock_factory.return_value = None

    self._run_pipeline(mock_build_bt, mock_connect)

    self.assertIs(
      mock_factory.call_args.kwargs["planner_type"],
      GraspPlannerType.CUBOID_CENTER,
    )


if __name__ == "__main__":
  absltest.main()
