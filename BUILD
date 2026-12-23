load("@bazel_skylib//rules:common_settings.bzl", "bool_flag", "string_flag")
load("@intrinsic-core//intrinsic/assets/build_defs:solution.bzl", "intrinsic_solution")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/build_defs:asset.bzl", "intrinsic_asset_instance")
load("@printer_profiles//:printers.bzl", "PRINTERS")
load("//bazel:imported_asset.bzl", "imported_asset_bundle")
load("//bazel:invalid_flags.bzl", "invalid_flags")
load("//bazel:solution_manifest.bzl", "solution_manifest_only")

package(default_visibility = ["//visibility:public"])

# Flag to parameterize hardware setup (omts vs lab_bb_01).
#
# configs/kr_10/ exists but is not a value here: the solution below is wired to
# the UR hardware modules throughout, so selecting a KUKA cell would produce a
# solution that cannot start. Add the value with the rest of the KUKA wiring.
string_flag(
    name = "setup",
    build_setting_default = "omts",
    values = [
        "omts",
        "lab_bb_01",
    ],
)

config_setting(
    name = "is_lab_bb_01",
    flag_values = {
        ":setup": "lab_bb_01",
    },
)

# Whether rebot_solution carries the NVIDIA pose estimator's model assets.
# Off by default: the SAM 3 model is exported locally from gated weights, so a
# build without the export (CI, a fresh machine) cannot include it. Turn on with
# --//:perception_models --repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR=<export dir>
# (research/REBOT_OMTS_APP.md). Without the models the pose estimator service
# does not start; the rest of the cell works.
bool_flag(
    name = "perception_models",
    build_setting_default = False,
)

config_setting(
    name = "with_perception_models",
    flag_values = {
        ":perception_models": "True",
    },
)

# Which arm rebot_solution drives: "sim" (default) is the simulated reBot in
# Gazebo; "real" is the real B601-RS through the actuator_chain ICON hardware
# module on the realtime node (research/REAL_ARM.md#2-deploy-and-run). Real mode
# deploys in the "real" operation mode, without Gazebo or the simulated gripper
# service, with ICON at the chain's 200 Hz (configs/rebot/real_icon_config.textproto)
# and the module configured for one specific arm (configs/rebot/real_arm/).
# Building it needs the actuator_chain library checked out at ../actuator_chain
# and --config=rebot_real, which also sets this flag; without the library an
# in-repo stub resolves, so it analyses (hardware_modules/actuator_chain/README.md).
string_flag(
    name = "rebot_hardware",
    build_setting_default = "sim",
    values = [
        "sim",
        "real",
    ],
)

# Which 3D camera perception_check_solution and rebot_solution use: the Orbbec
# Gemini 335Le (default, as everywhere else) or the Intel RealSense D415. The
# camera also selects the pose estimator's sensor ids.
#   * perception_check_solution (the real camera): the RealSense comes through
#     the flowstate_realsense adapter; its driver runs on the host unless
#     --//:realsense_driver (below).
#   * rebot_solution, simulated arm (--//:rebot_hardware=sim, the default):
#     the D415 is on the wrist, tilted toward the gripper
#     (configs/rebot/wrist_camera_d415.updates.pbtxt), as the instance
#     wrist_camera in place of orbbec_camera. No driver is deployed for it,
#     with or without --//:realsense_driver: Gazebo renders the images.
#   * rebot_solution, real arm (--//:rebot_hardware=real): the real D415 at its
#     measured mount (configs/rebot/real_arm/realsense_mount.updates.pbtxt),
#     with its driver as a service; it needs --//:realsense_driver.
string_flag(
    name = "camera",
    build_setting_default = "orbbec",
    values = [
        "orbbec",
        "realsense",
    ],
)

config_setting(
    name = "rebot_hardware_real",
    flag_values = {
        ":rebot_hardware": "real",
    },
)

config_setting(
    name = "camera_realsense",
    flag_values = {
        ":camera": "realsense",
    },
)

# Whether perception_check_solution carries the RealSense driver as a service
# (services/realsense_driver/), so nothing runs on the host. Off by default:
# the bundle is built locally and not published, so turn on with
#   --//:camera=realsense --//:realsense_driver \
#   --repo_env=REALSENSE_DRIVER_BUNDLE=<absolute path of the bundle .tar>
# BOTH flags are needed: the driver is a RealSense driver, so
# --//:realsense_driver with the default --//:camera=orbbec would be silently
# ignored, and analysis fails instead (see below). The path
# must be absolute and a file; an optional <bundle>.sha256 next to it (or
# --repo_env=REALSENSE_DRIVER_BUNDLE_SHA256) is verified (bazel/local_bundle.bzl).
bool_flag(
    name = "realsense_driver",
    build_setting_default = False,
)

config_setting(
    name = "camera_realsense_with_driver",
    flag_values = {
        ":camera": "realsense",
        ":realsense_driver": "True",
    },
)

config_setting(
    name = "camera_orbbec_without_driver",
    flag_values = {
        ":camera": "orbbec",
        ":realsense_driver": "False",
    },
)

# The selects on --//:realsense_driver below list the valid combinations of the
# two flags and have no default: the one invalid combination (camera=orbbec with
# realsense_driver) matches nothing and fails analysis with this message.
_REALSENSE_DRIVER_NEEDS_CAMERA = "--//:realsense_driver needs --//:camera=realsense: the driver serves a RealSense, which the default --//:camera=orbbec does not use. Use both flags, or neither."

# rebot_solution's wrist camera on the real arm: the real D415 with its driver
# as a service (research/REAL_ARM.md#2-deploy-and-run), with
#   --//:rebot_hardware=real --//:camera=realsense --//:realsense_driver \
#   --repo_env=REALSENSE_DRIVER_BUNDLE=<bundle .tar>
# It specializes :camera_realsense, so in rebot_solution's selects it wins over
# the simulated arm's D415 (the :camera_realsense branches), which needs no
# driver.
config_setting(
    name = "rebot_real_realsense",
    flag_values = {
        ":rebot_hardware": "real",
        ":camera": "realsense",
        ":realsense_driver": "True",
    },
)

# The two combinations rebot_solution refuses: the real arm with the D415 but
# no driver (the cell has no host driver), and the Orbbec with the driver. Its
# assets then include :rebot_camera_flags_invalid, which fails analysis with
# _REBOT_REALSENSE_NEEDS.
config_setting(
    name = "rebot_real_realsense_without_driver",
    flag_values = {
        ":rebot_hardware": "real",
        ":camera": "realsense",
        ":realsense_driver": "False",
    },
)

config_setting(
    name = "camera_orbbec_with_driver",
    flag_values = {
        ":camera": "orbbec",
        ":realsense_driver": "True",
    },
)

_REBOT_REALSENSE_NEEDS = "rebot_solution carries the D415 on the simulated arm (--//:camera=realsense) or on the real arm with its driver (--//:rebot_hardware=real --//:camera=realsense --//:realsense_driver). Without the camera flags it keeps the Orbbec; the Orbbec takes no --//:realsense_driver."

invalid_flags(
    name = "rebot_camera_flags_invalid",
    message = _REBOT_REALSENSE_NEEDS,
    tags = ["manual"],
)

# The unload layout (--//models/printer:layout=unload) puts the parts of
# _UNLOAD_PARTS in rebot_solution; they are already part of --//:test_parts.
config_setting(
    name = "unload_without_test_parts",
    flag_values = {
        "//models/printer:layout": "unload",
        ":test_parts": "False",
    },
)

# Whether rebot_solution also carries the test parts (models/test_cuboids,
# models/test_cylinders, models/test_benchy, models/test_grid) for the
# graspability trials
# (research/tools/README.md). Off by default; they are parked on the ground out
# of the arm's reach until a trial places one.
bool_flag(
    name = "test_parts",
    build_setting_default = False,
)

config_setting(
    name = "with_test_parts",
    flag_values = {
        ":test_parts": "True",
    },
)

# The reBot cell with the real 40 mm cube as its target (the printer moved
# behind the robot, out of the arm's reach) is a value of the printer layout
# flag, --//models/printer:layout=cube40, not a flag of its own: it cannot be
# combined with the other layouts, which also place the printer. It adds the
# cube (ai.intrinsic.test_cuboid_40x40x40) and configs/rebot/cube40.updates.pbtxt.
# Run it with configs/rebot/app_config_cube40.yaml. The cube is already part of
# --//:test_parts, so the cube alone is added only without it.
config_setting(
    name = "cube40_without_test_parts",
    flag_values = {
        "//models/printer:layout": "cube40",
        ":test_parts": "False",
    },
)

# The PrusaLink printer service and its skills in rebot_solution. ON by default;
# --no//:printer_service leaves them out. Which printers it reads:
#   * the printers registered with //tools/printer:setup_printer: one service
#     instance each, named printer_<name>, from the folder
#     --repo_env=OMTS_PRINTERS_DIR=<folder> (default ~/.config/omts/printers),
#     read when the solution is built (bazel/printer_profiles.bzl); or, with
#     none registered,
#   * one instance, "prusalink", that reads
#       --//:printer_url=http://<printer ip> --//:printer_username=<user>
#       --//:printer_password=<password>   (the real printer, via Digest login)
#     or, with no URL, looks for the mock printer (tools/mock_printer) on the
#     machine that runs the cluster and logs which route it took.
# The passwords are written into the solution's config, as the flag always did.
bool_flag(
    name = "printer_service",
    build_setting_default = True,
)

config_setting(
    name = "with_printer_service",
    flag_values = {
        ":printer_service": "True",
    },
)

string_flag(
    name = "printer_url",
    build_setting_default = "",
)

# Job commands (pause, resume, stop, continue) on the printer through the
# service's HTTP and gRPC API are off unless --//:printer_job_commands is set.
# No skill or behavior tree uses them.
bool_flag(
    name = "printer_job_commands",
    build_setting_default = False,
)

# The bed temperature (degrees Celsius) below which a finished print is ready to
# unload. Empty keeps the service's default (30, a placeholder).
string_flag(
    name = "printer_unload_bed_max_c",
    build_setting_default = "",
)

# The bed height to unload at: PrusaLink's axis_z (the nozzle-to-bed distance,
# mm; larger is a lower bed). Set, a finished print is ready to unload only
# with the bed this low, and the ai.omts.lower_printer_bed skill moves it there
# (a one-move job, never homing). Empty: the bed height is not checked.
string_flag(
    name = "printer_unload_bed_z_mm",
    build_setting_default = "",
)

string_flag(
    name = "printer_username",
    build_setting_default = "",
)

string_flag(
    name = "printer_password",
    build_setting_default = "",
)

# Test part asset -> its package.
_TEST_PARTS = {
    "test_cuboid_40x40x20": "//models/test_cuboids",
    "test_cuboid_40x40x22": "//models/test_cuboids",
    "test_cuboid_40x40x40": "//models/test_cuboids",
    "test_cuboid_80x20x40": "//models/test_cuboids",
    "test_cuboid_95x20x40": "//models/test_cuboids",
    "test_benchy": "//models/test_benchy",
    "test_cylinder_30x60": "//models/test_cylinders",
    "test_grid": "//models/test_grid",
}

# The known parts of the unload layout (configs/rebot/printer_unload.updates.pbtxt):
# one on the printer's bed, the others parked.
_UNLOAD_PARTS = [
    "test_benchy",
    "test_cuboid_40x40x40",
    "test_cuboid_80x20x40",
]

_OMTS_SKILL_ASSETS = [
    ":hand_e_gripper_cmd_skill_asset",
    ":moveit_plan_grasp_skill_asset",
    "@intrinsic-core//intrinsic_control/intrinsic/icon/skills:dio_read_input_skill",
    "@intrinsic-core//intrinsic_control/intrinsic/icon/skills:dio_set_output_skill",
    "@intrinsic-core//intrinsic_perception/intrinsic/perception/skills:capture_images_skill",
    "@intrinsic-core//intrinsic_perception/intrinsic/perception/skills/calibration:calibrate_camera_to_robot_skill",
    "@intrinsic-core//intrinsic_perception/intrinsic/perception/skills/calibration:collect_calibration_data_skill",
    "@intrinsic-core//intrinsic_perception/intrinsic/perception/skills/calibration:initialize_calibration_skill",
    "@intrinsic-core//intrinsic_perception/intrinsic/perception/skills/calibration:sample_calibration_poses_skill",
    "@intrinsic-core//intrinsic_perception/intrinsic/perception/skills/multi_view:estimate_pose_multi_view_skill",
    "@intrinsic-core//incode/motion_planning/skills:clear_motion_planner_service_cache_skill",
    "@intrinsic-core//incode/motion_planning/skills:move_robot_skill",
    "@intrinsic-core//incode/motion_planning/skills:preplan_motion_skill",
    "@intrinsic-core//intrinsic/manipulation/skills/force:move_to_contact_skill",
    "@intrinsic-core//intrinsic/skills/apps:attach_object_to_robot_skill",
    "@intrinsic-core//intrinsic/skills/apps:detach_object_skill",
    "@intrinsic-core//intrinsic/skills/apps:update_world_skill",
    "@intrinsic-core//intrinsic/world/skills/create_object:create_object_skill",
]

# Solution deployment definition
intrinsic_solution(
    name = "omts_solution",
    assets = _OMTS_SKILL_ASSETS + [
        "@intrinsic-core//intrinsic/resources/catalog/resourcedata/gripper:robotiq_pinch_gripper_resource_type",
        "@intrinsic-core//intrinsic/simulation/gazebo/asset:gazebo_simulator_type",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/calibration/charuco_boards:charuco_9x12_30mm_22mm_dict_5x5",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/calibration/charuco_boards:charuco_9x12_30mm_22mm_dict_5x5_estimator",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/calibration/charuco_boards:charuco_9x14_20mm_15mm_dict_5x5",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/calibration/charuco_boards:charuco_9x14_20mm_15mm_dict_5x5_estimator",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/calibration/services/v1:calibration_service",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/cameras/hardware_devices:orbbec_gemini_335le_hardware_device",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/service:motion_planner_service_asset",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/machines/common:generic_icon_mainloop_type",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:nvidia_pose_estimator_service_asset",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/ioc_train_service:ioc_train_service_asset",
        ":flowstate_ros_bridge_asset",
        ":hand_e_gripper_service_asset",
        ":orbbec_gemini_driver_asset",
        "//models/raw_stock_2x3x5",
    ] + select({
        ":is_lab_bb_01": [
            "@intrinsic-core//intrinsic/apps/bluebird_caw/resources:caw_enclosure",
            "@intrinsic-core//intrinsic_control/intrinsic/icon/hardware_modules/universal_robots:ur3e_hardware_module_core",
        ],
        "//conditions:default": [
            "@intrinsic-core//intrinsic_control/intrinsic/icon/hardware_modules/universal_robots:ur5e_hardware_module_core",
            "//models/camera_mount",
            "//models/omts_enclosure",
            "//models/printer",
        ],
    }),
    default_operation_mode = "real",
    instances = [
        ":enclosure",
        ":robotiq_pinch_gripper",
        ":raw_stock_2x3x5",
        ":gazebo_simulator",
        ":charuco_9x12_30mm_22mm_dict_5x5",
        ":charuco_9x14_20mm_15mm_dict_5x5",
        ":calibration_service_instance",
        ":icon",
        ":ur_module",
        ":orbbec_camera",
        ":orbbec_gemini_driver",
        ":motion_planner_service",
        ":nvidia_pose_estimator_service",
        ":train_service",
        ":flowstate_ros_bridge",
        ":hand_e_gripper_service",
    ] + select({
        ":is_lab_bb_01": [
        ],
        "//conditions:default": [
            ":camera_mount",
            ":printer",
        ],
    }),
    object_world_updates = select({
        ":is_lab_bb_01": [
            "//configs:lab_bb_01/ur_module.attachments.updates.pbtxt",
            "//configs:lab_bb_01/scene.updates.pbtxt",
            "//configs:lab_bb_01/align_robot.updates.pbtxt",
            "//configs:lab_bb_01/orbbec_gemini.updates.pbtxt",
        ],
        "//conditions:default": [
            "//configs:omts/ur_module.limits.updates.pbtxt",
            "//configs:omts/ur_module.attachments.updates.pbtxt",
            "//configs:omts/scene.updates.pbtxt",
            "//configs:omts/align_robot.updates.pbtxt",
            "//configs:omts/printer.updates.pbtxt",
            "//configs:omts/camera_mount.updates.pbtxt",
            "//configs:omts/orbbec_gemini.updates.pbtxt",
        ],
    }),
)

# Default aliases
alias(
    name = "omts",
    actual = ":omts_solution",
)

alias(
    name = "omts_app",
    actual = "//src:omts_app",
)

# Printer-tending cell under development on the research branch
# (research/HANDOFF.md): a Seeed reBot Arm B601-RS on a ground slab, controlled
# by ICON in simulation, with its pinch gripper, an Orbbec camera on the wrist
# and OMTS's pose estimator, tending a Prusa Core One model in front of it. Run
# it with omts_app and configs/rebot/app_config.yaml
# (research/REBOT_OMTS_APP.md). The camera, driver and train service instances
# are omts_solution's; --//:camera=realsense puts a D415 on the wrist instead.
# flowstate_ros_bridge streams /tf and /joint_states to ROS 2 (RViz) over
# Zenoh. Kept as its own solution so omts_solution and its cells are
# unaffected.
intrinsic_solution(
    name = "rebot_solution",
    assets = [
        "@intrinsic-core//incode/motion_planning/skills:move_robot_skill",
        "@intrinsic-core//incode/motion_planning/skills:preplan_motion_skill",
        "@intrinsic-core//intrinsic/manipulation/skills:control_pinch_gripper_skill",
        "@intrinsic-core//intrinsic/manipulation/skills/force:move_to_contact_skill",
        "@intrinsic-core//intrinsic/skills/apps:attach_object_to_robot_skill",
        "@intrinsic-core//intrinsic/skills/apps:detach_object_skill",
        "@intrinsic-core//intrinsic/skills/apps:update_world_skill",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/skills:capture_images_skill",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/skills/multi_view:estimate_pose_multi_view_skill",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/machines/common:generic_icon_mainloop_type",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/service:motion_planner_service_asset",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/ioc_train_service:ioc_train_service_asset",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:nvidia_pose_estimator_service_asset",
        "//models/rebot_b601_rs",
        "//models/rebot_ground",
        "//models/printer",
        "//models/rebot_printed_part",
        "//skills/cell:configure_cell_skill",
        "//skills/grasp:plan_cuboid_grasp_skill",
        "//skills/motion:generate_arc_frames",
        "//skills/perception:detect_aruco_markers_skill",
        "//skills/perception:register_pose_estimator_skill",
        ":flowstate_ros_bridge_asset",
    ] + select({
        # The wrist D415 and the depth skills that use it (they read the
        # camera named in their parameters), and create_object for the unload
        # flow (tools/printer/unload_printer), which needs this camera; the
        # default deploy is unchanged.
        ":camera_realsense": [
            "@intrinsic-core//intrinsic/world/skills/create_object:create_object_skill",
            "//models/realsense_d415:realsense_d415_hardware_device",
            "//skills/perception:locate_door_handle_skill",
            "//skills/perception:locate_known_part_skill",
        ],
        "//conditions:default": [
            "@intrinsic-core//intrinsic_perception/intrinsic/perception/cameras/hardware_devices:orbbec_gemini_335le_hardware_device",
            ":orbbec_gemini_driver_asset",
        ],
    }) + select({
        # The real arm's D415 comes with its driver as a service; the
        # simulated arm's with the printed mount that holds it.
        ":rebot_real_realsense": [":realsense_driver_asset"],
        ":camera_realsense": ["//models/realsense_d415_mount"],
        "//conditions:default": [],
    }) + select({
        ":rebot_real_realsense_without_driver": [":rebot_camera_flags_invalid"],
        ":camera_orbbec_with_driver": [":rebot_camera_flags_invalid"],
        "//conditions:default": [],
    }) + select({
        # The real arm's gripper is a part of the arm's ICON module, so the
        # cell takes only its geometry, and there is no simulator.
        ":rebot_hardware_real": [
            "//models/rebot_b601_rs_gripper:rebot_b601_rs_gripper_scene_object",
            # Every jaw move, from ICON's setpoint (IconJawsGripper;
            # skills/gripper/move_icon_jaws.py says why not
            # move_gripper_joints).
            "//skills/gripper:move_icon_jaws_skill",
            # After a close, that the jaws stopped on the part
            # (IconJawsGripper.build_check_hold_task).
            "//skills/gripper:check_icon_jaws_skill",
            # Before anything else, the belief world's joints from ICON's
            # (Robot.build_sync_joints_task, robot.sync_joints).
            "//skills/world:sync_joints_from_icon_skill",
        ],
        "//conditions:default": [
            "@intrinsic-core//intrinsic/simulation/gazebo/asset:gazebo_simulator_type",
            "//models/rebot_b601_rs_gripper",
        ],
    }) + select({
        # The pose estimator's models. A deploy uninstalls assets the solution
        # does not declare, so installing them separately (inctl, as the
        # nvidia_pose_estimator README does) does not survive it.
        ":with_perception_models": [
            "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:foundationpose_model_data_asset_bundle",
            "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:foundationstereo_model_data_asset_bundle",
            "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:sam3_model_data_asset",
        ],
        "//conditions:default": [],
    }) + select({
        ":with_test_parts": [pkg + ":" + p for p, pkg in _TEST_PARTS.items()],
        "//conditions:default": [],
    }) + select({
        ":cube40_without_test_parts": ["//models/test_cuboids:test_cuboid_40x40x40"],
        ":unload_without_test_parts": [_TEST_PARTS[p] + ":" + p for p in _UNLOAD_PARTS],
        "//conditions:default": [],
    }) + select({
        ":with_printer_service": [
            "//services/prusalink:prusalink_service",
            "//skills/printer:lower_printer_bed",
            "//skills/printer:read_printer_status",
            "//skills/printer:wait_for_printer_ready",
            "//skills/printer:read_job_model",
            "//skills/printer:wait_for_job_model",
        ],
        "//conditions:default": [],
    }),
    default_operation_mode = select({
        ":rebot_hardware_real": "real",
        "//conditions:default": "sim",
    }),
    instances = [
        ":flowstate_ros_bridge",
        ":motion_planner_service",
        ":rebot_nvidia_pose_estimator_service",
        ":printer",
        ":rebot",
        ":rebot_icon",
        ":rebot_ground",
        ":rebot_printed_part",
        ":train_service",
    ] + select({
        # Two wrist D415s, never both: the real arm's, at its measured mount,
        # and the simulated arm's (research/HANDOFF.md 5i, open items).
        ":rebot_real_realsense": [
            ":rebot_realsense_camera",
            ":realsense_driver_instance",
        ],
        ":camera_realsense": [
            ":wrist_camera",
            ":wrist_camera_mount",
        ],
        "//conditions:default": [
            ":orbbec_camera",
            ":orbbec_gemini_driver",
        ],
    }) + select({
        ":rebot_hardware_real": [
            ":rebot_gripper_object",
        ],
        "//conditions:default": [
            ":gazebo_simulator",
            ":rebot_gripper",
        ],
    }) + select({
        ":with_test_parts": [":" + p for p in _TEST_PARTS],
        "//conditions:default": [],
    }) + select({
        ":cube40_without_test_parts": [":test_cuboid_40x40x40"],
        ":unload_without_test_parts": [":" + p for p in _UNLOAD_PARTS],
        "//conditions:default": [],
    }) + select({
        # One instance per registered printer, else the default one.
        ":with_printer_service": [
            "//services/prusalink:" + p["instance"]
            for p in PRINTERS
        ] or ["//services/prusalink:prusalink_instance"],
        "//conditions:default": [],
    }),
    object_world_updates = [
        "//configs:rebot/rebot.attachments.updates.pbtxt",
        "//configs:rebot/rebot_ground.updates.pbtxt",
        "//configs:rebot/printer.updates.pbtxt",
        "//configs:rebot/printed_part.updates.pbtxt",
        "//configs:rebot/scene.updates.pbtxt",
    ] + select({
        # The D415 at the mount measured on the real arm, and the view
        # computed for it; the simulated arm's D415 at its studied mount.
        ":rebot_real_realsense": [
            "//configs:rebot/real_arm/realsense_mount.updates.pbtxt",
            "//configs:rebot/real_arm/view.updates.pbtxt",
        ],
        ":camera_realsense": ["//configs:rebot/wrist_camera_d415.updates.pbtxt"],
        "//conditions:default": ["//configs:rebot/orbbec_gemini.updates.pbtxt"],
    }) + select({
        # The real arm's A, in the air in front of the printer (the part is
        # dropped there), and its home off the shoulder's stop.
        ":rebot_hardware_real": [
            "//configs:rebot/real_arm/a_frames.updates.pbtxt",
            "//configs:rebot/real_arm/named_configurations.updates.pbtxt",
        ],
        "//conditions:default": [],
    }) + select({
        ":with_test_parts": ["//configs:rebot/test_parts.updates.pbtxt"],
        "//conditions:default": [],
    }) + select({
        "//models/printer:door_open": ["//configs:rebot/printer_door_open.updates.pbtxt"],
        "//models/printer:door_closed": ["//configs:rebot/printer_door_closed.updates.pbtxt"],
    }) + select({
        "//models/printer:layout_door_test": ["//configs:rebot/printer_door_test.updates.pbtxt"],
        # The real cell's printer placement in the simulated cell, and the
        # real arm's home turned left
        # (research/REAL_ARM.md#4-door-open-and-close).
        "//models/printer:layout_real_cell": [
            "//configs:rebot/printer_real_cell.updates.pbtxt",
            "//configs:rebot/real_arm/named_configurations.updates.pbtxt",
        ],
        "//conditions:default": [],
    }) + select({
        # The real cell's printer where it was measured (2026-12-18), over
        # the printer layout files above.
        ":rebot_hardware_real": [
            "//configs:rebot/real_arm/printer.updates.pbtxt",
        ],
        "//conditions:default": [],
    }) + select({
        # Last on purpose: it overrides the printer and part poses of the
        # printer layout files above.
        "//models/printer:layout_cube40": ["//configs:rebot/cube40.updates.pbtxt"],
        "//models/printer:layout_unload": ["//configs:rebot/printer_unload.updates.pbtxt"],
        "//conditions:default": [],
    }),
)

intrinsic_asset_instance(
    name = "rebot",
    asset = "ai.intrinsic.rebot_b601_rs",
    instance_name = "rebot",
)

intrinsic_asset_instance(
    name = "rebot_gripper",
    asset = "ai.intrinsic.rebot_b601_rs_gripper",
    config = "//configs:rebot/gripper.instance.pbtxt",
    instance_name = "gripper",
)

# The gripper's geometry alone, for the real arm (--//:rebot_hardware=real),
# under the same instance name as the simulated gripper device.
intrinsic_asset_instance(
    name = "rebot_gripper_object",
    asset = "ai.intrinsic.rebot_b601_rs_gripper_scene_object",
    instance_name = "gripper",
)

intrinsic_asset_instance(
    name = "rebot_printed_part",
    asset = "ai.intrinsic.rebot_printed_part",
    instance_name = "rebot_printed_part",
)

[
    intrinsic_asset_instance(
        name = c,
        asset = "ai.intrinsic." + c,
        instance_name = c,
    )
    for c in _TEST_PARTS
]

intrinsic_asset_instance(
    name = "rebot_ground",
    asset = "ai.intrinsic.rebot_ground",
    instance_name = "rebot_ground",
)

# omts_solution's pose estimator with a smaller FoundationPose batch, which the
# 16 GB GPU needs (configs/rebot/nvidia_pose_estimator_config.textproto). The
# D415's sensor ids differ from the Orbbec's, so it takes the config that
# perception_check_solution uses for it.
intrinsic_asset_instance(
    name = "rebot_nvidia_pose_estimator_service",
    asset = "ai.intrinsic.nvidia_pose_estimator_service",
    instance_name = "nvidia_pose_estimator_service",
    # The D415's sensor ids differ from the Orbbec's.
    service_config = select({
        ":camera_realsense": "//configs:perception_check/nvidia_pose_estimator_config.textproto",
        "//conditions:default": "//configs:rebot/nvidia_pose_estimator_config.textproto",
    }),
)

# The real arm's wrist D415 (--//:rebot_hardware=real --//:camera=realsense
# --//:realsense_driver), mounted by configs/rebot/real_arm/realsense_mount.
# It is the camera perception_check_solution was checked with, so it shares
# that device config (its serial).
intrinsic_asset_instance(
    name = "rebot_realsense_camera",
    asset = "ai.omts.realsense_d415",
    instance_name = "realsense_camera",
    service_config = "//configs:perception_check/realsense_device_config.textproto",
)

# The simulated arm's wrist D415 (--//:camera=realsense) and the arm that
# holds it. The device config is the real camera's (its serial); the
# simulation ignores it.
intrinsic_asset_instance(
    name = "wrist_camera",
    asset = "ai.omts.realsense_d415",
    instance_name = "wrist_camera",
    service_config = "//configs:perception_check/realsense_device_config.textproto",
)

intrinsic_asset_instance(
    name = "wrist_camera_mount",
    asset = "ai.omts.realsense_d415_mount",
    instance_name = "wrist_camera_mount",
)

intrinsic_asset_instance(
    name = "rebot_icon",
    asset = "ai.intrinsic.generic_realtime_control_service",
    instance_name = "icon",
    service_config = select({
        ":rebot_hardware_real": "//configs:rebot/real_icon_config.textproto",
        "//conditions:default": "//configs:rebot/icon_config.textproto",
    }),
)

intrinsic_asset_instance(
    name = "enclosure",
    asset = select({
        ":is_lab_bb_01": "ai.intrinsic.caw_enclosure",
        "//conditions:default": "ai.intrinsic.omts_enclosure",
    }),
    instance_name = "enclosure",
)

intrinsic_asset_instance(
    name = "printer",
    asset = "ai.intrinsic.printer",
    instance_name = "printer",
)

intrinsic_asset_instance(
    name = "camera_mount",
    asset = "ai.intrinsic.camera_mount",
)

intrinsic_asset_instance(
    name = "robotiq_pinch_gripper",
    asset = "ai.intrinsic.robotiq_gripper",
    instance_name = "gripper",
)

intrinsic_asset_instance(
    name = "raw_stock_2x3x5",
    asset = "ai.intrinsic.raw_stock_2x3x5",
)

intrinsic_asset_instance(
    name = "charuco_9x12_30mm_22mm_dict_5x5",
    asset = "ai.intrinsic.charuco_9x12_30mm_22mm_dict_5x5",
)

intrinsic_asset_instance(
    name = "charuco_9x14_20mm_15mm_dict_5x5",
    asset = "ai.intrinsic.charuco_9x14_20mm_15mm_dict_5x5",
)

intrinsic_asset_instance(
    name = "gazebo_simulator",
    asset = "ai.intrinsic.gazebo_simulator",
)

intrinsic_asset_instance(
    name = "calibration_service_instance",
    asset = "ai.intrinsic.calibration_service",
    instance_name = "calibration_service",
)

intrinsic_asset_instance(
    name = "icon",
    asset = "ai.intrinsic.generic_realtime_control_service",
    instance_name = "icon",
    service_config = select({
        ":is_lab_bb_01": "//configs:lab_bb_01/icon_config.textproto",
        "//conditions:default": "//configs:omts/icon_config.textproto",
    }),
)

intrinsic_asset_instance(
    name = "ur_module",
    asset = select({
        ":is_lab_bb_01": "ai.intrinsic.ur3e_hardware_module_core",
        "//conditions:default": "ai.intrinsic.ur5e_hardware_module_core",
    }),
    instance_name = "ur_module",
    service_config = select({
        ":is_lab_bb_01": "//configs:lab_bb_01/ur_module_config.textproto",
        "//conditions:default": "//configs:omts/ur_module_config.textproto",
    }),
)

# A camera and nothing else, in real mode: captures images from the real camera
# --//:camera picks, with no arm and no simulation, to check pose estimation on
# plain boxes, the 40 mm cube and the Benchy (research/tools/register_box.py,
# estimate_box.py). The camera is
# under the one instance name "perception_camera" whichever camera it is.
# --//:realsense_driver also needs --//:camera=realsense (see the flags above).
intrinsic_solution(
    name = "perception_check_solution",
    assets = [
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/skills:capture_images_skill",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/skills/multi_view:estimate_pose_multi_view_skill",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/ioc_train_service:ioc_train_service_asset",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:nvidia_pose_estimator_service_asset",
        "//models/perception_box:perception_box_140x90x50",
        "//models/perception_box:perception_box_60x54x48",
        "//models/perception_box:perception_box_25x25x25",
        "//models/test_cuboids:test_cuboid_40x40x40",
        "//models/test_benchy:test_benchy",
        "//skills/perception:register_pose_estimator_skill",
    ] + select({
        ":camera_realsense": [
            "//models/realsense_d415:realsense_d415_hardware_device",
        ],
        "//conditions:default": [
            "@intrinsic-core//intrinsic_perception/intrinsic/perception/cameras/hardware_devices:orbbec_gemini_335le_hardware_device",
            ":orbbec_gemini_driver_asset",
        ],
    }) + select({
        # The estimator's models, as in rebot_solution (opt in: they need a
        # local SAM 3 export, research/REBOT_OMTS_APP.md).
        ":with_perception_models": [
            "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:foundationpose_model_data_asset_bundle",
            "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:foundationstereo_model_data_asset_bundle",
            "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:sam3_model_data_asset",
        ],
        "//conditions:default": [],
    }) + select(
        {
            ":camera_realsense_with_driver": [":realsense_driver_asset"],
            ":camera_realsense": [],
            ":camera_orbbec_without_driver": [],
        },
        no_match_error = _REALSENSE_DRIVER_NEEDS_CAMERA,
    ),
    default_operation_mode = "real",
    instances = [
        ":perception_box",
        ":perception_box_cube",
        ":perception_box_small_cube",
        ":test_cuboid_40x40x40",
        ":perception_check_pose_estimator_service",
        ":test_benchy",
        ":train_service",
    ] + select({
        ":camera_realsense": [":realsense_perception_camera"],
        "//conditions:default": [
            ":orbbec_perception_camera",
            ":orbbec_gemini_driver",
        ],
    }) + select(
        {
            ":camera_realsense_with_driver": [":realsense_driver_instance"],
            ":camera_realsense": [],
            ":camera_orbbec_without_driver": [],
        },
        no_match_error = _REALSENSE_DRIVER_NEEDS_CAMERA,
    ),
)

# The RealSense driver as a service (services/realsense_driver/), built
# locally; see --//:realsense_driver. Its default config serves every
# RealSense camera on the node.
imported_asset_bundle(
    name = "realsense_driver_asset",
    bundle = "@realsense_driver_bundle//:realsense_driver.bundle.tar",
    manifest = "//configs:common/realsense_driver_manifest.textproto",
    # The bundle is a local file (--repo_env=REALSENSE_DRIVER_BUNDLE): without
    # it this target fails, so a plain `bazel build //...` must skip it.
    tags = ["manual"],
)

intrinsic_asset_instance(
    name = "realsense_driver_instance",
    asset = "ai.omts.realsense_driver",
    instance_name = "realsense_driver",
)

intrinsic_asset_instance(
    name = "perception_box",
    asset = "ai.omts.perception_box_140x90x50",
    instance_name = "perception_box",
)

intrinsic_asset_instance(
    name = "perception_box_cube",
    asset = "ai.omts.perception_box_60x54x48",
    instance_name = "perception_box_60x54x48",
)

intrinsic_asset_instance(
    name = "perception_box_small_cube",
    asset = "ai.omts.perception_box_25x25x25",
    instance_name = "perception_box_25x25x25",
)

# The estimator for perception_check_solution. Its sensor_routing names the
# camera's sensor ids, which differ between the cameras, so the config follows
# --//:camera: the RealSense's ids (a short override of the default config) or,
# for the Orbbec, the rebot cell's config, whose ids are the Orbbec's.
intrinsic_asset_instance(
    name = "perception_check_pose_estimator_service",
    asset = "ai.intrinsic.nvidia_pose_estimator_service",
    instance_name = "nvidia_pose_estimator_service",
    service_config = select({
        ":camera_realsense": "//configs:perception_check/nvidia_pose_estimator_config.textproto",
        "//conditions:default": "//configs:rebot/nvidia_pose_estimator_config.textproto",
    }),
)

intrinsic_asset_instance(
    name = "orbbec_perception_camera",
    asset = "ai.intrinsic.orbbec_gemini_335le",
    instance_name = "perception_camera",
    service_config = "//configs:omts/gemini_device_config.textproto",
)

intrinsic_asset_instance(
    name = "realsense_perception_camera",
    asset = "ai.omts.realsense_d415",
    instance_name = "perception_camera",
    service_config = "//configs:perception_check/realsense_device_config.textproto",
)

intrinsic_asset_instance(
    name = "orbbec_camera",
    asset = "ai.intrinsic.orbbec_gemini_335le",
    instance_name = "orbbec_camera",
    service_config = select({
        ":is_lab_bb_01": "//configs:lab_bb_01/gemini_device_config.textproto",
        "//conditions:default": "//configs:omts/gemini_device_config.textproto",
    }),
)

intrinsic_asset_instance(
    name = "motion_planner_service",
    asset = "ai.intrinsic.motion_planner_service",
    instance_name = "motion_planner_service",
)

intrinsic_asset_instance(
    name = "nvidia_pose_estimator_service",
    asset = "ai.intrinsic.nvidia_pose_estimator_service",
    instance_name = "nvidia_pose_estimator_service",
)

intrinsic_asset_instance(
    name = "train_service",
    asset = "ai.intrinsic.ioc_train_service",
    instance_name = "train_service",
)

imported_asset_bundle(
    name = "flowstate_ros_bridge_asset",
    bundle = "@flowstate_ros_bridge_bundle//:flowstate_ros_bridge.bundle.tar",
    manifest = "//configs:common/flowstate_ros_bridge_manifest.textproto",
)

intrinsic_asset_instance(
    name = "flowstate_ros_bridge",
    asset = "ai.intrinsic.flowstate_ros_bridge",
    instance_name = "flowstate_ros_bridge",
)

# assetlocalinfogen parses skill manifests as binary proto, so the manifest is
# taken straight out of the bundle rather than being maintained as a checked-in
# copy that could drift from the released tarball.
genrule(
    name = "hand_e_gripper_cmd_skill_manifest",
    srcs = ["@hand_e_gripper_cmd_skill_bundle//:hand_e_gripper_cmd_skill.bundle.tar"],
    outs = ["hand_e_gripper_cmd_skill_manifest.binpb"],
    cmd = "tar -xOf $< skill_manifest.binpb > $@",
)

genrule(
    name = "hand_e_gripper_cmd_skill_fds",
    srcs = ["@hand_e_gripper_cmd_skill_bundle//:hand_e_gripper_cmd_skill.bundle.tar"],
    outs = ["hand_e_gripper_cmd_skill_fds.binpb"],
    cmd = "tar -xOf $< descriptors-transitive-descriptor-set.proto.bin > $@",
)

imported_asset_bundle(
    name = "hand_e_gripper_cmd_skill_asset",
    asset_type = "ASSET_TYPE_SKILL",
    bundle = "@hand_e_gripper_cmd_skill_bundle//:hand_e_gripper_cmd_skill.bundle.tar",
    file_descriptor_set = ":hand_e_gripper_cmd_skill_fds.binpb",
    manifest = ":hand_e_gripper_cmd_skill_manifest.binpb",
)

genrule(
    name = "moveit_plan_grasp_skill_manifest",
    srcs = ["@moveit_plan_grasp_skill_bundle//:moveit_plan_grasp_skill.bundle.tar"],
    outs = ["moveit_plan_grasp_skill_manifest.binpb"],
    cmd = "tar -xOf $< skill_manifest.binpb > $@",
)

genrule(
    name = "moveit_plan_grasp_skill_fds",
    srcs = ["@moveit_plan_grasp_skill_bundle//:moveit_plan_grasp_skill.bundle.tar"],
    outs = ["moveit_plan_grasp_skill_fds.binpb"],
    cmd = "tar -xOf $< descriptors-transitive-descriptor-set.proto.bin > $@",
)

imported_asset_bundle(
    name = "moveit_plan_grasp_skill_asset",
    asset_type = "ASSET_TYPE_SKILL",
    bundle = "@moveit_plan_grasp_skill_bundle//:moveit_plan_grasp_skill.bundle.tar",
    file_descriptor_set = ":moveit_plan_grasp_skill_fds.binpb",
    manifest = ":moveit_plan_grasp_skill_manifest.binpb",
)

solution_manifest_only(
    name = "omts_solution_manifest",
    extra_manifests = [
        ":BUILD",
        ":hand_e_gripper_cmd_skill_manifest",
        ":moveit_plan_grasp_skill_manifest",
    ],
    skills = _OMTS_SKILL_ASSETS,
)

imported_asset_bundle(
    name = "hand_e_gripper_service_asset",
    bundle = "@hand_e_gripper_service_bundle//:hand_e_gripper_service.bundle.tar",
    manifest = "//configs:common/hande_gripper_service_manifest.textproto",
)

intrinsic_asset_instance(
    name = "hand_e_gripper_service",
    asset = "ai.intrinsic.hande_gripper_aquarium_hande_gripper_launch_xml",
    instance_name = "hande_gripper",
)

imported_asset_bundle(
    name = "orbbec_gemini_driver_asset",
    bundle = "@orbbec_gemini_driver_bundle//:orbbec_gemini_driver.bundle.tar",
    manifest = "//configs:common/orbbec_gemini_driver_manifest.textproto",
)

intrinsic_asset_instance(
    name = "orbbec_gemini_driver",
    asset = "ai.intrinsic.orbbec_gemini_driver",
    instance_name = "orbbec_gemini_driver",
)
