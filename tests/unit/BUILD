load("@com_google_protobuf//bazel:py_proto_library.bzl", "py_proto_library")
load("@intrinsic-core//bazel:python.bzl", "py_library", "py_test")
load("//bazel:solution_manifest.bzl", "solution_manifest_only")

package(default_visibility = ["//visibility:public"])

py_test(
    name = "test_printer_skills",
    srcs = ["test_printer_skills.py"],
    deps = [
        "//services/prusalink:client",
        "//services/prusalink:prusalink_py_pb2",
        "//services/prusalink:server",
        "//skills/printer:printer_skills",
        "//skills/printer:read_printer_status_py_pb2",
        "//tools/mock_printer:mock_printer_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_absl_py//absl/testing:parameterized",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_canceller",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/testing:skill_test_utils",
        "@intrinsic_apis//intrinsic/resources/proto:resource_handle_py_pb2",
    ],
)

py_test(
    name = "test_prusalink",
    srcs = ["test_prusalink.py"],
    data = ["//services/prusalink:prusalink_server"],
    deps = [
        "//services/prusalink:client",
        "//services/prusalink:main_lib",
        "//services/prusalink:prusalink_py_pb2",
        "//services/prusalink:prusalink_py_pb2_grpc",
        "//services/prusalink:server",
        "//tools/mock_printer:mock_printer_lib",
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_absl_py//absl/testing:parameterized",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic_apis//intrinsic/resources/proto:runtime_context_py_pb2",
    ],
)

# buildifier: disable=LANG_proto_library-colocation
py_proto_library(
    name = "hal_adio_part_config_py_pb2",
    deps = ["@intrinsic_apis//intrinsic/icon/control/parts/hal/adio_part:hal_adio_part_config_proto"],
)

# buildifier: disable=LANG_proto_library-colocation
py_proto_library(
    name = "hal_arm_part_config_py_pb2",
    deps = ["@intrinsic_apis//intrinsic/icon/control/parts/hal/arm_part:hal_arm_part_config_proto"],
)

# buildifier: disable=LANG_proto_library-colocation
py_proto_library(
    name = "hal_force_torque_sensor_part_config_py_pb2",
    deps = ["@intrinsic_apis//intrinsic/icon/control/parts/hal/force_torque_sensor_part:hal_force_torque_sensor_part_config_proto"],
)

# buildifier: disable=LANG_proto_library-colocation
py_proto_library(
    name = "hardware_module_config_py_pb2",
    deps = ["@intrinsic_apis//intrinsic/icon/hal/proto:hardware_module_config_proto"],
)

# buildifier: disable=LANG_proto_library-colocation
py_proto_library(
    name = "ur_module_config_py_pb2",
    deps = ["@intrinsic-core//intrinsic_control/intrinsic/icon/hardware_modules/universal_robots:config_proto"],
)

py_test(
    name = "test_urdf_to_sdf",
    srcs = ["test_urdf_to_sdf.py"],
    deps = [
        "//tools/models:urdf_to_sdf_lib",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_door_model",
    srcs = ["test_door_model.py"],
    data = [
        "//configs:rebot/printer_door_closed.updates.pbtxt",
        "//configs:rebot/printer_door_test.updates.pbtxt",
        "//models/printer:3d_printer.sdf",
        "//models/printer:door.obj",
        "//models/printer:door_handle",
        "//models/rebot_b601_rs_gripper:rebot_b601_rs_gripper_meshes",
    ],
    deps = [
        "//src/core:door",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_door_tools",
    srcs = ["test_door_tools.py"],
    data = ["//configs:all_configs"],
    deps = [
        "//src/core:config",
        "//src/core:door",
        "//tools/printer:control_door_lib",
        "//tools/printer:open_door_bt_lib",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_setup_printer",
    srcs = ["test_setup_printer.py"],
    deps = [
        "//services/prusalink:client",
        "//tools/printer:setup_printer_lib",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_printer_profiles",
    srcs = ["test_printer_profiles.py"],
    deps = [
        "//src/core:printer_profiles",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_printer_watch",
    srcs = ["test_printer_watch.py"],
    data = ["//configs:all_configs"],
    deps = [
        "//src/behaviors:printer_watch",
        "//src/core:config",
        "//src/core:printer_profiles",
        "//src/hardware:gripper",
        "//src/hardware:robot",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic_apis//intrinsic/executive/proto:behavior_tree_py_pb2",
    ],
)

py_test(
    name = "test_joint_fit",
    srcs = ["test_joint_fit.py"],
    deps = [
        "//skills/world:joint_fit",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_sync_door",
    srcs = ["test_sync_door.py"],
    deps = [
        "//src/core:door",
        "//tools/printer:sync_door_lib",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

# The real parameter schemas of the skills the door tree calls, so the test
# builds it with SBL-generated skill classes (no bundles are built).
solution_manifest_only(
    name = "open_door_skill_asset_infos",
    skills = [
        "//skills/motion:generate_arc_frames",
        "//skills/perception:detect_aruco_markers_skill",
        "@intrinsic-core//incode/motion_planning/skills:move_robot_skill",
        "@intrinsic-core//incode/motion_planning/skills:preplan_motion_skill",
        "@intrinsic-core//intrinsic/skills/apps:update_world_skill",
    ],
)

py_test(
    name = "test_open_door_behavior",
    srcs = ["test_open_door_behavior.py"],
    data = [
        ":open_door_skill_asset_infos",
        "//configs:all_configs",
    ],
    deps = [
        "//src/behaviors:open_door",
        "//src/core:config",
        "//src/core:door",
        "//src/hardware:gripper",
        "//src/hardware:robot",
        "//src/utils:math_utils",
        "//tools/printer:close_door_bt_lib",
        "//tools/printer:open_door_bt_lib",
        "@ai_intrinsic_sdks_pip_deps//pyyaml",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets/build_defs:asset_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:provided",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_service_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_updates_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/python:object_world_resources",
        "@intrinsic_apis//intrinsic/assets/proto:id_py_pb2",
        "@intrinsic_apis//intrinsic/executive/proto:behavior_call_py_pb2",
        "@intrinsic_apis//intrinsic/executive/proto:behavior_tree_py_pb2",
        "@intrinsic_apis//intrinsic/icon/proto:joint_space_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:pose_py_pb2",
        "@intrinsic_apis//intrinsic/resources/proto:resource_handle_py_pb2",
        "@intrinsic_apis//intrinsic/skills/proto:equipment_py_pb2",
    ],
)

py_test(
    name = "test_aruco_pose",
    srcs = ["test_aruco_pose.py"],
    deps = [
        "//skills/perception:aruco_pose",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_detect_aruco_markers",
    srcs = ["test_detect_aruco_markers.py"],
    deps = [
        "//skills/perception:aruco_pose",
        "//skills/perception:aruco_skills",
        "//skills/perception:detect_aruco_markers_py_pb2",
        "//src/core:door",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:proto_conversion",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_py_pb2",
    ],
)

# generate_arc_frames' maths against the retired scripted tool's knob_matrix,
# kept in the test as the reference.
py_test(
    name = "test_arc_frames_math",
    srcs = ["test_arc_frames_math.py"],
    deps = [
        "//skills/motion:arc_math",
        "//src/core:door",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_arc_frames_skill",
    srcs = ["test_arc_frames_skill.py"],
    deps = [
        "//skills/motion:arc_frames_skill",
        "//skills/motion:arc_math",
        "//skills/motion:generate_arc_frames_py_pb2",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:proto_conversion",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/testing:skill_test_utils",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_service_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/python:object_world_client",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_py_pb2",
    ],
)

py_test(
    name = "test_tray",
    srcs = ["test_tray.py"],
    deps = [
        "//src/core:tray",
        "//src/core:types",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_workpiece",
    srcs = ["test_workpiece.py"],
    deps = [
        "//src/core:types",
        "//src/core:workcell",
        "//src/core:workpiece",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_infeed",
    srcs = ["test_infeed.py"],
    deps = [
        "//src/core:config",
        "//src/core:infeed",
        "//src/core:tray",
        "//src/core:types",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_hardware_adapters",
    srcs = ["test_hardware_adapters.py"],
    data = ["//configs:all_configs"],
    deps = [
        "//skills/grasp:plan_cuboid_grasp_py_pb2",
        "//skills/world:sync_joints_from_icon_py_pb2",
        "//src/core:config",
        "//src/core:types",
        "//src/hardware:gripper",
        "//src/hardware:known_pose",
        "//src/hardware:machine",
        "//src/hardware:robot",
        "//src/hardware:vision",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/python:object_world_resources",
        "@intrinsic_apis//intrinsic/executive/proto:behavior_call_py_pb2",
        "@intrinsic_apis//intrinsic/hardware/gripper/eoat:eoat_service_py_pb2",
    ],
)

py_test(
    name = "test_behaviors",
    srcs = ["test_behaviors.py"],
    data = [
        "//:omts_solution_manifest",
        "//configs:all_configs",
    ],
    deps = [
        "//src/behaviors:machine_tending_bt",
        "//src/core:config",
        "//src/core:infeed",
        "//src/core:types",
        "//src/core:workpiece",
        "//src/hardware:grasping",
        "//src/hardware:gripper",
        "//src/hardware:machine",
        "//src/hardware:robot",
        "//src/hardware:vision",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets/build_defs:asset_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:proto_building",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:provided",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_service_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/python:object_world_resources",
        "@intrinsic_apis//intrinsic/assets/proto:asset_type_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto:id_py_pb2",
        "@intrinsic_apis//intrinsic/executive/proto:behavior_tree_py_pb2",
        "@intrinsic_apis//intrinsic/executive/proto:proto_builder_py_pb2",
        "@intrinsic_apis//intrinsic/resources/proto:resource_handle_py_pb2",
        "@intrinsic_apis//intrinsic/skills/proto:equipment_py_pb2",
        "@intrinsic_apis//intrinsic/skills/proto:skill_manifest_py_pb2",
    ],
)

py_test(
    name = "test_move_to_frame",
    srcs = ["test_move_to_frame.py"],
    deps = [
        "//src/core:config",
        "//src/hardware:robot",
        "//tools/jogging:move_to_frame_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:worlds",
    ],
)

py_test(
    name = "test_move_to_joint",
    srcs = ["test_move_to_joint.py"],
    deps = [
        "//src/core:config",
        "//src/core:types",
        "//src/utils:world_utils",
        "//tools/jogging:jog_interactive_lib",
        "//tools/jogging:move_to_joint_lib",
        "//tools/jogging:store_joint_config_lib",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

alias(
    name = "test_store_joint_config",
    actual = ":test_move_to_joint",
)

py_test(
    name = "test_store_frame",
    srcs = ["test_store_frame.py"],
    deps = [
        "//src/utils:world_utils",
        "//tools/jogging:store_frame_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_updates_py_pb2",
    ],
)

py_test(
    name = "test_script_utils",
    srcs = ["test_script_utils.py"],
    deps = [
        "//src/utils:dynamic_frame_calculator",
        "//src/utils:script_utils",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_control_gripper",
    srcs = ["test_control_gripper.py"],
    deps = [
        "//src/core:config",
        "//src/hardware:gripper",
        "//tools/gripper:control_gripper_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
    ],
)

py_test(
    name = "test_control_machine",
    srcs = ["test_control_machine.py"],
    deps = [
        "//src/core:config",
        "//src/hardware:machine",
        "//tools/machine:control_machine_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
    ],
)

py_test(
    name = "test_apply_scene_updates",
    srcs = ["test_apply_scene_updates.py"],
    data = [
        "//:BUILD",
        "//configs:all_configs",
    ],
    deps = [
        ":root_build",
        "//src/utils:world_utils",
        "//tools/world:apply_scene_updates_lib",
        "//tools/world:inspect_world_lib",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_edit_frames_rviz",
    srcs = ["test_edit_frames_rviz.py"],
    deps = [
        "//src/utils:world_utils",
        "//tools/world:edit_frames_rviz_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:proto_conversion",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_updates_py_pb2",
    ],
)

py_test(
    name = "test_execution_utils",
    srcs = ["test_execution_utils.py"],
    deps = [
        "//src/core:types",
        "//src/utils:execution_utils",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
    ],
)

py_test(
    name = "test_world_configs",
    srcs = ["test_world_configs.py"],
    data = [
        "//configs:all_configs",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator:configs/default_config.textproto",
    ],
    deps = [
        ":hal_adio_part_config_py_pb2",
        ":hal_arm_part_config_py_pb2",
        ":hal_force_torque_sensor_part_config_py_pb2",
        ":hardware_module_config_py_pb2",
        ":ur_module_config_py_pb2",
        "//src/core:config",
        "//tools/world:apply_scene_updates_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator/proto:nvidia_service_config_py_pb2",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/skills/calibration:sample_calibration_poses_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_updates_py_pb2",
        "@intrinsic_apis//intrinsic/assets/services/proto:service_manifest_py_pb2",
        "@intrinsic_apis//intrinsic/icon/server/config:icon_main_config_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:camera_config_py_pb2",
        "@intrinsic_apis//intrinsic/scene/proto/v1:scene_object_updates_py_pb2",
    ],
)

py_test(
    name = "test_calibrate_camera",
    srcs = ["test_calibrate_camera.py"],
    deps = [
        "//tools/calibration:calibrate_camera_lib",
        "//tools/world:apply_scene_updates_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_updates_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:camera_to_robot_calibration_py_pb2",
    ],
)

py_test(
    name = "test_sample_calibration_poses",
    srcs = ["test_sample_calibration_poses.py"],
    deps = [
        "//tools/calibration:sample_calibration_poses_lib",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_update_robot_kinematics",
    srcs = ["test_update_robot_kinematics.py"],
    deps = [
        "//tools/calibration:update_robot_kinematics_lib",
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic/world/service/robot_calibration:robot_update_service_py_pb2",
        "@intrinsic-core//intrinsic/world/service/robot_calibration:robot_update_service_py_pb2_grpc",
    ],
)

py_test(
    name = "test_config",
    srcs = ["test_config.py"],
    data = ["//configs:all_configs"],
    deps = [
        "//src:omts_app",
        "//src/core:config",
        "//src/core:types",
        "//src/hardware:grasp_planners",
        "//src/hardware:grasping",
        "@ai_intrinsic_sdks_pip_deps//pyyaml",
        "@com_google_absl_py//absl:app",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/executive/proto:run_metadata_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
    ],
)

py_test(
    name = "test_dynamic_frame_calculator",
    srcs = ["test_dynamic_frame_calculator.py"],
    deps = [
        "//src/utils:dynamic_frame_calculator",
        "//src/utils:math_utils",
        "//src/utils:random_placement",
        "//src/utils:script_utils",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
    ],
)

py_test(
    name = "test_check_icon_jaws",
    srcs = ["test_check_icon_jaws.py"],
    deps = [
        "//skills/gripper:check_icon_jaws",
        "//skills/gripper:check_icon_jaws_py_pb2",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_py_pb2",
    ],
)

py_test(
    name = "test_jaw_wait",
    srcs = ["test_jaw_wait.py"],
    deps = [
        "//skills/gripper:jaw_wait",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_move_icon_jaws",
    srcs = ["test_move_icon_jaws.py"],
    deps = [
        "//skills/gripper:move_icon_jaws",
        "//skills/gripper:move_icon_jaws_py_pb2",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_py_pb2",
    ],
)

py_test(
    name = "test_gcode_to_stl",
    srcs = ["test_gcode_to_stl.py"],
    data = glob(["testdata/*"]),
    deps = [
        "//tools/printer:gcode_to_stl_lib",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_mock_printer",
    srcs = ["test_mock_printer.py"],
    data = glob(["testdata/*"]),
    deps = [
        "//tools/mock_printer:mock_printer_lib",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_discovery",
    srcs = ["test_discovery.py"],
    deps = [
        "//services/prusalink:discovery",
        "//tools/mock_printer:mock_printer_lib",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_jobwatch",
    srcs = ["test_jobwatch.py"],
    data = glob(["testdata/*"]),
    deps = [
        "//services/prusalink:client",
        "//services/prusalink:jobwatch",
        "//services/prusalink:prusalink_py_pb2",
        "//services/prusalink:prusalink_py_pb2_grpc",
        "//services/prusalink:server",
        "//tools/mock_printer:mock_printer_lib",
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_protobuf//:protobuf_python",
    ],
)

py_test(
    name = "test_job_model_skills",
    srcs = ["test_job_model_skills.py"],
    data = glob(["testdata/*"]),
    deps = [
        "//services/prusalink:client",
        "//services/prusalink:jobwatch",
        "//services/prusalink:server",
        "//skills/printer:job_model_py_pb2",
        "//skills/printer:job_model_skills",
        "//tools/mock_printer:mock_printer_lib",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_canceller",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/testing:skill_test_utils",
        "@intrinsic_apis//intrinsic/resources/proto:resource_handle_py_pb2",
    ],
)

py_test(
    name = "test_register_pose_estimator",
    srcs = ["test_register_pose_estimator.py"],
    deps = [
        "//skills/perception:register_pose_estimator",
        "//skills/perception:register_pose_estimator_py_pb2",
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_googleapis//google/longrunning:operations_py_proto",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets/proto:installed_assets_pb2_grpc",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets/proto:installed_assets_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_canceller",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/testing:skill_test_utils",
        "@intrinsic_apis//intrinsic/assets/proto:id_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:train_service_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:train_service_py_pb2_grpc",
    ],
)

py_test(
    name = "test_grasp_math",
    srcs = ["test_grasp_math.py"],
    deps = [
        "//src/core:grasp_math",
        "//src/utils:dynamic_frame_calculator",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
    ],
)

py_test(
    name = "test_plan_cuboid_grasp",
    srcs = ["test_plan_cuboid_grasp.py"],
    deps = [
        "//skills/grasp:plan_cuboid_grasp",
        "//skills/grasp:plan_cuboid_grasp_py_pb2",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:proto_conversion",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic_apis//intrinsic/math/proto:point_py_pb2",
    ],
)

py_test(
    name = "test_configure_cell",
    srcs = ["test_configure_cell.py"],
    deps = [
        "//skills/cell:configure_cell",
        "//skills/cell:configure_cell_py_pb2",
        "//src/core:drop_off",
        "//src/core:outfeed",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:proto_conversion",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic_apis//intrinsic/math/proto:point_py_pb2",
    ],
)

py_test(
    name = "test_fill_outfeed",
    srcs = ["test_fill_outfeed.py"],
    data = ["//configs:all_configs"],
    deps = [
        "//research/tools:fill_outfeed",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_outfeed",
    srcs = ["test_outfeed.py"],
    deps = [
        "//src/core:drop_off",
        "//src/core:outfeed",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_drop_off",
    srcs = ["test_drop_off.py"],
    deps = [
        "//research/tools:a_frames_lib",
        "//research/tools:cell",
        "//src/core:drop_off",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_cell_checks",
    srcs = ["test_cell_checks.py"],
    data = ["//configs:all_configs"],
    deps = [
        "//research/tools:cell",
        "//research/tools:cell_checks",
        "//research/tools:configure_cell",
        "//research/tools:fill_outfeed",
        "//src/core:outfeed",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

# ---- camera tools (research/tools: calibrate_scene, capture_camera, ...) ----

# synthetic_depth.py (a depth renderer) is listed in the srcs of the tests that
# use it.

py_test(
    name = "test_calibrate_scene",
    srcs = [
        "synthetic_depth.py",
        "test_calibrate_scene.py",
    ],
    deps = [
        "//research/tools:calibrate_scene",
        "//research/tools:tool_io",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

# --- Wiring tests of the cube cell and the RealSense camera -----------------
# (kept together: they read the root BUILD and the configs as text)

py_library(
    name = "root_build",
    testonly = True,
    srcs = ["root_build.py"],
)

py_test(
    name = "test_cube40_config",
    srcs = ["test_cube40_config.py"],
    data = [
        "//:BUILD",
        "//configs:all_configs",
    ],
    deps = [
        ":root_build",
        "//src/core:config",
        "@ai_intrinsic_sdks_pip_deps//pyyaml",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_updates_py_pb2",
    ],
)

py_test(
    name = "test_realsense_wiring",
    srcs = ["test_realsense_wiring.py"],
    data = [
        "//:BUILD",
        "//configs:all_configs",
        "//models/realsense_d415:realsense_d415.sdf",
        "//models/realsense_d415:realsense_d415_data_manifest.textproto",
        "//models/realsense_d415:realsense_d415_hardware_device_manifest.textproto",
        "//models/realsense_d415:realsense_d415_scene_object_manifest.textproto",
    ],
    deps = [
        ":root_build",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator/proto:nvidia_service_config_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:camera_config_py_pb2",
    ],
)

py_test(
    name = "test_cube40_reach",
    srcs = ["test_cube40_reach.py"],
    data = ["//configs:all_configs"],
    deps = [
        "//research/tools:cell",
        "//research/tools:kin",
        "//src/core:config",
        "//src/core:grasp_math",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_updates_py_pb2",
    ],
)

py_test(
    name = "test_tool_io",
    srcs = ["test_tool_io.py"],
    deps = [
        "//research/tools:tool_io",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_box_pose",
    srcs = [
        "synthetic_depth.py",
        "test_box_pose.py",
    ],
    deps = [
        "//research/tools:box_pose",
        "//research/tools:estimate_box",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_google_absl_py//absl/testing:absltest",
    ],
)

py_test(
    name = "test_camera_tools",
    srcs = [
        "synthetic_depth.py",
        "test_camera_tools.py",
    ],
    data = ["//configs:rebot/cube40.updates.pbtxt"],
    deps = [
        "//research/tools:box_pose",
        "//research/tools:calibration_to_scene",
        "//research/tools:capture_camera",
        "//research/tools:estimate_box",
        "//research/tools:register_box",
        "//research/tools:run_state",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@ai_intrinsic_sdks_pip_deps//pillow",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/executive/proto:run_metadata_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_test(
    name = "test_printer_distance_guard",
    srcs = ["test_printer_distance_guard.py"],
    deps = [
        "//research/tools:configure_cell",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)
# ---- end camera tools ----

py_test(
    name = "test_sync_joints_from_icon",
    srcs = ["test_sync_joints_from_icon.py"],
    deps = [
        "//skills/world:sync_joints_from_icon",
        "//skills/world:sync_joints_from_icon_py_pb2",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_py_pb2",
    ],
)

# ---- depth perception (locate_known_part, locate_door_handle) ----
py_library(
    name = "depth_scene",
    testonly = True,
    srcs = ["testdata/depth_scene.py"],
    deps = [
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@ai_intrinsic_sdks_pip_deps//opencv_python_headless",
    ],
)

py_test(
    name = "test_locate_known_part",
    size = "medium",
    srcs = ["test_locate_known_part.py"],
    deps = [
        ":depth_scene",
        "//skills/perception:depth_capture",
        "//skills/perception:known_part_pose",
        "//skills/perception:locate_known_part",
        "//skills/perception:locate_known_part_py_pb2",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:proto_conversion",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
    ],
)

py_test(
    name = "test_locate_door_handle",
    size = "medium",
    srcs = ["test_locate_door_handle.py"],
    deps = [
        ":depth_scene",
        "//skills/perception:depth_capture",
        "//skills/perception:door_handle_pose",
        "//skills/perception:locate_door_handle",
        "//skills/perception:locate_door_handle_py_pb2",
        "//src/core:door",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:proto_conversion",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
    ],
)
# ---- end depth perception ----

# The explore-and-unload flow (tools/printer/unload_printer): its trees, its
# sequencing and checks against a fake cell, and its helpers. No cluster.

py_library(
    name = "unload_fake_cell",
    testonly = True,
    srcs = ["unload_fake_cell.py"],
    deps = [
        "//src/core:config",
        "//src/core:door",
        "//src/core:poses",
        "//tools/printer:unload_flow",
    ],
)

py_test(
    name = "test_unload_flow",
    srcs = ["test_unload_flow.py"],
    deps = [
        ":unload_fake_cell",
        "//src/core:door",
        "//src/core:poses",
        "//tools/printer:unload_flow",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_absl_py//absl/testing:parameterized",
    ],
)

py_test(
    name = "test_unload_trees",
    srcs = ["test_unload_trees.py"],
    data = ["//configs:all_configs"],
    deps = [
        "//src/behaviors:explore_unload",
        "//src/behaviors:open_door",
        "//src/behaviors:pick",
        "//src/core:config",
        "//src/core:door",
        "//src/core:poses",
        "//src/hardware:gripper",
        "//src/hardware:robot",
        "@com_google_absl_py//absl/testing:absltest",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic_apis//intrinsic/executive/proto:behavior_call_py_pb2",
        "@intrinsic_apis//intrinsic/executive/proto:behavior_tree_py_pb2",
    ],
)

py_test(
    name = "test_unload_support",
    srcs = ["test_unload_support.py"],
    data = [
        "//configs:all_configs",
        "//models/rebot_b601_rs:rebot_b601_rs_limits.updates.pbtxt",
    ],
    deps = [
        ":unload_fake_cell",
        "//src/core:config",
        "//src/core:door",
        "//src/core:poses",
        "//src/hardware:gripper",
        "//src/utils:execution_utils",
        "//tools/printer:sync_door_lib",
        "//tools/printer:unload_printer_lib",
        "@ai_intrinsic_sdks_pip_deps//pyyaml",
        "@com_google_absl_py//absl/testing:absltest",
        "@intrinsic-core//intrinsic_sdk/intrinsic/executive/proto:run_metadata_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
    ],
)
