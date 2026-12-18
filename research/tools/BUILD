load("@intrinsic-core//bazel:python.bzl", "py_binary", "py_library")

package(default_visibility = ["//visibility:public"])

# Offline checks for the reBot cell (README.md). They read configs/rebot/ and
# the models from the checkout at run time (BUILD_WORKSPACE_DIRECTORY), so use
# `bazel run`.

py_library(
    name = "kin",
    srcs = ["kin.py"],
    deps = [
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@ai_intrinsic_sdks_pip_deps//scipy",
    ],
)

py_library(
    name = "cell",
    srcs = ["cell.py"],
    deps = [
        ":kin",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@ai_intrinsic_sdks_pip_deps//pyyaml",
    ],
)

py_binary(
    name = "grasp_clearance",
    srcs = ["grasp_clearance.py"],
    main = "grasp_clearance.py",
    deps = [
        ":cell",
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

py_binary(
    name = "config_clearance",
    srcs = ["config_clearance.py"],
    main = "config_clearance.py",
    deps = [
        ":cell",
        ":kin",
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

py_binary(
    name = "a_frames",
    srcs = ["a_frames.py"],
    main = "a_frames.py",
    deps = [
        ":cell",
        ":kin",
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

py_binary(
    name = "view_search",
    srcs = ["view_search.py"],
    main = "view_search.py",
    deps = [
        ":cell",
        ":kin",
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

py_binary(
    name = "release_drift",
    srcs = ["release_drift.py"],
    main = "release_drift.py",
)

py_binary(
    name = "door_angle",
    srcs = ["door_angle.py"],
    main = "door_angle.py",
)

py_binary(
    name = "cuboid_sweep",
    srcs = ["cuboid_sweep.py"],
    main = "cuboid_sweep.py",
    deps = [
        ":a_frames_lib",
        ":cell",
        ":kin",
        "//src/core:grasp_math",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@ai_intrinsic_sdks_pip_deps//scipy",
    ],
)

py_library(
    name = "a_frames_lib",
    srcs = ["a_frames.py"],
    deps = [
        ":cell",
        ":kin",
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

py_library(
    name = "cell_checks",
    srcs = ["cell_checks.py"],
    deps = [
        ":a_frames_lib",
        ":cell",
        ":cuboid_sweep",
        ":kin",
        "//src/core:outfeed",
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

py_binary(
    name = "configure_cell",
    srcs = ["configure_cell.py"],
    main = "configure_cell.py",
    deps = [
        ":a_frames_lib",
        ":cell",
        ":cell_checks",
        ":part_trial_lib",
        "//skills/cell:configure_cell_py_pb2",
        "//src/core:outfeed",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:worlds",
        "@intrinsic_apis//intrinsic/math/proto:point_py_pb2",
    ],
)

py_binary(
    name = "fill_outfeed",
    srcs = ["fill_outfeed.py"],
    main = "fill_outfeed.py",
    deps = [
        ":cell",
        ":cell_checks",
        ":configure_cell",
        "//src:omts_app",
        "//src/core:config",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_binary(
    name = "cell_limits",
    srcs = ["cell_limits.py"],
    main = "cell_limits.py",
    deps = [
        ":cell",
        ":cell_checks",
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

py_library(
    name = "part_trial_lib",
    srcs = ["part_trial.py"],
    deps = [
        ":a_frames_lib",
        ":cell",
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

py_binary(
    name = "part_trial",
    srcs = ["part_trial.py"],
    main = "part_trial.py",
    deps = [
        ":a_frames_lib",
        ":cell",
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

# Needs onnxruntime on PYTHONPATH, installed separately (README.md); it is not
# among the solution's Python dependencies.
py_binary(
    name = "prompt_sweep",
    srcs = ["prompt_sweep.py"],
    main = "prompt_sweep.py",
    deps = [
        "@ai_intrinsic_sdks_pip_deps//ftfy",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@ai_intrinsic_sdks_pip_deps//pillow",
        "@ai_intrinsic_sdks_pip_deps//regex",
        "@foundationpose_perception_pipeline//:perception_pipeline",
    ],
)

py_binary(
    name = "gz_snapshot",
    srcs = ["gz_snapshot.py"],
    main = "gz_snapshot.py",
    deps = [
        "//skills/perception:aruco_pose",
        "//src/core:door",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@ai_intrinsic_sdks_pip_deps//opencv_python_headless",
    ],
)

py_library(
    name = "box_pose",
    srcs = ["box_pose.py"],
    deps = ["@ai_intrinsic_sdks_pip_deps//numpy"],
)

py_library(
    name = "run_state",
    srcs = ["run_state.py"],
    deps = ["@intrinsic-core//intrinsic_sdk/intrinsic/executive/proto:run_metadata_py_pb2"],
)

py_library(
    name = "tool_io",
    srcs = ["tool_io.py"],
    deps = ["@ai_intrinsic_sdks_pip_deps//numpy"],
)

py_binary(
    name = "capture_camera",
    srcs = ["capture_camera.py"],
    main = "capture_camera.py",
    deps = [
        ":tool_io",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@ai_intrinsic_sdks_pip_deps//pillow",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/client/v1/python/camera:cameras",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_binary(
    name = "register_box",
    srcs = ["register_box.py"],
    main = "register_box.py",
    deps = [
        ":run_state",
        ":tool_io",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets:id_utils_py",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic_apis//intrinsic/assets/proto:id_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_py_pb2",
    ],
)

py_binary(
    name = "estimate_box",
    srcs = ["estimate_box.py"],
    main = "estimate_box.py",
    deps = [
        ":box_pose",
        ":run_state",
        ":tool_io",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/skills/multi_view:estimate_pose_multi_view_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic_apis//intrinsic/perception/proto/v1:pose_estimator_id_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_py_pb2",
    ],
)

py_binary(
    name = "calibrate_scene",
    srcs = ["calibrate_scene.py"],
    main = "calibrate_scene.py",
    deps = [
        ":tool_io",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/client/v1/python/camera:cameras",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_binary(
    name = "calibration_to_scene",
    srcs = ["calibration_to_scene.py"],
    main = "calibration_to_scene.py",
    deps = [
        ":box_pose",
        ":tool_io",
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

py_binary(
    name = "view_scan",
    srcs = ["view_scan.py"],
    main = "view_scan.py",
    deps = [
        ":box_pose",
        ":cell",
        ":kin",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@ai_intrinsic_sdks_pip_deps//scipy",
    ],
)

py_binary(
    name = "grasp_hover",
    srcs = ["grasp_hover.py"],
    main = "grasp_hover.py",
    deps = [
        ":box_pose",
        ":kin",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:proto_conversion",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_binary(
    name = "safe_box_collision",
    srcs = ["safe_box_collision.py"],
)
