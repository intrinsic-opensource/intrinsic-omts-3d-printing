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
        ":kin",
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
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:worlds",
        "@intrinsic_apis//intrinsic/math/proto:point_py_pb2",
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

py_library(
    name = "mesh_tools",
    srcs = ["mesh_tools.py"],
    deps = ["@ai_intrinsic_sdks_pip_deps//numpy"],
)

# Step 5g (HANDOFF.md): a printed part as an installed scene-object asset, and
# its pose estimator from the deployed train_service. Needs a deployed cell.
py_library(
    name = "part_asset",
    srcs = ["part_asset.py"],
    deps = [
        ":mesh_tools",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@com_google_googleapis//google/longrunning:operations_py_proto",
        "@com_google_protobuf//:protobuf_python",
        "//skills/perception:train_requests",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets/proto:installed_assets_pb2_grpc",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets/proto:installed_assets_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/scene/proto/v1:scene_object_import_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/scene/proto/v1:scene_object_import_py_pb2_grpc",
        "@intrinsic_apis//intrinsic/assets/proto:documentation_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto:id_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto:vendor_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto:view_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_py_pb2",
        "@intrinsic_apis//intrinsic/assets/scene_objects/proto:scene_object_manifest_py_proto",
        "@intrinsic_apis//intrinsic/perception/proto/v1:train_service_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:train_service_py_pb2_grpc",
    ],
)

py_binary(
    name = "prepare_part",
    srcs = ["prepare_part.py"],
    main = "prepare_part.py",
    deps = [
        ":part_asset",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_binary(
    name = "detect_part",
    srcs = ["detect_part.py"],
    main = "detect_part.py",
    deps = [
        ":part_asset",
        "//src/behaviors:motions",
        "//src/core:config",
        "//src/hardware:robot",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic_apis//intrinsic/perception/proto/v1:pose_estimator_id_py_pb2",
    ],
)

py_binary(
    name = "prepare_printed_part",
    srcs = ["prepare_printed_part.py"],
    main = "prepare_printed_part.py",
    deps = [
        "//src/behaviors:prepare_printed_part",
        "//src/core:printed_targets",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_binary(
    name = "place_printed_part",
    srcs = ["place_printed_part.py"],
    main = "place_printed_part.py",
    deps = [
        ":cell",
        ":part_trial_lib",
        "//src/behaviors:wait_printed_part_ready",
        "//src/core:printed_targets",
        "//tools/world:apply_scene_updates_lib",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

# Standalone Gazebo viewer of the import service's meshes (step 5g). Needs a
# deployed cell for the import, and `gz` on the host.
py_library(
    name = "mesh_viewer_lib",
    srcs = ["mesh_viewer.py"],
    deps = [
        ":part_asset",
        "@intrinsic-core//intrinsic_sdk/intrinsic/geometry/proto:geometry_service_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/geometry/proto:geometry_service_py_pb2_grpc",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_binary(
    name = "mesh_viewer",
    srcs = ["mesh_viewer.py"],
    main = "mesh_viewer.py",
    deps = [
        ":part_asset",
        "@intrinsic-core//intrinsic_sdk/intrinsic/geometry/proto:geometry_service_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/geometry/proto:geometry_service_py_pb2_grpc",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

# Slices an STL to binary G-code with PrusaSlicer (step 5g): a print job for the
# mock printer from a mesh. Needs PrusaSlicer on the host.
py_library(
    name = "slice_part_lib",
    srcs = ["slice_part.py"],
)

py_binary(
    name = "slice_part",
    srcs = ["slice_part.py"],
    main = "slice_part.py",
)
