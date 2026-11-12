load("@com_google_protobuf//bazel:py_proto_library.bzl", "py_proto_library")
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
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

# Needs fast-simplification on PYTHONPATH, installed separately (README.md); it
# is not among the solution's Python dependencies.
py_library(
    name = "mesh_tools",
    srcs = ["mesh_tools.py"],
    deps = ["@ai_intrinsic_sdks_pip_deps//numpy"],
)

py_binary(
    name = "decimate_stl",
    srcs = ["decimate_stl.py"],
    main = "decimate_stl.py",
    deps = [":mesh_tools"],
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

# Needs a deployed cell. Imports a mesh into the running world (no redeploy).
py_binary(
    name = "import_part",
    srcs = ["import_part.py"],
    main = "import_part.py",
    deps = [
        ":a_frames_lib",
        ":cell",
        ":mesh_tools",
        ":register_scene_object",
        ":spawner_service_py_pb2",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@com_google_googleapis//google/longrunning:operations_py_proto",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:proto_conversion",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets/proto:installed_assets_pb2_grpc",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets/proto:installed_assets_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto:documentation_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto:id_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto:vendor_py_pb2",
        "@intrinsic_apis//intrinsic/assets/scene_objects/proto:scene_object_manifest_py_proto",
        "@intrinsic-core//intrinsic_sdk/intrinsic/scene/proto/v1:scene_object_import_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/scene/proto/v1:scene_object_import_py_pb2_grpc",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_library(
    name = "register_scene_object",
    srcs = ["register_scene_object.py"],
    deps = [
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@com_google_googleapis//google/longrunning:operations_py_proto",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/ioc_train_service:ioc_train_service_lib",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/ioc_train_service/proto:ioc_pose_estimator_params_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets/proto:installed_assets_pb2_grpc",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets/proto:installed_assets_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto:id_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:pose_estimation_config_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:pose_range_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:target_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:train_service_py_pb2",
    ],
)

# Gazebo's spawner (intrinsic-core ships no Python targets for it).
py_proto_library(
    name = "spawner_service_py_pb2",
    deps = ["@intrinsic-core//intrinsic/simulation/gazebo/proto:spawner_service_proto"],
)
