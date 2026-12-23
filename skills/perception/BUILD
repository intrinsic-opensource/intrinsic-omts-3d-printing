load("@com_google_protobuf//bazel:proto_library.bzl", "proto_library")
load("@com_google_protobuf//bazel:py_proto_library.bzl", "py_proto_library")
load("@intrinsic-core//bazel:python.bzl", "py_library")
load("@intrinsic-core//intrinsic_sdk/intrinsic/skills/build_defs:skill.bzl", "py_skill", "skill_manifest")

package(default_visibility = ["//visibility:public"])

py_library(
    name = "aruco_pose",
    srcs = ["aruco_pose.py"],
    deps = [
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@ai_intrinsic_sdks_pip_deps//opencv_python_headless",
    ],
)

proto_library(
    name = "detect_aruco_markers_proto",
    srcs = ["detect_aruco_markers.proto"],
    deps = [
        "@intrinsic_apis//intrinsic/assets/proto:field_metadata_proto",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_proto",
        "@intrinsic_apis//intrinsic/math/proto:pose_proto",
    ],
)

py_proto_library(
    name = "detect_aruco_markers_py_pb2",
    deps = [":detect_aruco_markers_proto"],
)

py_library(
    name = "aruco_skills",
    srcs = ["aruco_skills.py"],
    deps = [
        ":aruco_pose",
        ":detect_aruco_markers_py_pb2",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/client/v1/python/camera:cameras",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:proto_conversion",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic_apis//intrinsic/skills/proto:footprint_py_pb2",
    ],
)

skill_manifest(
    name = "detect_aruco_markers_manifest",
    src = "detect_aruco_markers.manifest.textproto",
    deps = [":detect_aruco_markers_proto"],
)

py_skill(
    name = "detect_aruco_markers_skill",
    base_image = "@distroless_python3",
    manifest = ":detect_aruco_markers_manifest",
    deps = [":aruco_skills"],
)

proto_library(
    name = "register_pose_estimator_proto",
    srcs = ["register_pose_estimator.proto"],
    deps = [
        "@intrinsic_apis//intrinsic/assets/proto:field_metadata_proto",
        "@intrinsic_apis//intrinsic/assets/proto:id_proto",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_proto",
        "@intrinsic_apis//intrinsic/perception/proto/v1:pose_estimator_id_proto",
    ],
)

py_proto_library(
    name = "register_pose_estimator_py_pb2",
    deps = [":register_pose_estimator_proto"],
)

py_library(
    name = "train_requests",
    srcs = ["train_requests.py"],
    deps = [
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/service/ioc_train_service/proto:ioc_pose_estimator_params_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto:id_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:pose_estimation_config_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:pose_range_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:target_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:train_service_py_pb2",
    ],
)

py_library(
    name = "register_pose_estimator",
    srcs = ["register_pose_estimator.py"],
    deps = [
        ":register_pose_estimator_py_pb2",
        ":train_requests",
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@com_google_googleapis//google/longrunning:operations_py_proto",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets/dependencies:utils_py",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets/proto:installed_assets_pb2_grpc",
        "@intrinsic-core//intrinsic_sdk/intrinsic/assets/proto:installed_assets_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic_apis//intrinsic/assets/proto:view_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:pose_estimator_id_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:train_service_py_pb2",
        "@intrinsic_apis//intrinsic/perception/proto/v1:train_service_py_pb2_grpc",
        "@intrinsic_apis//intrinsic/skills/proto:footprint_py_pb2",
    ],
)

skill_manifest(
    name = "register_pose_estimator_manifest",
    src = "register_pose_estimator.manifest.textproto",
    deps = [":register_pose_estimator_proto"],
)

py_skill(
    name = "register_pose_estimator_skill",
    base_image = "@distroless_python3",
    manifest = ":register_pose_estimator_manifest",
    deps = [":register_pose_estimator"],
)

# Shared by the skills that measure in depth (locate_known_part,
# locate_door_handle): drawing models into a depth image, and the capture.
py_library(
    name = "depth_view",
    srcs = ["depth_view.py"],
    deps = [
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@ai_intrinsic_sdks_pip_deps//opencv_python_headless",
    ],
)

py_library(
    name = "depth_capture",
    srcs = ["depth_capture.py"],
    deps = [
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/client/v1/python/camera:cameras",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
    ],
)

py_library(
    name = "known_part_pose",
    srcs = ["known_part_pose.py"],
    deps = [
        ":depth_view",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@ai_intrinsic_sdks_pip_deps//opencv_python_headless",
    ],
)

proto_library(
    name = "locate_known_part_proto",
    srcs = ["locate_known_part.proto"],
    deps = [
        "@intrinsic_apis//intrinsic/assets/proto:field_metadata_proto",
        "@intrinsic_apis//intrinsic/assets/proto:id_proto",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_proto",
        "@intrinsic_apis//intrinsic/geometry/proto/v1:triangle_mesh_proto",
        "@intrinsic_apis//intrinsic/math/proto:pose_proto",
        "@intrinsic_apis//intrinsic/math/proto:quaternion_proto",
        "@intrinsic_apis//intrinsic/math/proto:vector3_proto",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_proto",
    ],
)

py_proto_library(
    name = "locate_known_part_py_pb2",
    deps = [":locate_known_part_proto"],
)

# The meshes that bundled_mesh names (locate_known_part.BUNDLED_MESHES).
py_library(
    name = "locate_known_part",
    srcs = ["locate_known_part.py"],
    data = ["//models/test_benchy:test_benchy.stl"],
    deps = [
        ":depth_capture",
        ":known_part_pose",
        ":locate_known_part_py_pb2",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:proto_conversion",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic_apis//intrinsic/skills/proto:footprint_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_py_pb2",
    ],
)

skill_manifest(
    name = "locate_known_part_manifest",
    src = "locate_known_part.manifest.textproto",
    deps = [":locate_known_part_proto"],
)

py_skill(
    name = "locate_known_part_skill",
    base_image = "@distroless_python3",
    manifest = ":locate_known_part_manifest",
    deps = [":locate_known_part"],
)

py_library(
    name = "door_handle_pose",
    srcs = ["door_handle_pose.py"],
    deps = [
        ":depth_view",
        "//src/core:door",
        "@ai_intrinsic_sdks_pip_deps//numpy",
    ],
)

proto_library(
    name = "locate_door_handle_proto",
    srcs = ["locate_door_handle.proto"],
    deps = [
        "@intrinsic_apis//intrinsic/assets/proto:field_metadata_proto",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_proto",
        "@intrinsic_apis//intrinsic/math/proto:pose_proto",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_proto",
    ],
)

py_proto_library(
    name = "locate_door_handle_py_pb2",
    deps = [":locate_door_handle_proto"],
)

py_library(
    name = "locate_door_handle",
    srcs = ["locate_door_handle.py"],
    deps = [
        ":depth_capture",
        ":door_handle_pose",
        ":locate_door_handle_py_pb2",
        "//src/core:door",
        "@ai_intrinsic_sdks_pip_deps//numpy",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:proto_conversion",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic_apis//intrinsic/skills/proto:footprint_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_py_pb2",
    ],
)

skill_manifest(
    name = "locate_door_handle_manifest",
    src = "locate_door_handle.manifest.textproto",
    deps = [":locate_door_handle_proto"],
)

py_skill(
    name = "locate_door_handle_skill",
    base_image = "@distroless_python3",
    manifest = ":locate_door_handle_manifest",
    deps = [":locate_door_handle"],
)
