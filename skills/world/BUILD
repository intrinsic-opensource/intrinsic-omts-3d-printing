load("@com_google_protobuf//bazel:proto_library.bzl", "proto_library")
load("@com_google_protobuf//bazel:py_proto_library.bzl", "py_proto_library")
load("@intrinsic-core//bazel:python.bzl", "py_library")
load("@intrinsic-core//intrinsic_sdk/intrinsic/skills/build_defs:skill.bzl", "py_skill", "skill_manifest")

package(default_visibility = ["//visibility:public"])

proto_library(
    name = "sync_joints_from_icon_proto",
    srcs = ["sync_joints_from_icon.proto"],
    deps = [
        "@intrinsic_apis//intrinsic/assets/proto:field_metadata_proto",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_proto",
    ],
)

py_proto_library(
    name = "sync_joints_from_icon_py_pb2",
    deps = [":sync_joints_from_icon_proto"],
)

py_library(
    name = "joint_fit",
    srcs = ["joint_fit.py"],
)

py_library(
    name = "sync_joints_from_icon",
    srcs = ["sync_joints_from_icon.py"],
    deps = [
        ":joint_fit",
        ":sync_joints_from_icon_py_pb2",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/equipment:resolved_dependency_utils_py",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic_apis//intrinsic/skills/proto:footprint_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_py_pb2",
    ],
)

skill_manifest(
    name = "sync_joints_from_icon_manifest",
    src = "sync_joints_from_icon.manifest.textproto",
    deps = [":sync_joints_from_icon_proto"],
)

py_skill(
    name = "sync_joints_from_icon_skill",
    base_image = "@distroless_python3",
    manifest = ":sync_joints_from_icon_manifest",
    deps = [":sync_joints_from_icon"],
)
