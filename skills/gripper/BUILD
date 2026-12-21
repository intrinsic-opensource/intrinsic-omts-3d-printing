load("@com_google_protobuf//bazel:proto_library.bzl", "proto_library")
load("@com_google_protobuf//bazel:py_proto_library.bzl", "py_proto_library")
load("@intrinsic-core//bazel:python.bzl", "py_library")
load("@intrinsic-core//intrinsic_sdk/intrinsic/skills/build_defs:skill.bzl", "py_skill", "skill_manifest")

package(default_visibility = ["//visibility:public"])

proto_library(
    name = "check_icon_jaws_proto",
    srcs = ["check_icon_jaws.proto"],
    deps = [
        "@intrinsic_apis//intrinsic/assets/proto:field_metadata_proto",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_proto",
    ],
)

py_proto_library(
    name = "check_icon_jaws_py_pb2",
    deps = [":check_icon_jaws_proto"],
)

py_library(
    name = "check_icon_jaws",
    srcs = ["check_icon_jaws.py"],
    deps = [
        ":check_icon_jaws_py_pb2",
        ":jaw_wait",
        ":open_icon_jaws",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/equipment:resolved_dependency_utils_py",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic_apis//intrinsic/skills/proto:footprint_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_py_pb2",
    ],
)

skill_manifest(
    name = "check_icon_jaws_manifest",
    src = "check_icon_jaws.manifest.textproto",
    deps = [":check_icon_jaws_proto"],
)

py_skill(
    name = "check_icon_jaws_skill",
    base_image = "@distroless_python3",
    manifest = ":check_icon_jaws_manifest",
    deps = [":check_icon_jaws"],
)

proto_library(
    name = "open_icon_jaws_proto",
    srcs = ["open_icon_jaws.proto"],
    deps = [
        "@intrinsic_apis//intrinsic/assets/proto:field_metadata_proto",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_proto",
    ],
)

py_proto_library(
    name = "open_icon_jaws_py_pb2",
    deps = [":open_icon_jaws_proto"],
)

py_library(
    name = "jaw_wait",
    srcs = ["jaw_wait.py"],
)

py_library(
    name = "open_icon_jaws",
    srcs = ["open_icon_jaws.py"],
    deps = [
        ":jaw_wait",
        ":open_icon_jaws_py_pb2",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/equipment:resolved_dependency_utils_py",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/python:icon",
        "@intrinsic-core//intrinsic_sdk/intrinsic/skills/python:skill_interface",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_updates_py_pb2",
        "@intrinsic_apis//intrinsic/icon/actions:point_to_point_move_py_pb2",
        "@intrinsic_apis//intrinsic/skills/proto:footprint_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_py_pb2",
    ],
)

skill_manifest(
    name = "open_icon_jaws_manifest",
    src = "open_icon_jaws.manifest.textproto",
    deps = [":open_icon_jaws_proto"],
)

py_skill(
    name = "open_icon_jaws_skill",
    base_image = "@distroless_python3",
    manifest = ":open_icon_jaws_manifest",
    deps = [":open_icon_jaws"],
)
