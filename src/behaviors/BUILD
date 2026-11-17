load("@intrinsic-core//bazel:python.bzl", "py_library")

package(default_visibility = ["//visibility:public"])

py_library(
    name = "motions",
    srcs = ["motions.py"],
    deps = [
        "//src/core:config",
        "//src/core:types",
        "//src/hardware:robot",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
    ],
)

py_library(
    name = "pick",
    srcs = ["pick.py"],
    deps = [
        ":motions",
        "//src/core:config",
        "//src/core:infeed",
        "//src/hardware:grasping",
        "//src/hardware:gripper",
        "//src/hardware:machine",
        "//src/hardware:robot",
        "//src/hardware:vision",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
    ],
)

py_library(
    name = "load_machine",
    srcs = ["load_machine.py"],
    deps = [
        ":motions",
        "//src/core:config",
        "//src/hardware:gripper",
        "//src/hardware:machine",
        "//src/hardware:robot",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
    ],
)

py_library(
    name = "machining",
    srcs = ["machining.py"],
    deps = [
        ":motions",
        "//src/core:config",
        "//src/hardware:machine",
        "//src/hardware:robot",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
    ],
)

py_library(
    name = "unload_machine",
    srcs = ["unload_machine.py"],
    deps = [
        ":motions",
        "//src/core:config",
        "//src/hardware:gripper",
        "//src/hardware:machine",
        "//src/hardware:robot",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
    ],
)

py_library(
    name = "return_infeed",
    srcs = ["return_infeed.py"],
    deps = [
        ":motions",
        "//src/core:config",
        "//src/hardware:gripper",
        "//src/hardware:robot",
        "//src/utils:random_placement",
        "//src/utils:script_utils",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
    ],
)

py_library(
    name = "machine_tending_bt",
    srcs = ["machine_tending_bt.py"],
    deps = [
        ":load_machine",
        ":machining",
        ":pick",
        ":return_infeed",
        ":unload_machine",
        "//src/core:config",
        "//src/core:infeed",
        "//src/hardware:grasping",
        "//src/hardware:gripper",
        "//src/hardware:machine",
        "//src/hardware:robot",
        "//src/hardware:vision",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
    ],
)

py_library(
    name = "behaviors",
    srcs = ["__init__.py"],
    deps = [
        ":load_machine",
        ":machine_tending_bt",
        ":machining",
        ":motions",
        ":pick",
        ":return_infeed",
        ":unload_machine",
    ],
)

py_library(
    name = "prepare_printed_part",
    srcs = ["prepare_printed_part.py"],
    deps = [
        "//src/core:printed_targets",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic_apis//intrinsic/assets/proto:id_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto/v1:resolved_dependency_py_pb2",
    ],
)

py_library(
    name = "wait_printed_part_ready",
    srcs = ["wait_printed_part_ready.py"],
    deps = [
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:cel",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_library(
    name = "create_printed_part",
    srcs = ["create_printed_part.py"],
    deps = [
        "//src/core:config",
        "//src/core:drop_off",
        "//src/core:printed_targets",
        "//src/utils:math_utils",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic_apis//intrinsic/assets/proto:id_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:point_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:pose_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:quaternion_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_updates_py_pb2",
    ],
)
