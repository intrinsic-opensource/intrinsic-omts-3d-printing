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
        "//src/core:types",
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
    name = "outfeed",
    srcs = ["outfeed.py"],
    deps = [
        ":load_machine",
        ":motions",
        "//src/core:config",
        "//src/hardware:gripper",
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
    name = "open_door",
    srcs = ["open_door.py"],
    deps = [
        ":motions",
        "//src/core:config",
        "//src/core:door",
        "//src/hardware:gripper",
        "//src/hardware:robot",
        "//src/utils:math_utils",
        "//src/utils:script_utils",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_updates_py_pb2",
        "@intrinsic_apis//intrinsic/icon/proto:joint_space_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:point_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:pose_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:quaternion_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_py_pb2",
    ],
)

py_library(
    name = "explore_unload",
    srcs = ["explore_unload.py"],
    deps = [
        ":motions",
        ":open_door",
        ":pick",
        "//src/core:config",
        "//src/core:door",
        "//src/core:grasp_math",
        "//src/core:outfeed",
        "//src/core:poses",
        "//src/hardware:gripper",
        "//src/hardware:robot",
        "//src/utils:math_utils",
        "//src/utils:script_utils",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/world/proto:object_world_updates_py_pb2",
        "@intrinsic_apis//intrinsic/assets/proto:id_py_pb2",
        "@intrinsic_apis//intrinsic/icon/proto:joint_space_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:point_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:pose_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:quaternion_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:vector3_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_py_pb2",
    ],
)

py_library(
    name = "printer_watch",
    srcs = ["printer_watch.py"],
    deps = [
        ":open_door",
        "//src/core:config",
        "//src/core:printer_profiles",
        "//src/hardware:gripper",
        "//src/hardware:robot",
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
        ":outfeed",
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
        ":open_door",
        ":outfeed",
        ":pick",
        ":return_infeed",
        ":unload_machine",
    ],
)
