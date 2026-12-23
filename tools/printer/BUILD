load("@intrinsic-core//bazel:python.bzl", "py_binary", "py_library")

package(default_visibility = ["//visibility:public"])

py_binary(
    name = "printer_skills",
    srcs = ["printer_skills.py"],
    main = "printer_skills.py",
    deps = [
        "//services/prusalink:prusalink_py_pb2",
        "//skills/printer:job_model_py_pb2",
        "//skills/printer:read_printer_status_py_pb2",
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
    ],
)

py_library(
    name = "setup_printer_lib",
    srcs = ["setup_printer.py"],
    deps = [
        "//services/prusalink:client",
        "@ai_intrinsic_sdks_pip_deps//opencv_python_headless",
    ],
)

py_binary(
    name = "setup_printer",
    srcs = ["setup_printer.py"],
    main = "setup_printer.py",
    deps = [":setup_printer_lib"],
)

py_binary(
    name = "pick_and_place",
    srcs = ["pick_and_place.py"],
    data = ["//configs:all_configs"],
    main = "pick_and_place.py",
    deps = [
        "//src/core:config",
        "//src/hardware:gripper",
        "//src/hardware:robot",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:worlds",
    ],
)

py_library(
    name = "gcode_to_stl_lib",
    srcs = ["gcode_to_stl.py"],
)

py_binary(
    name = "gcode_to_stl",
    srcs = ["gcode_to_stl.py"],
    main = "gcode_to_stl.py",
)

py_library(
    name = "control_door_lib",
    srcs = ["control_door.py"],
    deps = [
        "//src/core:door",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_binary(
    name = "control_door",
    srcs = ["control_door.py"],
    main = "control_door.py",
    deps = [
        ":control_door_lib",
    ],
)

py_library(
    name = "open_door_bt_lib",
    srcs = ["open_door_bt.py"],
    deps = [
        ":sync_door_lib",
        "//src/behaviors:open_door",
        "//src/core:config",
        "//src/hardware:gripper",
        "//src/hardware:robot",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
        "@intrinsic_apis//intrinsic/executive/proto:behavior_tree_py_pb2",
    ],
)

py_binary(
    name = "open_door_bt",
    srcs = ["open_door_bt.py"],
    data = ["//configs:all_configs"],
    main = "open_door_bt.py",
    deps = [
        ":open_door_bt_lib",
    ],
)

py_library(
    name = "close_door_bt_lib",
    srcs = ["close_door_bt.py"],
    deps = [
        ":open_door_bt_lib",
        ":sync_door_lib",
        "//src/behaviors:open_door",
        "//src/core:config",
        "//src/hardware:robot",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
    ],
)

py_binary(
    name = "close_door_bt",
    srcs = ["close_door_bt.py"],
    data = ["//configs:all_configs"],
    main = "close_door_bt.py",
    deps = [
        ":close_door_bt_lib",
    ],
)

py_binary(
    name = "watch_printers_bt",
    srcs = ["watch_printers_bt.py"],
    data = ["//configs:all_configs"],
    main = "watch_printers_bt.py",
    deps = [
        ":open_door_bt_lib",
        "//src/behaviors:printer_watch",
        "//src/core:config",
        "//src/core:printer_profiles",
        "//src/hardware:robot",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:execution",
    ],
)

py_library(
    name = "sync_door_lib",
    srcs = ["sync_door.py"],
    deps = [
        "//src/core:door",
        "//src/core:poses",
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
    ],
)

py_binary(
    name = "sync_door",
    srcs = ["sync_door.py"],
    main = "sync_door.py",
    deps = [
        ":sync_door_lib",
    ],
)

py_library(
    name = "unload_flow",
    srcs = ["unload_flow.py"],
    deps = [
        "//src/core:config",
        "//src/core:door",
        "//src/core:outfeed",
        "//src/core:poses",
    ],
)

py_library(
    name = "unload_printer_lib",
    srcs = ["unload_printer.py"],
    deps = [
        ":sync_door_lib",
        ":unload_flow",
        "//src/behaviors:explore_unload",
        "//src/behaviors:open_door",
        "//src/behaviors:outfeed",
        "//src/core:config",
        "//src/core:door",
        "//src/core:poses",
        "//src/core:printer_profiles",
        "//src/hardware:gripper",
        "//src/hardware:robot",
        "//src/utils:execution_utils",
        "@com_google_protobuf//:protobuf_python",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:worlds",
    ],
)

py_binary(
    name = "unload_printer",
    srcs = ["unload_printer.py"],
    data = ["//configs:all_configs"],
    main = "unload_printer.py",
    deps = [":unload_printer_lib"],
)
