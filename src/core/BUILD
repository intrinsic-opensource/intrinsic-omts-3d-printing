load("@intrinsic-core//bazel:python.bzl", "py_library")

package(default_visibility = ["//visibility:public"])

py_library(
    name = "types",
    srcs = ["types.py"],
)

py_library(
    name = "workpiece",
    srcs = ["workpiece.py"],
    deps = [
        ":types",
    ],
)

py_library(
    name = "door",
    srcs = ["door.py"],
)

py_library(
    name = "poses",
    srcs = ["poses.py"],
)

py_library(
    name = "tray",
    srcs = ["tray.py"],
    deps = [
        ":types",
        ":workpiece",
    ],
)

py_library(
    name = "config",
    srcs = ["config.py"],
    deps = [
        ":types",
        "@ai_intrinsic_sdks_pip_deps//pyyaml",
    ],
)

py_library(
    name = "drop_off",
    srcs = ["drop_off.py"],
)

py_library(
    name = "outfeed",
    srcs = ["outfeed.py"],
    deps = [":drop_off"],
)

py_library(
    name = "grasp_math",
    srcs = ["grasp_math.py"],
)

py_library(
    name = "infeed",
    srcs = ["infeed.py"],
    deps = [
        ":config",
        ":tray",
        ":types",
        ":workpiece",
    ],
)

py_library(
    name = "workcell",
    srcs = ["workcell.py"],
    deps = [
        ":tray",
        ":types",
        ":workpiece",
    ],
)

py_library(
    name = "core",
    srcs = ["__init__.py"],
    deps = [
        ":config",
        ":drop_off",
        ":grasp_math",
        ":infeed",
        ":outfeed",
        ":tray",
        ":types",
        ":workcell",
        ":workpiece",
    ],
)

py_library(
    name = "printer_profiles",
    srcs = ["printer_profiles.py"],
)
