load("@intrinsic-core//bazel:python.bzl", "py_binary")

package(default_visibility = ["//visibility:public"])

py_library(
    name = "printed_part",
    srcs = ["printed_part.py"],
    deps = [
        "//src/behaviors:create_printed_part",
        "//src/behaviors:prepare_printed_part",
        "//src/behaviors:wait_printed_part_ready",
        "//src/core:config",
        "//src/core:printed_targets",
        "//src/utils:world_utils",
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:behavior_tree",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:cel",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:worlds",
    ],
)

py_binary(
    name = "omts_app",
    srcs = ["main.py"],
    data = ["//configs:all_configs"],
    main = "main.py",
    deps = [
        ":printed_part",
        "//src/behaviors",
        "//src/core",
        "//src/hardware",
        "//src/hardware:grasp_planners",
        "//src/utils",
        "@com_google_absl_py//absl:app",
        "@com_google_absl_py//absl/flags",
        "@com_google_absl_py//absl/logging",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:worlds",
    ],
)
