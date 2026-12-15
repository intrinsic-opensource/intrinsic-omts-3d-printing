# Copyright 2026. Licensed under the MIT License (see License.md).
#
# The actuator chain ICON hardware module as an Intrinsic image: the library's
# adapter (@actuator_chain//icon) behind a main that reads the platform's
# runtime context, packaged with intrinsic-core's hardware_module_image (its
# init wrapper). One image serves every chain: a device pairs it with a chain
# config and a scene object.
#
# From strang_prototype_icon's hardware_modules/actuator_chain (README.md here);
# the sources are unchanged, this file differs only in the base image.
load("@com_google_protobuf//bazel:cc_proto_library.bzl", "cc_proto_library")
load("@com_google_protobuf//bazel:proto_library.bzl", "proto_library")
load("@intrinsic-core//bazel:container.bzl", "container_image")
load("@intrinsic-core//intrinsic_control/intrinsic/icon/hal/bzl:hardware_module_image.bzl", "hardware_module_image")
load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

package(default_visibility = ["//visibility:public"])

cc_proto_library(
    name = "hardware_module_config_cc_proto",
    deps = ["@intrinsic_apis//intrinsic/icon/hal/proto:hardware_module_config_proto"],
)

# The config of a module Gazebo leaves to its own pod (the leader beside a simulated follower).
proto_library(
    name = "standalone_hardware_module_config_proto",
    srcs = ["standalone_hardware_module_config.proto"],
    deps = ["@intrinsic_apis//intrinsic/icon/hal/proto:hardware_module_config_proto"],
)

cc_proto_library(
    name = "standalone_hardware_module_config_cc_proto",
    deps = [":standalone_hardware_module_config_proto"],
)

# The realtime-core fallback (rcu_nocbs, then isolcpus), header-only and tested alone.
cc_library(
    name = "realtime_cores",
    hdrs = ["realtime_cores.hpp"],
)

cc_test(
    name = "realtime_cores_test",
    size = "small",
    srcs = ["realtime_cores_test.cpp"],
    copts = [
        "-Wall",
        "-Wextra",
    ],
    deps = [
        ":realtime_cores",
        "@googletest//:gtest_main",
    ],
)

cc_binary(
    name = "ac_icon_hwm",
    srcs = ["hwm_main.cpp"],
    copts = [
        "-Wall",
        "-Wextra",
    ],
    linkopts = ["-lpthread"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":hardware_module_config_cc_proto",
        ":realtime_cores",
        ":standalone_hardware_module_config_cc_proto",
        "@actuator_chain",
        "@actuator_chain//icon:chain_hardware_module",
        "@com_github_grpc_grpc//:grpc++",
        "@com_google_protobuf//:protobuf",
        "@intrinsic_apis//intrinsic/assets/services/proto/v1:service_state_cc_grpc_proto",
        "@intrinsic_apis//intrinsic/assets/services/proto/v1:service_state_cc_proto",
        "@intrinsic_apis//intrinsic/resources/proto:runtime_context_cc_proto",
    ],
)

# intrinsic-core's C++ base image (//intrinsic/kubernetes:base-image-oci) is
# private to it; this is the same recipe over the same pinned distroless image.
container_image(
    name = "base_cc_oci",
    base = "@distroless_base",
    entrypoint = [
        "/dumb-init",
        "--",
    ],
    files = ["@dumb-init"],
)

hardware_module_image(
    name = "ac_icon_hwm_image",
    base_image = ":base_cc_oci",
    hardware_module_binary = ":ac_icon_hwm",
)
