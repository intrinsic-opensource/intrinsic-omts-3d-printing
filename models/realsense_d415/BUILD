load("@intrinsic-core//intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/data/build_defs:data.bzl", "intrinsic_data")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/hardware_devices/build_defs:hardware_device.bzl", "intrinsic_hardware_device")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")

package(default_visibility = ["//visibility:public"])

# For tests/unit/test_realsense_wiring.py.
exports_files([
    "realsense_d415.sdf",
    "realsense_d415_data_manifest.textproto",
    "realsense_d415_hardware_device_manifest.textproto",
    "realsense_d415_scene_object_manifest.textproto",
])

# An Intel RealSense D415 as the flowstate_realsense adapter serves it: the
# same structure as Intrinsic Core's orbbec_gemini_335le_hardware_device, with
# the adapter's sensor ids.

sdf_scene_object(
    name = "realsense_d415_sdf",
    src = "realsense_d415.sdf",
)

intrinsic_scene_object(
    name = "realsense_d415_scene_object",
    manifest = "realsense_d415_scene_object_manifest.textproto",
    scene_object = ":realsense_d415_sdf",
    visibility = ["//visibility:private"],
)

intrinsic_data(
    name = "realsense_d415_data",
    manifest = "realsense_d415_data_manifest.textproto",
    deps = ["@intrinsic_apis//intrinsic/perception/proto/v1:camera_config_proto"],
)

intrinsic_hardware_device(
    name = "realsense_d415_hardware_device",
    assets = [
        ":realsense_d415_data",
        ":realsense_d415_scene_object",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/cameras/services:ros_camera_service",
    ],
    manifest = ":realsense_d415_hardware_device_manifest.textproto",
)
