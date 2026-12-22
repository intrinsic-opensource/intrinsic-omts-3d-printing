load("@intrinsic-core//intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")

package(default_visibility = ["//visibility:public"])

# For tests/unit/test_realsense_wiring.py.
exports_files(["realsense_d415_mount_manifest.textproto"])

# The arm between the reBot's gripper and the wrist D415, as one box: in
# //:rebot_solution only with --//:camera=realsense.

sdf_scene_object(
    name = "realsense_d415_mount_sdf",
    src = "realsense_d415_mount.sdf",
)

intrinsic_scene_object(
    name = "realsense_d415_mount",
    manifest = "realsense_d415_mount_manifest.textproto",
    scene_object = ":realsense_d415_mount_sdf",
)
