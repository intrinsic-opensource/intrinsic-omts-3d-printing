load("@intrinsic-core//intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")

package(default_visibility = ["//visibility:public"])

# A wall beside the real reBot cell (configs/rebot/real_arm/wall.updates.pbtxt).
sdf_scene_object(
    name = "cell_wall_scene_object",
    src = "cell_wall.sdf",
)

intrinsic_scene_object(
    name = "cell_wall",
    manifest = "cell_wall_manifest.textproto",
    scene_object = ":cell_wall_scene_object",
)
