load("@intrinsic-core//intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")

package(default_visibility = ["//visibility:public"])

# The box of step 3 in research/REALSENSE_PERCEPTION_PLAN.md: a plain cuboid
# the pose estimator is registered for. Generated: a box mesh (OBJ) and a box
# collision, 140 x 90 x 50 mm.

sdf_scene_object(
    name = "perception_box_140x90x50_sdf",
    src = "perception_box_140x90x50.sdf",
    sdf_assets = [
        "perception_box_140x90x50.mtl",
        "perception_box_140x90x50.obj",
    ],
)

intrinsic_scene_object(
    name = "perception_box_140x90x50",
    manifest = "perception_box_140x90x50_manifest.textproto",
    scene_object = ":perception_box_140x90x50_sdf",
)

sdf_scene_object(
    name = "perception_box_60x54x48_sdf",
    src = "perception_box_60x54x48.sdf",
    sdf_assets = [
        "perception_box_60x54x48.mtl",
        "perception_box_60x54x48.obj",
    ],
)

intrinsic_scene_object(
    name = "perception_box_60x54x48",
    manifest = "perception_box_60x54x48_manifest.textproto",
    scene_object = ":perception_box_60x54x48_sdf",
)
