load("@intrinsic-core//intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")

package(default_visibility = ["//visibility:public"])

# Plain boxes the pose estimator is registered for in perception_check_solution
# (research/tools/register_box.py, estimate_box.py), the camera check without an
# arm. Generated (generate_box.py): a box mesh (OBJ) and a box collision each.
# There is no 40 x 40 x 40 mm box here: perception_check_solution uses
# ai.intrinsic.test_cuboid_40x40x40 (models/test_cuboids) for it.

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

sdf_scene_object(
    name = "perception_box_25x25x25_sdf",
    src = "perception_box_25x25x25.sdf",
    sdf_assets = [
        "perception_box_25x25x25.mtl",
        "perception_box_25x25x25.obj",
    ],
)

intrinsic_scene_object(
    name = "perception_box_25x25x25",
    manifest = "perception_box_25x25x25_manifest.textproto",
    scene_object = ":perception_box_25x25x25_sdf",
)
