load("@bazel_skylib//rules:common_settings.bzl", "string_flag")
load("@intrinsic-core//intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")

package(default_visibility = ["//visibility:public"])

exports_files([
    "3d_printer.sdf",
    "door.obj",
])

# The door handle (design G): print files, the same geometry for the
# simulation, and the marker tile.
filegroup(
    name = "door_handle",
    srcs = glob(["doorHandle/*"]),
)

# layout=default: the printer where the committed cell has it. layout=door_test:
# the printer 21 cm further from the robot (d 0.80), for the door tests.
# layout=cube40: the printer behind the robot and the real 40 mm cube
# (ai.intrinsic.test_cuboid_40x40x40) as the target
# (configs/rebot/cube40.updates.pbtxt, run with app_config_cube40.yaml).
# layout=real_cell: the printer where it stands on the real cell, with the real
# arm's named configurations (configs/rebot/printer_real_cell.updates.pbtxt;
# deploy with bed=mockup), for rehearsing the real arm's door opening in
# Gazebo. The layouts are values of one flag, so they cannot be combined: each places the
# printer, and a second layout file would silently override the first.
# layout and door only select world updates of //:rebot_solution; they have no
# effect in //:omts_solution.
string_flag(
    name = "layout",
    build_setting_default = "default",
    values = [
        "default",
        "door_test",
        "cube40",
        "real_cell",
    ],
)

config_setting(
    name = "layout_door_test",
    flag_values = {":layout": "door_test"},
)

config_setting(
    name = "layout_cube40",
    flag_values = {":layout": "cube40"},
)

config_setting(
    name = "layout_real_cell",
    flag_values = {":layout": "real_cell"},
)

string_flag(
    name = "door",
    build_setting_default = "open",
    values = [
        "closed",
        "open",
    ],
)

config_setting(
    name = "door_closed",
    flag_values = {":door": "closed"},
)

config_setting(
    name = "door_open",
    flag_values = {":door": "open"},
)

# hinge=held (default): Core gives every revolute joint of a model without a
# Gazebo joint plugin a position controller (world_object_plugin.cc), so
# Gazebo holds both door_hinge and crank_pivot at their belief values: the
# handle's bar does not turn freely. hinge=passive: the genrule below adds a
# JointStatePublisher plugin (door_hinge only), so Core adds no controller to
# any joint of the printer; the door and the bar turn freely under contact,
# belief joint writes no longer move them in Gazebo, and crank_pivot's state
# is not published. The printer asset is shared, so hinge=passive changes the
# omts cell (//:omts_solution) too.
string_flag(
    name = "hinge",
    build_setting_default = "held",
    values = [
        "held",
        "passive",
    ],
)

config_setting(
    name = "hinge_passive",
    flag_values = {":hinge": "passive"},
)

# The bed's height. core_one: the Core One's bed at its lowest, its top at
# 0.143 m. mockup: the real cell's printer mockup (2026-12-17), whose bed is
# 43.4 mm lower (the D415 put a 40 mm cube on it with its centre at 0.1196 m);
# the base's collision box is cut by as much, so the bed still sits 5 mm above
# it. The visual frame keeps its Core One base.
string_flag(
    name = "bed",
    build_setting_default = "core_one",
    values = [
        "core_one",
        "mockup",
    ],
)

config_setting(
    name = "bed_mockup",
    flag_values = {":bed": "mockup"},
)

genrule(
    name = "printer_bed_mockup_sdf",
    srcs = ["3d_printer.sdf"],
    outs = ["3d_printer_bed_mockup.sdf"],
    cmd = " ".join([
        "sed",
        "-e 's|<pose relative_to=\"base_link\">0 0 0.0 0 0 0</pose>|<pose relative_to=\"base_link\">0 0 -0.0434 0 0 0</pose>|'",
        "-e 's|<pose>0.0 0.0 0.069 0 0 0</pose>|<pose>0.0 0.0 0.0473 0 0 0</pose>|'",
        "-e 's|<size>0.376 0.384 0.138</size>|<size>0.376 0.384 0.0946</size>|'",
        "$< > $@",
        "&& test $$(grep -c -e '0 0 -0.0434 0 0 0' -e '0.0 0.0 0.0473 0 0 0' -e '0.376 0.384 0.0946' $@) -eq 3",
    ]),
)

alias(
    name = "printer_base_sdf",
    actual = select({
        ":bed_mockup": ":3d_printer_bed_mockup.sdf",
        "//conditions:default": "3d_printer.sdf",
    }),
)

# The base link's collision. detailed: the boxes in 3d_printer.sdf, fitted to
# the Core One's mesh. safe_box: the enclosure around a safe box drawn in RViz
# (safe_box.json, ~/omts-tools/rviz_ghost/safe_box_editor.py), as the five
# boxes in safe_box_collision.xml (research/tools:safe_box_collision writes
# it), front open; the front dial's boxes stay. Applied after :bed.
string_flag(
    name = "collision",
    build_setting_default = "detailed",
    values = [
        "detailed",
        "safe_box",
    ],
)

config_setting(
    name = "collision_safe_box",
    flag_values = {":collision": "safe_box"},
)

genrule(
    name = "printer_safe_box_sdf",
    srcs = [
        ":printer_base_sdf",
        "safe_box_collision.xml",
        "replace_base_collisions.awk",
    ],
    outs = ["3d_printer_safe_box.sdf"],
    cmd = " ".join([
        "awk -v snippet=$(execpath safe_box_collision.xml)",
        "-f $(execpath replace_base_collisions.awk)",
        "$(execpath :printer_base_sdf) > $@",
        "&& test $$(grep -c 'col_safe_' $@) -ge 1",
    ]),
)

alias(
    name = "printer_collision_sdf",
    actual = select({
        ":collision_safe_box": ":3d_printer_safe_box.sdf",
        "//conditions:default": ":printer_base_sdf",
    }),
)

genrule(
    name = "printer_passive_sdf",
    srcs = [":printer_collision_sdf"],
    outs = ["3d_printer_passive.sdf"],
    cmd = "sed 's|</model>|<plugin filename=\"gz-sim-joint-state-publisher-system\" name=\"gz::sim::systems::JointStatePublisher\"><joint_name>door_hinge</joint_name></plugin></model>|' $< > $@",
)

sdf_scene_object(
    name = "printer_scene_object",
    src = select({
        ":hinge_passive": ":3d_printer_passive.sdf",
        "//conditions:default": ":printer_collision_sdf",
    }),
    sdf_assets = [
        "frame.obj",
        "heatbed.obj",
        "door.obj",
        # Design G door handle (doorHandle/README.md).
        "doorHandle/aruco_1.glb",
        "doorHandle/e_handle_arms.obj",
        "doorHandle/e_handle_bar.obj",
        "doorHandle/e_handle_block.obj",
        "doorHandle/e_handle_hardware.obj",
    ],
)

intrinsic_scene_object(
    name = "printer",
    manifest = "printer_manifest.textproto",
    scene_object = ":printer_scene_object",
)
