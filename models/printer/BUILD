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
# (configs/rebot/cube40.updates.pbtxt, run with app_config_cube40.yaml). The
# layouts are values of one flag, so they cannot be combined: each places the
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

genrule(
    name = "printer_passive_sdf",
    srcs = ["3d_printer.sdf"],
    outs = ["3d_printer_passive.sdf"],
    cmd = "sed 's|</model>|<plugin filename=\"gz-sim-joint-state-publisher-system\" name=\"gz::sim::systems::JointStatePublisher\"><joint_name>door_hinge</joint_name></plugin></model>|' $< > $@",
)

sdf_scene_object(
    name = "printer_scene_object",
    src = select({
        ":hinge_passive": ":3d_printer_passive.sdf",
        "//conditions:default": "3d_printer.sdf",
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
