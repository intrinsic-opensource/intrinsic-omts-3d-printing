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
# layout=unload: the printer at d 0.75, where the arm reaches both the door's
# swing and the bed, with the 40 mm cube on the bed and the Benchy and the
# 80 x 20 x 40 block parked (configs/rebot/printer_unload.updates.pbtxt). The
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
        "unload",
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
    name = "layout_unload",
    flag_values = {":layout": "unload"},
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
#
# hinge=self_closing: passive, and the hinge shuts the door by itself from
# about 15 deg (printer_self_closing_sdf below); further open it stays where it
# is left. The 15 deg is the user's statement about the real hinges; the torque
# is an ASSUMPTION, not measured on a printer. Like hinge=passive it changes the
# shared printer asset, so it changes the omts cell (//:omts_solution) too.
string_flag(
    name = "hinge",
    build_setting_default = "held",
    values = [
        "held",
        "passive",
        "self_closing",
    ],
)

config_setting(
    name = "hinge_passive",
    flag_values = {":hinge": "passive"},
)

config_setting(
    name = "hinge_self_closing",
    flag_values = {":hinge": "self_closing"},
)

genrule(
    name = "printer_passive_sdf",
    srcs = ["3d_printer.sdf"],
    outs = ["3d_printer_passive.sdf"],
    cmd = "sed 's|</model>|<plugin filename=\"gz-sim-joint-state-publisher-system\" name=\"gz::sim::systems::JointStatePublisher\"><joint_name>door_hinge</joint_name></plugin></model>|' $< > $@",
)

# The self-closing hinge, from plugins that are linked into Core's simulator
# (a spring in the SDF would not do: Core's import keeps only a joint's damping
# and friction, and a spring acts over the whole range). It is a real torque on
# the joint, simulated with everything else; nothing writes the door's angle.
#   1. PosePublisher publishes the printer's link poses in the model's frame.
#      With the door open by theta, door_link's orientation.z is
#      -sin(theta / 2), which is 0 at the closed door.
#   2. TriggeredPublishers watch it: inside |z| <= sin(15 deg / 2) = 0.1305
#      they command the closing torque, outside they command 0. The link's
#      name is scoped by the printer's parent ("rebot_ground::printer::
#      door_link" in the reBot layouts, "printer::door_link" under root), so
#      there is a pair for each. (The trigger cannot read the joint's angle
#      from JointStatePublisher: it matches no field inside a repeated one.)
#   3. ApplyJointForce applies the last command to door_hinge.
# +0.4 N m closes (q grows to the closed 3.14159). The hinge's own friction
# (0.2 N m) and damping (0.5 N m s/rad), from 3d_printer.sdf, leave 0.4 rad/s:
# under a second from 15 deg, and about 0.9 N at the handle's bar.
genrule(
    name = "printer_self_closing_sdf",
    srcs = [
        "3d_printer_passive.sdf",
        "self_closing_hinge.sdf.frag",
    ],
    outs = ["3d_printer_self_closing.sdf"],
    cmd = "sed -e '\\#</model>#{' -e 's#</model>##' -e 'r $(location self_closing_hinge.sdf.frag)' -e 'a </model>' -e '}' $(location 3d_printer_passive.sdf) > $@",
)

sdf_scene_object(
    name = "printer_scene_object",
    src = select({
        ":hinge_passive": ":3d_printer_passive.sdf",
        ":hinge_self_closing": ":3d_printer_self_closing.sdf",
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
