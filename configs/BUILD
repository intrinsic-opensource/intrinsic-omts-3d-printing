package(default_visibility = ["//visibility:public"])

# Configs are grouped per robot cell. "common" holds the files that are
# genuinely cell-independent; every other directory is one cell.
_CONFIG_GLOB = [
    "*/*.pbtxt",
    "*/*.textproto",
    "*/*.yaml",
]

exports_files(glob(_CONFIG_GLOB))

# The reBot cell's real arm: its own calibration (rebot/real_arm/README.md).
exports_files([
    "rebot/real_arm/a_frames.updates.pbtxt",
    "rebot/real_arm/named_configurations.updates.pbtxt",
    "rebot/real_arm/printer.updates.pbtxt",
    "rebot/real_arm/realsense_mount.updates.pbtxt",
    "rebot/real_arm/rebot_gripper_limits.updates.pbtxt",
    "rebot/real_arm/rebot_module_config.textproto",
    "rebot/real_arm/view.updates.pbtxt",
])

filegroup(
    name = "all_configs",
    # The real arm's files too, so test_world_configs parses them; they stay
    # out of all_world_updates, which apply_scene_updates --setup discovers.
    srcs = glob(_CONFIG_GLOB + [
        "rebot/real_arm/*.pbtxt",
        "rebot/real_arm/*.textproto",
    ]),
)

filegroup(
    name = "all_world_updates",
    srcs = glob(["*/*.updates.pbtxt"]),
)
