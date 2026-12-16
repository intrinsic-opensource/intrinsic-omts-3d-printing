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
    "rebot/real_arm/printer_away.updates.pbtxt",
    "rebot/real_arm/realsense_mount.updates.pbtxt",
    "rebot/real_arm/rebot_gripper_limits.updates.pbtxt",
    "rebot/real_arm/rebot_module_config.textproto",
    "rebot/real_arm/view.updates.pbtxt",
    "rebot/real_arm/wall.updates.pbtxt",
])

filegroup(
    name = "all_configs",
    srcs = glob(_CONFIG_GLOB),
)

filegroup(
    name = "all_world_updates",
    srcs = glob(["*/*.updates.pbtxt"]),
)
