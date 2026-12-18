# One specific arm's calibration: not for another reBot

These files describe **one physical arm**: the preassembled Seeed reBot B601-RS
on the bench next to this repository's cluster (calibrated 2026-12-10 for
`strang_prototype_icon`). They hold its seven motors' factory UIDs and the
caliper calibration of its stock claws. Another B601-RS has other UIDs and
other claw readings: the module refuses to enable an arm whose UIDs don't
match, and with someone else's claw window the gripper misreads open and
closed. To use another arm, scan and calibrate it (see "Another arm" below)
and replace these files.

They are the real-mode config of the reBot cell's arm device
(`--//:rebot_hardware=real`, `research/REAL_ARM_HANDOFF.md` step 3). Simulation
does not read them.

| File | What it is | From |
| --- | --- | --- |
| `b601_rs.local.cfg` | This arm's motor UIDs (`chain_cli scan --record`), over the library's shipped `config/b601_rs.cfg`, and its joint zero offsets (`joint.N.offset_rad`, set at the rest pose with a level, joint1 squared by hand, joint6 from the camera image, 2026-12-16) | strang `bench/library/b601_rs.local.cfg` at `95cb741`; the `include` path changed, to the library checkout next to this repository, and the offset added here |
| `b601_rs_claws.local.cfg` | This arm's claw window (closed at about 0 rad), caliper fit, claw damping and speed | strang `bench/library/b601_rs_claws.local.cfg` at `95cb741` |
| `b601_cube.cfg` | The grip profile: firmware cap 0.5 N·m, grip 0.45 N·m | strang `configs/chain/b601_cube.cfg` at `95cb741` |
| `b601_rs_soft.cfg` | Gravity feedforward and the softer gains for joints 1–3 | strang `configs/chain/b601_rs_soft.cfg` at `95cb741` |
| `rebot_real.cfg` | The composition the module runs: the four above, with the external-torque residual off (the reBot cell has no force-torque part) | written here, after strang's `site/b601_real_solo/b601_rs.cfg` |
| `rebot_gripper_limits.updates.pbtxt` | The real build's gripper fingers' limits (each at −width/2, −53.2 mm to 0; speeds at 0.75 of the claw's system speed, as strang plans them), applied to `models/rebot_b601_rs_gripper`'s real SDF | generated, see below |
| `named_configurations.updates.pbtxt` | The real build's `home` and `park_left` with joint2 at 0.05 instead of 0, off the shoulder's stop (about +0.021 after the offset): at 0 the motor pressed into it with about 4.6 N·m, at 0.05 it holds with about 0.8 N·m (2026-12-15) | written here |
| `realsense_mount.updates.pbtxt` | The wrist D415's colour lens on the flange, from the mount's STL (tape-checked on the real arm, 2026-12-16); used with `--//:camera=realsense --//:realsense_driver` | the mount's STL, see its header |
| `view.updates.pbtxt` | The real D415 build's `view`: square to the printer, the lens on its centreline 0.51 m from the bed's centre, 42.5 deg down; posed by hand, read from the encoders and squared with `kin.py` (2026-12-18) | computed, see its header |
| `printer.updates.pbtxt` | The real printer's pose, over the shared `configs/rebot/printer.updates.pbtxt`: its front face 385 mm from the base, 21 cm to the robot's left: origin at (0.5917, 0.2113), yaw 91.0 deg, from the D415 at the square `view` (tape: 390 mm, 21 cm; 2026-12-18) | measured, see its header |
| `wall.updates.pbtxt` | The wall 0.40 m to the right of the base (`models/cell_wall`, 2 m long, 1 m tall; length and height assumed) | measured distance |
| `rebot_module_config.textproto` | The device's real-mode default config: `rebot_real.cfg` flattened into a `HardwareModuleConfig` (200 Hz, `can0`), named after the `rebot` instance | generated, see below |

The strang files are MIT-licensed (Tim Flichy, `strang_prototype_icon`
`License.md`); the generated textproto keeps the generator's MIT header.

## Regenerating the module config

After changing any `.cfg` here, with the actuator_chain library checked out at
`../actuator_chain` (`hardware_modules/actuator_chain/README.md`):

```bash
bazel build @actuator_chain//:chain_cli
python3 -I ../actuator_chain/icon/gen_default_config.py \
  --config configs/rebot/real_arm/rebot_real.cfg --name rebot \
  --chain-cli bazel-bin/external/actuator_chain+/chain_cli \
  --out configs/rebot/real_arm/rebot_module_config.textproto
```

and the fingers' limits:

```bash
python3 -I ../actuator_chain/icon/gen_default_config.py \
  --config configs/rebot/real_arm/rebot_real.cfg --name rebot \
  --chain-cli bazel-bin/external/actuator_chain+/chain_cli \
  --no-module-config --application-scale 0.75 \
  --gripper-limits-pbtxt configs/rebot/real_arm/rebot_gripper_limits.updates.pbtxt \
  --gripper-joints joint_left,joint_right
```

The name must stay `rebot`, the device's instance name, which the real ICON
config (`configs/rebot/real_icon_config.textproto`) uses as its module name.

## Another arm

Follow the library's bring-up (`../actuator_chain/docs/bringup_b601_rs.md`):
record the new arm's UIDs with `chain_cli scan --record` into
`b601_rs.local.cfg`, calibrate its claws
(`../actuator_chain/docs/gripper_calibration.md`) into
`b601_rs_claws.local.cfg`, then regenerate the module config.
