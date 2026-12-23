# Seeed reBot Arm B601-RS (`ai.intrinsic.rebot_b601_rs`)

ICON hardware device for the Seeed Studio reBot Arm B601-RS:
6 revolute joints, without the gripper, which is the separate hardware device
[`//models/rebot_b601_rs_gripper`](../rebot_b601_rs_gripper/). Used by
`//:rebot_solution`.

In sim, Gazebo runs the hardware module itself and infers its interfaces
(`joint_position_command`, `joint_position_state`, `joint_velocity_state`,
`payload_*`, `safety_status`) from the arm's six joints, with Intrinsic's
Gazebo stub image, made visible by
`//bazel/patches:gazebo_hwm_stub_visibility.patch`. On the real arm
(`--//:rebot_hardware=real`, `--config=rebot_real`) the device runs the
actuator_chain hardware module's image (`hardware_modules/actuator_chain/`,
[`research/REAL_ARM.md`](../../research/REAL_ARM.md#2-deploy-and-run)) with the
arm's own config (`configs/rebot/real_arm/`).

## Files

| File | Origin |
| --- | --- |
| `rebot_b601_rs.sdf`, `*.glb` | Generated (see below). The arm carries `intrinsic:ik_solver` (`kinematic_chain`) and a `flange` attachment frame at `link6`. |
| `rebot_b601_rs_limits.updates.pbtxt` | Hand-written. Initial joint positions (the rest pose, every joint at 0) and joint limits. The system limits are the real arm's envelope from its actuator_chain driver config (`config/b601_rs.cfg`), as strang_prototype_icon's `models/b601_rs` generates them, with 0.05 rad of room below the rest for `joint2` and `joint3`. The application limits the planner uses have the same positions and are kept slow (0.5–0.75 rad/s, 3 rad/s²) so moves are easy to follow. |
| `rebot_b601_rs.named_configurations.pbtxt` | Hand-written. `home` (the folded rest, every joint at 0), `park_left` (`home` turned 90° to the left, `joint1` = −1.5708, for cells with something in front of the robot) and `ready` (tool pointing straight down, 0.30 m in front of the base, 0.10 m up). |
| `rebot_b601_rs_collisions.updates.pbtxt` | Hand-written. `link2` against `link5` is not checked: folded at the rest they are 2 mm apart, as on strang's model of the same arm. |
| `rebot_b601_rs_*manifest.textproto`, `rebot_b601_rs_default_config.pbtxt`, `BUILD` | Hardware device, scene object and service packaging. |
| `mesh_colors.json` | Color rules for the generator, shared with the gripper. |

## Source

The arm is generated from Seeed's
[reBotArmController_ROS2](https://github.com/Seeed-Projects/reBotArmController_ROS2)
RS URDF, `src/rebotarm_bringup/description/RS/urdf/ReBot_Arm_RS.urdf` at commit
`7506dc0fc5c2a7787dcb974d89d13f9f49d16d61`, licensed Apache-2.0 (its
`rebotarm_bringup/package.xml`; the repository has no LICENSE file). It is the
URDF the real arm's actuator_chain driver and strang_prototype_icon's
`models/b601_rs` follow, so joint angles here are the real arm's
([`research/REAL_ARM.md`](../../research/REAL_ARM.md#3-the-cell-and-calibration)).

Until 2026-12-15 the arm came from
[reBot-Isaacsim](https://github.com/Seeed-Projects/reBot-Isaacsim)'s
`urdf/00-arm-rs_asm-v3/` (commit `158f87317fcaa35a7d1706ef364e324d3565939e`,
MIT, [`LICENSE.reBot-Isaacsim`](LICENSE.reBot-Isaacsim)). It has the same joint
origins and meshes (within 3 mm per link), but every joint axis has the
opposite sign, so a joint angle there is the negative of the real arm's. The
gripper, [`//models/rebot_b601_rs_gripper`](../rebot_b601_rs_gripper/), is still
generated from reBot-Isaacsim, which corrects the finger travel of Seeed's
other RS URDFs (both fingers 0–0.05 m); `research/HANDOFF.md` §6.2 has the
details. The gripper's mount on the flange is the same in both URDFs.

## Regenerating

The arm, from reBotArmController_ROS2. Its meshes are in two folders, and the
generator finds them by file name in one, so link them together first:

```bash
curl -fsSL -o /tmp/rebot_ros2.tgz https://github.com/Seeed-Projects/reBotArmController_ROS2/archive/7506dc0fc5c2a7787dcb974d89d13f9f49d16d61.tar.gz
echo "60fbcb34b5da12dc908af28383f54c5d2f192747713e0d3cbdf5ef2d94c99b67  /tmp/rebot_ros2.tgz" | sha256sum -c
mkdir -p /tmp/rebot_ros2 /tmp/rebot_ros2_meshes && tar -xzf /tmp/rebot_ros2.tgz -C /tmp/rebot_ros2
R=/tmp/rebot_ros2/reBotArmController_ROS2-7506dc0fc5c2a7787dcb974d89d13f9f49d16d61/src/rebotarm_bringup/description/RS
ln -sf $R/meshes/shared/*.STL $R/meshes/visual/*.STL /tmp/rebot_ros2_meshes/

# Arm: everything except the gripper subtree.
bazel run //tools/models:urdf_to_sdf -- \
  --urdf=$R/urdf/ReBot_Arm_RS.urdf --mesh_dir=/tmp/rebot_ros2_meshes \
  --colors=models/rebot_b601_rs/mesh_colors.json \
  --visual_cell_size=0.002 --collision_cell_size=0.008 \
  --out_dir=models/rebot_b601_rs --model_name=rebot_b601_rs \
  --exclude_links=gripper_end --ik_solver=kinematic_chain --flange_link=link6
```

The gripper, from reBot-Isaacsim:

```bash
git clone --depth 1 https://github.com/Seeed-Projects/reBot-Isaacsim.git /tmp/reBot-Isaacsim
git -C /tmp/reBot-Isaacsim checkout 158f87317fcaa35a7d1706ef364e324d3565939e
M=/tmp/reBot-Isaacsim/urdf/00-arm-rs_asm-v3
COMMON="--urdf=$M/urdf/00-arm-rs_asm-v3.urdf --mesh_dir=$M/meshes \
  --colors=models/rebot_b601_rs/mesh_colors.json \
  --visual_cell_size=0.002 --collision_cell_size=0.008"

# Gripper: the subtree from gripper_end, with box collisions for the fingers.
bazel run //tools/models:urdf_to_sdf -- $COMMON \
  --out_dir=models/rebot_b601_rs_gripper --model_name=rebot_b601_rs_gripper \
  --root_link=gripper_end \
  --collision_boxes=models/rebot_b601_rs_gripper/finger_collision_boxes.json
```

The fingers collide as boxes, not meshes:
[`finger_collision_boxes.json`](../rebot_b601_rs_gripper/finger_collision_boxes.json)
gives each finger a stack of 19, in its link frame, that follows the finger's
taper to a near point. Each box covers one slice of the URDF's full-resolution
finger collision mesh along the finger (slice edges, in mm from the
fingertip: 0, 1.5, 3, 4.5, 6, 7.5, 9, 14, 19, …, 49, 52, 55, 58, 60, 73),
sized to that slice's extent, so it never cuts into the finger. It is within
2 mm of the real surface at the tip and 1.6 mm along the pad, and about 5 mm
on the rear flare's outside face; the inner faces are exactly the pads'. The
fingers' racks, inside the gripper body, have no collision. The finger shape
agrees with the convex finger pieces in Seeed's MuJoCo model
([ReBot_Arm_DigitalTwin_RS](https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS),
`rebotarm_mujoco_rs`) to about 1 mm.
Gazebo replaces mesh collisions with a convex decomposition, which on the
coarse finger meshes filled the space between pad and rack: the fingers stopped
1.75 mm short of a part and, tilted, dragged it when opening (HANDOFF step 2b).

The gripper is mounted on the flange by `configs/rebot/rebot.attachments.updates.pbtxt`,
with the URDF's `j_gripper_end` transform, which also adds `tool_frame` at the
fingertips.

The gripper is a simulation-only hardware device: its scene object plus
Intrinsic's pinch gripper realtime control service, commanded by
`ai.intrinsic.control_pinch_gripper`. Its instance config,
[`configs/rebot/gripper.instance.pbtxt`](../../configs/rebot/gripper.instance.pbtxt),
names the grasp/release signals. In sim, the service drives Gazebo's simulated
GPIO directly (no ICON digital I/O), and Gazebo's actuated gripper plugin moves
both fingers and holds a grasped object with a fixed joint. Finger joint 0 is
closed and 0.05 m is open, so the config sets `is_default_closed`.

## Current limitations

* **The system limits are the driver's envelope, not tested in this cell.**
  They come from the actuator_chain config, which has run on the real arm in
  strang_prototype_icon; the first power-up here (2026-12-15,
  [`research/REAL_ARM.md`](../../research/REAL_ARM.md#appendix-run-log)) ran
  within them.
* **The gripper's command path differs per mode.** In simulation the gripper
  is a Gazebo device; on the real arm the actuator_chain module drives the
  claw motor as ICON's `gripper` part and `ai.omts.move_icon_jaws` moves it
  (`IconJawsGripper`,
  [`research/REAL_ARM.md`](../../research/REAL_ARM.md#6-faults-and-recovery)).
* **Collision meshes are coarse simplifications** (8 mm vertex clustering),
  not conservative hulls. Revisit before relying on motion planning near
  obstacles. The fingers use boxes instead (see Regenerating).
* **Joint sign convention** is the real arm's (`joint2` and `joint3` from 0 to
  3.14, folded at 0), from Seeed's ROS 2 URDF. The real arm's motors haven't
  confirmed it in this cell yet; the first power-up does (step 4).
