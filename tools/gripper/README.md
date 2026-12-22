# Gripper Control CLI (`tools/gripper/`)

Command-line and interactive utility for testing and actuating Robotiq, DIO,
pinch (`control_pinch_gripper`) or ICON-part (`ai.omts.move_icon_jaws`, the
real reBot's jaws) end-effector grippers via SBL skills.

## CLI Target

| Target | Source File | Description |
| :--- | :--- | :--- |
| `//tools/gripper:control_gripper` | [`control_gripper.py`](control_gripper.py) | Instantiates `RobotiqGripper`, `DioGripper`, `PinchGripper` or `IconJawsGripper` and executes open/close tasks on `solution.executive`. |

## Usage Examples

```bash
# Open or close Robotiq gripper via CLI flags:
bazel run //tools/gripper:control_gripper -- \
  --address=localhost:17080 \
  --gripper_type=robotiq \
  --action=open

# Actuate DIO gripper pins:
bazel run //tools/gripper:control_gripper -- \
  --address=localhost:17080 \
  --gripper_type=dio \
  --action=close

# Grasp or release with a pinch gripper hardware device (the reBot gripper):
bazel run //tools/gripper:control_gripper -- \
  --address=localhost:17080 \
  --gripper_type=pinch \
  --resource_name=gripper \
  --action=open

# The real reBot's jaws (--//:rebot_hardware=real), by width through ICON's
# gripper part: open to 70 mm, close to 36 mm (defaults; a 40 mm part held
# 2 mm a side inside its width):
bazel run //tools/gripper:control_gripper -- \
  --address=127.0.0.1:17080 \
  --gripper_type=icon_jaws \
  --open_width_m=0.070 --close_width_m=0.036 \
  --action=close

# Launch interactive menu (omit --action):
bazel run //tools/gripper:control_gripper -- --address=localhost:17080
```
