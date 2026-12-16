# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Plans the grasp for an estimated part and a hover frame short of it (7e).

Reads --object's pose in root (where `estimate_box` put it), runs the cell's
`ai.omts.plan_cuboid_grasp` skill on it with the real cube's settings (tilt,
yaw symmetry, pre-grasp distance, as in `configs/rebot/app_config_cube40.yaml`)
and writes three frames under root:

  * `hover_pregrasp`: the pre-grasp, --approach_offset back along the approach;
  * `hover_grasp`: the grasp itself (tool frame at the part's centre);
  * `grasp_hover`: the grasp backed off --hover_offset along the approach, so
    the open jaws stop just short of the part and the miss can be measured.

The skill is given `root` as its camera, so the pose it composes with is the
identity and the part's root pose is used as is. Each frame is checked against
the reBot's IK (`kin.py`) and printed with its joints and limit margin. Nothing
moves; move with `//tools/jogging:move_to_frame` (--arm_part_name rebot).

  bazel run //research/tools:grasp_hover -- --address=127.0.0.1:17080
"""

import argparse
import sys

import numpy as np

from research.tools import box_pose, kin

PREGRASP = "hover_pregrasp"
GRASP = "hover_grasp"
HOVER = "grasp_hover"


def backed_off(position, rot: np.ndarray, distance: float) -> np.ndarray:
  """`position` moved `distance` back along the tool's approach (its z)."""
  return np.asarray(position, float) - distance * rot[:, 2]


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument("--object", default="test_cuboid_40x40x40")
  parser.add_argument("--tool_object", default="gripper")
  parser.add_argument("--tool_frame", default="tool_frame")
  parser.add_argument("--approach_offset", type=float, default=0.06)
  parser.add_argument(
    "--hover_offset",
    type=float,
    default=0.03,
    help="distance of grasp_hover back along the approach from the grasp (m)",
  )
  parser.add_argument("--tilt", type=float, default=75.0)
  parser.add_argument("--yaw_symmetry", type=float, default=90.0)
  parser.add_argument(
    "--min_safe_z",
    type=float,
    default=0.0,
    help="lowest allowed part centre in root (the table is ~8 mm below 0)",
  )
  args = parser.parse_args(argv)
  if args.hover_offset < 0 or args.approach_offset < args.hover_offset:
    print(
      "error: need 0 <= --hover_offset <= --approach_offset", file=sys.stderr
    )
    return 2

  from intrinsic.math.python import data_types, proto_conversion
  from intrinsic.solutions import behavior_tree as bt
  from intrinsic.solutions import deployments

  solution = deployments.connect(address=args.address)
  world = solution.world

  def matrix(pose) -> np.ndarray:
    q = pose.rotation.quaternion
    m = np.eye(4)
    m[:3, :3] = box_pose.quaternion_matrix(q.x, q.y, q.z, q.w)
    m[:3, 3] = [float(v) for v in pose.translation]
    return m

  part = world.get_transform(world.root, getattr(world, args.object))
  part_m = matrix(part)
  print(
    f"{args.object} in root: centre "
    f"({part_m[0, 3]:+.4f}, {part_m[1, 3]:+.4f}, {part_m[2, 3]:+.4f}) m"
  )

  plan = solution.skills.ai.omts.plan_cuboid_grasp(
    camera_t_target=proto_conversion.pose_to_proto(part),
    camera_name="root",
    parent_object="root",
    pregrasp_frame_name=PREGRASP,
    grasp_frame_name=GRASP,
    tool_object_name=args.tool_object,
    tool_frame_name=args.tool_frame,
    approach_offset_z=args.approach_offset,
    min_safe_z=args.min_safe_z,
    approach_tilt_degrees=args.tilt,
    yaw_symmetry_degrees=args.yaw_symmetry,
  )
  solution.executive.run(
    bt.BehaviorTree(root=bt.Task(action=plan, name="Plan grasp"))
  )

  grasp = world.get_transform(world.root, world.root.get_frame(GRASP))
  grasp_m = matrix(grasp)
  hover_t = backed_off(grasp_m[:3, 3], grasp_m[:3, :3], args.hover_offset)
  hover = data_types.Pose3(rotation=grasp.rotation, translation=hover_t)
  if HOVER in world.root.frame_names:
    world.update_transform(
      node_a=world.root, node_b=world.root.get_frame(HOVER), a_t_b=hover
    )
  else:
    world.create_frame(
      frame_name=HOVER, parent=world.root, parent_t_frame=hover
    )

  base_m = matrix(world.get_transform(world.root, world.rebot))
  base_inv = np.linalg.inv(base_m)
  approach = grasp_m[:3, 2]
  print(
    f"approach direction ({approach[0]:+.3f}, {approach[1]:+.3f}, "
    f"{approach[2]:+.3f}), tilt {args.tilt:g} deg"
  )
  rng = np.random.default_rng(0)
  ok = True
  for name in (PREGRASP, HOVER, GRASP):
    m = matrix(world.get_transform(world.root, world.root.get_frame(name)))
    solutions = kin.ik(base_inv @ m, 40, rng)
    p = m[:3, 3]
    line = f"{name:15s} ({p[0]:+.4f}, {p[1]:+.4f}, {p[2]:+.4f}) m: "
    if not solutions:
      ok = False
      print(line + "NO IK SOLUTION")
      continue
    q = max(solutions, key=kin.limit_margin)
    joints = ", ".join(f"{v:+.3f}" for v in q)
    print(line + f"joints [{joints}], margin {kin.limit_margin(q):.3f} rad")
  return 0 if ok else 1


if __name__ == "__main__":
  raise SystemExit(main())
