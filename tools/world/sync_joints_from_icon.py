# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Sets the belief world's joints to what ICON senses. Commands nothing.

On a real deployment the belief world's joints change only when a skill runs.
After a preview (which leaves its planned end state there), an E-stop, or the
arm moved by hand, the belief world no longer matches the arm, and the planner
checks collisions against the wrong pose. This reads each ICON part's sensed
joint positions and writes them to the matching world object.

  bazel run //tools/world:sync_joints_from_icon -- --address=127.0.0.1:17080 \\
      --part arm=rebot --part gripper=gripper

Without --write it only prints the belief and sensed values.
"""

import argparse
from collections.abc import Sequence

from intrinsic.icon.python import icon_api
from intrinsic.solutions import deployments
from intrinsic.util.grpc import connection


def parse_part(spec: str) -> tuple[str, str]:
  """`icon_part=world_object` -> (icon_part, world_object)."""
  part, sep, obj = spec.partition("=")
  if not sep or not part or not obj:
    raise argparse.ArgumentTypeError(
      f"--part wants icon_part=world_object, got {spec!r}"
    )
  return part, obj


def fit_to_object(sensed: Sequence[float], num_joints: int) -> list[float]:
  """The sensed values for an object with `num_joints` joints. A one-joint
  ICON part on a two-finger object (both fingers at the same value) is
  repeated; any other mismatch is an error."""
  values = [float(v) for v in sensed]
  if len(values) == num_joints:
    return values
  if len(values) == 1:
    return values * num_joints
  raise ValueError(
    f"ICON reports {len(values)} joints, the world object has {num_joints}"
  )


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
  parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
  parser.add_argument("--address", default="127.0.0.1:17080")
  parser.add_argument("--icon", default="icon", help="ICON instance name.")
  parser.add_argument(
    "--part",
    action="append",
    type=parse_part,
    default=None,
    help="icon_part=world_object; repeat (default: arm=rebot, gripper=gripper).",
  )
  parser.add_argument(
    "--write", action="store_true", help="Write the sensed values."
  )
  return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> None:
  args = parse_args(argv)
  parts = args.part or [("arm", "rebot"), ("gripper", "gripper")]
  solution = deployments.connect(address=args.address)
  client = icon_api.Client.connect_with_params(
    connection.ConnectionParams(args.address, args.icon)
  )
  status = client.get_status().part_status
  world = solution.world
  for part, obj_name in parts:
    if part not in status:
      raise SystemExit(f"ICON has no part {part!r}: {sorted(status)}")
    obj = world.get_kinematic_object(obj_name)
    belief = list(obj.joint_positions)
    sensed = fit_to_object(
      [j.position_sensed for j in status[part].joint_states], len(belief)
    )
    worst = max(abs(a - b) for a, b in zip(belief, sensed, strict=True))
    print(f"{part} -> {obj_name}")
    print(f"  belief: {[round(v, 4) for v in belief]}")
    print(f"  sensed: {[round(v, 4) for v in sensed]}  (max diff {worst:.4f})")
    if args.write:
      world.update_joint_positions(obj, sensed)
      print("  written")
  if not args.write:
    print("Nothing written (--write to write).")


if __name__ == "__main__":
  main()
