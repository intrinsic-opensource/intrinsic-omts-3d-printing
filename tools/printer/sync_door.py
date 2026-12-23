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

"""Streams Gazebo's real door angle into the belief world.

The door hinge is passive in simulation, so the belief joints never follow the
physics. This tool reads door_link and crank_handle from Gazebo's
/world/default/pose/info (needs the gz CLI and the GZ_* environment of the
simulation, as for recording poses) and writes the door_hinge and crank_pivot
joints of the printer in the belief world, so RViz and the planner see the
real door. Simulation only (it refuses a non-simulated deployment): needs the
gz CLI with GZ_PARTITION=intrinsic_sim, GZ_IP=10.42.0.1 and GZ_RELAY=<Gazebo
pod IP> (see demo_open_door.sh). Only the joints door_hinge and crank_pivot
are written, at most --rate_hz, whenever Gazebo differs from the current
belief by --min_change_deg or more: a belief write by someone else (the door
tree's update_world) is put back to Gazebo's angle too. Non-finite angles are
skipped. Stop it with Ctrl-C (or --duration, which also holds when Gazebo
sends nothing).
"""

import argparse
import dataclasses
import json
import math
import queue
import signal
import subprocess
import sys
import threading
import time
from collections.abc import Iterator, Sequence
from typing import Any

import grpc
from intrinsic.solutions import deployments

from src.core import door, poses

PRINTER_OBJECT_NAME = "printer"
DOOR_JOINT_NAME = "door_hinge"
CRANK_JOINT_NAME = "crank_pivot"
DOOR_LINK = "door_link"
CRANK_LINK = "crank_handle"
POSE_TOPIC = "/world/default/pose/info"
GZ_ECHO = ["gz", "topic", "-e", "-t", POSE_TOPIC, "--json-output"]
# Warn when Gazebo sends no pose for this long (wrong GZ_RELAY, no simulation).
STALE_S = 5.0


def yaw(q: dict) -> float:
  """Yaw of a quaternion given as a JSON dict."""
  x, y, z, w = (float(q.get(k, 0.0)) for k in "xyzw")
  return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def joints_from_poses(
  msg: dict, q_lower: float = door.Q_LOWER
) -> tuple[float, float] | None:
  """(door q, crank pivot angle) in radians from a pose message, or None.

  `q_lower` is the hinge's open limit (door.Q_LOWER, the real door's stop;
  door.Q_LOWER_WIDE for the self-closing simulated hinge, `door.hinge_open_q`).
  None also when an angle is not finite: min/max pass NaN through, and a NaN
  must never reach the belief world.
  """
  door_yaw = crank_yaw = None
  for pose in msg.get("pose", []):
    name = pose.get("name")
    if name == DOOR_LINK:
      door_yaw = yaw(pose.get("orientation", {}))
    elif name == CRANK_LINK:
      crank_yaw = yaw(pose.get("orientation", {}))
  if door_yaw is None or crank_yaw is None:
    return None
  if not (math.isfinite(door_yaw) and math.isfinite(crank_yaw)):
    return None
  # Wrap to [-135, 225) and clamp: a door resting at either hinge limit can
  # read a hair outside its range (closed: just below 0; open: just above
  # 90, or 180 on the wide hinge).
  theta = (-math.degrees(door_yaw) + 135.0) % 360.0 - 135.0
  q = door.theta_to_q(
    min(max(theta, 0.0), door.q_to_theta(q_lower)), q_lower=q_lower
  )
  pivot = math.atan2(
    math.sin(crank_yaw - door_yaw), math.cos(crank_yaw - door_yaw)
  )
  return q, pivot


@dataclasses.dataclass(frozen=True)
class GazeboState:
  """One pose message of the simulation.

  Attributes:
      stamp_s: The message's simulation time.
      door_deg: The door's angle, 0 closed.
      door_q: ... as the door_hinge joint position, rad.
      crank_q: The crank_pivot joint position, rad.
      models: (position, quaternion x y z w) by name, for names that occur
        once. Gazebo gives a model's pose relative to what holds it: the parts
        stand in the world themselves, the printer is held by rebot_ground.
  """

  stamp_s: float
  door_deg: float
  door_q: float
  crank_q: float
  models: dict[str, poses.Pose]

  def in_world(self, name: str, held_by: str | None = None) -> poses.Pose:
    """`name`'s pose in the world; KeyError if Gazebo does not name it once."""
    pose = self.models[name]
    if held_by is None:
      return pose
    return poses.compose(self.models[held_by], pose)


def _pose(raw: dict) -> poses.Pose:
  p, q = raw.get("position", {}), raw.get("orientation", {})
  return (
    (float(p.get("x", 0)), float(p.get("y", 0)), float(p.get("z", 0))),
    tuple(float(q.get(k, 0)) for k in "xyzw"),
  )


def state_from_poses(
  msg: dict, q_lower: float = door.Q_LOWER
) -> GazeboState | None:
  """The state in a pose message, or None if any of it cannot be trusted.

  None without a time stamp, without the door, or with a pose that is not
  finite. Zero fields are absent from Gazebo's JSON. `q_lower`: as
  `joints_from_poses`.
  """
  joints = joints_from_poses(msg, q_lower)
  stamp = msg.get("header", {}).get("stamp")
  if joints is None or not stamp:
    return None
  stamp_s = float(stamp.get("sec", 0)) + float(stamp.get("nsec", 0)) * 1e-9
  named: dict[str, list[poses.Pose]] = {}
  for raw in msg.get("pose", []):
    named.setdefault(raw.get("name", ""), []).append(_pose(raw))
  models = {name: found[0] for name, found in named.items() if len(found) == 1}
  if not math.isfinite(stamp_s) or not all(
    poses.is_finite(pose) for pose in models.values()
  ):
    return None
  return GazeboState(
    stamp_s=stamp_s,
    door_deg=door.q_to_theta(joints[0]),
    door_q=joints[0],
    crank_q=joints[1],
    models=models,
  )


def _read_once(timeout_s: float) -> Iterator[dict]:
  """The pose messages of one `gz topic -n 1`; nothing when it fails."""
  try:
    out = subprocess.run(
      [*GZ_ECHO, "-n", "1"],
      capture_output=True,
      text=True,
      timeout=timeout_s,
      check=False,
    ).stdout
  except (OSError, subprocess.TimeoutExpired):
    return
  for line in out.splitlines():
    if line.startswith("{"):
      try:
        yield json.loads(line)
      except ValueError:
        continue


def gazebo_state(
  timeout_s: float = 5.0, q_lower: float = door.Q_LOWER
) -> GazeboState | None:
  """Gazebo's door, crank and object poses now, or None when unreadable.

  The simulation oracle, as `gazebo_door_deg`: never call it for a real cell.
  `q_lower`: as `joints_from_poses`.
  """
  for msg in _read_once(timeout_s):
    try:
      state = state_from_poses(msg, q_lower)
    except (TypeError, ValueError, AttributeError):
      continue
    if state is not None:
      return state
  return None


def gazebo_door_deg(timeout_s: float = 5.0) -> float | None:
  """Gazebo's door angle in degrees (the simulation oracle), or None.

  None when the gz CLI, its GZ_* environment or the simulation is missing.
  There is no such oracle on a real printer: never call it there.
  """
  for msg in _read_once(timeout_s):
    try:
      joints = joints_from_poses(msg)
    except ValueError:
      continue
    if joints is not None:
      return door.q_to_theta(joints[0])
  return None


class DoorSync:
  """Writes Gazebo's door and crank angles into the belief printer joints.

  Compares Gazebo with the belief as it is now, not with this tool's last
  write, so a belief write by someone else (the tree's update_world setting
  the angle it planned for) is corrected back to what Gazebo shows.
  """

  def __init__(self, world: Any, min_change_deg: float) -> None:
    self._world = world
    self._min_change = math.radians(min_change_deg)
    printer = world.get_kinematic_object(PRINTER_OBJECT_NAME)
    names = list(printer.joint_entity_names)
    self._i_door = names.index(DOOR_JOINT_NAME)
    self._i_crank = (
      names.index(CRANK_JOINT_NAME) if CRANK_JOINT_NAME in names else -1
    )

  def step(self, joints: tuple[float, float]) -> bool:
    """Writes `joints` if the belief differs from them; True if written."""
    printer = self._world.get_kinematic_object(PRINTER_OBJECT_NAME)
    positions = [float(v) for v in printer.joint_positions]
    pairs = [(joints[0], positions[self._i_door])]
    if self._i_crank >= 0:
      pairs.append((joints[1], positions[self._i_crank]))
    if all(abs(a - b) < self._min_change for a, b in pairs):
      return False
    positions[self._i_door] = joints[0]
    if self._i_crank >= 0:
      positions[self._i_crank] = joints[1]
    self._world.update_joint_positions(printer, positions)
    return True


def _pump(stream: Any, lines: queue.Queue) -> None:
  """Copies `stream` lines into `lines`, then None at its end."""
  for line in stream:
    lines.put(line)
  lines.put(None)


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument("--rate_hz", type=float, default=10.0)
  parser.add_argument(
    "--min_change_deg",
    type=float,
    default=0.2,
    help="Skip belief writes when the belief is closer than this to Gazebo.",
  )
  parser.add_argument(
    "--duration",
    type=float,
    default=0.0,
    help="Stop after this many seconds (0: until interrupted).",
  )
  return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
  args = parse_args(argv)
  # A plain kill (SIGTERM) should stop it as cleanly as Ctrl-C.
  signal.signal(signal.SIGTERM, signal.default_int_handler)
  solution = deployments.connect(address=args.address)
  if not solution.is_simulated:
    print(
      "ERROR: not a simulated deployment. sync_door copies Gazebo's door into"
      " the belief world; a real printer has no such measurement."
    )
    return 1
  sync = DoorSync(solution.world, args.min_change_deg)

  try:
    proc = subprocess.Popen(
      GZ_ECHO, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True
    )
  except OSError as e:
    print(f"ERROR: cannot start the gz CLI: {e}")
    return 1
  # A reader thread, so --duration holds even when no message ever arrives.
  lines: queue.Queue = queue.Queue()
  threading.Thread(target=_pump, args=(proc.stdout, lines), daemon=True).start()
  print(f"Syncing the belief door from Gazebo ({POSE_TOPIC}); Ctrl-C stops.")
  start = last_msg = time.monotonic()
  last_write = -math.inf
  writes = 0
  rc = 0
  warned = False
  try:
    while True:
      now = time.monotonic()
      if args.duration and now - start >= args.duration:
        break
      try:
        line = lines.get(timeout=0.5)
      except queue.Empty:
        if not warned and now - last_msg > STALE_S:
          print(
            f"[-] No Gazebo poses for {STALE_S:g} s: check GZ_PARTITION,"
            " GZ_IP and GZ_RELAY.",
            flush=True,
          )
          warned = True
        continue
      if line is None:
        print("ERROR: gz topic stopped.")
        rc = 1
        break
      now = last_msg = time.monotonic()
      warned = False
      if not line.startswith("{") or now - last_write < 1.0 / args.rate_hz:
        continue
      try:
        joints = joints_from_poses(json.loads(line))
      except ValueError:
        continue
      if joints is None:
        continue
      try:
        if not sync.step(joints):
          continue
      except grpc.RpcError as e:
        # A write can race the tree's update_world, which locks the world;
        # skip it, the next message retries against the then-current belief.
        print(f"[-] Belief write failed ({e}); retrying.", flush=True)
        continue
      last_write, writes = now, writes + 1
      print(
        f"  door {door.q_to_theta(joints[0]):6.1f} deg"
        f" crank {math.degrees(joints[1]):7.1f} deg",
        flush=True,
      )
  except KeyboardInterrupt:
    pass
  finally:
    proc.terminate()
  print(f"Stopped after {writes} belief writes.")
  return rc


if __name__ == "__main__":
  sys.exit(main())
