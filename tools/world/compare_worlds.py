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

"""Compares the belief world with Gazebo's, object by object.

For each object: present in belief, in Gazebo, or both, and the position
(mm) and orientation (deg) difference. Gazebo's side is the solution's
`sim_world`, whose object poses follow the simulator. Its JOINT values do not:
they keep what the last simulation reset wrote (checked: the door at 114.8 deg
in Gazebo read 0 deg there), so joints are not compared. The door's angle is
read from Gazebo's own pose stream instead (`gz topic`, door_link's pose in
the printer's frame) and shown next to the belief's. Read-only: it changes
neither world.

With --markers it also draws every belief object into a running Gazebo GUI
(`gz sim -g`, see view_worlds.sh) as a magenta "ghost": its name, an axis
triad at its origin and, for the known test parts, their box. Gazebo's own
models are drawn as usual, so an object only in belief is a ghost with no
model, and one only in Gazebo is a model with no ghost. The markers go through
the `gz` command line (its Python bindings do not match this Python), so the
GZ_PARTITION, GZ_IP and GZ_RELAY variables must be set as for the GUI.

  bazel run //tools/world:compare_worlds -- --address=localhost:17080 --watch 1
"""

import argparse
import dataclasses
import json
import math
import subprocess
import sys
import time
from collections.abc import Mapping, Sequence

import numpy as np
from intrinsic.solutions import deployments, worlds

from src.core import door

SIM_WORLD_ID = "sim_world"
# Objects that are part of every cell and say nothing about the scene.
IGNORED = frozenset({"root", "ground"})
# Box sizes (m) of known parts, whose frames are their box centres.
PART_BOXES: Mapping[str, tuple[float, float, float]] = {
  "test_cuboid_40x40x40": (0.04, 0.04, 0.04),
  "test_cuboid_80x20x40": (0.08, 0.02, 0.04),
  "test_benchy": (0.060, 0.031, 0.048),
}
MARKER_NS = "belief"


@dataclasses.dataclass(frozen=True)
class ObjectState:
  """An object's pose in its world's root frame, and its joints."""

  root_t_object: np.ndarray
  joints: tuple[float, ...] = ()


# The printer's door (models/printer): door_hinge is closed at door.Q_UPPER
# and opens toward smaller q (src/core/door.py); door_link's pose in the
# printer frame has orientation.z = -sin(theta / 2) at a door opened by theta.
PRINTER = "printer"
DOOR_LINK = "door_link"


def belief_door_deg(state: ObjectState | None) -> float | None:
  """The door angle in belief (deg, 0 closed), from door_hinge."""
  if state is None or not state.joints:
    return None
  return door.q_to_theta(state.joints[0])


def door_deg_from_quaternion(z: float, w: float) -> float:
  """The door angle (deg) from door_link's orientation in the printer frame."""
  yaw = 2.0 * math.atan2(z, w)
  return -math.degrees((yaw + math.pi) % (2.0 * math.pi) - math.pi)


def gazebo_door_deg() -> float | None:
  """The door angle in Gazebo (deg), or None if it cannot be read."""
  try:
    r = subprocess.run(
      [
        "gz",
        "topic",
        "-e",
        "-t",
        "/world/default/pose/info",
        "-n",
        "1",
        "--json-output",
      ],
      capture_output=True,
      text=True,
      timeout=10,
      check=False,
    )
    lines = r.stdout.strip().splitlines()
    if not lines:
      return None
    for pose in json.loads(lines[-1]).get("pose", []):
      if pose.get("name") == DOOR_LINK:
        q = pose.get("orientation", {})
        return door_deg_from_quaternion(q.get("z", 0.0), q.get("w", 1.0))
  except (OSError, subprocess.TimeoutExpired, ValueError):
    return None
  return None


@dataclasses.dataclass(frozen=True)
class Row:
  """One object's comparison."""

  name: str
  in_belief: bool
  in_gazebo: bool
  position_mm: float | None = None
  rotation_deg: float | None = None

  def differs(self, tol_mm: float, tol_deg: float) -> bool:
    if not (self.in_belief and self.in_gazebo):
      return True
    return self.position_mm > tol_mm or self.rotation_deg > tol_deg


def compare(
  belief: Mapping[str, ObjectState],
  gazebo: Mapping[str, ObjectState],
) -> list[Row]:
  """Rows for every object of either world, sorted by name."""
  rows = []
  for name in sorted(set(belief) | set(gazebo)):
    b, g = belief.get(name), gazebo.get(name)
    if b is None or g is None:
      rows.append(Row(name, b is not None, g is not None))
      continue
    d = np.linalg.inv(g.root_t_object) @ b.root_t_object
    cos = np.clip((np.trace(d[:3, :3]) - 1.0) / 2.0, -1.0, 1.0)
    rows.append(
      Row(
        name,
        True,
        True,
        float(
          np.linalg.norm(b.root_t_object[:3, 3] - g.root_t_object[:3, 3])
          * 1000.0
        ),
        math.degrees(math.acos(cos)),
      )
    )
  return rows


def format_rows(rows: Sequence[Row], tol_mm: float, tol_deg: float) -> str:
  """A fixed-width table; differing rows are marked with '!'."""
  out = [
    f"  {'object':28s} {'belief':6s} {'gazebo':6s} {'d mm':>8s} {'d deg':>7s}"
  ]
  for r in rows:
    mark = "!" if r.differs(tol_mm, tol_deg) else " "
    pos = "" if r.position_mm is None else f"{r.position_mm:8.1f}"
    rot = "" if r.rotation_deg is None else f"{r.rotation_deg:7.2f}"
    out.append(
      f"{mark} {r.name:28s} {'yes' if r.in_belief else '-':6s}"
      f" {'yes' if r.in_gazebo else '-':6s} {pos:>8s} {rot:>7s}"
    )
  return "\n".join(out)


def _matrix(pose) -> np.ndarray:
  m = np.eye(4)
  m[:3, :3] = pose.rotation.matrix3x3()
  m[:3, 3] = pose.translation
  return m


def read_world(world) -> dict[str, ObjectState]:
  """Every object's pose (root frame) and joints."""
  states = {}
  for name in world.list_object_names():
    if name in IGNORED:
      continue
    try:
      obj = world.get_object(name)
      pose = _matrix(world.get_transform(world.root, obj))
    except Exception:  # pylint: disable=broad-except
      continue  # Deleted while reading.
    try:
      joints = tuple(float(q) for q in obj.joint_positions)
    except Exception:  # pylint: disable=broad-except
      joints = ()
    states[name] = ObjectState(pose, joints)
  return states


def _color(r: float, g: float, b: float, a: float) -> str:
  c = f"{{ r: {r} g: {g} b: {b} a: {a} }}"
  return f"material {{ ambient {c} diffuse {c} emissive {c} }}"


def _pose(m: np.ndarray) -> str:
  w = math.sqrt(max(0.0, 1.0 + np.trace(m[:3, :3]))) / 2.0
  if w > 1e-6:
    x = (m[2, 1] - m[1, 2]) / (4 * w)
    y = (m[0, 2] - m[2, 0]) / (4 * w)
    z = (m[1, 0] - m[0, 1]) / (4 * w)
  else:  # A half turn: take the axis from the diagonal.
    x, y, z = (math.sqrt(max(0.0, (1 + m[i, i]) / 2)) for i in range(3))
    x = math.copysign(x, m[2, 1] - m[1, 2] or 1.0)
    y = math.copysign(y, m[0, 2] - m[2, 0] or 1.0)
    z = math.copysign(z, m[1, 0] - m[0, 1] or 1.0)
  t = m[:3, 3]
  return (
    f"pose {{ position {{ x: {t[0]} y: {t[1]} z: {t[2]} }}"
    f" orientation {{ x: {x} y: {y} z: {z} w: {w} }} }}"
  )


def marker_request(belief: Mapping[str, ObjectState]) -> str:
  """A gz.msgs.Marker_V that replaces all belief ghosts."""
  parts = [f'marker {{ ns: "{MARKER_NS}" action: DELETE_ALL }}']
  next_id = 1
  for name, state in sorted(belief.items()):
    m = state.root_t_object
    label = m.copy()
    label[:3, :3] = np.eye(3)
    label[2, 3] += 0.06
    parts.append(
      f'marker {{ ns: "{MARKER_NS}" id: {next_id} action: ADD_MODIFY'
      f' type: TEXT text: "{name}" {_pose(label)}'
      f" scale {{ x: 0.03 y: 0.03 z: 0.03 }} {_color(1, 0, 1, 1)} }}"
    )
    next_id += 1
    for axis, rgb in enumerate(((1, 0, 0), (0, 1, 0), (0, 0, 1))):
      tip = [0.0, 0.0, 0.0]
      tip[axis] = 0.08
      parts.append(
        f'marker {{ ns: "{MARKER_NS}" id: {next_id} action: ADD_MODIFY'
        f" type: LINE_LIST {_pose(m)} point {{ x: 0 y: 0 z: 0 }}"
        f" point {{ x: {tip[0]} y: {tip[1]} z: {tip[2]} }}"
        f" {_color(*rgb, 1)} }}"
      )
      next_id += 1
    size = PART_BOXES.get(name)
    if size is not None:
      parts.append(
        f'marker {{ ns: "{MARKER_NS}" id: {next_id} action: ADD_MODIFY'
        f" type: BOX {_pose(m)}"
        f" scale {{ x: {size[0]} y: {size[1]} z: {size[2]} }}"
        f" {_color(1, 0, 1, 0.35)} }}"
      )
      next_id += 1
  return " ".join(parts)


def send_markers(request: str) -> str | None:
  """Sends the markers to the GUI; returns an error text or None."""
  try:
    r = subprocess.run(
      [
        "gz",
        "service",
        "-s",
        "/marker_array",
        "--reqtype",
        "gz.msgs.Marker_V",
        "--reptype",
        "gz.msgs.Boolean",
        "--timeout",
        "3000",
        "--req",
        request,
      ],
      capture_output=True,
      text=True,
      timeout=10,
      check=False,
    )
  except (OSError, subprocess.TimeoutExpired) as e:
    return f"gz service failed: {e}"
  if "data: true" not in r.stdout:
    return (
      "no Gazebo GUI answered /marker_array (is `gz sim -g` running with"
      " the same GZ_PARTITION, GZ_IP and GZ_RELAY?) "
      + (r.stderr or r.stdout).strip()[:200]
    )
  return None


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument(
    "--watch",
    type=float,
    default=0.0,
    metavar="SECONDS",
    help="Repeat every SECONDS (0: once).",
  )
  parser.add_argument(
    "--markers",
    action="store_true",
    help="Draw the belief objects into a running Gazebo GUI.",
  )
  parser.add_argument("--tol_mm", type=float, default=2.0)
  parser.add_argument("--tol_deg", type=float, default=0.5)
  parser.add_argument(
    "--only_differences",
    action="store_true",
    help="List only the objects that differ.",
  )
  return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
  args = parse_args(argv)
  if args.watch < 0 or not all(v >= 0 for v in (args.tol_mm, args.tol_deg)):
    print("--watch and the tolerances must be >= 0.", file=sys.stderr)
    return 2
  solution = deployments.connect(address=args.address)
  if not solution.is_simulated:
    print("Not a simulated deployment: there is no Gazebo world.")
    return 1
  sim = worlds.ObjectWorld.connect(SIM_WORLD_ID, solution.grpc_channel)
  tols = (args.tol_mm, args.tol_deg)
  while True:
    belief = read_world(solution.world)
    rows = compare(belief, read_world(sim))
    if args.only_differences:
      rows = [r for r in rows if r.differs(*tols)]
    stamp = time.strftime("%H:%M:%S")
    n = sum(r.differs(*tols) for r in rows)
    print(f"\n[{stamp}] belief vs Gazebo: {n} object(s) differ")
    print(format_rows(rows, *tols))
    if PRINTER in belief:
      b, g = belief_door_deg(belief[PRINTER]), gazebo_door_deg()
      fmt = lambda v: "?" if v is None else f"{v:.1f} deg"  # noqa: E731
      print(f"  door: belief {fmt(b)}, Gazebo {fmt(g)}")
    if args.markers:
      error = send_markers(marker_request(belief))
      if error:
        print(f"[markers] {error}")
    if args.watch <= 0:
      return 0
    time.sleep(args.watch)


if __name__ == "__main__":
  sys.exit(main())
