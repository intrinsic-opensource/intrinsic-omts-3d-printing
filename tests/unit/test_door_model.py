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

"""Tests for the printer door model: src/core/door.py against the SDF.

The SDF tests read the geometry from the model files and check the claims in
door.py's and the SDF's comments from that geometry, not from door.py's own
constants.
"""

import json
import math
import pathlib
import re
import struct
import xml.etree.ElementTree as ET

from absl.testing import absltest

from src.core import door

_SDF = pathlib.Path("models/printer/3d_printer.sdf")
_DOOR_OBJ = pathlib.Path("models/printer/door.obj")
_TILE_GLB = pathlib.Path("models/printer/aruco_1.glb")
_GRIPPER_GLB = pathlib.Path(
  "models/rebot_b601_rs_gripper/gripper_end_collision.glb"
)
_DOOR_TEST = pathlib.Path("configs/rebot/printer_door_test.updates.pbtxt")


def _model() -> ET.Element:
  return ET.parse(_SDF).getroot().find("model")


def _by_name(parent: ET.Element, tag: str, name: str) -> ET.Element:
  for el in parent.iter(tag):
    if el.get("name") == name:
      return el
  raise AssertionError(f"<{tag} name={name!r}> not in the SDF")


def _pose(el: ET.Element) -> list[float]:
  p = el.find("pose")
  return [float(v) for v in p.text.split()] if p is not None else [0.0] * 6


def _floats(el: ET.Element, path: str) -> list[float]:
  return [float(v) for v in el.find(path).text.split()]


def _rot(roll: float, pitch: float, yaw: float):
  cr, sr = math.cos(roll), math.sin(roll)
  cp, sp = math.cos(pitch), math.sin(pitch)
  cy, sy = math.cos(yaw), math.sin(yaw)
  return (
    (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
    (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
    (-sp, cp * sr, cp * cr),
  )


def _mv(m, v):
  return tuple(sum(m[i][j] * v[j] for j in range(3)) for i in range(3))


def _axis_angle(axis, angle):
  x, y, z = axis
  c, s, t = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
  return (
    (t * x * x + c, t * x * y - s * z, t * x * z + s * y),
    (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
    (t * x * z - s * y, t * y * z + s * x, t * z * z + c),
  )


def _door_to_printer(q: float):
  """SDF kinematics of door_hinge: door_link point -> base_link point at q.

  The link pose is the pose at q = 0; the joint (no pose of its own) turns the
  child by q about <xyz>, expressed in the child frame (SDF 1.8).
  """
  model = _model()
  pose = _pose(_by_name(model, "link", "door_link"))
  axis = _floats(_by_name(model, "joint", "door_hinge"), "axis/xyz")
  r_pose = _rot(*pose[3:])
  r_q = _axis_angle(axis, q)

  def f(p):
    w = _mv(r_pose, _mv(r_q, p))
    return tuple(w[i] + pose[i] for i in range(3))

  return f


def _box(el: ET.Element):
  """(centre, half sizes) of an axis-aligned box element in its link frame."""
  pose = _pose(el)
  assert all(abs(a) < 1e-9 for a in pose[3:]), el.get("name")
  half = [v / 2 for v in _floats(el, "geometry/box/size")]
  return pose[:3], half


def _glb_bounds(path: pathlib.Path):
  """(min, max) of the first POSITION accessor of a GLB file."""
  data = path.read_bytes()
  length = struct.unpack("<I", data[12:16])[0]
  doc = json.loads(data[20 : 20 + length])
  acc = [a for a in doc["accessors"] if "min" in a][0]
  return acc["min"], acc["max"]


def _obj_bounds(path: pathlib.Path):
  """(min, max) over the vertices of a Wavefront .obj file."""
  pts = [
    [float(v) for v in line.split()[1:4]]
    for line in path.read_text().splitlines()
    if line.startswith("v ")
  ]
  return (
    [min(p[i] for p in pts) for i in range(3)],
    [max(p[i] for p in pts) for i in range(3)],
  )


def _door_test_printer_pose():
  """(x, y, yaw) of the printer in root, from the door-test world updates."""
  text = _DOOR_TEST.read_text()
  block = re.search(
    r'node_b \{\s*by_name \{\s*object \{\s*object_name: "printer"[\s\S]*?'
    r"a_t_b \{([\s\S]*?)\n    \}",
    text,
  ).group(1)
  num = dict(re.findall(r"(\w+): (-?[\d.]+)", block.split("orientation")[0]))
  quat = dict(re.findall(r"(\w+): (-?[\d.]+)", block.split("orientation")[1]))
  yaw = 2 * math.atan2(float(quat["z"]), float(quat["w"]))
  return float(num["x"]), float(num["y"]), yaw


class DoorModelTest(absltest.TestCase):
  def test_angle_convention(self):
    self.assertAlmostEqual(door.theta_to_q(0), door.Q_UPPER, places=4)
    self.assertAlmostEqual(door.theta_to_q(180), 0.0)
    self.assertAlmostEqual(door.q_to_theta(math.pi / 2), 90.0)
    with self.assertRaises(ValueError):
      door.theta_to_q(190)
    with self.assertRaises(ValueError):
      door.theta_to_q(-5)

  def test_marker_rotation_is_proper(self):
    _, rot = door.MARKERS[1]
    for i in range(3):
      norm = sum(rot[i][j] ** 2 for j in range(3))
      self.assertAlmostEqual(norm, 1.0)
    det = (
      rot[0][0] * (rot[1][1] * rot[2][2] - rot[1][2] * rot[2][1])
      - rot[0][1] * (rot[1][0] * rot[2][2] - rot[1][2] * rot[2][0])
      + rot[0][2] * (rot[1][0] * rot[2][1] - rot[1][1] * rot[2][0])
    )
    self.assertAlmostEqual(det, 1.0)

  def test_there_is_one_big_marker_that_looks_out(self):
    self.assertEqual(list(door.MARKERS), [1])
    self.assertGreaterEqual(door.MARKER_SIZE_M, 0.08)
    # Marker z axis points into the marker: -y_printer for the outer face.
    _, rot1 = door.marker_in_printer(1, 0.0)
    self.assertAlmostEqual(rot1[1][2], -1.0)

  def test_rpy_roundtrip(self):
    _, rot = door.MARKERS[1]
    m = _rot(*door.mat_to_rpy(rot))
    for i in range(3):
      for j in range(3):
        self.assertAlmostEqual(m[i][j], rot[i][j], places=9)


class SdfHingeTest(absltest.TestCase):
  def test_no_self_collision(self):
    # The hinge axis lies inside a bezel box, so the pane overlaps the frame
    # at every angle (see the note at door_hinge): with self collision on,
    # the door would jam.
    self.assertEqual(_model().find("self_collide").text.strip(), "false")

  def test_hinge_joint(self):
    joint = _by_name(_model(), "joint", "door_hinge")
    self.assertEqual(joint.get("type"), "revolute")
    self.assertEqual(joint.find("parent").text, "base_link")
    self.assertEqual(joint.find("child").text, "door_link")
    # door.py's limits are the SDF's; lower is fully open, upper closed.
    lower = float(joint.find("axis/limit/lower").text)
    upper = float(joint.find("axis/limit/upper").text)
    self.assertEqual(lower, door.Q_LOWER)
    self.assertEqual(upper, door.Q_UPPER)
    self.assertAlmostEqual(door.q_to_theta(lower), 180.0, places=9)
    self.assertAlmostEqual(door.q_to_theta(upper), 0.0, places=3)

  def test_door_py_matches_the_sdf_kinematics(self):
    # Pins door_link's pose, the axis and its sign against point_in_printer.
    pts = [(-0.354, 0.005, 0.0), (0.0, 0.0, 0.0), (-0.454, 0.016, 0.175)]
    for theta in (0.0, 30.0, 90.0, 135.0, 180.0):
      f = _door_to_printer(door.theta_to_q(theta))
      for p in pts:
        for a, b in zip(f(p), door.point_in_printer(p, theta), strict=True):
          self.assertAlmostEqual(a, b, places=4, msg=f"{p} at {theta}")
    pose = _pose(_by_name(_model(), "link", "door_link"))
    for a, b in zip(pose[:3], door.HINGE_IN_PRINTER, strict=True):
      self.assertAlmostEqual(a, b, places=9)

  def _pane(self):
    link = _by_name(_model(), "link", "door_link")
    return _box(_by_name(link, "collision", "door_pane_col"))

  def test_pane_closes_the_front_at_the_upper_limit(self):
    # From the SDF alone: at q = upper the pane lies across the opening
    # between the front bezels, against their front faces, facing out (+y).
    model = _model()
    upper = float(
      _by_name(model, "joint", "door_hinge").find("axis/limit/upper").text
    )
    f = _door_to_printer(upper)
    (c, h) = self._pane()
    left = _box(_by_name(model, "collision", "col_front_left_bezel"))
    right = _box(_by_name(model, "collision", "col_front_right_bezel"))
    xs = [f((c[0] + s * h[0], c[1], c[2]))[0] for s in (-1, 1)]
    self.assertLessEqual(min(xs), left[0][0] + left[1][0])
    self.assertGreaterEqual(max(xs), right[0][0] - right[1][0])
    inner = f((c[0], c[1] - h[1], c[2]))
    outer = f((c[0], c[1] + h[1], c[2]))
    bezel_front = left[0][1] + left[1][1]
    self.assertLess(abs(inner[1] - bezel_front), 0.001)
    self.assertGreater(outer[1], inner[1])

  def test_free_edge_swings_out_front_then_right(self):
    # The hinge axis sign: halfway the free edge is in front of the printer
    # (+y); at the lower limit (fully open) it points along +x.
    joint = _by_name(_model(), "joint", "door_hinge")
    lower = float(joint.find("axis/limit/lower").text)
    upper = float(joint.find("axis/limit/upper").text)
    c, h = self._pane()
    edge = (c[0] - h[0], 0.0, 0.0)
    for q, want in (((lower + upper) / 2, (0.0, 1.0)), (lower, (1.0, 0.0))):
      f = _door_to_printer(q)
      hinge, tip = f((0.0, 0.0, 0.0)), f(edge)
      d = (tip[0] - hinge[0], tip[1] - hinge[1])
      n = math.hypot(*d)
      self.assertAlmostEqual(d[0] / n, want[0], places=3, msg=f"q {q}")
      self.assertAlmostEqual(d[1] / n, want[1], places=3, msg=f"q {q}")

  def test_pane_edges_and_faces(self):
    c, h = self._pane()
    # The hinge end is at the axis, the free edge on the door's -x side.
    self.assertLess(abs(c[0] + h[0]), 0.01)
    self.assertAlmostEqual(c[0] - h[0], door.PANE_EDGE_X, places=9)
    self.assertAlmostEqual(c[1] + h[1], door.OUTER_FACE_Y, places=9)

  def test_hinge_axis_frame(self):
    model = _model()
    frame = _by_name(model, "frame", "door_hinge_axis")
    self.assertEqual(frame.get("attached_to"), "base_link")
    v = _pose(frame)
    pose = _pose(_by_name(model, "link", "door_link"))
    for a, b in zip(v, pose[:3] + [0.0, 0.0, 0.0], strict=True):
      self.assertAlmostEqual(a, b, places=9)


class SdfHandleTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    model = _model()
    self.door_link = _by_name(model, "link", "door_link")
    self.crank = _by_name(model, "link", "crank_handle")
    self.crank_pose = _pose(self.crank)
    pane = _box(_by_name(self.door_link, "collision", "door_pane_col"))
    self.edge_x = pane[0][0] - pane[1][0]
    self.face_y = pane[0][1] + pane[1][1]

  def _geom(self, kind, name):
    return _by_name(self.door_link, kind, name)

  def test_crank_pivot_joint(self):
    self.assertEqual(self.crank.find("pose").get("relative_to"), "door_link")
    joint = _by_name(_model(), "joint", "crank_pivot")
    self.assertEqual(joint.get("type"), "revolute")
    self.assertEqual(joint.find("parent").text, "door_link")
    self.assertEqual(joint.find("child").text, "crank_handle")
    self.assertEqual(_floats(joint, "axis/xyz"), [0.0, 0.0, 1.0])
    for a, b in zip(
      self.crank_pose, door.CRANK_PIVOT_POS + (0, 0, 0), strict=True
    ):
      self.assertAlmostEqual(a, b, places=9)

  def test_bar_stands_beyond_the_free_edge(self):
    standoff = self.edge_x - self.crank_pose[0]
    self.assertGreaterEqual(standoff, 0.10 - 1e-9)
    self.assertAlmostEqual(standoff, door.HANDLE_STANDOFF_M, places=9)
    self.assertAlmostEqual(self.crank_pose[1], door.HANDLE_PLANE_Y, places=9)
    self.assertGreater(self.crank_pose[1], self.face_y)
    self.assertAlmostEqual(self.crank_pose[2], door.HANDLE_GRIP_Z, places=9)

  def test_bar_visual_and_collision_agree(self):
    self.assertLen(self.crank.findall("collision"), 1)
    bar_c = _by_name(self.crank, "collision", "bar_c")
    bar_v = _by_name(self.crank, "visual", "bar_v")
    size = _floats(bar_c, "geometry/box/size")
    self.assertEqual(_floats(bar_v, "geometry/box/size"), size)
    self.assertEqual(_pose(bar_v), _pose(bar_c))
    self.assertAlmostEqual(size[0], door.HANDLE_BAR_LONG_M)
    self.assertAlmostEqual(size[1], door.HANDLE_BAR_THIN_M)
    self.assertAlmostEqual(size[2], door.HANDLE_BAR_LENGTH_M)
    self.assertGreater(size[0], size[1])
    self.assertAlmostEqual(_pose(bar_c)[5], door.HANDLE_BAR_YAW_RAD)

  def test_corners_cap_the_bar(self):
    half_bar = (
      _floats(_by_name(self.crank, "collision", "bar_c"), "geometry/box/size")[
        2
      ]
      / 2
    )
    zs = []
    for side in ("top", "bottom"):
      sphere = self._geom("collision", f"handle_corner_{side}_c")
      p = _pose(sphere)
      r = float(sphere.find("geometry/sphere/radius").text)
      self.assertAlmostEqual(r, door.CORNER_RADIUS_M)
      self.assertAlmostEqual(p[0], self.crank_pose[0], places=9)
      self.assertAlmostEqual(p[1], self.crank_pose[1], places=9)
      dz = abs(p[2] - self.crank_pose[2])
      self.assertAlmostEqual(dz, door.HANDLE_ARM_DZ_M, places=9)
      # the bar ends just short of the sphere: it turns without touching
      gap = dz - r - half_bar
      self.assertAlmostEqual(gap, door.HANDLE_GAP_M, places=9)
      self.assertGreater(gap, 0.0)
      zs.append(p[2])
    self.assertGreater(zs[0], self.crank_pose[2])
    self.assertLess(zs[1], self.crank_pose[2])

  def test_arms_run_from_the_mounts_to_the_corners(self):
    for side in ("top", "bottom"):
      arm = self._geom("collision", f"handle_arm_{side}_c")
      p = _pose(arm)
      # a cylinder turned onto the door's x axis
      self.assertAlmostEqual(p[4], math.pi / 2, places=5)
      self.assertAlmostEqual(p[3], 0.0)
      self.assertAlmostEqual(p[5], 0.0)
      half = float(arm.find("geometry/cylinder/length").text) / 2
      corner = _pose(self._geom("collision", f"handle_corner_{side}_c"))
      self.assertAlmostEqual(p[0] - half, corner[0], places=9)
      self.assertAlmostEqual(p[1], corner[1], places=9)
      self.assertAlmostEqual(p[2], corner[2], places=9)
      mc, mh = _box(self._geom("collision", f"handle_mount_{side}_c"))
      # the arm ends inside its mount; the mount spans the free edge and
      # bridges from the pane's outer face to the arm
      self.assertTrue(mc[0] - mh[0] <= p[0] + half <= mc[0] + mh[0])
      self.assertTrue(mc[0] - mh[0] <= self.edge_x <= mc[0] + mh[0])
      self.assertLessEqual(mc[1] - mh[1], self.face_y)
      self.assertGreaterEqual(mc[1] + mh[1], p[1])
      self.assertAlmostEqual(mc[2], p[2], places=9)

  def test_handle_visuals_match_collisions(self):
    names = [
      v.get("name")[: -len("_v")]
      for v in self.door_link.findall("visual")
      if v.get("name").startswith("handle_")
    ]
    self.assertLen(names, 6)
    colours = set()
    for n in names:
      vis = self._geom("visual", f"{n}_v")
      col = self._geom("collision", f"{n}_c")
      self.assertEqual(_pose(vis), _pose(col), n)
      self.assertEqual(
        ET.tostring(vis.find("geometry")).strip(),
        ET.tostring(col.find("geometry")).strip(),
        n,
      )
      colours.add(vis.find("material/ambient").text)
    # the arms, corners and mounts share one colour; the turning bar differs
    self.assertLen(colours, 1)
    bar = _by_name(self.crank, "visual", "bar_v").find("material/ambient").text
    self.assertNotIn(bar, colours)

  def test_handle_stays_below_the_door_mesh_top(self):
    vis = _pose(self._geom("visual", "door_visual"))
    top = (
      max(
        float(line.split()[3])
        for line in _DOOR_OBJ.read_text().splitlines()
        if line.startswith("v ")
      )
      + vis[2]
    )
    corner = self._geom("collision", "handle_corner_top_c")
    r = float(corner.find("geometry/sphere/radius").text)
    self.assertLess(_pose(corner)[2] + r, top)

  def test_open_gripper_body_fits_between_the_corners(self):
    lo, hi = _glb_bounds(_GRIPPER_GLB)
    half_height = max(abs(lo[2]), abs(hi[2]))
    self.assertLessEqual(half_height, door.GRIPPER_HALF_HEIGHT_M + 1e-4)
    for side in ("top", "bottom"):
      corner = self._geom("collision", f"handle_corner_{side}_c")
      arm = self._geom("collision", f"handle_arm_{side}_c")
      # the arm and the corner sit at one height: the thicker one is what
      # the gripper body meets
      r = max(
        float(corner.find("geometry/sphere/radius").text),
        float(arm.find("geometry/cylinder/radius").text),
      )
      room = abs(_pose(corner)[2] - self.crank_pose[2]) - r
      self.assertGreaterEqual(room, half_height + 0.009)

  def test_door_mesh_is_where_the_pane_collision_is(self):
    # The visual is the door mesh, shifted by door_visual's pose; the pane
    # collision must lie over it, or the door would look elsewhere than it
    # collides.
    lo, hi = _obj_bounds(_DOOR_OBJ)
    off = _pose(self._geom("visual", "door_visual"))
    lo = [lo[i] + off[i] for i in range(3)]
    hi = [hi[i] + off[i] for i in range(3)]
    c, h = _box(self._geom("collision", "door_pane_col"))
    for i in (0, 2):  # the pane's extent along x and z matches the mesh's
      self.assertAlmostEqual(lo[i], c[i] - h[i], delta=0.005)
      self.assertAlmostEqual(hi[i], c[i] + h[i], delta=0.005)
    # in y the mesh is thicker (its lip); the pane lies within its thickness
    self.assertLessEqual(lo[1], c[1] - h[1])
    self.assertGreaterEqual(hi[1], c[1] + h[1])

  def test_door_inertial_is_on_the_pane(self):
    inertial = self.door_link.find("inertial")
    self.assertGreater(float(inertial.find("mass").text), 0.0)
    c, h = _box(self._geom("collision", "door_pane_col"))
    p = _pose(inertial)
    for i in range(3):
      self.assertLessEqual(abs(p[i] - c[i]), h[i] + 0.02, f"axis {i}")

  def test_joint_limits_and_effort(self):
    model = _model()
    hinge = _by_name(model, "joint", "door_hinge")
    self.assertGreater(float(hinge.find("axis/limit/effort").text), 0.0)
    pivot = _by_name(model, "joint", "crank_pivot")
    self.assertGreater(float(pivot.find("axis/limit/effort").text), 0.0)
    # the bar turns freely through more than a full turn either way
    self.assertLessEqual(
      float(pivot.find("axis/limit/lower").text), -2 * math.pi
    )
    self.assertGreaterEqual(
      float(pivot.find("axis/limit/upper").text), 2 * math.pi
    )

  def test_handle_grip_frame_is_the_bar_centre(self):
    frame = _by_name(_model(), "frame", "handle_grip")
    self.assertEqual(frame.get("attached_to"), "door_link")
    self.assertEqual(frame.find("pose").get("relative_to"), "door_link")
    v = _pose(frame)
    for a, b in zip(v, self.crank_pose, strict=True):
      self.assertAlmostEqual(a, b, places=9)
    for a, b in zip(v[:3], door.KNOB_POS, strict=True):
      self.assertAlmostEqual(a, b, places=9)


class SdfMarkerTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    model = _model()
    self.door_link = _by_name(model, "link", "door_link")
    self.frame = _pose(_by_name(model, "frame", "aruco_1"))
    self.tile = _pose(_by_name(self.door_link, "visual", "aruco_1_tile"))

  def test_marker_frame_matches_door_py(self):
    frame = _by_name(_model(), "frame", "aruco_1")
    self.assertEqual(frame.get("attached_to"), "door_link")
    pos, rot = door.MARKERS[1]
    for a, b in zip(self.frame[:3], pos, strict=True):
      self.assertAlmostEqual(a, b, places=9)
    for a, b in zip(self.frame[3:], door.mat_to_rpy(rot), strict=True):
      self.assertAlmostEqual(a, b, places=5)

  def test_tile_sits_half_a_millimetre_out_from_the_frame(self):
    self.assertAlmostEqual(self.tile[0], self.frame[0], places=9)
    self.assertAlmostEqual(self.tile[1] - self.frame[1], 0.0005, places=9)
    self.assertAlmostEqual(self.tile[2], self.frame[2], places=9)
    for a, b in zip(self.tile[3:], self.frame[3:], strict=True):
      self.assertAlmostEqual(a, b, places=5)
    # the frame is on the pane's outer face
    pane_c, pane_h = _box(
      _by_name(self.door_link, "collision", "door_pane_col")
    )
    self.assertAlmostEqual(self.frame[1], pane_c[1] + pane_h[1], places=9)

  def test_tile_is_on_the_pane_top_left_from_the_robot(self):
    lo, hi = _glb_bounds(_TILE_GLB)
    half = (hi[0] - lo[0]) / 2
    self.assertAlmostEqual(2 * half, 0.107, places=3)  # with its quiet zone
    self.assertAlmostEqual(hi[1] - lo[1], hi[0] - lo[0], places=6)
    c, h = _box(_by_name(self.door_link, "collision", "door_pane_col"))
    x, z = self.tile[0], self.tile[2]
    self.assertGreater(x - half, c[0] - h[0])
    self.assertLess(x + half, c[0] + h[0])
    self.assertGreater(z - half, c[2] - h[2])
    self.assertLess(z + half, c[2] + h[2])  # clear of the top edge
    # seen from the front (looking -y), the hinge side (+x) is on the left
    self.assertGreater(x, c[0])
    self.assertGreater(z, c[2])


class DoorTestLayoutTest(absltest.TestCase):
  """Claims that hold for the door-test layout (robot base at root's origin)."""

  def _robot_in_printer(self):
    px, py, yaw = _door_test_printer_pose()
    c, s = math.cos(yaw), math.sin(yaw)
    # root origin in the printer frame: R^T (0 - t)
    return (c * -px + s * -py, -s * -px + c * -py)

  def _printer_to_world(self, p):
    px, py, yaw = _door_test_printer_pose()
    c, s = math.cos(yaw), math.sin(yaw)
    return (px + c * p[0] - s * p[1], py + s * p[0] + c * p[1])

  def test_approach_azimuth_is_the_radial_one(self):
    g = self._printer_to_world(door.knob_in_printer(0.0))
    az = math.degrees(math.atan2(g[1], g[0]))
    self.assertAlmostEqual(az, door.KNOB_APPROACH_AZ_DEG, delta=0.05)

  def test_bar_long_side_lies_along_the_approach(self):
    # door frame = printer frame at theta 0; the bar's box x is its long side
    _, _, yaw = _door_test_printer_pose()
    az = math.radians(door.KNOB_APPROACH_AZ_DEG) - yaw
    diff = (door.HANDLE_BAR_YAW_RAD - az) % math.pi
    self.assertLess(min(diff, math.pi - diff), math.radians(1.0))

  def test_pane_is_never_between_the_robot_base_and_the_bar(self):
    model = _model()
    pane_c, pane_h = _box(
      _by_name(
        _by_name(model, "link", "door_link"), "collision", "door_pane_col"
      )
    )
    bar = _pose(_by_name(model, "link", "crank_handle"))[:3]
    robot = self._robot_in_printer()
    hinge = _pose(_by_name(model, "link", "door_link"))[:3]
    for theta10 in range(0, 1801, 5):
      t = math.radians(theta10 / 10)
      # robot base in the door frame (door turned by -theta)
      rx, ry = robot[0] - hinge[0], robot[1] - hinge[1]
      r = (
        math.cos(t) * rx - math.sin(t) * ry,
        math.sin(t) * rx + math.cos(t) * ry,
      )
      # does the segment robot -> bar cross the pane's slab within its x span?
      for face in (pane_c[1] - pane_h[1], pane_c[1] + pane_h[1]):
        if (r[1] - face) * (bar[1] - face) > 0:
          continue
        u = (face - r[1]) / (bar[1] - r[1])
        x = r[0] + u * (bar[0] - r[0])
        self.assertFalse(
          pane_c[0] - pane_h[0] <= x <= pane_c[0] + pane_h[0],
          f"theta {theta10 / 10}",
        )


class SdfInertiaTest(absltest.TestCase):
  def test_base_link_is_a_uniform_box_over_its_collisions(self):
    link = _by_name(_model(), "link", "base_link")
    inertial = link.find("inertial")
    mass = float(inertial.find("mass").text)
    self.assertEqual(mass, 25.0)
    lo, hi = [1e9] * 3, [-1e9] * 3
    for col in link.findall("collision"):
      c, h = _box(col)
      for i in range(3):
        lo[i] = min(lo[i], c[i] - h[i])
        hi[i] = max(hi[i], c[i] + h[i])
    size = [hi[i] - lo[i] for i in range(3)]
    pose = _pose(inertial)
    for i in range(3):
      self.assertAlmostEqual(pose[i], (lo[i] + hi[i]) / 2, places=6)
    self.assertEqual(pose[3:], [0.0, 0.0, 0.0])
    ix, iy, iz = (
      float(inertial.find(f"inertia/{k}").text) for k in ("ixx", "iyy", "izz")
    )
    want = (
      mass / 12 * (size[1] ** 2 + size[2] ** 2),
      mass / 12 * (size[0] ** 2 + size[2] ** 2),
      mass / 12 * (size[0] ** 2 + size[1] ** 2),
    )
    for got, w in zip((ix, iy, iz), want, strict=True):
      self.assertAlmostEqual(got / w, 1.0, delta=1e-3)
    for k in ("ixy", "ixz", "iyz"):
      self.assertEqual(float(inertial.find(f"inertia/{k}").text), 0.0)
    # a valid tensor: positive, triangle inequalities
    self.assertGreater(min(ix, iy, iz), 0.0)
    self.assertLessEqual(ix, iy + iz)
    self.assertLessEqual(iy, ix + iz)
    self.assertLessEqual(iz, ix + iy)


if __name__ == "__main__":
  absltest.main()
