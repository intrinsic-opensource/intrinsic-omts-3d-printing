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

import colorsys
import json
import math
import pathlib
import re
import struct
import xml.etree.ElementTree as ET

from absl.testing import absltest

from src.core import door

_MODELS = pathlib.Path("models/printer")
_SDF = _MODELS / "3d_printer.sdf"
_DOOR_OBJ = _MODELS / "door.obj"
_TILE_GLB = pathlib.Path("models/printer/doorHandle/aruco_1.glb")
_GRIPPER_GLB = pathlib.Path(
  "models/rebot_b601_rs_gripper/gripper_end_collision.glb"
)
_DOOR_TEST = pathlib.Path("configs/rebot/printer_door_test.updates.pbtxt")
_DOOR_CLOSED = pathlib.Path("configs/rebot/printer_door_closed.updates.pbtxt")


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
    self.assertAlmostEqual(door.theta_to_q(90), 0.0, places=4)
    self.assertAlmostEqual(door.q_to_theta(math.pi / 4), 45.0, places=3)
    with self.assertRaises(ValueError):
      door.theta_to_q(95)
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

  def test_there_is_one_marker_that_fits_the_plate_and_looks_out(self):
    self.assertEqual(list(door.MARKERS), [1])
    # design G: a 74 mm marker, its label (with the white quiet zone) fits
    # the 100 mm plate; an 80 mm marker's would not
    self.assertEqual(door.MARKER_SIZE_M, 0.074)
    label = door.MARKER_SIZE_M * (1 + 2 * door.MARKER_QUIET)
    for lo, hi in (door.MARKER_PLATE_X, door.MARKER_PLATE_Z):
      self.assertLessEqual(label, hi - lo)
      self.assertGreater(0.080 * (1 + 2 * door.MARKER_QUIET), hi - lo)
    # Marker z axis points into the marker: -y_printer for the outer face.
    _, rot1 = door.marker_in_printer(1, 0.0)
    self.assertAlmostEqual(rot1[1][2], -1.0)

  def test_rpy_roundtrip(self):
    _, rot = door.MARKERS[1]
    m = _rot(*door.mat_to_rpy(rot))
    for i in range(3):
      for j in range(3):
        self.assertAlmostEqual(m[i][j], rot[i][j], places=9)

  def test_opening_pulls_the_bar_away_from_the_printer(self):
    # Pull only (door.py): opening the door (theta up, the arc the tree
    # generates) moves the bar out of the printer's front, +y, from the
    # first degree on (its y peaks near 86 deg, where the motion turns
    # sideways); the arm never has to push it towards the printer.
    prev = door.knob_in_printer(0.0)[1]
    for theta in (0.5, 1.0, 5.0, 30.0, 60.0, 85.0):
      y = door.knob_in_printer(theta)[1]
      self.assertGreater(y, prev, f"theta {theta}")
      prev = y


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
    self.assertAlmostEqual(door.q_to_theta(lower), 90.0, places=3)
    self.assertAlmostEqual(door.q_to_theta(upper), 0.0, places=3)

  def test_door_py_matches_the_sdf_kinematics(self):
    # Pins door_link's pose, the axis and its sign against point_in_printer.
    pts = [(-0.354, 0.005, 0.0), (0.0, 0.0, 0.0), door.KNOB_POS]
    for theta in (0.0, 30.0, 60.0, 90.0):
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
    # The hinge axis sign: closed, the free edge points along -x; halfway
    # (45 deg) it is in front of the printer (+y) and still at -x; at the
    # lower limit (open 90 deg) it points straight out of the front (+y).
    joint = _by_name(_model(), "joint", "door_hinge")
    lower = float(joint.find("axis/limit/lower").text)
    upper = float(joint.find("axis/limit/upper").text)
    c, h = self._pane()
    edge = (c[0] - h[0], 0.0, 0.0)
    half = math.sqrt(0.5)
    for q, want in (((lower + upper) / 2, (-half, half)), (lower, (0.0, 1.0))):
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
    # a straight bar: neither is turned in the link (the joint turns it)
    self.assertEqual(_pose(bar_v), [0.0] * 6)
    self.assertEqual(_pose(bar_c), [0.0] * 6)
    self.assertAlmostEqual(size[0], door.HANDLE_BAR_LONG_M)
    self.assertAlmostEqual(size[1], door.HANDLE_BAR_THIN_M)
    self.assertAlmostEqual(size[2], door.HANDLE_BAR_LENGTH_M)
    self.assertGreater(size[0], size[1])
    # the visual is E's straight bar mesh in the bar's own frame: the box
    lo, hi = _obj_bounds(_MODELS / bar_v.find("geometry/mesh/uri").text)
    for i in range(3):
      self.assertAlmostEqual(lo[i], -size[i] / 2, places=6)
      self.assertAlmostEqual(hi[i], size[i] / 2, places=6)

  def test_handle_is_design_e_moved_onto_the_sim_pane(self):
    # the G CAD: bar
    # centre (-454, 30, 166.445) mm, 140.89 long, drawn on the real pane
    # face y 5 mm; here 2.5 mm further out, onto the simulated pane's face.
    self.assertAlmostEqual(
      door.E_SIM_OFFSET_Y,
      door.OUTER_FACE_Y - door.E_DESIGN_PANE_FACE_Y,
      places=12,
    )
    self.assertAlmostEqual(
      door.E_SIM_OFFSET_Y, self.face_y - door.E_DESIGN_PANE_FACE_Y
    )
    # and, with everything on the door, moved to the measured hinge
    want = (
      -0.454 + door.DOOR_SHIFT[0],
      0.030 + door.E_SIM_OFFSET_Y + door.DOOR_SHIFT[1],
      0.166445,
    )
    # design G: the bar's grasp point from the marker's centre, the CAD
    # offset (G CAD)
    for a, b in zip(
      door.MARKER_TO_GRASP, (-0.17705, -0.0082, -0.03424), strict=True
    ):
      self.assertAlmostEqual(a, b, delta=1e-5)
    for a, b in zip(self.crank_pose[:3], want, strict=True):
      self.assertAlmostEqual(a, b, places=9)
    self.assertAlmostEqual(door.HANDLE_BAR_LENGTH_M, 0.14089)
    self.assertAlmostEqual(door.HANDLE_GAP_M, 0.0018)
    self.assertAlmostEqual(door.HANDLE_ARM_DZ_M, 0.078245, places=9)

  def _arm(self, side):
    return _box(self._geom("collision", f"handle_arm_{side}_c"))

  def _block(self):
    return _box(self._geom("collision", "handle_block_c"))

  def _lip(self):
    return _box(self._geom("collision", "handle_lip_c"))

  def test_arms_cap_the_bar(self):
    half_bar = door.HANDLE_BAR_LENGTH_M / 2
    zs = []
    for side in ("top", "bottom"):
      c, h = self._arm(side)
      self.assertAlmostEqual(2 * h[2], door.HANDLE_ARM_T_M, places=9)
      dz = abs(c[2] - self.crank_pose[2])
      self.assertAlmostEqual(dz, door.HANDLE_ARM_DZ_M, places=9)
      # the bar ends a thrust washer and some play short of the arm: it
      # turns without touching
      gap = dz - h[2] - half_bar
      self.assertAlmostEqual(gap, door.HANDLE_GAP_M, places=9)
      self.assertGreater(gap, 0.0)
      # straight arms, no corners: they run past the bar axis to their end
      self.assertAlmostEqual(c[0] - h[0], door.HANDLE_ARM_X_END, places=9)
      self.assertLess(c[0] - h[0], self.crank_pose[0])
      # the axle is centred in the arms' 12 mm depth
      self.assertAlmostEqual(c[1] - h[1], door.HANDLE_ARM_Y[0], places=9)
      self.assertAlmostEqual(c[1] + h[1], door.HANDLE_ARM_Y[1], places=9)
      self.assertAlmostEqual(c[1], self.crank_pose[1], places=9)
      zs.append(c[2])
    self.assertGreater(zs[0], self.crank_pose[2])
    self.assertLess(zs[1], self.crank_pose[2])

  def test_rail_collision_follows_its_profile(self):
    bc, bh = self._block()
    # the block's flat underside stands 1.5 mm off the pane's outer face
    # (the felt pad bridges it); inboard of the 45 deg front face
    floor = self.face_y + door.HANDLE_BLOCK_PANE_GAP_M
    self.assertAlmostEqual(bc[1] - bh[1], floor, places=9)
    self.assertAlmostEqual(bc[1] + bh[1], door.HANDLE_ARM_Y[1], places=9)
    (x0, y0), (x1, y1) = door.HANDLE_RAIL_SLOPE
    self.assertAlmostEqual(bc[0] - bh[0], x1, places=9)
    self.assertAlmostEqual(bc[0] + bh[0], door.HANDLE_BLOCK_X[1], places=9)
    self.assertAlmostEqual(bc[2] - bh[2], door.HANDLE_BLOCK_Z[0], places=9)
    self.assertAlmostEqual(bc[2] + bh[2], door.HANDLE_BLOCK_Z[1], places=9)
    self.assertAlmostEqual(bc[2], door.HANDLE_GRIP_Z, places=5)
    self.assertAlmostEqual(y1, bc[1] + bh[1], places=9)
    # the slab: its outer face is the 45 deg front face
    slab = self._geom("collision", "handle_slope_c")
    p = _pose(slab)
    length, t, height = _floats(slab, "geometry/box/size")
    self.assertAlmostEqual(t, door.HANDLE_RAIL_SLOPE_T_M)
    self.assertAlmostEqual(height, 2 * bh[2])
    self.assertAlmostEqual(p[2], bc[2])
    self.assertAlmostEqual(p[5], math.radians(45), delta=math.radians(0.1))
    u = (math.cos(p[5]), math.sin(p[5]))
    n = (math.sin(p[5]), -math.cos(p[5]))  # into the rail: +x, -y
    for sign, want in ((-1, (x0, y0)), (1, (x1, y1))):
      corner = [
        p[i] - n[i] * t / 2 + sign * u[i] * length / 2 for i in range(2)
      ]
      for a, b in zip(corner, want, strict=True):
        self.assertAlmostEqual(a, b, delta=5e-5)
    # the filler: under the slab, on the floor, up to the block
    fc, fh = _box(self._geom("collision", "handle_fill_c"))
    self.assertAlmostEqual(fc[1] - fh[1], floor, places=9)
    self.assertAlmostEqual(fc[0] + fh[0], x1, places=9)
    slope_y = y0 + (fc[0] - fh[0] - x0) * (y1 - y0) / (x1 - x0)
    self.assertLessEqual(fc[1] + fh[1], slope_y)  # it stays inside the rail
    self.assertEqual((fc[2], fh[2]), (bc[2], bh[2]))
    # the lip round the U-bend: under the slab's outboard end, outboard of
    # the pane's edge, wrapping it (x -0.3566 on the real door)
    lc, lh = self._lip()
    self.assertAlmostEqual(lc[0] - lh[0], door.HANDLE_LIP_X[0], places=9)
    self.assertAlmostEqual(lc[0] + lh[0], door.HANDLE_LIP_X[1], places=9)
    self.assertAlmostEqual(lc[1] - lh[1], door.HANDLE_LIP_Y[0], places=9)
    self.assertAlmostEqual(lc[1] + lh[1], door.HANDLE_LIP_Y[1], places=9)
    self.assertAlmostEqual(lc[0] - lh[0], door.HANDLE_BLOCK_X[0], places=9)
    self.assertAlmostEqual(lc[1] + lh[1], floor, places=9)
    self.assertLessEqual(lc[0] + lh[0], self.edge_x + 1e-9)
    self.assertLess(abs(lc[0] - lh[0] - self.edge_x), 0.006)
    self.assertEqual((lc[2], lh[2]), (bc[2], bh[2]))

  def test_arms_run_from_the_bar_into_the_rail(self):
    bc, bh = self._block()
    for side in ("top", "bottom"):
      c, h = self._arm(side)
      # each arm ends inside the rail (in its 45 deg front)
      x_in = c[0] + h[0]
      self.assertTrue(
        door.HANDLE_BLOCK_X[0] < x_in < door.HANDLE_BLOCK_X[1], side
      )
      # the arms' outer faces are the rail's top and bottom, their front
      # face its front
      self.assertAlmostEqual(abs(c[2] - bc[2]) + h[2], bh[2], places=5)
      self.assertAlmostEqual(c[1] + h[1], bc[1] + bh[1], places=9)

  def test_handle_visuals_are_e_meshes_in_blue_green(self):
    names = sorted(
      v.get("name")
      for v in self.door_link.findall("visual")
      if v.get("name").startswith("handle_")
    )
    self.assertEqual(
      names, ["handle_arms_v", "handle_block_v", "handle_hardware_v"]
    )
    visuals = [self._geom("visual", n) for n in names]
    visuals.append(_by_name(self.crank, "visual", "bar_v"))
    colours = set()
    for vis in visuals:
      self.assertTrue(
        vis.find("geometry/mesh/uri").text.startswith("doorHandle/e_handle_")
      )
      ambient = vis.find("material/ambient").text
      self.assertEqual(ambient, vis.find("material/diffuse").text)
      r, g, b, a = (float(v) for v in ambient.split())
      self.assertEqual(a, 1.0)
      hue, _, sat = colorsys.rgb_to_hls(r, g, b)
      # blue-green (teal, cyan, aquamarine): hue 160..200 deg, saturated
      self.assertTrue(160 <= hue * 360 <= 200, vis.get("name"))
      self.assertGreater(sat, 0.3, vis.get("name"))
      colours.add(ambient)
    # block, arms, hardware and the turning bar each have their own shade
    self.assertLen(colours, 4)

  def _mesh_bounds(self, name):
    vis = self._geom("visual", name)
    # meshes in the door frame of the mesh's hinge, moved to the measured one
    shift = [door.DOOR_SHIFT[0], door.DOOR_SHIFT[1], 0.0]
    self.assertEqual(_pose(vis), shift + [0.0] * 3)
    lo, hi = _obj_bounds(_MODELS / vis.find("geometry/mesh/uri").text)
    return (
      [v + d for v, d in zip(lo, shift, strict=True)],
      [v + d for v, d in zip(hi, shift, strict=True)],
    )

  def test_handle_meshes_lie_on_their_collision_boxes(self):
    # The visuals are G's CAD; the collisions its boxes,
    # rounded to 0.1 mm. The rail's mesh spans its overall extent and the
    # marker plate, which runs from the rail towards the hinge.
    lo, hi = self._mesh_bounds("handle_block_v")
    want_lo = (door.HANDLE_BLOCK_X[0], door.HANDLE_LIP_Y[0], 0.0)
    want_hi = (door.MARKER_PLATE_X[1], door.HANDLE_ARM_Y[1], 0.0)
    for i in range(2):
      self.assertAlmostEqual(lo[i], want_lo[i], delta=1e-4)
      self.assertAlmostEqual(hi[i], want_hi[i], delta=1e-4)
    self.assertAlmostEqual(lo[2], door.HANDLE_BLOCK_Z[0], delta=1e-4)
    self.assertAlmostEqual(hi[2], door.HANDLE_BLOCK_Z[1], delta=1e-4)
    # the arms' mesh runs from their rounded end to the block's mesh
    lo, hi = self._mesh_bounds("handle_arms_v")
    top, bottom = self._arm("top"), self._arm("bottom")
    self.assertAlmostEqual(lo[0], door.HANDLE_ARM_X_END, delta=1e-4)
    self.assertAlmostEqual(hi[0], door.HANDLE_BLOCK_X[0], delta=1e-4)
    self.assertAlmostEqual(lo[1], door.HANDLE_ARM_Y[0], delta=1e-4)
    self.assertAlmostEqual(hi[1], door.HANDLE_ARM_Y[1], delta=1e-4)
    self.assertAlmostEqual(lo[2], bottom[0][2] - bottom[1][2], delta=1e-4)
    self.assertAlmostEqual(hi[2], top[0][2] + top[1][2], delta=1e-4)
    # the "hardware" is only the felt pad: on the pane, under the rail's
    # inboard end, bridging the rail's gap to the pane
    lo, hi = self._mesh_bounds("handle_hardware_v")
    self.assertAlmostEqual(lo[1], self.face_y, places=6)
    self.assertAlmostEqual(
      hi[1], self.face_y + door.HANDLE_BLOCK_PANE_GAP_M, places=6
    )
    self.assertTrue(
      door.HANDLE_BLOCK_X[0] < lo[0] < hi[0] <= door.HANDLE_BLOCK_X[1] + 1e-6
    )
    self.assertTrue(
      door.HANDLE_BLOCK_Z[0] < lo[2] < hi[2] < door.HANDLE_BLOCK_Z[1]
    )

  def test_handle_ends_in_a_cap_on_the_door_top(self):
    # The rail ends in a cap resting on the stock strip's top end, the door
    # mesh's top (z 0.24819): it is HANDLE_CAP_M (2.5 mm) above it, and
    # nothing of the gizmo (arms, plate) is higher.
    vis = _pose(self._geom("visual", "door_visual"))
    top = _obj_bounds(_DOOR_OBJ)[1][2] + vis[2]
    c, h = self._block()
    self.assertAlmostEqual(c[2] + h[2] - top, door.HANDLE_CAP_M, delta=1e-4)
    cap_top = top + door.HANDLE_CAP_M + 1e-4
    for side in ("top", "bottom"):
      c, h = self._arm(side)
      self.assertLessEqual(c[2] + h[2], cap_top)
    pc, ph = _box(self._geom("collision", "handle_plate_c"))
    self.assertLessEqual(pc[2] + ph[2], cap_top)
    for name in ("handle_block_v", "handle_arms_v", "handle_hardware_v"):
      self.assertLessEqual(self._mesh_bounds(name)[1][2], cap_top, name)

  def test_open_gripper_body_fits_between_the_arms(self):
    lo, hi = _glb_bounds(_GRIPPER_GLB)
    half_height = max(abs(lo[2]), abs(hi[2]))
    self.assertLessEqual(half_height, door.GRIPPER_HALF_HEIGHT_M + 1e-4)
    for side in ("top", "bottom"):
      c, h = self._arm(side)
      room = abs(c[2] - self.crank_pose[2]) - h[2]
      # G's arms' inner faces are 72 mm from the bar centre: about
      # 31 mm to spare above and below the open gripper body (E allows a
      # grasp +-28 mm along the bar)
      self.assertGreaterEqual(room, half_height + 0.028)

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
  """The marker on the handle's plate (design G), not on the glass."""

  def setUp(self):
    super().setUp()
    model = _model()
    self.door_link = _by_name(model, "link", "door_link")
    self.frame = _pose(_by_name(model, "frame", "aruco_1"))
    self.tile = _pose(_by_name(self.door_link, "visual", "aruco_1_tile"))
    self.plate = _box(_by_name(self.door_link, "collision", "handle_plate_c"))

  def test_marker_frame_matches_door_py(self):
    frame = _by_name(_model(), "frame", "aruco_1")
    self.assertEqual(frame.get("attached_to"), "door_link")
    pos, rot = door.MARKERS[1]
    for a, b in zip(self.frame[:3], pos, strict=True):
      self.assertAlmostEqual(a, b, places=9)
    for a, b in zip(self.frame[3:], door.mat_to_rpy(rot), strict=True):
      self.assertAlmostEqual(a, b, places=5)

  def test_one_tile_at_the_frame(self):
    tiles = [
      v
      for v in _model().iter("visual")
      if (v.findtext("geometry/mesh/uri") or "").startswith("doorHandle/aruco_")
    ]
    self.assertLen(tiles, 1)  # no second marker (on the pane) any more
    for a, b in zip(self.tile, self.frame, strict=True):
      self.assertAlmostEqual(a, b, places=6)

  def test_plate_box_is_door_py_plate(self):
    c, h = self.plate
    for i, (lo, hi) in enumerate(
      (door.MARKER_PLATE_X, door.MARKER_PLATE_Y, door.MARKER_PLATE_Z)
    ):
      self.assertAlmostEqual(c[i] - h[i], lo, places=9)
      self.assertAlmostEqual(c[i] + h[i], hi, places=9)
    self.assertAlmostEqual(2 * h[1], 0.001)
    # its front face is the gizmo's front face; its top is the cap's top
    self.assertAlmostEqual(c[1] + h[1], door.HANDLE_ARM_Y[1], places=9)
    self.assertAlmostEqual(c[2] + h[2], door.HANDLE_BLOCK_Z[1], places=9)
    # it starts at the rail's front corner and runs over the pane
    self.assertAlmostEqual(c[0] - h[0], door.HANDLE_RAIL_SLOPE[1][0])
    pane_c, pane_h = _box(
      _by_name(self.door_link, "collision", "door_pane_col")
    )
    self.assertTrue(pane_c[0] - pane_h[0] < c[0] - h[0] < c[0] + h[0] < 0.0)

  def test_marker_is_on_the_plate_not_on_the_glass(self):
    c, h = self.plate
    # centred on the plate, 0.2 mm out (label and tape), facing out (+y)
    self.assertAlmostEqual(self.frame[0], c[0], places=9)
    self.assertAlmostEqual(self.frame[2], c[2], places=9)
    self.assertAlmostEqual(
      self.frame[1] - (c[1] + h[1]), door.MARKER_LABEL_T_M, places=9
    )
    _, rot = door.MARKERS[1]
    self.assertEqual(rot[1][2], -1.0)  # marker z (into it) is -y
    pane_c, pane_h = _box(
      _by_name(self.door_link, "collision", "door_pane_col")
    )
    self.assertGreater(self.frame[1] - (pane_c[1] + pane_h[1]), 0.03)

  def test_label_fits_the_plate(self):
    lo, hi = _glb_bounds(_TILE_GLB)
    side = hi[0] - lo[0]
    self.assertAlmostEqual(
      side, door.MARKER_SIZE_M * (1 + 2 * door.MARKER_QUIET), places=6
    )
    self.assertAlmostEqual(hi[1] - lo[1], side, places=6)
    c, h = self.plate
    for i in (0, 2):
      self.assertLessEqual(side / 2, h[i])
      self.assertLessEqual(abs(self.frame[i] - c[i]) + side / 2, h[i])

  def test_upright_with_the_door_closed(self):
    # image right (marker x) is door -x (towards the arms), image down
    # (marker y) is door -z: the OpenCV corner 0 is at the +x, top corner
    _, rot = door.MARKERS[1]
    self.assertEqual([rot[i][0] for i in range(3)], [-1.0, 0.0, 0.0])
    self.assertEqual([rot[i][1] for i in range(3)], [0.0, 0.0, -1.0])
    half = door.MARKER_SIZE_M / 2
    corner0 = (self.frame[0] + half, self.frame[2] + half)
    self.assertAlmostEqual(corner0[0], -0.246, places=5)
    self.assertAlmostEqual(corner0[1], 0.23769, places=5)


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
    # door frame = printer frame at theta 0; the bar's box x is its long side,
    # turned by crank_pivot, which the closed-door updates start at the rest
    # angle
    text = _DOOR_CLOSED.read_text()
    door_q, crank_q = (
      float(v) for v in re.findall(r"joint_positions: (-?[\d.]+)", text)
    )
    self.assertEqual(door_q, door.Q_UPPER)
    self.assertEqual(crank_q, door.HANDLE_BAR_REST_Q_RAD)
    _, _, yaw = _door_test_printer_pose()
    az = math.radians(door.KNOB_APPROACH_AZ_DEG) - yaw
    diff = (crank_q - az) % math.pi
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

  def _inertia(self, link_name):
    inertial = _by_name(_model(), "link", link_name).find("inertial")
    get = {
      k: float(inertial.find(f"inertia/{k}").text)
      for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
    }
    return inertial, float(inertial.find("mass").text), get

  def test_door_link_has_the_door_plus_the_fixed_handle(self):
    # design G CAD: door 0.758 kg + 0.170 kg handle
    inertial, mass, i = self._inertia("door_link")
    self.assertAlmostEqual(mass, 0.928)
    # a valid tensor: positive definite (Sylvester), triangle inequalities
    m = (
      (i["ixx"], i["ixy"], i["ixz"]),
      (i["ixy"], i["iyy"], i["iyz"]),
      (i["ixz"], i["iyz"], i["izz"]),
    )
    det2 = m[0][0] * m[1][1] - m[0][1] ** 2
    det3 = (
      m[0][0] * (m[1][1] * m[2][2] - m[1][2] ** 2)
      - m[0][1] * (m[0][1] * m[2][2] - m[1][2] * m[0][2])
      + m[0][2] * (m[0][1] * m[1][2] - m[1][1] * m[0][2])
    )
    self.assertGreater(m[0][0], 0.0)
    self.assertGreater(det2, 0.0)
    self.assertGreater(det3, 0.0)
    self.assertLessEqual(i["iyy"], i["ixx"] + i["izz"])
    # the centre of mass moved out (+y) and towards the handle (-x, +z)
    p = _pose(inertial)
    self.assertLess(p[0], -0.174)
    self.assertGreater(p[2], 0.018)

  def test_bar_inertia_is_its_box_turned_with_it(self):
    inertial, mass, i = self._inertia("crank_handle")
    self.assertAlmostEqual(mass, 0.045)  # the printed bar
    crank = _by_name(_model(), "link", "crank_handle")
    bar_c = _by_name(crank, "collision", "bar_c")
    a, b, c = _floats(bar_c, "geometry/box/size")
    self.assertEqual(_pose(inertial), _pose(bar_c))
    want = (
      mass / 12 * (b * b + c * c),
      mass / 12 * (a * a + c * c),
      mass / 12 * (a * a + b * b),
    )
    for got, w in zip((i["ixx"], i["iyy"], i["izz"]), want, strict=True):
      self.assertAlmostEqual(got / w, 1.0, delta=1e-3)
    for k in ("ixy", "ixz", "iyz"):
      self.assertEqual(i[k], 0.0)


if __name__ == "__main__":
  absltest.main()
