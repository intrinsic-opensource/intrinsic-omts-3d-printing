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
"""Blender renders of design D (run after build_D.py).

Run:  cd research/door_gizmo/cad/D_final && blender -b --python render_D.py
Inputs: out/render/*.stl (per-group meshes, door_link mm), ../work/mesh/*.stl
(door and frame from the Core One STEP), out/build_D.json (grip point).
Writes out/img/: D_oblique_outer.png, D_exploded.png, D_gripper_view.png,
D_section_z131.5.png, D_section_z131.5_zoom.png, D_section_z100.png.
Workbench engine, flat object colours, door_link frame, 1 unit = 1 mm.
"""

import json
import math
import os

import bmesh
import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
RD = os.path.join(OUT, "render")
REFM = os.path.join(HERE, "..", "work", "mesh")
IMG = os.path.join(OUT, "img")
os.makedirs(IMG, exist_ok=True)
PRM = json.load(open(os.path.join(OUT, "build_D.json")))["params"]

COL = {
  "mount": (0.95, 0.55, 0.10, 1),
  "retainer": (0.95, 0.55, 0.10, 1),
  "head": (0.58, 0.25, 0.85, 1),
  "bar": (0.55, 0.80, 1.0, 1),
  "pads": (0.2, 0.2, 0.2, 1),
  "magnets": (0.75, 0.75, 0.78, 1),
  "hw_head": (0.6, 0.6, 0.62, 1),
  "hw_mount": (0.15, 0.6, 0.2, 1),
  "pane": (0.55, 0.75, 0.9, 1),
  "strip": (0.95, 0.45, 0.15, 1),
  "frame": (0.45, 0.45, 0.45, 1),
  "frame_plexi": (0.35, 0.35, 0.4, 1),
  "seal": (0.1, 0.1, 0.1, 1),
  "magnet_holder": (0.3, 0.3, 0.3, 1),
  "screw": (0.25, 0.25, 0.25, 1),
  "hinge": (0.3, 0.3, 0.3, 1),
  "gripper": (0.85, 0.85, 0.2, 1),
}
STRIP_COL = (0.10, 0.10, 0.10, 1)  # the real strip is orange; dark here
COL["strip"] = STRIP_COL


def reset():
  bpy.ops.wm.read_factory_settings(use_empty=True)
  sc = bpy.context.scene
  sc.render.engine = "BLENDER_WORKBENCH"
  sh = sc.display.shading
  sh.light = "STUDIO"
  sh.color_type = "OBJECT"
  sh.show_shadows = False
  sh.show_cavity = True
  sh.show_object_outline = True
  sc.render.resolution_x = 1600
  sc.render.resolution_y = 1200
  sc.render.film_transparent = False
  world = bpy.data.worlds.new("w")
  sc.world = world
  sc.display.shading.background_type = "VIEWPORT"
  sc.display.shading.background_color = (1, 1, 1)
  return sc


def imp(path, name, col):
  bpy.ops.wm.stl_import(filepath=path)
  o = bpy.context.selected_objects[0]
  o.name = name
  o.color = col
  return o


def camera(sc, loc, target, ortho=None, lens=50):
  cd = bpy.data.cameras.new("cam")
  cd.clip_start, cd.clip_end = 1.0, 20000.0
  if ortho:
    cd.type = "ORTHO"
    cd.ortho_scale = ortho
  else:
    cd.lens = lens
  cam = bpy.data.objects.new("cam", cd)
  sc.collection.objects.link(cam)
  cam.location = Vector(loc)
  d = Vector(target) - Vector(loc)
  cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
  sc.camera = cam
  return cam


def render(sc, name):
  sc.render.filepath = os.path.join(IMG, name)
  bpy.ops.render.render(write_still=True)
  print("wrote", name)


def door_refs(
  names=(
    "pane",
    "strip",
    "frame",
    "seal",
    "magnet_holder",
    "frame_plexi",
    "screw",
  ),
):
  out = {}
  for n in names:
    p = os.path.join(REFM, n + ".stl")
    if os.path.exists(p):
      out[n] = imp(p, "ref_" + n, COL[n])
  return out


def gizmo(suffix=""):
  out = {}
  for g in (
    "mount",
    "retainer",
    "head",
    "bar",
    "pads",
    "magnets",
    "hw_head",
    "hw_mount",
  ):
    out[g] = imp(os.path.join(RD, g + suffix + ".stl"), g, COL[g])
  return out


def text(sc, s, loc, size=4.0, rot=(0, 0, 0), col=(0, 0, 0, 1)):
  cu = bpy.data.curves.new("t", "FONT")
  cu.body = s
  cu.size = size
  o = bpy.data.objects.new("t", cu)
  sc.collection.objects.link(o)
  o.location = Vector(loc)
  o.rotation_euler = rot
  o.color = col
  return o


# ----------------------------------------------------- gripper (sim model)
FINGER_L = [
  ((-1.5, 0.0), (-2.1, -0.1), (-1.5, 1.5)),
  ((-3, -1.5), (-4.1, -0.1), (-2, 2)),
  ((-4.5, -3), (-6.1, -0.1), (-2.4, 2.4)),
  ((-6, -4.5), (-8.1, -0.1), (-2.9, 2.9)),
  ((-7.5, -6), (-10, -0.1), (-3.4, 3.4)),
  ((-9, -7.5), (-11.2, -0.1), (-3.9, 3.9)),
  ((-14, -9), (-11.8, -0.1), (-5.4, 5.4)),
  ((-19, -14), (-12.8, -0.1), (-7, 7)),
  ((-24, -19), (-12.8, -0.1), (-8.6, 8.6)),
  ((-29, -24), (-12.8, -0.1), (-10.2, 10.2)),
  ((-34, -29), (-12.8, -0.1), (-11.7, 11.8)),
  ((-39, -34), (-12.8, -0.1), (-13.3, 13.3)),
  ((-44, -39), (-12.8, -0.1), (-14.9, 14.9)),
  ((-49, -44), (-14.3, -0.1), (-16.5, 16.5)),
  ((-52, -49), (-18, -0.1), (-17.4, 17.4)),
  ((-55, -52), (-21.7, -0.1), (-18.4, 18.4)),
  ((-58, -55), (-25.4, -0.1), (-19.2, 19.2)),
  ((-60, -58), (-31.5, -0.1), (-19.2, 19.2)),
  ((-73, -60), (-34.8, -0.1), (-19.2, 19.2)),
]
BODY = ((-157.1, -73.2), (-92.0, 92.0), (-40.7, 40.7))


def approach(theta, grip):
  h = PRM["HINGE"]
  t = math.radians(-theta)
  dx, dy = grip[0] - h[0], grip[1] - h[1]
  px = (
    h[0] + dx * math.cos(t) - dy * math.sin(t) + PRM["DOORLINK_IN_PRINTER"][0]
  )
  py = (
    h[1] + dx * math.sin(t) + dy * math.cos(t) + PRM["DOORLINK_IN_PRINTER"][1]
  )
  yaw = math.radians(PRM["PRINTER_YAW_DEG"])
  wx = PRM["PRINTER_XY"][0] + px * math.cos(yaw) - py * math.sin(yaw)
  wy = PRM["PRINTER_XY"][1] + px * math.sin(yaw) + py * math.cos(yaw)
  n = math.hypot(wx, wy)
  ax, ay = wx / n, wy / n
  bx = ax * math.cos(-yaw) - ay * math.sin(-yaw)
  by = ax * math.sin(-yaw) + ay * math.cos(-yaw)
  t2 = math.radians(theta)
  return (
    bx * math.cos(t2) - by * math.sin(t2),
    bx * math.sin(t2) + by * math.cos(t2),
  )


def gripper(sc, half_open):
  grip = (PRM["X_BAR"], PRM["Y_C"], PRM["Z_C"])
  ax, ay = approach(0.0, grip)
  lx, ly = -ay, ax
  ox, oy = grip[0] + 15 * ax, grip[1] + 15 * ay
  m = Matrix(
    ((ax, lx, 0, ox), (ay, ly, 0, oy), (0, 0, 1, grip[2]), (0, 0, 0, 1))
  )
  boxes = [BODY]
  sh = half_open - 0.1
  for xr, yr, zr in FINGER_L:
    boxes.append((xr, (yr[0] - sh, yr[1] - sh), zr))
    boxes.append((xr, (-yr[1] + sh, -yr[0] + sh), zr))
  bm = bmesh.new()
  for xr, yr, zr in boxes:
    r = bmesh.ops.create_cube(bm, size=1.0)
    for v in r["verts"]:
      v.co = Vector(
        (
          xr[0] + (v.co.x + 0.5) * (xr[1] - xr[0]),
          yr[0] + (v.co.y + 0.5) * (yr[1] - yr[0]),
          zr[0] + (v.co.z + 0.5) * (zr[1] - zr[0]),
        )
      )
  bm.transform(m)
  me = bpy.data.meshes.new("gripper")
  bm.to_mesh(me)
  o = bpy.data.objects.new("gripper", me)
  sc.collection.objects.link(o)
  o.color = COL["gripper"]
  return o, (ax, ay)


# -------------------------------------------------------------- sections
def split_loose(objs):
  out = []
  for o in objs:
    if not o.name.startswith(("hw_", "magnets", "pads", "ref_screw")):
      out.append(o)
      continue
    bpy.ops.object.select_all(action="DESELECT")
    o.select_set(True)
    bpy.context.view_layer.objects.active = o
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.mesh.separate(type="LOOSE")
    bpy.ops.object.mode_set(mode="OBJECT")
    out.extend(bpy.context.selected_objects)
  return out


def section(sc, objs, z):
  """Replace each object by its filled plan section at height z."""
  made = []
  hw = [o for o in objs if o.name.startswith(("hw_mount", "magnets"))]
  for o in hw:
    o.hide_render = True
  objs = [o for o in objs if o not in hw]
  p = os.path.join(RD, "hwsec_z%.1f.stl" % z)
  if os.path.exists(p):  # boolean slabs from build_D.py (robust fill)
    made.append(imp(p, "hwsec", COL["hw_mount"]))
  for o in objs:
    bm = bmesh.new()
    bm.from_mesh(o.data)
    bm.transform(o.matrix_world)
    zs = [v.co.z for v in bm.verts]
    if not zs or min(zs) > z or max(zs) < z:
      bm.free()
      continue
    geom = bm.verts[:] + bm.edges[:] + bm.faces[:]
    r = bmesh.ops.bisect_plane(
      bm, geom=geom, plane_co=(0, 0, z), plane_no=(0, 0, 1), dist=1e-5
    )
    cut_e = [e for e in r["geom_cut"] if isinstance(e, bmesh.types.BMEdge)]
    nb = bmesh.new()
    vm = {}
    for e in cut_e:
      vs = []
      for v in e.verts:
        k = (round(v.co.x, 4), round(v.co.y, 4))
        if k not in vm:
          vm[k] = nb.verts.new((v.co.x, v.co.y, z))
        vs.append(vm[k])
      if vs[0] is not vs[1]:
        try:
          nb.edges.new(vs)
        except ValueError:
          pass
    bm.free()
    if not nb.edges:
      nb.free()
      continue
    bmesh.ops.triangle_fill(
      nb, use_beauty=False, use_dissolve=False, edges=nb.edges[:]
    )
    me = bpy.data.meshes.new(o.name + "_sec")
    nb.to_mesh(me)
    nb.free()
    s = bpy.data.objects.new(o.name + "_sec", me)
    sc.collection.objects.link(s)
    s.color = o.color
    made.append(s)
  for o in objs:
    o.hide_render = True
  return made


def grid(sc, xr, yr, z, step=10.0):
  bm = bmesh.new()
  x = math.floor(xr[0] / step) * step
  while x <= xr[1]:
    a = bm.verts.new((x, yr[0], z))
    b = bm.verts.new((x, yr[1], z))
    c = bm.verts.new((x + 0.15, yr[1], z))
    d = bm.verts.new((x + 0.15, yr[0], z))
    bm.faces.new((a, b, c, d))
    x += step
  y = math.floor(yr[0] / step) * step
  while y <= yr[1]:
    a = bm.verts.new((xr[0], y, z))
    b = bm.verts.new((xr[1], y, z))
    c = bm.verts.new((xr[1], y + 0.15, z))
    d = bm.verts.new((xr[0], y + 0.15, z))
    bm.faces.new((a, b, c, d))
    y += step
  me = bpy.data.meshes.new("grid")
  bm.to_mesh(me)
  o = bpy.data.objects.new("grid", me)
  sc.collection.objects.link(o)
  o.color = (0.85, 0.85, 0.85, 1)
  for xx in range(int(math.ceil(xr[0] / 50.0) * 50), int(xr[1]) + 1, 50):
    text(
      sc,
      "x %d" % xx,
      (xx + 0.5, yr[0] + 0.5, z),
      2.5 if xr[1] - xr[0] > 100 else 1.0,
      col=(0.4, 0.4, 0.4, 1),
    )
  for yy in range(int(math.ceil(yr[0] / 10.0) * 10), int(yr[1]) + 1, 10):
    text(
      sc,
      "y %d" % yy,
      (xr[0] + 0.5, yy + 0.4, z),
      2.5 if xr[1] - xr[0] > 100 else 1.0,
      col=(0.4, 0.4, 0.4, 1),
    )


def plan(z, name, xr, yr, labels=()):
  sc = reset()
  objs = list(door_refs().values()) + list(gizmo().values())
  section(sc, objs, z)
  grid(sc, xr, yr, z - 1.0)
  for s, (x, y) in labels:
    text(sc, s, (x, y, z + 1.0), 1.1 if (xr[1] - xr[0]) < 100 else 3.5)
  text(
    sc,
    "plan section z = %.1f mm (door_link, door closed); orange D1/D2, "
    "purple head, blue bar, dark strip, light blue pane, grey frame, "
    "green screw/nut; grid 10 mm" % z,
    (xr[0] + 1, yr[0] - 6 if (xr[1] - xr[0]) > 100 else yr[0] - 3, z),
    2.6 if (xr[1] - xr[0]) > 100 else 1.2,
  )
  cx, cy = (xr[0] + xr[1]) / 2, (yr[0] + yr[1]) / 2
  w, h = xr[1] - xr[0], yr[1] - yr[0] + 10
  sc.render.resolution_x = 2000
  sc.render.resolution_y = int(2000 * h / w)
  camera(sc, (cx, cy - 3, z + 400), (cx, cy - 3, z), ortho=w * 1.02)
  render(sc, name)


def main():
  # 1. oblique outer view
  sc = reset()
  door_refs()
  gizmo()
  camera(sc, (-820, 600, 330), (-390, 15, 145), lens=50)
  render(sc, "D_oblique_outer.png")
  # 2. exploded
  sc = reset()
  door_refs(("pane", "strip", "frame"))
  for g, o in gizmo("_expl").items():
    pass
  camera(sc, (-820, 560, 380), (-380, 30, 140), lens=50)
  render(sc, "D_exploded.png")
  # 3. gripper-side view: the closed door seen along the approach, with the
  # sim gripper's fingers open (half gap 45.5) at the nominal grasp
  sc = reset()
  door_refs()
  gizmo()
  gr, (ax, ay) = gripper(sc, 45.5)
  gx, gy, gz = PRM["X_BAR"], PRM["Y_C"], PRM["Z_C"]
  # camera behind and above the gripper body, looking along the approach
  cam = (gx - 520 * ax + 0 * ay, gy - 520 * ay, gz + 170)
  camera(sc, cam, (gx + 20 * ax, gy + 20 * ay, gz), lens=45)
  gr.hide_render = False
  render(sc, "D_gripper_view.png")
  gr.hide_render = True
  camera(
    sc,
    (gx - 420 * ax - 160 * ay, gy - 420 * ay + 160 * ax, gz + 120),
    (gx, gy, gz),
    lens=45,
  )
  render(sc, "D_gripper_view_side.png")
  # 4. plan sections
  plan(
    131.6,
    "D_section_z131.5.png",
    (-490.0, -240.0),
    (-12.0, 60.0),
    [
      ("anchor M3 + DIN 562 nut", (-350, -9)),
      ("bar (cut)", (-470, 52)),
      ("spine + seat", (-338, 52)),
      ("outrigger", (-300, 18)),
    ],
  )
  plan(
    131.6,
    "D_section_z131.5_zoom.png",
    (-362.0, -318.0),
    (-6.0, 32.0),
    [
      ("M3 head in the frame recess", (-361, -4.5)),
      ("DIN 562 nut on the DIN 6796 spring (floats +-0.8 in x)", (-361, 10.5)),
      ("rib s 12 (cut by the pocket here)", (-361, 13)),
      ("jaw", (-347, 25)),
      ("bridge", (-337, 28)),
      ("head spine + seat pad", (-332, 30)),
    ],
  )
  plan(
    100.0,
    "D_section_z100.png",
    (-490.0, -240.0),
    (-12.0, 60.0),
    [
      ("ribs + hook on the real strip", (-372, 30)),
      ("bar (cut)", (-470, 52)),
      ("seat: cone + proof-lock insert", (-322, 30)),
    ],
  )


main()
