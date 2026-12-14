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
"""Blender renders of design E (run after build_E.py).

Run:  cd research/door_gizmo/cad/E_final && ../../safe_run.sh blender -b --python render_E.py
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
BJ = json.load(open(os.path.join(OUT, "build_E.json")))
PRM = BJ["params"]
PRM["Z_C"] = BJ["bar_centre"][2]

COL = {
  "hw": (0.15, 0.6, 0.2, 1),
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
      if n == "strip":
        out[n].location.y += PRM["STACK_DY"]
  return out


def gizmo(suffix=""):
  out = {}
  for g in ("mount", "bar", "hw"):
    out[g] = imp(os.path.join(RD, g + ".stl"), g, COL[g])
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
  hw = [o for o in objs if o.name.startswith("hw")]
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
    "plan section z = %.1f mm (door_link, door closed, glued "
    "strip); orange E1, blue bar, dark strip, light blue pane, grey "
    "frame, green felt; grid 10 mm" % z,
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
  only = os.environ.get("E_RENDER_ONLY", "")
  if only == "rib":
    plan(
      150.0,
      "G_rib_fillets_z150.png",
      (-350.5, -342.5),
      (8.5, 15.5),
      [("rib under the flange: R0.5 on both flanks (G)", (-350.3, 15.1))],
    )
    plan(
      118.0,
      "G_rib_and_pimple_z118.png",
      (-351.0, -341.0),
      (8.0, 17.0),
      [("rib (R0.5 both flanks) and tongue pimple", (-350.8, 16.6))],
    )
    return
  if only == "junction":
    sc = reset()
    gizmo()
    camera(sc, (-300, 120, 140), (-345, 26, 94), lens=70)
    render(sc, "E_junction_bottom_closeup.png")
    sc = reset()
    gizmo()
    camera(sc, (-300, 120, 200), (-345, 26, 238), lens=70)
    render(sc, "E_junction_top_closeup.png")
    return
  zt = sum(PRM["TONGUE_Z"][0]) / 2
  if only in ("", "sections"):
    plan(
      zt,
      "E_section_pimple_z%.0f.png" % zt,
      (-364.0, -274.0),
      (-4.0, 40.0),
      [
        ("spring tongue + pimple", (-345, 21.5)),
        ("rib (grip pimple)", (-342, 11.0)),
        ("lip round the U-bend", (-363, 8.0)),
        ("felt pad (pivot)", (-292, 2.5)),
        ("glued strip (1 mm tape inside)", (-330, 38)),
      ],
    )
    plan(
      249.4,
      "E_section_cap_z249.4.png",
      (-364.0, -274.0),
      (-4.0, 40.0),
      [("cap over the strip's top end (strip shown cut below)", (-362, 38))],
    )
    plan(
      PRM["Z_C"],
      "E_section_bar_centre.png",
      (-480.0, -270.0),
      (-12.0, 52.0),
      [
        ("bar (cut) on the sleeve and M5 rod", (-478, 45)),
        ("block", (-300, 40)),
      ],
    )
    plan(
      102.0,
      "E_section_core_tab_z102.png",
      (-476.0, -432.0),
      (14.0, 46.0),
      [
        (
          "bar (cut) round the Ø10 core, 0.40 mm gap; break-away tab below",
          (-475, 44.5),
        )
      ],
    )
    plan(
      108.0,
      "E_section_core_z108.png",
      (-476.0, -432.0),
      (14.0, 46.0),
      [
        (
          "core: cylinder over 270 deg, 45 deg facets + flat (print-down)",
          (-475, 44.5),
        )
      ],
    )
    plan(
      118.0,
      "E_section_pimple_zoom_z118.png",
      (-353.0, -337.0),
      (6.0, 20.0),
      [("pimple: 45 deg flanks, R0.5 crest and base fillets", (-352.5, 19.0))],
    )
  if only == "sections":
    return
  sc = reset()
  door_refs()
  gizmo()
  camera(sc, (-820, 600, 330), (-390, 15, 165), lens=50)
  render(sc, "E_oblique_outer.png")
  sc = reset()
  door_refs()
  gizmo()
  gr, (ax, ay) = gripper(sc, 45.5)
  gx, gy, gz = PRM["X_BAR"], PRM["Y_C"], PRM["Z_C"]
  camera(
    sc,
    (gx - 420 * ax - 160 * ay, gy - 420 * ay + 160 * ax, gz + 120),
    (gx, gy, gz),
    lens=45,
  )
  render(sc, "E_gripper_view_side.png")
  # top cap seated on the strip's top end, from above and outside
  sc = reset()
  door_refs()
  gizmo()
  camera(sc, (-420, 140, 380), (-345, 12, 246), lens=70)
  render(sc, "E_top_cap.png")
  # the cap and the strip without the frame (seat), from above
  sc = reset()
  door_refs(("pane", "strip"))
  gizmo()
  camera(sc, (-330, 90, 330), (-350, 10, 248), lens=80)
  render(sc, "E_top_cap_seat.png")
  # junction: arm-to-block transition (R4), from below and above
  sc = reset()
  door_refs()
  gizmo()
  camera(sc, (-300, 160, 30), (-345, 26, 95), lens=60)
  render(sc, "E_junction_bottom.png")
  # G: the marker plate seen from the robot's side (front), and oblique
  sc = reset()
  door_refs()
  gizmo()
  camera(sc, (-330, 650, 260), (-330, 30, 190), lens=55)
  render(sc, "G_marker_plate_front.png")
  sc = reset()
  door_refs()
  gizmo()
  camera(sc, (-120, 380, 330), (-300, 30, 200), lens=45)
  render(sc, "G_marker_plate_oblique.png")
  # junction close-ups, top arm (from below the arm, looking up) and bottom
  sc = reset()
  gizmo()
  camera(sc, (-300, 120, 200), (-345, 26, 238), lens=70)
  render(sc, "E_junction_top_closeup.png")
  sc = reset()
  gizmo()
  camera(sc, (-300, 120, 140), (-345, 26, 94), lens=70)
  render(sc, "E_junction_bottom_closeup.png")
  # tongue + pimple seen from outside
  sc = reset()
  door_refs(("pane", "strip"))
  gizmo()
  camera(sc, (-420, 110, 150), (-345, 16, zt), lens=90)
  render(sc, "E_tongue_pimple.png")


main()
