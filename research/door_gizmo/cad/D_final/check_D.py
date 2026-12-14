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
"""Checks of design D against the real door (Core One STEP), headless.

Run (after build_D.py):  cd research/door_gizmo/cad/D_final &&
  freecad.cmd check_D.py            (env D_MC=N sets the Monte-Carlo size)

Geometry inputs are the STEP files only: ../reference/door_handle_region.step
(53 solids), ../work/parts/*.brep (extra frame bodies for the swing),
out/D_assembly.step and out/D_hardware_glued.step. From build_D.json it reads
only scalar parameters (grip point, hinge, flange frame) for the gripper model
and the tolerance study.

  1. door closed: interference volume and minimum distance of every gizmo
     solid against every reference solid; designed contacts flagged;
  2. designed gaps (named table) and the glued stack (strip and screw heads
     1 mm further in);
  3. door swept 0..135 deg about the real pin (4.446, 3.276): the moving
     gizmo (with the bar's swept volume at +-10.5 mm flexure travel) against
     every fixed body;
  4. the sim gripper (body + 19 finger boxes per finger) over the swing and
     at the closed-door entry with grasp errors;
  5. lateral installation: D1 slid along the flange direction u from 30 mm
     away to its seat, against the strip and the pane;
  6. Monte-Carlo tolerance study on the rail's plan section (z 150): flange
     angle, sheet thickness, glued stack, hole position, printed errors,
     hole shrink; three scenarios (unmeasured / measured angle / measured
     angle + fit-coupon variant).
Writes out/check_D.json and out/check_D.txt.
"""

import glob
import json
import math
import os
import random

import FreeCAD
import Import
import Part

if getattr(FreeCAD, "_d_checked", False):  # freecad.cmd runs files twice
  raise SystemExit(0)
FreeCAD._d_checked = True
V = FreeCAD.Vector
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, os.environ.get("D_OUT", "out"))
QUICK = os.environ.get("D_QUICK", "0") == "1"
REF = os.path.join(HERE, "..", "reference", "door_handle_region.step")
PARTS = os.path.join(HERE, "..", "work", "parts")
PRM = json.load(open(os.path.join(OUT, "build_D.json")))["params"]
PIN = tuple(PRM["HINGE"])
LINES = []
RES = {}


def log(s):
  print(s, flush=True)
  LINES.append(s)


def load_step(path):
  doc = FreeCAD.newDocument("d%d" % len(FreeCAD.listDocuments()))
  Import.insert(path, doc.Name)
  out = {}
  for o in doc.Objects:
    if o.TypeId == "Part::Feature" and o.Shape.Solids:
      out[o.Label] = o.Shape.copy()
  return out


ref = load_step(REF)
ref.pop("door_handle_region", None)
giz = load_step(os.path.join(OUT, "D_assembly.step"))
hw_glued = load_step(os.path.join(OUT, "D_hardware_glued.step"))
DOOR_KEYS = (
  "door_pane",
  "handle_strip_sheet_1mm",
  "handle_adhesive_pad",
  "hinge_door_half",
  "hinge_screw_1",
  "hinge_screw_2",
  "hinge_screw_3",
  "hinge_screw_4",
)


def is_door(k):
  return k.startswith(DOOR_KEYS)


def category(label):
  low = label.lower()
  if label == "door_pane":
    return "pane"
  if label.startswith("handle_strip"):
    return "strip"
  if label.startswith("handle_adhesive"):
    return "tape pads"
  if "těsnění" in low:
    return "seals"
  if "magnet" in low or "držák" in low:
    return "magnet holders / magnets"
  if "profil" in low or "deska" in low or "bočnice" in low:
    return "frame (profiles, plates, side)"
  if "plexi" in low:
    return "side/top plexi"
  if "display" in low:
    return "display bar"
  return "screws/nuts/other"


def bbgap(a, b):
  return max(
    b.XMin - a.XMax,
    a.XMin - b.XMax,
    b.YMin - a.YMax,
    a.YMin - b.YMax,
    b.ZMin - a.ZMax,
    a.ZMin - b.ZMax,
    0.0,
  )


# designed contacts: zero distance, zero volume expected
CONTACT_OK = {
  ("D1_mount", "door_pane"),
  ("D2_retainer", "door_pane"),
  ("D5_footpad_1", "door_pane"),
  ("D5_footpad_2", "door_pane"),
  ("screw_ISO7380_M3x12_top", "handle_strip_sheet_1mm"),
  ("screw_ISO7380_M3x12_bot", "handle_strip_sheet_1mm"),
}
# designed overlaps: the anchor screws pierce the CAD's foam-tape pads
# (Prusa's own step); the CAD pads themselves overlap the pane
OVERLAP_OK = {
  ("screw_ISO7380_M3x12_top", "handle_adhesive_pad_top"),
  ("screw_ISO7380_M3x12_bot", "handle_adhesive_pad_bottom"),
}

# ------------------------------------------------------------ 1. closed
log("== 1. door closed: gizmo vs reference (interference mm3, min dist mm)")
summ, tot_bad, closed = {}, 0.0, {}
for gk, gs in giz.items():
  for rk, rs in ref.items():
    gb = bbgap(gs.BoundBox, rs.BoundBox)
    if gb > 30.0:
      d, v = gb, 0.0
    else:
      d = gs.distToShape(rs)[0]
      v = gs.common(rs).Volume if d < 1e-6 else 0.0
    closed["%s|%s" % (gk, rk)] = (round(d, 3), round(v, 4))
    if v > 1e-4:
      tag = "designed" if (gk, rk) in OVERLAP_OK else "INTERFERENCE"
      log("  %s %s x %s: %.3f mm3" % (tag, gk, rk, v))
      if (gk, rk) not in OVERLAP_OK:
        tot_bad += v
    key = (gk, category(rk))
    if key not in summ or d < summ[key][0]:
      summ[key] = (d, v, rk)
rows = []
for (gk, cat), (d, v, rk) in sorted(summ.items()):
  if d > 40:
    continue
  tag = " (designed contact)" if (gk, rk) in CONTACT_OK and d < 1e-3 else ""
  rows.append([gk, cat, round(d, 3), rk[:40] + tag])
  log("  %-30s %-30s min %7.3f [%s]%s" % (gk, cat, d, rk[:40], tag))
log("  unintended interference volume, door closed: %.4f mm3" % tot_bad)
RES["closed_unintended_interference_mm3"] = tot_bad
RES["closed_summary"] = rows

# ------------------------------------------------------- 2. designed gaps
log("== 2. designed gaps (mm)")
strip = ref["handle_strip_sheet_1mm"]
pane = ref["door_pane"]
d1 = giz["D1_mount"]
head = giz["D3_head_frame"]
frame_keys = [k for k in ref if not is_door(k)]


def mind(a, b):
  return a.distToShape(b)[0]


def nearest_fixed(s):
  best = (1e9, "")
  for k in frame_keys:
    if bbgap(s.BoundBox, ref[k].BoundBox) > 10:
      continue
    d = mind(s, ref[k])
    if d < best[0]:
      best = (d, k)
  return best


def slab(shape, z, h=0.5):
  return shape.common(Part.makeBox(800, 400, h, V(-600, -100, z - h / 2)))


gaps = {}
B = [PRM["B"][0], PRM["B"][1] + PRM.get("STACK_DY", 0.0)]
al = math.radians(PRM["FLANGE_DEG"])
ux, uy = math.cos(al), math.sin(al)
nx, ny = -math.sin(al), math.cos(al)


def sn(s, n):
  return (B[0] + s * ux + n * nx, B[1] + s * uy + n * ny)


zsec = 150.0
d1s = slab(d1, zsec)
sts = slab(strip, zsec)
gaps["D1 rail to strip, section z 150 (min, any feature)"] = mind(d1s, sts)
for s_r in PRM["RIB_S"]:
  cx, cy = sn(s_r, 2.0 - PRM["C_RIB"] - PRM["RIB_R"])
  c = Part.makeCylinder(PRM["RIB_R"], 0.5, V(cx, cy, zsec - 0.25))
  gaps["rib s %.0f crest to flange inner face" % s_r] = mind(c, sts)
jaw_pt = Part.Vertex(V(*sn(20.0, 3.0 + PRM["C_JAW"]), zsec))
gaps["jaw inner face to flange outer face (s 20)"] = mind(jaw_pt, sts)
br = Part.Vertex(V(*sn(PRM["S_TIP"] + PRM["C_TIP"], 2.5), zsec))
gaps["bridge face to flange tip end"] = mind(br, sts)
wf = Part.Vertex(V(*sn(5.0, PRM["N_WF"]), zsec))
gaps["wedge face to flange inner face (s 5)"] = mind(wf, sts)
gaps["D1 to pane (sole, designed contact)"] = mind(d1, pane)
gaps["D2 to strip"] = mind(giz["D2_retainer"], strip)
gaps["head frame to strip (flange tip)"] = mind(head, strip)
gaps["head frame to pane"] = mind(head, pane)
gaps["head frame to D1 (seat pads, designed contact)"] = mind(head, d1)
hs = slab(head, zsec)
xsp0 = PRM["X_I"] - PRM["SPINE_T"]
arms_only = head.common(
  Part.makeBox(200, 200, 400, V(xsp0 - 0.05 - 200, -100, -50))
)
gaps["head arms (x < spine) to D1"] = mind(arms_only, d1)
gaps["head arms (x < spine) to strip"] = mind(arms_only, strip)
spine_only = head.common(
  Part.makeBox(PRM["SPINE_T"] + 0.05, 200, 400, V(xsp0 - 0.05, -100, -50))
)
seat_face = Part.makeBox(1.0, 200, 400, V(PRM["X_I"] - 0.02, -100, -50))
gaps["head spine underside (y 11) to D1 floor link"] = mind(
  head.common(
    Part.makeBox(PRM["SPINE_T"] - 0.2, 3.0, 400, V(xsp0 + 0.1, 10.9, -50))
  ),
  d1.common(
    Part.makeBox(PRM["SPINE_T"] - 0.3, 20.0, 400, V(xsp0 - 0.2, 0, -50))
  ),
)
for yy, dz in PRM["CONES"]:
  cone = d1.common(
    Part.makeBox(
      3.0, 8.0, 8.0, V(PRM["X_I"] - 3.0, yy - 4.0, PRM["Z_C"] + dz - 4.0)
    )
  )
  gaps["locating cone (y %.0f) to its recess in the spine" % yy] = mind(
    cone, head
  )
for i in range(len(PRM["MAG_DZ"])):
  gaps["magnet %d face to steel disc (air gap)" % i] = mind(
    giz["magnet_N42_15x8_%d" % i], giz["steel_disc_15x2_%d" % i]
  )
for i in range(len(PRM["SEAT_SCREW_Z"])):
  gaps["seat set screw %d tip to flange (retracted for install)" % i] = mind(
    giz["setscrew_ISO4026_M3x8_%d" % i], strip
  )
  gaps["seat set screw %d to head" % i] = mind(
    giz["setscrew_ISO4026_M3x8_%d" % i], head
  )
xb, yc, zc = PRM["X_BAR"], PRM["Y_C"], PRM["Z_C"]
r_sw = math.hypot(PRM["BAR_W"] / 2, PRM["BAR_T"] / 2)
sweeps = []
for dx in (-PRM["TRAVEL"], 0.0, PRM["TRAVEL"]):
  sweeps.append(
    Part.makeCylinder(r_sw, PRM["BAR_L"], V(xb + dx, yc, zc - PRM["BAR_L"] / 2))
  )
bar_sw = sweeps[0].fuse(sweeps[1]).fuse(sweeps[2])
gaps["bar swept volume (+-10.5 travel) to head frame"] = min(
  mind(sweeps[1], head), mind(sweeps[0], head), mind(sweeps[2], head)
)
gaps["bar swept volume to D1"] = mind(bar_sw, d1)
for tag in ("top", "bot"):
  for part in ("screw_ISO7380_M3x12_", "washer_DIN6796_M3_"):
    d, k = nearest_fixed(giz[part + tag])
    gaps["%s%s to frame (screw stack) [%s]" % (part, tag, k[:24])] = d
    d, k = nearest_fixed(hw_glued[part + tag])
    gaps["%s%s to frame (glued stack) [%s]" % (part, tag, k[:24])] = d
    gaps["%s%s to D1/D2" % (part, tag)] = mind(
      giz[part + tag], d1 if tag == "top" else giz["D2_retainer"]
    )
sg = strip.copy()
sg.translate(V(0, -1.0, 0))
gaps["other stack: strip (-1 y) to D1 (wrong build if < 0.05)"] = mind(sg, d1)
gaps["other stack: strip (-1 y) to D2"] = mind(sg, giz["D2_retainer"])
for k, v in gaps.items():
  log("  %-66s %7.3f" % (k, v))
RES["gaps"] = {k: round(v, 3) for k, v in gaps.items()}

if QUICK:
  # quick mode (other stack builds): lateral install only, then stop
  ux_, uy_ = math.cos(al), math.sin(al)
  mv = d1.fuse(giz["nut_DIN562_M3_top"]).fuse(giz["washer_DIN6796_M3_top"])
  ql = []
  for d in (20, 10, 5, 2, 1, 0.5, 0.0):
    m = mv.copy()
    m.translate(V(d * ux_, d * uy_, 0))
    ql.append([d, round(m.distToShape(strip)[0], 3)])
  RES["lateral_install"] = ql
  log("  lateral install (offset, gap to strip): %s" % ql)
  json.dump(
    RES, open(os.path.join(OUT, "check_D.json"), "w"), indent=1, default=str
  )
  open(os.path.join(OUT, "check_D.txt"), "w").write("\n".join(LINES) + "\n")
  raise SystemExit(0)

# ------------------------------------------------------------- 3. swing
SKIP = os.environ.get("D_SKIP_SWING", "0") == "1"
log("== 3. swing 0..135 deg about the real pin %s" % (PIN,))
fixed = {k: v for k, v in ref.items() if not is_door(k)}
extra = 0
if os.path.isdir(PARTS):
  skip = ("pane", "handle_strip", "hinge_outer", "door_screw_")
  for p in sorted(glob.glob(os.path.join(PARTS, "*.brep"))):
    k = os.path.basename(p)[:-5]
    if k.startswith(skip):
      continue
    s = Part.Shape()
    s.read(p)
    fixed["parts/" + k] = s
    extra += 1
log("  fixed bodies: %d (%d from work/parts)" % (len(fixed), extra))
moving = {k: v for k, v in giz.items() if k != "D4_bar"}
moving["bar_swept"] = bar_sw
groups = {
  "mount (D1, D2, anchors, jacks, magnets)": [
    k
    for k in moving
    if not k.startswith(
      (
        "D3",
        "D4",
        "bar",
        "MR126",
        "washer_DIN433",
        "shoulder",
        "nut_DIN934",
        "steel",
      )
    )
  ],
  "head (frame, discs, pivots, bar sweep)": [
    k
    for k in moving
    if k.startswith(
      ("D3", "bar", "MR126", "washer_DIN433", "shoulder", "nut_DIN934", "steel")
    )
  ],
}
comps = {
  gname: Part.makeCompound([moving[k] for k in ks])
  for gname, ks in groups.items()
}
swing = []
angles = [0.0, 0.25, 0.5, 1, 2, 3, 5, 10, 20, 45, 90, 135]
overall = (1e9, None, None)
SKIP_FRAME = SKIP or os.environ.get("D_SKIP_FRAME_SWING", "0") == "1"
for th in [] if SKIP_FRAME else angles:
  row = {"deg": th}
  for gname, comp in comps.items():
    c = comp.copy()
    c.rotate(V(PIN[0], PIN[1], 0), V(0, 0, 1), -th)
    cb = c.BoundBox
    best = (1e9, None)
    for fk, fs in fixed.items():
      if bbgap(cb, fs.BoundBox) >= best[0]:
        continue
      d = c.distToShape(fs)[0]
      if d < best[0]:
        best = (d, fk)
    row[gname] = [round(best[0], 3), str(best[1])[:40]]
    if best[0] < overall[0]:
      overall = (best[0], th, best[1])
  swing.append(row)
  log(
    "  %6.2f deg  %s"
    % (
      th,
      "  ".join(
        "%s %.2f [%s]" % (g_[:5], row[g_][0], row[g_][1][:22]) for g_ in comps
      ),
    )
  )
log("  overall minimum %s mm at %s deg against %s" % overall)
RES["swing"] = swing
RES["swing_min"] = {
  "min": round(overall[0], 3),
  "deg": overall[1],
  "body": overall[2],
}

# ------------------------------------------------------------ 4. gripper
log("== 4. sim gripper vs gizmo, door and frame")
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


def approach_dir_door(theta_deg, grip):
  h = PRM["HINGE"]
  t = math.radians(-theta_deg)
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
  t2 = math.radians(theta_deg)
  return (
    bx * math.cos(t2) - by * math.sin(t2),
    bx * math.sin(t2) + by * math.cos(t2),
  )


def pbox(x, y, z):
  return Part.makeBox(
    x[1] - x[0], y[1] - y[0], z[1] - z[0], V(x[0], y[0], z[0])
  )


def gripper_shape(theta, grip, half_open, lat=0.0):
  ax, ay = approach_dir_door(theta, grip)
  lx, ly = -ay, ax
  ox = grip[0] + 15.0 * ax + lat * lx
  oy = grip[1] + 15.0 * ay + lat * ly
  parts = [pbox(*BODY)]
  sh = half_open - 0.1
  for xr, yr, zr in FINGER_L:
    parts.append(pbox(xr, (yr[0] - sh, yr[1] - sh), zr))
    parts.append(pbox(xr, (-yr[1] + sh, -yr[0] + sh), zr))
  m = FreeCAD.Matrix(ax, lx, 0, ox, ay, ly, 0, oy, 0, 0, 1, grip[2], 0, 0, 0, 1)
  return Part.makeCompound(parts).transformGeometry(m)


def rot(s, th):
  c = s.copy()
  c.rotate(V(PIN[0], PIN[1], 0), V(0, 0, 1), -th)
  return c


grip = (xb, yc, zc)
door_b = {k: v for k, v in ref.items() if is_door(k)}
mount_c = Part.makeCompound(
  [moving[k] for k in groups["mount (D1, D2, anchors, jacks, magnets)"]]
)
gr_rows = []


def gdist(gr, s, cut=80.0):
  """min distance, box by box with a bbox prefilter (a single distToShape
  on the 39-box compound crashed OCC at 45 deg)."""
  best = cut
  sb = s.BoundBox
  for b in gr.Solids:
    if bbgap(b.BoundBox, sb) >= best:
      continue
    best = min(best, b.distToShape(s)[0])
  return best


for th in [0, 135] if SKIP else range(0, 136, 5):
  gr = rot(gripper_shape(th, grip, PRM["BAR_T"] / 2), th)
  row = {
    "deg": th,
    "head_frame": round(gdist(gr, rot(head, th)), 2),
    "mount": round(
      min(
        gdist(gr, rot(moving[k], th))
        for k in groups["mount (D1, D2, anchors, jacks, magnets)"]
      ),
      2,
    ),
  }
  row["door"] = round(min(gdist(gr, rot(s, th)) for s in door_b.values()), 2)
  df = min(gdist(gr, s) for s in fixed.values())
  row["fixed"] = round(df, 2) if df < 80 else ">80"
  gr_rows.append(row)
  log(
    "  %3d deg  head %6.2f  mount %6.2f  door %6.2f  frame %s"
    % (th, row["head_frame"], row["mount"], row["door"], row["fixed"])
  )
  json.dump(
    gr_rows, open(os.path.join(OUT, "check_D_gripper_partial.json"), "w")
  )
RES["gripper_swing"] = gr_rows
entry = []
for lat in (-10, -5, 0, 5, 10):
  for dz in (-12, 0, 12):
    gr = gripper_shape(0.0, (xb, yc, zc + dz), 45.5, lat)
    e = {
      "lat": lat,
      "dz": dz,
      "head_frame": round(gdist(gr, head), 2),
      "mount": round(
        min(
          gdist(gr, moving[k])
          for k in groups["mount (D1, D2, anchors, jacks, magnets)"]
        ),
        2,
      ),
    }
    entry.append(e)
log(
  "  entry (fingers open 45.5, closed door): "
  + "; ".join(
    "lat %+d dz %+d head %.1f mount %.1f"
    % (e["lat"], e["dz"], e["head_frame"], e["mount"])
    for e in entry
  )
)
RES["gripper_entry_closed"] = entry

# ------------------------------------------------------ 5. lateral install
log("== 5. lateral installation: D1 (+ taped nut) slid along -u onto the tip")
mover = d1
for k in (
  "nut_DIN562_M3_top",
  "washer_DIN6796_M3_top",
  "setscrew_ISO4026_M3x8_0",
  "setscrew_ISO4026_M3x8_1",
  "insert_M3_seat_0",
  "insert_M3_seat_1",
):
  mover = mover.fuse(giz[k])
lat = []
for d in (30, 20, 15, 10, 7, 5, 3, 2, 1, 0.5, 0.2, 0.0):
  m = mover.copy()
  m.translate(V(d * ux, d * uy, 0))
  ds = m.distToShape(strip)[0]
  vs = m.common(strip).Volume if ds < 1e-6 else 0.0
  dp = m.distToShape(pane)[0]
  lat.append(
    {
      "d_mm": d,
      "to_strip": round(ds, 3),
      "overlap_strip_mm3": round(vs, 4),
      "to_pane": round(dp, 3),
    }
  )
  log(
    "  offset %5.1f mm along u: strip %.3f (overlap %.4f)  pane %.3f"
    % (d, ds, vs, dp)
  )
RES["lateral_install"] = lat
# the same with the glued stack and with the tightest coupon variant's ribs
m = mover.copy()
RES["lateral_install_glued_min"] = round(
  min(
    (lambda mm: mm.distToShape(sg)[0])(
      (lambda c: (c.translate(V(d * ux, d * uy, 0)), c)[1])(mover.copy())
    )
    for d in (20, 10, 5, 2, 0.0)
  ),
  3,
)
log(
  "  glued stack, min along the path: %.3f" % RES["lateral_install_glued_min"]
)

# ---------------------------------------------- 6. Monte-Carlo tolerances
log("== 6. Monte-Carlo tolerance study (plan section z 150)")
import numpy as np  # noqa: E402  (FreeCAD's bundled numpy)

secw = d1.slice(V(0, 0, 1), zsec)
outer = max(secw, key=lambda w: w.BoundBox.DiagonalLength)
pts = np.array([[p.x, p.y] for p in outer.discretize(Distance=0.08)])
near = pts[:, 0] < -330.0
MP = pts  # closed polygon (first == last approx)
c_rib0 = PRM["C_RIB"]
B0 = np.array(B)
u0 = np.array([math.cos(math.radians(45)), math.sin(math.radians(45))])
n0 = np.array([-u0[1], u0[0]])
rel = MP - B0
S0, N0 = rel @ u0, rel @ n0
rib_c = [np.array(sn(s, 2.0 - c_rib0 - PRM["RIB_R"])) for s in PRM["RIB_S"]]
grp = np.full(len(MP), "other", dtype=object)
grp[(N0 <= 2.0) & (S0 < 24.9)] = "wedge"
grp[(N0 >= 3.0) & (S0 < 24.9)] = "jaw"
grp[(S0 >= 24.9) & (N0 < 6.0)] = "bridge"
for i, c in enumerate(rib_c):
  grp[np.hypot(*(MP - c).T) < PRM["RIB_R"] + 0.05] = "rib%d" % (i + 1)
grp[~near] = "far"
GROUPS = ["rib1", "rib2", "wedge", "jaw", "bridge"]


def strip_poly(alpha, t, dy):
  a = math.radians(alpha)
  b = np.array([B[0], B[1] + dy])
  ua = np.array([math.cos(a), math.sin(a)])
  phi0 = a + math.pi / 2
  ri, ro = PRM["R_IN"], PRM["R_IN"] + t
  x_le = -340.232
  P_ = [[x_le, b[1] - ri]]
  for ph in np.linspace(1.5 * math.pi, phi0, 40):
    P_.append(b + ri * np.array([math.cos(ph), math.sin(ph)]))
  pi_ = b + ri * np.array([math.cos(phi0), math.sin(phi0)])
  po_ = b + ro * np.array([math.cos(phi0), math.sin(phi0)])
  L = PRM["S_TIP"]
  for k in np.linspace(0, L, 60):
    P_.append(pi_ + k * ua)
  for k in np.linspace(L, 0, 60):
    P_.append(po_ + k * ua)
  for ph in np.linspace(phi0, 1.5 * math.pi, 40):
    P_.append(b + ro * np.array([math.cos(ph), math.sin(ph)]))
  P_.append([x_le, b[1] - ro])
  return np.array(P_, float)


def seg_dist(P, A, Bp):
  """Distance from points P (n,2) to segments A->B (m,2): (n,) minimum."""
  AB = Bp - A
  L2 = (AB**2).sum(1)
  L2[L2 == 0] = 1e-12
  AP = P[:, None, :] - A[None, :, :]
  t = np.clip((AP * AB[None]).sum(2) / L2[None], 0, 1)
  C = A[None] + t[..., None] * AB[None]
  return np.sqrt(((P[:, None, :] - C) ** 2).sum(2)).min(1)


def inside(P, poly):
  x, y = P[:, 0][:, None], P[:, 1][:, None]
  x0, y0 = poly[:, 0][None], poly[:, 1][None]
  x1, y1 = np.roll(poly[:, 0], -1)[None], np.roll(poly[:, 1], -1)[None]
  c = ((y0 > y) != (y1 > y)) & (
    x < (x1 - x0) * (y - y0) / (y1 - y0 + 1e-15) + x0
  )
  return c.sum(1) % 2 == 1


def group_gaps(alpha, t, dy, dxm):
  sp = strip_poly(alpha, t, dy)
  A_, B_ = sp, np.roll(sp, -1, axis=0)
  M = MP.copy()
  M[:, 0] += dxm
  sel = grp != "far"
  Ms, gs = M[sel], grp[sel]
  d = seg_dist(Ms, A_, B_)
  d[inside(Ms, sp)] *= -1
  # strip vertices inside the mount polygon (their depth -> nearest group)
  ins = inside(sp, M)
  out = {}
  for gname in GROUPS:
    m = gs == gname
    out[gname] = float(d[m].min()) if m.any() else 99.0
  if ins.any():
    Pin = sp[ins]
    MA, MB = M[sel], np.roll(M, -1, axis=0)[sel]
    AB = MB - MA
    L2 = (AB**2).sum(1) + 1e-12
    AP = Pin[:, None, :] - MA[None]
    tt = np.clip((AP * AB[None]).sum(2) / L2[None], 0, 1)
    C = MA[None] + tt[..., None] * AB[None]
    dd = np.sqrt(((Pin[:, None, :] - C) ** 2).sum(2))
    j = dd.argmin(1)
    for k, jj in enumerate(j):
      gname = gs[jj]
      if gname in out:
        out[gname] = min(out[gname], -float(dd[k, jj]))
  return out


nom = group_gaps(45.0, 1.0, 0.0, 0.0)
log("  nominal section gaps: %s" % {k: round(v, 3) for k, v in nom.items()})
NMC = int(os.environ.get("D_MC", "1500"))
rng = random.Random(20261204)
LADDER = PRM["COUPON_VARIANTS"]


C45 = math.sqrt(0.5)


def sample(measured):
  if measured:
    alpha = 45.0 + rng.uniform(-0.5, 0.5)  # rebuilt at the measured angle
  else:
    alpha = rng.uniform(43.0, 47.0)
  t = rng.uniform(0.9, 1.1)
  if measured:  # the handle version is known; tape thickness scatters
    dy = rng.uniform(-0.25, 0.25) if rng.random() < 0.5 else 0.0
  else:  # unknown handle version: 50 % glued (strip 1 mm lower)
    dy = -1.0 if rng.random() < 0.5 else 0.0
  dx_hole = rng.uniform(-0.3, 0.3)
  shrink = 0.25 + rng.uniform(-0.1, 0.1)
  nut = rng.uniform(5.32, 5.5)  # DIN 562 s tolerance
  float_x = (PRM["NUT_POCKET_X"] - shrink - nut) / 2
  err = {k: rng.uniform(-0.15, 0.15) for k in GROUPS}
  return alpha, t, dy, dx_hole, float_x, err


def evaluate(alpha, t, dy, dx_hole, float_x, err, v):
  """Install: slide on (needs play >= 0.10), push outwards until the ribs
  seat, then the screw must reach the nut. v = coupon rib variant."""
  shift = v - c_rib0  # rib crest moves away by shift
  g0 = group_gaps(alpha, t, dy, 0.0)
  rib = min(g0["rib1"] - err["rib1"], g0["rib2"] - err["rib2"]) + shift
  play = rib + (g0["jaw"] - err["jaw"])
  dx_seat = -rib / C45
  g1 = group_gaps(alpha, t, dy, dx_seat)
  r1 = g1["rib1"] - err["rib1"] + shift
  r2 = g1["rib2"] - err["rib2"] + shift
  rigid = min(g1[k] - err[k] for k in ("wedge", "jaw", "bridge"))
  aligns = abs(dx_seat - dx_hole) <= float_x
  return {
    "play": play,
    "slides": play >= 0.10,
    "rigid": rigid,
    "aligns": aligns,
    "second_rib_gap": max(r1, r2),
    "seated_rib_gap": min(r1, r2),
    "dx_seat": dx_seat,
  }


scen = {}
for sname, measured, ladder in (
  ("S1 unmeasured, nominal build", False, False),
  ("S2 angle measured (+-0.5 deg)", True, False),
  ("S3 angle measured + coupon variant", True, True),
):
  cnt = {"slides": 0, "rigid": 0, "aligns": 0, "success": 0}
  worst = (99.0, None)
  plays, r2s, dxs, chosen = [], [], [], {}
  for _ in range(NMC):
    a_, t_, dy_, dxh, fx, err = sample(measured)
    if ladder:
      g0 = group_gaps(a_, t_, dy_, 0.0)
      play0 = (
        min(g0["rib1"] - err["rib1"], g0["rib2"] - err["rib2"])
        + g0["jaw"]
        - err["jaw"]
      )
      v = LADDER[-1]
      for cand in sorted(LADDER):  # tightest that slides on
        if play0 + cand - c_rib0 >= 0.10:
          v = cand
          break
      chosen[v] = chosen.get(v, 0) + 1
    else:
      v = c_rib0
    e = evaluate(a_, t_, dy_, dxh, fx, err, v)
    ok_r = e["rigid"] >= 0.05
    cnt["slides"] += e["slides"]
    cnt["rigid"] += ok_r
    cnt["aligns"] += e["aligns"]
    cnt["success"] += e["slides"] and ok_r and e["aligns"]
    plays.append(e["play"])
    r2s.append(e["second_rib_gap"])
    dxs.append(e["dx_seat"])
    if e["slides"] and e["rigid"] < worst[0]:
      worst = (
        e["rigid"],
        dict(alpha=round(a_, 2), t=round(t_, 3), dy=round(dy_, 3), v=v),
      )
  plays, r2s, dxs = np.array(plays), np.array(r2s), np.array(dxs)
  scen[sname] = {
    "n": NMC,
    "slides_on_pct": round(100 * cnt["slides"] / NMC, 1),
    "rigid_clear_pct": round(100 * cnt["rigid"] / NMC, 1),
    "screw_reaches_nut_pct": round(100 * cnt["aligns"] / NMC, 1),
    "success_pct": round(100 * cnt["success"] / NMC, 1),
    "worst_rigid_gap_when_installed": round(worst[0], 3),
    "worst_case": worst[1],
    "slot_play_p05_p50_p95": [
      round(float(np.percentile(plays, q)), 3) for q in (5, 50, 95)
    ],
    "second_rib_gap_p50_p95_max": [
      round(float(np.percentile(r2s, 50)), 3),
      round(float(np.percentile(r2s, 95)), 3),
      round(float(r2s.max()), 3),
    ],
    "dx_seat_min_max": [round(float(dxs.min()), 3), round(float(dxs.max()), 3)],
    "coupon_choice": {("%+.2f" % k): n_ for k, n_ in sorted(chosen.items())},
  }
  log("  %s: %s" % (sname, json.dumps(scen[sname])))
RES["tolerance_mc"] = {
  "nominal": nom,
  "scenarios": scen,
  "procedure": "slide on laterally (needs slot play >= 0.10 mm after printed "
  "errors), push the mount outwards until the ribs seat on the flange, the "
  "screw must then reach the floating nut (+-float_x); success = slides on "
  "AND wedge/jaw/bridge gaps >= 0.05 mm AND the screw reaches the nut",
}

with open(os.path.join(OUT, "check_D.json"), "w") as f:
  json.dump(RES, f, indent=1, default=str)
with open(os.path.join(OUT, "check_D.txt"), "w") as f:
  f.write("\n".join(LINES) + "\n")
