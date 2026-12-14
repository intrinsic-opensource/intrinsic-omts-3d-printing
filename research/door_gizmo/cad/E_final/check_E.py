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
"""Checks of design E against the Core One STEP (glued handle), headless.

Run (after build_E.py):  cd research/door_gizmo/cad/E_final &&
  ../../safe_run.sh freecad.cmd check_E.py
Inputs: ../reference/door_handle_region.step (the strip and its tape pads are
moved 1 mm in, -y, for the glued stack), ../work/parts/*.brep (extra frame
bodies), out/E_assembly.step; scalars from out/build_E.json.
  1. door closed: interference and minimum distances;
  2. designed gaps;
  3. door swept 0..130 deg about the real pin (4.446, 3.276);
  4. sim gripper (body + finger boxes) over 0..130 deg and at the entry;
  5. threading E1 down onto the strip from above the door's top edge.
Writes out/check_E.json and out/check_E.txt.
"""

import glob
import json
import math
import os

import FreeCAD
import Import
import Part

if getattr(FreeCAD, "_e_checked", False):  # freecad.cmd runs files twice
  raise SystemExit(0)
FreeCAD._e_checked = True
V = FreeCAD.Vector
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
REF = os.path.join(HERE, "..", "reference", "door_handle_region.step")
PARTS = os.path.join(HERE, "..", "work", "parts")
BJ = json.load(open(os.path.join(OUT, "build_E.json")))
PRM = BJ["params"]
XB, YB, ZB = BJ["bar_centre"]
L_BAR = BJ["bar_length"]
PIN = tuple(PRM["HINGE"])
LINES, RES = [], {}


def log(s):
  print(s, flush=True)
  LINES.append(s)


def load_step(path):
  doc = FreeCAD.newDocument("d%d" % len(FreeCAD.listDocuments()))
  Import.insert(path, doc.Name)
  return {
    o.Label: o.Shape.copy()
    for o in doc.Objects
    if o.TypeId == "Part::Feature" and o.Shape.Solids
  }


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


ref = load_step(REF)
ref.pop("door_handle_region", None)
for k in list(ref):  # glued stack: the strip and the tape sit 1 mm further in
  if k.startswith(("handle_strip", "handle_adhesive")):
    ref[k].translate(V(0, PRM["STACK_DY"], 0))
giz = load_step(os.path.join(OUT, "E_assembly.step"))
DOOR = (
  "door_pane",
  "handle_strip",
  "handle_adhesive",
  "hinge_door_half",
  "hinge_screw_1",
  "hinge_screw_2",
  "hinge_screw_3",
  "hinge_screw_4",
)


def is_door(k):
  return k.startswith(DOOR)


def mind(a, b):
  return a.distToShape(b)[0]


# rev 3: felt on the pane; E1 on the strip (cap on the strip's top end, rib
# on the flange) and the two pimples press into the flange (designed
# interference, reported in section 2)
CONTACT_OK = {("felt_pad", "door_pane"), ("E1_mount", "handle_strip_sheet_1mm")}
OVERLAP_OK = {("E1_mount", "handle_strip_sheet_1mm")}
PIMS = Part.Shape()
PIMS.read(os.path.join(OUT, "work_pimples.brep"))

log("== 1. door closed (glued stack)")
bad, rows = 0.0, []
for gk, gs in giz.items():
  best = (1e9, "")
  for rk, rs in ref.items():
    if bbgap(gs.BoundBox, rs.BoundBox) > 30:
      continue
    d = mind(gs, rs)
    v = gs.common(rs).Volume if d < 1e-6 else 0.0
    if v > 1e-4:
      tag = "designed" if (gk, rk) in OVERLAP_OK else "INTERFERENCE"
      log("  %s %s x %s: %.3f mm3" % (tag, gk, rk, v))
      if (gk, rk) not in OVERLAP_OK:
        bad += v
    if (
      d < best[0] and (gk, rk) not in CONTACT_OK and (gk, rk) not in OVERLAP_OK
    ):
      best = (d, rk)
  if best[0] < 1e9:
    rows.append([gk, round(best[0], 3), best[1][:40]])
    log(
      "  %-24s nearest non-designed body %7.3f [%s]"
      % (gk, best[0], best[1][:40])
    )
log("  unintended interference volume: %.4f mm3" % bad)
RES["closed_unintended_interference_mm3"] = bad
RES["closed_nearest"] = rows

import traceback  # noqa: E402

try:
  log("== 2. designed gaps (mm)")
  strip, pane = ref["handle_strip_sheet_1mm"], ref["door_pane"]
  e1 = giz["E1_mount"]

  # E1 without the pimples (each capsule grown 0.05 mm)
  # rev 5: the pimples' zones (an oriented box from the wall face into the
  # channel, round each pimple), instead of an offset of the filleted shape
  def _pzone(sl):
    bb = sl.BoundBox
    s0p = PRM["PIMPLE_S"]
    bx = Part.makeBox(
      5.0, 1.6, bb.ZLength + 0.4, V(s0p - 2.5, 3.4 + 0.02 - 1.6, bb.ZMin - 0.2)
    )
    bx.rotate(V(0, 0, 0), V(0, 0, 1), 45.0)
    bx.translate(V(PRM["B"][0], PRM["B"][1] + PRM["STACK_DY"], 0))
    return bx

  grown = Part.makeCompound([_pzone(sl) for sl in PIMS.Solids])
  e1n = e1.cut(grown)
  ZS = PRM["STRIP_TOP_Z"]
  gaps = {
    "E1 without pimples to strip, z < strip top - 0.5 (min clearance)": mind(
      e1n.common(Part.makeBox(400, 200, ZS - 0.5 - 50, V(-600, -50, 50))), strip
    ),
    "E1 without pimples x strip overlap volume (mm3, want 0)": e1n.common(
      strip
    ).Volume,
    "pimples x strip overlap volume (mm3, designed)": PIMS.common(strip).Volume,
    "E1 to pane (no contact by design)": mind(e1, pane),
    "felt pad to pane (designed contact)": mind(giz["felt_pad"], pane),
    "bar to E1: hinge gap at the core (min, facet corners)": mind(
      giz["E2_bar"], e1
    ),
    "bar to strip": mind(giz["E2_bar"], strip),
    "E1 to the frame (closed)": min(
      mind(e1, s_)
      for n_, s_ in ref.items()
      if not is_door(n_) and bbgap(e1.BoundBox, s_.BoundBox) < 15
    ),
  }
  B = (PRM["B"][0], PRM["B"][1] + PRM["STACK_DY"])
  c45 = math.sqrt(0.5)

  def sn(s, n):
    return (B[0] + c45 * (s - n), B[1] + c45 * (s + n))

  for lab, (s_, n_) in (
    ("wedge face (s 6)", (6.0, PRM["N_WEDGE"])),
    ("rib crest (s %g)" % PRM["RIB_S"], (PRM["RIB_S"], PRM["RIB_CREST_N"])),
    ("outer wall inner face (s 20)", (20.0, 3.4)),
    ("bridge face", (PRM["S_TIP"] + PRM["GAP_TIP"], 2.5)),
  ):
    p = Part.Vertex(V(*sn(s_, n_), 150.0))
    gaps["%s to the flange" % lab] = mind(p, strip)
  for deg in (150.0, 165.0, 172.0):
    t = math.radians(deg)
    p = Part.Vertex(
      V(B[0] + 3.4 * math.cos(t), B[1] + 3.4 * math.sin(t), 150.0)
    )
    gaps["lip inner face (%g deg) to the U-bend" % deg] = mind(p, strip)
  # cap seat: strip top face area under the cap
  slab = strip.common(Part.makeBox(400, 100, 0.3, V(-600, -50, ZS - 0.3)))
  capfoot = e1.common(Part.makeBox(400, 100, 0.5, V(-600, -50, ZS + 0.01)))
  capfoot.translate(V(0, 0, -0.5))
  seat = slab.common(capfoot)
  gaps["cap seat: strip top-end area under the cap (mm2)"] = seat.Volume / 0.3
  gaps["cap underside to strip top (z gap)"] = mind(
    e1.common(Part.makeBox(400, 100, 3, V(-600, -50, ZS))), strip
  )
  gaps["E1 top to the frame above the door (closed)"] = min(
    mind(e1.common(Part.makeBox(400, 100, 20, V(-600, -50, ZS - 10))), s_)
    for n_, s_ in ref.items()
    if not is_door(n_) and bbgap(e1.BoundBox, s_.BoundBox) < 15
  )
  # G: the marker plate's clearances (door closed)
  PL = BJ.get("plate")
  if PL:
    plate_box = Part.makeBox(
      PL["x"][1] - PL["x"][0],
      1.0,
      PL["z"][1] - PL["z"][0],
      V(PL["x"][0], PL["y"][0], PL["z"][0]),
    )
    gaps["marker plate to the pane (y)"] = mind(plate_box, pane)
    gaps["marker plate to the frame (closed)"] = min(
      (mind(plate_box, s_) for n_, s_ in ref.items() if not is_door(n_)),
      default=99.0,
    )
  r_sw = math.hypot(PRM["BAR_W"] / 2, PRM["BAR_T"] / 2)
  sweep = Part.makeCylinder(r_sw, L_BAR, V(XB, YB, ZB - L_BAR / 2))
  za_, zb_ = BJ["z_arm_inner"]
  pins_zone = Part.makeCylinder(
    PRM["ROOT_R"] + 0.3, zb_ - za_ + 0.2, V(XB, YB, za_ - 0.1)
  )
  e1_np = e1.cut(pins_zone)
  gaps["bar swept volume (any yaw) to E1 without the core"] = mind(sweep, e1_np)
  gaps["bar to E1 without the core (bar end to arm face)"] = mind(
    giz["E2_bar"], e1_np
  )
  for k, v in gaps.items():
    log("  %-70s %7.3f" % (k, v))
  RES["gaps"] = {k: round(v, 3) for k, v in gaps.items()}


except Exception:  # noqa: BLE001
  log(traceback.format_exc())
  raise
log("== 3. swing 0..130 deg about the real pin")
fixed = {k: v for k, v in ref.items() if not is_door(k)}
if os.path.isdir(PARTS):
  for p in sorted(glob.glob(os.path.join(PARTS, "*.brep"))):
    k = os.path.basename(p)[:-5]
    if k.startswith(("pane", "handle_strip", "hinge_outer", "door_screw_")):
      continue
    s = Part.Shape()
    s.read(p)
    fixed["parts/" + k] = s
moving = Part.makeCompound(
  [v for k, v in giz.items() if k != "E2_bar"] + [sweep]
)
swing, overall = [], (1e9, None, None)
for th in (0.0, 0.25, 0.5, 1, 2, 3, 5, 10, 20, 45, 90, 130):
  c = moving.copy()
  c.rotate(V(PIN[0], PIN[1], 0), V(0, 0, 1), -th)
  best = (1e9, None)
  for fk, fs in fixed.items():
    if bbgap(c.BoundBox, fs.BoundBox) >= best[0]:
      continue
    d = c.distToShape(fs)[0]
    if d < best[0]:
      best = (d, fk)
  swing.append([th, round(best[0], 3), str(best[1])[:40]])
  overall = min(overall, (best[0], th, best[1]), key=lambda t: t[0])
  log("  %6.2f deg  min %8.3f [%s]" % (th, best[0], str(best[1])[:40]))
log("  overall minimum %.3f mm at %s deg against %s" % overall)
RES["swing"] = swing
RES["swing_min"] = list(overall)

log("== 4. sim gripper")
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


def pbox(x, y, z):
  return Part.makeBox(
    x[1] - x[0], y[1] - y[0], z[1] - z[0], V(x[0], y[0], z[0])
  )


def gripper(theta, grip, half_open, lat=0.0):
  ax, ay = approach(theta, grip)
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


def gdist(gr, s, cut=80.0):
  best = cut
  for b in gr.Solids:
    if bbgap(b.BoundBox, s.BoundBox) >= best:
      continue
    best = min(best, b.distToShape(s)[0])
  return best


def rot(s, th):
  c = s.copy()
  c.rotate(V(PIN[0], PIN[1], 0), V(0, 0, 1), -th)
  return c


grip = (XB, YB, ZB)
mount = Part.makeCompound([v for k, v in giz.items() if k != "E2_bar"])
door_b = [v for k, v in ref.items() if is_door(k)]
grows = []
for th in range(0, 131, 5):
  gr = rot(gripper(th, grip, PRM["BAR_T"] / 2), th)
  row = [
    th,
    round(gdist(gr, rot(e1_np, th)), 2),
    round(gdist(gr, rot(plate_box, th)), 2) if PL else None,
    round(min(gdist(gr, rot(s, th)) for s in door_b), 2),
    round(min(gdist(gr, s) for s in fixed.values()), 2),
  ]
  grows.append(row)
  log(
    "  %3d deg  E1+arms (core inside the bar excluded) %6.2f  plate %s"
    "  door %6.2f  frame %6.2f" % tuple(row)
  )
RES["gripper_swing [deg, E1, plate, door, frame]"] = grows
entry = []
for lat in (-10, -5, 0, 5, 10):
  for dz in (-28, -12, 0, 12, 28):
    gr = gripper(0.0, (grip[0], grip[1], grip[2] + dz), 45.5, lat)
    entry.append([lat, dz, round(gdist(gr, e1_np), 2)])
log("  entry, fingers open (lat, dz, gap to E1): %s" % entry)
RES["gripper_entry"] = entry

log("== 5. threading E1 down from above the door top (door closed)")
fr = [v for k, v in ref.items() if not is_door(k)]
thr = []
for dz in (170.0, 100.0, 50.0, 20.0, 10.0, 5.0, 2.0, 0.5, 0.0):
  m = e1n.copy()
  m.translate(V(0, 0, dz))
  mp = PIMS.copy()
  mp.translate(V(0, 0, dz))
  frame_gap = min(
    (m.distToShape(f)[0] for f in fr if bbgap(m.BoundBox, f.BoundBox) < 10),
    default=99.0,
  )
  row = [
    dz,
    round(m.common(strip).Volume, 4),
    round(m.distToShape(pane)[0], 3),
    round(frame_gap, 3),
    round(mp.common(strip).Volume, 3),
  ]
  thr.append(row)
  log(
    "  raised %6.1f: E1(no pimples) x strip %.4f mm3, to pane %.3f, "
    "to frame %.3f, pimples x strip %.3f mm3" % tuple(row)
  )
RES["threading [dz, overlap, pane, frame, pimple overlap]"] = thr

json.dump(
  RES, open(os.path.join(OUT, "check_E.json"), "w"), indent=1, default=str
)
open(os.path.join(OUT, "check_E.txt"), "w").write("\n".join(LINES) + "\n")
