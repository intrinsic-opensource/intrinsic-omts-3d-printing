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
"""Measure the door from the STEP parts exported by 02_export_parts.py.

Run: freecad.cmd research/door_gizmo/cad/scripts/03_measure.py
All numbers are in the door_link frame, mm (see 02_export_parts.py).
Writes cad/work/measurements.json, cad/reference/handle_profile.json and
cad/work/sections.json (plan-section polylines for 05_plots.py).
"""

import json
import math
import os
import time

import FreeCAD
import Part

V = FreeCAD.Vector
HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)
WORK = os.path.join(CAD, "work")
PARTS = os.path.join(WORK, "parts")
REF = os.path.join(CAD, "reference")
os.makedirs(REF, exist_ok=True)
manifest = json.load(open(os.path.join(PARTS, "manifest.json")))


def load(key):
  s = Part.Shape()
  s.read(os.path.join(PARTS, key + ".brep"))
  return s


S = {k: load(k) for k in manifest}
strip_all = S["handle_strip"]
strip = strip_all.Solids[0]  # the bent sheet
pads = [strip_all.Solids[1], strip_all.Solids[2]]
out = {}

# ---------------------------------------------------------------- masses
DENS = {
  "pmma_pc": 1.20e-3,
  "steel": 7.85e-3,
  "pla_petg": 1.25e-3,
  "vhb_foam": 0.80e-3,
}  # g/mm3
door_bodies = {
  "pane": (S["pane"], "pmma_pc"),
  "handle_strip_sheet": (strip, "steel"),
  "adhesive_pad_top": (pads[0], "vhb_foam"),
  "adhesive_pad_bottom": (pads[1], "vhb_foam"),
  "hinge_outer_top (door half)": (S["hinge_outer_top"], "pla_petg"),
  "hinge_outer_bottom (door half)": (S["hinge_outer_bottom"], "pla_petg"),
}
for i in range(1, 5):
  door_bodies["hinge_screw_%d (M3x6 steel)" % i] = (
    S["door_screw_%d" % i],
    "steel",
  )
mass = {}
tot_m = 0.0
mom = V(0, 0, 0)
for k, (sh, mat) in door_bodies.items():
  vol = sum(s.Volume for s in sh.Solids)
  m = vol * DENS[mat]
  com = sh.Solids[0].CenterOfMass if len(sh.Solids) == 1 else sh.CenterOfMass
  mass[k] = {
    "volume_mm3": round(vol, 1),
    "material": mat,
    "density_g_cm3": DENS[mat] * 1e3,
    "mass_g": round(m, 1),
    "com_mm": [round(c, 2) for c in com],
  }
  tot_m += m
  mom = mom + com * m
com = mom * (1.0 / tot_m)
# Inertia about the COM (parallel-axis from each body's own COM tensor).
I = [[0.0] * 3 for _ in range(3)]
for k, (sh, mat) in door_bodies.items():
  for so in sh.Solids:
    rho = DENS[mat]
    M = so.MatrixOfInertia  # about the solid's COM, per unit density (mm^5)
    c = so.CenterOfMass - com
    d = [c.x, c.y, c.z]
    mm = so.Volume * rho
    for a in range(3):
      for b in range(3):
        I[a][b] += M.A[a * 4 + b] * rho + mm * (
          (sum(x * x for x in d) if a == b else 0.0) - d[a] * d[b]
        )
out["mass"] = {
  "bodies": mass,
  "total_g": round(tot_m, 1),
  "com_mm": [round(c, 2) for c in com],
  "inertia_about_com_kg_m2": [[round(v * 1e-9, 6) for v in r] for r in I],
}
print("door mass %.1f g, COM %s" % (tot_m, [round(c, 1) for c in com]))

# ------------------------------------------------------ strip profile (mid)
z_mid = 0.5 * (strip.BoundBox.ZMin + strip.BoundBox.ZMax)


def section_polylines(shape, z, step_deg=3.0):
  """Plan section of a shape at height z as closed polylines [(x, y)].

  Edges are walked in the wire's order (each edge oriented from
  OrderedVertexes[i] to OrderedVertexes[i + 1]); arcs get a point every
  step_deg degrees, lines only their end points.
  """
  res = []
  for w in shape.slice(V(0, 0, 1), z):
    verts = [v.Point for v in w.OrderedVertexes]
    pts = []
    for i, e in enumerate(w.OrderedEdges):
      if isinstance(e.Curve, Part.Line):
        ps = [e.Vertexes[0].Point, e.Vertexes[-1].Point]
      else:
        r = getattr(e.Curve, "Radius", 1.0)
        n = max(2, int(math.ceil(math.degrees(e.Length / r) / step_deg)) + 1)
        ps = e.discretize(n)
      if (ps[0] - verts[i]).Length > (ps[-1] - verts[i]).Length:
        ps = list(reversed(ps))
      for p in ps:
        q = (round(p.x, 4), round(p.y, 4))
        if (
          not pts
          or abs(q[0] - pts[-1][0]) > 1e-6
          or abs(q[1] - pts[-1][1]) > 1e-6
        ):
          pts.append(q)
    if len(pts) > 1 and pts[0] == pts[-1]:
      pts.pop()
    res.append(pts)
  return res


def section_edges(shape, z):
  edges = []
  for w in shape.slice(V(0, 0, 1), z):
    for e in w.OrderedEdges:
      a, b = e.Vertexes[0].Point, e.Vertexes[-1].Point
      d = {
        "type": type(e.Curve).__name__,
        "from": [round(a.x, 3), round(a.y, 3)],
        "to": [round(b.x, 3), round(b.y, 3)],
        "length": round(e.Length, 3),
      }
      if isinstance(e.Curve, Part.Circle):
        d["radius"] = round(e.Curve.Radius, 3)
        d["centre"] = [round(e.Curve.Center.x, 3), round(e.Curve.Center.y, 3)]
      edges.append(d)
  return edges


prof = {
  "description": (
    "Cross-section of Prusa Core One door handle strip ('Madlo plechove A6"
    " v56', product MADLO_HARD) at mid-height, measured from"
    " ~/Downloads/core_one_assembly.step with FreeCAD 1.1.4 (slice of the"
    " B-rep). Frame: repo door_link, mm (x_dl = -x_step - 174, y_dl ="
    " -y_step - 205, z_dl = z_step - 214); x from the hinge side (x=0) to the"
    " free edge (negative), y out of the pane towards the user, z up."
  ),
  "source": "measured-from-STEP",
  "z_mm": round(z_mid, 3),
  "strip_polyline_xy_mm": section_polylines(strip, z_mid, 2.0)[0],
  "strip_edges": section_edges(strip, z_mid),
  "pane_polyline_xy_mm": section_polylines(S["pane"], z_mid)[0],
  "notes": [
    "Closed polyline, arcs discretised at 2 deg; strip_edges gives the exact"
    " lines and arcs.",
    "The pane's outer face is y=5.0, inner face y=2.0, free edge x=-353.603.",
  ],
}
json.dump(prof, open(os.path.join(REF, "handle_profile.json"), "w"), indent=1)

# Strip features.
sb = strip.BoundBox
feat = {
  "sheet_volume_mm3": round(strip.Volume, 1),
  "sheet_area_mm2": round(strip.Area, 1),
  "bbox": [
    round(v, 3) for v in (sb.XMin, sb.YMin, sb.ZMin, sb.XMax, sb.YMax, sb.ZMax)
  ],
  "pads": [],
}
for p in pads:
  b = p.BoundBox
  common = p.common(S["pane"]).Volume
  feat["pads"].append(
    {
      "bbox": [
        round(v, 3) for v in (b.XMin, b.YMin, b.ZMin, b.XMax, b.YMax, b.ZMax)
      ],
      "volume_mm3": round(p.Volume, 2),
      "overlap_with_pane_mm3": round(common, 2),
      "area_on_leg_side_mm2": round(b.XLength * b.ZLength, 1),
    }
  )
# Leg/pane overlap area (where the leg's face y=2 meets the pane's inner face).
leg_face = [
  f
  for f in strip.Faces
  if isinstance(f.Surface, Part.Plane)
  and abs(f.BoundBox.YMin - 2.0) < 1e-3
  and abs(f.BoundBox.YMax - 2.0) < 1e-3
]
feat["leg_face_y2_area_mm2"] = round(sum(f.Area for f in leg_face), 1)
out["strip"] = feat

# ------------------------------------------------------------ clearances
door_keys = [
  "pane",
  "handle_strip",
  "hinge_outer_top",
  "hinge_outer_bottom",
  "door_screw_1",
  "door_screw_2",
  "door_screw_3",
  "door_screw_4",
]
fixed_keys = [k for k in S if k not in door_keys]


def dist(a, b):
  d, pairs, _ = a.distToShape(b)
  p, q = pairs[0]
  return d, [round(v, 3) for v in p], [round(v, 3) for v in q]


clear = []
for dk in door_keys:
  for fk in fixed_keys:
    a, b = S[dk], S[fk]
    bb = FreeCAD.BoundBox(a.BoundBox)
    bb.enlarge(20)
    if not bb.intersect(b.BoundBox):
      continue
    d, p, q = dist(a, b)
    ov = 0.0
    if d < 1e-6:
      ov = a.common(b).Volume
    clear.append(
      {
        "door_part": dk,
        "fixed_part": fk,
        "min_dist_mm": round(d, 3),
        "overlap_mm3": round(ov, 3),
        "p_door": p,
        "p_fixed": q,
      }
    )
clear.sort(key=lambda r: r["min_dist_mm"])
out["clearances_closed"] = clear
for r in clear[:40]:
  print(
    "%-20s %-28s d=%.3f ov=%.3f %s %s"
    % (
      r["door_part"],
      r["fixed_part"],
      r["min_dist_mm"],
      r["overlap_mm3"],
      r["p_door"],
      r["p_fixed"],
    )
  )

# --------------------------------------------------------- hinge axis/range
pin_c = V(4.446, 3.276, 0)
out["hinge"] = {}
door_rot = [S[k] for k in door_keys]
obst = [S[k] for k in fixed_keys]
base_ov = {}
for i, dsh in enumerate(door_rot):
  for j, fsh in enumerate(obst):
    if dsh.BoundBox.intersect(fsh.BoundBox):
      v = dsh.common(fsh).Volume
      if v > 1e-4:
        base_ov[(i, j)] = v
print(
  "baseline overlaps",
  {(door_keys[i], fixed_keys[j]): round(v, 3) for (i, j), v in base_ov.items()},
)


def rotated(dsh, theta):
  pl = FreeCAD.Placement(
    V(0, 0, 0), FreeCAD.Rotation(V(0, 0, 1), -theta), pin_c
  )
  r = dsh.copy()
  r.Placement = pl.multiply(r.Placement)
  return r


def hits(theta):
  """New contacts at door angle theta (pairs overlapping when closed are
  CAD interferences and are tracked separately)."""
  res = []
  for i, dsh in enumerate(door_rot):
    r = rotated(dsh, theta)
    for j, fsh in enumerate(obst):
      if (i, j) in base_ov or not r.BoundBox.intersect(fsh.BoundBox):
        continue
      v = r.common(fsh).Volume
      if v > 1e-3:
        res.append((door_keys[i], fixed_keys[j], round(v, 3)))
  return res


t0 = time.time()
first = None
for th in list(range(0, 200, 2)):
  h = hits(th)
  if h:
    first = th
    print("first new contact at", th, h)
    break
if first is not None:
  lo, hi = first - 2.0, float(first)
  while hi - lo > 0.05:
    mid = 0.5 * (lo + hi)
    if hits(mid):
      hi = mid
    else:
      lo = mid
  out["hinge"]["first_new_contact_deg"] = round(hi, 2)
  out["hinge"]["first_new_contact_parts"] = hits(hi + 0.05)
  out["hinge"]["contacts_at_first_plus_2deg"] = hits(hi + 2.0)
# Growth of the interferences that exist with the door closed.
growth = {}
for (i, j), v0 in base_ov.items():
  key = "%s|%s" % (door_keys[i], fixed_keys[j])
  growth[key] = []
  for th in (0, 5, 10, 20, 45, 90, 135, 180):
    r = rotated(door_rot[i], th)
    growth[key].append((th, round(r.common(obst[j]).Volume, 3)))
out["hinge"]["closed_interference_vs_angle_mm3"] = growth
print("growth", growth)
print("sweep took %.1f s" % (time.time() - t0))
out["hinge"]["axis_dl_mm"] = [4.446, 3.276]
out["hinge"]["baseline_overlaps_mm3"] = {
  "%s|%s" % (door_keys[i], fixed_keys[j]): round(v, 3)
  for (i, j), v in base_ov.items()
}

# ------------------------------------------- neighbours of the gizmo region
json.dump(out, open(os.path.join(WORK, "measurements.json"), "w"), indent=1)
print("wrote measurements.json")
