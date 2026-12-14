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
"""Overlap of the simulated gizmo / door collision shapes with the STEP door.

Run: freecad.cmd research/door_gizmo/cad/scripts/09_sim_gizmo_overlap.py
Shapes from models/printer/3d_printer.sdf (door_link, mm). Prints the
intersection volumes with the real pane, strip and frame bodies and writes
cad/work/sim_overlap.json.
"""

import json
import math
import os

import FreeCAD
import Part

V = FreeCAD.Vector
HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.join(os.path.dirname(HERE), "work")
PARTS = os.path.join(WORK, "parts")


def load(key):
  s = Part.Shape()
  s.read(os.path.join(PARTS, key + ".brep"))
  return s


def box(c, size):
  return Part.makeBox(
    size[0],
    size[1],
    size[2],
    V(c[0] - size[0] / 2, c[1] - size[1] / 2, c[2] - size[2] / 2),
  )


def xcyl(cx, y, z, r, length):
  return Part.makeCylinder(r, length, V(cx - length / 2, y, z), V(1, 0, 0))


sim = {}
for z in (115.0, 235.0):
  tag = "top" if z > 175 else "bottom"
  sim["mount_" + tag] = box((-350.0, 12.75, z), (16.0, 18.5, 16.0))
  sim["arm_" + tag] = xcyl(-399.0, 16.0, z, 6.0, 110.0)
  sim["corner_" + tag] = Part.makeSphere(8.0, V(-454.0, 16.0, z))
bar = box((0, 0, 0), (40.0, 16.0, 100.0))
bar.rotate(V(0, 0, 0), V(0, 0, 1), math.degrees(1.095))
bar.translate(V(-454.0, 16.0, 175.0))
sim["turning_bar"] = bar
sim["door_pane_col"] = box((-174.0, 5.0, 20.0), (360.0, 5.0, 460.0))

strip = load("handle_strip")
real = {
  "pane": load("pane"),
  "strip_sheet": strip.Solids[0],
  "profile_front_right": load("profile_front_right"),
  "magnet_holder_top": load("magnet_holder_top"),
  "seal_side_free_edge": load("seal_side_free_edge"),
}
res = {}
for sk, ss in sim.items():
  for rk, rs in real.items():
    if not ss.BoundBox.intersect(rs.BoundBox):
      continue
    v = ss.common(rs).Volume
    d = ss.distToShape(rs)[0]
    res["%s|%s" % (sk, rk)] = {
      "overlap_mm3": round(v, 1),
      "min_dist_mm": round(d, 2),
    }
    print("%-16s %-22s overlap %8.1f mm3  dist %.2f" % (sk, rk, v, d))
# Sim pane collision vs real pane.
p = real["pane"]
c = sim["door_pane_col"]
res["pane_col_vs_real"] = {
  "sim_box_dl": [
    round(v, 2)
    for v in (
      c.BoundBox.XMin,
      c.BoundBox.YMin,
      c.BoundBox.ZMin,
      c.BoundBox.XMax,
      c.BoundBox.YMax,
      c.BoundBox.ZMax,
    )
  ],
  "real_pane_dl": [
    round(v, 3)
    for v in (
      p.BoundBox.XMin,
      p.BoundBox.YMin,
      p.BoundBox.ZMin,
      p.BoundBox.XMax,
      p.BoundBox.YMax,
      p.BoundBox.ZMax,
    )
  ],
  "common_mm3": round(c.common(p).Volume, 1),
  "sim_minus_real_mm3": round(c.cut(p).Volume, 1),
  "real_minus_sim_mm3": round(p.cut(c).Volume, 1),
}
print(res["pane_col_vs_real"])
# Where the frame profile reaches its max y (front ridge).
prof = real["profile_front_right"]
for f in prof.Faces:
  if f.BoundBox.YMax > 2.3:
    b = f.BoundBox
    print(
      "profile face y max %.3f at x[%.2f,%.2f] z[%.2f,%.2f] %s"
      % (b.YMax, b.XMin, b.XMax, b.ZMin, b.ZMax, type(f.Surface).__name__)
    )
json.dump(res, open(os.path.join(WORK, "sim_overlap.json"), "w"), indent=1)
