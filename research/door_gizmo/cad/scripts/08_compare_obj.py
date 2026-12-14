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
"""Compare the repo's models/printer/door.obj with the STEP door bodies.

Run: freecad.cmd research/door_gizmo/cad/scripts/08_compare_obj.py
door.obj (metres) is mapped to door_link mm as 1000 * v + (-174, -205, -214)
(the SDF's door_visual pose). Mesh -> STEP: distance of every mesh vertex
to the nearest STEP door body (pane, strip sheet, pads, hinge halves).
STEP -> mesh: STEP surface samples (fine tessellation) to the nearest mesh
triangle (point-to-triangle distance). Writes
cad/work/obj_compare.json.
"""

import json
import os

import FreeCAD
import MeshPart
import numpy as np
import Part
from scipy.spatial import cKDTree

V = FreeCAD.Vector
HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)
WORK = os.path.join(CAD, "work")
PARTS = os.path.join(WORK, "parts")
REPO = os.path.abspath(os.path.join(CAD, "..", "..", ".."))
OBJ = os.path.join(REPO, "models", "printer", "door.obj")


def load(key):
  s = Part.Shape()
  s.read(os.path.join(PARTS, key + ".brep"))
  return s


strip = load("handle_strip")
bodies = {
  "pane": load("pane"),
  "strip_sheet": strip.Solids[0],
  "pad_top": strip.Solids[1],
  "pad_bottom": strip.Solids[2],
  "hinge_inner_top": load("hinge_inner_top"),
  "hinge_outer_top": load("hinge_outer_top"),
  "hinge_outer_bottom": load("hinge_outer_bottom"),
  "hinge_inner_bottom": load("hinge_inner_bottom"),
}

verts = []
for line in open(OBJ):
  if line.startswith("v "):
    verts.append([float(t) for t in line.split()[1:4]])
P = np.array(verts) * 1000.0 + np.array([-174.0, -205.0, -214.0])
print("door.obj vertices", len(P), "bbox", P.min(0).round(3), P.max(0).round(3))

# Mesh -> STEP.
comp = Part.makeCompound(list(bodies.values()))
d_m2s = np.zeros(len(P))
which = []
for i, p in enumerate(P):
  v = Part.Vertex(V(*p))
  best = (1e9, None)
  for k, b in bodies.items():
    bb = FreeCAD.BoundBox(b.BoundBox)
    bb.enlarge(2.0)
    if not bb.isInside(V(*p)):
      continue
    d = v.distToShape(b)[0]
    if d < best[0]:
      best = (d, k)
  if best[1] is None:
    best = (v.distToShape(comp)[0], "none")
  d_m2s[i] = best[0]
  which.append(best[1])
print(
  "mesh->STEP max %.4f mm, mean %.4f, p99 %.4f"
  % (d_m2s.max(), d_m2s.mean(), np.percentile(d_m2s, 99))
)

# STEP -> mesh: true point-to-triangle distance from dense STEP surface
# samples (fine tessellation vertices, which sit on the B-rep surfaces) to
# the mesh's triangles.
F = []
for line in open(OBJ):
  if line.startswith("f "):
    F.append([int(t.split("/")[0]) - 1 for t in line.split()[1:4]])
F = np.array(F)
A, B, C = P[F[:, 0]], P[F[:, 1]], P[F[:, 2]]
cent = (A + B + C) / 3.0
rad = np.max(
  np.stack([np.linalg.norm(X - cent, axis=1) for X in (A, B, C)]), axis=0
)
# Small triangles are found through a KD-tree on their centroids; the few
# large ones (flat faces) are always tested.
SMALL = 5.0
small = np.where(rad < SMALL)[0]
large = np.where(rad >= SMALL)[0]
ctree = cKDTree(cent[small])
print("triangles", len(F), "large", len(large))


def pt_tri(p, a, b, c):
  """Distance from point p to triangles (a, b, c) (Ericson's method)."""
  ab, ac, ap = b - a, c - a, p - a
  d1, d2 = (ab * ap).sum(1), (ac * ap).sum(1)
  bp = p - b
  d3, d4 = (ab * bp).sum(1), (ac * bp).sum(1)
  cp = p - c
  d5, d6 = (ab * cp).sum(1), (ac * cp).sum(1)
  vc = d1 * d4 - d3 * d2
  vb = d5 * d2 - d1 * d6
  va = d3 * d6 - d5 * d4
  denom = va + vb + vc
  denom[denom == 0] = 1e-30
  v = vb / denom
  w = vc / denom
  q = a + ab * v[:, None] + ac * w[:, None]
  # Regions outside the face: clamp to edges/vertices.
  res = q.copy()
  m = (d1 <= 0) & (d2 <= 0)
  res[m] = a[m]
  m2 = (d3 >= 0) & (d4 <= d3)
  res[m2] = b[m2]
  m3 = (d6 >= 0) & (d5 <= d6)
  res[m3] = c[m3]
  m4 = (vc <= 0) & (d1 >= 0) & (d3 <= 0) & ~m & ~m2 & ~m3
  t = d1[m4] / np.where((d1 - d3)[m4] == 0, 1e-30, (d1 - d3)[m4])
  res[m4] = a[m4] + ab[m4] * t[:, None]
  m5 = (vb <= 0) & (d2 >= 0) & (d6 <= 0) & ~m & ~m2 & ~m3 & ~m4
  t = d2[m5] / np.where((d2 - d6)[m5] == 0, 1e-30, (d2 - d6)[m5])
  res[m5] = a[m5] + ac[m5] * t[:, None]
  m6 = (
    (va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0) & ~m & ~m2 & ~m3 & ~m4 & ~m5
  )
  t = (d4 - d3)[m6] / np.where(
    ((d4 - d3) + (d5 - d6))[m6] == 0, 1e-30, ((d4 - d3) + (d5 - d6))[m6]
  )
  res[m6] = b[m6] + (c[m6] - b[m6]) * t[:, None]
  return np.linalg.norm(res - p, axis=1)


s2m = {}
for k, b in bodies.items():
  m = MeshPart.meshFromShape(
    Shape=b, LinearDeflection=0.01, AngularDeflection=0.05, Relative=False
  )
  pts = np.array([[q.x, q.y, q.z] for q in m.Points])
  dd = np.empty(len(pts))
  for i, p in enumerate(pts):
    near = np.array(ctree.query_ball_point(p, r=SMALL + 1.0), dtype=int)
    idx = np.concatenate([small[near], large]).astype(int)
    dd[i] = pt_tri(p, A[idx], B[idx], C[idx]).min()
  j = int(dd.argmax())
  s2m[k] = {
    "n_points": len(pts),
    "max_mm": round(float(dd.max()), 4),
    "p99_mm": round(float(np.percentile(dd, 99)), 4),
    "worst_point_dl": [round(float(v), 2) for v in pts[j]],
  }
  print(k, s2m[k])

out = {
  "obj": "models/printer/door.obj",
  "transform": "door_link_mm = 1000 * obj_m + (-174, -205, -214)",
  "n_vertices": len(P),
  "mesh_to_step_max_mm": round(float(d_m2s.max()), 4),
  "mesh_to_step_mean_mm": round(float(d_m2s.mean()), 5),
  "mesh_vertices_per_body": {k: which.count(k) for k in set(which)},
  "step_to_mesh_surface": s2m,
}
json.dump(out, open(os.path.join(WORK, "obj_compare.json"), "w"), indent=1)
print(json.dumps(out, indent=1))
