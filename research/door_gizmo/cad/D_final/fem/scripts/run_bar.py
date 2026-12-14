# Copyright 2026 Intrinsic Innovation LLC
# Licensed under the Apache License, Version 2.0.
"""D4 bar: linear static FEM (CalculiX).

Run (from cad/D_final/fem): python3 -I scripts/run_bar.py [h]
Bar 40 x 16 x 100 at (-454, 28, 146), yaw 0 here (40 along door x, 16 along
y). Printed standing on an end face: layer normal = bar axis (door z), so the
bar's bending stress acts ACROSS the layers.
Supports: each shoulder-hole wall (Ø6.40, 3 mm deep) is a rigid body whose
reference node sits at the bearing centre (z = +-55.6 from the bar centre)
and is pinned there (x, y, z at one end, x, y at the other): simply
supported on the two MR126 bearings through the clamped M5 screws.
Loads (gripper): finger patches 20 (z) x 32 (flat width) on the two grip
faces. Cases: pinch only (2 x 62 N), proof 45 N across the 16 mm thickness
(+ pinch), 45 N along the 40 mm width as friction (+ pinch), 30 N design.
"""

import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import femlib as fl  # noqa: E402
from frd import read_frd_fast  # noqa: E402

FEM = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
H = float(sys.argv[1]) if len(sys.argv) > 1 else 1.5
XB, YC, ZC = -454.0, 28.0, 146.0
msh = os.path.join(FEM, "mesh", "D4_h%.2f.msh" % H)
if not os.path.exists(msh):
  fl.gmsh_mesh(
    os.path.join(FEM, "geom", "D4_bar.step"), msh, H, log=msh[:-4] + ".log"
  )
M = fl.Mesh(msh)
x, y, z = M.xyz.T
fc, fn = M.fc, M.fn
hole = {}
for s in (1, -1):
  r = np.hypot(x - XB, y - YC)
  hole[s] = M.ids[
    (np.abs(r - 3.2) < 0.06)
    & (s * (z - ZC) > 47 - 1e-3)
    & (s * (z - ZC) < 50 + 1e-3)
  ]
print("nodes", len(M.ids), "hole nodes", {k: len(v) for k, v in hole.items()})


def patch(sign):
  m = (
    (np.abs(fc[:, 1] - (YC + sign * 8.0)) < 1e-3)
    & (np.abs(fn[:, 1] - sign) < 1e-3)
    & (np.abs(fc[:, 2] - ZC) <= 10)
    & (np.abs(fc[:, 0] - XB) <= 16)
  )
  return M.faces_where(m)[:2]


def loads(F_y, F_x, pinch=62.0):
  F = {}
  for sign in (1, -1):
    faces, A = patch(sign)
    t = np.zeros((len(A), 3))
    t[:, 1] = -sign * pinch / A.sum()  # pinch presses each face
    if sign == -1:  # the pushing finger
      t[:, 1] += F_y / A.sum()
    t[:, 0] += 0.5 * F_x / A.sum()  # friction on both faces
    for n, v in fl.consistent_loads(M.tets, faces, A, t).items():
      F[n] = F.get(n, 0) + v
  return F


CASES = [
  ("pinch", 0, 0),
  ("design_30_across", 30, 0),
  ("proof_45_across", 45, 0),
  ("proof_45_along_width", 0, 45),
]
d = os.path.join(FEM, "runs", "bar_h%.2f" % H)
os.makedirs(d, exist_ok=True)
L = [
  "*NODE",
  fl.fmt_nodes(M.ids, M.xyz),
  "%d,%.3f,%.3f,%.3f" % (900001, XB, YC, ZC + 55.6),
  "%d,%.3f,%.3f,%.3f" % (900002, XB, YC, ZC + 55.6),
  "%d,%.3f,%.3f,%.3f" % (900003, XB, YC, ZC - 55.6),
  "%d,%.3f,%.3f,%.3f" % (900004, XB, YC, ZC - 55.6),
  "*ELEMENT,TYPE=C3D10,ELSET=E",
  fl.fmt_elems(np.arange(1, len(M.tets) + 1), M.tets),
  "*NSET,NSET=H1",
  fl.fmt_set(hole[1]),
  "*NSET,NSET=H2",
  fl.fmt_set(hole[-1]),
  "*RIGID BODY,NSET=H1,REF NODE=900001,ROT NODE=900002",
  "*RIGID BODY,NSET=H2,REF NODE=900003,ROT NODE=900004",
  "*MATERIAL,NAME=PETG_Z",
  "*ELASTIC,TYPE=ENGINEERING CONSTANTS",
  "1500.,1500.,1200.,0.38,0.38,0.38,543.,435.,",
  "435.,293.",
  "*SOLID SECTION,ELSET=E,MATERIAL=PETG_Z",
  "*BOUNDARY",
  "900001,1,3",
  "900003,1,2",
  "900002,3,3",
  "900004,3,3",
]
for nm, fy, fx in CASES:
  L += [
    "*STEP",
    "*STATIC,SOLVER=ITERATIVE CHOLESKY",
    "*CLOAD,OP=NEW",
    fl.write_cloads(loads(fy, fx)),
    "*NODE FILE",
    "U",
    "*EL FILE",
    "S",
    "*END STEP",
  ]
open(os.path.join(d, "bar.inp"), "w").write("\n".join(L) + "\n")
fl.run_ccx(d, "bar")
st = read_frd_fast(os.path.join(d, "bar.frd"))
res = {}
cen = np.argmin(np.hypot(x - XB, y - YC) + np.abs(z - ZC))
for (nm, fy, fx), s in zip(CASES, st):
  _, S = s["STRESS"]
  _, U = s["DISP"]
  vm = fl.vm(S)
  pr = fl.principal(S)[:, 2]
  szz = S[:, 2]
  til = np.hypot(S[:, 4], S[:, 5])
  zi = np.sqrt((np.maximum(szz, 0) / 18) ** 2 + (til / (0.6 * 18)) ** 2)
  far = np.minimum(np.abs(np.abs(z - ZC) - 50), 99) > 4  # away from holes
  r = {}
  for key, m in (("all", np.ones(len(x), bool)), ("away_from_screw_ends", far)):
    i = np.where(m)[0]
    jv, js, jz = i[np.argmax(vm[i])], i[np.argmax(szz[i])], i[np.argmax(zi[i])]
    r[key] = {
      "vm": round(float(vm[jv]), 2),
      "vm_at": M.xyz[jv].round(1).tolist(),
      "s_axial_across_layers": round(float(szz[js]), 2),
      "s_axial_at": M.xyz[js].round(1).tolist(),
      "z_index": round(float(zi[jz]), 3),
      "SF_xy_40C": round(0.8 * 47 / vm[jv], 1),
      "SF_z_40C": round(0.8 / zi[jz], 1),
    }
  r["centre_disp_mm"] = U[cen].round(4).tolist()
  res[nm] = r
  print(nm, json.dumps(r))
json.dump(res, open(os.path.join(d, "bar_results.json"), "w"), indent=1)
