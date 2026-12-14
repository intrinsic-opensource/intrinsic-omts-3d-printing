# Copyright 2026 Intrinsic Innovation LLC
# Licensed under the Apache License, Version 2.0.
"""Flexure blades at the travel stop: plane-strain section of one stage.

Run (from cad/D_final/fem): python3 -I scripts/run_blade.py
Geometry fem/geom/blade2d_{sharp,r1.0}.step (blade_geom.py): X = door x
(travel), Y = along the blades (0 stage face .. 46 bridge face); blades 1.0
thick, 22 wide (plane-strain thickness 22). The stage block bottom is moved
by u_X = 10.5 mm (the stop) without rotation, the bridge top is fixed.
Linear and geometrically nonlinear (NLGEOM) runs; two mesh sizes.
Argument ymode: "fixed" (stage held along the blades: full axial restraint,
upper bound), "free" (stage free along the blades: lower bound) or a number
= prescribed stage displacement along the blades (Y, from the head model).
Material PETG_Y: in-plane (door x, z) 1500 MPa, out of plane (door y, the
layer normal) 1200 MPa, nu 0.38.
"""

import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import femlib as fl  # noqa: E402
from frd import read_frd_fast  # noqa: E402

FEM = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
TRAVEL = float(os.environ.get("D_TRAVEL", "10.5"))
CORNERS = [(1, 0), (21, 0), (0, 46), (1, 46), (21, 46), (22, 46)]


def mesh2d(step, out, h):
  geo = out[:-4] + ".geo"
  L = [
    'SetFactory("OpenCASCADE");',
    'Merge "%s";' % step,
    "Mesh.CharacteristicLengthMax = 1.5;",
    "Mesh.ElementOrder = 2;",
    "Mesh.SecondOrderLinear = 1;",
    "Mesh.MshFileVersion = 2.2;",
    "Mesh.Algorithm = 6;",
  ]
  fid = 0
  for x0 in (-1.0, 20.0):
    for y0, y1, hh in (
      (-1.0, 47.0, h),
      (-1.0, 1.5, h / 2),
      (44.5, 47.0, h / 2),
    ):
      fid += 1
      L += [
        "Field[%d] = Box;" % fid,
        "Field[%d].VIn = %g;" % (fid, hh),
        "Field[%d].VOut = 1.5;" % fid,
        "Field[%d].XMin = %g; Field[%d].XMax = %g;" % (fid, x0, fid, x0 + 3),
        "Field[%d].YMin = %g; Field[%d].YMax = %g;" % (fid, y0, fid, y1),
        "Field[%d].ZMin = -1; Field[%d].ZMax = 1;" % (fid, fid),
        "Field[%d].Thickness = 1;" % fid,
      ]
  L += [
    "Field[7] = Min;",
    "Field[7].FieldsList = {1, 2, 3, 4, 5, 6};",
    "Background Field = 7;",
    "Mesh.CharacteristicLengthExtendFromBoundary = 0;",
  ]
  open(geo, "w").write("\n".join(L) + "\n")
  import subprocess

  r = subprocess.run(
    [fl.SAFE, fl.GMSH, geo, "-2", "-o", out],
    env=fl.ENV,
    capture_output=True,
    text=True,
  )
  assert os.path.exists(out), r.stderr[-1000:]
  ids, xyz, tri = [], [], []
  f = open(out)
  line = f.readline()
  while line:
    if line.startswith("$Nodes"):
      for _ in range(int(f.readline())):
        p = f.readline().split()
        ids.append(int(p[0]))
        xyz.append([float(v) for v in p[1:4]])
    elif line.startswith("$Elements"):
      for _ in range(int(f.readline())):
        p = f.readline().split()
        if p[1] == "9":
          tri.append([int(v) for v in p[3 + int(p[2]) :]])
    line = f.readline()
  ids, xyz, tri = np.array(ids), np.array(xyz), np.array(tri)
  pos = np.zeros(ids.max() + 1, int)
  pos[ids] = np.arange(len(ids))
  P = xyz[pos[tri]]
  a = np.cross(P[:, 1, :2] - P[:, 0, :2], P[:, 2, :2] - P[:, 0, :2])
  neg = a < 0
  t = tri[neg].copy()
  tri[neg] = t[:, [0, 2, 1, 5, 4, 3]]
  used = np.unique(tri)
  keep = np.isin(ids, used)
  return ids[keep], xyz[keep], tri


YMODE = sys.argv[1] if len(sys.argv) > 1 else "fixed"  # fixed | free | <uy>


def run(variant, h, nlgeom):
  tag = "%s_h%.3f_%s_y%s_d%.1f" % (
    variant,
    h,
    "nl" if nlgeom else "lin",
    YMODE,
    TRAVEL,
  )
  d = os.path.join(FEM, "runs", "blade", tag)
  os.makedirs(d, exist_ok=True)
  msh = os.path.join(FEM, "mesh", "blade2d_%s_h%.3f.msh" % (variant, h))
  ids, xyz, tri = mesh2d(
    os.path.join(FEM, "geom", "blade2d_%s.step" % variant), msh, h
  )
  X, Y = xyz[:, 0], xyz[:, 1]
  stage = ids[np.abs(Y + 4.0) < 1e-6]
  if YMODE == "free":  # keep the stage from rotating: tie its nodes in Y
    pass
  top = ids[np.abs(Y - 52.0) < 1e-6]
  L = (
    [
      "*NODE",
      fl.fmt_nodes(ids, xyz),
      "*ELEMENT,TYPE=CPE6,ELSET=E",
      fl.fmt_elems(np.arange(1, len(tri) + 1), tri),
      "*NSET,NSET=STAGE",
      fl.fmt_set(stage),
      "*NSET,NSET=TOP",
      fl.fmt_set(top),
      "*MATERIAL,NAME=PETG_Y",
      "*ELASTIC,TYPE=ENGINEERING CONSTANTS",
      "1500.,1500.,1200.,0.38,0.38,0.38,543.,435.,",
      "435.,293.",
      "*SOLID SECTION,ELSET=E,MATERIAL=PETG_Y",
      "22.",
      "*BOUNDARY",
      "TOP,1,2",
    ]
    + ([] if YMODE == "free" else ["STAGE,2,2"])
    + [
      ("*STEP,NLGEOM,INC=200" if nlgeom else "*STEP"),
      "*STATIC" + ("" if nlgeom else ",SOLVER=SPOOLES"),
      ("0.1,1.,1.e-5,0.25" if nlgeom else ""),
      "*BOUNDARY",
      "STAGE,1,1,%.4f" % TRAVEL,
    ]
    + (
      ["STAGE,2,2,%.4f" % float(YMODE)]
      if YMODE not in ("fixed", "free")
      else []
    )
    + [
      "*NODE FILE",
      "U",
      "*EL FILE",
      "S,E",
      "*NODE PRINT,NSET=STAGE,TOTALS=ONLY",
      "RF",
      "*END STEP",
    ]
  )
  L = [x for x in L if x != ""]
  open(os.path.join(d, "blade.inp"), "w").write("\n".join(L) + "\n")
  fl.run_ccx(d, "blade")
  st = read_frd_fast(os.path.join(d, "blade.frd"))[-1]
  eid, E = st["TOSTRAIN"]
  sid_, S = st["STRESS"]
  P = dict(zip(ids, xyz))
  pts = np.array([P[n] for n in eid])
  blade = (
    (
      ((pts[:, 0] >= -1e-6) & (pts[:, 0] <= 1 + 1e-6))
      | ((pts[:, 0] >= 21 - 1e-6) & (pts[:, 0] <= 22 + 1e-6))
    )
    & (pts[:, 1] >= -1e-6)
    & (pts[:, 1] <= 46 + 1e-6)
  )
  dc = np.min(
    [np.hypot(pts[:, 0] - a, pts[:, 1] - b) for a, b in CORNERS], axis=0
  )
  # in-plane principal strains (E: exx, eyy, ezz, exy, eyz, ezx; tensor shear)
  exx, eyy, exy = E[:, 0], E[:, 1], E[:, 3]
  c = 0.5 * (exx + eyy)
  rr = np.sqrt((0.5 * (exx - eyy)) ** 2 + exy**2)
  emax = np.maximum(np.abs(c + rr), np.abs(c - rr))
  sv = fl.vm(S)
  rf = None
  for line in open(os.path.join(d, "blade.dat")):
    p = line.split()
    if len(p) == 3:
      try:
        rf = [float(v) for v in p]
      except ValueError:
        pass
  out = {"tag": tag, "nodes": int(len(ids)), "elements": int(len(tri))}
  allpts = np.ones(len(E), bool)
  for key, m in (
    ("peak_anywhere", allpts),
    ("blades_all", blade),
    ("blades_>=0.5mm_from_root_corners", blade & (dc >= 0.5)),
    ("blades_>=1.0mm_from_root_corners", blade & (dc >= 1.0)),
  ):
    i = np.where(m)[0]
    j = i[np.argmax(emax[i])]
    k = i[np.argmax(sv[i])]
    out[key] = {
      "strain_max": round(float(emax[j]), 5),
      "at": [round(float(v), 2) for v in pts[j, :2]],
      "vm_MPa": round(float(sv[k]), 2),
    }
  out["stage_force_X_N(one stage, 2 blades)"] = round(rf[0], 3) if rf else None
  # mid-length strain (beam check: zero at mid-length, max at the roots)
  return out


res = []
HS = (0.10, 0.05) if YMODE == "fixed" else (0.10,)
for variant in ("sharp", "r1.0"):
  for h in HS:
    for nl in (False, True) if YMODE == "fixed" else (True,):
      r = run(variant, h, nl)
      print(json.dumps(r))
      res.append(r)
an = 3 * 1.0 * TRAVEL / 46.0**2
k_an = 2 * 12 * 1500 * (22 * 1.0**3 / 12) / 46.0**3
json.dump(
  {
    "analytic_guided_beam_strain": an,
    "analytic_k_one_stage_N_per_mm": k_an,
    "runs": res,
  },
  open(
    os.path.join(
      FEM, "runs", "blade", "blade_results_y%s_d%.1f.json" % (YMODE, TRAVEL)
    ),
    "w",
  ),
  indent=1,
)
print("analytic strain %.4f, k one stage %.3f N/mm" % (an, k_an))
