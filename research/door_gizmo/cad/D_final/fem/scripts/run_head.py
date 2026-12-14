# Copyright 2026 Intrinsic Innovation LLC
# Licensed under the Apache License, Version 2.0.
"""D3 head frame: linear static FEM (CalculiX), all load cases in one deck.

Run (from cad/D_final/fem):  python3 -I scripts/run_head.py [c|f]
  c = coarse mesh (3.0 global, 0.8 blades, 1.5 arm roots)
  f = fine mesh   (3.0 global, 0.8 blades, 0.6 arm roots: convergence of
      the arm-root / spine junction, the head's critical spot)
  env D_CASES=a,b limits the cases
Load path: bar force at (-454, 28, 146) -> half per corner into the three
crush ribs of each bearing pocket (radial F_x, F_y); F_z into one lip
(washer seat) -> stage -> two flexure blades -> bridge -> post/tab -> arm ->
spine. Radial F_x: the flexure carries 14.2 N to the stop (7.1 N per corner on
the stage), the rest (7.9 N per corner) goes into the stop tab (-x) or post
(+x) face directly (superposition of the stop contact).
Supports (the seat on D1): u_x = 0 on the two edge pads (y 11..14, 45..48,
z 76..216 at x -325), u_y = u_z = 0 on the two cone recesses; 6 x 49.2 N
magnet pull (+x) on the steel-disc pockets; proof cases add the two lock
screws (u_x = 0 on the counterbore seats).
Solved with NLGEOM (Newton on the true residual: guards against a bad
multithreaded SPOOLES solve, and the 10 mm blade travel is nonlinear).
Material: PETG transversely isotropic, layer normal = door y (printed on the
y 48 face): E_xy 1500, E_z 1200 MPa, nu 0.38, G_xy 543, G_xz 435 MPa.
"""

import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import femlib as fl  # noqa: E402

FEM = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
TAG = sys.argv[1] if len(sys.argv) > 1 else "c"
G = json.load(open(os.path.join(FEM, "geom", "geom_info.json")))
XB, YC, ZC = G["X_BAR"], G["Y_C"], G["Z_C"]
XI = G["X_I"]
LV = G["levels"]
R = G["CORNER_R"]
TR = G["TRAVEL"]
MAG_TOTAL = 295.0
W_HEAD = 4.0  # N, weight of the gizmo applied at the bar (conservative)

# ------------------------------------------------------------------ mesh
SIZES = {"c": (3.0, 0.8, 1.5), "f": (3.0, 0.8, 0.6)}
hmax, hbl, harm = SIZES[TAG]
msh = os.path.join(FEM, "mesh", "D3_%s.msh" % TAG)
if not os.path.exists(msh):
  f = []
  for s in (1, -1):
    z0, z1 = ZC + s * 68.5, ZC + s * 114.5
    for xa in (-465.6, -444.6):
      f.append(
        (xa, xa + 2.2, 25.4, 48.6, min(z0, z1) - 1, max(z0, z1) + 1, hbl)
      )
    za, zb = sorted((ZC + s * 47.5, ZC + s * 69.5))
    f.append((-341, -324, 10, 49, za, zb, harm))
  fl.gmsh_mesh(
    os.path.join(FEM, "geom", "D3_head.step"),
    msh,
    hmax,
    fields=f,
    log=msh[:-4] + ".log",
  )
M = fl.Mesh(msh)
xyz = M.xyz
print("mesh", TAG, len(M.ids), "nodes", len(M.tets), "tets")


def nodes_near(mask_fn):
  return M.ids[mask_fn(xyz)]


# --- support sets
x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
on_face = np.abs(x - XI) < 1e-3
pad = (
  on_face
  & (
    ((y >= 11 - 1e-3) & (y <= 14 + 1e-3))
    | ((y >= 45 - 1e-3) & (y <= 48 + 1e-3))
  )
  & (z >= 76 - 1e-3)
  & (z <= 216 + 1e-3)
)
PAD = M.ids[pad]
CONE = []
for yy, dz in G["CONES"]:
  r = np.hypot(y - yy, z - (ZC + dz))
  CONE.append(M.ids[(r < 3.6) & (x > XI - 3.0) & (x < XI + 1e-3) & ~on_face])
LOCK = []
xs0 = XI - G["SPINE_T"]
for yy, dz in G["LOCKS"]:
  r = np.hypot(y - yy, z - (ZC + dz))
  LOCK.append(M.ids[(np.abs(x - (xs0 + 3.3)) < 0.02) & (r > 1.65) & (r < 3.15)])
print(
  "pad",
  len(PAD),
  "cones",
  [len(c) for c in CONE],
  "locks",
  [len(c) for c in LOCK],
)

# --- magnet disc pockets: faces of the pockets (floor + wall), +x pull
mags = []
for dz in G["MAG_DZ"]:
  fm = (
    (M.fc[:, 0] < XI - 0.05)
    & (M.fc[:, 0] > XI - 3.05)
    & (np.hypot(M.fc[:, 1] - G["MAG_Y"], M.fc[:, 2] - (ZC + dz)) < 8.5)
  )
  faces, A, C, N = M.faces_where(fm)
  mags.append((faces, A))

# --- bearing crush ribs (per corner) and lips
RC = LV["FIT"]["brg_rib_crest_cad"] / 2
RIB_ANG = np.radians([90.0, 210.0, 330.0])
corner_z = {+1: ZC, -1: ZC}
ribs = {}
for s in (1, -1):
  zr = sorted((ZC + s * (LV["Z_BLK_IN"] + 0.6), ZC + s * LV["Z_BRG_TOP"]))
  lst = []
  for a in RIB_ANG:
    d = np.array([np.cos(a), np.sin(a)])
    # crest face of the rib: radial distance ~ RC along d, |tangential| <= 0.5
    rel = M.fc[:, :2] - [XB, YC]
    rad = rel @ d
    tan = rel @ np.array([-d[1], d[0]])
    fm = (
      (np.abs(rad - RC) < 0.05)
      & (np.abs(tan) <= 0.5 + 1e-3)
      & (M.fc[:, 2] > zr[0] - 1e-3)
      & (M.fc[:, 2] < zr[1] + 1e-3)
    )
    faces, A, C, N = M.faces_where(fm)
    lst.append((faces, A, d))
  ribs[s] = lst
print("rib faces", {s: [len(f[0]) for f in v] for s, v in ribs.items()})
lips = {}
for s in (1, -1):
  zl = ZC + s * LV["Z_LIP_TOP"]
  r = np.hypot(M.fc[:, 0] - XB, M.fc[:, 1] - YC)
  fm = (
    (np.abs(M.fc[:, 2] - zl) < 1e-3)
    & (r > 3.43)
    & (r < 5.5)
    & (np.abs(M.fn[:, 2] - s) < 1e-3)
  )
  lips[s] = M.faces_where(fm)[:2]
print("lip faces", {s: len(v[0]) for s, v in lips.items()})
# stop faces: tab (-x side) inner face x = XB - R - TR, post x = XB + R + TR
stops = {}
for s in (1, -1):
  zlo, zhi = sorted((ZC + s * LV["Z_ARM_IN"], ZC + s * LV["Z_ARM_OUT"]))
  for side, xf, nx in (("tab", XB - R - TR, 1.0), ("post", XB + R + TR, -1.0)):
    fm = (
      (np.abs(M.fc[:, 0] - xf) < 1e-3)
      & (np.abs(M.fn[:, 0] - nx) < 1e-3)
      & (M.fc[:, 2] > zlo)
      & (M.fc[:, 2] < zhi)
      & (M.fc[:, 1] > 26 - 1e-3)
    )
    stops[(s, side)] = M.faces_where(fm)[:2]
print("stop faces", {k: len(v[0]) for k, v in stops.items()})


def _unused_rib_split(F2):
  """compression-only split of a radial force F2 (x, y) on 3 ribs."""
  best = None
  E = np.array([[np.cos(a), np.sin(a)] for a in RIB_ANG])
  for i in range(3):
    for j in range(i + 1, 3):
      A = np.array([E[i], E[j]]).T
      try:
        c = np.linalg.solve(A, F2)
      except np.linalg.LinAlgError:
        continue
      if (c >= -1e-9).all():
        f = np.zeros(3)
        f[i], f[j] = c
        if best is None or (f**2).sum() < (best**2).sum():
          best = f
  return best


def add(F, G_):
  for n, v in G_.items():
    F[n] = F.get(n, 0) + v


# ------------------------------------------------ bar, bearings, stops
# Each stage's bearing seat (the three crush-rib crests and the washer seat
# of its lip) is a rigid body with its reference node at the bearing centre.
# The bar is statically determinate between the two bearings, so a bar
# force at its centre is half on each reference node (F_z goes to the top
# reference node when down, to the bottom one when up: the screw head that
# bears). The bar + shoulder screws TIE the two stages axially: a GAPUNI
# tension link with the 0.2 mm axial play and k = 5000 N/mm (bar PETG
# E_z 1200 x ~560 mm2 / 100 mm ~ 6700 N/mm, in series with screws and lips).
# Stops: GAPUNI between the stage reference node and a rigid patch on the
# tab (-x) / post (+x) inner face, clearance 10.5 mm (the travel).
Z_BRG = LV["Z_BLK_IN"] + G["BRG_RECESS"] + G["BRG_B"] / 2
K_TIE, PLAY = 5000.0, 0.2
RB = {}
for s in (1, -1):
  fs = [f for (faces, A, d) in ribs[s] for f in faces] + list(lips[s][0])
  RB["BRG%d" % (s > 0)] = M.nodes_of_faces(fs)
  for side in ("tab", "post"):
    RB["%s%d" % (side.upper(), s > 0)] = M.nodes_of_faces(stops[(s, side)][0])
REFP = {}
for s in (1, -1):
  k = int(s > 0)
  REFP["BRG%d" % k] = (XB, YC, ZC + s * Z_BRG)
  zst = ZC + s * 0.5 * (LV["Z_ARM_IN"] + LV["Z_ARM_OUT"])
  REFP["TAB%d" % k] = (XB - R - TR, 37.0, zst)
  REFP["POST%d" % k] = (XB + R + TR, 37.0, zst)
REF = {}
rid = 900001
for nm in REFP:
  REF[nm] = (rid, rid + 1)
  rid += 2
print("rigid patches", {k: len(v) for k, v in RB.items()})


def add(F, G_):
  for n, v in G_.items():
    F[n] = F.get(n, 0) + v


def case_loads(Fx, Fy, Fz):
  """nodal forces for a bar force (Fx, Fy, Fz) incl. weight in Fz."""
  F = {}
  for faces, A in mags:
    t = np.tile([MAG_TOTAL / 6 / A.sum(), 0, 0], (len(A), 1))
    add(F, fl.consistent_loads(M.tets, faces, A, t))
  for k in (0, 1):
    n = REF["BRG%d" % k][0]
    F[n] = F.get(n, 0) + np.array([Fx / 2, Fy / 2, 0.0])
  n = REF["BRG1" if Fz < 0 else "BRG0"][0]
  F[n] = F.get(n, 0) + np.array([0.0, 0.0, Fz])
  return F


CASES = [  # name, Fx, Fy, Fz (weight included), locks
  ("rest", 0, 0, -W_HEAD, False),
  ("design_pull", 0, 30, -W_HEAD, False),
  ("design_push", 0, -25, -W_HEAD, False),
  ("radial_out", -30, 0, -W_HEAD, False),
  ("radial_in", 30, 0, -W_HEAD, False),
  ("vert_down", 0, 0, -20 - W_HEAD, False),
  ("vert_up", 0, 0, 20 - W_HEAD, False),
  ("proof_pull", 0, 45, -W_HEAD, True),
  ("proof_push", 0, -35, -W_HEAD, True),
  ("combo_pull", -30, 30, -20 - W_HEAD, False),
  ("combo_push", -30, -25, -20 - W_HEAD, False),
]
# deck A: every case, small-displacement (the gap elements make ccx iterate
# on the true residual); deck B: NLGEOM for the cases that reach the stops,
# where the blades' parasitic shortening (~0.6 d^2/L = 1.4 mm per stage)
# meets the bar tie.
MODE = sys.argv[2] if len(sys.argv) > 2 else "A"
NL_CASES = (
  "radial_out",
  "radial_in",
  "combo_pull",
  "combo_push",
  "design_pull",
)
cases = CASES if MODE == "A" else [c for c in CASES if c[0] in NL_CASES]
if os.environ.get("D_CASES"):
  cases = [c for c in cases if c[0] in os.environ["D_CASES"].split(",")]

# ------------------------------------------------------------------ deck
run = os.path.join(
  FEM,
  "runs",
  "head_%s%s%s"
  % (TAG, "" if MODE == "A" else "_nl", os.environ.get("D_RUN_SUFFIX", "")),
)
os.makedirs(run, exist_ok=True)
L = [
  "** D3 head frame, generated by run_head.py (mode %s)" % MODE,
  "*NODE",
  fl.fmt_nodes(M.ids, xyz),
]
for nm, (a_, b_) in REF.items():
  L += [
    "%d,%.4f,%.4f,%.4f" % (a_, *REFP[nm]),
    "%d,%.4f,%.4f,%.4f" % (b_, *REFP[nm]),
  ]
L += [
  "*ELEMENT,TYPE=C3D10,ELSET=EALL",
  fl.fmt_elems(np.arange(1, len(M.tets) + 1), M.tets),
  "*NSET,NSET=PAD",
  fl.fmt_set(PAD),
]
for i, c in enumerate(CONE):
  L += ["*NSET,NSET=CONE%d" % i, fl.fmt_set(c)]
for i, c in enumerate(LOCK):
  L += ["*NSET,NSET=LOCK%d" % i, fl.fmt_set(c)]
for nm, nodes in RB.items():
  L += [
    "*NSET,NSET=RB_%s" % nm,
    fl.fmt_set(nodes),
    "*RIGID BODY,NSET=RB_%s,REF NODE=%d,ROT NODE=%d" % (nm, *REF[nm]),
  ]
L += [
  "*NSET,NSET=REFS",
  fl.fmt_set([v[0] for v in REF.values()]),
  "*ELEMENT,TYPE=GAPUNI,ELSET=TIE",
  "800001,%d,%d" % (REF["BRG0"][0], REF["BRG1"][0]),
  "*GAP,ELSET=TIE",
  "%.4f,0.,0.,-1.,,%.1f" % (PLAY, K_TIE),
]
eid = 800010
for k in (0, 1):
  L += [
    "*ELEMENT,TYPE=GAPUNI,ELSET=STOPT%d" % k,
    "%d,%d,%d" % (eid, REF["TAB%d" % k][0], REF["BRG%d" % k][0]),
    "*GAP,ELSET=STOPT%d" % k,
    "%.4f,1.,0.,0.,,%.1f" % (TR, 1.0e5),
    "*ELEMENT,TYPE=GAPUNI,ELSET=STOPP%d" % k,
    "%d,%d,%d" % (eid + 1, REF["POST%d" % k][0], REF["BRG%d" % k][0]),
    "*GAP,ELSET=STOPP%d" % k,
    "%.4f,-1.,0.,0.,,%.1f" % (TR, 1.0e5),
  ]
  eid += 2
L += [
  "*NSET,NSET=SUPP",
  "PAD,CONE0,CONE1,LOCK0,LOCK1",
  "*MATERIAL,NAME=PETG_Y",
  "*ELASTIC,TYPE=ENGINEERING CONSTANTS",
  "1500.,1200.,1500.,0.38,0.38,0.304,435.,543.,",
  "435.,293.",
  "*SOLID SECTION,ELSET=EALL,MATERIAL=PETG_Y",
  "*BOUNDARY",
  "PAD,1,1",
  "CONE0,2,3",
  "CONE1,2,3",
]
for name, Fx, Fy, Fz, locks in cases:
  L += [
    "*STEP%s,INC=200" % (",NLGEOM" if MODE == "B" else ""),
    "*STATIC",
    "0.25,1.,1.e-5,0.25" if MODE == "B" else "1.,1.,1.e-4,1.",
  ]
  if locks:
    L += ["*BOUNDARY", "LOCK0,1,1", "LOCK1,1,1"]
  else:
    L += ["*BOUNDARY,OP=NEW", "PAD,1,1", "CONE0,2,3", "CONE1,2,3"]
  L += [
    "*CLOAD,OP=NEW",
    fl.write_cloads(case_loads(Fx, Fy, Fz)),
    "*NODE FILE,FREQUENCY=1000",
    "U",
    "*EL FILE,FREQUENCY=1000",
    "S,E",
    "*NODE PRINT,NSET=SUPP,FREQUENCY=1000",
    "RF",
    "*NODE PRINT,NSET=REFS,FREQUENCY=1000",
    "U",
    "*END STEP",
  ]
open(os.path.join(run, "head.inp"), "w").write("\n".join(L) + "\n")
json.dump(
  {
    "cases": [c[0] for c in cases],
    "REF": REF,
    "REFP": REFP,
    "K_TIE": K_TIE,
    "PLAY": PLAY,
  },
  open(os.path.join(run, "head_meta.json"), "w"),
  indent=1,
)
t = time.time()
fl.run_ccx(run, "head")
print("ccx %.0f s" % (time.time() - t))
