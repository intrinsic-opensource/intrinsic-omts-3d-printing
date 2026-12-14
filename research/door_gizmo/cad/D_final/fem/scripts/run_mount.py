# Copyright 2026 Intrinsic Innovation LLC
# Licensed under the Apache License, Version 2.0.
"""D1 mount on the real handle: CalculiX static analysis with contact.

Run (from cad/D_final/fem):
  python3 -I scripts/run_mount.py <d1> <mesh> <headtag> [cases]
    d1     : seated (C_RIB 0, ribs on the flange) | asbuilt (C_RIB 0.15)
    mesh   : c (3.0 / 1.6 rail / 0.8 ribs) | f (2.5 / 1.1 rail / 0.5 ribs)
    headtag: which head run supplies the seat loads (c | f)
    cases  : comma list (default: all of run_head.py's cases)
    suffix : optional run-folder suffix (runs/mount_<d1>_<mesh><suffix>);
             headtag may be c_nl to take the NLGEOM head run's seat loads

Bodies (door_link mm):
  D1     C3D10 from fem/geom/D1_<d1>.step; PETG transversely isotropic,
         layer normal = door z (printed standing on its z 58 end).
  strip  the 1.0 mm steel handle sheet: inner leg (y 1..2, x -353.6..-340.2),
         U-bend (R 2..3 round B = (-353.603, 4.0)), 45 deg flange 24.5 long;
         z -120..231.6 (the flange's 35 deg corner cut and the tab above are
         not modelled; the strip simply ends at z 231.6). C3D8I, 2 through
         the thickness. E 200 GPa.
  pane   3 mm plate y 2..5, x -353.6..-200, z -120..248.14, C3D8I; PC/PMMA
         E 2400 MPa; fixed on its inboard cut x = -200 (patch boundary).
Contacts (frictionless unless env D_FRICTION=mu, penalty, surface-to-surface): D1 sole/floor on the
pane outer face; D1 ribs on the flange inner face; D1 jaw on the flange outer
face (gap 0.4); D1 bridge on the flange tip end (gap 0.6); strip leg on the
pane inner face. Not in contact: the wedge face (1.0 below the flange): checked
afterwards from the relative displacement.
Anchor M3: GAPUNI tension element (k 82 kN/mm) between a rigid nut patch on
D1's floor (y 8) and a rigid washer patch on the leg (y 1), pre-closed to give
~167 N preload; shank shear by springs (5 kN/mm) through a rigid "shank in
the pane hole" patch. Lower screw (D2, z -106.93): leg clamped to the pane
(rigid patch). Foot jacks: compression-only GAPUNI (k 1000 N/mm: M4 set
screw, printed pad and 1 mm felt) from the insert bore to a Ø14 pane patch.
Seat: the head model's reactions (pads as linear pressure fields, cones,
lock screws) and the 6 x 49.2 N magnet pull on the magnet pockets.
"""

import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import femlib as fl  # noqa: E402

FEM = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
D1V = sys.argv[1] if len(sys.argv) > 1 else "seated"
TAG = sys.argv[2] if len(sys.argv) > 2 else "c"
HTAG = sys.argv[3] if len(sys.argv) > 3 else "c"
G = json.load(open(os.path.join(FEM, "geom", "geom_info.json")))
SEAT = json.load(
  open(os.path.join(FEM, "runs", "head_" + HTAG, "seat_loads.json"))
)
CASES = sys.argv[4].split(",") if len(sys.argv) > 4 else list(SEAT.keys())
BX, BY = G["B"]
C45 = np.cos(np.radians(G["FLANGE_DEG"]))
S45 = np.sin(np.radians(G["FLANGE_DEG"]))
U = np.array([C45, S45])
N = np.array([-S45, C45])
HX, HZ, SZ = G["HOLE_X"], G["HOLE_Z"], G["SLOT_Z"]
XI, ZC = G["X_I"], G["Z_C"]
PRELOAD = 167.0
K_SCREW, K_SHEAR = 82000.0, 5000.0
K_JACK = float(os.environ.get("D_K_JACK", "1000"))


def sn(p):
  d = p[..., :2] - [BX, BY]
  return d @ U, d @ N


# --------------------------------------------------------------- D1 mesh
SIZES = {
  "c": (3.0, 1.6, 0.8),
  "f": (2.5, 1.1, 0.5),
  "s": (4.5, 3.0, 1.2),
  "m": (4.0, 1.8, 0.7),
}
hmax, hrail, hrib = SIZES[TAG]
msh = os.path.join(FEM, "mesh", "D1_%s_%s.msh" % (D1V, TAG))
if not os.path.exists(msh):
  fl.gmsh_mesh(
    os.path.join(FEM, "geom", "D1_%s.step" % D1V),
    msh,
    hmax,
    fields=[
      (-353, -322, 4, 28, 57, 227, hrail),
      (-348.5, -339.5, 11.5, 21, 57, 227, hrib),
      (-349, -341, 4.5, 10, 125, 138, hrib),
    ],
    log=msh[:-4] + ".log",
  )
D = fl.Mesh(msh)
print("D1", D1V, TAG, len(D.ids), "nodes", len(D.tets), "tets")
assert D.ids.max() < 1_000_000

# --------------------------------------------------------- strip and pane
COARSE = TAG in ("s", "m")  # small models (<= 150k nodes, memory rule)
x_leg = np.linspace(-340.2, BX, 9 if COARSE else 15)  # leg end -> bend start
th = np.radians(np.linspace(270.0, 135.0, 7 if COARSE else 9))[1:]  # arc
s_fl = np.linspace(0.0, G["S_TIP"], 26 if COARSE else 50)[1:]  # flange
if COARSE:
  ZS = np.unique(
    np.round(
      np.r_[
        np.linspace(-120, 40, 21),
        np.linspace(40, 58, 7),
        np.linspace(58, 226, 85),
        np.linspace(226, 231.6, 4),
      ],
      6,
    )
  )
else:
  ZS = np.unique(
    np.round(
      np.r_[
        np.linspace(-120, 40, 41),
        np.linspace(40, 58, 10),
        np.linspace(58, 226, 169),
        np.linspace(226, 231.6, 7),
      ],
      6,
    )
  )
ZP = np.unique(np.r_[ZS, np.linspace(231.6, 248.14, 5 if COARSE else 9)])
nst = len(x_leg) + len(th) + len(s_fl)
XY = np.zeros((nst, 3, 2))  # station, layer q, xy
k = 0
for xx in x_leg:
  for q, yy in enumerate((2.0, 1.5, 1.0)):
    XY[k, q] = (xx, yy)
  k += 1
for t in th:
  for q, r in enumerate((2.0, 2.5, 3.0)):
    XY[k, q] = (BX + r * np.cos(t), BY + r * np.sin(t))
  k += 1
for s in s_fl:
  for q, n in enumerate((2.0, 2.5, 3.0)):
    XY[k, q] = np.array([BX, BY]) + s * U + n * N
  k += 1
KIND = np.array(["leg"] * len(x_leg) + ["arc"] * len(th) + ["fl"] * len(s_fl))
nz = len(ZS)


def sid(i, q, kz):
  return 1_000_001 + (i * 3 + q) * nz + kz


s_nodes, s_xyz = [], []
for i in range(nst):
  for q in range(3):
    for kz in range(nz):
      s_nodes.append(sid(i, q, kz))
      s_xyz.append((XY[i, q, 0], XY[i, q, 1], ZS[kz]))
s_nodes = np.array(s_nodes)
s_xyz = np.array(s_xyz)
s_el, s_conn, s_meta = [], [], []
eid = 1_000_001
for i in range(nst - 1):
  for q in range(2):
    for kz in range(nz - 1):
      c = [
        sid(i, q, kz),
        sid(i + 1, q, kz),
        sid(i + 1, q + 1, kz),
        sid(i, q + 1, kz),
        sid(i, q, kz + 1),
        sid(i + 1, q, kz + 1),
        sid(i + 1, q + 1, kz + 1),
        sid(i, q + 1, kz + 1),
      ]
      s_el.append(eid)
      s_conn.append(c)
      s_meta.append((i, q, kz))
      eid += 1
s_meta = np.array(s_meta)
# pane
if COARSE:
  xp = np.unique(
    np.round(
      np.r_[
        x_leg,
        np.linspace(-340.2, -330, 6),
        np.linspace(-330, -270, 11),
        np.linspace(-270, -240, 11),
        np.linspace(-240, -200, 5),
      ],
      6,
    )
  )
else:
  xp = np.unique(
    np.round(
      np.r_[
        x_leg,
        np.linspace(-340.2, -330, 11),
        np.linspace(-330, -270, 21),
        np.linspace(-270, -240, 21),
        np.linspace(-240, -200, 9),
      ],
      6,
    )
  )
yp = np.array([2.0, 3.0, 4.0, 5.0])
nzp = len(ZP)


def pid(i, j, kz):
  return 2_000_001 + (i * 4 + j) * nzp + kz


p_nodes, p_xyz = [], []
for i, xx in enumerate(xp):
  for j, yy in enumerate(yp):
    for kz, zz in enumerate(ZP):
      p_nodes.append(pid(i, j, kz))
      p_xyz.append((xx, yy, zz))
p_nodes = np.array(p_nodes)
p_xyz = np.array(p_xyz)
p_el, p_conn, p_meta = [], [], []
eid = 2_000_001
for i in range(len(xp) - 1):
  for j in range(3):
    for kz in range(nzp - 1):
      p_el.append(eid)
      p_conn.append(
        [
          pid(i, j, kz),
          pid(i + 1, j, kz),
          pid(i + 1, j + 1, kz),
          pid(i, j + 1, kz),
          pid(i, j, kz + 1),
          pid(i + 1, j, kz + 1),
          pid(i + 1, j + 1, kz + 1),
          pid(i, j + 1, kz + 1),
        ]
      )
      p_meta.append((i, j, kz))
      eid += 1
p_meta = np.array(p_meta)
print(
  "strip",
  len(s_nodes),
  "nodes",
  len(s_el),
  "el; pane",
  len(p_nodes),
  "nodes",
  len(p_el),
  "el",
)
# signed volume check of the hexes (first element of each kind)
for conn, XYZ, ids_ in ((s_conn, s_xyz, s_nodes), (p_conn, p_xyz, p_nodes)):
  lut = {n: i for i, n in enumerate(ids_)}
  c = [XYZ[lut[n]] for n in conn[0]]
  v = np.dot(np.cross(c[1] - c[0], c[3] - c[0]), c[4] - c[0])
  assert v > 0, v

# ------------------------------------------------------------ D1 surfaces
fc, fn = D.fc, D.fn
fs, fnn = sn(fc)
nN = fn[:, :2] @ N
nU = fn[:, :2] @ U
surf = {}
surf["D_SOLE"] = (np.abs(fc[:, 1] - 5.0) < 1e-3) & (fn[:, 1] < -0.99)
rib_c = [
  np.array([BX, BY])
  + s * U
  + (2.0 - (0.0 if D1V == "seated" else 0.15) - G["RIB_R"]) * N
  for s in G["RIB_S"]
]
m = np.zeros(len(fc), bool)
for c in rib_c:
  m |= (np.hypot(fc[:, 0] - c[0], fc[:, 1] - c[1]) < G["RIB_R"] + 0.05) & (
    nN > 0.2
  )
surf["D_RIB"] = m
n_jaw = 3.0 + G["C_JAW"]
surf["D_JAW"] = (
  (np.abs(fnn - n_jaw) < 0.05) & (nN < -0.99) & (fs > G["S_JAW0"] - 0.1)
)
s_br = G["S_TIP"] + G["C_TIP"]
surf["D_BRIDGE"] = (np.abs(fs - s_br) < 0.05) & (nU < -0.99)
surf["D_WEDGE"] = (np.abs(fnn - 1.0) < 0.05) & (nN > 0.99)
for k_, v in surf.items():
  print(k_, int(v.sum()), "faces")
  assert v.sum() > 0, k_


def surf_card(name, faces, eoff=0):
  return ["*SURFACE,NAME=%s,TYPE=ELEMENT" % name] + [
    "%d,S%d" % (e + 1 + eoff, f) for e, f in faces
  ]


L = [
  "** D1 mount on the handle, generated by run_mount.py",
  "*NODE",
  fl.fmt_nodes(D.ids, D.xyz),
  fl.fmt_nodes(s_nodes, s_xyz),
  fl.fmt_nodes(p_nodes, p_xyz),
]
# reference nodes
REF = {}
rid = 3_000_001
for nm, p in (
  ("NUT", (HX, 8.9, HZ)),
  ("HEAD", (HX, 0.5, HZ)),
  ("SHANK", (HX, 3.5, HZ)),
  ("D2", (HX, 3.0, SZ)),
  ("JB0", (G["X_JACK"], 21.5, G["Z_JACK"][0])),
  ("JB1", (G["X_JACK"], 21.5, G["Z_JACK"][1])),
  ("JP0", (G["X_JACK"], 5.0, G["Z_JACK"][0])),
  ("JP1", (G["X_JACK"], 5.0, G["Z_JACK"][1])),
):
  REF[nm] = (rid, rid + 1)
  L.append("%d,%.4f,%.4f,%.4f" % (rid, *p))
  L.append("%d,%.4f,%.4f,%.4f" % (rid + 1, *p))
  rid += 2
L += [
  "*ELEMENT,TYPE=C3D10,ELSET=D1",
  fl.fmt_elems(np.arange(1, len(D.tets) + 1), D.tets),
  "*ELEMENT,TYPE=C3D8I,ELSET=STRIP",
  fl.fmt_elems(s_el, s_conn),
  "*ELEMENT,TYPE=C3D8I,ELSET=PANE",
  fl.fmt_elems(p_el, p_conn),
]
# --- strip / pane surfaces (C3D8 faces: S3 = face (1,5,6,2) at q / y low,
# S5 = face (3,7,8,4) at q+1 / y high, S4 = face (2,6,7,3) at i+1)
kinds = KIND[s_meta[:, 0]]
s_fl0 = len(x_leg) + len(th) - 1  # first flange element index i
sfl_s = np.array([0.0] + list(s_fl))  # s at station s_fl0 + j
el_s = np.where(
  s_meta[:, 0] >= s_fl0,
  sfl_s[np.clip(s_meta[:, 0] - s_fl0, 0, len(sfl_s) - 1)],
  -1,
)
sel = (
  (s_meta[:, 0] >= s_fl0)
  & (s_meta[:, 1] == 0)
  & (el_s >= 6.0)
  & (ZS[s_meta[:, 2]] >= 50)
)
L += ["*SURFACE,NAME=FL_IN,TYPE=ELEMENT"] + [
  "%d,S3" % e for e in np.array(s_el)[sel]
]
sel = (
  (s_meta[:, 0] >= s_fl0)
  & (s_meta[:, 1] == 1)
  & (el_s >= 12.0)
  & (ZS[s_meta[:, 2]] >= 50)
)
L += ["*SURFACE,NAME=FL_OUT,TYPE=ELEMENT"] + [
  "%d,S5" % e for e in np.array(s_el)[sel]
]
sel = (s_meta[:, 0] == nst - 2) & (ZS[s_meta[:, 2]] >= 50)
L += ["*SURFACE,NAME=FL_TIP,TYPE=ELEMENT"] + [
  "%d,S4" % e for e in np.array(s_el)[sel]
]
sel = (s_meta[:, 0] < len(x_leg) - 1) & (s_meta[:, 1] == 0)
L += ["*SURFACE,NAME=LEG_IN,TYPE=ELEMENT"] + [
  "%d,S3" % e for e in np.array(s_el)[sel]
]
px = xp[p_meta[:, 0]]
pz = ZP[p_meta[:, 2]]
sel = (p_meta[:, 1] == 2) & (px <= -330) & (pz >= 50) & (pz <= 234)
L += ["*SURFACE,NAME=PANE_TOP,TYPE=ELEMENT"] + [
  "%d,S5" % e for e in np.array(p_el)[sel]
]
sel = (p_meta[:, 1] == 0) & (px <= -339)
L += ["*SURFACE,NAME=PANE_BOT,TYPE=ELEMENT"] + [
  "%d,S3" % e for e in np.array(p_el)[sel]
]
for k_ in ("D_SOLE", "D_RIB", "D_JAW", "D_BRIDGE"):
  L += surf_card(k_, [D.bf[i] for i in np.where(surf[k_])[0]])

# --- node sets for rigid patches
dx, dy, dz = D.xyz.T
slot_d = np.hypot(np.clip(dx, HX - 0.7, HX + 0.7) - dx, dz - HZ)
nut = (
  (np.abs(dy - 8.0) < 1e-3)
  & (np.abs(dx - HX) <= 2.75 + 1e-3)
  & (np.abs(dz - HZ) <= 2.75 + 1e-3)
  & (slot_d > 1.8 + 1e-3)
)
sx, sy, szz = s_xyz.T
r_s = np.hypot(sx - HX, szz - HZ)
head = (np.abs(sy - 1.0) < 1e-6) & (r_s > 1.6) & (r_s < 3.5) & (sx > BX + 0.1)
px_, py_, pz_ = p_xyz.T
shank = np.hypot(px_ - HX, pz_ - HZ) < 1.6
d2 = (
  (np.abs(sy - 1.0) < 1e-6)
  & (np.hypot(sx - HX, szz - SZ) < 3.5)
  & (sx > BX + 0.1)
)
d2p = np.hypot(px_ - HX, pz_ - SZ) < 3.5
sets = {
  "RB_NUT": D.ids[nut],
  "RB_HEAD": s_nodes[head],
  "RB_SHANK": p_nodes[shank],
  "RB_D2": np.r_[s_nodes[d2], p_nodes[d2p]],
}
for j, zj in enumerate(G["Z_JACK"]):
  rj = np.hypot(dx - G["X_JACK"], dz - zj)
  sets["RB_JB%d" % j] = D.ids[
    (rj > 2.55) & (rj < 2.85) & (dy > 17.4) & (dy < 25.6)
  ]
  sets["RB_JP%d" % j] = p_nodes[
    (np.abs(py_ - 5.0) < 1e-6) & (np.hypot(px_ - G["X_JACK"], pz_ - zj) <= 7.0)
  ]
for k_, v in sets.items():
  print(k_, len(v), "nodes")
  assert len(v) >= 6, k_
  L += ["*NSET,NSET=%s" % k_, fl.fmt_set(v)]
L += ["*NSET,NSET=PANE_FIX", fl.fmt_set(p_nodes[np.abs(px_ + 200.0) < 1e-6])]
for nm, rb in (
  ("NUT", "RB_NUT"),
  ("HEAD", "RB_HEAD"),
  ("SHANK", "RB_SHANK"),
  ("D2", "RB_D2"),
  ("JB0", "RB_JB0"),
  ("JB1", "RB_JB1"),
  ("JP0", "RB_JP0"),
  ("JP1", "RB_JP1"),
):
  L += ["*RIGID BODY,NSET=%s,REF NODE=%d,ROT NODE=%d" % (rb, *REF[nm])]
# screw: GAPUNI node1 = nut, node2 = head, n = +y, preclosed
# delta0 chosen so the preload step gives ~PRELOAD (joint stiffness ~15 kN/mm,
# refined by run_mount after a preload-only trial if needed)
DELTA0 = float(
  os.environ.get("D_SCREW_DELTA0", PRELOAD / K_SCREW + PRELOAD / 15000.0)
)
L += [
  "*ELEMENT,TYPE=GAPUNI,ELSET=SCREW",
  "4000001,%d,%d" % (REF["NUT"][0], REF["HEAD"][0]),
  "*GAP,ELSET=SCREW",
  "%.6e,0.,1.,0.,,%.6e" % (-DELTA0, K_SCREW),
  "*ELEMENT,TYPE=GAPUNI,ELSET=JACKS",
  "4000002,%d,%d" % (REF["JP0"][0], REF["JB0"][0]),
  "4000003,%d,%d" % (REF["JP1"][0], REF["JB1"][0]),
  "*GAP,ELSET=JACKS",
  "0.,0.,1.,0.,,%.6e" % K_JACK,
]
for dof, e0 in ((1, 4000010), (3, 4000020)):
  L += [
    "*ELEMENT,TYPE=SPRING2,ELSET=SH%d" % dof,
    "%d,%d,%d" % (e0, REF["NUT"][0], REF["SHANK"][0]),
    "%d,%d,%d" % (e0 + 1, REF["SHANK"][0], REF["HEAD"][0]),
    "*SPRING,ELSET=SH%d" % dof,
    "%d,%d" % (dof, dof),
    "%.6e" % K_SHEAR,
  ]
# weak stabilisers (rigid-body modes before contact closes): 0.05 N/mm
stab = [
  D.ids[np.argmin(np.hypot(dx - a, dz - b) + np.abs(dy - c))]
  for a, b, c in ((-300, 60, 10), (-300, 224, 10), (-250, 140, 12))
]
stab += [sid(nst - 1, 0, 60), sid(nst - 1, 0, nz - 2), sid(0, 0, 100)]
e0 = 4000100
for dof in (1, 2, 3):
  L += (
    ["*ELEMENT,TYPE=SPRING1,ELSET=STAB%d" % dof]
    + ["%d,%d" % (e0 + i, n) for i, n in enumerate(stab)]
    + ["*SPRING,ELSET=STAB%d" % dof, "%d" % dof, "0.05"]
  )
  e0 += 20
# materials
L += (
  [
    "*MATERIAL,NAME=PETG_Z",
    "*ELASTIC,TYPE=ENGINEERING CONSTANTS",
    "1500.,1500.,1200.,0.38,0.38,0.38,543.,435.,",
    "435.,293.",
    "*MATERIAL,NAME=STEEL",
    "*ELASTIC",
    "200000.,0.3",
    "*MATERIAL,NAME=PANE",
    "*ELASTIC",
    "2400.,0.37",
    "*SOLID SECTION,ELSET=D1,MATERIAL=PETG_Z",
    "*SOLID SECTION,ELSET=STRIP,MATERIAL=STEEL",
    "*SOLID SECTION,ELSET=PANE,MATERIAL=PANE",
    "*SURFACE INTERACTION,NAME=SI",
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR",
    "20000.,0.01",
  ]
  + (
    ["*FRICTION", "%s,5000." % os.environ["D_FRICTION"]]
    if os.environ.get("D_FRICTION")
    else []
  )
  + [
    "*CONTACT PAIR,INTERACTION=SI,TYPE=SURFACE TO SURFACE",
    "D_SOLE,PANE_TOP",
    "*CONTACT PAIR,INTERACTION=SI,TYPE=SURFACE TO SURFACE",
    "D_RIB,FL_IN",
    "*CONTACT PAIR,INTERACTION=SI,TYPE=SURFACE TO SURFACE",
    "D_JAW,FL_OUT",
    "*CONTACT PAIR,INTERACTION=SI,TYPE=SURFACE TO SURFACE",
    "D_BRIDGE,FL_TIP",
    "*CONTACT PAIR,INTERACTION=SI,TYPE=SURFACE TO SURFACE",
    "LEG_IN,PANE_BOT",
    "*BOUNDARY",
    "PANE_FIX,1,3",
  ]
)

# ------------------------------------------------------------ seat loads
xf = XI + G["SEAT_RELIEF"]


def d1_faces(mask):
  return D.faces_where(mask)


def seat_loads(case):
  sl = SEAT[case]
  F = {}
  # pads: pressure p0 + dp_dz (z - zc) along +x. The head model's
  # within-strip gradient across the 3 mm pad width (dp_dy) comes from its
  # rigid u_x = 0 support and is dropped; each pad keeps its resultant (which
  # carries the seat moment from F_y) and its z-gradient (moment from F_z).
  for nm in ("pad_lo", "pad_hi"):
    p = sl[nm]
    y0, y1 = p["y"]
    m = (
      (np.abs(fc[:, 0] - XI) < 1e-3)
      & (fn[:, 0] < -0.99)
      & (fc[:, 1] >= y0 - 1e-3)
      & (fc[:, 1] <= y1 + 1e-3)
      & (fc[:, 2] >= 76 - 1e-3)
      & (fc[:, 2] <= 216 + 1e-3)
    )
    faces, A, C, _ = d1_faces(m)
    pr = p["p0"] + p["dp_dz"] * (C[:, 2] - ZC)
    # rescale so the resultant is exact on this mesh's faces
    pr = pr * (p["Fx"] / (pr * A).sum())
    t = np.c_[pr, np.zeros(len(A)), np.zeros(len(A))]
    fl_ = fl.consistent_loads(D.tets, faces, A, t)
    for n, v in fl_.items():
      F[n] = F.get(n, 0) + v
  # cones (D1's male cones) and lock inserts: uniform traction = resultant
  for i, (yy, dzc) in enumerate(G["CONES"]):
    m = (
      (fc[:, 0] < xf - 0.01)
      & (fc[:, 0] > XI - 2.5)
      & (np.hypot(fc[:, 1] - yy, fc[:, 2] - (ZC + dzc)) < 3.2)
      & (fn[:, 0] < 0.9)
    )
    faces, A, _, _ = d1_faces(m)
    Fc = np.array(sl["cone%d" % i]["F"])
    fl_ = fl.consistent_loads(
      D.tets, faces, A, np.tile(Fc / A.sum(), (len(A), 1))
    )
    for n, v in fl_.items():
      F[n] = F.get(n, 0) + v
  for i, (yy, dzc) in enumerate(G["LOCKS"]):
    Fc = np.array(sl["lock%d" % i]["F"])
    if np.abs(Fc).sum() < 1e-6:
      continue
    m = (
      (fc[:, 0] > xf)
      & (fc[:, 0] < xf + 6.7)
      & (np.abs(np.hypot(fc[:, 1] - yy, fc[:, 2] - (ZC + dzc)) - 2.1) < 0.15)
    )
    faces, A, _, _ = d1_faces(m)
    fl_ = fl.consistent_loads(
      D.tets, faces, A, np.tile(Fc / A.sum(), (len(A), 1))
    )
    for n, v in fl_.items():
      F[n] = F.get(n, 0) + v
  # magnets: pulled -x (towards the steel discs), glued in the pockets
  for dzm in G["MAG_DZ"]:
    m = (
      (fc[:, 0] > xf + 0.01)
      & (fc[:, 0] < xf + G["MAG_H"] + 0.02)
      & (np.hypot(fc[:, 1] - G["MAG_Y"], fc[:, 2] - (ZC + dzm)) < 8.6)
    )
    faces, A, _, _ = d1_faces(m)
    fl_ = fl.consistent_loads(
      D.tets, faces, A, np.tile([-295.0 / 6 / A.sum(), 0, 0], (len(A), 1))
    )
    for n, v in fl_.items():
      F[n] = F.get(n, 0) + v
  return F


chk = {}
for case in CASES:
  F = seat_loads(case)
  tot = np.sum(list(F.values()), axis=0)
  chk[case] = tot.round(2).tolist()
  L += [
    "*STEP,INC=200",
    "*STATIC",
    "1.,1.,1.e-5,1.",
    "*CLOAD,OP=NEW",
    fl.write_cloads(F),
    "*NODE FILE,FREQUENCY=1000",
    "U",
    "*EL FILE,FREQUENCY=1000",
    "S",
    "*CONTACT FILE,FREQUENCY=1000",
    "CSTR,CDIS",
    "*NODE PRINT,NSET=REFS,FREQUENCY=1000",
    "U",
    "*END STEP",
  ]
print("seat resultant on D1 per case (N):", json.dumps(chk))
# REFS node set must be defined before the steps: insert it
refs = [v[0] for v in REF.values()]
i_mat = L.index("*MATERIAL,NAME=PETG_Z")
L[i_mat:i_mat] = ["*NSET,NSET=REFS", fl.fmt_set(refs)]
SUF = sys.argv[5] if len(sys.argv) > 5 else ""
run = os.path.join(FEM, "runs", "mount_%s_%s%s" % (D1V, TAG, SUF))
os.makedirs(run, exist_ok=True)
open(os.path.join(run, "mount.inp"), "w").write("\n".join(L) + "\n")
json.dump(
  {
    "cases": CASES,
    "head_run": HTAG,
    "REF": REF,
    "DELTA0": DELTA0,
    "K_SCREW": K_SCREW,
    "K_JACK": K_JACK,
    "seat_resultants": chk,
    "strip_shape": [nst, 3, nz],
    "pane_shape": [len(xp), 4, nzp],
  },
  open(os.path.join(run, "mount_meta.json"), "w"),
  indent=1,
)
np.savez(
  os.path.join(run, "geom.npz"),
  s_nodes=s_nodes,
  s_xyz=s_xyz,
  p_nodes=p_nodes,
  p_xyz=p_xyz,
  XY=XY,
  ZS=ZS,
  ZP=ZP,
  xp=xp,
  kind=KIND,
)
if os.environ.get("D_NO_RUN"):
  sys.exit(0)
t = time.time()
fl.run_ccx(run, "mount")
print("ccx %.0f s" % (time.time() - t))
