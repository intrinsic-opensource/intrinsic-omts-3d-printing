# Copyright 2026 Intrinsic Innovation LLC
# Licensed under the Apache License, Version 2.0.
"""Post-process runs/mount_<d1>_<mesh>: D1 stresses per region and layer
checks, steel strip (flange) stress, pane stress and contact pressure,
screw and jack forces, contact forces, D1 seat motion and the bar deflection.

Run (from cad/D_final/fem): python3 -I scripts/post_mount.py <d1> <mesh> [suffix]
Writes runs/mount_<d1>_<mesh>/mount_results.json.
"""

import json
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import femlib as fl  # noqa: E402
from frd import read_frd_fast  # noqa: E402

FEM = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
D1V, TAG = sys.argv[1], sys.argv[2]
SUF = sys.argv[3] if len(sys.argv) > 3 else ""
RUN = os.path.join(FEM, "runs", "mount_%s_%s%s" % (D1V, TAG, SUF))
G = json.load(open(os.path.join(FEM, "geom", "geom_info.json")))
META = json.load(open(os.path.join(RUN, "mount_meta.json")))
HTAG = META["head_run"]
GEO = np.load(os.path.join(RUN, "geom.npz"))
HEAD = json.load(
  open(os.path.join(FEM, "runs", "head_" + HTAG, "head_results.json"))
)
CASES = META["cases"]
BX, BY = G["B"]
U2 = np.array([np.cos(np.radians(45)), np.sin(np.radians(45))])
N2 = np.array([-U2[1], U2[0]])
HX, HZ = G["HOLE_X"], G["HOLE_Z"]
XI, ZC = G["X_I"], G["Z_C"]
S_XY, S_Z, KT = 47.0, 18.0, 0.8

ids, xyz, tets = fl.read_msh_tet10(
  os.path.join(FEM, "mesh", "D1_%s_%s.msh" % (D1V, TAG))
)
x, y, z = xyz.T
s_nodes, s_xyz = GEO["s_nodes"], GEO["s_xyz"]
p_nodes, p_xyz = GEO["p_nodes"], GEO["p_xyz"]
REG = {
  "rail_hook_ribs (x < -333.5)": x < -333.5 + 1e-3,
  "floor_link (x -333.5..-325)": (x >= -333.5 + 1e-3) & (x < XI - 1e-3),
  "interface_block_seat (x -325..-314.3)": (x >= XI - 1e-3) & (x <= -314.3),
  "outrigger_and_jack_bosses (x > -314.3)": x > -314.3,
}
REG["nut_pocket_floor (r < 6 of the anchor)"] = (
  np.hypot(x - HX, z - HZ) < 6
) & (y < 17)
# artefact zones: rigid nut patch, rigid jack-bore patches, seat load faces
near = (np.hypot(x - HX, z - HZ) < 4.5) & (y > 6.5) & (y < 10.5)
for zj in G["Z_JACK"]:
  near |= (np.hypot(x - G["X_JACK"], z - zj) < 4.5) & (y > 16)
near |= np.abs(x - XI) < 1.0
for yy, dz in G["CONES"] + G["LOCKS"]:
  near |= (np.hypot(y - yy, z - (ZC + dz)) < 4.5) & (x > XI - 3) & (x < XI + 8)


def loc(p):
  return [round(float(v), 2) for v in p]


def d1_summary(S):
  vm = fl.vm(S)
  s1 = fl.principal(S)[:, 2]
  szz = S[:, 2]
  til = np.hypot(S[:, 4], S[:, 5])  # Syz, Szx
  zi = np.sqrt((np.maximum(szz, 0) / S_Z) ** 2 + (til / (0.6 * S_Z)) ** 2)
  out = {}
  for nm, m in REG.items():
    o = {}
    for key, mm in (("all", m), ("away_from_load_patches", m & ~near)):
      i = np.where(mm)[0]
      if len(i) == 0:
        continue
      d = {}
      for k, v in (
        ("vm", vm),
        ("s1", s1),
        ("s_layer_normal(zz)", szz),
        ("tau_interlayer", til),
        ("z_index", zi),
      ):
        j = i[np.nanargmax(v[i])]
        d[k] = {"max": round(float(v[j]), 3), "at": loc(xyz[j])}
      d["SF_xy_40C"] = round(KT * S_XY / d["vm"]["max"], 1)
      d["SF_z_40C"] = round(KT / max(d["z_index"]["max"], 1e-9), 1)
      o[key] = d
    out[nm] = o
  return out


def strip_summary(S):
  P = s_xyz
  d = P[:, :2] - [BX, BY]
  s = d @ U2
  n = d @ N2
  vm = fl.vm(S)
  # bending stress along the flange (s direction, in the xy plane)
  sxx, syy, sxy = S[:, 0], S[:, 1], S[:, 3]
  sss = sxx * U2[0] ** 2 + syy * U2[1] ** 2 + 2 * sxy * U2[0] * U2[1]
  fl_m = (s >= -1e-6) & (n > 1.9) & (n < 3.1) & (P[:, 2] >= 50)
  nz = len(GEO["ZS"])
  kind = GEO["kind"][np.arange(len(P)) // (3 * nz)]
  out = {}
  for key, m in (
    ("strip_all", np.ones(len(P), bool)),
    ("flange_z50..231", fl_m),
    ("flange_root_s<2", fl_m & (s < 2.0)),
    ("flange_under_rail_z58..226", fl_m & (P[:, 2] >= 58) & (P[:, 2] <= 226)),
    ("flange_beyond_rail_top_z>226", fl_m & (P[:, 2] > 226)),
    ("U_bend_z50..231", (kind == "arc") & (P[:, 2] >= 50)),
    ("leg_z50..231", (kind == "leg") & (P[:, 2] >= 50)),
    (
      "leg_outside_washer_r>4.5",
      (kind == "leg")
      & (P[:, 2] >= 50)
      & (np.hypot(P[:, 0] - HX, P[:, 2] - HZ) > 4.5),
    ),
    (
      "U_bend_outside_r>6_of_anchor",
      (kind == "arc") & (P[:, 2] >= 50) & (np.abs(P[:, 2] - HZ) > 6),
    ),
  ):
    i = np.where(m)[0]
    if not len(i):
      continue
    j = i[np.argmax(vm[i])]
    k = i[np.argmax(np.abs(sss[i]))]
    out[key] = {
      "vm": round(float(vm[j]), 1),
      "vm_at_xyz": loc(P[j]),
      "vm_at_s_n": [round(float(s[j]), 2), round(float(n[j]), 2)],
      "sigma_ss_absmax": round(float(sss[k]), 1),
      "sigma_ss_at_s_z": [round(float(s[k]), 2), round(float(P[k, 2]), 1)],
    }
  return out


def pane_summary(S):
  P = p_xyz
  vm = fl.vm(S)
  s1 = fl.principal(S)[:, 2]
  out = {}
  for key, m in (
    ("near_gizmo x<-330", P[:, 0] < -330),
    ("jack zone x -270..-240", (P[:, 0] > -270) & (P[:, 0] < -240)),
    ("near_anchor r<6", np.hypot(P[:, 0] - HX, P[:, 2] - HZ) < 6),
  ):
    i = np.where(m)[0]
    j = i[np.argmax(vm[i])]
    k = i[np.argmax(s1[i])]
    out[key] = {
      "vm": round(float(vm[j]), 2),
      "vm_at": loc(P[j]),
      "s1": round(float(s1[k]), 2),
      "s1_at": loc(P[k]),
    }
  return out


def ref_disp(dat):
  """last U block per step for the REFS node set from the .dat."""
  blocks = []
  cur = None
  for line in open(dat):
    if "displacements (vx,vy,vz) for set REFS" in line:
      cur = {}
      blocks.append(cur)
      continue
    p = line.split()
    if cur is not None and len(p) == 4 and p[0].isdigit():
      cur[int(p[0])] = np.array([float(v) for v in p[1:]])
  return blocks


def contact_forces(dat):
  """'contact forces' blocks: list of lists of (pair, fx, fy, fz)."""
  out = []
  txt = open(dat).read()
  for blk in re.split(r"\n\s*contact print", txt)[1:]:
    pass
  cur = None
  for line in open(dat):
    if "contact force" in line.lower() or "total force" in line.lower():
      cur = [line.strip()]
      out.append(cur)
      continue
    if cur is not None:
      p = line.split()
      if len(p) >= 3:
        try:
          cur.append([float(v) for v in p[-3:]])
        except ValueError:
          cur = None
  return out


steps = read_frd_fast(os.path.join(RUN, "mount.frd"))
# keep the last result set of each step: the FREQUENCY=1000 output writes
# only the step end; steps are in order
assert len(steps) == len(CASES), (len(steps), len(CASES))
refs = ref_disp(os.path.join(RUN, "mount.dat"))
R = META["REF"]
res = {}
pos_d = np.zeros(ids.max() + 1, int)
pos_d[ids] = np.arange(len(ids))
pad_face = (
  (np.abs(x - XI) < 1e-3)
  & (((y >= 11) & (y <= 14)) | ((y >= 45) & (y <= 48)))
  & (z >= 76)
  & (z <= 216)
)
sole = np.abs(y - 5.0) < 1e-3
for ci, (case, st) in enumerate(zip(CASES, steps)):
  nid, U = st["DISP"]
  sid, S = st["STRESS"]
  lut = {n: i for i, n in enumerate(nid)}
  iD = np.array([lut[n] for n in ids])
  iS = np.array([lut[n] for n in s_nodes])
  iP = np.array([lut[n] for n in p_nodes])
  r = {
    "D1": d1_summary(S[iD]),
    "strip": strip_summary(S[iS]),
    "pane": pane_summary(S[iP]),
  }
  # reference-node forces
  rd = refs[-len(CASES) + ci] if len(refs) >= len(CASES) else None
  if rd is None:
    rd = {int(n): U[lut[n]] for n in (R["NUT"][0], R["HEAD"][0]) if n in lut}
  u_n, u_h = rd[R["NUT"][0]], rd[R["HEAD"][0]]
  r["screw_tension_N"] = round(
    META["K_SCREW"] * max(0.0, META["DELTA0"] - (u_h[1] - u_n[1])), 1
  )
  for j in (0, 1):
    ub, up = rd[R["JB%d" % j][0]], rd[R["JP%d" % j][0]]
    r["jack%d_N" % j] = round(META["K_JACK"] * max(0.0, -(ub[1] - up[1])), 1)
  # contact pressure on the sole (slave nodes of D_SOLE)
  if "CONTACT" in st:
    cid, C = st["CONTACT"]
    cl = {n: i for i, n in enumerate(cid)}
    m = [cl[n] for n in ids[sole] if n in cl]
    if m:
      cp = C[m, 3]
      j = np.argmax(cp)
      r["sole_contact_pressure_max_MPa"] = round(float(cp[j]), 2)
      r["sole_contact_pressure_at"] = loc(
        xyz[sole][[i for i, n in enumerate(ids[sole]) if n in cl][j]]
      )
      r["sole_contact_open_max_mm"] = round(float(np.nanmax(C[m, 0])), 4)
    rib_m = [cl[n] for n in cid if n < 1_000_000 and n in cl]
    allp = C[rib_m, 3]
    r["D1_slave_contact_pressure_max_MPa(all pairs)"] = round(
      float(np.nanmax(allp)), 1
    )
  # contact pattern per pair on D1's slave nodes (nodes with pressure > 0,
  # peak pressure, z range); integrated forces from the nodal CPRESS of
  # quadratic faces were not reliable and are not reported
  if "CONTACT" in st:
    cl2 = {n: i for i, n in enumerate(cid)}
    md = [i for i, n in enumerate(ids) if n in cl2]
    Pd = xyz[md]
    cpd = C[[cl2[ids[i]] for i in md], 3]
    sd = (Pd[:, :2] - [BX, BY]) @ U2
    nd = (Pd[:, :2] - [BX, BY]) @ N2
    pairs = {
      "sole": np.abs(Pd[:, 1] - 5.0) < 1e-3,
      "rib1(s12)": (np.abs(sd - 12) < 2) & (nd < 2.1) & (nd > -1),
      "rib2(s19)": (np.abs(sd - 19) < 2) & (nd < 2.1) & (nd > -1),
      "jaw": np.abs(nd - 3.4) < 0.06,
      "bridge": np.abs(sd - 25.1) < 0.06,
    }
    pat = {}
    for k_, m_ in pairs.items():
      on = m_ & (cpd > 1e-6)
      pat[k_] = {
        "nodes_in_contact": int(on.sum()),
        "p_max_MPa": round(float(cpd[m_].max()), 1) if m_.any() else 0,
        "z_range": [
          round(float(Pd[on, 2].min()), 0),
          round(float(Pd[on, 2].max()), 0),
        ]
        if on.any()
        else None,
      }
    r["contact_pattern"] = pat
  # D1 seat rigid motion -> bar (plus the head's own deflection)
  ip = np.where(pad_face)[0]
  X0 = xyz[ip]
  Ud = U[iD][ip]
  A = np.zeros((3 * len(ip), 6))
  bvec = Ud.reshape(-1)
  c0 = X0.mean(axis=0)
  for k_, p in enumerate(X0 - c0):
    A[3 * k_ : 3 * k_ + 3, :3] = np.eye(3)
    A[3 * k_ : 3 * k_ + 3, 3:] = np.array(
      [[0, p[2], -p[1]], [-p[2], 0, p[0]], [p[1], -p[0], 0]]
    )
  sol = np.linalg.lstsq(A, bvec, rcond=None)[0]
  t, w = sol[:3], sol[3:]
  pb = np.array([G["X_BAR"], G["Y_C"], ZC]) - c0
  u_bar_mount = t + np.cross(w, pb)
  # pane patch rigid motion near the anchor (patch-boundary drift and tilt:
  # the patch is clamped at x -200 only), fitted and evaluated at the bar
  mp = np.where(
    (np.hypot(p_xyz[:, 0] - HX, p_xyz[:, 2] - HZ) < 30) & (p_xyz[:, 0] < -330)
  )[0]
  Xp = p_xyz[mp] - c0
  Ap = np.zeros((3 * len(mp), 6))
  for k_, p in enumerate(Xp):
    Ap[3 * k_ : 3 * k_ + 3, :3] = np.eye(3)
    Ap[3 * k_ : 3 * k_ + 3, 3:] = np.array(
      [[0, p[2], -p[1]], [-p[2], 0, p[0]], [p[1], -p[0], 0]]
    )
  sp = np.linalg.lstsq(Ap, U[iP][mp].reshape(-1), rcond=None)[0]
  u_pane = sp[:3] + np.cross(sp[3:], pb)
  head = np.array(HEAD[case]["bar_disp_mm(head only, seat fixed)"])
  r["bar_disp_mm"] = {
    "mount_rigid_motion_rel_pane": loc(u_bar_mount - u_pane),
    "head_on_fixed_seat": loc(head),
    "total_rel_pane": loc(u_bar_mount - u_pane + head),
    "pane_patch_rigid_motion_at_bar(subtracted)": loc(u_pane),
  }
  res[case] = r
  f = r["strip"].get("flange_z50..231", {})
  print(
    case,
    "screw %.0f N" % r["screw_tension_N"],
    "jacks",
    r["jack0_N"],
    r["jack1_N"],
    "| flange vm %.0f sss %.0f" % (f.get("vm", 0), f.get("sigma_ss_absmax", 0)),
    "| D1 vm max %.1f" % max(v["all"]["vm"]["max"] for v in r["D1"].values()),
    "| sole p %.1f" % r.get("sole_contact_pressure_max_MPa", -1),
    "| bar",
    r["bar_disp_mm"]["total_rel_pane"],
  )
res["_contact_force_blocks_last"] = contact_forces(
  os.path.join(RUN, "mount.dat")
)[-12:]
json.dump(res, open(os.path.join(RUN, "mount_results.json"), "w"), indent=1)
