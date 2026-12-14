# Copyright 2026 Intrinsic Innovation LLC
# Licensed under the Apache License, Version 2.0.
"""Post-process runs/head_<tag>: stresses per region, layer checks, bar
deflection, and the seat reactions handed to the mount model.

Run (from cad/D_final/fem): python3 -I scripts/post_head.py [c|f]
Writes runs/head_<tag>/head_results.json and runs/head_<tag>/seat_loads.json.
Layer normal of D3 = door y (printed on its y 48 face).
"""

import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import femlib as fl  # noqa: E402
from frd import read_frd_fast  # noqa: E402

FEM = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
TAG = sys.argv[1] if len(sys.argv) > 1 else "c"
SUB = sys.argv[2] if len(sys.argv) > 2 else ""  # "" or "_nl"
RUN = os.path.join(FEM, "runs", "head_" + TAG + SUB)
META = json.load(open(os.path.join(RUN, "head_meta.json")))
G = json.load(open(os.path.join(FEM, "geom", "geom_info.json")))
XB, YC, ZC, XI = G["X_BAR"], G["Y_C"], G["Z_C"], G["X_I"]
CASES = META["cases"]
S_XY, S_Z, KT = 47.0, 18.0, 0.8
TR_ = G["TRAVEL"]

ids, xyz, tets = fl.read_msh_tet10(os.path.join(FEM, "mesh", "D3_%s.msh" % TAG))
x, y, z = xyz.T
dz = np.abs(z - ZC)
REG = {
  "spine": x >= XI - 8.01,
  "arms": (x >= -426.5) & (x < XI - 8.01),
  "blades": ((np.abs(x + 464.5) <= 0.51) | (np.abs(x + 443.5) <= 0.51))
  & (dz >= 68.5 - 1e-3)
  & (dz <= 114.5 + 1e-3),
  "stages": (np.abs(x - XB) <= 11.01) & (dz >= 53.49) & (dz <= 68.5),
}
REG["corner_frame"] = (x < -426.5) & ~REG["blades"] & ~REG["stages"]
# nodes near loads / supports (artefact zones): rib crests, lips, stop faces,
# seat pads, cones, counterbores, magnet pockets
near = np.zeros(len(ids), bool)
r_b = np.hypot(x - XB, y - YC)
near |= (r_b < 7.5) & (dz > 52) & (dz < 63)  # bearing pocket + lip
near |= np.abs(x - XI) < 1.5  # seat face
for yy, dzc in G["CONES"] + G["LOCKS"]:
  near |= np.hypot(y - yy, z - (ZC + dzc)) < 5.0
near |= (np.abs(x - (XB - 21.5)) < 1.5) | (np.abs(x - (XB + 21.5)) < 1.5)

steps = read_frd_fast(os.path.join(RUN, "head.frd"))
assert len(steps) == len(CASES), len(steps)
rf_all = fl.read_dat_rf(os.path.join(RUN, "head.dat"))
pos = {n: i for i, n in enumerate(ids)}


def loc(i):
  return [round(float(v), 1) for v in xyz[i]]


def summarize(S, mask):
  out = {}
  vm = fl.vm(S)
  pr = fl.principal(S)
  s1 = pr[:, 2]
  syy = S[:, 1]
  til = np.hypot(S[:, 3], S[:, 4])  # Sxy, Syz: interlayer shear
  zidx = np.sqrt((np.maximum(syy, 0) / S_Z) ** 2 + (til / (0.6 * S_Z)) ** 2)
  for key, m in (("all", mask), ("away_from_loads", mask & ~near)):
    if not m.any():
      continue
    ii = np.where(m)[0]
    d = {}
    for nm, v in (
      ("vm", vm),
      ("s1", s1),
      ("s_layer_normal", syy),
      ("tau_interlayer", til),
      ("z_index", zidx),
    ):
      j = ii[np.nanargmax(v[ii])]
      d[nm] = {"max": round(float(v[j]), 3), "at": loc(j)}
    d["SF_xy"] = round(S_XY / d["vm"]["max"], 1)
    d["SF_xy_40C"] = round(KT * S_XY / d["vm"]["max"], 1)
    d["SF_z_40C"] = round(KT / max(d["z_index"]["max"], 1e-9), 1)
    out[key] = d
  return out


res = {}
seat = {}
pad_y = {"lo": (11.0, 14.0), "hi": (45.0, 48.0)}
crest_nodes = {}
for s in (1, -1):
  zr = sorted((ZC + s * 54.1, ZC + s * 57.8))
  m = (np.abs(r_b - 6.05) < 0.06) & (z >= zr[0]) & (z <= zr[1])
  crest_nodes[s] = np.where(m)[0]
for k, (case, st) in enumerate(zip(CASES, steps)):
  sid, S = st["STRESS"]
  uid, U = st["DISP"]
  keep = np.isin(sid, ids)
  S = S[keep]
  assert (sid[keep] == ids).all()
  r = {"regions": {nm: summarize(S, m) for nm, m in REG.items()}}
  R_ = META["REF"]
  ul = {int(n): i for i, n in enumerate(uid)}
  ur = {nm: U[ul[R_[nm][0]]] for nm in R_}
  ub = 0.5 * (ur["BRG0"] + ur["BRG1"])
  r["bar_disp_mm(head only, seat fixed)"] = [round(float(v), 4) for v in ub]
  sep = (ur["BRG1"] - ur["BRG0"])[2]
  r["bar_tie_N(stages pulled apart)"] = round(
    max(0.0, sep - META["PLAY"]) * META["K_TIE"], 1
  )
  r["stage_rel_travel_x_mm"] = {
    kc: round(float((ur["BRG%d" % kc] - ur["TAB%d" % kc])[0]), 2)
    for kc in (0, 1)
  }
  r["stop_force_N"] = {}
  for kc in (0, 1):
    gt = TR_ + (ur["BRG%d" % kc] - ur["TAB%d" % kc])[0]
    gp = TR_ - (ur["BRG%d" % kc] - ur["POST%d" % kc])[0]
    r["stop_force_N"]["corner%d" % kc] = round(
      1e5 * max(0, -gt) - 1e5 * max(0, -gp), 1
    )
  if "TOSTRAIN" in st:
    eid_, E = st["TOSTRAIN"]
    E = E[np.isin(eid_, ids)]
    bl = REG["blades"]
    e = fl.principal(E)
    r["blade_strain_max_principal"] = round(float(np.nanmax(np.abs(e[bl]))), 5)
  # reactions
  title, rf = rf_all[k]
  ids_rf = np.array(list(rf.keys()))
  F = -np.array(list(rf.values()))  # force of the head on D1
  P = xyz[[pos[n] for n in ids_rf]]
  sl = {}
  onpad = np.abs(P[:, 0] - XI) < 1e-3
  for nm, (y0, y1) in pad_y.items():
    m = onpad & (P[:, 1] >= y0 - 1e-3) & (P[:, 1] <= y1 + 1e-3)
    yc, w, h = 0.5 * (y0 + y1), y1 - y0, 140.0
    Fx = F[m, 0].sum()
    My = (F[m, 0] * (P[m, 1] - yc)).sum()
    Mz = (F[m, 0] * (P[m, 2] - ZC)).sum()
    A, Iy, Iz = w * h, h * w**3 / 12, w * h**3 / 12
    sl["pad_" + nm] = {
      "y": [y0, y1],
      "z": [76.0, 216.0],
      "Fx": Fx,
      "p0": Fx / A,
      "dp_dy": My / Iy,
      "dp_dz": Mz / Iz,
      "p_min": Fx / A - abs(My / Iy) * w / 2 - abs(Mz / Iz) * h / 2,
      "p_max": Fx / A + abs(My / Iy) * w / 2 + abs(Mz / Iz) * h / 2,
    }
  for i, (yy, dzc) in enumerate(G["CONES"]):
    m = (
      ~onpad
      & (np.hypot(P[:, 1] - yy, P[:, 2] - (ZC + dzc)) < 3.7)
      & (P[:, 0] > XI - 3.1)
    )
    sl["cone%d" % i] = {"y": yy, "z": ZC + dzc, "F": F[m].sum(axis=0).tolist()}
  for i, (yy, dzc) in enumerate(G["LOCKS"]):
    m = (np.abs(P[:, 0] - (XI - 8 + 3.3)) < 0.02) & (
      np.hypot(P[:, 1] - yy, P[:, 2] - (ZC + dzc)) < 3.2
    )
    sl["lock%d" % i] = {"y": yy, "z": ZC + dzc, "F": F[m].sum(axis=0).tolist()}
  sl["total_on_D1"] = F.sum(axis=0).tolist()
  seat[case] = sl
  r["seat"] = {
    k2: (
      round(v["Fx"], 1)
      if "Fx" in v
      else [round(c, 1) for c in v["F"]]
      if "F" in v
      else v
    )
    for k2, v in sl.items()
  }
  r["pad_pressure_range_MPa"] = {
    k2: [round(sl[k2]["p_min"], 3), round(sl[k2]["p_max"], 3)]
    for k2 in ("pad_lo", "pad_hi")
  }
  res[case] = r
  print(
    case,
    "vm(all) max %.2f" % max(r["regions"][n]["all"]["vm"]["max"] for n in REG),
    "bar",
    r["bar_disp_mm(head only, seat fixed)"],
    "pads",
    r["pad_pressure_range_MPa"],
  )
json.dump(res, open(os.path.join(RUN, "head_results.json"), "w"), indent=1)
json.dump(seat, open(os.path.join(RUN, "seat_loads.json"), "w"), indent=1)
