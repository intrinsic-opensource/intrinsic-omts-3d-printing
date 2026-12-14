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
"""Hand calculations for design D (plain Python + numpy).

Run:  python3 -I research/door_gizmo/cad/D_final/calc_D.py
Reads out/build_D.json (geometry, masses); writes out/calc_D.json and prints
every number quoted in reviews/design_D.md section 5. All results are
estimates [E]: 2-D statics, beam formulas, datasheet strengths, a calibrated
magnet model. Nothing here was tested.
"""

import json
import math
import os

import numpy as np

if not hasattr(np, "trapezoid"):
  np.trapezoid = np.trapz

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = json.load(open(os.path.join(HERE, "out", "build_D.json")))
P = BUILD["params"]
R = {}


def hdr(t):
  print("\n== " + t)


# ------------------------------------------------------------------ inputs
XB, YC, ZC = P["X_BAR"], P["Y_C"], P["Z_C"]
XS, ZS = P["HOLE_X"], P["HOLE_Z"]  # anchor screw
XJ, ZJ = P["X_JACK"], P["Z_JACK"]  # foot jacks
XO = P["X_WO"]  # outboard sole edge (push pivot)
XI = P["X_I"]  # seat plane
LOADS = {
  "design pull": 30.0,
  "design push": -12.0,
  "proof pull": 45.0,
  "proof push": 0.0,
}  # rev 1: no push proof on the door
FUSE = {"pull": 48.0, "push": 16.6}  # rev 1: push at the strip <= 18 N
PETG = {"xy": 47.0, "z": 18.0}  # MPa, Prusament TDS (yield)
KT = 0.8  # 40-45 C knock-down [E]
R["inputs"] = {
  "bar": [XB, YC, ZC],
  "screw": [XS, ZS],
  "jacks": [XJ, ZJ],
  "pivot_x": XO,
  "loads": LOADS,
  "fuse_targets": FUSE,
  "PETG_MPa": PETG,
  "temp_knockdown": KT,
}

# ------------------------------------------------- 1. pull: screw + jacks
hdr("1. pull (+F_y): anchor screw S (tension) and two jacks J1, J2")
A = np.array([[-1.0, 1.0, 1.0], [-XS, XJ, XJ], [-ZS, ZJ[0], ZJ[1]]])
pull = {}
for name in ("design pull", "proof pull"):
  F = LOADS[name]
  rhs = -np.array([F, F * XB, F * ZC])
  S, J1, J2 = np.linalg.solve(A, rhs)
  sig_hole = 0.0955 * S  # Roark ratio (A: 12.8 MPa at 134 N)
  # pane bending between screw and jacks, width b 150 .. 250 mm
  m = (J1 + J2) * (XS - XJ) * -1.0
  sig_pane = [6 * abs(m) / (b * 9.0) for b in (150.0, 250.0)]
  pull[name] = {
    "F": F,
    "S_screw_N": round(S, 1),
    "J1_N": round(J1, 1),
    "J2_N": round(J2, 1),
    "pane_at_hole_MPa": round(sig_hole, 1),
    "pane_bending_b150_b250_MPa": [round(v, 1) for v in sig_pane],
  }
  print(name, pull[name])
F = FUSE["pull"]
S, J1, J2 = np.linalg.solve(A, -np.array([F, F * XB, F * ZC]))
pull["at pull fuse 48 N"] = {
  "S_screw_N": round(S, 1),
  "pane_at_hole_MPa": round(0.0955 * S, 1),
}
print("at the pull fuse", pull["at pull fuse 48 N"])
R["pull"] = pull

# --------------------------------------------------------- 2. push paths
hdr(
  "2. push (-F_y): red team's preloaded-joint model (redteam_scripts/"
  "push_statics.py), evaluated at the revised push levels"
)
import contextlib  # noqa: E402
import io  # noqa: E402

RT = os.path.join(
  HERE, "..", "..", "reviews", "redteam_scripts", "push_statics.py"
)
ns = {"__name__": "redteam"}
with contextlib.redirect_stdout(io.StringIO()):
  exec(open(RT).read(), ns)  # noqa: S102 (our own repo file)
solve = ns["solve"]
PUSH = {
  "design push (rev 1)": 12.0,
  "push fuse (rev 1)": 16.6,
  "old design push": 25.0,
  "old push fuse": 37.0,
}
CASES = {
  "screwed, ribs seated (set screws)": {},
  "rib 1 gap 0.09 (MC median after seating rib 2)": dict(gaps=(0.09, 0.0)),
  "glued (foam in the leg clamp)": dict(kl=500.0),
  "preload relaxed to 120 N": dict(P0=120.0),
}
push = {}
for pname, F in PUSH.items():
  rows = {}
  for cname, kw in CASES.items():
    r = solve(F, **kw)
    bend = {
      t: (r["bend"] / t**2 * 1.14, r["bend"] / t**2 * 1.4)
      for t in (1.0, 0.9, 0.8)
    }
    rows[cname] = {
      "V1_V2_N": r["V"],
      "bolt_S_N": r["S"],
      "screw_head_on_leg_T_s_N": r["Ts"],
      "leg_clamp_left_N": r["Cl"],
      "slips_mu0.3": r["slips_mu03"],
      "strip_bend_peak_MPa_t1.0": [round(v) for v in bend[1.0]],
      "strip_bend_peak_MPa_t0.9": [round(v) for v in bend[0.9]],
      "strip_bend_peak_MPa_t0.8": [round(v) for v in bend[0.8]],
      "SF_vs_140MPa_t0.9": round(140 / bend[0.9][1], 2),
      "pane_line_couple_MPa_w168_w60": [
        round(6 * F * 102 / (w * 9.0), 1) for w in (168.0, 60.0)
      ],
    }
  push[pname] = rows
  print(pname, json.dumps(rows["screwed, ribs seated (set screws)"]))
R["push"] = {
  "source": "redteam push_statics.solve (3-DOF, preload 167 N, "
  "kb 4.8 kN/mm, kf 20, kl 30 kN/mm, eta 0.5); peak = bend x "
  "1.14..1.4 (eccentricity and load concentration near the "
  "screw)",
  "cases": push,
}

# --------------------------------------------------- 3. radial, vertical
hdr("3. radial F_x and vertical F_z")
fx = 30.0
R["radial"] = {
  "F_x": fx,
  "pane_bearing_at_hole_MPa": round(fx / (3.0 * 3.0), 1),
  "pane_bearing_capacity_N": "250..690 (loads_and_physics s.6)",
  "flexure_force_at_stop_N": 14.2,
  "stop_tab_load_per_corner_N": round((fx - 14.2) / 2, 1),
  "extra_y_reaction_equiv_N": round(fx * (YC - 3.5) / (XS - XB), 1),
}
fz = 20.0
My = fz * (XS - XB)
R["vertical"] = {
  "F_z": fz,
  "M_y_at_anchor_Nm": round(My / 1000, 2),
  "end_couple_N(lever 80)": round(My / 80.0, 1),
  "screw_shank_bearing_MPa": round((fz + 4.0) / 9.0, 1),
}
print(R["radial"], R["vertical"])

# --------------------------------------------- 4. printed part stresses
hdr("4. printed parts (PETG, XY along the layers unless noted)")
pp = {}
lever_bar = abs(XB - XO)
t_link = P["SPINE_Y0"] - P["SEAT_CLR"] - (5.0 + P["SOLE_RELIEF"])
L_rail = P["Z1"] - P["Z0"]
for name, F in (("design 12", 12.0), ("fuse 16.6", 16.6)):
  m = F * (abs(XB - (XI - P["SPINE_T"] / 2))) / L_rail
  pp["floor link under the spine, push %s" % name] = 6 * m / t_link**2
for name, F in (("design", 30.0), ("proof", 45.0)):
  Sj = np.linalg.solve(A, -np.array([F, F * XB, F * ZC]))
  Jt = Sj[1] + Sj[2]
  b_net = L_rail - 3 * 38.0
  M = Jt * (abs(XJ - (-286.0)))
  pp["outrigger at the window waist, pull %s" % name] = (
    6 * M / (b_net * (P["OUT_Y"][1] - P["OUT_Y"][0]) ** 2)
  )
  # nut floor punching (interlayer shear 0.6 Z over 4 x (5.5 + 3) x 3)
  pp["nut floor punching, pull %s" % name] = Sj[0] / (4 * 8.5 * 3.0)
for name, F in (("design 12", 12.0), ("fuse 16.6", 16.6)):
  S = solve(F)["S"]  # red-team model bolt force
  pp["nut floor punching (2.5 floor), push %s" % name] = S / (
    4 * 8.5 * P["FLOOR"]
  )
# head (C's numbers scaled: C design 45 N, proof 70 N + 45 N F_z)
pp["head arm root, proof (C 16.0 MPa at 70 N + 45 N F_z, scaled)"] = (
  16.0 * (45.0 / 70.0) * 0.5 + 16.0 * (20.0 / 45.0) * 0.5
)
pp["head -x stop tab, F_x 30 N"] = 15.9 * ((fx - 14.2) / 2) / 28.0
mags = 230.0
pp["spine bending under the magnet preload"] = (
  6 * (mags * (P["SPINE_H"] / 4)) / 4 / (P["SPINE_H"] * P["SPINE_T"] ** 2)
)
sf = {}
for k_, s_ in pp.items():
  allow = PETG["z"] * 0.6 if "punching" in k_ else PETG["xy"]
  sf[k_] = {
    "MPa": round(s_, 2),
    "SF_raw": round(allow / s_, 1),
    "SF_40C": round(KT * allow / s_, 1),
  }
  print(
    "  %-62s %6.2f MPa  SF %5.1f (40 C %5.1f)"
    % (k_, s_, allow / s_, KT * allow / s_)
  )
R["printed"] = sf

# ----------------------------------------------------- 5. the fuse seat
hdr("5. magnetic breakaway seat")
lev = XI - XB
y_lo, y_hi = P["SPINE_Y0"], 20.0 + YC
y_m = P["MAG_Y"]
need = FUSE["pull"] * lev / (y_hi - y_m)
push_rel = need * (y_m - y_lo) / lev
MU0 = 4e-7 * math.pi


def bz_block(x, y, z, a, b, d, br):
  s = 0.0
  for kk, zk in enumerate((0.0, -d)):
    for i, xi in enumerate((a / 2, -a / 2)):
      for j, yj in enumerate((b / 2, -b / 2)):
        X, Y, Z = x - xi, y - yj, z - zk
        Rr = np.sqrt(X * X + Y * Y + Z * Z)
        s = s + (-1) ** (i + j + kk) * np.arctan2(X * Y, Z * Rr)
  return br / (4 * np.pi) * s


def pull_force(gap, a, b, d, br, n=241):
  ext = max(a, b) * 2 + 10 * gap + 0.02
  xs = np.linspace(-ext, ext, n)
  X, Y = np.meshgrid(xs, xs, indexing="ij")
  Bz = 2 * bz_block(X, Y, gap, a, b, d, br)
  return np.trapezoid(np.trapezoid(Bz**2 / (2 * MU0), xs, axis=1), xs)


def disc(gap_mm, d_mm, h_mm, br):
  a = d_mm * math.sqrt(math.pi) / 2 * 1e-3
  return pull_force(gap_mm * 1e-3, a, a, h_mm * 1e-3, br)


K = 60.8 / disc(0.03, 15, 8, 1.29)  # S-15-08-N (N42): 60.8 N
check = disc(0.03, 15, 3, 1.43) * K  # S-15-03-N52N: 37 N (vendor)
n_mag = len(P["MAG_DZ"])
curve = {
  g_: round(n_mag * disc(g_, 15, 8, 1.29) * K, 0)  # N42
  for g_ in (0.03, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0, 1.2)
}
gs = sorted(curve)
gap_target = None
for a_, b_ in zip(gs, gs[1:]):
  if curve[a_] >= need >= curve[b_]:
    gap_target = a_ + (curve[a_] - need) * (b_ - a_) / (curve[a_] - curve[b_])
slope = (curve[0.4] - curve[0.6]) / 0.2
R["fuse"] = {
  "lever_mm": lev,
  "pivot_edges_y": [y_lo, y_hi],
  "magnet_centroid_y": y_m,
  "sum_magnet_force_needed_N": round(need, 0),
  "release_pull_N": FUSE["pull"],
  "release_push_N": round(push_rel, 1),
  "model_K": round(K, 3),
  "model_check_S15x3N52_N(vendor 37)": round(check, 1),
  "n_magnets": n_mag,
  "N42_15x8_total_N_vs_gap_mm": curve,
  "gap_for_target_mm": round(gap_target, 2) if gap_target else None,
  "shim_on_pads_mm": round(gap_target - 0.3, 2) if gap_target else None,
  "N_per_0.065mm_kapton": round(slope * 0.065, 0),
  "pull_release_change_per_kapton_layer_N": round(
    slope * 0.065 * (y_hi - y_m) / lev, 1
  ),
  "with_Fx_outward_30N": {
    "pull": round((need - 30) * (y_hi - y_m) / lev, 1),
    "push": round((need - 30) * (y_m - y_lo) / lev, 1),
  },
  "F_z_release_N": round(need * (P["SPINE_H"] / 2) / lev, 0),
  "F_x_pulloff_N": round(need, 0),
  "sag_margin(weight moment ratio)": round(need * 70.0 / (1.9 * 75.0), 0),
  "temp_45C_change_pct": -3.0,
  "head_decel_for_push_release_m_s2": round(
    push_rel * lev / (0.187 * 1e3 * 0.08), 0
  ),
}
# printed breakaway pins (non-magnetic alternative)
pins = {}
for (yy, _), neck, name, F in zip(
  P["PINS"], P["PIN_NECK"], ("pull", "push"), (FUSE["pull"], push_rel)
):
  arm = (y_hi - yy) if name == "pull" else (yy - y_lo)
  T = F * lev / arm
  A_n = math.pi * neck**2 / 4
  pins[name] = {
    "pin_y": yy,
    "arm_mm": arm,
    "pin_tension_N": round(T, 0),
    "neck_dia_mm": neck,
    "neck_area_mm2": round(A_n, 2),
    "neck_stress_at_release_MPa(Z, mean 18)": round(T / A_n, 1),
    "release_range_N(Z 14..22)": [
      round(F * 14 / (T / A_n), 1),
      round(F * 22 / (T / A_n), 1),
    ],
  }
R["fuse"]["printed_pins"] = pins
print(json.dumps(R["fuse"], indent=1))

# ----------------------------------------------------- 6. anchor torque
hdr("6. anchor screw preload and torque (M3 8.8 into a steel DIN 562 nut)")
Kn = 0.2
rows = {}
for T in (0.08, 0.10, 0.15, 0.25):
  Fp = T / (Kn * 0.003)
  rows["%.2f N m" % T] = {
    "preload_N": round(Fp, 0),
    "PETG_under_nut_MPa": round(Fp / (5.5**2 - math.pi * 1.8**2), 1),
    "pane_under_washer_MPa(spread to d9)": round(
      Fp / (math.pi / 4 * (9**2 - 3.2**2)), 1
    ),
  }
R["torque"] = rows
print(json.dumps(rows, indent=1))

# ------------------------------------------------- 7. mass and inertia
hdr("7. mass, centre of mass, inertia about the real pin")
parts = BUILD["parts"]
hwm = BUILD["hardware_mass_g"]
PIN = np.array(P["HINGE"])
items = []
for nm, perim in (
  ("D1_mount", "mass_g_4perim_20pct"),
  ("D2_retainer", "mass_g_4perim_20pct"),
  ("D3_head_frame", "mass_g_3perim_15pct"),
  ("D4_bar", "mass_g_3perim_15pct"),
  ("D5_footpad_1", "mass_g_4perim_20pct"),
  ("D5_footpad_2", "mass_g_4perim_20pct"),
):
  items.append((nm, parts[nm][perim], parts[nm]["com"][:2]))
head_hw = sum(
  v
  for k_, v in hwm.items()
  if k_.startswith(
    ("MR126", "washer_DIN433", "shoulder", "nut_DIN934", "steel")
  )
)
mount_hw = sum(hwm.values()) - head_hw
items.append(
  ("head hardware (bearings, screws, steel discs)", head_hw, [XB + 30, YC])
)
items.append(
  ("mount hardware (magnets, anchors, jacks)", mount_hw, [-315.0, 20.0])
)
tot = sum(m for _, m, _ in items)
I = sum(
  m * 1e-3 * (np.hypot(*(np.array(c) - PIN)) * 1e-3) ** 2 for _, m, c in items
)
head_m = (
  parts["D3_head_frame"]["mass_g_3perim_15pct"]
  + parts["D4_bar"]["mass_g_3perim_15pct"]
  + head_hw
)
R["mass"] = {
  "items_g": {n: round(m, 1) for n, m, _ in items},
  "total_g": round(tot, 0),
  "head_g(released part)": round(head_m, 0),
  "I_about_pin_kgm2": round(I, 4),
  "door_I_nominal_kgm2": 0.0438,
  "hinge_sag_moment_added_Nm": round(
    sum(m for _, m, _ in items) * 9.81e-3 * 0.36, 2
  ),
  "door_sag_moment_Nm": 1.56,
}
print(json.dumps(R["mass"], indent=1))

# ------------------------------------- 8. mass budget and droop (rev 1)
hdr("8. mass budget, lighter variant, hinge couple")
lite = {
  "D1 (3 perimeters, 15 %)": parts["D1_mount"]["mass_g_3perim_15pct"],
  "D2": parts["D2_retainer"]["mass_g_3perim_15pct"],
  "D3 (3 perimeters, 15 %)": parts["D3_head_frame"]["mass_g_3perim_15pct"],
  "D4 (3 perimeters, 10 %, est.)": 24.0,
  "4 magnets N42 15x8 (instead of 5)": 4 * 10.7,
  "4 steel discs 15x2": 4 * 2.7,
  "bearings, shoulder screws, nuts, washers": 25.0,
  "anchors, seat set screws, inserts (no jacks: printed pads)": 6.0,
}
lite_tot = sum(lite.values())
R["mass"]["hinge_couple_Nm(total x 0.36 m)"] = round(tot * 9.81e-3 * 0.36, 2)
R["mass"]["lite_variant_g"] = {k: round(v, 1) for k, v in lite.items()}
R["mass"]["lite_total_g"] = round(lite_tot, 0)
R["mass"]["lite_hinge_couple_Nm"] = round(lite_tot * 9.81e-3 * 0.36, 2)
R["mass"]["lite_4_magnets_note"] = (
  "4 x N42 at a 0.3 mm gap give the pull release only with no shim; "
  "the push release then follows at the same 2.9 ratio"
)
print(json.dumps(R["mass"], indent=1))

json.dump(R, open(os.path.join(HERE, "out", "calc_D.json"), "w"), indent=1)
