# Copyright 2026 Intrinsic Innovation LLC
# Licensed under the Apache License, Version 2.0.
"""Independent re-derivation of calc_D.py numbers (cross-check for the FEM).

Run: python3 -I fem/scripts/handcheck.py   (from cad/D_final)
1. pull statics (screw + 2 jacks)            -> calc_D section 1
2. flange root bending, ribs-only bound      -> calc_D section 2 (b)
3. seat pad split under F_y                  -> design_D 6.1 / head FEM
4. flexure blade strain and stiffness at the stop
5. NEW: free body of the steel strip under the rib push. The strip can only
   be held against the pane by compression on its inner leg (x -353.6 ..
   -340.2) and by the screw head; the rib forces' line of action passes
   inboard of the leg, so the strip pries about the leg tip and the screw
   must take the difference (not in calc_D).
"""

import json
import math

X_B, Y_C, Z_C = -454.0, 28.0, 146.0
XS, ZS = -344.9, 131.5
XJ, ZJ = -255.0, (82.0, 210.0)
out = {}

# 1. pull
for F in (30.0, 45.0):
  J = F * (XS - X_B) / (XJ - XS)  # moment about the screw line
  S = F + J
  # split between the jacks: moments about the horizontal x axis at z_s
  J1 = (F * (Z_C - ZS) + J * (ZJ[1] - ZS)) / (ZJ[1] - ZJ[0])
  out["pull_%d" % F] = {
    "jacks_total": round(J, 1),
    "screw": round(S, 1),
    "J1": round(J1, 1),
    "J2": round(J - J1, 1),
  }

# 2. flange root, ribs only (calc_D: V_s ~ k_s arm_s, k_s ~ 1/s^3)
c = math.sqrt(0.5)
B = (-353.603, 4.0)
XO = -352.0


def sn(s, n):
  return (B[0] + c * (s - n), B[1] + c * (s + n))


arms = {}
for s in (12.0, 19.0):
  px, py = sn(s, 2.0)
  arms[s] = c * ((px - XO) + (py - 5.0)) - 1.5 * c
for F in (25.0, 35.0):
  M = F * (XO - X_B)
  w = {s: arms[s] / s**3 for s in arms}
  den = sum(w[s] * arms[s] for s in arms)
  V = {s: M * w[s] / den for s in arms}
  Mroot = sum(V[s] * s for s in arms)
  out["flange_ribs_only_push_%d" % F] = {
    "V_rib_N": {str(s): round(v, 0) for s, v in V.items()},
    "root_line_moment_Nmm_per_mm": round(Mroot / 168.0, 2),
    "sigma_root_t1.0_MPa": round(6 * Mroot / 168.0 / 1.0**2, 0),
  }

# 3. seat pads (rigid head): magnets 295 N at y 27, pads at y 12.5 / 46.5
for F in (30.0, -25.0, 45.0, -35.0):
  M = F * 129.0
  R_hi = (295 * (27 - 12.5) + M) / (46.5 - 12.5)
  out["pads_Fy_%+d" % F] = {
    "pad_lo": round(295 - R_hi, 1),
    "pad_hi": round(R_hi, 1),
  }

# 4. blades: guided cantilever, two per stage
t, b, L, E, d = 1.0, 22.0, 46.0, 1500.0, 10.5
out["blade"] = {
  "strain_at_stop": round(3 * t * d / L**2, 5),
  "stress_at_stop_MPa(E 1500)": round(3 * t * d / L**2 * E, 1),
  "k_stage_N_per_mm": round(2 * 12 * E * b * t**3 / 12 / L**3, 3),
}

# 5. strip free body under rib forces V along +n at the rib crests
n_hat = (-c, c)
P0 = (XS, 1.5)  # screw (head on the leg)
TIP = (-340.2, 2.0)  # leg tip: farthest compression point on the pane
res5 = {}
for s in (12.0, 19.0):
  qx, qy = sn(s, 2.0)
  rx, ry = qx - P0[0], qy - P0[1]
  Mz = rx * n_hat[1] - ry * n_hat[0]  # per unit V, about the screw
  C = Mz / (TIP[0] - P0[0])  # leg-tip compression per V
  S_extra = C - n_hat[1]  # screw tension per V (Fy sum)
  res5["rib_s%d" % s] = {
    "leg_tip_compression_per_V": round(C, 2),
    "screw_tension_per_V": round(S_extra, 2),
  }
out["strip_prying"] = res5
print(json.dumps(out, indent=1))
