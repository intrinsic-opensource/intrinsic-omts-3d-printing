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
"""Hand calculations for design E rev 3 (held by shape, no screws).

Run:  python3 -I research/door_gizmo/cad/E_final/calc_E.py
Reads out/build_E.json (and out/check_E.json for the cap seat area if it
exists); writes out/calc_E.json. 2-D statics in the plan section, beam
formulas, datasheet-class strengths: all estimates [E]. Nothing was tested.

Glued strip: the leg is INSIDE the door (behind the pane, on 1 mm foam tape
on the pane's inner face); the U-bend wraps the pane's free edge; the flange
leaves the U at 45 deg on the outside. A pull on the flange presses the leg
onto the pane through the tape (COMPRESSION), as a hand pulling the handle.
(Rev 2's calc called it tension: wrong, corrected here.)

Pull: E1 is a rail on the strip. Contacts: rib under the flange (pushes the
flange +n), lip on the U-bend's outer face (pushes the U +x), felt pad on
the pane (pivot). Three contacts, three equations: solved exactly.
"""

import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
B = json.load(open(os.path.join(HERE, "out", "build_E.json")))
P = B["params"]
CHK = {}
if os.path.exists(os.path.join(HERE, "out", "check_E.json")):
  CHK = json.load(open(os.path.join(HERE, "out", "check_E.json")))
R = {}
XB, YB, ZB = B["bar_centre"]
c45 = math.sqrt(0.5)
CX0, CY0 = P["B"][0], P["B"][1] + P["STACK_DY"]
N_HAT = (-c45, c45)


def sn(s, n):
  return (CX0 + c45 * (s - n), CY0 + c45 * (s + n))


def solve3(a, b):
  """Solve a 3x3 linear system (Cramer)."""

  def det(m):
    return (
      m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
      - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
      + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )

  d = det(a)
  out = []
  for k in range(3):
    m = [row[:] for row in a]
    for i in range(3):
      m[i][k] = b[i]
    out.append(det(m) / d)
  return out


def equilibrium(contacts, f_ext, p_ext):
  """contacts: [(point, unit direction of the force ON the block)];
  f_ext at p_ext. Returns the three magnitudes (>= 0 = compression)."""
  a = [
    [c[1][0] for c in contacts],
    [c[1][1] for c in contacts],
    [c[0][0] * c[1][1] - c[0][1] * c[1][0] for c in contacts],
  ]
  b = [-f_ext[0], -f_ext[1], -(p_ext[0] * f_ext[1] - p_ext[1] * f_ext[0])]
  return solve3(a, b)


RIB = sn(P["RIB_S"], 2.0)
TH_L = math.radians(170.0)
LIP = (CX0 + 3.0 * math.cos(TH_L), CY0 + 3.0 * math.sin(TH_L))
LIP_DIR = (math.cos(TH_L), math.sin(TH_L))  # U pushes block outwards
PAD = (sum(P["PAD_X"]) / 2, P["PANE_Y"])
W_CORNER = (
  sn((P["UNDERSIDE_Y"] - CY0) / c45 - P["N_WEDGE"], P["N_WEDGE"])[0],
  P["UNDERSIDE_Y"],
)
L_RIB = 240.0 - P["Z_BOT"]  # rib on the flange: z 82.2 .. ~240 (s 12)
L_LIP = P["STRIP_TOP_Z"] - P["Z_BOT"]
FORCES = {
  "opening low": 1.6,
  "design pull (opening high)": 12.0,
  "arm limit (software)": 30.0,
}
E_PETG, PETG_XY, PETG_Z, KT = 2000.0, 47.0, 18.0, 0.8
MASS_KG = 0.20  # rev 4: one print, ≈ 196 g + felt

R["geometry"] = {
  "rib_contact": [round(v, 2) for v in RIB],
  "lip_contact_170deg": [round(v, 2) for v in LIP],
  "pad": PAD,
  "bar": [XB, YB],
}

pull = {}
for name, F in FORCES.items():
  nr, lp, rp = equilibrium(
    [(RIB, (c45, -c45)), (LIP, LIP_DIR), (PAD, (0.0, 1.0))], (0.0, F), (XB, YB)
  )
  # forces ON the strip = minus the strip's forces on the block
  fx = -(nr * c45 + lp * LIP_DIR[0])
  fy = -(-nr * c45 + lp * LIP_DIR[1])
  m_root = nr * P["RIB_S"] / L_RIB
  pull[name] = {
    "F_bar_N": F,
    "rib_N": round(nr, 1),
    "lip_N": round(lp, 1),
    "pad_N": round(rp, 1),
    "all_contacts_compressive": nr > 0 and lp > 0 and rp > 0,
    "net_on_strip_N(x, y)": [round(fx, 1), round(fy, 1)],
    "flange_root_MPa(t 1.0 / 0.8)": [
      round(6 * m_root / t**2, 1) for t in (1.0, 0.8)
    ],
    "rib_line_load_N_per_mm": round(nr / L_RIB, 2),
    "lip_line_load_N_per_mm": round(lp / L_LIP, 2),
    "tape_compression_MPa(1420 / upper pad 710 mm2)": [
      round(fy / 1420.0, 3),
      round(fy / 710.0, 3),
    ],
    "tape_shear_MPa(x, 1420 mm2)": round(abs(fx) / 1420.0, 3),
    "pad_pressure_MPa": round(rp / (12.0 * (L_LIP - 8)), 4),
    "pane_bending_pad_to_leg_MPa(b 250 / 150)": [
      round(6 * rp * (PAD[0] - (-346.0)) / (b * 9.0), 1) for b in (250.0, 150.0)
    ],
  }
R["pull"] = pull

# no pad: the bar moment has no pivot on the pane -> the underside lands
nr, lp, pl = equilibrium(
  [
    (RIB, (c45, -c45)),
    (LIP, LIP_DIR),
    ((-285.0, P["UNDERSIDE_Y"]), (0.0, 1.0)),
  ],
  (0.0, 12.0),
  (XB, YB),
)
R["no_pad_12N"] = {
  "note": "without felt the hard underside corner "
  "(1.5 mm off the pane) lands on the pane after "
  "a 1.5 mm rock: same forces, point contact; "
  "keep the felt",
  "rib_N": round(nr, 1),
  "lip_N": round(lp, 1),
  "corner_N": round(pl, 1),
}

# push (forbidden): the pad lifts, the underside's outboard corner lands on
# the pane (1.5 mm gap), the rib pulls the flange off the pane
push = {}
for F in (5.0, 12.0, 30.0):
  nr, lp, pl = equilibrium(
    [(RIB, (c45, -c45)), (LIP, LIP_DIR), (W_CORNER, (0.0, 1.0))],
    (0.0, -F),
    (XB, YB),
  )
  push["%g N" % F] = {
    "rib_N": round(nr, 1),
    "lip_N": round(lp, 1),
    "pane_corner_N": round(pl, 1),
    "contacts_compressive": nr > 0 and lp > 0 and pl > 0,
    "flange_root_MPa(t 1.0 / 0.8)": [
      round(6 * abs(nr) * P["RIB_S"] / L_RIB / t**2, 0) for t in (1.0, 0.8)
    ],
    "pane_edge_line_load_N_per_mm": round(abs(pl) / L_LIP, 2),
  }
R["push_if_it_happened"] = push

# grip: two spring tongues, pimple at the free end
t, w = P["T_WALL"], P["TONGUE_Z"][0][1] - P["TONGUE_Z"][0][0]
L = P["TONGUE_S"][1] - (P["TONGUE_S"][0] + 1.0)
k = 3 * E_PETG * (w * t**3 / 12) / L**3
d_cad = 1.0 - (P["PIMPLE_N"] - P["RIB_CREST_N"])  # flange 1.0 thick
d_lo, d_hi = d_cad - 0.1, d_cad + 0.1 + 0.2 + 0.15
grip = {
  "tongue": {
    "t_mm": t,
    "width_mm": w,
    "length_to_pimple_mm": L,
    "k_N_per_mm(E 2000)": round(k, 1),
  },
  "interference_mm": {
    "CAD": round(d_cad, 2),
    "range": [round(d_lo, 2), round(d_hi, 2)],
    "stack": "flange 1.0 +/-0.1; pimple and rib crests print "
    "0..+0.1 each; slot faces shrink 0..0.15",
  },
  "cases": {},
}
for lab, d in (("min", d_lo), ("expected", d_cad + 0.15), ("max", d_hi)):
  n = k * d
  eps = 1.5 * d * t / L**2
  grip["cases"][lab] = {
    "delta_mm": round(d, 2),
    "N_per_tongue": round(n, 1),
    "strain_pct": round(100 * eps, 2),
    "stress_MPa": round(E_PETG * eps, 1),
    "hold_against_lift_N(mu 0.2 / 0.35, 2 tongues, + weight)": [
      round(2 * mu * 2 * n + MASS_KG * 9.81, 1) for mu in (0.2, 0.35)
    ],
    "threading_force_N(mu 0.35, 1 / 2 tongues engaged)": [
      round(2 * 0.35 * n, 1),
      round(2 * 0.35 * 2 * n, 1),
    ],
    "pimple_hertz_pmax_MPa(line 6 mm, R 0.5 crest)": round(
      2
      * (n / 6.0)
      / (
        math.pi * math.sqrt(4 * (n / 6.0) * P["PIMPLE_FR"] / (math.pi * 2200.0))
      ),
      0,
    ),
  }
grip["note"] = (
  "strain <= 2 % at the max interference (one install); the "
  "sustained strain relaxes the grip over months at 35..45 C "
  "(PETG creep) [unverified]; too loose: one layer of 0.06..0.1 "
  "mm Kapton or aluminium tape on each pimple; too tight: file "
  "the pimple 0.1 mm at a time"
)
R["grip"] = grip

seat_area = CHK.get("gaps", {}).get(
  "cap seat: strip top-end area under the cap (mm2)", 2.5
)
R["cap_seat"] = {
  "area_mm2": round(seat_area, 2),
  "weight_N": round(MASS_KG * 9.81, 2),
  "bearing_MPa(weight / +20 N down)": [
    round(MASS_KG * 9.81 / max(seat_area, 0.1), 1),
    round((MASS_KG * 9.81 + 20) / max(seat_area, 0.1), 1),
  ],
}

arm = {}
H = B["hinge"]
d_core = H["core_d"]
span = B["z_arm_inner"][1] - B["z_arm_inner"][0]
I_core = math.pi * d_core**4 / 64
W_core = math.pi * d_core**3 / 32
for name, F in (("design 12 N", 12.0), ("arm limit 30 N", 30.0)):
  mr = F / 2 * (-XB - 341.0)
  t_arm = P["ARM_Y"][1] - P["ARM_Y"][0]
  s_arm = 1.3 * 6 * mr / (P["ARM_T"] * t_arm**2)
  m_core = F * span / 4  # worst: all load at mid-span
  arm[name] = {
    "arm root (R4, Kt 1.3, in-layer)": {
      "MPa": round(s_arm, 2),
      "SF_40C": round(KT * PETG_XY / s_arm, 1),
    },
    "core bending, load at mid-span, simply supported MPa (in-layer)": round(
      m_core / W_core, 1
    ),
    "core SF vs PETG XY 47 MPa at 40 C": round(
      KT * PETG_XY / (m_core / W_core), 1
    ),
    "core bending, realistic (bar stiff, load at the bar ends) MPa": round(
      (F / 2) * 1.8 / W_core * 2, 2
    ),
    "core shear MPa": round(F / 2 / (math.pi / 4 * d_core**2), 2),
    "core deflection worst case mm (E 2000)": round(
      F * span**3 / (48 * 2000.0 * I_core), 2
    ),
    "bearing pressure on the core MPa (projected, 140.9 x 10)": round(
      F / (B["bar_length"] * d_core), 3
    ),
    "bar bending MPa (40 x 16 with the bore, in-layer)": round(
      6
      * (F * B["bar_length"] / 4)
      / (
        40.0 * 16.0**2
        - 6 * math.pi * (d_core / 2 + H["radial_gap"]) ** 4 / (4 * 8.0)
      ),
      2,
    ),
    "spin friction mNm (mu 0.3, r 5)": round(0.3 * F * d_core / 2, 1),
  }
# gripper squeeze on the 16 mm faces: the 2.6 mm wall over the 10.8 bore
# as a fixed-fixed plate strip, 40 N over a 30 mm grasp length
t_w = H["bar_wall_16_side"]
I_w = 30.0 * t_w**3 / 12
span_w = 2 * (d_core / 2 + H["radial_gap"])
arm["grip squeeze 40 N"] = {
  "wall mm": t_w,
  "wall deflection mm": round(40.0 * span_w**3 / (192 * 2000.0 * I_w), 4),
  "note": "vs the 0.40 radial gap: the squeeze cannot bind the bar",
}
arm["bar wall"] = {
  "16 side, round bore mm": H["bar_wall_16_side"],
  "at the bore roof flat mm": H["bar_wall_at_bore_roof"],
  "40 side mm": round(20 - d_core / 2 - H["radial_gap"], 2),
}
nt = H["tabs"]
tab_a = P["TAB_NECK"][0] * P["TAB_NECK"][1]
arm["break-away tabs"] = {
  "count": nt,
  "neck area mm2": tab_a,
  "break torque N m (PETG 30 MPa across layers, r 5.4)": round(
    nt * tab_a * 30.0 * (d_core / 2 + H["radial_gap"]) / 1000, 2
  ),
  "force at the bar edge N (20 mm lever)": round(
    nt * tab_a * 30.0 * (d_core / 2 + H["radial_gap"]) / 20.0, 0
  ),
  "note": "the neck is at the bar's bore floor: the tabs break there; the "
  "stubs stay on the core's flat, 0.7 mm inside the bearing circle",
}
arm["axial"] = (
  "bar ends 1.8 mm from the arms; the bore mouth meets the "
  "root cones after ≈ 0.7 mm: axial play ≈ 1.4 mm total"
)
R["arms_hinge"] = arm
# G: the marker plate
PLT = B.get("plate")
if PLT:
  t_p, w_p = P["PLATE_T"], P["PLATE_W"]
  x_top2 = P["PAD_X"][1] - (P["Y_TOP"] - P["END_Y"])
  r_g = P["PLATE_GUSSET_R"]
  x_free0 = x_top2 + t_p + r_g / math.tan(math.radians(22.5))  # gusset end
  L_c = PLT["x"][1] - x_free0
  I_p = w_p * t_p**3 / 12
  k = 3 * E_PETG * I_p / L_c**3
  m_free = L_c * w_p * t_p * 1.27e-3
  bar_top_y = YB + math.hypot(P["BAR_W"] / 2, P["BAR_T"] / 2)
  bar_edge_x = XB + math.hypot(P["BAR_W"] / 2, P["BAR_T"] / 2)
  R["marker_plate"] = {
    "plate": PLT,
    "free cantilever from the gusset mm": round(L_c, 1),
    "stiffness at the free edge N/mm": round(k, 3),
    "free-edge deflection under 1 N mm": round(1 / k, 1),
    "mass of the free part g (solid 1 mm)": round(m_free, 1),
    "sag under its own weight in use": "0: the plate is vertical, gravity "
    "acts in its plane",
    "door-swing inertia (3 rad/s2 at 0.28 m) tip deflection mm": round(
      (m_free / 1000 * 3 * 0.28) / k, 3
    ),
    "label (paper 80 g/m2 + tape) mass g": round(0.08 * 0.01 * 1000 * 1.5, 1),
    "print flatness": "PETG 1 mm on PEI: ±0.1..0.2 mm over 100 mm typical "
    "[E]: marker normal error ≤ 0.1 deg",
    "optional back rib (2 x 3 mm along the free and lower edges)": "≈ 6 x stiffer; not in the default (user set 1.0 mm flat)",
    "camera occlusion": "only rays from the arm side (-x) grazing the plate "
    "at < %.1f deg can touch the bar's sweep; the arms "
    "(y <= 38) never stand in front of the plate"
    % (
      math.degrees(math.atan2(bar_top_y - P["Y_TOP"], PLT["x"][0] - bar_edge_x))
    ),
  }
parts = B["parts"]
R["mass_estimate"] = {
  "printed_g(shell model)": round(
    sum(v["mass_g_4perim_25pct"] for v in parts.values()), 1
  ),
  "hardware_g": round(sum(B["hardware_mass_g"].values()) + 1.5, 1),
  "note": "rev 4: hardware = felt only",
}
print(json.dumps(R, indent=1))
json.dump(R, open(os.path.join(HERE, "out", "calc_E.json"), "w"), indent=1)
