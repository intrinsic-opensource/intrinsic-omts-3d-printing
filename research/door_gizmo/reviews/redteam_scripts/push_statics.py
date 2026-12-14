"""Red-team recomputation of design D's push (-F_y) load path.

Run: python3 -I push_statics.py   (numpy only)
Plan-section (x-y) model, totals over the rail. door_link mm, N.
Bodies: mount D1 (rigid, pivots on its outboard sole edge O), handle strip
(rigid leg+bend, flange as a cantilever spring), pane (rigid except a local
spring k_p at the hole). Contacts: ribs (gap g_i), bolt joint (preload P0,
two clamped interfaces: mount floor/pane and leg/pane), leg tip on the pane.
Everything here is an estimate [E]; the point is the structure of the
result, not the third digit.
"""

import math

import numpy as np

c45 = math.sqrt(0.5)
B = np.array([-353.603, 4.0])  # bend centre
O = np.array([-352.0, 5.0])  # mount push pivot (sole edge)
TIP = np.array([-340.232, 2.0])  # leg tip on the pane inner face
XS = -344.9  # anchor screw axis
XB = -454.0  # bar
L_RAIL = 168.0


def sn(s, n):
  return B + c45 * np.array([s - n, s + n])


def lever(p, q):
  """moment arm about q of a unit force along +n=(-c45,c45) through p"""
  r = p - q
  return c45 * (r[0] + r[1])


ribs = [12.0, 19.0]
cp = [sn(s, 2.0) for s in ribs]  # contact on flange inner face
aM = [lever(p, O) for p in cp]  # mount: force -n, CW about O
aS = [lever(p, TIP) for p in cp]  # strip: force +n, CCW about tip
a_screw_M = XS - O[0]  # 7.1
a_screw_S = TIP[0] - XS  # 4.67
lev_bar = O[0] - XB  # 102
print("== 1. levers")
print("rib contact points", [np.round(p, 2).tolist() for p in cp])
print("mount arms about O (design_D uses 9.1/16.1):", np.round(aM, 2))
print("strip arms about the leg tip:", np.round(aS, 2))
print(
  "line of action of each rib force crosses y=2 at x =",
  [round(p[0] + (p[1] - 2.0), 1) for p in cp],
  "(leg spans -353.6..-340.2): the resultant is NOT on the leg",
)
print(
  "screw head force needed per N of rib force (strip equilibrium):",
  [round(a / a_screw_S, 2) for a in aS],
)

# ---- 2. rigid statics bounds
print(
  "\n== 2. rigid statics: screw tension needed by the STRIP (T_s) and by "
  "the MOUNT (T_m)"
)
for F in (25.0, 35.0, 37.0, 45.0):
  M = F * lev_bar
  for name, share in (
    ("rib1 only", (1, 0)),
    ("rib2 only", (0, 1)),
    ("D split 157:70", (157, 70)),
  ):
    # rib forces scaled so that ribs carry all of M (screw path zero on mount)
    w = np.array(share, float)
    k = M / (w @ np.array(aM))
    V = k * w
    Ts = (V @ np.array(aS)) / a_screw_S
    print(
      f"F {F:4.0f} N  {name:15s} V1 {V[0]:5.0f} V2 {V[1]:5.0f}  "
      f"T_s(strip) {Ts:5.0f} N   (design_D: screw 43 N at 25 N)"
    )

# ---- 3. friction: can the seated ribs stay seated?
print(
  "\n== 3. x-equilibrium of the mount: rib reaction pushes it +x by "
  "0.707*sum(V)"
)
for mu in (0.2, 0.3, 0.4):
  for P0 in (120.0, 167.0):
    # slip if 0.707 V > mu (F + 0.707 V + P0)  ->  V_slip
    for F in (25.0,):
      Vs = mu * (F + P0) / (c45 * (1 - mu))
      print(
        f"mu {mu} P0 {P0:.0f}: ribs slip the mount +x above sum(V) = "
        f"{Vs:5.0f} N (design push needs about 200..250 N)"
      )

# ---- 4. elastic model with preloaded bolt joint
E_ST = 200000.0 / (1 - 0.3**2)


def k_flange(s, eta, t=1.0):
  # cantilever from the tangent point, effective length s+1 (part of bend)
  return 3 * E_ST * (t**3 / 12.0) / (s + 1.0) ** 3 * L_RAIL * eta


def solve(
  F,
  P0=167.0,
  kb=4800.0,
  kf=20000.0,
  kl=30000.0,
  kp=960.0,
  eta=0.5,
  gaps=(0.0, 0.0),
  t=1.0,
):
  kr = [k_flange(s, eta, t) for s in ribs]

  def forces(x):
    th, ph, w = x
    um = a_screw_M * th - w
    us = a_screw_S * ph + w
    S = max(P0 + kb * (um + us), 0.0)
    Cf = max(P0 - kf * um, 0.0)
    Cl = max(P0 - kl * us, 0.0)
    V = [kr[i] * max(th * aM[i] - ph * aS[i] - gaps[i], 0.0) for i in (0, 1)]
    return um, us, S, Cf, Cl, V

  def res(x):
    th, ph, w = x
    um, us, S, Cf, Cl, V = forces(x)
    Tm = S - Cf
    Ts = S - Cl
    r1 = F * lev_bar - (V[0] * aM[0] + V[1] * aM[1] + a_screw_M * Tm)
    r2 = (V[0] * aS[0] + V[1] * aS[1]) - a_screw_S * Ts
    r3 = kp * w - (Cl - Cf)
    return np.array([r1, r2, r3])

  x = np.array([1e-3, 1e-4, 0.0])
  for _ in range(200):
    r = res(x)
    J = np.zeros((3, 3))
    for j in range(3):
      d = np.zeros(3)
      d[j] = 1e-7
      J[:, j] = (res(x + d) - r) / 1e-7
    dx = np.linalg.lstsq(J, -r, rcond=None)[0]
    x = x + 0.7 * dx
    if np.max(np.abs(r)) < 1e-6:
      break
  um, us, S, Cf, Cl, V = forces(x)
  Mroot = V[0] * ribs[0] + V[1] * ribs[1]
  # max moment in the bend: distance from the bend mid-surface to each line
  dmax = []
  for p in cp:
    phis = np.radians(np.linspace(135, 270, 136))
    q = B[None, :] + 2.5 * np.c_[np.cos(phis), np.sin(phis)]
    d = np.abs((q[:, 0] + q[:, 1]) - (p[0] + p[1])) * c45
    dmax.append(d.max())
  Mbend = V[0] * dmax[0] + V[1] * dmax[1]
  sig_root = 6 * Mroot / (L_RAIL * t * t)
  sig_bend = 1.17 * 6 * Mbend / (L_RAIL * t * t)  # curved-beam inner fibre
  slip = c45 * sum(V) > 0.3 * (F + c45 * sum(V) + S)
  return dict(
    V=[round(v) for v in V],
    S=round(S),
    Tm=round(S - Cf),
    Ts=round(S - Cl),
    Cf=round(Cf),
    Cl=round(Cl),
    bar_mm=round(x[0] * lev_bar, 2),
    root=round(sig_root),
    bend=round(sig_bend),
    slips_mu03=bool(slip),
    th=x[0],
  )


print(
  "\n== 4. elastic model (preloaded joint). sigma = uniform over 168 mm "
  "(design_D's own assumption), t 1.0"
)
hdr = "case                                   V1   V2    S  T_m  T_s  C_l  root bend slip"
print(hdr)
cases = [
  ("D baseline: screwed, eta .5, gaps 0", {}),
  ("eta 1.0 (flange fully effective)", dict(eta=1.0)),
  ("eta 0.25 (strip twists, see text)", dict(eta=0.25)),
  ("rib2 gap 0.09 (MC median)", dict(gaps=(0.0, 0.09))),
  ("rib2 gap 0.24 (MC 95 %)", dict(gaps=(0.0, 0.24))),
  ("both ribs gap 0.15 (C_RIB, unseated)", dict(gaps=(0.15, 0.15))),
  ("no DIN 6796 (kb 50 kN/mm)", dict(kb=50000.0)),
  ("glued: foam in leg clamp (kl 500)", dict(kl=500.0)),
  ("preload relaxed to 120 N", dict(P0=120.0)),
  ("pane 3x stiffer locally (kp 2900)", dict(kp=2900.0)),
]
for F in (25.0, 37.0):
  print(f"-- push F = {F} N at the bar")
  for name, kw in cases:
    r = solve(F, **kw)
    print(
      f"{name:38s} {r['V'][0]:4d} {r['V'][1]:4d} {r['S']:4d} "
      f"{r['Tm']:4d} {r['Ts']:4d} {r['Cl']:4d} {r['root']:4d} "
      f"{r['bend']:4d} {'Y' if r['slips_mu03'] else 'n'}"
    )

print("\n== 5. flange/bend stress vs yield (scale the root/bend numbers)")
for t in (1.0, 0.9, 0.8):
  f = 1.0 / t**2
  for F in (25.0, 37.0, 41.0):
    r = solve(F)
    print(
      f"t {t}  F {F:4.0f} N: root {r['root'] * f:5.0f}  bend "
      f"{r['bend'] * f:5.0f} MPa  x end/eccentricity 1.14..1.4 -> "
      f"{r['bend'] * f * 1.14:5.0f}..{r['bend'] * f * 1.4:5.0f}; "
      f"SF vs 140 / 180 MPa: {140 / (r['bend'] * f * 1.14):.2f} / "
      f"{180 / (r['bend'] * f * 1.14):.2f}"
    )

print("\n== 6. pane local couple (moment F*102 spread over width w)")
for F in (25.0, 37.0):
  for w in (168.0, 100.0, 60.0):
    print(f"F {F:.0f} w {w:.0f}: {6 * F * lev_bar / (w * 9.0):5.1f} MPa")

print(
  "\n== 7. what push force keeps the bend below 140/1.5 MPa (t 0.9, "
  "factor 1.3)?"
)
for Ft in np.arange(5, 40, 1.0):
  r = solve(Ft)
  if r["bend"] / 0.81 * 1.3 > 140 / 1.5:
    print(f"limit about {Ft - 1:.0f} N push at the bar")
    break
