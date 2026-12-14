"""Red-team checks of design D's magnetic breakaway seat and its side effects.

Run: python3 -I fuse_magnets.py   (numpy only). Estimates [E].
Reuses design D's calibrated block model (calc_D.py, K fitted to 60.8 N).
"""

import math

import numpy as np

if not hasattr(np, "trapezoid"):
  np.trapezoid = np.trapz
MU0 = 4e-7 * math.pi


def bz_block(x, y, z, a, b, d, br):
  s = 0.0
  for kk, zk in enumerate((0.0, -d)):
    for i, xi in enumerate((a / 2, -a / 2)):
      for j, yj in enumerate((b / 2, -b / 2)):
        X, Y, Z = x - xi, y - yj, z - zk
        R = np.sqrt(X * X + Y * Y + Z * Z)
        s = s + (-1) ** (i + j + kk) * np.arctan2(X * Y, Z * R)
  return br / (4 * np.pi) * s


def pull(gap, a, b, d, br, n=241):
  ext = max(a, b) * 2 + 10 * gap + 0.02
  xs = np.linspace(-ext, ext, n)
  X, Y = np.meshgrid(xs, xs, indexing="ij")
  Bz = 2 * bz_block(X, Y, gap, a, b, d, br)
  return np.trapezoid(np.trapezoid(Bz**2 / (2 * MU0), xs, axis=1), xs)


def disc(g, d=15, h=8, br=1.43):
  a = d * math.sqrt(math.pi) / 2 * 1e-3
  return pull(g * 1e-3, a, a, h * 1e-3, br)


K = 60.8 / disc(0.03, 15, 8, 1.29)
LEV, Y_PULL, Y_PUSH, Y_M = 129.0, 48.0, 11.0, 27.0


def six(g, br=1.43, k=K):
  return 6 * disc(g, br=br) * k


print("== 1. fuse = a MOMENT limit about the pad edges")
F0 = six(0.6)
Mp, Mq = F0 * (Y_PULL - Y_M), F0 * (Y_M - Y_PUSH)
print(
  f"sum F_m at 0.6 mm {F0:.0f} N; M_pull {Mp / 1e3:.2f} N m, "
  f"M_push {Mq / 1e3:.2f} N m"
)
for x_load, what in (
  (-454, "bar centre"),
  (-474, "bar far edge"),
  (-400, "head arm mid"),
  (-360, "arm root"),
):
  Lf = -325 - x_load  # lever to the seat
  Lfl = -352 - x_load  # lever to the flange pivot
  Fr = Mq / Lf
  print(
    f"  push at {what:12s}: releases at {Fr:6.1f} N; moment on the "
    f"flange pivot then {Fr * Lfl / 1e3:5.2f} N m "
    f"(bar-centre case {37 * 102 / 1e3:.2f})"
  )

print("\n== 2. scatter of the release force (pull, nominal 48 N)")
base = six(0.6)
for lab, g, br, kf in (
  ("gap 0.6 nominal", 0.6, 1.43, 1.0),
  ("gap -0.05 (flatness)", 0.55, 1.43, 1.0),
  ("gap +0.05", 0.65, 1.43, 1.0),
  ("gap +0.10 (print warp)", 0.70, 1.43, 1.0),
  ("Br -3 % (grade spread)", 0.6, 1.43 * 0.97, 1.0),
  ("45 C (-0.12 %/K)", 0.6, 1.43 * (1 - 0.0012 * 25), 1.0),
  ("model -15 %", 0.6, 1.43, 0.85),
  ("3 mm disc, finite, -20 %", 0.6, 1.43, 0.80),
):
  f = six(g, br) * kf
  print(
    f"  {lab:26s} sum {f:5.0f} N -> pull {f * 21 / LEV:5.1f} N, "
    f"push {f * 16 / LEV:5.1f} N"
  )
fmax = six(0.3)
print(
  f"  no shims at all (gap 0.3): sum {fmax:.0f} N, pull "
  f"{fmax * 21 / LEV:.1f}; if the model is 20 % optimistic the maximum "
  f"reachable pull is {0.8 * fmax * 21 / LEV:.1f} N (< 43 N K7 window "
  f"floor?)"
)

print("\n== 3. slam: inertial moment of the head about the push edge")
# head items (mass kg, x) from build_D.json / calc_D (approx positions)
items = [
  (0.0291 + 0.0052 + 0.0157 + 0.0022 + 0.0015, -454.0),  # bar,bearings,
  # shoulder screws, nuts, washers
  (0.1088, -398.7),  # head frame COM (build_D.json)
  (0.0242, -329.0),
]  # 6 steel discs in the spine
m_head = sum(m for m, _ in items)
S1 = sum(m * (-325.0 - x) * 1e-3 for m, x in items)  # kg m about seat
a_rel = Mq / 1e3 / S1
print(
  f"head mass {m_head * 1e3:.0f} g, first moment about the seat "
  f"{S1 * 1e3:.1f} kg mm; push release at a = {a_rel:.0f} m/s2 "
  f"({a_rel / 9.81:.0f} g)"
)
R_head, R_edge = 0.40, 0.361
for s_stop in (0.002, 0.005):
  v_edge = math.sqrt(a_rel * s_stop * R_head / R_edge) * R_edge / R_head
  # a_head = v_head^2 / s_head, v_head = v_e R_h/R_e, s_head = s R_h/R_e
  v_edge = math.sqrt(a_rel * s_stop * R_edge / R_head)
  print(
    f"  door stopped over {s_stop * 1e3:.0f} mm at the edge: head pops "
    f"off when the free edge hits at >= {v_edge:.2f} m/s"
  )
I_door, I_giz = 0.0438, 0.0559
for W in (0.006, 0.025):
  w = math.sqrt(2 * W / (I_door + I_giz))
  ve = w * R_edge
  a = ve**2 / 0.0005 * R_head / R_edge
  print(
    f"  door magnets snap it shut ({W * 1e3:.0f} mJ): edge {ve:.2f} m/s, "
    f"head decel {a:.0f} m/s2 over a 0.5 mm stop (release {a_rel:.0f})"
  )

print(
  "\n== 4. field of the 6-magnet seat (dipole far field, all aligned = "
  "worst case)"
)
V = math.pi * 7.5e-3**2 * 8e-3
m1 = 1.43 * V / MU0
m6 = 6 * m1
m_door = 4 * 1.43 * (20e-3 * 6e-3 * 2e-3) / MU0
print(
  f"moment per magnet {m1:.2f} A m2, seat {m6:.1f} A m2, the door's own "
  f"4 x 20x6x2 {m_door:.2f} A m2 (seat = {m6 / m_door:.0f} x)"
)
for Bt in (0.5e-3, 1.0e-3):
  r_ax = (2e-7 * m6 / Bt) ** (1 / 3)
  r_eq = (1e-7 * m6 / Bt) ** (1 / 3)
  print(
    f"  |B| = {Bt * 1e3:.1f} mT at {r_ax * 100:.0f} cm on axis, "
    f"{r_eq * 100:.0f} cm sideways"
  )
for r, what in (
  (0.06, "Nextruder parked at the front-right corner [E]"),
  (0.17, "side filament sensor / carry handle [S, door CAD]"),
  (0.30, "xLCD below the door [S]"),
):
  print(
    f"  {what:48s} r {r * 100:4.0f} cm: {2e-7 * m6 / r**3 * 1e3:6.2f} "
    f"mT axial / {1e-7 * m6 / r**3 * 1e3:6.2f} mT sideways"
  )
print(
  f"  contact pull one magnet (model) {disc(0.03) * K:.0f} N; the "
  f"re-seating head at 3 mm gap: {six(3.0):.0f} N, at 1 mm "
  f"{six(1.0):.0f} N"
)
