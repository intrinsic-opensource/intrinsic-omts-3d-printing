"""Loads and physics of opening the Core One door with a bar ~100 mm beyond
its free edge.  numpy only.  Run:  python3 -I loads.py

Every number is SI unless a name ends in _mm.  Frames: door_link (door
closed): x from the sim hinge (x=0) to the free edge (x<0), y out of the
pane towards the user, z up.  Real hinge pin at (4.446, 3.276) mm.

Input tags: [S] measured from the STEP (door_cad_forensics.md),
[D] datasheet, [F] forum, [E] estimate.  Ranges are (low, nominal, high).
Companion text: ../loads_and_physics.md.
"""

import numpy as np

if not hasattr(np, "trapezoid"):  # numpy < 2
  np.trapezoid = np.trapz

G = 9.81
MU0 = 4e-7 * np.pi
np.set_printoptions(precision=3, suppress=True)


def hdr(t):
  print("\n" + "=" * 78 + "\n" + t + "\n" + "=" * 78)


def rng(a):
  return "%.3g .. %.3g .. %.3g" % tuple(a)


# ---------------------------------------------------------------- geometry
PIN = np.array([4.446, 3.276]) * 1e-3  # [S] real hinge pin, door_link
BAR = np.array([-454.0, 16.0]) * 1e-3  # sim bar centre (BRIEF)
BAR_A = np.array([-454.0, 30.0]) * 1e-3  # concept A arm plane y ~30 [E]
BAR_Z = 0.175
MAG_X = -352.17e-3  # [S] centre of the magnet slot (x -355.37..-348.97)
MAG_Z = (0.18278, -0.14722)  # [S]
EDGE_X = -356.603e-3  # [S] strip outermost x
FLANGE_TIP = np.array([-338.0, 23.0]) * 1e-3  # [S] where a hand pulls
HINGE_Z = (0.18279, -0.14721)  # [S] knuckle centres

r_bar = BAR - PIN
R_BAR = np.linalg.norm(r_bar)
R_MAG = PIN[0] - MAG_X  # lever of a +y force at the magnet about the pin
R_HANDLE = PIN[0] - FLANGE_TIP[0]

# ===================================================================== (1)
hdr("(1) Door mass, COM and inertia about the real pin")
# Components: (name, mass range kg, COM x, COM y, own Izz about own COM)
pane_area = 495146e-9 / 3e-3  # m2: [S] volume / 3 mm  (= 0.1650 m2)
t_pane = np.array([2.8e-3, 3.0e-3, 4.0e-3])  # [S]=3.0; Gen 2 unverified [E]
rho_pane = np.array([1180.0, 1200.0, 1200.0])  # PMMA 1180..1190, PC 1200 [D]
m_pane = pane_area * t_pane * rho_pane
W_PANE, X_PANE = 0.3603, -0.17345  # [S] width, centre x
m_strip = np.array([0.80, 1.0, 1.0]) / 1.0 * 0.1506  # [S] 1.0 mm, 7.85 [E]
X_STRIP, Y_STRIP = -0.3470, 0.0080  # [E] centroid of leg+bend+flange
m_hinges = 0.0116 + 0.0019  # [S] volumes x 1.25 + screws [E]
X_HINGES = -0.0050
# Gizmo (does not exist yet): 100..150 g, COM between mount and bar [E]
m_giz = np.array([0.100, 0.125, 0.150])
x_giz = np.array([-0.400, -0.420, -0.454])
y_giz = 0.020

out = {}
for k, lab in enumerate(("low", "nominal", "high")):
  parts = [
    (m_pane[k], X_PANE, 0.0035, m_pane[k] * W_PANE**2 / 12),
    (m_strip[k], X_STRIP, Y_STRIP, m_strip[k] * 0.010**2 / 12),
    (m_hinges, X_HINGES, 0.003, 0.0),
  ]
  m = sum(p[0] for p in parts)
  xc = sum(p[0] * p[1] for p in parts) / m
  yc = sum(p[0] * p[2] for p in parts) / m
  I_pin = sum(
    p[3] + p[0] * ((p[1] - PIN[0]) ** 2 + (p[2] - PIN[1]) ** 2) for p in parts
  )
  I_giz = m_giz[k] * ((x_giz[k] - PIN[0]) ** 2 + (y_giz - PIN[1]) ** 2)
  out[lab] = (m, xc, yc, I_pin, I_giz)
  print(
    f"{lab:8s} door m = {m * 1e3:6.1f} g  COM x = {xc * 1e3:7.1f} mm"
    f"  y = {yc * 1e3:4.1f} mm  r_COM = {np.hypot(xc - PIN[0], yc - PIN[1]) * 1e3:5.1f} mm"
    f"  I_pin = {I_pin:.4f} kg m2   + gizmo {m_giz[k] * 1e3:.0f} g"
    f" -> +{I_giz:.4f} = {I_pin + I_giz:.4f}"
  )
I_RANGE = np.array(
  [out["low"][3], out["nominal"][3], out["high"][3] + out["high"][4]]
)
I_DOOR_NOM = out["nominal"][3]
M_DOOR = np.array([out[k][0] for k in ("low", "nominal", "high")])
R_COM = np.hypot(out["nominal"][1] - PIN[0], out["nominal"][2] - PIN[1])
print(
  f"I about pin used below (door only low .. nominal .. door 4 mm + 150 g"
  f" gizmo): {rng(I_RANGE)} kg m2"
)
print(
  f"R_bar (pin to bar centre) = {R_BAR * 1e3:.1f} mm, R_mag = {R_MAG * 1e3:.1f}"
  f" mm, R_handle (flange tip) = {R_HANDLE * 1e3:.1f} mm"
)
print(
  "Gravity: axis vertical -> no torque.  Printer tilted 1 deg:"
  f" T = m g r_COM sin(1deg) = {0.76 * G * R_COM * np.sin(np.radians(1)):.3f} N m"
  f" -> {0.76 * G * R_COM * np.sin(np.radians(1)) / R_BAR:.3f} N at the bar"
)

# ===================================================================== (2)
hdr("(2a) Magnet pull: surface-charge block model + image in a steel plane")


def bz_block(x, y, z, a, b, d, br):
  """B_z of a block |x|<a/2, |y|<b/2, -d<z<0, magnetised +z, remanence br.

  Charge-sheet model (exact for a uniformly magnetised block, mu_r = 1):
  B_z = br/(4 pi) sum (-1)^(i+j+k) atan(X Y / (Z R)).
  """
  s = 0.0
  for k, zk in enumerate((0.0, -d)):
    for i, xi in enumerate((a / 2, -a / 2)):
      for j, yj in enumerate((b / 2, -b / 2)):
        X, Y, Z = x - xi, y - yj, z - zk
        R = np.sqrt(X * X + Y * Y + Z * Z)
        s = s + (-1) ** (i + j + k) * np.arctan2(X * Y, Z * R)
  return br / (4 * np.pi) * s


def pull_force(gap, a, b, d, br, xwin=None, n=241):
  """Force on an infinitely permeable plane at `gap` above the pole face.

  Field at a mu=inf plane = 2 x the free normal field (image magnet);
  F = integral (2 Bz)^2 / (2 mu0) dA over the steel (window xwin across the
  6 mm width, the strip runs on along the 20 mm length).
  """
  ext = max(a, b) * 2 + 10 * gap + 0.02
  xs = np.linspace(-ext, ext, n) if xwin is None else np.linspace(*xwin, n)
  ys = np.linspace(-ext, ext, n)
  X, Y = np.meshgrid(xs, ys, indexing="ij")
  B = 2 * bz_block(X, Y, gap, a, b, d, br)
  return np.trapezoid(np.trapezoid(B**2 / (2 * MU0), ys, axis=1), xs)


# Self-check: on-axis field vs the closed-form on-axis formula
br_t, L, Wd, D, z = 1.3, 0.020, 0.006, 0.002, 0.003
f = lambda zz: np.arctan(L * Wd / (2 * zz * np.sqrt(4 * zz**2 + L**2 + Wd**2)))
closed = br_t / np.pi * (f(z) - f(z + D))
print(
  f"check on-axis Bz at 3 mm: model {bz_block(0, 0, z, Wd, L, D, br_t):.4f}"
  f" T, closed form {closed:.4f} T"
)

# Calibration: supermagnete Q-20-10-02-N (N45, ~1.33 T) holds ~2.1 kg
# (20.6 N) on a 20 mm steel plate [D, via a search summary of the shop
# page]; the shop also says 0.5 mm air halves the force.
F_cal_model = pull_force(0.03e-3, 0.010, 0.020, 0.002, 1.33, n=801)
K_CAL = 20.6 / F_cal_model
F05 = pull_force(0.5e-3, 0.010, 0.020, 0.002, 1.33, n=801) * K_CAL
print(
  f"20x10x2 N45 contact: model {F_cal_model:.1f} N vs 20.6 N rated ->"
  f" calibration factor {K_CAL:.2f};  at 0.5 mm the model gives"
  f" {F05:.1f} N = {F05 / 20.6:.2f} x contact (shop: ~0.5)"
)

# The door magnet: 20 (along z) x 6 (along x) x 2 (along y).  Strip covers
# x from the slot centre -4.4 .. +4.9 mm at the holder (bend .. leg notch) [S]
XWIN = (-4.4e-3, 4.9e-3)
BR = {"N35": 1.17, "N42": 1.29, "N52": 1.43}  # lower Br of grade [D]
GAPS = (1.9e-3, 2.4e-3, 2.8e-3)  # magnet face to steel [S/E]
print("\nPull per magnet [N] (x calibration; window = the strip's width):")
print(
  "   grade  stack  "
  + "  ".join(f"g={g * 1e3:.1f}mm" for g in GAPS)
  + "   contact(thick steel)"
)
FTAB = {}
for grade, br in BR.items():
  for nstack in (1, 2):
    vals = [
      pull_force(g, 0.006, 0.020, 0.002 * nstack, br, XWIN) * K_CAL
      for g in GAPS
    ]
    c = pull_force(0.03e-3, 0.006, 0.020, 0.002 * nstack, br, n=801) * K_CAL
    FTAB[(grade, nstack)] = vals
    print(
      f"   {grade}   {nstack}x     "
      + "    ".join(f"{v:6.2f}" for v in vals)
      + f"     {c:6.1f}"
    )
# Saturation check of the 1 mm sheet at 2.4 mm: flux into the sheet under
# the magnet vs what 1 mm of steel can carry sideways out of the footprint.
xs = np.linspace(-3e-3, 3e-3, 61)
ys = np.linspace(-10e-3, 10e-3, 101)
Xg, Yg = np.meshgrid(xs, ys, indexing="ij")
phi = np.trapezoid(
  np.trapezoid(
    2 * bz_block(Xg, Yg, 2.4e-3, 0.006, 0.020, 0.004, 1.43), ys, axis=1
  ),
  xs,
)
cap = 1.6 * 1e-3 * 2 * (0.006 + 0.020)
print(
  f"sheet saturation check (worst: N52 x2, 2.4 mm): flux {phi * 1e6:.0f} uWb"
  f" vs 1 mm sheet capacity ~{cap * 1e6:.0f} uWb at 1.6 T -> not saturated"
)

# Range used below, per magnet (one 20x6x2 per holder: Core One/One+;
# two stacked: Gen 2 kit [F/official guide]).  A model-only number: the
# real holders, the bend's curvature and an unknown grade make it +-50 %.
F1 = FTAB[("N35", 1)][2], FTAB[("N42", 1)][1], FTAB[("N52", 2)][0]
F1 = np.array(F1)
print(
  f"\nRange per magnet used (N35 1x @2.8 .. N42 1x @2.4 .. N52 2x @1.9):"
  f" {rng(F1)} N;  two magnets: {rng(2 * F1)} N"
)


def f_mag_gap(gap, case):
  grade, nstack = {0: ("N35", 1), 1: ("N42", 1), 2: ("N52", 2)}[case]
  return (
    pull_force(gap, 0.006, 0.020, 0.002 * nstack, BR[grade], XWIN, n=121)
    * K_CAL
  )


hdr("(2b) Hinge friction, seal squeeze, breakaway torque and force")
# Hinge: steel pin d 2 mm [official guide 2x40] in printed bores 2.05/2.10.
W_door = 0.76 * G
M_over = W_door * R_COM  # overturning moment, carried as a couple by hinges
Fr_hinge = M_over / (HINGE_Z[0] - HINGE_Z[1])
mu_h = np.array([0.15, 0.25, 0.45])  # steel on PETG/PLA, dry..dusty [E]
r_pin = 1.0e-3
r_thrust = np.array([1.5e-3, 2.5e-3, 3.5e-3])  # knuckle face mean radius [E]
W_tot = (0.76 + m_giz) * G
T_radial = mu_h * 2 * Fr_hinge * r_pin
T_thrust = mu_h * W_tot * r_thrust
T_detent = np.array([0.0, 0.05, 0.30])  # hinge-corner rub [F: "detent"] [E]
T_hinge = T_radial + T_thrust
print(
  f"overturning m g r_COM = {M_over:.2f} N m -> hinge radial couple"
  f" {Fr_hinge:.2f} N each over {(HINGE_Z[0] - HINGE_Z[1]) * 1e3:.0f} mm"
)
print(
  f"pin friction mu F r (2 hinges): {rng(T_radial * 1e3)} mN m;"
  f" thrust mu W r_m: {rng(T_thrust * 1e3)} mN m"
)
print(
  f"hinge friction T_h = {rng(T_hinge * 1e3)} mN m -> at the bar"
  f" {rng(T_hinge / R_BAR)} N;  detent/rub [E] {rng(T_detent)} N m -> at the"
  f" bar {rng(T_detent / R_BAR)} N"
)

# Seals: 6 x 2 mm foam on the frame; pane 0.30 from them in the CAD [S].
# The magnets pull the door in until seal force = magnet pull.  Foam
# compressive modulus at ~10 % strain 20..200 kPa [E, soft PU/EPDM sponge].
seal_len_edge, seal_w, seal_h = 0.460, 0.006, 0.002
E_foam = np.array([20e3, 60e3, 200e3])
k_seal = E_foam * seal_w * seal_len_edge / seal_h  # N/m, free-edge seal
# + top seal (triangular squeeze along 0.34 m) ~ +1/3 of it
k_seal = k_seal * (1 + 0.5 * 0.34 / 0.46)
Fm2 = 2 * F1
sq = Fm2 / k_seal
print(
  f"seal stiffness (free-edge + top seal) {rng(k_seal / 1e3)} N/mm;"
  f" squeeze by 2 magnets {rng(sq * 1e3)} mm (<= 0.2 mm before the leg"
  " touches the holders)"
)
print(
  "  -> the seals sit at equilibrium with the magnets; their preload is"
  " released in the first ~0.05 deg and adds nothing to the peak."
)
F_stick = np.array([0.0, 0.5, 2.0])  # seal tack at the free edge [E]

T_mag0 = 2 * F1 * R_MAG
T_break = T_mag0 + T_hinge + T_detent + F_stick * R_MAG
print(
  f"\nBreakaway torque about the pin T = 2 F_mag R_mag + T_h + T_det +"
  f" F_stick R = {rng(T_break)} N m"
)
F_break_bar = T_break / R_BAR
F_break_hand = T_break / R_HANDLE
print(f"=> force at the BAR (tangent, door-frame +y): {rng(F_break_bar)} N")
print(f"=> force at the existing HANDLE (flange tip): {rng(F_break_hand)} N")

# Pull vs opening angle: the steel leaves the magnet face by R_mag sin(theta)
print("\nquasi-static force at the bar vs door angle (magnets + hinge):")
th_q = np.array([0, 0.1, 0.25, 0.5, 1, 2, 5, 10, 45, 90, 135.0])
for case, lab in enumerate(("low", "nominal", "high")):
  g0 = (2.8e-3, 2.4e-3, 1.9e-3)[case]
  vals = []
  for th in th_q:
    g = g0 + R_MAG * np.sin(np.radians(th))
    T = (
      2 * f_mag_gap(g, case) * R_MAG * np.cos(np.radians(th))
      + T_hinge[case]
      + T_detent[case]
    )
    vals.append(T / R_BAR)
  print(
    f"  {lab:8s}" + " ".join(f"{t:g}deg:{v:5.2f}" for t, v in zip(th_q, vals))
  )
# energy the magnets give a door that is let go near the closed position
gg = np.linspace(GAPS[0], 0.06, 400)
W_snap = np.array(
  [2 * np.trapezoid([f_mag_gap(g, c) for g in gg], gg) for c in (0, 1, 2)]
)
print(f"magnet energy from 60 mm to closed (both): {rng(W_snap * 1e3)} mJ")

# ===================================================================== (3)
hdr("(3) Dynamics of the 0..135 deg swing")
TH = np.radians(135.0)


def profile(T, kind, n=2001):
  t = np.linspace(0, T, n)
  s = t / T
  if kind == "minjerk":
    th = TH * (10 * s**3 - 15 * s**4 + 6 * s**5)
  else:  # trapezoid, 1/3 accel, 1/3 cruise, 1/3 decel
    a = 4.5 * TH / T**2
    th = np.where(
      t < T / 3,
      0.5 * a * t**2,
      np.where(
        t < 2 * T / 3,
        0.5 * a * (T / 3) ** 2 + a * T / 3 * (t - T / 3),
        TH - 0.5 * a * (T - t) ** 2,
      ),
    )
  w = np.gradient(th, t)
  al = np.gradient(w, t)
  return t, th, w, al


# Tool frame (RADIAL mode, door-test layout: printer at x 0.80, y -0.0064,
# yaw +90 deg; HINGE_IN_PRINTER (0.174, 0.205); src/core/door.py).
HIP = np.array([0.174, 0.205])


def bar_world(theta, bar=BAR):
  c, s = np.cos(-theta), np.sin(-theta)
  rot = np.array([[c, -s], [s, c]])
  p = HIP + PIN + rot @ (bar - PIN)  # printer frame
  return np.array([-p[1] + 0.80, p[0] - 0.0064])  # root frame


def tangent_world(theta):
  d = bar_world(theta + 1e-5) - bar_world(theta - 1e-5)
  return d / np.linalg.norm(d)


def tool_axes(theta, mode="RADIAL"):
  p = bar_world(theta if mode == "RADIAL" else 0.0)
  zt = p / np.linalg.norm(p)  # approach: away from the robot base
  yt = np.array([zt[1], -zt[0]])  # horizontal, closing axis of the fingers
  return zt, yt


print(
  "Door-frame direction of the opening force (constant: the door frame"
  " turns with the door):"
)
t_door = np.array([r_bar[1], -r_bar[0]]) / R_BAR
print(
  f"  tangent t = ({t_door[0]:+.3f}, {t_door[1]:+.3f}) (x, y);"
  f" radial r = ({r_bar[0] / R_BAR:+.3f}, {r_bar[1] / R_BAR:+.3f})"
)
print(
  "Opening force direction in the gripper/bar frame (z = approach, away"
  " from the robot; y = finger closing axis):"
)
print("  theta  RADIAL: F_z  F_y  (angle to -z)    FIXED: F_z  F_y")
for thd in (0, 15, 30, 45, 60, 75, 90, 105, 120, 135):
  th = np.radians(thd)
  tw = tangent_world(th)
  zr, yr = tool_axes(th, "RADIAL")
  zf, yf = tool_axes(th, "FIXED")
  ang = np.degrees(np.arctan2(tw @ yr, -(tw @ zr)))
  print(
    f"  {thd:4d}   {tw @ zr:+.2f} {tw @ yr:+.2f}  ({ang:+6.1f} deg)"
    f"        {tw @ zf:+.2f} {tw @ yf:+.2f}"
  )
az0 = np.degrees(np.arctan2(*tool_axes(0.0)[0][::-1]))
print(f"  (tool azimuth at the closed door {az0:.1f} deg; door.py says -26.3)")

print(
  "\nPeak values per swing time (I = door low / nominal / door+gizmo high):"
)
print(
  "  T[s] profile   w_max[rad/s] a_max[rad/s2] v_bar[m/s]"
  "  I*a [N m]            F_bar inertial [N]       F_bar total peak [N]"
)
DYN = {}
for T in (2, 3, 4, 8, 10, 12):
  for kind in ("minjerk", "trapezoid"):
    t, th, w, al = profile(T, kind)
    amax = np.abs(al).max()
    Ti = I_RANGE * amax
    # total = inertia + hinge + detent (+ magnets near 0 deg, which peak
    # at t ~ 0 when a is still ~0 for min-jerk; add them for the trapezoid)
    Ttot = Ti + T_hinge + T_detent
    if kind == "trapezoid":
      Ttot = np.maximum(Ttot, Ti + T_break)
    else:
      Ttot = np.maximum(Ttot, T_break)
    DYN[(T, kind)] = (w.max(), amax, Ti / R_BAR, Ttot / R_BAR)
    print(
      f"  {T:3d}  {kind:9s}  {w.max():6.2f}       {amax:6.2f}"
      f"      {w.max() * R_BAR:5.2f}   {rng(Ti)}  {rng(Ti / R_BAR)}"
      f"  {rng(Ttot / R_BAR)}"
    )

print(
  "\nForce at the bar through a 10 s and a 2 s min-jerk swing (nominal I,"
  " nominal magnets), door frame (tangent ~ +y) and gripper frame:"
)
for T in (10, 2):
  t, th, w, al = profile(T, "minjerk")
  print(f"  T = {T} s:  theta  F_t[N]  F_cent,gizmo[N]  tool F_z  F_y")
  for thd in (0, 0.5, 2, 10, 30, 67.5, 100, 125, 134, 135):
    i = np.argmin(np.abs(np.degrees(th) - thd))
    g = 2.4e-3 + R_MAG * np.sin(th[i])
    Tm = 2 * f_mag_gap(g, 1) * R_MAG * np.cos(th[i])
    Ft = (
      I_RANGE[1] * al[i]
      + Tm
      + (T_hinge[1] + T_detent[1]) * np.sign(w[i] + 1e-9)
    ) / R_BAR
    Fc = m_giz[1] * w[i] ** 2 * R_BAR
    tw = tangent_world(th[i])
    zr, yr = tool_axes(th[i])
    print(
      f"           {thd:6.1f}  {Ft:+6.2f}   {Fc:6.3f}"
      f"          {Ft * (tw @ zr):+6.2f} {Ft * (tw @ yr):+6.2f}"
    )

# ===================================================================== (4)
hdr("(4) Accident cases")
w10 = DYN[(10, "minjerk")][0]
w2 = DYN[(2, "minjerk")][0]
print("a) Arm stops abruptly while swinging (stop time t_s): F = I w/(t_s R)")
for w, lab in ((w10, "10 s swing"), (w2, "2 s swing")):
  for ts in (0.2, 0.05, 0.01):
    F = I_RANGE * w / (ts * R_BAR)
    print(f"   {lab}, w = {w:.2f} rad/s, t_s = {ts * 1e3:4.0f} ms: {rng(F)} N")

print(
  "b) Arm pulls its maximum: 45 N ('spec' budget at the closed door),"
  " 91..161 N at motor peak torque (pull_force.py) -> design for 45 N,"
  " check survival at 90 N; above that the grip must slip first"
  " (2 mu N = 37..62 N along the approach axis)."
)

print("c) Draught on the open door: q = 0.5 rho v^2 on 0.166 m2 at ~0.18 m")
for v in (2.0, 5.0):
  q = 0.5 * 1.2 * v**2
  T = q * 0.166 * 0.18
  print(
    f"   v = {v} m/s: {q:.1f} Pa, T = {T * 1e3:.0f} mN m -> {T / R_BAR:.2f} N"
    " at the bar"
  )

print(
  "d) Door let go and swinging into the frame at 174.9 deg [S], or caught"
  " at 135 deg: peak a_bar = v_bar^2 / s (linear-spring stop over s)"
)
for wv in (0.5, 1.0, 2.2, 5.0):
  v = wv * R_BAR
  for s in (0.010, 0.003):
    a = v**2 / s
    print(
      f"   w = {wv:3.1f} rad/s (bar {v:4.2f} m/s), stop over {s * 1e3:3.0f}"
      f" mm: a = {a:6.0f} m/s2 = {a / G:5.1f} g -> gizmo inertia"
      f" {rng(m_giz * a)} N"
    )

print("e) Door snapped shut by the magnets from a few deg (energy above):")
for c, lab in enumerate(("low", "nominal", "high")):
  w_close = np.sqrt(2 * W_snap[c] / I_RANGE[1])
  v = w_close * R_BAR
  for s in (0.002, 0.0005):
    a = v**2 / s
    print(
      f"   {lab:7s}: w = {w_close:.2f} rad/s, bar {v:.2f} m/s, stop {s * 1e3}"
      f" mm: {a / G:5.1f} g -> {rng(m_giz * a)} N on the gizmo mount"
    )
print("   Slammed shut by a person (free edge 1..2 m/s -> bar x1.28):")
for ve in (1.0, 2.0):
  v = ve * R_BAR / R_MAG
  for s in (0.005, 0.002):
    a = v**2 / s
    print(
      f"   edge {ve} m/s, stop {s * 1e3} mm: {a / G:6.1f} g -> gizmo"
      f" {rng(m_giz * a)} N (static weight x {a / G:.0f})"
    )

print(
  "f) Path mismatch (the arm and the hinge disagree on the circle):"
  " e = 2 delta sin(theta/2)"
)
for delta, lab in (
  (0.002, "detection 2 mm"),
  (0.006, "detection 6 mm"),
  (0.0055, "sim pin at door_link origin, real at (4.4,3.3)"),
):
  print(
    f"   {lab:46s}: e(45) = {2 * delta * np.sin(np.radians(22.5)) * 1e3:4.1f}"
    f" mm, e(135) = {2 * delta * np.sin(np.radians(67.5)) * 1e3:4.1f} mm"
  )
print(
  "   force = k_series e with k_series 2..20 N/mm [E] -> 8..400 N, capped"
  " by grip slip (37..62 N), the arm (45..160 N) or the gizmo/handle."
)

print(
  "g) A person uses the bar as a handle: 10..50 N normal use, 100..150 N"
  " misuse (leaning, yanking) [E]."
)

# ===================================================================== (5)
hdr("(5) Design loads at the bar centre and reactions at the mount")
# Load cases (door frame forces at the bar centre, N): Fx (radial, - is
# outward), Fy (+ out of the pane), Fz (+ up)
CASES = [
  ("D1 open, 8-12 s, nominal", (0, 1.0 * DYN[(10, "minjerk")][3][1], 0)),
  ("D2 open, high magnets+detent, 2 s", (0, DYN[(2, "trapezoid")][3][2], 0)),
  ("D3 braking (push back), 2 s", (0, -DYN[(2, "trapezoid")][2][2], 0)),
  ("D4 path mismatch, radial outward", (-30, 10, 0)),
  ("D5 path mismatch, radial inward", (30, 10, 0)),
  ("D6 gripper vertical misalign.", (0, 15, -15)),
  ("A1 arm max 45 N, +y", (0, 45, 0)),
  ("A2 arm max 45 N, -y (closing)", (0, -45, 0)),
  ("A3 arm max 45 N, radial", (-45, 0, 0)),
  ("A4 arm max 45 N, vertical", (0, 0, -45)),
  ("A5 slam 1 m/s edge, 0.15 kg", (0, -0.15 * (1.28**2) / 0.005, 0)),
  ("A6 human leans on the bar", (0, -50, -100)),
]
W_giz = m_giz[2] * G
O_edge = np.array([EDGE_X, 0.005, BAR_Z])
xa, xb = -0.356, -0.290  # anchor span
for bar, lab in ((BAR, "sim bar y 16"), (BAR_A, "concept A bar y 30")):
  P = np.array([bar[0], bar[1], BAR_Z])
  print(
    f"\n-- {lab}: lever bar->edge {(EDGE_X - bar[0]) * 1e3:.0f} mm, "
    f"bar->inboard anchor {(xb - bar[0]) * 1e3:.0f} mm, anchor span"
    f" {(xb - xa) * 1e3:.0f} mm"
  )
  print(
    "   case                                  Fx     Fy     Fz |  Mx_e"
    "   My_e   Mz_e [N m] |  R_edge_y  R_in_y [N] (+ = pulls off the pane)"
  )
  for name, F in CASES:
    F = np.array(F, float)
    Ftot = F + np.array([0, 0, -W_giz])
    M = np.cross(P - O_edge, F) + np.cross(
      np.array([x_giz[2], y_giz, BAR_Z]) - O_edge, [0, 0, -W_giz]
    )
    # y reactions at the two anchor lines: sum = Fy, moments about z
    # (lever arm: x).  R_a + R_b = Fy ; R_a xa + R_b xb = Fy x_bar + Mz from Fx
    A = np.array([[1, 1], [xa, xb]])
    rhs = np.array([F[1], F[1] * bar[0] - F[0] * (bar[1] - 0.005)])
    Ra, Rb = np.linalg.solve(A, rhs)
    print(
      f"   {name:36s} {Ftot[0]:6.1f} {Ftot[1]:6.1f} {Ftot[2]:6.1f} |"
      f" {M[0]:6.2f} {M[1]:6.2f} {M[2]:6.2f} | {Ra:8.1f} {Rb:8.1f}"
    )
print(
  "\n   Sustained: gizmo weight "
  f"{W_giz:.2f} N at x {x_giz[2] * 1e3:.0f} -> My about the edge"
  f" {W_giz * (EDGE_X - x_giz[2]):.3f} N m (in the pane's plane), Mx"
  f" {W_giz * (y_giz - 0.005):.3f} N m (peels the foot)"
)

# ===================================================================== (6)
hdr("(6) What limits the door and its parts (short-term, no safety factor)")
d_h, t_p, e = 3.2e-3, 3.0e-3, 8.7e-3
for mat, sy, tau, sb in (
  ("PMMA", 65e6, 35e6, (0.4, 0.7)),
  ("PC", 60e6, 40e6, (0.8, 1.2)),
):
  Fbr = np.array(sb) * sy * d_h * t_p
  Fso = 2 * (e - d_h / 2) * t_p * tau
  print(
    f"pane {mat}: bearing (sigma_br = {sb[0]}..{sb[1]} x yield) "
    f"{Fbr[0]:.0f}..{Fbr[1]:.0f} N;  shear-out to the edge"
    f" 2(e-d/2)t tau = {Fso:.0f} N"
  )
# out-of-plane load through a screw head/washer: Roark, clamped circular
# plate, central load on r0: sigma = 3(1+nu)F/(2 pi t^2) ln(a/r0) + ...
nu = 0.37
for r0, a in ((2.85e-3, 8e-3), (4.5e-3, 12e-3)):
  k = 3 * (1 + nu) / (2 * np.pi * t_p**2) * np.log(a / r0)
  print(
    f"pane out-of-plane, load on r0 {r0 * 1e3:.2f} mm, support a"
    f" {a * 1e3:.0f} mm: sigma = {k / 1e6:.3f} MPa/N -> 20 MPa (PMMA, crack/"
    f"craze) {20e6 / k:.0f} N, 40 MPa (PC) {40e6 / k:.0f} N"
  )
# flange cantilever, point load at the tip, b_eff ~ 2 L (Jaramillo m=0.51P)
Lf, tf = 0.0245, 1.0e-3
for sy in (180e6, 300e6):
  for c in (0.0, 0.05):
    b = 1.96 * Lf + c
    Fy_ = sy * b * tf**2 / (6 * Lf)
    print(
      f"flange 1 mm, sigma_y {sy / 1e6:.0f} MPa, load spread {c * 1e3:.0f} mm:"
      f" first yield {Fy_:.0f} N, plastic {1.5 * Fy_:.0f} N at the tip"
      f" (x2 at mid-flange)"
    )
print(
  "U-bend (R2/R3, t 1): curved-beam factor ~1.2 on yield; same order as"
  " the flange root per unit width but loaded over the full 461 mm when"
  " pulled through a wedge -> not critical."
)
A = 1420e-6
for lab, sn, ss, pl in (
  ("VHB-class acrylic foam", 0.62e6, 0.55e6, 4.0e3),
  ("generic PE/PU foam tape", 0.15e6, 0.15e6, 0.8e3),
):
  print(
    f"tape {lab}: tension {sn * A:.0f} N, shear {ss * A:.0f} N, peel"
    f" {pl / 1e3:.1f} N/mm x 54 mm x 2 pads = {pl * 0.108:.0f} N;"
    f" sustained (3M 1.7 kPa) {1.7e3 * A:.1f} N; at 50 C ~x0.5"
  )
print(
  "M3 screw 8.8: proof 600 MPa x 5.03 mm2 = 3.0 kN axial, ~1.5 kN shear;"
  " M3 heat-set insert pull-out ~1 kN (PLA test), direct printed thread"
  " ~0.1..0.3 kN [E] -> the screw is never the limit."
)
