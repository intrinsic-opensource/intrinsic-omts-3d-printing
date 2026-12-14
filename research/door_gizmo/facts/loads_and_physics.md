# Loads and physics: opening the Core One door with a bar 100 mm beyond its free edge

Written 2026-12-04. Every number comes from `scripts/loads.py` (numpy only; run
`python3 -I facts/scripts/loads.py`, about 3 s), which prints every table below and
shows the formulas. Nothing here was measured on a printer. The geometry is from the
original Core One STEP (`door_cad_forensics.md`), so it is **unverified on the Core One+
(Gen 2)**. The field test in section 7 is how to check it.

Input tags: **[S]** measured from the STEP. **[D]** from a datasheet or vendor page.
**[F]** from a forum post or an official guide. **[E]** my estimate. **[M]** computed by
the model in `loads.py` from the tagged inputs. Ranges read low .. nominal .. high.

Frames and symbols: door_link with the door closed. x runs from the sim hinge (x = 0)
towards the free edge (x < 0), y points out of the pane towards the user, z points up.
The real pin is at (4.446, 3.276) mm [S]. The sim bar centre is at (-454, 16, 175) mm.
Opening the door is a rotation by -theta about +z. Lever arms about the real pin:
R_bar = 458.6 mm (bar centre), R_mag = 356.6 mm (magnet slot centre, x -352.17),
R_handle = 342.4 mm (tip of the existing flange, where a hand pulls).

## 0. Summary

1. **Opening the door takes very little force.** Breaking the magnets loose needs
   **1.6 .. 2.9 .. 12 N tangential at the bar** [M]. That force falls to a tenth
   within 1 deg of opening. After that, hinge friction plus any detent costs
   **0.01 .. 0.13 .. 0.7 N**. In a 2 s swing the door's inertia adds at most 0.6 N; in
   an 8 to 12 s swing it adds 0.04 N. The arm's 30 N budget is ample. **The handling
   loads, not the door, size the gizmo.**
2. **The governing service load is a fight between the arm's path and the hinge.** A
   2 to 6 mm error in the hinge position, or the sim's hinge placed 5.5 mm away from
   the real pin, makes the commanded circle miss the real one by up to **10 mm at
   135 deg**. A stiff arm turns that into a radial and tangential load that only stops
   growing when the grip slips (37 to 62 N), the arm stalls (45 N, or up to 160 N at
   motor peak torque), or something breaks.
3. **The accident loads are the arm at its stall force (45 N), a person using the bar
   as a handle (50 to 150 N), and the door being slammed** (a 150 g gizmo sees
   34 to 340 g, i.e. 50 to 500 N of inertia). The bar is a 97 mm lever beyond the
   edge, so the mount sees **2.5 x F at the edge anchor and 1.5 x F at the inboard
   anchor** (66 mm anchor span).
4. **What fails first on the door**, in order:
   * the foam tape. A generic tape peels at about 86 N in total, and its sustained
     rating is 2.4 N. The tape is the known failure.
   * the 1 mm flange loaded at its tip. A point load yields it at about 60 to 100 N;
     a load spread over 50 mm yields it at 120 to 200 N.
   * the pane around the M3 hole loaded out of its plane: about 270 N for PMMA,
     about 530 N for PC.
   * the screw, which is never the limit.
5. **Recommendation** (section 8):
   * Design load: **45 N in any horizontal direction plus 20 N vertical at the bar
     centre**, on top of the gizmo's own weight, with a factor of 2 on printed-part
     strength.
   * Proof load: **70 N in plus and minus y and in minus x, 45 N in minus z**, each
     held for 30 s.
   * Make the gizmo itself the weak link at about 120 to 150 N, so a slam or misuse
     breaks the gizmo and not the door.

## 1. Mass, centre of mass and inertia about the real hinge axis

Method [M]: the door is split into parts, each with a mass m_i, a centre of mass
(x_i, y_i) and its own I_i. Then I_pin = sum(I_i + m_i d_i^2), where d_i is the
distance from the part's centre of mass to the pin (4.446, 3.276).

The parts:
* Pane: a thin plate, m = A t rho, I = m w^2 / 12.
  * A = 0.1650 m2 (the [S] volume 495 146 mm3 divided by 3 mm), w = 360.3 mm,
    centre at x = -173.45 mm.
  * Thickness t = 2.8 .. **3.0** .. 4.0 mm. 3.0 is [S]; the range is [E] for the
    Gen 2.
  * Density rho = 1180 (PMMA) .. 1200 (PC) kg/m3 [D].
* Strip: 150.6 g at 1.0 mm and 7.85 g/cm3 [S volume, E density], or 0.8 mm (120 g)
  as the low case. Centroid at x -347, y 8 mm [E].
* Hinge door halves and screws: 13.5 g at x -5 mm [S/E].

| Case | Door mass | COM x, y (mm) | r_COM (mm) | I about pin (kg m2) | + gizmo (100 / 125 / 150 g at x -400 / -420 / -454) |
|---|---|---|---|---|---|
| low (2.8 mm PMMA, 0.8 mm strip) | 679 g | -200.9, 4.3 | 205.3 | 0.0380 | 0.0544 |
| nominal (3.0 mm PC) | **758 g** | -204.9, 4.4 | 209.4 | **0.0438** | 0.0664 |
| high (4.0 mm PC) | 956 g | -198.4, 4.2 | 202.9 | 0.0522 | **0.0838** |

This agrees with the forensics (0.76 kg, 0.0443 kg m2). **The gizmo is a large share of
the inertia:** 125 g at R 0.42 to 0.46 m adds about 50 % (+0.016 .. 0.032 kg m2), because
it sits further out than anything else on the door. The range used below is
I = 0.038 .. 0.044 .. 0.084 kg m2.

Gravity does no work about a vertical axis. If the printer is out of level by 1 deg,
the door feels T = m g r_COM sin(1 deg) = 0.027 N m, i.e. 0.06 N at the bar. That is
negligible, but an unlevel printer makes a released door drift.

## 2. Closing and holding force, friction, breakaway

### 2.1 Magnets: model, calibration and how far to trust it

* **Hardware** [S/F]: two holders, each with one 20 x 6 x 2 mm NdFeB block magnetised
  through its 2 mm thickness (Core One and One+ kits). The Gen 2 kit stacks two per
  holder. The grade is not published, so the model spans **N35 .. N52**, i.e. Br
  1.17 .. 1.43 T [D, lower Br of each grade].
* **What it pulls on** [S]: the strip's 1 mm inner leg and bend, behind 1.9 mm of
  printed wall plus a 0.5 mm air gap.
* **Magnet face to steel g = 1.9 .. 2.4 .. 2.8 mm** [S/E]:
  * 2.4 is the CAD value.
  * 1.9 if the leg rests on the holder face, which is likely if the tape is real.
  * 2.8 if the magnet sits at the back of its 2.4 mm slot.
* **Field** [M]: B_z of a uniformly magnetised block, from the exact charge-sheet
  formula `B_z = Br/(4 pi) sum (-1)^(i+j+k) atan(X Y / (Z R))`. Self-check on the axis
  against the closed form: 0.1100 T in both.
* **Steel as an infinitely permeable plane**: the image magnet doubles the normal
  field, so the total field at the steel is 2 B_z. The force is
  `F = integral over the steel (2 B_z)^2 / (2 mu0) dA`. The integration window is the
  strip's real width at the holder (-4.4 .. +4.9 mm from the slot centre, between the
  bend and the leg's notch); along the 20 mm length the strip is long.
* **Calibration** [D]: supermagnete's 20 x 10 x 2 N45 block (Q-20-10-02-N) is rated
  **about 2.1 kg = 20.6 N** on 20 mm steel, and the vendor says 0.5 mm of air halves
  the force
  ([search summary of the product page and FAQ](https://www.supermagnete.de/eng/block-magnets-neodymium/block-magnet-20mm-10mm-2mm_Q-20-10-02-N);
  the page refused a direct fetch). The raw model gives 30.5 N, so every force is
  multiplied by **K = 0.67**. The calibrated model then gives 0.52 x the contact force
  at 0.5 mm, matching the vendor's "half" rule.
* **Saturation** [M]: the worst flux into the sheet (N52, two stacked, 2.4 mm) is
  42 uWb. A 1 mm sheet can carry about 83 uWb out of the footprint, so the sheet is not
  saturated and the thin strip behaves like thick steel at these gaps.

Pull per magnet [M], N:

| Grade, stack | g 1.9 mm | g 2.4 mm | g 2.8 mm | contact, thick steel |
|---|---|---|---|---|
| N35 1x | 1.80 | 1.28 | 0.99 | 13.0 |
| N42 1x | 2.19 | **1.56** | 1.21 | 15.8 |
| N52 1x | 2.69 | 1.91 | 1.48 | 19.4 |
| N35 2x (Gen 2 stack) | 4.22 | 3.10 | 2.46 | 22.2 |
| N52 2x | **6.31** | 4.63 | 3.67 | 33.2 |

**Range used: 1.0 .. 1.6 .. 6.3 N per magnet, 2.0 .. 3.1 .. 12.6 N for the pair.**

How far to trust it: **+-50 %, unverified.**
* The calibration rests on one vendor figure for a different size.
* The real steel is a 1 mm sheet bent round a radius, not an infinite plane, and the
  magnet's position in its slot is unknown.
* At 50 C NdFeB loses about 1 to 1.5 % of its force per 10 K (N grades), and a warm
  door bows open, which matters more.

The range fits the forum's "not terribly firmly" and the order-of-magnitude estimate of
5 to 20 N in `real_door_research.md`. **The model does not replace the 10-minute test
in section 7.**

### 2.2 Hinge friction [E]

* Steel pin, d 2 mm [F, official guide: 2 x 40 mm pin], in printed bores
  (2.05 / 2.10 mm [S]); two hinges 330 mm apart [S].
* The overturning moment m g r_COM = 1.56 N m is carried as a couple between the two
  hinges, 4.7 N radial each.
* Pin friction: T = mu (2 F_r) r_pin, with mu 0.15 .. 0.25 .. 0.45, gives
  1.4 .. 2.4 .. 4.3 mN m.
* Thrust on the knuckle face: T = mu W r_m, with W = door + gizmo weight and
  r_m 1.5 .. 3.5 mm, gives 1.9 .. 5.4 .. 14 mN m.
* **Hinge friction T_h = 3 .. 8 .. 18 mN m, i.e. 0.007 .. 0.017 .. 0.04 N at the bar.**
* Forum users report detents near 0, 90 and 110+ deg, where the printed hinge corners
  rub the frame (the CAD shows a 3 to 45 mm3 overlap with the profile [S]). Assumed
  **T_det = 0 .. 0.05 .. 0.3 N m [E], i.e. 0 .. 0.11 .. 0.65 N at the bar.** This is
  unknown; section 7 measures it.

### 2.3 Seal squeeze [E]

* The seals are 6 x 2 mm foam. In the CAD the pane stands 0.30 mm off them and the leg
  0.5 mm off the holders [S].
* The magnets pull the door in until the seal force equals the magnet pull.
* Seal stiffness k = E_foam b L / h, with E_foam 20 .. 200 kPa at about 10 % strain,
  the full free-edge seal and half of the top seal: **38 .. 113 .. 378 N/mm**.
* The squeeze is F_mag / k = 0.03 to 0.05 mm, under the 0.2 mm before the leg would
  touch the holders.
* So the seals are a stiff, short spring. Their preload is released in the first
  ~0.05 deg of opening while the magnet pull hardly changes. **They neither add to nor
  reduce the breakaway peak.**
* Seal tack at the free edge, assumed 0 .. 0.5 .. 2 N [E], is added as a separate term.

### 2.4 Breakaway torque and force

```
T_break = 2 F_mag R_mag + T_h + T_det + F_stick R_mag       [N m]
        = 0.71 .. 1.35 .. 5.5 N m
F_bar   = T_break / R_bar      = 1.6 .. 2.9 .. 12.1 N   (tangent; door-frame +y)
F_hand  = T_break / R_handle   = 2.1 .. 3.9 .. 16.2 N   (at the existing flange tip)
```

Quasi-static force at the bar against the door angle [M]. The steel's gap grows as
g0 + R_mag sin(theta), and F_bar = (2 F_mag(g) R_mag cos(theta) + T_h + T_det) / R_bar:

| theta (deg) | 0 | 0.1 | 0.25 | 0.5 | 1 | 2 | 5 .. 135 |
|---|---|---|---|---|---|---|---|
| low (N) | 1.55 | 1.08 | 0.65 | 0.31 | 0.10 | 0.02 | 0.01 |
| nominal (N) | 2.55 | 1.77 | 1.10 | 0.57 | 0.25 | 0.14 | 0.13 |
| high (N) | 10.5 | 7.4 | 4.7 | 2.6 | 1.2 | 0.77 | 0.69 |

(The nominal 0 deg value, 2.55 N, leaves out the 0.5 N stick term in 2.4.) **The
magnet peak is over within the first 6 mm of the free edge's travel** (1 deg). Over
that distance the arm must ramp up to the peak, and it is the only time the door
resists. The magnets give a released door **6 .. 8 .. 25 mJ** of energy as it closes.

## 3. Dynamics of the blended joint swing (0 .. 135 deg)

**Profile.** move_robot's blended JOINT motion does not specify the door angle against
time, so two shapes bound it.
* Minimum jerk: theta = Theta(10 s^3 - 15 s^4 + 6 s^5), giving alpha_max = 5.77 Theta/T^2
  and omega_max = 1.875 Theta/T.
* Trapezoid, 1/3 accelerating, 1/3 cruising, 1/3 braking: alpha = 4.5 Theta/T^2 and
  omega = 1.5 Theta/T.

Theta = 2.356 rad. The arm's joint blending through 45 waypoints, 3 deg apart, can make
the door's speed uneven. Allow **x1.5** on alpha for that; it changes nothing below.

| T (s) | profile | omega_max (rad/s) | alpha_max (rad/s2) | bar speed (m/s) | I alpha (N m) | inertial F_bar (N) | total peak F_bar (N) |
|---|---|---|---|---|---|---|---|
| 8 | min-jerk | 0.55 | 0.21 | 0.25 | 0.008 .. 0.018 | 0.018 .. 0.039 | 1.6 .. 2.9 .. 12.1 |
| 10 | min-jerk | 0.44 | 0.14 | 0.20 | 0.005 .. 0.011 | 0.011 .. 0.025 | 1.6 .. 2.9 .. 12.1 |
| 12 | min-jerk | 0.37 | 0.09 | 0.17 | 0.004 .. 0.008 | 0.008 .. 0.017 | 1.6 .. 2.9 .. 12.1 |
| 2 | min-jerk | 2.21 | 3.40 | 1.01 | 0.13 .. 0.29 | 0.28 .. 0.62 | 1.6 .. 2.9 .. 12.1 |
| 2 | trapezoid | 1.77 | 2.65 | 0.81 | 0.10 .. 0.22 | 0.22 .. 0.48 | 1.8 .. 3.2 .. 12.5 |
| 3 | min-jerk | 1.47 | 1.51 | 0.68 | 0.06 .. 0.13 | 0.13 .. 0.28 | 1.6 .. 2.9 .. 12.1 |
| 4 | min-jerk | 1.10 | 0.85 | 0.51 | 0.03 .. 0.07 | 0.07 .. 0.16 | 1.6 .. 2.9 .. 12.1 |

In the total peak, F_bar = (I alpha + T_mag(theta) + T_h + T_det) / R_bar, with
I = 0.038 .. 0.084 kg m2. Min-jerk starts with alpha = 0 while the magnets peak. A
trapezoid applies both at once, which is the conservative case.

* **Even the sloppy 2 s swing adds less than 0.7 N of inertia.**
* The 150 g gizmo needs only **m omega^2 R = 0.004 .. 0.3 N** of centripetal force
  (2 s swing).
* In a fast swing the force **turns negative** (the arm brakes the door, pushing the
  bar towards the printer) from about 90 deg on. In the nominal 2 s swing that braking
  force is 0.2 N.

**Direction of the force: two frames.**
* **Door frame** (where the gizmo is mounted): the force a perfectly tracking arm
  applies is always along the tangent t = (+0.028, +1.000). It is a pure +y pull
  (accelerating, magnets, friction), or -y when braking, **at every door angle**,
  because the door frame turns with the door. The gizmo therefore sees F_y plus
  whatever radial F_x the path error adds (section 4f).
* **Gripper and bar frame** (the bar spins, so it keeps the gripper's orientation):
  door-test layout (printer at x 0.80 m, yaw 90 deg), RADIAL tool mode, z = approach
  (away from the robot), y = the fingers' closing axis. Unit opening force [M]:

| theta (deg) | 0 | 15 | 30 | 45 | 60 | 75 | 90 | 105 | 120 | 135 |
|---|---|---|---|---|---|---|---|---|---|---|
| F_z (approach) | -0.91 | -0.97 | -1.00 | -0.95 | -0.67 | +0.19 | +0.83 | +0.98 | +1.00 | +0.95 |
| F_y (closing axis) | +0.42 | +0.23 | +0.01 | -0.30 | -0.74 | -0.98 | -0.56 | -0.18 | +0.10 | +0.31 |
| angle from -z | +25 | +14 | 0 | -18 | -48 | -101 | -146 | -170 | +174 | +162 |

* **0 .. 45 deg**: the arm pulls the bar **back along -z**, out of the fingers.
  Friction alone holds it (2 mu N = 37 .. 62 N, see `robot_and_materials.md` A3), and
  this is where the magnet peak falls. At 12 N worst case the margin is 3, at the
  nominal 2.9 N it is 13. It is still worth a groove or step on the bar.
* **60 .. 90 deg**: the force swings into the **closing axis**, against the finger
  face. That is a form fit, so it holds.
* **105 .. 135 deg**: the gripper **pushes along +z**, the bar bearing on the finger
  roots, which also holds.

With FIXED_AZIMUTH the force turns the same way, more slowly (F_y -0.94 at 135 deg).
The script prints the force through 10 s and 2 s swings at each angle in both frames.

## 4. Accident cases

| # | Case | Model | Load at the bar or gizmo |
|---|---|---|---|
| a | The arm stops abruptly mid-swing (protective stop, stall, collision) | F = I omega / (t_s R_bar) | 10 s swing: 0.2 / 0.8 / 4.2 N for t_s 200 / 50 / 10 ms (nominal I; up to 8 N with the gizmo). 2 s swing: 1.1 / 4.2 / **21 N** (up to **40 N** at I 0.084) |
| b | The arm pulls its maximum | `pull_force.py`: 45 N "spec" at the closed door; 91 .. 161 N at motor peak torque | **45 N in any direction** (design). Over 62 N the grip should slip along the approach axis first, but not in the closing axis (60 .. 90 deg) |
| c | Draught on the door | q = rho v^2 / 2 on 0.166 m2 at 0.18 m | 2 m/s: 0.16 N; 5 m/s: 1.0 N. Negligible |
| d | The door is let go and swings into the frame (174.9 deg [S]), or is caught at 135 deg | Linear-spring stop over s: a_peak = v_bar^2 / s | omega 0.5 rad/s (a careful arm): 0.5 .. 1.8 g. 2.2 rad/s (2 s swing): 10 .. 35 g, i.e. **13 .. 51 N** for 100 .. 150 g. A person flinging it at 5 rad/s: 54 .. 180 g, **53 .. 263 N** |
| e1 | The magnets snap the door shut from a few deg | Magnet energy 6 .. 25 mJ, so omega = sqrt(2W/I) = 0.54 .. 1.06 rad/s; stop over 0.5 .. 2 mm on the holders and seals | 3 .. 48 g, i.e. **3 .. 71 N** on the gizmo mount, along -y |
| e2 | A person slams the door (free edge 1 .. 2 m/s; bar x1.28) | a = v_bar^2 / s, s = 2 .. 5 mm | 1 m/s: 34 .. 84 g, **33 .. 124 N**. 2 m/s: 135 .. 337 g, **130 .. 500 N** |
| f | **The path disagrees with the hinge** | radial error e = 2 delta sin(theta/2), delta = hinge position error | delta 2 / 6 mm (detection): e(135) = 3.7 / 11 mm. The sim's pin at the door_link origin instead of the real (4.4, 3.3) mm: **10.2 mm at 135 deg**. With an arm and gizmo stiffness of k 2 .. 20 N/mm [E], F = k e = 8 .. 400 N, capped by grip slip (37 .. 62 N), the arm (45 .. 160 N) or a failing part |
| g | A person uses the bar as a handle | [E] | 10 .. 50 N in normal use; **100 .. 150 N** when misused (leaning, yanking, -z) |

Notes:
* (a) is mild because the door is light; (d) and (e) are severe only because the gizmo's
  mass sits 100 mm beyond the edge, where the door decelerates hardest. **Keep the gizmo
  light and its mass near the edge.** Each 10 g at the bar adds 3 to 5 N to every
  slam case.
* (f) is the case that will actually happen in service: a stiff position-controlled
  arm, a small error in the printer's pose and the sim's hinge error compound over the
  swing. Three fixes, in order of effect:
  1. Move the sim's `door_hinge` to the real pin (forensics section 13).
  2. Give the gizmo about +-10 mm of spring-centred radial compliance at the bar
     pivot, or run the swing in a compliant or force-limited arm mode (whether ICON
     offers one is unknown).
  3. Detect the printer's pose to 2 mm or better.

  Until then, treat (f) as the 45 N arm case.

## 5. Design loads at the bar centre and the reactions at the mount

**Conventions.**
* Forces on the gizmo at the bar centre (z = 175 mm), in the door frame:
  * F_x is radial: minus is outward, away from the hinge.
  * F_y is out of the pane.
  * F_z is up.
* The gizmo's weight, 1.47 N at x -454 mm (150 g, worst case), is added to every case.
* Moments are taken about the edge point (-356.6, 5, 175) mm.
* The mount sits on the anchor span **x -356 .. -290 mm** (66 mm).
* The F_y and M_z loads go into two y reactions: R_edge at x -356 and R_in at x -290.
  Solve R_edge + R_in = F_y and R_edge x_a + R_in x_b = F_y x_bar - F_x (y_bar - 5 mm).
* A plus sign means the reaction pulls the gizmo off the pane.

Lever: 97 mm from the bar to the edge, 164 mm from the bar to the inboard anchor. So
**R_edge = +2.48 F_y and R_in = -1.48 F_y**: a 45 N pull puts 112 N of tension on the
edge anchor and presses the inboard foot into the pane with 67 N. A push (-y) reverses
both: **the inboard foot must then hold 67 N of tension**, so it needs the screw or a
hook, not contact alone.

Sim bar plane y 16 mm (moments in N m, reactions in N):

| Case | F_x | F_y | F_z | M_x | M_y | M_z (= -0.097 F_y) | R_edge | R_in |
|---|---|---|---|---|---|---|---|---|
| D1 normal opening, 8 .. 12 s, nominal | 0 | 2.9 | -1.5 | -0.02 | -0.14 | -0.29 | 7.3 | -4.4 |
| D2 high magnets and detent, 2 s trapezoid | 0 | 12.5 | -1.5 | -0.02 | -0.14 | -1.22 | 31 | -19 |
| D4 / D5 path mismatch (30 N radial + 10 N) | -/+30 | 10 | -1.5 | -0.02 | -0.14 | -0.64 / -1.30 | 20 / 30 | -10 / -20 |
| D6 gripper misaligned vertically | 0 | 15 | -16.5 | -0.19 | -1.60 | -1.46 | 37 | -22 |
| A1 / A2 arm at 45 N, plus or minus y | 0 | +-45 | -1.5 | -0.02 | -0.14 | -/+4.38 | +-112 | -/+67 |
| A3 arm at 45 N, radially outward | -45 | 0 | -1.5 | -0.02 | -0.14 | 0.49 | -7.5 | 7.5 |
| A4 arm at 45 N, down | 0 | 0 | -46.5 | -0.52 | **-4.53** | 0 | 0 | 0 |
| A5 slam (edge 1 m/s, stop 5 mm, 150 g) | 0 | -49 | -1.5 | -0.02 | -0.14 | 4.79 | -122 | 73 |
| A6 a person leans on the bar (50 N towards the door, 100 N down) | 0 | -50 | -101.5 | -1.12 | **-9.88** | 4.87 | -124 | 74 |

With the arms in the plane y 30 mm (concept A), M_x and the radial cases grow: D5 gives
R_edge 36 N, A3 gives 17 N, A6 gives M_x -2.5 N m. The y-force cases are unchanged.

* **Vertical loads** (A4, A6) give M_y, a moment in the pane's own plane. The pane is
  very stiff in its plane, so the mount carries M_y as a pair of x-direction forces at
  its two arm heights, 120 mm apart: 4.53 / 0.12 = 38 N for A4, 82 N for A6.
* **Sustained loads**: the gizmo's weight gives M_y 0.14 N m and M_x 0.02 N m. The
  M_x peels the foot. These act for months at a 35 to 45 C pane surface, which makes
  them the creep case, not the strength case.

## 6. What limits the door and its parts

All capacities are short-term and have no safety factor [E unless tagged].

| Element | Formula | Capacity | Note |
|---|---|---|---|
| Pane, bearing at the 3.2 mm hole (t 3) | F = sigma_br d t, sigma_br = 0.4 .. 0.7 x yield (PMMA, notch-sensitive) or 0.8 .. 1.2 x (PC); yield 60 .. 65 MPa [D] | PMMA 250 .. 440 N; PC 460 .. 690 N | in-plane load (F_x, F_z) through the screw |
| Pane, shear-out to the edge (e 8.7) | F = 2 (e - d/2) t tau, tau 35 .. 40 MPa | 1.5 .. 1.7 kN | not critical |
| Pane, out-of-plane load through a screw head or washer | Roark, clamped circular plate, central load on r0: sigma = 3(1+nu)F/(2 pi t^2) ln(a/r0) = 0.071 .. 0.075 MPa/N | **PMMA 270 N** at 20 MPa (craze/crack limit, Kt at the hole) / PC 530 N at 40 MPa | Long-term or cyclic: keep below 20 to 30 % of this (PMMA crazes at 10 to 15 MPa sustained). The edge anchor's R_edge acts here if it pulls on the screw |
| Steel flange (1 mm, 24.5 long), point load at its tip | Effective width b = 1.96 L (Jaramillo: root moment 0.51 P per unit width); P_y = sigma_y b t^2 / (6 L); sigma_y 180 .. 300 MPa (mild sheet, grade unknown) | **59 .. 98 N to first yield** (88 .. 147 N plastic); spread over 50 mm: 120 .. 200 N; double that at mid-flange | **The weakest metal part.** Never load the flange tip as a point. Spread the load along z or put it into the flange root, the V-channel or the bend |
| Flange clamped by a printed jaw | Yield at the jaw's edge = the same cantilever with L = the free length beyond the jaw | Rises as 1/L | Chamfer or round the jaw edges (R 1 mm or more) |
| U-bend (R 2 / 3) | Curved beam, factor about 1.2 on yield | Same order per unit width, but the whole 461 mm length carries a wedge load | Not critical, unless loaded at one point to open the U |
| Foam tape, 1420 mm2 (two pads) | Tension sigma A, shear tau A, peel P b, sustained 1.7 kPa (3M static design value); x0.5 at 50 C | VHB-class: 880 / 780 / 430 N peel, 2.4 N sustained. **Generic PE/PU foam: 210 / 210 / 86 N peel**, 2.4 N sustained | Unknown tape [F: "sponge-like"]. **The known failure is that the handle falls off.** A 45 N pull gives 112 N at the edge anchor, more than the generic tape's peel capacity. Put no load on the tape |
| M3 screw, 8.8 | 600 MPa x 5.03 mm2 | 3.0 kN axial, about 1.5 kN shear | never the limit. A printed thread holds about 100 .. 300 N [E]; a heat-set insert about 1 kN |

The tape numbers are typical datasheet values (VHB 4941-class acrylic foam: normal
tensile about 90 psi, overlap shear about 80 psi, peel 20 to 30 lb/in; generic PE foam
about a quarter of that). They are [D-typical], not those of Prusa's tape, which is
unknown. The printed gizmo's own limits (PETG Z strength 18 MPa, PC Blend 21 MPa) are
for the designer: `robot_and_materials.md` B.

## 7. Field test: measure the real door in 10 minutes with household tools

You need a luggage scale (0 to 10 kg, reading to 10 to 50 g; or a spring scale), a loop
of string or a cable tie, a small cup or bag, coins or water, a kitchen scale reading to
1 g, a phone (clinometer or protractor app), and a ruler. Do it with the printer cold
and idle. Read force = reading in kg x 9.81 N.

1. **Level** (1 min): open the door to 90 deg and let go. If it drifts, the printer is
   not level (section 1). Note which way it drifts.
2. **Breakaway at the handle** (3 min): put the loop round the existing handle's flange
   tip at mid-height (about 230 mm from the door's bottom edge, half-way between the
   magnets). Pull with the luggage scale **perpendicular to the pane**, slowly
   (about 2 s to break loose), and read the peak. Repeat 5 times and record the median.
   * **Expected [M]: 2.1 .. 3.9 .. 16 N, i.e. 0.2 .. 0.4 .. 1.6 kg.**
   * At the bar this is F_bar = F_handle x 342 / 459 = 0.75 x the reading.
3. **Each magnet** (2 min): repeat step 2 with the loop at the height of each magnet
   holder (about 65 mm below the door's top edge, and 65 mm above its bottom edge [S]). The pane
   twists, so the reading is mostly that one magnet.
   * **Expected: 0.1 .. 0.17 .. 0.7 kg each** (the magnet's pull x 357 / 342).
   * If the readings sit near 0.5 to 0.7 kg, assume the Gen 2 stack of two magnets
     per holder.
4. **Hinge friction and detents** (3 min): open the door to 20 deg. Tie a thread to
   the flange tip, lead it horizontally and perpendicular to the door over a smooth
   round edge (a pen taped to a box edge), and hang the cup on it. Add coins or water
   until the door starts to move, then weigh the cup on the kitchen scale. Repeat at
   about 85 deg and 105 deg (the reported detents).
   * **Expected: 1 .. 5 g of pure friction (0.01 .. 0.05 N); with a detent 15 .. 90 g
     (0.15 .. 0.9 N) at the handle.**
   * The friction of the round edge adds 10 to 20 % (it reads high, which is safe).
5. **Optional: gaps and stack-up** (1 min): measure how far the free edge stands proud
   of the frame, and measure the handle's flange height above the pane (STEP: 18.4 mm)
   with the ruler. This also tells you which handle variant (glued or screwed) you have
   (`real_door_research.md`).
6. **Optional: door mass** (5 min extra): undo the two M3x5rT screws per hinge [F],
   lift the door off, and weigh it on the kitchen scale.
   * **Expected 0.68 .. 0.76 .. 0.96 kg**, plus the plate if the handle is
     screw-mounted.

Report the medians of steps 2 to 4. A breakaway above 1.6 kg at the handle means the
model is wrong: look for a sticking seal, a warped door or stronger magnets.

## 8. Recommended design and proof loads, and the margins

**The loads, at the bar centre, in the door frame.** The gizmo's own weight is added in
every case.

| Load | F_y (out / in) | F_x (radial) | F_z | Basis |
|---|---|---|---|---|
| Service, normal | +3 (peak +12.5) | 0 | -1.5 | D1 / D2 |
| **Design** (no permanent set, factor 2 on printed strength, creep checked at 45 C for the sustained part) | **+-45 N** | **+-45 N** (one direction at a time with F_y) | **+-20 N** (plus weight) | arm stall (A1 to A3); path mismatch up to grip slip (D4 / D5, f); misalignment (D6); slam at 1 m/s and 5 mm with a 150 g gizmo (A5, 49 N) |
| **Proof** (once after assembly, 30 s each, on the real door; pass = no slip, no set over 0.5 mm, the door still closes and latches) | **+70 / -70 N** | **-70 N** (outward) | **-45 N** | 1.5 x design; covers 2 x grip slip in y |
| Fuse (the gizmo should break here, before the door) | 120 .. 150 N | 120 .. 150 N | 100 N | below the pane's 270 N (PMMA) and the flange's 120 to 200 N spread capacity |

**The proof load is a static pull with the luggage scale**, at the bar centre, with the
door held closed by hand (for +y) or resting against the frame (for -y). Never prove the
door against the flange tip alone.

**The mount at the design load** (45 N, 66 mm span):
* R_edge = 112 N and R_in = 67 N, both reversing with the sign of F_y.
* M_z at the edge = 4.4 N m; M_y = 0.9 N m from 20 N vertical (4.5 N m in case A4).

**Margins at the design load** (capacity / demand):

| Element | Demand at design | Capacity | Margin | Status |
|---|---|---|---|---|
| Arm / grip vs normal opening | 3 (12.5 worst) N | 45 N arm, 37 .. 62 N grip | 3 .. 15 | estimate |
| Foam tape, if loaded | 112 N edge reaction | 86 N (generic) .. 430 N (VHB) peel | **0.8 .. 3.8** | **do not load it** |
| Flange tip, point load | 112 N | 59 .. 98 N | **0.5 .. 0.9: fails** | **never point-load the tip** |
| Flange, load spread over 50 mm, or into the root / V | 112 N | 120 .. 200 N (x2 at mid-flange) | 1.1 .. 3.6 | marginal at the tip; fine in the V or at the root |
| Pane, out-of-plane at the M3 hole, with a washer or foot (r0 4.5, a 12) | 112 N (R_edge through the screw) | PMMA 280 N, PC 560 N | 2.5 .. 5 (short-term); sustained much lower | unverified material and thickness |
| Pane, in-plane bearing at the hole | 45 N | 250 .. 690 N | 5.5 .. 15 | estimate |
| M3 screw | 112 N | 3 kN | > 25 | ok |
| Gizmo vs slam (edge 2 m/s, stop 2 mm) | 330 .. 500 N | fuse 120 .. 150 N | < 1 | **the gizmo breaks by design**; keep it light, put a note on the printer |

**Unverified, all of it:**
* magnet grade, count and gap (+-50 % model);
* hinge friction and detents;
* the seals' foam;
* the tape type and whether the handle is glued or screw-mounted;
* pane material (PC or PMMA) and thickness;
* the flange steel's yield;
* the arm's real stiffness and stop time;
* the shape of the move_robot door-angle profile;
* every slam and misuse number.

Section 7 settles the first three in 10 minutes. The flange and pane limits need a
coupon or a sacrificial-handle test before the proof load is applied to the user's own
door.
