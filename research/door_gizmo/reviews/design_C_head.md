# Design C, the "head": turning bar, pivots, corner stages, arms, spine

> **Note (2026-12-09):** the geometry generator scripts this document names (`build_A/B/C/D/E.py`, `build_D_rev0.py`, the FEM geometry builders `fem_geom.py` / `blade_geom.py`, `cad/scripts/01_import_step.py`, `02_export_parts.py`, `05_export_region.py`, `export_sim_meshes.py`, `make_tests_E.py`) and the `cad/work/` cache were removed from the repo at the user's request. Their outputs (STEP/STL/3MF, JSON, renders) are kept. Backup of every script and of `cad/work/`: `/home/berti/door_gizmo_generators_backup.tar.gz` (outside the repo). Scripts that still read `cad/work/` (the `check_*`, `render_*` and `cad/scripts/03..09` analysis scripts) need it restored from that backup before they can run again.

Status: concept design with CAD, hand calculations and clash checks. **Nothing here has been
printed, assembled or tested.** Every number about the real printer, door and arm inherits the
"unverified" status of `facts/*.md`. Confidence tags: **[CAD]** measured on the model built by
`cad/C_head/build_C.py`, **[calc]** hand calculation shown here, **[DS]** datasheet / catalogue,
**[facts]** taken from a fact sheet, **[E]** engineering estimate, **[UNVERIFIED]** must be
measured on real parts before relying on it.

Files (all in `research/door_gizmo/cad/C_head/`):

* `build_C.py`: parametric FreeCAD script, headless: `freecad.cmd research/door_gizmo/cad/C_head/build_C.py`
  (about 5 min, most of it the clash sweep). Overrides: `HEAD_PARAMS='{"Y_C": 33, "Z_C": 150, "X_I": -325}'`.
  `FLEX` false gives the rigid head (`HEAD_PARAMS='{"FLEX": false, "GAP": 2.0, "OUT_SUB": "out_rigid"}'`).
* `out/` (compliant head, the recommendation, y_c 28): `C_head_frame_doorlink.step/.stl`,
  `C_head_frame_print.step/.stl` (placed for printing), `C_head_bar_doorlink.*`, `C_head_bar_print.*`,
  `C_head_grip_pad_TPU_print.*` (optional), `C_head_assembly.step/.stl` (printed + bought parts, door_link frame),
  `placeholder_mount.step`, `report.json` (every number of section 9).
* `out_rigid/`: the same without the flexures; `out_yc34/`: the compliant head at y_c 34 (to show the y_c limit).

## 0. Summary

* **One printed frame** (spine plate + two arms + two flexure-mounted corner stages, PETG, printed flat
  on its front face, no supports), **one printed bar** (PETG, 40 x 16 x 100, standing on its end), and
  bought parts only: **2 x MR126ZZ** (6 x 12 x 4) ball bearings, **2 x shoulder screws d6 x 16, M5**,
  **2 x M5 nuts**, **2 x 6.4 x 11 x 1.6 washers**. Tools: 3 mm hex key, a vise or clamp to press the
  bearings. No drilling, reaming, heat-set inserts or special tools.
* The bar turns without limit on the two ball bearings; the axial load runs through a greased washer
  under each screw head. **Friction torque about 0.5 to 2.5 mN m in normal use, under 10 mN m at the
  20 N vertical design load** [calc, UNVERIFIED].
* New after `loads_and_physics.md`: each corner stage hangs on **two parallel PETG blades** (1.0 x 22 x
  46 mm), so the bar can move **+-10.5 mm in the door's radial direction (x)**, centred by the blades'
  own stiffness (**1.36 N/mm total, 14 N at the stop**), with hard stops at +-10.5 mm. No springs, no
  sliding friction. The rigid head (no flexures) is kept as a fallback (`FLEX` false).
* Grip point (bar centre) at (x_bar -454, y_c, z_c); recommended **y_c 28** (not 31..34: at 135 deg the
  gripper body's corner passes behind the door's free edge; section 9.4). Interface plane x_I -327
  (arm length 127 mm from the bar axis to the interface).
* Mass (sliced PETG + bought steel): see section 7; **the compliant head is 150 g, the rigid head 117 g** (sliced; target < 150 g).
* The head is **not** a fuse by itself: its weakest member fails above about 300 N at the bar
  [calc]. The 120-150 N weak link must be designed into the mount or the interface screws (section 6.6).

## 1. Coordinates, interface, parameters

Door_link frame, mm: x from the sim hinge axis towards the free edge (negative), y out of the pane, z up,
door closed. Real hinge pin at (4.446, 3.276) [facts].

| Parameter | Default | Range / rule |
|---|---|---|
| Bar axis (grip point) | x -454, y y_c, z z_c | x fixed (sim, robot reach) |
| y_c | **28** | 28 .. 29 recommended (see 9.4); the flange tip needs y_c >= 27 (arms' back face = y_c) |
| z_c | 175 | 100 .. 200; the head spans z_c -120.5 .. +120.5 |
| x_I (interface) | **-327** | >= -329.2 so the spine (x_I-8 .. x_I) clears the flange tip (x -337.69) by >= 0.5; -327 gives 2.7 mm |
| Spine plate | 40 (y) x 140 (z) x 8 (x), y_c +-20, z_c +-70 | fixed interface; head on x < x_I, mount on x > x_I |
| Interface holes | 4 x dia 4.5 through, at (y_c +-12, z_c +-50) | fixed; M4 screws from the head side, heads on the spine's -x face |
| Arm spacing (centres) | 124 | gripper body +-40.7 needs the arms' inner faces >= +-52 |
| Arm section | 20 (y) x 13 (z), y y_c .. y_c+20 | front face flush with the spine's front (print bed face) |
| Bar | 40 x 16 x 100, vertical edges R4, end edges 1.5 x 45 deg | the sim's 40 x 16 x 100 kept |
| Bar-to-stage gap | 3.5 (FLEX) / 2.0 (rigid) | FLEX: the stages move 1.44 mm towards the bar each at full travel |
| Flexure | 2 blades per corner, t 1.0 (x), b 22 (y), L 46 (z), travel +-10.5 | section 5 |

The bar's rest yaw (its 40 mm side along the approach at the closed door, RADIAL tool mode, door-test layout,
real hinge) is **63.1 deg** about z in the door frame (sim: 62.7 deg) [CAD].

## 2. Parts and dimensions (with tolerances)

General tolerance for printed parts: +-0.2 mm on outside dimensions in the print plane, +-0.1 mm in the
print's z (layer quantised), holes as in the fit table. Bought parts: catalogue tolerances.

### 2.1 Frame (printed, PETG), one part

* Spine: 8 x 40 x 140 plate at x_I-8 .. x_I with a 20 x 70 lightening window (centred) and the 4 interface
  holes **4.5 CAD (prints about 4.25; an M4 passes; ream not needed, a 4.5 drill by hand if tight)**. The
  head-side front edge carries a 3.5 (y) x 7 (x) relief over z_c +-54.5 (gripper body clearance, 9.3).
* Arms: 20 x 13, z_c +-(55.5 .. 68.5), from the spine (x -335) to the posts (x -426), R1.5 inner root fillet
  (bigger is impossible: the M4 heads (dia 7, ISO 7089 washer 9) at z_c +-50 come within 1.0 of the arm).
* Corner stage (top; the bottom is the mirror image): 22 (x) x 31 (y, y_c-11 .. y_c+20) x 15 (z, z_c+53.5 ..
  +68.5). It holds, from the bar outwards: the bearing pocket (open to the bar), a 3.4 mm lip with the
  shoulder's clearance hole, and the washer counterbore.
* Flexure: two blades on the stage's x ends, 1.0 x 22 x 46, rising to a bridge (54 x 22 x 6, with a 12.5
  hole above the screw for assembly), which comes back down to the arm through a post (6 x 22, +x side,
  10.5 from the stage = +x stop) and carries a stop tab (5 x 22, -x side, 10.5 from the stage = -x stop).
* Overall 153.5 (x) x 40 (y) x 241 (z). Print footprint 153.5 x 241: fits the Core One's 250 x 220 bed only
  with the 241 along X (4.5 mm margin per side) [CAD; check in the slicer, no brim].

### 2.2 Bar (printed, PETG; PLA possible, see 8)

* 40 x 16 x 100, vertical edges R4 (flat grip face 32 x 100 on each 40 mm face), end edges 1.5 x 45 deg.
* Each end: dia 6.40 CAD hole (shoulder locator) through a 3.0 end wall; below it an M5 nut pocket 8.45 AF
  CAD x 4.2 high with a side slot to one 16 mm face (top end: +u face, bottom end: -u face); then a dia 5.60
  thread clearance hole down to 14.0 mm from the end.
* Vision marks: a 1.2 wide x 0.6 deep vertical groove on the middle of both 16 mm faces (z_c +-35) and a
  1.2 mm ring groove at z_c on the same faces; fill with white paint pen.
* Optional grip skins: 2 x TPU 95A 30 x 50 x 1.0, glued (CA) on the 40 mm faces at z_c +-25.

### 2.3 Fit table (CAD = value in the model; "after" = expected printed size using the 0.25 mm hole shrink of `robot_and_materials.md` C2/C3; target = what to measure)

| Fit | Mating part | CAD | Expected after print | Target after print | Rule / reason |
|---|---|---|---|---|---|
| Bearing pocket bore (horizontal in print, teardrop) | MR126 OD 12.000 -0.008 | 12.40 | 12.15 | 12.05 .. 12.20 (clearance) | 0.15 clearance after shrink; the press is done by the ribs |
| Bearing pocket crush ribs (3 x 1.0 wide, at 90/210/330 deg) | same | crest 12.10 | crest 11.85 | 11.80 .. 11.95 | 0.05 .. 0.10 per rib interference; fallback: Loctite 641 or CA if loose |
| Lip hole (horizontal, teardrop) | shoulder 6 f9 (5.97 .. 5.99) | 6.85 | 6.60 | >= 6.45 | never touches (0.3 mm radial) |
| Washer counterbore (horizontal, teardrop) | washer 11.0 | 11.85 | 11.60 | >= 11.4 | >= 0.3 moving clearance (Prusa rule) |
| Bar shoulder hole (vertical in print) | shoulder 6 f9 | 6.40 | 6.15 | 6.10 .. 6.25 | locates the bar on the screw, 0.15 clearance |
| Bar thread hole | M5 | 5.60 | 5.35 | >= 5.2 | |
| Bar nut pocket | M5 nut 8.0 AF x 4.0 | 8.45 AF x 4.2 | 8.2 AF x 4.1 | nut slides in by hand | 0.2 clearance + shrink |
| Interface holes (horizontal) | M4 | 4.50 (fixed) | 4.25 | M4 passes | fixed by the interface |
| Blade thickness | n/a | 1.00 | 0.95 .. 1.10 [E] | measure: k scales with t^3 | two 0.45-0.50 lines |
| Bar-to-stage gap | n/a | 3.5 | 3.3 .. 3.7 | >= 3.0 | |
| Axial play (per end) | stack | 0.2 + 0.2 (nut pocket) | 0.1 .. 0.6 | bar spins, 0.2 .. 0.8 total | shim with a DIN 988 6x12 ring if tight (rare: then the head clamps the lip) |

Every printed fit is **[UNVERIFIED]**: print the bearing stage and a 20 mm bar stub first (section 10).

## 3. Pivot: concept and hardware

Load path: bar -> nut (jammed on the screw) and the 6.40 hole -> shoulder screw (turns with the bar) ->
MR126ZZ inner ring -> balls -> outer ring -> printed pocket in the stage -> two blades -> bridge -> post -> arm
-> spine -> 4 x M4 -> mount. Axially: the top screw head hangs the bar on a washer that rests on the top
stage's lip (downward loads); the bottom screw head takes upward loads on the bottom lip.

Why this layout:
* The corner spacing is fixed by the frame, so the bar must go in sideways and the axles in from outside. A
  **shoulder screw that turns with the bar** needs no thread in printed material, no heat-set insert and no
  tool beyond a 3 mm hex key: the M5 nut sits in a hex pocket in the bar and the screw's shoulder step jams
  against the nut (metal on metal), so the bar's plastic carries no preload.
* **Ball bearings, not igus GSM bushings**: a GSM-0608-06 at mu 0.08..0.15 [DS] under the 22.5 N pivot load
  at 3 mm radius gives 5..10 mN m per pivot, above the "few mN m" target; a ball bearing gives about 0.1 mN
  m for the load plus its grease drag.
* The axial load is not passed through the bearing (that needs a spacer that touches only the inner ring,
  OD <= 7.5 for an MR126, which is not a stock washer). It goes through a greased steel washer on the printed
  lip, which carries only the bar's weight (0.3 N) in normal use.

Bought parts (BOM in section 11): MR126ZZ, d 6 x D 12 x B 4, Cr 715 N, C0r 292 N
([Misumi values via search](https://my.misumi-ec.com/vona2/detail/221000531116/)) [DS]. Shoulder screw
d1 6 x 16, M5 x 9.5 thread, head 10 x 4.5..5, 3 mm hex: **not ISO 7379** (ISO 7379 starts at 6.5 mm), but a
catalogue item ([Elesa ISO 7379-6-M5-16](https://www.elesa.com/en/elesab2bstoreoc/shoulder-screws-with-collar-iso-7379),
McMaster "metric steel shoulder screws", Misumi MSB6-16) [DS]; head height differs (Elesa 4.5, McMaster 5):
the model uses 5; the head top is then 0.7 below the stage's outer face.

Grease: the bearings as delivered (ZZ, factory grease; do not wash). A thin film of PTFE grease (for example
Super Lube 21030) on both faces of each washer and on the shoulder where it passes the lip. No grease on the
bar's grip faces. PETG tolerates silicone/PTFE greases [E]; avoid solvent sprays.

## 4. Friction torque [calc, UNVERIFIED]

* Bearings: M = 0.5 mu P d with mu 0.0015 (deep groove), P 22.5 N per bearing at 45 N, d 6: **0.1 mN m per
  bearing** load term; grease/shield drag of a ZZ miniature bearing **0.2 .. 1 mN m** each [E] (catalogue
  starting torques of 6 mm miniature bearings are of this order; measure).
* Washer thrust: T = mu F r_m with mu 0.1 (greased steel on steel or PETG), r_m 4.3 mm:
  bar + screws 0.5 N: **0.2 mN m**; 5 N vertical from the gripper: 2.2 mN m; 20 N design: 8.6 mN m.
* **Normal use (pull <= 12 N, vertical <= 2 N): about 0.5 .. 2.5 mN m. Design 45 N + 20 N vertical: about 10 mN m.**
* What it is compared with: the gripper's friction torque on the bar about z is 2 x mu x N x r_eff =
  2 x 0.3 x 62 N x 0.010 m = **0.37 N m** at the holding torque; the pivot uses under 1 % of it in normal use.

## 5. Radial compliance (flexure), why and how

`loads_and_physics.md` 4f: the arm's commanded circle misses the real hinge by up to 10 mm at 135 deg (sim
hinge 5.5 mm off the real pin, detection 2..6 mm); a stiff gizmo turns that into 8..400 N. The fixes it ranks
are (1) move the sim hinge to the real pin, (2) +-10 mm of spring-centred radial compliance, (3) better
detection. The head takes (2); (1) is still the cheapest and should be done anyway.

Choice: **parallel-blade flexure, not springs on a slide.** A slide with springs needs 4 springs, 2 sliding
carriages in printed slots and has stick-slip: under the 45 N pull the carriage presses on its slot wall and
needs mu x 22.5 = 7 N extra per corner to move, it collects dust and would need cleaning. The blades have no
friction, no extra parts, centre to within the material's hysteresis, and are printed with the frame. They
cost height (z_c +-120.5 instead of +-68.5), about 15..20 g, a fatigue question (below), and a 1.44 mm z
shortening at full travel (taken by the 3.5 mm gap).

Direction: the path error is radial about the hinge, i.e. along door-frame x at the bar (the bar is 97 mm
beyond the edge, at y_c 28 the radial direction is within 4 deg of x). The blades are stiff in y and z.

Numbers (fixed-guided blade, E 1500 MPa along the strands [facts], t 1.0, b 22, L 46, 4 blades in parallel):

| Item | Formula | Value |
|---|---|---|
| Blade stiffness | k = 12 E (b t^3/12) / L^3 | 12 x 1500 x 1.833 / 97336 = 0.339 N/mm |
| Total radial stiffness | 4 k | **1.36 N/mm** |
| Force at 4 mm (residual error after fixing the sim hinge) | | 5.4 N |
| Force at the 10.5 mm stop | | **14.2 N** (below the 37 N grip slip) |
| Blade strain at the stop | eps = 3 t d / L^2 | 1.49 % (22 MPa); at 4 mm 0.57 % (8.5 MPa) |
| Parasitic z shortening | 0.6 d^2 / L | 1.44 mm per stage at 10.5; bottom gap left 3.5 - 2 x 1.44 = 0.62 mm |
| Blades under vertical loads | both corners' blades are always in **tension** (the top stage hangs from its bridge for -z loads, the bottom stage for +z loads) | no buckling case |
| y stiffness (F_y through the blades, in-plane) | guided in-plane bending + shear | about 0.1 mm per corner at 22.5 N |

Fatigue [E, UNVERIFIED]: one swing per door opening (a few thousand per year). At the residual 4 mm (8.5 MPa
amplitude, about 18 % of the 47 MPa yield) printed PETG strands along the blade should survive 10^5..10^6
cycles; at the stop (22 MPa) much less. Kill criterion in section 12. Creep: the blades are unloaded at rest.

The bar's softness in x also helps the grasp: at the closed door the fingers close along (0.89, -0.45) in x, y,
so a lateral grasp error is absorbed by the bar sliding up to 10.5 mm towards the gripper's centre (at about
1.4 N/mm) instead of loading the arm and door.

## 6. Loads, stresses and safety factors [calc]

Design loads at the bar centre (`loads_and_physics.md` 5): **F_x +-45, F_y +-45, F_z +-20 N plus weight;
proof +-70 N in +-y and -x, 45 N in -z**. PETG: XY yield 47 MPa, Z (interlayer) 18 MPa, E 1.5 GPa [facts].
Distances: bar axis to spine face 119 mm, to interface 127 mm; bearing span 2 x (53.5 + 0.3 + 2) = 111.6 mm.
A bar load is shared by the two pivots; with the gripper up to 19 mm off centre the worse pivot takes up to 0.67 F.

### 6.1 Bar (printed standing: layers across the bar axis, so bending tension is interlayer)

* Midspan bending, proof 70 N: M = 70 x 111.6 / 4 = 1953 N mm. Section (40 x 16 weak axis, printed shell
  1.35 + 15 % infill, holes ignored): I about 13 653 - 36.4 x 12.4^3 / 12 = 7 870 mm^4 (shell only),
  sigma = 1953 x 8 / 7870 = **2.0 MPa** vs 18 MPa interlayer: **SF 9** (at 150 N: 4.3 MPa, SF 4).
* Gripper squeeze 219 N (moving cap) on about 440 mm2: 0.5 MPa on the face, fine.
* End wall (3 mm, punched by the nut under 45 N axial): tau = 45 / (pi x 8.5 x 3) = 0.56 MPa.

### 6.2 Pivot hardware

* Shoulder screw bending at the bar end, lever bar end to bearing centre 3.5 + 0.3 + 2 + 1.5 (half the end
  wall) = 7.3 mm, worse pivot 0.67 x 70 = 47 N: M = 343 N mm, sigma = 32 M / (pi 6^3) = **16 MPa** (12.9 steel).
* Bearing: 47 N radial vs C0r 292 N: **static SF 6.2**; at 150 N at the bar (100 N per bearing) SF 2.9.
* Pocket bearing pressure: 47 / (12 x 4) = 1.0 MPa (PETG, across layers in the frame's flat print: the pocket
  wall is built of layers stacked in y, the load is in x/y: compression, fine).
* Lip under the washer, proof -z 45 N: punching tau = 45 / (pi x 11 x 3.4) = 0.38 MPa.
* Nut pocket reaction while tightening 1.2 N m: about 1.2 / (6 x 0.004) = 50 N per flat on 4 x 2 mm2 = 6 MPa.

### 6.3 Flexure, bridge, post, stop tab (per corner, worse corner 0.67 F)

* F_y proof 47 N through 2 blades (in-plane, guided): M = 23.5 x 46 / 2 = 541 N mm, Z = 1 x 22^2 / 6 = 80.7 mm^3:
  **6.7 MPa**, shear 23.5 / 22 = 1.1 MPa: SF 7.
* Bridge (6 x 22) carrying 47 N in y over 24.5 mm to the post: M = 1150 N mm, Z = 6 x 22^2/6 = 484: 2.4 MPa.
* Post (6 x 22), F_y 47 N at the bridge, 52 mm above the arm: M = 2440 N mm about x, Z = 6 x 22^2/6 = 484:
  **5.0 MPa**.
* F_x proof 70 N after the stop (spring 14 N): 28 N per corner on the stop. -x stop tab (5 x 22, hanging 52
  mm from the bridge): M = 1460 N mm, Z = 22 x 5^2/6 = 91.7: **15.9 MPa, SF 3.0** (the highest stress in the
  head at proof). The +x stop is the post's foot (short lever): small. Bridge corner then carries the same
  1460 N mm in z-bending, Z = 22 x 6^2/6 = 132: 11 MPa.

### 6.4 Arms (20 x 13, L 119 to the spine face)

* F_y design 45 N, worse arm 30 N: M_z = 3570 N mm, Z_z = 13 x 20^2 / 6 = 867: 4.1 MPa. Proof 47 N: **6.5 MPa**.
* F_z design 20 N, one arm (vertical loads go to the top or the bottom stage only): M_y = 2380, Z_y = 20 x 13^2/6 =
  563: 4.2 MPa. Proof 45 N: **9.5 MPa**.
* Worst corner, proof F_y and F_z together: 16.0 MPa: **SF 2.9 on yield (proof), SF 5.7 at design** (8.3 MPa).
  Root fillet R1.5 (Kt about 1.6 at the arm/spine corner): peak 26 MPa at proof, local.
* Deflection at the bar, F_y 45 N design: arm F L^3 / (3 E I), I_z = 13 x 20^3 / 12 = 8667, 22.5 N per arm:
  22.5 x 119^3 / (3 x 1500 x 8667) = **0.97 mm** + flexure/bridge/post about 0.3 mm = about 1.3 mm.
  F_z 20 N down on the top arm alone: I_y = 3662: **2.0 mm** (at proof 45 N, 4.6 mm: the bar then lands on
  the bottom stage, a second load path).

### 6.5 Interface (4 x M4 at y_c +-12, z_c +-50)

F_y at 127 mm gives M_z = 127 F_y; prying about the plate's edge (pivot at y_c -+20, screws at 8 and 32 from
it): T_far = M x 32 / (2 (32^2 + 8^2)) = 1.87 F_y. F_z gives M_y = 127 F_z over the z pairs (100 mm): 0.64 F_z
per screw; F_x adds F_x / 4.
* Design: 1.87 x 45 + 0.64 x 20 + 11 = **108 N** per screw; proof (70 N): 165 N. M4 8.8: 7 kN proof: no issue.
* Under the head: ISO 7089 washer 4.3 x 9 (larger ISO 7093 12 mm washers do not fit: the arm is 1.0 mm away).
  Preload 0.3..0.4 N m (about 400..500 N): 8..10 MPa on PETG under the washer. **Creep: PETG loses about
  11.5 % preload per week** [facts]; the spine sits 6 mm in front of a pane that may be 35..45 C. Re-torque
  after a week; medium threadlocker. The remaining preload must stay above the 165 N proof tension per screw.

### 6.6 Where it breaks; the 120-150 N fuse

Head failure loads [calc, PETG yield, no SF]: arms (both, F_y) 2 x 47 x 867 / 119 = 685 N; -x stop tab 70 / 15.9 x
47 = about 210 N in -x; blades in-plane about 330 N per corner (F_y 490 N); bearings 290 N static per bearing.
**The head's weakest member is the -x stop tab at about 200 N (radial outward); in y it holds well above 400 N.**
So the head is not the weak link the loads sheet asks for (120-150 N, before the door). Options, in order:

1. Put the fuse in the mount, next to the door's own weak points (the flange tip yields at 59..98 N as a point
   load [facts]), which only the mount designer can see.
2. Fuse the interface: 4 x **M3 nylon (PA66) screws** with M3 nuts or inserts in the mount, through the 4.5
   holes with 3.2 x 9 washers. M3 PA66 breaks at about 5.03 mm2 x 60..80 MPa = 300..400 N; with T_far =
   1.87 F_y that is **F_y 160..215 N** [calc, PA66 strength DS-range, wet nylon about 30 % lower:
   110..150 N]. It needs the mount's thread to be M3 instead of M4 (interface change: coordinator decision).
   Nylon creeps; a fused joint needs re-torque and inspection. **UNVERIFIED: pull-test 3 joints.**
3. Not recommended: a notched arm. FDM strength scatters by +-20..30 % and the whole frame is lost.

## 7. Mass

| Item | Mass (g) | Source |
|---|---|---|
| Frame, compliant, PETG 3 perimeters, 15 % gyroid | 95.0 (7 h 34 min) | sliced, PrusaSlicer 2.8.1 with generic settings (no Core One profile in 2.8.1), density 1.27; shell model in `report.json`: 105 |
| Frame, rigid | 62.0 (5 h 00 min) | sliced, same settings |
| Bar, 3 perimeters, 15 % gyroid | 29.6 (incl. skirt) | sliced |
| 2 MR126ZZ + 2 shoulder screws + 2 nuts + 2 washers | 25.4 | CAD volumes x 7.85 g/cm3 (bearings modelled solid, real about 2 x 1.7 g lighter) |
| TPU skins (optional) | 3.6 | CAD |
| 4 x M4 screws + washers (with the mount) | about 8 | E |

**Total, compliant head: 95.0 + 29.6 + 25.4 = 150 g** (about 148 g with real bearings); **rigid head 117 g**.
That is at the 150 g target, not under it. Cheapest further cuts if needed: the bar to 2 perimeters (-5 g),
shoulder screws d6 x 16 in stainless or a lighter make (-2 g), the rigid head (-25 g).

The door is 0.76 kg. Gravity on the head acts along the hinge axis and gives no torque about it, so the
magnets are unaffected while the printer stands level: a 1 deg tilt gives m g r sin(1 deg) = 0.15 x 9.81 x
0.46 x 0.0175 = 0.012 N m, against a breakaway torque of 1.6..12 N x 0.459 m = 0.7..5.5 N m [facts 2.4]: under
2 %. What the mass does change: the hinge's sag moment +0.68 N m (+43 % on the door's own 1.56 N m), the door's
inertia about the pin +0.15 x 0.46^2 = 0.032 kg m2 (+70 %), and every slam case (3..5 N per 10 g [facts]).

## 8. Print plan (Prusa Core One+, 0.4 brass nozzle)

| Part | Orientation | Profile base | Overrides | Support | Time (est.) |
|---|---|---|---|---|---|
| Frame | **flat on its front face** (the robot-facing y_c+20 face on the bed), 241 mm along the printer's X | 0.20mm STRUCTURAL @COREONE 0.4, Prusament PETG @COREONE | 3 perimeters (blades print as 2 lines of 0.5), 5 top / 4 bottom, 15 % gyroid, nozzle 250 C, a 100 % infill modifier box around each stage and the arm roots, seam painted on the back (door-side) faces, no brim (bed margin 4.5 mm) | none: every z_door hole is horizontal in print and modelled as a 45 deg teardrop; the spine window bridges 8 mm | 7 h 34 min (sliced, generic speeds) |
| Bar | standing on an end face | same | 3 perimeters, 15 % gyroid, seam on a 16 mm face, ironing off | none (the nut slot roof bridges 8.45 mm) | 2 h 16 min (sliced) |
| TPU skins (optional) | flat | generic TPU 95A | 100 % | none | 10 min |

Layer lines run along the arms, the blades and the bridge (all in the print plane). The only interlayer loads
are the bar's bending (2 MPa at proof) and the pocket walls' hoop stress.

**PETG vs PLA, honestly:**
* Bar: **PLA works** (no sustained load; stiffer, better grip faces). Risk: brittle in a slam; HDT about 55 C
  is fine for a part 100 mm outboard of the door in room air.
* Frame, compliant: **PLA no.** The blades cycle to 1.5 % strain at the stop; PLA's strain at yield is about
  2..3 % and it fatigues and cracks; and the spine sits in front of a possibly 35..45 C pane under screw preload.
* Frame, rigid: **PLA only if** the pane's edge is measured below about 35 C in a long print; otherwise the M4
  preload and the bearing press fit creep out. PETG is the default; PC Blend or ASA if the pane runs hot.

## 9. Verification evidence (from `out/report.json`, `out_rigid/report.json`, `out_yc34/report.json`)

Method: the head (frame, bar swept as a dia 43.1 cylinder for any yaw, screw heads) and a placeholder mount
(x_I .. x_I+12, y_c +-20, z_c +-70) are checked against the 53 named bodies of
`cad/reference/door_handle_region.step` (Core One CAD, glued handle version, **not the Gen 2: unverified**)
with B-rep `distToShape` and boolean `common`. Door bodies (pane, strip, pads, door hinge halves and their
screws) move with the head; everything else is fixed. The door is turned about the **real pin (4.446, 3.276)**
from 0 to 135 deg in 1 deg steps. The gripper is the sim's collision model (body box 84 x 184 x 81.4 mm and
the 19 finger boxes per finger, `models/rebot_b601_rs_gripper`), tool 15 mm past the bar centre, RADIAL
azimuth from the robot base in the door-test layout (printer at x 0.80, y -0.0064, yaw 90 deg), every 5 deg.
The gripper model has no wrist or arm links behind the body: those are not checked.

### 9.1 Mass and slicing

| Variant | Frame (sliced, g) | Bar (sliced, g) | Bought (g) | Total (g) | Frame print time |
|---|---|---|---|---|---|
| Compliant (`out/`) | 95.0 | 29.6 | 25.4 | **150** | 7 h 34 min |
| Rigid (`out_rigid/`) | 62.0 | 29.6 | 25.4 | **117** | 5 h 00 min |

Sliced with PrusaSlicer 2.8.1 and generic settings (3 perimeters, 5/4 solid layers, 15 % gyroid, 0.2 mm,
density 1.27): 2.8.1 has no Core One profile (`robot_and_materials.md` D1), so times are indicative only.

### 9.2 Door, frame and printer side (y_c 28, z_c 175, x_I -327)

| Check | Result |
|---|---|
| Head vs the door's own bodies, door closed (head is fixed to the door) | no overlap; nearest: frame to strip (flange tip, near the spine) **2.69 mm**, spine to pane outer face **3.0 mm** |
| Placeholder mount vs door, closed | no overlap; 3.0 mm to the pane (a real mount is designed against these) |
| Head + placeholder vs fixed bodies (frame profiles, seals, side panel, side window, display bar, screws, magnets), 0..135 deg | **no overlap at any angle; minimum 6.3 mm** (door seals, at 0 deg; seals are behind the pane plane), then 6.7 mm to the frame's M3 screw head, 11+ mm to the front profiles |
| Printer side x -381.75 | the head is in front of the frame's front plane (y >= 8 at the spine, >= 17 at the corner stages, >= 6.5 for the bar's sweep) where nothing stands [facts 9]; the side panel is never closer than the 6.3 mm above |
| Flange tip vs arms | arms' back face y 28 vs flange tip y 23.45: 4.5 mm |
| Bar 360 deg sweep vs frame | 3.5 mm (bar end to stages); also 3.5 mm with the bar shifted +-10.5 mm in x |
| Rigid variant (`out_rigid/`) | the same: no overlap, minimum 6.3 mm, 2.69 mm to the strip |
| Not covered | the Gen 2 door, a door handle plate if fitted, anything beside the printer in the cell, the region above z 308 (the reference was cut at z 308; the head reaches z_c + 120.5 = 295.5 at z_c 175) |

### 9.3 Gripper vs head over the swing (sim gripper, nominal grasp)

| theta (deg) | 0 | 15 | 30 | 45 | 60 | 75 | 90 | 105 | 120 | 135 |
|---|---|---|---|---|---|---|---|---|---|---|
| tool yaw in the door frame (deg) | -116.8 | -105.5 | -91.9 | -73.3 | -41.1 | 13.5 | 55.9 | 78.7 | 93.9 | 106.0 |
| gripper to frame (mm) | **6.8** | 18.8 | 38.0 | 34.7 | 29.1 | 35.2 | 39.8 | 40.2 | 39.4 | 18.0 |
| gripper to M4 heads | 28.7 at every angle | | | | | | | | | |
| gripper to placeholder mount | 12.3 | 25.6 | 48.2 | 83.4 | 108 | 110 | 107 | 73 | 45 | 24.9 |
| gripper to door (pane, strip) | 16.7 | 37.9 | 63.4 | 80.0 | 82.3 | 82.4 | 79.7 | 52.4 | 25.2 | **3.6** |

The bar turns by 223 deg relative to the arms between 0 and 135 deg (tool yaw -116.8 -> +106.0): the 360 deg
free pivot is needed, a limited-angle bearing would not do.

Entry at the closed door with the fingers **open** (half gap 45.5 mm), errors in the closing (lateral) axis
and in z; distance gripper to frame (mm):

| lateral error (mm, + = towards the spine) | -10 | -5 | 0 | +5 | +10 |
|---|---|---|---|---|---|
| z error 0 | 14.8 | 11.8 | 6.8 | **1.8** | **contact** |
| z error +-12 | 2.8 | 2.8 | 2.8 | 1.3 | contact |

What hits: at +lateral, the side of the gripper body passes the spine's head-side front edge (x -335, y 48);
at +-12 mm in z the body's top/bottom face comes within 2.8 mm of the arms (z_c +-55.5).

**Grasp tolerances [CAD, sim gripper; the real gripper body is not measured]:**
* Approach depth: -5 .. +15 mm about the nominal 15 mm past the bar centre (the wedge still covers >= 25 mm of
  the 32 mm flat; the palm stays >= 15 mm behind the bar).
* Lateral (closing axis): -10 .. +5 mm. **Aim the grasp 4 mm to the -lateral side** (away from the spine): the
  tolerance becomes about +-7 mm, and the flexure lets the bar follow the fingers by up to 10.5 mm in x
  (about 1.4 N/mm), so the closing fingers do not load the door or the arm.
* Vertical: +-10 mm (2.8 mm left at +-12; the fingers themselves have +-30 mm on the 100 mm bar).
* Bar yaw: any. The closing fingers turn the bar flat (R4 edges); within about +-40 deg of the rest yaw it ends
  16 mm across (nominal); beyond that it may end 40 mm across, which still holds (the fingers' gap is 91..100)
  but with a 16 mm deep contact. Gripper yaw about z: not checked numerically [UNVERIFIED].
* Lead-ins: R4 on the four vertical edges, 1.5 x 45 deg on the end edges; the open fingers clear the bar's
  diagonal (43.1 mm) at any yaw with >= 24 mm per side.

### 9.4 y_c: why 28 and not 31..34

At 135 deg the gripper body's near corner lies behind the door's free edge (at y about 0 in the door frame).
Its distance to the strip's inner leg falls about 1:1 as y_c rises: **3.6 mm at y_c 28, 0.8 mm at y_c 31**
[CAD, two runs]; **contact (0.0 mm) at y_c 34** (4.7 mm at 130 deg) [CAD, `out_yc34/`].
At the low end, y_c is bounded by the flange tip: the arms' back face is at y_c, the flange tip at 23.45, so
y_c >= 27 for 3.5 mm. **Use y_c 28..29** (or stop the swing at 130 deg, where the door clearance is 10.5 mm at
y_c 28). This also concerns the mount designers (their brief says 28..34).


## 10. Assembly and fit-test procedure

Fit coupons first (30 min of printing): print the frame cut to one stage + 20 mm of arm and one bar end (25 mm),
same orientation and settings.
1. Pin-gauge the lip hole (>= 6.45), counterbore (>= 11.4), bar hole (6.10..6.25); a bearing must not drop
   into the pocket, and must press in with a vise. Adjust `SHRINK` or the rib crest in `build_C.py` and re-export.
2. Press each MR126ZZ into its stage from the bar side with a vise, pushing only on the outer ring (a 10 mm
   socket or a printed ring of OD 12 / ID 10). It seats 0.3 below the stage's inner face. If it is loose: a drop
   of Loctite 641 or medium CA on the outer ring, 24 h.
3. Slide an M5 nut into each bar-end slot (flats along the slot) and line it up with an M5 screw or a 4 mm rod.
4. Hold the bar between the stages (16 mm faces towards x), holes aligned.
5. From above, drop the top shoulder screw with its greased washer through the bridge hole, the counterbore,
   lip and bearing into the bar and thread it into the nut. Tighten to **1.2 N m** (3 mm key, hand-tight plus
   1/8 turn) with a drop of Loctite 243. Same from below.
6. Checks: the bar turns 360 deg by a flick and keeps turning; axial play 0.2..0.8 mm; friction torque by a
   thread wound round the bar (r 8..20 mm) and small weights: torque = m g r, target < 3 mN m (a 15 g
   weight on a thread at r 20 mm gives 2.9 mN m and must turn it steadily); radial: pull the bar by +-10 mm with a luggage scale:
   14 +-4 N at the stop, back to centre within 0.5 mm.
7. Mount: 4 x M4 ISO 4762 + ISO 7089 washers from the head side, 0.3..0.4 N m, Loctite 243; re-torque after
   a week.
Re-assembly: reverse; the bar comes out sideways after both screws are out.

## 11. BOM

| Qty | Part | Spec | Source (examples) | Note |
|---|---|---|---|---|
| 1 | Frame | printed PETG, about 130..140 g incl. waste | Prusament PETG (purple to match the sim, any brand) | colour availability not checked |
| 1 | Bar | printed PETG or PLA, 30 g | light blue (sim colour) | contrast against the black/orange printer |
| 2 | Ball bearing | MR126ZZ 6 x 12 x 4 | Misumi, NSK, SKF, EZO, any ABEC-1 | Cr 715 / C0r 292 N [DS] |
| 2 | Shoulder screw | d6 f9 x 16 shoulder, M5 x 9.5, head 10 | Elesa ISO 7379-6-M5-16, McMaster 6 mm M5 16 mm, Misumi MSB6-16 | non-ISO size; check the head height (4.5..5) |
| 2 | Hex nut | M5 ISO 4032 class 8, 8 AF x 4.0 | any | not nyloc (too tall) |
| 2 | Washer | 6.4 x 11 x 1.6 (DIN 433) steel | any | greased |
| 4 | Screw + washer (interface) | M4 ISO 4762 + ISO 7089 4.3 x 9 | any | length = 8 + mount engagement; or M3 PA66 as fuse (6.6) |
| 2 | Grip skin (optional) | TPU 95A 30 x 50 x 1.0 | printed | glued with CA |
| - | Loctite 243, PTFE grease, white paint pen | | | |

## 12. Failure modes, what to measure, kill criteria

| Failure mode | Effect | Guard / check |
|---|---|---|
| Grip slips along the approach (0..45 deg pulls the bar out of the fingers; friction only, 37..62 N) | door not opened, bar released | pull-test with the real gripper; TPU skins if < 25 N |
| Bearing pocket loose or cracked | bar wobbles | ribs + Loctite 641; measure on the coupon |
| Flexure blade fatigue | crack at the blade root, bar drops onto the stop tab | inspect blade roots; bench 1000 cycles at +-10 mm before use |
| Gripper body hits the spine front edge (closed door, lateral error towards the spine) | collision | aim the grasp 4 mm to the -lateral side (9.3); the flexure takes it |
| Gripper body passes behind the door edge at 135 deg (y_c >= 31) | collision with the strip/pane | keep y_c <= 29 or stop at 130 deg (9.4) |
| M4 preload creep at the interface | head works loose | re-torque after 1 week, then monthly |
| Nut/screw loosens | bar drops | Loctite 243; the nut pocket stops rotation |
| Mis-assembly with the bar upside down | none (symmetric) | |

Measure on the real parts: printed hole sizes (pin gauges), blade thickness (micrometer, k ~ t^3), radial
stiffness and centring repeatability, friction torque, axial play, mass of each part, grip pull-out force
with the real fingers (with and without TPU), the pane edge temperature during a long PETG/ASA print, and the
real gripper body's clearance to the spine at the closed door.

**Kill criteria** (each sends the concept back):
* Friction torque > 5 mN m after run-in, or stick-slip.
* Grip pull-out along the approach < 25 N with TPU skins (2x the 12 N worst breakaway).
* Any blade cracks or whitens in 1000 cycles at +-10 mm, or the centre drifts > 1 mm: use the rigid head
  (and fix the sim hinge + detection instead).
* Total head mass > 170 g.
* The frame does not fit the bed or warps more than 0.3 mm over the spine.
* Gripper clearance to the head < 3 mm at the nominal grasp on the real cell.

## 13. Sim constants this changes (`src/core/door.py`, `models/printer/3d_printer.sdf`)

| Constant | Sim | Head C |
|---|---|---|
| `HANDLE_PLANE_Y` | 0.016 | **0.028** (y_c) |
| `HANDLE_ARM_DZ_M` (arm half spacing) | 0.060 | **0.062** |
| `HANDLE_GAP_M` | 0.002 | **0.0035** (rigid: 0.002) |
| `CORNER_RADIUS_M` / corner spheres R8 | 0.008 | corner stages 22 x 31 x 15 boxes; flexure bridges up to z_c +-120.5 |
| `HANDLE_BAR_YAW_RAD` | 1.095 | 1.101 (63.1 deg) at y_c 28 |
| arm cylinders D12 at y 16 | | boxes 20 (y) x 13 (z), y 28..48, z_c +-(55.5..68.5), x -426..-335 |
| mounts at x -350 | | spine plate x -335..-327, y 8..48, z_c +-70, plus the mount |
| `crank_handle` mass | 0.1 kg | **0.030 kg**; whole head about 0.15 kg at x about -420 |
| `crank_pivot` friction / damping | 0 / 0.002 | about 0.001..0.003 N m friction |
| `bar_c` friction mu | 3.0 | 0.3..0.5 bare PETG on ABS, about 0.8 with TPU [E] |
| new joint | none | prismatic x between door_link and the bar's pivot, +-0.0105 m, stiffness 1360 N/m |
| `HANDLE_STANDOFF_M`, `HANDLE_GRIP_Z`, bar 0.040 x 0.016 x 0.100 | | unchanged |
| hinge axis | door_link origin | real pin (4.446, 3.276) mm: do this first (`loads_and_physics.md` 4f) |
