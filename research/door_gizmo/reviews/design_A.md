# Design A: "wedge-foot gooseneck" door mount (dossier)

> **Note (2026-12-09):** the geometry generator scripts this document names (`build_A/B/C/D/E.py`, `build_D_rev0.py`, the FEM geometry builders `fem_geom.py` / `blade_geom.py`, `cad/scripts/01_import_step.py`, `02_export_parts.py`, `05_export_region.py`, `export_sim_meshes.py`, `make_tests_E.py`) and the `cad/work/` cache were removed from the repo at the user's request. Their outputs (STEP/STL/3MF, JSON, renders) are kept. Backup of every script and of `cad/work/`: `/home/berti/door_gizmo_generators_backup.tar.gz` (outside the repo). Scripts that still read `cad/work/` (the `check_*`, `render_*` and `cad/scripts/03..09` analysis scripts) need it restored from that backup before they can run again.

Written 2026-12-04. Simulation and CAD only: nothing here was built, printed,
or tried on a printer. Every door dimension comes from the original Core One
STEP (`facts/door_cad_forensics.md`), so all of it is **unverified on the
Core One+ (Gen 2)**.

Files (all under `research/door_gizmo/cad/A_wedge/`):

* `build_A.py`: parametric FreeCAD build. It writes `out/*.step`, `out/*.stl`
  (door_link frame and print orientation) and `out/build_A.json`.
* `check_A.py`: an independent clash and clearance check. It reads only the
  reference STEP, `../work/parts/*.brep` and build_A's STEP output. It writes
  `out/check_A.txt`, `out/check_A.json` and `out/section_z*.png`.
* `calc_A.py`: the hand calculations (plain Python), printing every number
  used in section 5.
* `slice/`: PrusaSlicer 2.8.1 G-code. These are mass and time estimates with
  a generic profile, because the installed 2.8.1 has no Core One profile.

Tags: **[S]** measured from the STEP or the CAD built here; **[C]** computed
by `calc_A.py` or `check_A.py`; **[D]** from a datasheet; **[F]** from a fact
sheet (`facts/*.md`); **[E]** estimate. Everything that touches the real door
is **unverified**.

## 0. Verdict in brief

1. **The seed works for pull, sideways and vertical loads, but not for push
   (-y) as seeded.** The only no-drill tension anchor is the existing M3 hole
   at x -344.9, 8.7 mm from the pane edge. A push on a bar 109 mm beyond that
   hole has to be reacted inside the handle's 13 mm-wide leg, with about a
   7 mm couple arm. At the 45 N design push the screw would see about
   **650 N** [C], which locally yields the 1 mm leg and cracks or crazes the
   pane [E]. The new loads (`facts/loads_and_physics.md` section 5) say the
   inboard foot must also hold **tension**.
2. **Nearest workable variant (designed here, "A-S")**: the same mount plus an
   **inboard tension anchor without drilling**: a lever or pump suction cup
   (dia 75 mm, M6 stud, generic part, **unverified**) under an arm at
   x -250, 104 mm inboard of the outboard pivot. The cup is preloaded so the
   sole's inboard edge stays in contact. Then the push is carried by contact
   alone up to **54 N** (cup preload 50 N) or **87 N** (preload 80 N) [C].
   That covers the 45 N design push and the 70 N proof push. If the vacuum is
   lost, push capacity falls to about 7 N. The cup is therefore a
   safety-relevant part, and it needs a vacuum indicator and a daily check.
3. **Pull (+y) is limited by the pane, not by the printed part.** At the 45 N
   design pull, the M3 screw carries 134 to 212 N [C]. The pane sees
   10 to 15 MPa at the hole (Roark) and 11 to 22 MPa in bending at the
   sole's inboard edge [C]. **With a PC pane** the door survives up to about
   **120 to 140 N** at the bar. **With a PMMA pane**, crazing could start at
   **40 to 70 N** at the bar, which is below the 70 N proof load. **The pane
   material is therefore a go / no-go measurement.**
4. **The mount is much stronger than the door.** The first printed failure
   (punching of the nut floor) needs about 320 N at the bar [C]. So **A
   cannot be the fuse.** The fuse has to be in the head (concept C):
   **<= 100 N in +y and <= 75 N in -y** for a PC pane, which is below the
   120 to 150 N the loads sheet suggests. For a PMMA pane no fuse level works
   together with the 45 N design load.
5. **Geometry**:
   * Interface plane x_I = **-360**, y_c = **32**, z_c = **175**, so
     **HANDLE_GRIP_Z stays 0.175** and **HANDLE_PLANE_Y goes from 0.016 to
     0.032**.
   * The bar centre is at (-454, 32, 175).
   * The door closes with zero interference, and the swing 0..135 deg about
     the real pin clears the frame (section 8, [C]).
6. **Mass is the weak point of A.**
   * A1 is about **194 g** in PETG (5 perimeters, 30 % gyroid, sliced) [C].
   * Add A2 (7.5 g), the hardware (about 6 g) and the cup (40 to 60 g, [E]),
     and about 250 g sits on the free edge. That is more than the loads
     sheet's 150 g.
   * The centre of mass is near the edge, x about -324 (section 8), so the
     slam loads on the bar grow less than the mass alone suggests.
   * The pane bottom has only 0.25 mm clearance to the display bar in the CAD
     [S], so door droop has to be measured (kill criterion K7).

## 1. What was decided, and why

| Decision | Value | Reason |
|---|---|---|
| Interface plane | x_I = -360.0 (mount face looks to -x) | Outboard of the strip's outermost x -356.6, with 3.4 mm to spare. The insert bosses (8 deep, to x -352) stay at least 5 mm from the flange keep-out |
| y_c | 32.0 | The interface face spans y 12..52. Its lower edge at y 12 is 2.2 mm outboard of the flange's outer face at that height (with the 1.5 mm gap). A lower y_c pushes the inserts into the flange; y_c >= 45 would avoid the slot entirely (drop-in from the front), but it lengthens every lever |
| z_c | 175.0 | Equal to the sim's HANDLE_GRIP_Z. The spine z 105..245 contains the anchor hole (z 131.5) and stays below the pane top (248.14) |
| Anchor | the existing dia 3.2 hole at (x -344.90, z 131.50). M3x12 ISO 7380 button head and DIN 6796 spring washer from the inside, into a **DIN 562 square nut** captive in the wedge | Prusa uses the same square nut in the magnet holders. A steel thread does not creep. A heat-set insert does not fit: a 5.7 mm-long insert would break out through the slanted wedge face |
| Head in the frame | the front-right profile has a **dia 8.0 through-hole recess** in its 1 mm front sheet at (x -345.0, z 131.5) and (x -345.0, z -106.93), with nothing behind it on the axis to y -39 [S, `work/probe2.txt`] | The button head (k 1.65) is taller than the 1.30 mm leg-to-frame gap, so it relies on this recess (head dia 5.7 in a dia 8.0 hole, 1.05 radial clearance including the 0.1 offset between the pane hole and the recess). Countersunk screws are not possible: the leg would need a countersink, i.e. cutting |
| Lower hole (slot z -106.93) | separate part **A2** (a 40 mm wedge with its own square nut) | After Prusa's plate is removed, the handle must still be held by two screws. A2 drops into the V from the hinge side |
| Gaps to the strip | wedge to flange inner face **1.9** (perpendicular; 1.6 touched in 3 of 54 tolerance stacks); outer block to flange outer face **1.5**; past the tip **1.5** | They cover 43..47 deg, sheet 0.9..1.1 mm, the glued stack (strip 1 mm further in) and a hole 0.3 mm off, all without contact (section 7). **The flange and the tape carry nothing in normal service** |
| Inboard tension | suction cup at x -250, z 121 (variant A-S) | This is the only no-drill, no-glue inboard anchor found. Two alternatives were rejected: a hook over the pane's top edge (only 1.46 mm between the pane top and the frame ridge, z 248.14 vs 249.6; a 0.8 mm steel clip would leave 0.66 mm, and the wrap bends at 270 MPa) and drilling |
| Pull pivot | sole to x -290 (anchor span 62 mm from the outboard pivot, 55 mm from the screw) | Matches the 66 mm span assumed in the loads sheet. A shorter sole (x -305) gave 230 N in the screw instead of 179 N |

## 2. Geometry (door_link, mm, door closed; all values [S] from `build_A.py` / `out/build_A.json`)

### 2.1 A1 mount: one piece, z 25..245, prismatic along z with local features

Cross-section (plan) of the full section, z 105..245. The orange outline in
`out/section_z225.png` and `out/section_z131.5_zoom.png`:

| Feature | Dimension (nominal CAD) | Tolerance / note |
|---|---|---|
| Sole (contact face on the pane) | plane y = 5.000, x -352.0 .. -291.0, then a 1 x 45 deg relief to (-290, 6) | flatness 0.2 over 220 mm, checked with a straightedge [E] |
| Wedge face (under the flange) | line y = x + 357.745, i.e. parallel to the flange's inner face y = x + 360.432 at 1.90 perpendicular | +-0.2 as printed. The real angle is unmeasured (section 7) |
| Wedge outboard end | x -352.0 (1.60 inboard of the pane edge -353.6); height there 0.75 | thin sliver; it is not load-bearing; the push pivot is taken at x -352 |
| Outer block face (over the flange) | line y = x + 363.967 (1.50 perpendicular to the flange's outer face y = x + 361.846) | +-0.2 |
| Slot end (past the flange tip) | the band ends 1.50 past the tip along the flange: inner corner (-335.50, 22.67), outer corner (-338.40, 25.57) | slot width 4.40 for a 1.0 sheet |
| Outer block underside | y = 12.0 from x -360.0 to -351.97 | 9.8 above the frame ridge (y 2.18) when closed |
| Interface face | plane x = -360.0, y 12.0 .. 52.0, in two ears z 105..145 and 205..245 | flat to 0.1 (a vertical wall in print) [E] |
| Window between the ears | outer block and bridge removed (x < -334, above the band) for z 145..205; the lower ear's upper face rises at 45 deg from (x -360, z 145) to (x -334, z 171) | so it prints without support |
| Top face | y = 52.0, x -360 .. -334; gusset line from (-290, 8) to (-334, 52) | |
| Sole end face | x -290, y 6..8; alignment V-notch 1 deep, +-0.8, at z 131.5 | |
| Core (lightening) | polygon (-349, 19.21), (-338.40, 29.81), (-318.09, 9.5), (-295.74, 9.5), (-335.24, 49.0), (-349, 49.0); walls 3.0; from z 112 up, open at the top face, with a 45 deg roof (z >= 112 + (49 - y)) | |
| M4 heat-set holes (interface) | 4 x dia **5.6**, depth **8** (x -360 .. -352), at (y 20 / 44, z 125 / 225) = (y_c +-12, z_c +-50) | fixed by the interface. Horizontal in print (+0 / -0.15) |
| M3 anchor clearance hole | dia **3.6**, axis y, through the floor y 5..8 at (x -344.90, z 131.50) | horizontal in print |
| Square-nut pocket | **5.75 x 5.75** (x -347.775 .. -342.025, z 128.625 .. 134.375), floor at y 8.0, open upwards through the wedge face | nut 5.5 x 1.8. The nut sits 0.29 below the wedge face at its outboard corner. The 1.9 gap to the flange is not below the nut's 1.8 thickness, so **tape the nut in (Kapton strip over the pocket) before sliding A1 on**. Once the screw is in, it is captive |
| Floor under the nut | **3.0** (y 5..8) | |
| Reduced section, z 25..105 | wedge plus a short sole: (-352, 5), (-326, 5), (-325, 6), (-325, 8), (-343.75, 14), (-352, 5.75) | lengthens the wedge for anti-rotation and the pane contact |
| Cup arm (variant A-S) | plate y 19..27, x -322 .. -240. Root z 110..215; the +z face slopes 45 deg to z 133 at the tip. M6 clearance hole dia **6.6** (axis y) at (x -250, z 121) | |
| Bounding box | x -360 .. -240, y 5 .. 52, z 25 .. 245 (120 x 47 x 220); centre of volume (-324.2, 21.2, 157.3) | |
| Volume / mass | 215.3 cm3 solid. **Sliced: 194.8 g** (sliced at the 1.6 gap, 216.4 cm3; the 1.9 gap removes 1.2 cm3) (PETG density, 5 perimeters, 30 % gyroid, 6/5 solid layers, 0.2 mm) [C]; PC Blend about 187 g; about 15 h (generic profile, not the Core One's; unverified) | |

### 2.2 A2 retainer (lower slot)

| Feature | Dimension | Note |
|---|---|---|
| Profile | (-352, 5), (-327, 5), (-326, 6), (-326, 8.5), (-338.75, 19.0), (-352, 5.75); the wedge face is the same line as A1's | drops into the V from the hinge side; no slot |
| Length | z -126.93 .. -86.93 (40) | the 5.7 pane slot gives +-1.25 in z |
| Nut pocket / hole | as A1, centred z -106.93 | |
| Volume / mass | 8.16 cm3; sliced **7.5 g** (PETG, printed lying on its sole) | |

### 2.3 Hardware (bill of materials)

| Qty | Part | Note |
|---|---|---|
| 2 | Screw M3x12 ISO 7380-1 (button head, hex or Torx), 8.8 or A2-70 | head dia 5.7, k 1.65. The tip reaches y 12.15 (screw stack) or 11.15 (glued stack). It engages the nut (y 8.0..9.8) in both and stays 3.4 short of the flange |
| 2 | Conical spring washer DIN 6796 M3 (D 7.0, h about 0.85) | keeps the preload as the printed floor creeps. Concave side against the leg. It sits at y 0.15..1.0, in front of the frame face (y -0.3) |
| 2 | Square nut DIN 562 M3 (5.5 x 1.8) | the same part Prusa uses in its magnet holders |
| 4 | M4 heat-set insert for a 5.6 mm hole, length <= 8 | the OD and length of the chosen insert are unverified against the 5.6 hole |
| 1 | Suction cup dia 75 mm with an M6 stud, lever- or pump-type **with a vacuum indicator**; M6 nut + washer | generic, **unverified**. It needs >= 160 N rated hold on smooth polymer (section 5.4) |
| (head) | 4 x M4 screws, spine 8 thick | part of concept C |

### 2.4 Fits after the print rules (holes come out about 0.25 mm small; 0.3 mm clearance for moving parts) [F]

| Feature | Mating part | CAD | Expected printed | Resulting fit |
|---|---|---|---|---|
| M3 floor hole | screw 3.0 | 3.60 | about 3.35 (horizontal hole, top sags 0.1) | 0.35 diametral clearance. Locates nothing; the pane and leg holes locate |
| Nut pocket | nut s 5.32..5.50 (DIN 562) | 5.75 | about 5.50 | 0 .. 0.18: snug, holds the nut by friction. Add a strip of tape if loose |
| M4 insert holes | heat-set insert | 5.60 (fixed by the interface) | about 5.35..5.45 | melt-in interference, as intended |
| M6 stud hole | stud 6.0 | 6.60 | about 6.35 | 0.35 clearance |
| Slot over the flange (sliding) | sheet 1.0 | slot 4.40 wide | 4.0..4.8 | >= 1.3 per side. A sliding fit, well above the 0.3 moving rule, so a bowed flange still slides |
| Wedge face to flange | | 1.90 | 1.7..2.1 | no contact in any tolerance variant (section 7) |
| Interface face to head spine | flat to flat | | flatness <= 0.1 | the spine's dia 4.5 holes for M4 print about 4.25: 0.25 clearance (head's design) |

## 3. Installation

**Before you start: measure** (section 10). Remove nothing until M1..M5 pass.

### 3a. Printer with Prusa's screw-mounted handle plate (from May 2026)

1. Open the door to 90 deg. From the inside (the frame side), remove the two
   M3x8rT screws (T10 Torx). Slide Prusa's metal plate out of the V and keep it.
   The handle now hangs loose on the pane edge. Do not let it slide off.
2. **A2**: put a DIN 562 nut into its pocket (push it flush; tape over it if
   loose). Push A2 into the V from the hinge side at the lower slot
   (z about -107, about 105 mm below the door's mid-height).
3. **A1 must slide onto the flange from the top end of the handle** (its slot
   hooks around the flange tip). Do one of the following:
   * with the door open at >= 90 deg, have about 230 mm of free space above
     the door's top edge, about 760 mm above the table [E];
   * or lift the door off (two M3x5rT per hinge [F]) and lay it flat.

   Then put the nut in A1's pocket. Start the slot onto the flange at the top
   (the flange corners are cut at 35 deg, which gives a lead-in). Slide A1
   down until the V-notch on the sole's end face lines up with the hole. You
   can see the hole through the pane.
4. From the inside, fit an M3x12 with a DIN 6796 washer (concave side to the
   leg) through the leg and the pane into the nut. Do the same for A2.
   Tighten until the washer is just flat, then stop: about 0.3 N m [E]
   (Prusa says "firmly, but gently").
5. Close the door slowly by hand. It must close fully and latch on the
   magnets with no new contact. The screw heads go into the dia 8 recesses of
   the frame profile. If anything scrapes, stop (K3).
6. **Suction cup**: clean the pane under the arm with water and a little
   soap. Do not use IPA or solvents on PC: they cause stress cracking [F].
   Seat the cup at x about -250 (centre 104 mm inboard of the handle's bend),
   z 121, and engage the lever or pump. Pass the stud through the arm's dia
   6.6 hole and run the M6 nut down until the arm just bears. Then set the
   preload of **50 to 80 N** [C]. How many turns that takes depends on the cup
   and is unverified: calibrate it once with the luggage scale on the arm.
7. Mount the head (concept C) with 4 x M4 into the inserts.
8. **Proof test** (`loads_and_physics.md` section 8): +70 / -70 N in y, -70 N
   in x, -45 N in z at the bar centre, 30 s each, with the luggage scale.
   Pass means no slip, no set over 0.5 mm, no whitening of the pane around
   the hole or the sole edge, and the door still closes and latches. **Do the
   PMMA/PC check (M1) first.** On a PMMA pane, do not run the 70 N pull
   proof (section 5).

### 3b. Printer with the glued handle (foam tape)

* Leave the handle glued. Pierce the tape through both holes from the
  inside with a T6 Torx key or an awl (Prusa's own step [F]).
* Then do steps 2 to 8. M3x12 still reaches: the stack is 1 mm thicker, the
  tip is at y 11.15 and engages the nut fully.
* The screw clamps the tape in compression only. A pull on the bar goes
  screw → head → leg → tape (compression) → pane, so it never peels the tape.
* The check (section 8) moves the strip 1 mm in -y for this variant.

### 3c. Removal

Do the steps in reverse. Nothing is left on the door except the two empty
holes. Re-fit Prusa's plate if you had it.

## 4. Printing

| Item | A1 | A2 |
|---|---|---|
| Material | **Prusament PC Blend** (recommended); PETG accepted if the conditions below are met; **not PLA** | PETG or PC Blend |
| Orientation | **standing on its top face (door z 245 on the bed)**, extrusion axis vertical, 220 mm tall (the Core One allows 270) | lying on its sole (pane face on the bed) |
| Why | Every slanted face is a vertical wall, so no supports. The layer planes are planes of constant door-z, so the main loads act along the strands: the lever moment M_z (plan plane), the screw tension (y) and the insert pull-out (x). Only M_x and the nut-floor punching shear on two faces cross layers. Printed upside down, the reduced section and the arm sit on top of the full section, and every overhang (window ear, core roof, arm underside) is 45 deg | round vertical M3 hole; the loads are small |
| Supports | none. Bridges only: the nut-pocket ceiling 5.75 mm and the horizontal holes (dia <= 6.6) | none |
| Profile base | `0.20mm STRUCTURAL @COREONE 0.4` [F], 0.2 mm layers | same |
| Perimeters / solid layers | **5 perimeters (2.25 mm)**, 6 top / 5 bottom | 5 / 100 % infill |
| Infill | 30 % gyroid. **100 % modifier** (cylinder r 8) round the nut pocket and each insert boss | |
| Temperatures | PC Blend 275 C / bed 110-115 C, chamber 55 C (minimum 40), fan at the profile minimum. PETG 250 C (245-255 for Z strength [F]) | |
| Adhesion | 5 mm brim (tall part; PC warps); elephant-foot compensation 0.2 | |
| Seam | painted on the gusset face (no bending stress there) | |
| Slice (generic profile, PETG density) | 194.8 g, about 15 h | 7.5 g, 40 min |

**Material allowables used** (`robot_and_materials.md` B) [D]:

| Material | XY yield | Z (interlayer) | HDT 1.8 MPa |
|---|---|---|---|
| PETG | 47 MPa | 18 MPa | 68 C |
| PC Blend | 63 MPa | 21 MPa | 93 C |

The knock-downs are applied on top:
* a factor of **0.5** for 40-45 C, scatter and creep [E];
* a factor of **2** on printed strength (loads sheet section 8).

That gives design allowables of:
* PETG: 11.8 MPa XY, 4.5 MPa Z;
* PC Blend: 15.8 MPa XY, 5.3 MPa Z.

**PETG** is accepted (the user's choice) because:
* nothing in A's primary load path relies on clamp friction. Under the
  design loads the slot gaps never close, so F_x and F_z go into the screw
  shank and the nut works in compression. Creep of the floor only loosens
  the screw, and the DIN 6796 washer takes that up;
* the PETG margin to the HDT at a 45 C pane is 23 K, below the 30 to 40 K
  rule [F]. So re-check the screw torque after 1 week and after the first
  ABS/ASA print, and print the creep coupon of `robot_and_materials.md` B5 if
  the door runs warm.

**PLA: no.** Its HDT is about 55 C, the pane runs at an estimated 35 to 45 C
(unmeasured), the chamber reaches 55 C for ABS/ASA prints, and the nut floor
is under sustained compression of about 10 MPa at design T. The creep case
does not close [E].

## 5. Load path, stresses and safety factors (`calc_A.py`) [C, all estimate-grade]

### 5.1 Loads

* Design loads (loads sheet section 8): F_y +-45, F_x +-45, F_z +-20 N at
  the bar centre (-454, 32, 175), plus the gizmo weight (1.47 N, -z).
* Proof loads: +-70 y, -70 x, -45 z.
* Service peak: 12.5 N in y.

### 5.2 Model

* The mount is rigid. It sits on two compression lines on the pane: the
  outboard end of the wedge at x -352 and the sole's inboard edge at x -290.
  Each runs along z over 220 mm.
* There is one stiff tension anchor (the M3 at x -344.9, z 131.5) and one
  soft, preloaded tension anchor (the cup at x -250, z 121).
* In-plane forces go into the screw shank and friction. The slot gaps stay
  open.

Moments about the anchor (r = bar - anchor = (-109.1, 27, 43.5)):
M_x = 27 F_z - 43.5 F_y, M_y = 43.5 F_x + 109.1 F_z, M_z = -109.1 F_y - 27 F_x.

### 5.3 Pull (+y): screw plus sole (the arm rotates the outboard end away from the pane)

T = F_y + R and R = (109.1 F_y + 27 F_x) / lever. The lever is 54.9 mm for
a rigid sole, or 36.6 mm for an elastic bound with the resultant at 2/3.

| Case | T screw (rigid / elastic), N | R sole, N | Pane at the hole (Roark, r0 4.5, a 12) | Inserts (per M4) |
|---|---|---|---|---|
| Service 12.5 N | 37 / 50 | 25 | 3.5 MPa | 19 N |
| Design 45 N | 134 / 179 | 89 | 12.8 MPa | 75 N |
| Design 45 N + F_x +45 | 157 / **212** | 112 | **15.1 MPa** | 75 N |
| Proof 70 N | 209 / **279** | 139 | **19.9 MPa** | 103 N |

The sole's inboard edge (x -290) is also checked for pane bending with the
door blocked. M = F_y (454 - 290). The effective width b is between the
mount's 220 mm length (upper bound of stress) and the full door height of
461 mm:

| F_y | M | sigma, b 220 | sigma, b 461 |
|---|---|---|---|
| 12.5 N | 2.05 N m | 6.2 MPa | 3.0 MPa |
| 45 N | 7.38 N m | **22.4 MPa** | 10.7 MPa |
| 70 N | 11.5 N m | **34.8 MPa** | 16.6 MPa |

The 220 mm case is conservative: it ignores plate spreading. A CalculiX
plate model is a recommended next step (not done).

Line contact at the sole edge (R 89 N over 220 mm = 0.4 N/mm; the edge has
a 1 x 45 deg relief, R about 1): Hertz p_max about 10 MPa on PC [E]. That
is far below compressive yield. **No local yielding of the pane at the
clamp edges** at design.

### 5.4 Push (-y): outboard pivot x -352, preloaded inboard contact, cup

* With no cup, the push moment would have to be reacted by the screw
  through a 7.1 mm arm: **646 N at 45 N push, 1006 N at 70 N**.
* That load is concentrated at the leg next to the washer. The leg acts as a
  cantilever 3.6 mm beyond the washer edge, carrying about 30 N/mm, so
  sigma is about 700 MPa: **the 1 mm leg yields** [E].
* That is why the seed fails in push.

With the cup preloaded (P0) and the screw preloaded (S0), the inboard contact
force at x -290 is C_i = (102 P0 + 7.1 S0) / 62. The push is carried by
contact alone (the anchors barely change) while the relief
F (454 - 352) / 62 stays below C_i:

| Preload | C_i | Push held without opening | Covers |
|---|---|---|---|
| P0 50 N, S0 60 N | 89 N | 54 N | the design push |
| P0 80 N, S0 100 N | 143 N | **87 N** | the 70 N proof push |
| P0 0 (vacuum lost) | 11.5 N | **7 N** | |

* The cup then sees P0 plus a small increment (it is soft). If the contact
  opens, the cup alone needs F (102 / 102) = 45 / 70 N more.
* **Cup rating needed: >= 160 N** (2 x the 80 N preload) [E]. A dia 75 cup
  has 446 N theoretical (atmospheric pressure x area); 50-70 % of that is
  usable [E]. Its long-term hold on a 35-45 C pane is unverified.
* Arm root bending: 3.1 MPa at 53 N, 4.9 MPa at 83 N and 9.4 MPa at 160 N,
  all in-plane (XY). PETG SF 2.5 at 160 N; PC Blend 6.7 at 83 N.

### 5.5 In-plane loads, torsion about the anchors

| Load | M_y | Path | Check |
|---|---|---|---|
| F_x +45 (inward) with F_z -21.5 | -0.39 N m | screw shank bearing in the pane hole: 45 / (3 x 3) = **5.5 MPa** (capacity 250-690 N, i.e. SF 5.5-15 [F]); friction from S0 | |
| F_x -70 (proof, outward) | -3.2 N m | **7.8 MPa** at the hole | |
| F_z -46.5 (proof down) | -5.1 N m | 23 N end couple, after the 1.9 mm wedge gap closes: about 1 deg rotation, i.e. 2 mm at the bar | flange: 20 N over 30 mm at 10 mm from the root = **40 MPa** vs a 180-300 MPa yield, SF >= 4.5. The load is spread along the V near the root, **never at the tip** |
| M_x (F_y at z 175 vs anchor at z 131.5) | -2.5 .. -3.1 N m | compression along the 220 mm sole; the resultant stays inside the sole length | |

### 5.6 Printed part

| Element | Demand (design / proof) | Capacity | SF |
|---|---|---|---|
| Nut floor punching (4 x (5.5 + 3) x 3 = 102 mm2, interlayer shear 0.6 x Z) | 212 / 279 N | PETG 1102 N, PC 1285 N | PETG **5.2 / 4.0**; PC 6.1 / 4.6 (vs 2 required) |
| Nut bearing on the floor (in-plane) | 10.1 MPa | PETG design allowable 11.8 MPa | 1.2 sustained, about 4.6 short-term (yield 47) |
| M3 screw (A_s 5.03) | 42 / 55 MPa | 580 MPa (8.8 proof) | > 10 |
| Riser / gooseneck (closed box, 3 mm walls, 140 long) | 0.6 MPa | 11.8 MPa | > 15 |
| M4 inserts (pivot on the spine edge) | 75-86 / 103 N per insert | about 1-1.5 kN pull-out [F/E], in-plane | > 10 |

### 5.7 Stability margins

| Margin | Value |
|---|---|
| Separation in pull | the nut floor fails at about 320 N at the bar: 7x the design load. **The door limits first**: PC 121 N (bending at the sole edge, b 220) / 141 N (at the hole); PMMA 40 / 70 N |
| Tipping in pull | the resultant must lie 36.6-54.9 mm inboard of the screw, inside the 54.9 mm sole: 1.0 (rigid) to 1.5 (elastic) of the needed lever |
| Push | contact-only up to 54 / 87 N (P0 50 / 80): SF 1.2 on the design push and on the proof push |
| Sliding along z | friction mu 0.3 x S0 (60-100 N) gives 18-30 N, below the design 20 N + weight. **The screw shank bearing (5 MPa) is the real path**; friction is a bonus [E] |

## 6. Failure modes, and which part breaks first

| Mode | Load at the bar (PC pane) | Effect on the door | Mitigation |
|---|---|---|---|
| Pane crazing or cracking at the sole edge or the hole, pull | about 120-140 N (PMMA 40-70 N) | **door damage** | a fuse in the head at <= 100 N in +y; the arm's 45 N stall limit; check the pane material (M1, K1) |
| Vacuum loss, then a push | about 7 N, then the leg yields at about 20-30 N | **door damage** (bent leg) | cup with an indicator, daily check, K5. A push fuse in the head at <= 75 N **with the cup** |
| Cup pops off at its rating (>= 160 N) during a push | 150+ N | the push goes to the screw: leg damage | the head fuse (<= 75 N) must go first |
| Nut-floor punching | about 320 N | mount loose; door unharmed | never reached if the fuse works |
| Screw loosening (creep) | | rattle; the shank still bears | DIN 6796 washer; re-torque at 1 week |
| Insert pull-out | > 1 kN | head off; door unharmed | |
| Slam (edge 2 m/s) | 330-500 N of inertia on a 150 g gizmo [F] | above every limit | the head fuse; keep the head light; label "do not slam" |

**Fail-safe statement.** A alone is **not** fail-safe: it is about 2.5x
stronger than the door in pull. The breaking element must be the head's
(concept C) fuse, with these targets:
* **<= 100 N at the bar in +y, <= 75 N in -y, <= 100 N in +-x and in z**;
* above the 70 N proof in y;
* below the door's 120-140 N (PC).

The band between proof and door is narrow (70 to 120 N), so the fuse's
scatter must be within +-20 %. A coupon test of the fuse is needed.

With a **PMMA** pane there is no band at all (the door limit of 40-70 N is
at or below the design load). Then A is rejected (K1), unless the design
loads are capped. A head with about **+-10 mm radial compliance**
(loads sheet section 4f) caps the path-mismatch load F_x at k x e. With
k <= 2 N/mm and e 10 mm, F_x stays <= 20 N. That compliance belongs in the
head: the interface leaves room for it (the spine envelope stays
x -368..-360). **`reviews/design_C_head.md` did not exist when this was
written, so coordinate these numbers with it.**

## 7. Installation tolerances ([C] from `check_A.py` section 2)

The check uses a synthetic 1 mm flange (straight, 24.5 long, from the
bend's tangent point) in all 54 combinations of:
* angle 43 / 45 / 47 deg;
* sheet 0.9 / 1.0 / 1.1;
* strip shift 0 / -1 mm in y (screw stack / glued with 1 mm tape);
* hole offset -0.3 / 0 / +0.3 in x.

| Stack | A1 min gap | A2 min gap |
|---|---|---|
| Nominal (45 deg, t 1.0, screw stack) | 1.499 (outer block; wedge 1.90) | 1.900 |
| 45 deg, glued (strip -1 y) | 1.192 | 1.192 |
| 43 deg, screw stack | 1.043 | 1.163 |
| 43 deg, glued | 0.336 | 0.431 |
| **43 deg, glued, hole +0.3 (worst of 54)** | **0.123** | **0.227** |
| 47 deg, t 1.1, screw stack (outer block side) | 0.548 | 1.982 |
| 47 deg, glued | 1.255 .. 1.286 | 1.300 |

**Result: 0 of 54 stacks overlap; the worst gap is 0.12 mm** [C]. The first
run used a 1.6 mm wedge gap and touched in 3 stacks (43 deg + glued +
hole +0.3: 62.5 mm3; `work/check_A_gw1.6.txt`), so the gap was raised to 1.9.
Stacks not covered:
* a flange bowed by more than about 0.1 mm towards the wedge **combined with**
  the worst stack;
* any flange angle below 43 deg.

Measure M5.

How each tolerance acts:

* **V angle 43 deg.** The flange rotates towards the wedge by up to
  24.5 x 0.035 = 0.86 at the tip. The wedge gap of 1.9 absorbs it.
* **V angle 47 deg.** The flange rotates towards the outer block. The
  1.5 gap absorbs it.
* **Sheet 0.9 / 1.1 mm.** The outer face moves by +-0.1.
* **Glued stack.** The strip sits 1 mm further in (-y), which is 0.71
  perpendicular towards the wedge.
* **Hole 0.3 mm off.** The mount floats with the screw, so all gaps shift by
  0.3 and none closes.
* **Hole position in z.** The mount slides along z, and the bar's z moves
  with it.
* **Pane thickness other than 3.0.** This moves the screw stack:
  * the M3x12 still engages the nut for any pane up to 4.0;
  * the wedge-to-flange geometry depends on how the strip's bend fits a
    thicker pane, which is unknown: **measure M2.**

## 8. Verification evidence ([C] from `check_A.py`, door_link mm)

Reference: `cad/reference/door_handle_region.step` (53 solids) plus 40 bodies
from `cad/work/parts` for the swing. Full output: `out/check_A.txt`.

**Door closed, interference volume:**
* **0 mm3 between the gizmo and every frame, seal, magnet or other body.**
* The only volumes, 2 x 7.07 mm3, are the M3 shanks passing through the
  CAD's adhesive-pad solids. That is intended: the tape is pierced through
  the hole (Prusa's own step). The CAD's pads also overlap the pane
  (forensics section 5).

**Door closed, minimum clearances** (mm):

| Gizmo part | Pane | Strip | Frame (profiles) | Seals | Magnet holders | Tape pads |
|---|---|---|---|---|---|---|
| A1 mount | 0 (designed contact, sole) | **1.499** (outer block) / 1.90 (wedge) | 5.30 | 3.30 (top seal) | 4.50 | 2.00 |
| A2 retainer | 0 (designed contact) | 1.900 | 5.30 | 3.30 | 9.64 | 2.00 |
| Head stand-in spine | 9.48 | 7.18 | **9.82** | 24.5 | 12.2 | 10.2 |
| Head arms | 25.5 | 22.7 | 25.1 | | | |
| Screw head (in the dia 8 recess) | 0.10 (shank in the 3.2 hole) | 0.10 | **1.049** | 4.30 | 24.5 | through (intended) |
| Washer DIN 6796 | 1.00 | 0 (seated on the leg) | **0.602** | 3.65 | | 1.00 |
| Square nut | 3.00 | 2.11 | 8.30 | 7.68 | | |
| Suction cup envelope | 0 (designed contact) | | 11.3 (XY plate, behind the pane) | | | |

**Glued stack** (the strip and screw heads 1 mm further in):
* strip to A1: 1.192; strip to A2: 1.193;
* washer to frame: **0.399**; screw head to frame: 1.049, inside the recess.

The washer is the tightest item: if the real stack differs by more than
0.4 mm, leave the washer out on a glued door (K3).

`check_A.py`'s glued-hardware pass prints 0.000 for the lower screw against
the magnet `magnet-20x6x002`, which is 115 mm away. This is a FreeCAD
`distToShape` artefact: re-measured in `work/verify_bot.py`, the returned
point lies on the magnet itself, and the twin magnet next to it gives
112.7 mm. The true clearance is about 113 mm.

**Swing about the real pin (4.446, 3.276), 0..135 deg** (A1, A2, hardware,
cup envelope, head stand-in and the bar's swept cylinder r 21.5, against 83
fixed bodies):

| Angle (deg) | Min clearance (mm) | Nearest body |
|---|---|---|
| 0 | 0.602 | washer vs front-right profile, door closed |
| 0.5 | 2.12 | front-right profile |
| 1 | 4.97 | front-right profile |
| 2 | 9.86 | free-edge seal |
| 3 | 15.5 | free-edge seal |
| 5 .. 75 | 24 .. 214 | light holder |
| 80 .. 135 | >= 212 | hinge-side seal / front-left profile |

**The mount never touches the frame** [C]. Not modelled:
* anything outside the 83 bodies (the spool, cables, the robot);
* the door's own sag.

Sections: `out/section_z225.png` (upper ear), `section_z175.png` (window),
`section_z131.5.png` and `section_z131.5_zoom.png` (anchor), `section_z60.png`
(reduced section), `section_z-106.93.png` (A2).

## 9. Consistency with the simulation (requirement 6)

| Constant / model item | Now | With A | Note |
|---|---|---|---|
| `HANDLE_PLANE_Y` (`src/core/door.py`) | 0.016 | **0.032** | the bar, arms and corner spheres move 16 mm out |
| `HANDLE_GRIP_Z` | 0.175 | **0.175** (unchanged) | only if the real hole is at z 131.5 (+-); the mount follows the hole |
| `PANE_EDGE_X` + `HANDLE_STANDOFF_M` | -0.354 + 0.100 | bar x -0.454 unchanged | |
| SDF mounts (boxes 16 x 18.5 x 16 at x -350, y 12.75, z 115/235) | | replace by A collision boxes: wedge+sole x -352..-290, y 5..14, z 25..245; ears x -360..-334, y 12..52, z 105..145 and 205..245; riser/gusset x -340..-290, y 5..52, z 105..245; arm x -322..-240, y 19..27, z 110..215; cup cyl dia 75 at (x -250, z 121), y 5..19 | the sim also needs a strip-flange collision (forensics 13) |
| SDF arms y 16, from x -344 | | arms y 32, from x -368 (head spine at x -368..-360) | head design C |
| Door mass / inertia | 0.45 kg | add about 0.25 kg at CG x about -324 (A1 + A2 + cup + hardware) plus the head | `loads_and_physics.md` 1 |
| Gripper clearance check (door.py comment: 7.5 mm to col_left_wall, 8.1 mm to the pane at 135 deg) | | re-run: the bar is 16 mm further from the pane | |
| `facts/scripts/pull_force.py` | bar at y 16 | re-run with y 32 | |

## 10. Measure on the real door before printing

| # | What | How | Why / pass |
|---|---|---|---|
| M1 | **Pane material** (PC or PMMA) | Prusa support, or tap and flex test: PC flexes and rings dull; a hidden-corner scratch test. Unverified method | PMMA fails K1 |
| M2 | Pane thickness at the free edge | caliper | 3.0 +-0.2 assumed |
| M3 | **Holes**: present, dia, position from the pane edge (8.70) and from the top edge (z 131.5 is 116.6 below the top) | caliper | |
| M4 | **dia 8 recesses** in the right front profile behind both holes, and the depth behind them (>= 3 mm needed) | look with the door open; caliper | without them the button head (1.65) is taller than the 1.30 gap (K3) |
| M5 | Flange angle, flange height above the pane (18.45), V height at the hole axis (10.5) | protractor app or printed gauge; caliper | 45 +-2 deg (K4) |
| M6 | Handle variant (glued or plate) and the stack (leg-pane gap) | look from inside | |
| M7 | Free space above the door's top edge with the door open (>= 230 mm), or whether the door can come off | ruler | installation |
| M8 | Pane bottom to display bar gap, and the free-edge drop with a 250 g weight hung at the handle | feeler gauge | 0.25 in the CAD (K7) |
| M9 | Cup hold on this pane: pull-off force and 24 h hold at the preload | luggage scale | >= 160 N; < 20 % loss in 24 h (K5) |
| M10 | The field test of `loads_and_physics.md` section 7 | | breakaway <= 1.6 kg at the handle |

## 11. Kill criteria (stop and reconsider)

* **K1** The pane is PMMA. The door limit of 40-70 N at the bar is below or
  at the design load. Stop, or cap the loads at <= 25 N with a compliant head
  and run no 70 N pull proof.
* **K2** No holes, or holes more than 1 mm off nominal in x. The wedge/nut
  position or the gaps fail; rebuild with the measured x.
* **K3** No dia 8 recess, or less than 3 mm free behind it. The head
  (1.65, plus the 0.85 washer) blocks the door.
* **K4** Flange angle outside 43-47 deg, or V height at the hole axis below
  9.5 mm. Rebuild parametrically with the measured values. If the V is
  smaller than the nut stack (floor 3 + nut 1.8 + wall), A cannot be built.
* **K5** The cup cannot hold 160 N, or loses more than 20 % overnight. There
  is then no push capacity. Do not use A without another inboard anchor.
* **K6** The proof test fails: slip, set over 0.5 mm, pane whitening, or
  the door not latching.
* **K7** Free-edge drop above 0.2 mm or pane-display bar contact with the
  gizmo on.
* **K8** A1 cannot be slid on (no space above the door and the door cannot
  be removed).
* **K9** The head (C) cannot provide a fuse at <= 100 N (+y) and <= 75 N
  (-y) with +-20 % scatter.

## 12. Unverified (all of it)

* The Gen 2 door geometry (all from the original Core One STEP).
* The frame recesses.
* The pane material and thickness.
* The flange angle and steel yield.
* The tape stack.
* The suction cup's hold and creep.
* The PETG/PC creep at 45 C.
* Every friction coefficient.
* The insert's OD.
* The mass and print time (generic slicer profile).
* The pane plate-bending effective width.
* Every load in `loads_and_physics.md`.
