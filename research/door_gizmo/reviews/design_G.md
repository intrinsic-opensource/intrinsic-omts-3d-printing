# Design G (formerly E rev 5) + ArUco marker plate: the door handle gizmo, ONE print (build document)

> **2026-12-14:** the print files (3MF), the sim meshes and the marker tile now
> live in `models/printer/doorHandle/` (see its README). The CAD folders
> (`cad/`, `slicer/`), the other designs' documents (A to D) and the
> generators were removed; the paths to `cad/...` and `slicer/...` below are
> history and no longer exist in the tree (earlier commits, e.g. `a9527e7`,
> still have most of them).


Written 2026-12-08, rev 4 on 2026-12-09 (rev 1..3b text in
`cad/E_final/out/design_E_rev*.md.txt`; rev 1 and rev 2 the same day, their text is in
`cad/E_final/out/design_E_rev1.md.txt` and `design_E_rev2.md.txt`, rev 2's
files in `cad/E_final/out/rev2/` and `*_rev2.*`). Replaces design D
(`design_D.md`, superseded). **Nothing here has been printed, fitted, loaded
or tried on a printer.** Door geometry is the original Core One STEP
(`facts/door_cad_forensics.md`), **unverified on the Core One+ (Gen 2)**.

Written 2026-12-10. **G = E rev 5 + a flat ArUco marker plate**; everything
of rev 5 below (rail, cap, tongues, pimples, core hinge, tests TA/TB) is
unchanged and still applies; files of the product are named `G_*` (the CAD
folders keep their old names `cad/E_final/`, `slicer/E_final/`). Nothing was
printed or tried on a printer.

## G.1 The marker plate

| Item | Value |
|---|---|
| plane | **y 37.0..38.0** (door_link mm): its front face is the gizmo's front face y 38 (the print's bed face), 32 mm in front of the pane (y 5) |
| extent | **x −326.95..−226.95 (100 mm), z 150.69..250.69 (100 mm)**; it starts at the block's front corner (where the outer wall meets the front face), runs towards +x (hinge side, over the pane, away from the arms); top edge flush with the gizmo's top (cap top z 250.69, 2.55 above the door's top edge 248.14) |
| thickness | **1.0 mm** (5 layers at 0.20; all perimeters / solid) |
| root | merged with the block's 22.4 mm flat front face, plus an **R8 gusset** on its back filling the 45 deg wedge between the plate and the block's roof (19 mm along each); free corners R3 |
| mass | ≈ 11 g (the one-piece print grows from 203 to 214 g) |
| stiffness | free cantilever 57 mm beyond the gusset: 0.27 N/mm at its free edge (3.8 mm per N). In use the plate is vertical: gravity acts in its plane (no sag); door-swing inertia bends it 0.02 mm; the label adds ≈ 1 g. Flatness as printed ±0.1..0.2 mm over 100 mm [E] = marker normal error ≤ 0.1 deg. It is a fragile flag: do not lean on it. Option (not in the default, the user set a flat 1.0 mm plate): a 2 x 3 mm rib on the back along the free and lower edges, ≈ 6 x stiffer, printable (back = print top) |

**Why 100 mm and not 80 (the user's reading, infeasible as asked):** an ArUco
label needs a white quiet zone round the black square: setup_printer prints
0.17 of the side on each edge, so an **80 mm marker is a 107.2 mm label**.
An 80 mm plate holds only a 59.7 mm marker; a 107.2 mm plate makes the print
278 mm long (bar −474 .. plate end −199), but the Core One bed is 250. The
largest plate the bed allows (print 247.1 mm, 1.45 mm margins) is **100 mm,
which carries a 74 mm marker** (label 99.2 mm). Chosen: plate 100, marker
**74 mm** (in setup_printer's 20..90 range; `--marker_mm 74`).

### G.2 Checks [CAD] (`check_E.py`, 2026-12-10)

* Door closed: interference 0; plate to the pane 32.0, to the frame 34.9
  (the top profile and seal are behind y 2.45); everything else as rev 5
  (min 1.22 at the lip).
* Swing 0..130 deg about the real pin: no contact; overall minimum still 1.22
  at 0 deg (the lip). At 130 deg the plate is ≈ 186 mm in front of the
  printer's front plane on the hinge side, clear of the body [E; the printer's
  side panel is not in the reference STEP].
* Sim gripper: at the grasp the gripper is **17.7 mm** from the plate (14.9
  from the arms), 51 mm at 130 deg.
* Camera line of sight: the arms stay behind the plate's plane (y ≤ 38); the
  bar's sweep (to y 51.5, x ≥ −432.5) can only cut rays that graze the plate
  from the arm side at **< 7.3 deg**: any look pose within ≈ 80 deg of the
  plate's normal sees it unobstructed.

### G.3 Bed fit and slicing [SL]

PrusaSlicer 2.8.1 CLI, flattened 2.9.7 Core One PETG STRUCTURAL profile:
`--skirts 0` (the profile's default is 0 too), **brim 0**, supports off,
centred (125, 110). Extrusions span **X 1.70..248.30, Y 25.9..194.2** on the
250 x 220 bed: inside, 1.7 mm from the X edges; no "outside print volume"
message. The start G-code's purge line runs at **Y −2.5, X 249..199** (in
front of the printable area) and the mesh probe at X 150..250, Y 0..20 before
the print: no conflict; keep the object centred (do not move it to the front
edge, the nozzle-wipe and purge are there). The slicer warns **"Long bridging
extrusions"**: the core's flat (bridged between the tabs) — the feature test
TB checks; if TB shows sag, halve the tab pitch (12 → 6 mm, needs
`build_E.py` from the backup).

| 3MF (`cad/E_final/out/print/`, variants in `variants/`) | Mass | Time |
|---|---|---|
| **`G_onepiece.3mf`** (hinge II 0.40, snap 0.20) | **214 g** | **8 h 27** |
| `G_onepiece_hinge_I_gap_0.30.3mf` / `G_onepiece_hinge_III_gap_0.50.3mf` | 214 g | 8 h 26..28 |
| `G_onepiece_snap_0.10.3mf` / `G_onepiece_snap_0.30.3mf` | 214 g | 8 h 27 |

### G.4 The label (recipe) and the marker pose

* **Which face:** the plate's **front face, the first layer** (on the bed):
  flat and smooth on a smooth PEI sheet (best for the tape); on a textured
  sheet it is matte and grained (use a thicker foam-free tape, press well).
* **Label:** `setup_printer --marker_mm 74` (per printer: its own marker id).
  Print the PDF at 100 % (check the 100 mm scale bar), the black square
  **74.0 mm**, white quiet zone 12.6 mm round it: cut on the outer edge of the
  quiet zone (**99.2 mm square**). Matte paper or matte label film (no gloss:
  glare). Stick with thin double-sided tape (≤ 0.1 mm, full face, no bubbles),
  **aligned to the plate's edges**: the plate is the cutting and alignment
  template (0.4 mm of plastic shows round it). The measure step of
  setup_printer is not needed (the size is fixed by the plate); only check the
  printed square with calipers (74.0 ± 0.3).
* **Orientation:** marker upright with the door closed, read from the front.
  Seen by the robot, image-right is door_link −x (towards the gizmo's arms),
  image-down is −z. The marker's **top-left corner** (the corner OpenCV
  numbers 0) is at door_link **(x −239.95, y 38.2, z 237.69) mm** (the +x,
  top corner).
* **Pose in door_link (real, m):** centre **(−0.27695, 0.0382, 0.20069)**
  (y = plate face 0.038 + ≈ 0.2 mm tape and paper), normal **+y**, rotation
  as `door.py _OUTER_ROT` (columns: marker x = −x, marker y = −z, marker z =
  −y), size **0.074 m**. In the sim (pane offset +0.0025): (−0.27695, 0.0407,
  0.20069).
* **Tolerance of the marker vs the door** [E]: x ±1.0 mm (channel clearances
  0.2..0.4 round the flange + the glued strip's position), y ±0.5 mm (channel,
  plate flatness), z ±0.6 mm (the cap sits on the strip's top end: ±0.1; the
  strip's top vs the door ±0.5 [S, unverified]), label placement by hand
  ±0.5 mm and ±0.5 deg about y; printed size ±0.2 %.

### G.5 Tests for G

TA (door fit) and TB (core hinge) are unchanged from rev 5 (the TA coupon now
carries a 9 mm stub of the plate). **No separate plate test (TC):** the
plate is a 1.0 mm flat solid printed on the bed (nothing to tune: no gap, no
fit, no bridge), its root is in the TA coupon, and flatness and the label are
checked on the real print in 2 minutes (a straightedge on the plate, the
label stuck on). Test list and procedure: `cad/E_final/out/print/test/README.md`.

### G.6 Consequences of moving the marker onto the handle

1. **Marker pose math** (`src/core/door.py`): `MARKERS[id]` becomes the
   plate pose: position (−0.27695, 0.0407, 0.20069) in the sim door_link (real
   y 0.0382), rotation `_OUTER_ROT`, and `MARKER_SIZE_M` 0.074; the marker now
   **moves with the door** (it is on door_link, 33 mm in front of the pane),
   so `marker_in_printer(id, theta)` stays right but the detected pose gives
   the door angle directly, and the hinge / arc frames are computed from it as
   before. New: the **bar's grasp frame can be computed from the marker with
   CAD offsets** (bar centre − marker centre = (−0.17705, −0.0082, −0.03424) m
   in door_link): the grasp no longer depends on the printer model's pane.
2. **Look poses and fallback look poses** were tuned for the old marker (on
   the pane at x −0.090, z 0.180, hinge side): the new one is 187 mm further
   to the free edge, 21 mm higher and 33 mm closer: re-tune them (and the
   arm's reach to them) in the sim; the plate is visible from the front and
   from the hinge side; from the arm side only above ≈ 7 deg of grazing.
3. **Setup tool / label size:** the size is dictated by the plate:
   `--marker_mm 74` for G (setup_printer's default 80 no longer fits: its
   label is 107.2 mm); the "measure" step is no longer needed (keep only a
   calipers check); `door.marker_size_m: 0.074` in the cell config and the
   detection skill's `marker_size_m` parameter.
4. **Per-printer ids:** every printer prints the same G; each gizmo carries
   its printer's id on its label (`setup_printer` per printer); swapping
   gizmos between printers swaps their ids: label the gizmo too.
5. **Pose error from the hand-placed gizmo:** z is set by the cap on the
   strip's top (repeats ±0.1 mm), x and y by the channel round the flange
   (±0.4 mm clearance); the label by hand (±0.5 mm, ±0.5 deg). Recommended
   **one-time calibration per printer**: with the door closed, read the marker
   and touch or look at the bar (the gripper closes on it) and store the
   marker→bar offset in the printer's profile; re-check after the gizmo is
   removed and refitted.
6. **Quiet zone, glare, material:** the white quiet zone (12.6 mm) is part of
   the label, so the dark printer interior behind the plate no longer matters
   (it did on the glass); use matte paper / film (the acrylic behind is no
   longer in the image path, but a glossy label still glares); PETG colour of
   the plate is irrelevant under the label; keep the label clean (no finger
   prints on the black).
7. **Door-open states:** the marker turns with the door; beyond ≈ 60..70 deg
   it is seen too obliquely, and at 130 deg it faces sideways: read it with
   the door closed (as now), then track the door by the arc, not by the
   marker.
8. **Detection skill:** `marker_size_m` 0.074; the marker is now nearer to
   the camera's look poses by 33 mm (pose scale); the expected marker depth /
   search region (if any) must follow.
9. **Other:** (a) the gizmo's own mass and inertia rise (plate +11 g, see
   sim_changes 0c); (b) the plate is a fragile flag: the gripper must not
   brush it (17.7 mm at the grasp) and a person opening the door by hand
   should use the bar, not the plate; (c) the old marker on the pane can be
   removed (two markers with the same id confuse the detector; with different
   ids the old one is a spare reference); (d) the plate covers the pane's top
   corner on the free-edge side: check the printer's top-front camera/LED
   view if it matters; (e) magnets of the door: unchanged (the plate is far
   from them); (f) cleaning: alcohol on the label wets the paper: wipe dry;
   (g) heat: the label sits 33 mm in front of the pane, cooler than on the
   glass.

### G.7 Rib fillets (2026-12-14)

The feature: the **grip rib (the "pimple" under the flange)**, full length of
the channel on the wedge side, at s 12. Its bend-side flank was round (the
R1.2 cylinder); its tip-side flank was the flat face of the rev 3b fill block
(s 13.2) with **sharp edges** at the crest and at its base. Now **R0.5 on both
flanks**: R0.5 on the flat flank's crest edge and at its base, and an R0.5
fillet at the round flank's base (`RIB_FR` 0.5). Unchanged: the crest at n 1.8
(0.20 under the flange; flat from s 12 to 12.7 under the pimple at s 12.6),
the snap interference 0.20 (variants 0.10 / 0.30), the wedge (0.8), outer wall
(0.4) and lip gaps; no clearance was eaten (`check_E`: identical, see G.2).
Print: the flat flank faces down at exactly 45 deg in the print; rounding its
edges unavoidably adds two narrow bands steeper than 45 deg (each ≈ 0.4 mm
wide along the rib; `overhang_E.json`: +175 mm2 at 45..75 deg, +87 mm2 above
75 deg, about 1/4 of an extrusion width each, printed inside the perimeters;
supports stay off). Mass / time change: −0.03 g, −1 s (`G_onepiece` 213.85 g,
8 h 27). Regenerated: `G_onepiece` + the four variants, TA1/TA3/TA4 coupons
(TA2 gauge and TB have no rib), the sim meshes (`e_handle_block.obj` only;
collision boxes unchanged). Close-ups: `out/img/G_rib_fillets_z150.png`,
`out/img/G_rib_and_pimple_z118.png`.

## Changes in rev 5 (2026-12-10, user feedback on rev 4)

| Item | Rev 4 | **Rev 5** |
|---|---|---|
| hinge | two 45 deg cone pins (Ø12 base, 3.2 mm engaged) into conical sockets | **a Ø10 cylinder CORE from arm to arm, through a bore along the whole bar** (140.9 mm bearing), printed with the arms; the bar is printed in place round it with **0.40 mm radial clearance** (variants 0.30 / 0.50); 45 deg root cones Ø13 → Ø10 at the arms; bar ends 1.8 mm from the arms (axial play ≈ 1.4 mm total) |
| bar wall | solid bar | bore Ø10.8: **wall 2.6 mm** on the 16 mm faces (2.4 at the bore-roof flat), 14.6 on the 40 mm faces |
| core's print underside (the sag problem) | — | the core is a true cylinder over the 270 deg the bar bears on; only its print-underside (door +y, away from the pull) is two 45 deg facets and a 5.5 mm flat 4.3 below the axis, **held by 11 break-away tabs every 12 mm** (0.6 x 0.8 mm, a 0.4 x 0.5 mm neck at the bar): the flat is bridged only 12 mm between tabs, 1.1 mm above the bore floor; the tabs break at the first twist (≈ 0.4 N m), the stubs stay on the core's flat inside the bearing circle. The bore's roof is two 45 deg flanks + a 4.1 mm flat (short bridge). **No support material** |
| pimples | capsule R1 (a near right-angle edge hanging in the print) | **45 deg flanks, crest R0.5 at the same height (interference 0.20), base fillets R0.5, 45 deg end chamfers**, moved to s 12.6 (centred on the rib's flat crest); 0 mm2 steeper than 45 deg |
| arm junction | quarter-round R4 strip from the plan fillet's tangent point, overrunning the arm's rounded R3 edge | the R4 concave fillet starts where the arm's face is flat again (3.5 mm above its underside) and **grows from R0.4 to R4 over 8 mm (lofted run-out)**, ending inside the R3 edge round; close-ups `E_junction_top_closeup.png`, `E_junction_bottom_closeup.png` |
| print | 187 g, 7 h 27 | **203 g, 8 h 05**, supports off, no brim |
| test B | three cone-pin samples, notches | **three core-hinge samples labelled by ENGRAVED BARS: I = 0.30, II = 0.40, III = 0.50 mm radial gap** (section 11) |

## Changes in rev 4 (2026-12-09, user correction: one print, nothing to assemble)

| Item | Rev 3b | **Rev 4** |
|---|---|---|
| parts | E1 mount + E2 bar + E3 sleeve + M5 rod, 2 nyloc nuts, 4 washers; assembled | **ONE print**: the mount and the bar printed together, the bar captured and spinning on two **print-in-place 45 deg cone pins** (one from each arm into a conical socket in each bar end). Nothing to assemble; BOM = PETG + felt pad |
| hinge | Ø8.6 bore on a PETG sleeve on an M5 rod | cone pin Ø12 at the arm face, 45 deg, Ø2 flat tip, 3.2 mm engaged; socket = pin + **0.40 mm normal gap** (radial play 0.57, axial play 1.13 in total); bar ends 1.8 mm from the arms |
| print | mount front face down; bar and sleeve standing; 3 parts / one plate 196 g, 8 h 49 | **the whole gizmo front face down, bar lying in place**; supports off, no brim: **187 g, 7 h 27** |
| front face | y 36, arms 12 x 12 (y 24..36) | **y 38, arms 16 (y 22..38) x 12**: the 16 mm bar (y 22..38) has to lie on the bed with the frame; arm ends 8 mm past the axis (x −462) to hold the Ø12 pin root |
| bar | bore Ø8.6, printed standing | solid 40 x 16 x 140.89 (same outside, same centre (−454, 30, 166.445)), sockets in its ends, printed lying in place |
| tests | T1 door-end coupon + gauge; T2 handle with M5 rod | TA door fit (coupon + gauge, snap 0.10/0.20/0.30) and **TB print-in-place hinge samples, gaps 0.30 / 0.40 / 0.50 on one plate** (section 11) |

## Changes in rev 3

| # | User decision | Rev 2 | **Rev 3** |
|---|---|---|---|
| 1 | No screws, inserts or pucks; hold by shape | 2 x M3 set screws in heat-set inserts, pucks | **E1 is a rail threaded onto the strip**: a channel round the flange *and* the front half of the U-bend (outer wall + lip round the U, bridge round the flange tip, wedge under the flange). The **rib "pimple" under the flange stays, 0.6 mm tall (was 0.7)**; the grip comes from **two spring tongues** in the outer wall, each with a small pimple that presses the flange onto the rib. No bought part touches the door |
| 2 | Top cap | top flush with the pane, z 248.14 | the channel stops at the strip's top end (z 248.19); above it a **2.5 mm cap** rests on that end, over the U-bend's curve and the flange root, top at **z 250.69**. Installed **from above**: slide E1 down over the strip's top end until the cap sits on it (section 7 says why not from below) |
| 3 | Printability | 3 lightening pockets (bridges), steps, 45 deg junction notch filled by a gusset | **one flat face on the bed** (door y 36), no pockets, no steps (flat underside y 6.5, the felt pad on it), every plan corner R3 except the two bed corners (a fillet there is an overhang), arm/block junction R4 in plan and R4 along the arm's inner face, arm edges R3, end faces R3 where OCC could do it. Overhang check by script: 306 mm2 above 45 deg (the rib's underside and the axle-hole roof); auto-support adds 0.6 g |
| 4 | Plain straight bar | bar built at the approach yaw (63 deg) | bar built **straight** (40 mm along door x), printed standing; the sim visual is yaw 0 |
| 3b | print optimisation (2026-12-09) | — | rib flank filled (crest unchanged), teardrop axle holes, E1/E2 infill 15 %: **0 mm2 of overhang > 45 deg**, supports off; E1 138 g / 5 h 33, one plate 196 g / 8 h 49 (section 6); test prints (section 11) |
| — | corrections | rev 2 said the glued strip's tape is in tension in a pull, and that the bridge bears if the pinch slips | **both wrong**: the leg is behind the pane, so a pull **compresses** the tape; and the bridge cannot take the along-flange force. Rev 3's lip round the U takes it |

**Generators removed (2026-12-09, user request; again after rev 4):**
`build_E.py` (the parametric CAD), `make_tests_E.py` (test prints),
`export_sim_meshes.py` (sim meshes) and every older `build_*.py`, plus the
`cad/work/` cache, are deleted from the repo; backup with all scripts and the
cache: `/home/berti/door_gizmo_generators_backup.tar.gz` (outside the repo).
The parts are kept as files: `cad/E_final/out/` (STEP/STL in door_link,
`build_E.json` with every parameter), `out/print/` (print STEP/STL/3MF),
`out/sim_meshes/` (.obj). `calc_E.py` and `overhang_E.py` still run on the
kept files; `check_E.py` and `render_E.py` read `cad/work/` and need it
restored from the backup first. A snap interference other than
0.10 / 0.20 / 0.30 or a hinge gap other than 0.30 / 0.40 / 0.50 needs
`build_E.py` from the backup (`PIMPLE_N` = 2.8 − interference,
`HINGE_GAP`). The backup holds the rev 4 generators and, as `*_rev3b.py`,
the rev 3b ones.

Tags: **[S]** STEP; **[CAD]** `check_E.py`; **[C]** `calc_E.py`; **[SL]**
PrusaSlicer; **[DS]** datasheet / standard; **[F]** fact sheet; **[E]**
estimate.

Files: `cad/E_final/` (`check_E.py`, `calc_E.py`, `overhang_E.py`,
`render_E.py`; `out/*.step|stl` in door_link, `out/print/*_print.step|stl` in print orientation,
`out/E_assembly.step|stl`, `out/check_E.txt`, `out/calc_E.txt`,
`out/overhang_E.json`, `out/img/*.png`), `slicer/E_final/` (`slice_E.py`,
`slice_stats.json`, G-code).

![E](../cad/E_final/out/img/E_oblique_outer.png)

Renders in `cad/E_final/out/img/`: `E_oblique_outer.png`,
`E_gripper_view_side.png`, **`E_top_cap.png` / `E_top_cap_seat.png`** (the
cap on the strip's top end), **`E_tongue_pimple.png`** (spring tongue),
`E_junction_bottom.png` (arm/block R4), `E_section_pimple_z118.png`,
`E_section_cap_z249.4.png`, `E_section_bar_centre.png`,
**`E_section_core_tab_z102.png`, `E_section_core_z108.png`** (core in the
bar's bore), **`E_section_pimple_zoom_z118.png`** (pimple profile),
**`E_junction_top_closeup.png`, `E_junction_bottom_closeup.png`**.

![section through a tongue](../cad/E_final/out/img/E_section_pimple_z118.png)
![cap](../cad/E_final/out/img/E_top_cap_seat.png)

## 0. The design in one paragraph

**One PETG block is threaded onto the handle strip from the door's top
edge.** Its channel wraps the flange (outer wall, bridge round the tip,
wedge and the rib pimple under it) and the front half of the U-bend (a lip),
so the strip cannot leave the channel sideways; a **cap** closes the channel
at the top and rests on the strip's top end, so the block cannot slide down;
**two spring tongues** with a pimple each pinch the flange against the rib,
and that friction keeps the block from creeping up. A felt pad on the pane is
the pivot for the pull. Two seamless arms carry a plain **40 x 16 x 140.9
bar** that is **printed in place** round a **Ø10 cylinder core** that runs
from arm to arm through a bore along the whole bar. **One print, nothing to
assemble; no screw, insert or clamp; nothing pierces or clamps the pane.
Total ≈ 205 g (203 g PETG + felt). The robot only pulls.**

## 1. Operating rule (read first)

* **The robot only PULLS the door open.** It never pushes the bar towards the
  printer, never presses the closed door, never closes the door with the arm,
  **and never lifts the bar** (E1 is held down by its weight and the pimples'
  friction only, ≈ 8..67 N, section 4.3).
* **Protection is the arm's force limit, ≈ 30 N at the bar, in software**
  (unverified on the reBot). The door needs **1.6..12 N** [F].
* **Push (rev 3, honest):** in a push the felt lifts, E1's outboard
  underside corner lands on the pane's edge (1.5 mm gap) and the rib pulls the
  flange off the pane. 12 N push: ≈ 77 N on the pane edge and ≈ 51 MPa in the
  flange root (80 MPa if the sheet is 0.8 mm); **30 N push: ≈ 190 N and
  128..200 MPa, the flange may bend.** The tape is compressed, not peeled.
  Rev 2's "push peels the handle" no longer applies; push is still
  forbidden.
* Swing target **130 deg**.

## 2. Dimensions (door_link, mm, door closed, glued handle)

Glued strip: leg behind the pane on 1 mm foam tape, U-bend round the pane's
free edge, centre C (−353.603, 3.0), inner / outer radius 2 / 3; flange from
the bend at 45 deg (s along it, n across: inner face n 2, outer n 3), tip
s 24.5; strip top z 248.19, pane top 248.14 [S]. Print shrink: holes −0.25,
outsides +0.05..0.1 per face [F].

| Feature | Nominal (CAD) | Fit / purpose |
|---|---|---|
| E1 length | z 82.2..250.69 (168.5) | bottom as rev 2 |
| cap | z 248.19..250.69 (2.5), seat on the strip's top end: 1.68 mm2 of the U-bend / flange root under it [CAD] | carries E1's weight |
| channel (cut z 81.2..248.19) | outer wall inner face 0.4 off the flange / U (n 3.4, R 3.4 round C), wedge 0.8 under the flange (n 1.2), bridge 0.8 past the tip | rail clearances |
| lip | outer wall continued round the U to y 3.4 (R 5.9 outside) | takes the along-flange part of the pull; 1.2 mm from the frame |
| **rib (grip pimple)** | along the full channel at s 12: R1.2 on the bend side, a 1.2 mm flat crest at n 1.8 (**0.2 under the flange**, 0.6 tall above the wedge face; rev 2 0.7), 45 deg tip-side flank (rev 3b, for printing) | anvil for the pinch, carries the pull |
| **spring tongues** | 2 x, in the outer wall: 2.5 thick, 12 wide (z 112..124 and 214..226), free length 12 (s 11..23, root at the bridge), cut free by 1 mm slits | spring for the grip |
| **tongue pimples** (rev 5) | 8 long (6 at the crest), at s 12.6 (on the rib's flat crest), crest n 2.6 with R0.5, 45 deg flanks, R0.5 base fillets, 45 deg end chamfers | **interference 0.2 mm CAD** (gap pimple-rib 0.8 for a 1.0 flange) |
| underside | y 6.5, flat, 1.5 mm off the pane; 0.86 at the U next to the pane corner | |
| felt pad | 1.5 x 12 x 158 at x −291..−279 (on the underside) | inboard pivot on the pane |
| front face (bed) | y 38 (rev 3b: 36), block top face and arms | one flat face on the bed with the bar |
| arms | **16 (y 22..38) x 12**, z 82.2..94.2 and 238.69..250.69, x −462..block; R4 plan fillet into the outer wall + R4 along the inner face; edges R3; arm end R4 (top) and 3 mm 45 deg chamfer (bed) | the channel is re-cut where the arms cross it near the flange tip |
| **core** (rev 5) | Ø10 from arm face to arm face at (−454, 30), with the arms in one piece; cylindrical over 270 deg (the print-top side, door −y, where the pull bears); print-underside: 45 deg facets + flat 4.3 below the axis (facet corners at r 5.12); 45 deg root cones Ø13 → Ø10 at both arms | the axle |
| **bar bore** | Ø10.8 (**0.40 radial gap**; variants 0.30 / 0.50 → Ø10.6 / Ø11.0), the whole bar length; roof (print-top) 45 deg flanks + flat 5.6 from the axis | **wall 2.6 / 2.4 (roof flat) mm on the 16 mm faces**; min gap at the facet corners 0.28 (0.18 / 0.38) |
| **break-away tabs** | 11, every 12 mm from 6 mm inside each bar end: 0.6 x 0.8 from the core's flat down to 0.3 above the bore floor, then a 0.4 x 0.5 neck into the bar | print only: hold the core's flat while it prints; break at the first twist |
| bar (E2, printed in place) | 40 x 16 x 140.89, straight (yaw 0), 1 mm chamfers, bore along its length, ends 1.8 mm from the arms | spins freely on the core |
| **bar centre / HANDLE_GRIP_Z** | **(−454, 30, 166.445)** | sim (`sim_changes.md`) |

## 3. Bill of materials

| Qty | Part | Standard / size | Note |
|---|---|---|---|
| — | PETG | Prusament PETG, ≈ 205 g + ≈ 105 g for the test prints | the whole gizmo, one print |
| 1 | Felt strip | 12 x 158 x 1.5 mm, self-adhesive | stuck to E1's underside (kept: section 4.1) |
| — | Tools | a fine file; Kapton or aluminium tape (only if tuning is needed, section 7) | |

**Removed in rev 4:** M5 rod, nyloc nuts, M5 and M8 washers, the separate bar
and sleeve. **Removed in rev 3:** set screws, heat-set inserts, pucks.

## 4. Hand checks, pull only [C] (`calc_E.py`, `out/calc_E.txt`)

### 4.1 Pull: load path and statics

Contacts: the rib pushes the flange out (+n), the lip pushes the U-bend in
(+x), the felt pushes the pane (pivot). The strip then gets a net outward
pull, which presses its leg onto the pane through the tape (compression) -
the same path as a hand pulling the handle, about 3.5 x larger per N because
of the pad lever.

| Bar pull | Rib / lip / pad (N) | Strip net pull | Flange root (t 1.0 / 0.8) | Tape compression (both pads / upper only) | Pane bending (pad to leg) |
|---|---|---|---|---|---|
| 1.6 N | 9.7 / 6.9 / 4.0 | 5.6 N | 4.4 / 6.9 MPa | 0.004 / 0.008 MPa | 0.7..1.1 MPa |
| **12 N** | 72.5 / 52.1 / 30.3 | **42 N** | **33 / 52 MPa** | 0.03 / 0.06 MPa | 4.9..8.2 MPa |
| 30 N | 181 / 130 / 76 | 106 N | 83 / 129 MPa | 0.07 / 0.15 MPa | 12..21 MPa |

* All three contacts stay in compression (the solution is statically
  determinate). Rib line load ≤ 1.2 N/mm, lip ≤ 0.8 N/mm.
* Steel flange (yield ≥ 140 MPa for DC01-class sheet [E]): fine at 12 N; at
  the 30 N limit 83 MPa (129 if the sheet is only 0.8 mm). The rib at s 12 is
  the lever: a hand pulling 12 N at the tip gives ≈ 16 MPa.
* **Tape: compression only** (≤ 0.15 MPa); no peel, no shear in pull.
* **Felt pad: kept.** Without it the hard underside corner lands on the pane
  after a 1.5 mm rock with the same 30 N; the felt spreads it (≤ 0.04 MPa).
* PMMA: pane bending ≤ 8 MPa at 12 N, 12..21 MPa at 30 N (crazing from
  ≈ 10..15 MPa sustained, 20 short-term [F]): **keep 12 N as the design
  pull; 30 N is the never-exceed limit.**

### 4.2 What holds E1 in place

| Direction | Held by |
|---|---|
| down | the cap on the strip's top end (1.68 mm2: 1.6 MPa under the weight, 13.5 MPa with 20 N pushed down) |
| sideways / off the flange / outwards | the channel itself (rail): outer wall, lip and bridge round the strip; nothing can come off except along z |
| up | **friction of the two pimples only** (section 4.3); no positive stop. Hence "never lift the bar" |
| pull | rib + lip + felt (4.1) |

### 4.3 Grip: spring tongues, interference, tolerance

Tongue: cantilever 2.5 x 12, 11 mm to the pimple, PETG E ≈ 2000 MPa: k ≈ 70
N/mm. Interference CAD 0.20 mm; tolerance stack (flange 1.0 ± 0.1, pimple and
rib crests print 0..+0.1 each, channel faces shrink 0..0.15): **0.10..0.65
mm, expected ≈ 0.35**.

| Case | δ | Force per tongue | Strain / stress at the root | Hold against lift (μ 0.2..0.35, + weight) | Threading force (1 / 2 tongues engaged, μ 0.35) |
|---|---|---|---|---|---|
| min | 0.10 | 7 N | 0.3 % / 6 MPa | 8..13 N | 5 / 10 N |
| expected | 0.35 | 25 N | 1.1 % / 22 MPa | 22..37 N | 17 / 35 N |
| max | 0.65 | 46 N | **2.0 %** / 40 MPa | 39..67 N | 32 / 64 N |

* Strain ≤ 2 % at the worst tolerance: inside a conservative PETG limit for
  an occasional install (≤ 2..3 %). The tongue bends partly across the layers
  (45 deg): flagged. The grip is a **sustained** strain: PETG relaxes at
  35..45 C, so the grip falls over months [unverified]; the lift rule does not
  rely on it.
* Pimple contact on the paint: line contact ≈ 30..70 MPa peak (Hertz): the
  crest flattens a little, which also lowers the grip [E].
* The bottom tongue engages for the last 122 mm of threading, the top one for
  the last 20 mm (the flange's sloped top end is the lead-in).
* **Tuning without a coupon print:** fit it; if E1 lifts with less than
  ≈ 15 N at the bar (luggage scale) put one layer of Kapton (0.06 mm) or
  aluminium tape (0.1 mm) on each pimple and re-test; if threading takes
  more than ≈ 60 N, file each pimple 0.1 mm and re-test.

### 4.4 Arms and the core hinge (rev 5)

Layers (front face down): arms, core and bar lie with their bending stress
**in the layers** (PETG XY 47 MPa, ×0.8 at 40 C).

| Check | 12 N | 30 N |
|---|---|---|
| arm root at the R4 junction (16 x 12, Kt 1.3) | 1.7 MPa, SF 22 at 40 C | 4.3 MPa, SF 8.7 |
| core bending, worst case (all load at mid-span, simply supported, span 144.5) | 4.4 MPa, SF 8.5 | 11.0 MPa, **SF 3.4** |
| core bending, realistic (the bar is ≈ 28 x stiffer than the core and bears near its ends) | 0.2 MPa | 0.6 MPa |
| core shear | 0.08 MPa | 0.19 MPa |
| core deflection, worst case | 0.8 mm | 1.9 mm (with the bar loading it this way the bar deflects with it; no binding) |
| bearing pressure (projected 140.9 x 10) | 0.009 MPa | 0.021 MPa |
| bar bending (40 x 16 with the bore) | 0.26 MPa | 0.65 MPa |
| spin friction (μ 0.3, r 5) | 18 mN m | 45 mN m |

* **Gripper squeeze** (40 N on the 16 mm faces over 30 mm): the 2.6 mm wall
  over the 10.8 bore deflects 0.003 mm: the 0.40 gap cannot close, the bar
  cannot bind.
* **Tabs**: 11 necks of 0.2 mm2 break at ≈ 0.4 N m (≈ 18 N at the bar's
  edge) [E; PETG across layers ≈ 30 MPa]; the neck is at the bar side, so the
  stubs stay on the core's flat, 0.7 mm inside the bearing circle.
* Axial: the bar ends are 1.8 mm from the arms; the bore mouth meets the root
  cones after ≈ 0.7 mm: axial play ≈ 1.4 mm total.
* Snap (4.3) unchanged except the pimple's crest radius (R0.5 instead of R1):
  the contact pressure on the paint rises to ≈ 50..100 MPa peak (Hertz) [E].

### 4.5 FEM

Not run. [Unverified by FEM.]

## 5. Clearances [CAD] (`check_E.py`, `out/check_E.txt`, run 2026-12-10, rev 5)

* **Door closed: unintended interference 0.000 mm3.** Designed: the two
  pimples press 6.25 mm3 into the flange (the CAD interference); E1 without
  the pimples never overlaps the strip. Gaps: rib crest 0.200, outer wall
  0.400, lip 0.400 (150..172 deg), wedge 0.800, bridge 0.800, **E1 to the
  pane 0.86** (at the U next to the pane's corner; 1.5 under the flat
  underside), felt to pane 0 (designed), **E1 to the frame 1.22** (front
  profile, at the lip), **bar to the core 0.284** (at the facet corners;
  0.40 on the cylinder), bar end to arm face 1.8, bar sweep (any angle) to
  E1 without the core 1.8. Run 2026-12-10 on rev 5: all other numbers
  unchanged from rev 3 (the gripper check ignores the core inside the bar).
* **Door top / cap:** the cap sits on the strip's top end (z gap 0, seat
  1.68 mm2); the frame above the door is 1.22 mm away (closed).
* **Swing 0..130 deg about the real pin: no contact**; minimum **1.22 mm at
  0 deg** (front-right profile), 2.8 at 0.25 deg, 7.4 at 1 deg, > 13 from
  2 deg.
* **Sim gripper** (fingers closed on the bar centre, radial approach):

| deg | 0 | 30 | 60 | 90 | 115 | 120 | 125 | **130** |
|---|---|---|---|---|---|---|---|---|
| to E1 + arms | 14.9 | 58.3 | 61.0 | 61.1 | 32.8 | 25.2 | 18.2 | **11.8** |
| to door | 19.3 | 66.2 | > 80 | > 80 | 30.5 | 22.3 | 14.6 | **7.6** |

  Entry with the fingers open (door closed): lateral 0: 14.9 (dz 0..±12),
  5.6 (dz ±28); lateral +10: 3.5..5.4; lateral −10: ≥ 9.5. **Grasp zone: z
  166.4 ± 28 along the bar, lateral −10..+10 mm.** The arms' inner faces are
  at ± 72.2 from the bar centre.
* **Threading from above (door closed):** E1 without the pimples never
  overlaps the strip on the way down (170 mm to seated); pimples engage as
  in 4.3; **0.95 mm from the frame's top profile while sliding down past the
  door top**: thread it with the door open.

## 6. Printing [SL] (rev 5: one print, core hinge)

### 6.1 Orientation and the core's print-underside

`slicer/E_final/orient/orient_study_rev5.json` (rev 4 and 3b studies kept
next to it). Whole gizmo with core and bar in place; supports off vs
PrusaSlicer's auto supports (own threshold, grid / organic); 25 % for the
comparison.

| Orientation | Overhang > 45 deg (mm2) | Support g (grid / organic) | Time, no support | Verdict |
|---|---|---|---|---|
| **front face down, core axis horizontal** | 1 359 (all of it the two planned bridges: the core's flat between tabs, the bore-roof flat) | 2.5 / 1.8 (at the 45 deg walls and in the channel gaps; not used) | **10.5 h** | **chosen** |
| standing on the bottom end, core vertical | 2 683 | 71.7 / 26.7 | 12.7 h | no |
| standing on the cap, core vertical | 2 897 | 69.3 / 25.8 | 12.7 h | no |

A vertical core prints perfectly round, but the arm at the top of the print
is then a 113 mm bridge or cantilever from the block to the core, and the
slicer needs 26..72 g of support for it, around the moving bar. Lying flat
needs none, and arms, core and bar bend in the layers. **The sag problem of a
horizontal core** (its underside would hang over the 0.4 mm gap for 140 mm):
the core stays a true cylinder over the 270 deg the bar bears on (the pull
pushes the bar's door-side bore wall onto the core's print-top half); only
its print-underside is two 45 deg facets and a 5.5 mm flat 1.1 mm above the
bore floor, held every 12 mm by a break-away tab, so the flat is bridged only
12 mm. The bore's roof (in the bar, over the core) is two 45 deg flanks and a
4.1 mm flat bridge. Rejected: a pure cylinder with tabs (its lowest 1.5 mm
would still overhang > 45 deg), a diamond core (the rotating round bore would
hit its keel), removable support (no room in a 0.4 mm gap).

### 6.2 Overhangs and fillets

`cad/E_final/out/overhang_E.json`: 21 507 mm2 at ≤ 45 deg, 0.8 mm2 at
45..55 deg, and 1 363 mm2 flat: exactly the two planned short bridges (the
core's flat, 12 mm spans between tabs; the bore-roof flat, 4.1 mm across).
The pimples have none (45 deg flanks). Junction close-ups in `out/img/`: the
R4 run-out ends inside the arm's R3 edge round; a small faceted patch remains
where the R3 edge round of the plan fillet ends against the outer wall
(OCC); it is a vertical wall in the print and does not change the strength.

### 6.3 Final files and settings

PrusaSlicer 2.8.1 CLI, **2.9.7 profiles flattened** ("Prusa CORE One 0.4
nozzle", "0.20mm STRUCTURAL @COREONE 0.4", "Prusament PETG @COREONE";
`slicer/D_final/coreone_petg_structural_0.20_flat_2.9.7.ini`) plus:
**supports off, no brim**, seam rear, arachne, 250 / 250 C, top 6 / bottom 5
layers, 4 perimeters, 15 % gyroid. Full settings inside each 3MF
(`Metadata/Slic3r_PE.config`) and next to it (`slicer/E_final/3mf/*.ini`).
Not printed.

| 3MF (`cad/E_final/out/print/`, variants in `variants/`; also `slicer/E_final/3mf/`) | What | Mass | Time |
|---|---|---|---|
| **`E_onepiece.3mf`** | the whole gizmo, hinge **II = 0.40**, snap 0.20; front face down, 195 x 168.5 x 34.6 | **203 g** | **8 h 05** |
| `E_onepiece_hinge_I_gap_0.30.3mf` / `E_onepiece_hinge_III_gap_0.50.3mf` | hinge I / III (choose with test TB) | 203 g | 8 h 05 |
| `E_onepiece_snap_0.10.3mf` / `E_onepiece_snap_0.30.3mf` | snap 0.10 / 0.30 (choose with test TA), hinge 0.40 | 203 g | 8 h 05 |

STL/STEP: `cad/E_final/out/print/E_onepiece_print.{stl,step}` (three
bodies: mount with core, bar, tabs) and the variants. Rev 4 files:
`out/print/rev4/`, `out/rev4/`, `slicer/E_final/rev4/`; rev 3b:
`.../rev3b/`.

## 7. Install, tuning, removal

Printer cold, arm parked.

1. Take the print off the bed (no supports, no brim). **Free the bar:** hold
   the mount and twist the bar firmly once (≈ 0.4 N m: the 11 tabs under the
   core snap with small clicks), then turn it a few full turns both ways; it
   must then spin with a flick. If it stays stuck, the hinge gap is too small
   for this printer (use III, test TB). Stick the felt on E1's underside at
   the pad (x −291..−279). Nothing else to assemble.
2. **Door open ≈ 90 deg** (the frame is 0.95 mm from E1 if threaded with the
   door closed).
3. **Thread E1 from above:** hold it above the door's top edge, bar outwards,
   channel over the strip's top end (lip round the U-bend, slot over the
   flange); slide it **down** about 168 mm. The flange's sloped top end leads
   the pimples in; expect ≈ 17..35 N for the last part. **It is seated when
   the cap sits on the strip's top end** (look along the top edge: no gap).
   (From below is not possible: the strip runs to the door's bottom edge, the
   channel is closed at the top by the cap, and the cap has to land on the
   strip's top.)
4. Check the grip: pull the bar **up** with a luggage scale: E1 should not
   move below ≈ 15 N. Too loose: Kapton / aluminium tape on the pimples (4.3);
   too tight to seat: file the pimples 0.1 mm at a time.
5. Close the door slowly: it must latch with nothing touching (1.22 mm to the
   frame [CAD]).
6. Re-check after 24 h and 1 week that the cap still sits on the strip.

Removal: hold the door, **pull E1 straight up** (≈ 8..67 N) until it leaves
the strip's top end. Nothing stays on the door.

## 8. Measure before printing

| # | What | How | Pass |
|---|---|---|---|
| M1 | handle version glued (foam tape); screw-mounted: rebuild with `STACK_DY = 0` | look | glued |
| M2 | strip top end flush with the pane top (248.19 vs 248.14), U-bend's top end clean (no burr), free | ruler, finger | ±0.3 |
| M3 | **strip thickness 0.9..1.1** (sets the grip, 4.3) and flange angle 45 ± 1 deg | calipers, clinometer | |
| M4 | U-bend outer radius ≈ 3 (the lip has 0.4 clearance) | radius gauge / photo | 2.8..3.2 |
| M5 | gap between the U-bend and the frame's front-right profile with the door closed (≥ 1.2 needed for the lip) | feelers | ≥ 1.5 |
| M6 | free height above the door's top edge with the door open (≥ 175 mm for threading) | ruler | |
| M7 | pane material (PC / PMMA) | Prusa support | |
| M8 | pane - display bar gap (0.25 [S]) with 200 g hung at the handle | feelers | ≥ 0.15 |
| M9 | free space ≈ 95 mm beside the printer for the bar | ruler | |
| M10 | breakaway force at the handle | luggage scale | ≤ 1.6 kg |

## 9. Kill criteria

* **K1** E1 cannot be threaded by hand (> ≈ 60 N) even after filing the
  pimples, or rocks > 1 mm on the strip.
* **K2** the door does not close and latch with E fitted, the lip or cap
  touches the frame, or the pane touches the display bar.
* **K3** the robot cell cannot guarantee pull-only, no lift and a ≈ 30 N
  limit.
* **K4** the cap lifts off the strip's top end in use, or the glued strip
  moves on the pane.
* **K5** a tongue whitens or cracks at its root, or the pimples leave marks
  through the paint.
* **K6** the bar does not spin freely after freeing it, wobbles more than
  ≈ 1 mm at its ends, or the gripper cannot grasp it within the grasp zone in
  the real cell.
* **K7** the core cracks, the bar does not free by hand (tabs or fused
  layers), or its radial play grows past ≈ 1 mm.

## 10. Unverified (all of it)

* Gen 2 handle version, the U-bend radius, strip and pane top heights, the
  frame and top seal: from the original Core One STEP.
* **The grip:** PETG tongue stiffness across layers, the interference after
  printing, friction on the painted strip, creep at 35..45 C (the grip may
  fall over months).
* Strip steel strength and thickness; pane stresses (beam hand values); the
  foam tape's compression behaviour.
* **The print-in-place core hinge**: whether 0.40 mm frees reliably on the
  user's Core One with PETG, the tabs' break torque, the 12 mm bridges under
  the core, the roundness of a horizontal Ø10 core / Ø10.8 bore, wear of
  PETG on PETG.
* The bar's mass split (≈ 41 g of the 187 g) is a shell-model estimate.
* Masses and times: slicer estimates; nothing printed.
* The arm's force limit and "no lift" in the real cell; the sim gripper has no
  wrist.
* **No physical test of any kind**, no FEM.

## 11. Test prints (before the full print, rev 5)

Full list and procedure: `cad/E_final/out/print/test/README.md`. All: supports
off, 4 perimeters, front face down like the real part, 10 % infill.

| Test | File (3MF) | Tests | Time / PETG | Changes in the real print |
|---|---|---|---|---|
| **TA door fit** | `TA1_door_end_coupon_nominal` (+ `TA2_strip_gauge`) | channel / lip 0.4, wedge 0.8, bridge 0.8, rib crest 0.2, snap 0.20, cap seat, tongue strain | 57 min / 20.6 g (+ 38 min / 7.6 g) | snap 0.10 / 0.20 / 0.30 (`E_onepiece_snap_*`), XY size compensation ±0.05 if the channel binds or rattles |
| TA3 / TA4 | `TA3_door_end_coupon_low` / `TA4_door_end_coupon_high` | snap 0.10 / 0.30 | 57 min each | only if TA1 fails |
| **TB spinning handle** | `TB_core_hinge_I_II_III` (one plate, three samples) | the core hinge: Ø10 core with facets, flat and a tab, the bore, root cones; frees, spins, wobble | 1 h 57 / 38.5 g | the hinge gap: **I → `E_onepiece_hinge_I_gap_0.30`, II → `E_onepiece` (0.40), III → `E_onepiece_hinge_III_gap_0.50`** |

**TB labels** (verified in the STLs): engraved bars on the print-top face of
each sample's lower arm stub, 1.0 mm wide, 7 mm long, 0.6 mm deep, 2.2 mm
apart:

| Mark | Looks like | Radial gap | Bore | Min gap at the facet corners |
|---|---|---|---|---|
| **I** | 1 engraved bar | **0.30 mm** | Ø10.6 | 0.18 |
| **II** | 2 engraved bars | **0.40 mm** (default) | Ø10.8 | 0.28 |
| **III** | 3 engraved bars | **0.50 mm** | Ø11.0 | 0.38 |
