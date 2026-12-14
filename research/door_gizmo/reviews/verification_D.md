# Verification of design D: FEM (CalculiX) and slicing (PrusaSlicer)

> **Note (2026-12-09):** the geometry generator scripts this document names (`build_A/B/C/D/E.py`, `build_D_rev0.py`, the FEM geometry builders `fem_geom.py` / `blade_geom.py`, `cad/scripts/01_import_step.py`, `02_export_parts.py`, `05_export_region.py`, `export_sim_meshes.py`, `make_tests_E.py`) and the `cad/work/` cache were removed from the repo at the user's request. Their outputs (STEP/STL/3MF, JSON, renders) are kept. Backup of every script and of `cad/work/`: `/home/berti/door_gizmo_generators_backup.tar.gz` (outside the repo). Scripts that still read `cad/work/` (the `check_*`, `render_*` and `cad/scripts/03..09` analysis scripts) need it restored from that backup before they can run again.

Written 2026-12-08. **Nothing was printed, fitted or loaded.** Every number
below is a model result [FEM], a hand calculation [C], a slicer estimate
[SL] or a datasheet value [DS]. Door geometry is the original Core One STEP,
unverified on the Core One+ (Gen 2). Inputs: `reviews/design_D.md`,
`cad/D_final/` (unchanged, except that re-running `calc_D.py` rewrote
`out/calc_D.json` with one rounding change, 71.9 to 71.8 g), the red team
(`reviews/redteam_D.md`), the practical review (`reviews/practical_D.md`).

Files:

| What | Where |
|---|---|
| FEM scripts (rerun commands in each header) | `cad/D_final/fem/scripts/`: `fem_geom.py` (STEP from `build_D.py`'s own functions), `femlib.py`, `frd.py`, `run_head.py` / `post_head.py`, `run_mount.py` / `post_mount.py`, `run_bar.py`, `blade_geom.py` / `run_blade.py`, `handcheck.py` |
| CalculiX decks | `cad/D_final/fem/runs/*/*.inp` (result `.frd` files deleted to save space; rerun to get them) |
| Result tables | `cad/D_final/fem/results/*.json`, `cad/D_final/fem/runs/mount_*/mount_results.json` |
| Slicing | `slicer/D_final/`: flat config `coreone_petg_structural_0.20_flat_2.9.7.ini`, `gcode/`, `3mf/`, `ini/`, `slice_report.txt`, `slice_stats.json`, `analysis.json`, scripts `make_ini.py`, `slice_all.py`, `analyze.py`, `make_3mf.py` |

Every heavy subprocess (gmsh, ccx) goes through `research/door_gizmo/safe_run.sh`
(memory-capped cgroup), 6 threads, one solver at a time, models at or below
about 150 000 nodes. An earlier, larger set of runs (up to 1.08 M nodes)
exhausted the PC's memory; those decks were deleted and are not to be
re-run.

---

## 0. Verdicts

| Part | Verdict | Why (details in the sections) |
|---|---|---|
| **D1 mount** | MOUNT_VERDICT | MOUNT_WHY |
| **Steel handle strip (the door's part)** | STRIP_VERDICT | STRIP_WHY |
| **Pane** | PANE_VERDICT | PANE_WHY |
| **D3 head frame** | **change required** | flexure blade roots are sharp re-entrant corners (singular; 3.1..4.1 % strain peak at the stop, growing with refinement) -> fillets; arm-root / spine edge at y 28 is sharp: SF_Z (40 C) 1.9 design pull, 1.1 proof pull (unconverged peak); print orientation and the 63 deg relief chamfer (slicer) |
| **D3 flexure blades (fatigue)** | **change required / unverifiable** | 1.5..1.7 % nominal bending strain at the stop (relative travel 10.5..12 mm), 1.9..2.2 % at an R1 root fillet; no PETG strain-life data at this level; K10 test decides |
| **Fuse seat / interface** | OK (as a structure) | pad reactions match the rigid-head statics within 1 N; spine and block stresses low; pad pressure < 1.3 MPa except at proof (lock screws carry it) |
| **D4 bar** | OK | 2.9 MPa von Mises at the 45 N proof incl. the screw seats; SF_Z (40 C) 5.1 at the rigid screw-seat supports, 12.8 away from them; deflection 0.10 mm |
| **D2 retainer** | not analysed (no load path in the FEM); prints OK | |
| **D5 foot pads** | prints OK; not analysed | |
| **Fit coupons** | print OK | do not test pockets/holes (practical review P2) |

---

## 1. Model assumptions

**Material (PETG, Prusament TDS v1.1 [DS], `facts/robot_and_materials.md` B):**
XY yield 47 MPa, interlayer (Z) 18 MPa, modulus 1.5 GPa (flat; CNC Kitchen's
3-point bend gives 1.9 GPa). Transversely isotropic: E in the layer plane
1500 MPa, E across the layers 1200 MPa (0.8 x), nu 0.38, G in plane
543 MPa, G across 435 MPa. Layer normal: D1 = door z (printed standing on its
z 58 end), D3 = door y (printed on its y 48 face), D4 = bar axis.
Why conservative: the lower moduli give larger deflections; strengths are
the TDS yield values (not the 59 MPa "tuned" figures) with a **0.8 knock-down
for 40..45 C** and **Z strength 18 MPa** (the TDS mean; the TDS scatter is
+-4, so 14 MPa is quoted where it changes a verdict). The layer check is
`z_index = sqrt((max(sigma_n,0)/18)^2 + (tau_interlayer/(0.6*18))^2)`
(interlayer shear allowable 0.6 x Z, as calc_D), SF_Z = 0.8 / z_index.
SF_XY = 0.8 x 47 / von Mises. Stresses are linear-elastic; PETG is
nonlinear above about 2 % strain.

Steel strip: E 200 GPa, nu 0.3 (yield of the real sheet unknown: 180..300 MPa
assumed as in design_D). Pane: E 2400 MPa, nu 0.37 (PC/PMMA, unknown which).

**Loads at the bar centre (-454, 28, 146) in door_link**, weight of the gizmo
added as -4 N in z to every case (conservative: applied at the bar):
design pull +30 N (y), design push -25 N, radial -30 / +30 N (x, minus =
outward), vertical -20 / +20 N (z), proof pull +45, proof push -35 (seat
locked by the two M3 lock screws), and two combinations: pull +30 / radial
-30 / down -20, and push -25 / radial -30 / down -20.

**Solver note.** ccx 2.21 here links only SPOOLES and the iterative
solver. Multithreaded SPOOLES returned corrupted solutions in 2 of 11 linear
steps (3586 MPa at a blade where the neighbouring proof case gave 15 MPa);
single-threaded SPOOLES reproduced the good steps exactly and fixed the bad
ones. All linear results below are single-threaded; the contact and NLGEOM
runs iterate on the true residual.

---

## 2. Head D3 (and the fuse seat from the head side)

Model (`run_head.py`): D3 from `build_D.py` (C3D10, 207 114 nodes: 3.0 mm
global, 0.8 mm in the blades, 1.5 mm at the arm roots). The bar is statically
determinate between its bearings: half the bar force on each stage's bearing
seat (the three crush-rib crests and the lip's washer seat as a rigid body at
the bearing centre); F_z on the lip of the screw head that bears. The bar and
its shoulder screws tie the two stages axially (tension link, 0.2 mm axial
play, 5000 N/mm). The stops are gap elements (10.5 mm) to the tab (-x) and
post (+x). Supports = the seat on D1: u_x = 0 on the two edge pads, u_y =
u_z = 0 on the two cone recesses, 6 x 49.2 N magnet pull on the disc pockets;
proof cases add the two lock screws. Deck A (small displacements) for the
non-radial cases; deck B (NLGEOM) for the radial and combined cases, where
the 10.5 mm travel matters.

### 2.1 Results (single-threaded, coarse mesh; peak = max over the region)

| Case | bar deflection (head, seat fixed) mm | max von Mises, where | SF_XY 40 C | worst layer check, where | SF_Z 40 C |
|---|---|---|---|---|---|
| rest (magnets + weight) | (0.25, -0.13, -0.41) | 4.1 arm root | 9.1 | arm root | 7.0 |
| design pull +30 | (-0.37, **3.90**, -0.41) | 12.6 blade/bridge root (-443, 26, 260) | 3.0 | spine/arm edge (-333, 28, 90): sigma_n 6.0, tau 2.8 | **1.9** |
| design push -25 | (0.77, **-3.49**, -0.41) | 13.0 arm root (-333.5, 28, 201) | 2.9 | spine (-333, 28, 91) | 2.2 |
| vertical down -24 | (1.34, 0.20, -2.48) | 15.9 seat pad edge (-325, 45, 215) | 2.4 (3.5 away from the pad edge) | spine | 2.0 |
| vertical up +16 | (0.90, 0.07, 1.64) | 10.1 pad edge | 3.7 | spine | 3.6 |
| proof pull +45 | (-0.68, **5.87**, -0.42) | 18.7 stage bearing seat; 18.5 blade root | 2.0 | **spine/arm edge (-333, 28, 90): sigma_n 10.1 MPa** | **1.1** |
| proof push -35 | (0.94, -4.68, -0.37) | 15.2 arm root | 2.5 | spine | 1.7 |
| radial out -30 (NLGEOM) | (-13.1, 0.74, -0.61) | 43 blade/stage root corner (-444, 26, 215) | 0.9 | same corner: sigma_n 14 | 0.9 |
| push + radial + down (NLGEOM) | (-12.8, -3.5, -3.7) | 52 blade/stage root corner (-443, 46, 32) | 0.7 | same corner: sigma_n 18 | 0.8 |

Radial out (NLGEOM): both stages reach the stops (10.5 mm); the stops take
6..7 N per corner, the flexures about 17 N in total (design: 14.2 N); the bar
tie carries only **10 N** (3 N in the combination), because the frame lets
the stages follow the blades' parasitic shortening (they move 1.5..1.9 mm
along the blades, at least the free 0.6 d^2/L = 1.44 mm). The tab/bridge
deflect, so the blades' relative travel is **11..12 mm, not 10.5**.

**Where the low SF_Z come from.** (1) The blade/stage and blade/bridge
junctions are sharp re-entrant corners in the CAD (`flex_parts()` fuses
boxes, no fillet). The 3-D values there are mesh-dependent (singular); the
2-D sub-model (2.2) shows the nominal level. (2) The spine/arm edge at y 28,
x -333: the arm's inner face meets the spine with a sharp edge along z (the
R1.5 `ARM_FILLET` rounds only the z edge). sigma_n is the door-y stress,
i.e. across D3's layers. This peak is **not converged**: the planned fine
run (0.6 mm at the arm roots) was too large for the memory rule and was not
re-run; at 1.5 mm elements a sharp edge under-reads the peak, so SF_Z 1.1 at
the proof pull is an upper bound on the true peak's SF. With 14 MPa Z
strength it is 0.9.

### 2.2 Flexure blades at the stop (2-D plane-strain sub-model)

`run_blade.py`: section y = 11 of one stage (stage block, two 1.0 x 46 blades,
bridge), CPE6, plane-strain thickness 22, the stage moved by the travel. Two
root shapes (as CAD: sharp; and an R1.0 fillet). Mesh 0.10 and 0.05 mm in
the blades (h/2 at the roots): **convergence check of the critical spot**.

| Root | Travel / axial | strain 1 mm from the root corners (h 0.10 / 0.05) | peak strain (h 0.10 / 0.05) | stage force |
|---|---|---|---|---|
| sharp | 10.5, linear | 1.365 % / 1.365 % (analytic 3 t d / L^2 = 1.49 %) | 3.1 % / 4.1 % (**singular, grows with refinement**) | 7.5 N |
| R1.0 | 10.5, linear | 1.62 % / 1.62 % | **1.75 % / 1.75 % (converged)** | 8.2 N |
| sharp | 10.5, NLGEOM, stage free along the blades | 1.49 % | 3.5 % | 7.8 N |
| R1.0 | 10.5, NLGEOM, free | 1.79 % | 1.94 % | 8.5 N |
| sharp | **12.0** (relative travel from the head model), NLGEOM, free | **1.72 %** | 4.0 % | 9.0 N |
| R1.0 | 12.0, NLGEOM, free | 2.08 % | **2.25 %** | 9.8 N |
| sharp | 10.5, NLGEOM, stage **held** along the blades (bound if the bar tie were rigid) | 5.9 % | 17 % | 436 N |

The held case is not what happens (head model: the stage moves freely along
the blades, tie 10 N), but it shows why the bar tie must never get stiffer
(e.g. no axial preload of the shoulder screws against the lips).

Fatigue: every stop contact is one cycle of 1.7..2.2 % strain (26..34 MPa at
1.5 GPa; above the 0.8 x 47 x 0.5 = 19 MPa I would accept for repeated
loading of FDM PETG [E]). No PETG strain-life data at 1..2 % was found, so
the life is **unverifiable**; the K10 test (1000 cycles at +-10 mm) is the
evidence. The blade beads run along the blade (slicer: two solid 0.52 mm
beads over the full 46 mm), which is the best case for FDM fatigue.

---

## 3. Bar D4

`run_bar.py`, 134 289 nodes (h 1.5), printed standing (layers across the
bar axis). Simply supported on the bearings (rigid screw seats, pinned at
+-55.6 mm), finger patches 20 x 32 mm, pinch 2 x 62 N.

| Case | von Mises max (at the screw seat) / away | axial stress across the layers | SF_XY / SF_Z 40 C | centre deflection |
|---|---|---|---|---|
| pinch only | 0.1 | 0.09 | > 100 | 0 |
| 30 N across the 16 mm | 1.9 / 0.7 | 1.2 | 19 / 8.2 | 0.066 mm |
| **45 N across** | 2.9 / 1.0 | 1.8 | 13 / **5.5** | 0.099 mm |
| 45 N along the 40 mm | 3.7 / 0.8 | 2.0 | 10 / 5.1 | 0.033 mm |

Verdict OK. Hand check: M = 45 x 111 / 4 = 1250 N mm, sigma = M c / I =
1250 x 8 / 13 650 = 0.73 MPa (FEM 0.7..1.1 away from the seats).

---

## 4. Mount D1, steel strip and pane (contact model)

MOUNT_SECTION

---

## 5. Hand calculation cross-check (`fem/scripts/handcheck.py`, `results/handcheck.json`)

| Quantity | calc_D.py | re-derived | FEM | Agreement |
|---|---|---|---|---|
| pull 30 N: screw / jacks | 66.4 / 25.7 + 10.7 N | 66.4 / 25.7 + 10.7 | PULL_FEM | PULL_AGREE |
| seat pads under F_y (rigid head) | 55 / 240 N (pull 30) | 55.4 / 239.6 | 56.0 / 239.0 (head FEM) | within 1 N |
| seat pads, push 25 | 264 / 31 | 264 / 31 | 270 / 25 | 6 N (head flexibility) |
| flange root, ribs only, push 25 | 115 MPa (t 1.0) | 115 | see 4 | |
| flexure strain / stiffness | 1.5 %, 1.36 N/mm (2 corners) | 1.49 %, 0.678 N/mm per stage | 1.37..1.49 % / 0.72..0.74 N/mm per stage | FEM 0..8 % lower strain (blade roots not fully clamped) |
| **strip free body under the rib push** | not in calc_D ("the tape is in compression") | **the rib force's line of action passes inboard of the leg: the strip pries about its leg tip; the screw must pull the leg down with 0.91 N per N at rib 1 and 2.4 N per N at rib 2** | see 4 | **calc_D is wrong here; agrees with the red team (1.2)** |

---

## 6. Slicing (PrusaSlicer 2.8.1 CLI)

Config: the 2.9.7 bundle (`git show version_2.9.7:resources/profiles/PrusaResearch.ini`)
flattened with `facts/scripts/resolve_ini.py` for **printer "Prusa CORE One
0.4 nozzle", print "0.20mm STRUCTURAL @COREONE 0.4", filament "Prusament
PETG @COREONE"** into one 260-key ini (`binary_gcode = 0`).
2.8.1 silently drops 6 newer keys (`machine_max_junction_deviation`,
`first_layer_infill_speed`, `over_bridge_speed`,
`travel_short_distance_acceleration`, `cooling_slowdown_logic`,
`cooling_perimeter_transition_distance`) and turns
`filament_retract_before_wipe` "20" into "20%". The Core One start G-code
(M862 checks, MBL, purge, M141 S35) evaluates in 2.8.1 without errors; PETG's
minimum chamber temperature is 0, so no M191 wait is emitted.

Per-part settings (all: arachne, 250 C, seam rear, no supports, 0.20 mm):
D1 5 perimeters, gyroid 30 %, top 6 / bottom 5, brim 5 mm, plus 100 %
modifiers on the nut pocket, the seat block and both jack bosses (in the 3MF;
the CLI cannot add modifiers); D3 and D4 4 perimeters, gyroid 30 %, top 6 /
bottom 5 (D3 also at the design's 3 / 15 % for comparison); D2 and D5 100 %;
coupons 3 perimeters, 20 %.

| Part | bbox mm (bed 250 x 220 x 270) | time | PETG g / m | first-layer contact mm2 | overhangs > 50 deg from vertical; bridges | thin walls < 0.8 mm | layers vs load | slicing verdict |
|---|---|---|---|---|---|---|---|---|
| D1 mount (with modifiers) | 106 x 43 x 168, fits | 9 h 41 | 194 / 63.5 | 1206 (+ brim) | only the roofs of round horizontal holes (lock inserts Ø4.2, jack bores Ø5.6/4.6, tether Ø3.2; 218 mm2 in all); two flat bridges: end cap over the spine slot (z 217.5, 8.5 mm span), nut-pocket roof (7.3 mm span) | none (beads < 0.40 mm only at sharp tips, < 300 mm of path) | layers = door xy: plan-section bending (ribs, hook, floor link, outrigger) along the beads; rail bending along z and F_z across | OK, no supports |
| D1 all 100 % (upper bound) | same | 10 h 18 | 219 / 71.6 | | | | | reference |
| D2 retainer | 26 x 40 x 14, fits | 23 min | 10.4 / 3.4 | 985 | none | none | layers parallel to the pane; clamp in compression across them | OK |
| **D3 head** | **155.5 x 241 x 37 as exported: does NOT fit (241 > 220 in Y); fits turned -90 deg about Z (4.5 mm margin per side, no brim)** | 6 h 27 (3 per./15 %: 4 h 48) | 127 / 41.6 (97 g at 3/15) | 5581 | **gripper relief chamfer 63 deg from vertical, from the bed up, 109 mm long, 850 mm2**: the only real overhang of the set | none | layers parallel to door xz: arm bending and blade strain along the beads; **the arms' F_y-bending faces (y 28/48) are top/bottom skins, not perimeters** | change required |
| D4 bar | 29.6 x 40.2 x 100, fits | 2 h 16 | 41.4 / 13.6 | 444 | none; nut-pocket roofs bridge 8.45 mm | none | layers across the bar axis (bar bending across layers, 1.8 MPa at 45 N: OK) | OK |
| D5 foot pad (x2) | 14 x 14 x 2.5 | 2 min | 0.5 | 154 | none | none | | OK |
| coupons (x4) | 34 x 43 x 28 | 38 min each | 12.1 | 573 | none | none | as D1 | OK |

Total about 420 g of PETG and 21 h of printing [SL]; more than design_D's
estimates (149 / 109 / 29 g) because of the extra perimeters and infill.
Auto-support, if switched on, would fill D1's insert holes: print without.
Seams: none on the ribs, hook, sole or floor link (D1: interface block back
corner and jack-boss tops; D4: an R4 edge). D3 turned -90 deg puts the rear
seam on the spine's -x face and the stages' outer faces; at +90 deg it would
land on the seat pads (flat to 0.1 mm required).

Limits: a 2.8.1 slice of 2.9.7 profiles (the 6 dropped keys are speed,
acceleration and cooling; times are approximate); same G-code flavour
(marlin2) and start G-code; the 3MFs were written by script with the full
config embedded (the 2.8.1 CLI's own 3MF export carries no settings) and were
re-sliced by the CLI as a read-back check, but **not opened in the GUI**;
**nothing was printed**.

---

## 7. Required changes (with numbers)

REQUIRED_CHANGES

## 8. Open risks / unverified

OPEN_RISKS
