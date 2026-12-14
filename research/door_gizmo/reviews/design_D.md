> **SUPERSEDED (2026-12-08): replaced by the simpler design E, see [design_E.md](design_E.md).** Kept for the record only; do not build D.

# Design D: the final door gizmo (build document), revision 1

> **Note (2026-12-09):** the geometry generator scripts this document names (`build_A/B/C/D/E.py`, `build_D_rev0.py`, the FEM geometry builders `fem_geom.py` / `blade_geom.py`, `cad/scripts/01_import_step.py`, `02_export_parts.py`, `05_export_region.py`, `export_sim_meshes.py`, `make_tests_E.py`) and the `cad/work/` cache were removed from the repo at the user's request. Their outputs (STEP/STL/3MF, JSON, renders) are kept. Backup of every script and of `cad/work/`: `/home/berti/door_gizmo_generators_backup.tar.gz` (outside the repo). Scripts that still read `cad/work/` (the `check_*`, `render_*` and `cad/scripts/03..09` analysis scripts) need it restored from that backup before they can run again.

Written 2026-12-04, **revision 1 on 2026-12-08** after three reviews:
`redteam_D.md` (verdict BUILD AFTER CHANGES), `practical_D.md`,
`sim_review_D.md` (+ `sim_patch_D.diff`), and the FEM/slicing verifier's
draft `verification_D.md` (state of 2026-12-08 11:09; see "FEM numbers used"
below). **Nothing here has been printed, fitted, loaded or tried on a
printer.** All door geometry is the original Core One STEP
(`facts/door_cad_forensics.md`), **unverified on the Core One+ (Gen 2)**.

Tags: **[S]** STEP; **[CAD]** measured on D's CAD by `check_D.py`; **[C]**
computed by `calc_D.py`; **[RT]** the red team's model
(`reviews/redteam_scripts/push_statics.py`, re-evaluated by `calc_D.py` at the
revised loads); **[FEM]** the verifier's CalculiX results; **[DS]** datasheet
or vendor page; **[F]** fact sheet; **[E]** estimate. Unverified items are
collected in section 14.

## Changes in this revision

| # | Change | Finding that caused it |
|---|---|---|
| C1 | **Push at the strip cut to 16.6 N**: the magnet row moved from y 27 to **y 20.5**, **5 x N42 Ø15 x 8** instead of 6 x N52. Fuse: **pull 48 N, push 16.6 N** at the bar (ratio 2.9). Design push lowered from 25 to **12 N** | red team R1: at the old 37 N push fuse the strip's U-bend reaches 132..162 MPa (t 1.0) / 163..200 (t 0.9) against a 140..300 MPa sheet; ≈ 18 N allowed at SF 1.5 |
| C2 | **The robot must never press the closed door**; a future arm-driven close stops ≈ 5 deg short and lets the magnets finish, or the door is closed by a separate closer (pull-only gizmo) | red team R1 / 1.7 |
| C3 | **Push load path rewritten**: screw and ribs are one coupled joint (the strip is held at its bend side only by the screw head), split by stiffness with the bolt preload; U-bend stress, leg clamp, tape | red team 1.2..1.5 (D rev 0 had "two paths in parallel", screw 43 N; wrong); FEM verifier's hand check agrees (0.91 / 2.4 N per N of rib force) |
| C4 | **Positive rib seat**: two M3 set screws through the jaw at s 19 (opposite rib 2), in heat-set inserts in two jaw bosses (z 110 and 182) | red team R7: friction held the seat only to ΣV 68..181 N |
| C5 | **Fuse calibrated on the bench** (D1 clamped to a board, off the door), never on the door; **no push proof on the user's door** (push is tested on a sacrificial rig, E2) | red team R2 |
| C6 | **"Washer just flattens + 1/8 turn" deleted everywhere** (it gives ≈ 1.3 kN + 1 kN, 14 x the preload). Replaced by the **hanging-weight method** (204 g on the end of a 50 mm leg of a 2 mm hex key = 0.100 N m) or a torque driver; **the 0.1..0.34 N m Wera model is the 7430, not the 7440** (0.3..1.2 N m) | practical P1, red team R3 |
| C7 | **Spring washer moved from under the screw head to under the nut** (inside D1 / D2, in a floating 10 x 8.4 x 1.0 slot; floor 3.0 -> 2.5 mm); the head side carries only the button head | red team R4 (CAD gap to the frame 0.4..0.6 mm), practical P8 |
| C8 | **Tether: a weak link of ≤ 20 N** (a 4 lb / ≈ 18 N monofilament segment) **or no tether** | red team R5: the 1..2 kN cord bypassed the fuse |
| C9 | **Magnet safety** (pacemaker / ICD, pinch, children and pets, electronics) and a **non-magnetic fuse alternative: two printed breakaway pins** (section 6.4) | red team R9 |
| C10 | **Wrong-face grasp prevented**: the bar's narrow ends are now full-round (obround, R 7.9), so closing fingers turn it onto its 16 mm faces; plus a closed-width check (16 ± 2 mm) in the behaviour | red team R10 |
| C11 | **Door droop**: mass budget, a lighter variant (≈ 300 g, not built), and the measurement to do first (gap to the display bar, then a 7-day hanging-weight test) | red team R11, 3 |
| C12 | **Flexure travel vs path error** stated: ±10.5 mm stops (11..12 mm relative travel in the FEM); needs the sim pin fix and a hinge-pose error δ ≤ 4 mm (7.3 mm at 130 deg) | red team 1.6 / 5; FEM 2.1 |
| C13 | Head: **R1 fillets at the blade roots**, **R1 fillet on the arm / spine edge** at y 28, gripper relief **45 deg (5 x 5)** instead of 63 deg, **D3 print STL turned −90 deg about Z** (241 mm along X) | FEM verifier 2.1 / 2.2 and slicing table |
| C14 | Pocket and hole sizes: magnet / disc pockets **15.5 CAD** (8.2 deep); M4 insert hole **5.8**; bar nut pocket **4.4** deep for a **DIN 934 M5** (m 4.0); shrink rule applied to XY features only; shoulder screw bought **by dimensions** (Ø6 f9 x 16, M5 x 9.5, head 10 x 4.5; **not ISO 7379**, which pairs M5 with Ø6.5); steel discs 15 x 2 | practical P3..P7 |
| C15 | New printables in `out/print/`: **full-length gauge** (168 mm), **feature coupon** (pockets, inserts, cone/recess, bearing seat, nut pockets), **handle profile card**, 2-D coupon ladder A..D (rib and jaw), two fuse pins | practical 3.1..3.2 |
| C16 | Install: **door open 60..90 deg and propped**, **D2 before D1**, a **plasticine / dye contact test** of the anchor stack in the frame recess before printing D1, seating with the jaw set screws (no third hand); the glued handle needs no washer on the head side either (C7) | practical 4.1..4.3, red team 4 |
| C17 | Proof and calibration use **dead weights over a pulley** (30 s holds) and a 0..5 / 0..10 kg spring scale; BOM with sources and prices | practical 5, 1 |
| C18 | Swing target **130 deg** for the first real runs (3.6 mm gripper-to-door at 135 deg on the CAD, 2 mm in the sim boxes) | sim review 3 |

**FEM numbers used.** From `verification_D.md` (draft 11:09): head D3 (2.1),
blade sub-model (2.2), bar D4 (3), seat pad reactions and the hand-check of
the strip free body (5), slicing (6). **Its mount / strip / pane contact
section (4) had not landed when this revision was written**; the push path in
section 5 therefore uses the red team's model [RT], to be replaced by the FEM
values when they arrive.

Files (`research/door_gizmo/cad/D_final/`):

| File | What |
|---|---|
| `build_D.py` | parametric FreeCAD build (`freecad.cmd build_D.py`, ≈ 10 s; always run through `research/door_gizmo/safe_run.sh`). Override with `D_PARAMS='{"FLANGE_DEG": 44.3, "STACK_DY": -1.0, "OUT_SUB": "out_glued"}'` |
| `check_D.py` | clash, gaps, swing, gripper, lateral install, Monte-Carlo (`D_MC=N`; `D_SKIP_FRAME_SWING=1` skips the frame swing; `D_SKIP_SWING=1` gives a 1 min smoke run). Results `out/check_D.txt`, `out/check_D.json` |
| `calc_D.py` | hand calculations incl. the red team's push model (`python3 -I calc_D.py`). Results `out/calc_D.txt`, `out/calc_D.json` |
| `render_D.py` | Blender renders (`blender -b --python render_D.py`) -> `out/img/*.png` |
| `out/print/` | every printed part, gauge and coupon in print orientation (STEP + STL) |
| `work/` | rev 0 copies (`build_D_rev0.py`, `design_D_rev0.md`) and run logs |

![oblique](../cad/D_final/out/img/D_oblique_outer.png)

## 0. The design in one page

* **Mount D1 (PETG)**: a 168 mm clip rail (door z 58..226) on the handle's
  flange: wedge in the V with two bearing ribs (R 1.5, s 12 and 19), C-hook
  (jaw + bridge round the tip), **two jaw set screws** that pinch the flange
  against rib 2, sole on the pane (x −352..−338), a 4.5 mm floor link under the
  head, the interface block with the **magnetic seat**, and an outrigger with
  two M4 foot jacks 90 mm inboard of the anchor.
* **Anchor**: ISO 7380 M3x12 button head from inside through the existing
  Ø3.2 hole (x −344.9, z 131.5), head directly on the strip's leg, into a
  DIN 562 nut that floats ±0.8 mm in x on a **DIN 6796 spring washer under
  the nut**. **D2** (A's A2) takes the lower slot (z −106.93) the same way.
  **0.10 N m**.
* **Head D3 + bar D4** (C's compliant head): obround bar 40 x 16 x 100 on
  2 x MR126ZZ and Ø6 x 16 M5 shoulder screws; flexure stages ±10.5 mm,
  ≈ 1.4 N/mm; bar centre **(−454, 28, 146)**.
* **Fuse**: the head tips off the seat at **48 N pull / 16.6 N push** at the
  bar (5 x N42 Ø15 x 8 at y 20.5 against 5 steel discs 15 x 2; ≈ 2 Kapton
  layers of shim), calibrated on the bench. Non-magnetic option: two printed
  breakaway pins (6.4).
* **Rules for the robot**: never press the closed door; swing to 130 deg; check
  the closed gripper width (16 ± 2 mm) after every grasp.
* **Mass** ≈ **395 g** (head 174 g); the door goes from 0.76 to ≈ 1.15 kg
  [C]. A lighter variant (≈ 300 g) is listed in 9.3.

## 1. Concept, re-checked

### 1.1 The load paths (revised)

* **Pull (+y)**, unchanged and sound (red team agrees): the M3 holds the
  outboard end down, the jacks press the pane 89.9 mm inboard. At the 30 N
  design pull: screw **66 N**, jacks 26 / 11 N; pane at the hole **6.3 MPa**,
  pane bending between screw and jacks **8.7..14.5 MPa** (width 250..150 mm)
  [C]. Proof 45 N: 100 N, 9.5 MPa, 13..22 MPa.
* **Push (−y)**: the mount pivots on its outboard sole edge (x −352). The
  ribs push the flange outwards; the strip is a free body that the pane holds
  only by contact, and the ribs' lines of action pass **inboard of the leg tip**
  (x −334.6 / −324.7 at y 2), so the strip pries about its leg tip and **the
  screw head must hold the leg down with 0.85..0.91 N per N of rib 1 force and
  2.35..2.4 N per N of rib 2 force** [RT, FEM hand check]. Screw and ribs are one
  coupled joint whose split depends on the bolt preload. Revision 0's "ribs
  in parallel, screw 43 N, tape in compression" was wrong.
  With the push now capped at **16.6 N** (fuse) and designed at **12 N**:

| Push at the bar | Case [RT] | rib forces V1 / V2 | bolt | screw head on the leg | leg clamp left (of 167) | strip peak (U-bend, x 1.14..1.4), t 1.0 / 0.9 / 0.8 | SF vs 140 MPa at t 0.9 | pane line couple (w 168 / 60 mm) |
|---|---|---|---|---|---|---|---|---|
| 12 N design | screwed, ribs seated | 35 / 18 N | 189 N | 73 N | 116 N | 43..53 / 53..66 / 68..83 MPa | 2.1 | 4.9 / 13.6 MPa |
| 12 N | glued (foam in the clamp) | 36 / 16 | 230 | 69 | 161 | 42..52 / 52..64 / 66..81 | 2.2 | |
| **16.6 N fuse** | screwed, ribs seated | 48 / 25 | 197 | 100 | 97 | **59..73 / 73..90 / 93..114** | **1.56** | 6.7 / 18.8 |
| 16.6 N | rib 1 gap 0.09 (MC median) | 0 / 47 | 201 | 110 | 91 | 48..59 / 59..73 / 75..92 | 1.9 | |
| 16.6 N | preload relaxed to 120 N | 48 / 25 | 150 | 100 | **50** | as above | 1.56 | |
| (old) 37 N fuse | screwed, ribs seated | 107 / 57 | 241 | 224 | **17** | 132..162 / 163..200 / 207..254 | **0.70** | 15 / 42 |

  So at the new fuse the strip keeps SF ≥ 1.5 on a 140 MPa sheet **if the bare
  steel is ≥ 0.9 mm** (K3); the leg stays clamped (no lifting at the bend side,
  so the tape on a glued door is not peeled); the pane's line couple stays
  below PMMA's ≈ 20 MPa short-term craze level even if the moment spreads over
  only 60 mm. Nothing slips at μ 0.3 below 16.6 N, and the jaw set screws now
  hold the seat positively (C4). **These are hand-model numbers; the FEM
  verifier's contact model is to replace them** (section 14).
* **Radial F_x ±30 N**: flexure stops (≈ 14..17 N at the stop [C, FEM]), then
  the seat (pull-off 225 N), friction, the jaw / ribs and the screw shank;
  pane in-plane bearing ≤ 3.3 MPa at 30 N. **Not fused.**
* **F_z ±20 N + weight**: cones and friction at the seat (it tips at 122 N),
  screw shank 2.7 MPa, rail-end couple ≈ 27 N. **Not fused**: a person leaning
  100 N on the bar puts ≈ 50 N into each rail end (red team 1.6). The jaw and
  rib ends are square at z 58 / 226 today; **R12 (round them) is open** (14).

### 1.2 What D keeps from A, B and C

| From | Kept | Changed in D (rev 0 + rev 1) |
|---|---|---|
| A | M3 anchor through the existing hole, square nut captive in a wedge, A2 at the slot, PETG | no suction cup; nut floats ±0.8 in x; wedge face 1.0 below the flange with seated ribs; spring washer under the nut (C7) |
| B | rail on the flange, C-hook, ribs, bridge, adjustable jacks, z_c 146, print standing | no heel or cap (they block the lateral install); set screws now pinch the flange opposite rib 2 (a cousin of B's shoe, C4) |
| C | the compliant head, MR126ZZ, shoulder screws, y_c 28 | spine at x_I −325, y 11..48; magnetic seat; R1 fillets; 45 deg relief; obround bar |

### 1.3 Installation: lateral, along the flange (unchanged)

Everything that touches the flange is parallel to it (ribs, wedge face, jaw:
lines of constant n; the bridge beyond the tip; the jaw bosses outside the
jaw), so a translation along −u never changes a gap and the sole lands last.
`check_D.py` section 5 slides D1 with the taped nut, the spring washer and the
retracted set screws from 30 mm away: no overlap, never closer than 0.150 mm
(the rib clearance) [CAD]. It needs ≈ 40 mm free in front of the free edge and
no overhead space (the top-slide alternative of A / B needs ≈ 230 mm above the
door or the door off its hinges).

### 1.4 z_c = 146 (unchanged)

Centred on the rail (line load uniform instead of 2 x at the top end), head
top z 266.5 inside the printer's outline (z 274.8 [S]) instead of 21 mm above
it at z_c 175, and a 14.5 mm instead of 43.5 mm lever to the anchor in z.
Sim: `HANDLE_GRIP_Z` 0.175 -> 0.146 (`sim_changes.md`).

## 2. Geometry and dimension table

Door_link frame, mm, door closed. Flange coordinates: bend centre B
(−353.603, 4.0), s along the flange (tip s 24.5), n out of the outer face
(inner face n 2, outer n 3) [S]. **Printed size rule (C14):** XY holes come
out ≈ 0.25 mm small in the direction(s) lying in the layer plane; sizes set by
print height (layer count) do not shrink; outside features grow
0.05..0.1 mm per face. "Print axis" says which applies.

### 2.1 D1 mount (printed standing on z 58; layers = door xy)

| Feature | Nominal (CAD) | Tol. | Printed target | Fit / purpose |
|---|---|---|---|---|
| rail | z 58..226 | ±0.2 | | spans screw and seat |
| sole contact | y 5.000, x −352..−338 | flat 0.1 | flat 0.15 | push pivot at x −352 |
| sole relief | y 6.0, x −337..−314.3 | ±0.2 | | |
| wedge face | n 1.0 | ±0.15 | gap 0.85..1.15 | never touches |
| ribs 1 / 2 | R 1.5 at s 12 / 19, crest n = 2 − C_RIB, **C_RIB 0.15** (ladder −0.10..+0.30) | ±0.15 | seated by the set screws | push path |
| jaw | n 3.4..5.2, s 15..24.5 (C_JAW 0.40; ladder 0.40..0.70) | ±0.15 | gap 0.25..0.55 | retention, +x stop |
| **jaw bosses (new)** | s 15.5..22.5, n up to 11.2, z 110 ± 6 and 182 ± 6, 45 deg underside | | | M3 insert Ø4.2 x 6.7 along −n at s 19, then Ø3.4 to the flange |
| bridge | s 25.1, clipped at y 26.5 | ±0.15 | gap 0.45..0.75 | lateral-slide stop |
| floor link | x −333.5..−325, y 6.0..10.5 | ±0.1 | | 0.5 under the spine [CAD 0.500] |
| seat pads | x −325.0, **y 10.5..12.5** and **45..48**, z 76..216 | flat 0.05 | flat 0.1 | tipping edges y 11 (push) / y 48 (pull) |
| seat relief | 0.30 deep | ±0.05 | | magnet air gap |
| **magnet pockets** | 5 x **Ø15.5** teardrop (tip +z), **8.2** deep, **y 20.5**, z 146 + (−56, −28, 0, 28, 56) | XY | Ø15.2 across / 15.45 up | N42 Ø15 x 8 glued flush (0..−0.1) |
| cones | Ø6.0 base, 90 deg, 2.0 proud, **(y 38, z 186) and (y 38, z 106)** | ±0.1 | | radial clearance 0.05..0.1 printed (practical) [CAD 0.194 nominal] |
| pin / lock inserts | Ø4.2 x 6.7 at **(y 15, z 132)** and **(y 44, z 160)** | XY | Ø3.95 | M3 inserts (proof lock) or the printed fuse pins' tails |
| anchor slot / spring slot / nut pocket | Ø3.6 x 5.0 slot through y 4..7.5; **spring slot 10.0 x 8.4 x 1.0 (y 7.5..8.5)**; nut pocket **7.3 (x) x 5.75 (z)**, y 8.5..16.5, open to the wedge face | XY in x only | slot 3.6 (z, height) x 4.75; pocket 7.05 x 5.75 | nut floats ±0.78 in x, ≈ 0.25 play in z; cannot turn |
| floor under the spring | **2.5** (y 5..7.5) | | 12..13 layers | |
| jack inserts | **Ø5.8** (C14) x 8 from y 25.5, Ø4.6 below | XY | Ø5.55 | M4 x 8.1 inserts |
| outrigger | y 9.5..14.5, 3 diamond windows | | | |

### 2.2 D2, D3, D4, D5, fuse pins

| Part / feature | Nominal | Printed target | Note |
|---|---|---|---|
| D2 | A's A2; face 1.9 below the flange; same anchor cavity as D1 (2.5 floor, spring slot, floating nut) | | [CAD 1.900 to the strip] |
| D3 spine | x −333..−325, y 11..48, z 76..216 | flat 0.1 on the seat face | relief **5 x 5 at 45 deg** (C13) |
| D3 disc pockets | 5 x **Ø15.5 x 2.0**, plain round, y 20.5 | Ø15.25 | discs 15 x 2 glued flush |
| D3 pin holes | **Ø4.6** through + Ø7.6 x 3.3 counterbore on the −x face, at the pin positions | Ø4.35 / 7.35 | M3 lock screws (proof) or fuse pins |
| D3 blade roots | 1.0 x 22 x 46 blades, **R1.0 fillets** at both ends | blade 0.95..1.10 | FEM: peak strain 1.75 % (R1) vs singular when sharp |
| D3 arm / spine edge (y 28, x −333) | **R1.0 fillet** along z | | FEM SF_Z 1.1 at proof pull with the sharp edge; re-check pending |
| D3 bearing pocket | Ø12.40 + 3 crush ribs Ø12.10 | 12.15 / 11.85 | MR126ZZ |
| D4 bar | 40 x 16 x 100, **ends R 7.9 (obround)**, 1.5 x 45 deg end chamfers | | flat grip faces 24 x 100 |
| D4 shoulder hole / thread hole / nut pocket | Ø6.40 / Ø5.60 / 8.45 AF x **4.4** | 6.15 / 5.35 / 8.2 | DIN 934 M5 (m 4.0) |
| D5 foot pad | Ø14 x 2.5, Ø3.6 x 3 bore | | 100 % infill |
| fuse pin, pull / push (option 6.4) | head Ø7 x 2.5, shank Ø4.0, neck **Ø3.60 / Ø2.15** x 1.5, tail Ø4.0 x 6.2; printed **standing** | neck ±0.1 | calibrate by breaking samples |

## 3. Bill of materials (rev 1; prices from `practical_D.md`, check before ordering)

| Qty | Part | Exact spec | Sources (examples) | Price seen | Note |
|---|---|---|---|---|---|
| 2 (+2) | Button-head screw | ISO 7380-1 M3x12, hex 2 (head Ø5.7 x 1.65) | [RS PRO 100](https://ie.rs-online.com/web/p/socket-screws/4839565), [Aspen 10.9](https://www.aspenfasteners.com/m3-0-5-x-12mm-iso-7380-1-metric-button-head-hex-socket-cap-screws-class-10-9-steel-plain/) | EUR 17.58 / 100 | not ISO 7380-2 (flanged) |
| 2 (+2) | Conical spring washer, **under the nut** | DIN 6796 M3 (3.2 x 7 x 0.6, h 0.85; flat ≈ 1.3 kN) | [norelem](https://norelem.es/en/Product-overview/Flexible-standard-component-system/07000/Nuts-screws-washers-securing-elements/Conical-spring-washers-DIN-6796/p/agid.18394), Würth, McMaster | ≈ EUR 0.15 each | a softer disc spring (OD ≤ 8, ID 3.2, flat 200..400 N, DIN 2093 type) holds preload through creep better [? pick by the vendor's load table]; the slot takes OD ≤ 8 |
| 2 (+2) | Square nut | **DIN 562** M3, s 5.5, m 1.8 (not DIN 557) | [Fabory](https://www.fabory.com/en/square-thin-nut%2c-large-pack-din-562-steel-zinc-plated-11h-large-pack-m3/p/24770030001), Aspen, McMaster | EUR 3..8 / 100 [E] | measure m = 1.8 |
| 5 (+1) | Disc magnet | **N42 Ø15 x 8**, axial, Ni | [first4magnets 15x8 N42](https://www.first4magnets.com/product/15mm-dia-x-8mm-thick-n42-neodymium-magnet-69kg-pull-19749), supermagnete S-15-08-N (60.8 N [DS]) | GBP 9.73 (pack [?]) | N52 15 x 8 not found; N42 is rated to 80 C |
| 5 | Steel disc | Ø15 x 2 (or 3), low-carbon, magnetic | cut from Ø15 S235 / 1018 bar; [first4magnets 15 x 2 disc](https://www.first4magnets.com/product/15mm-dia-x-2mm-thick-x-42mm-c-sink-nickel-plated-mild-steel-disc-20455) (has a hole) | EUR 5..15 [E] | **not stainless**; lap flat to 0.05 |
| 2 | Ball bearing | MR126ZZ 6 x 12 x 4 (shielded, not flanged MF126) | [AndyMark](https://www.andymark.com:443/products/6-mm-round-id-shielded-bearing), [Lily 10-pack](https://www.lily-bearing.com/products/mr126zz/) | USD 1..4.40 | |
| 2 | Shoulder screw | **by dimensions**: shoulder Ø6 f9 x 16, M5 x 9.5 thread, head Ø10 x 4.5, hex 3 (**not "ISO 7379"**: that pairs M5 with Ø6.5) | [Zoro Select M5 / 16 / 9.5](https://www.zoro.com/zoro-select-shoulder-screw-m5-080-thr-sz-95-mm-thr-lg-16-mm-shoulder-lg-alloy-steel-5-pk-m071110600016/i/G2958952/), Misumi MSB6-16, McMaster | USD 4..10 [E] | measure the shoulder: 5.97..5.99 |
| 2 | Hex nut | **DIN 934 M5** (m 4.0) | any | | ISO 4032 (m 4.4..4.7) does not fit the 4.4 pocket reliably |
| 2 | Washer | DIN 433 6.4 x 11 x 1.6, steel | any | | |
| 2 | Heat-set insert M4 x 8.1 | for the jacks, Ø5.8 CAD hole | [Prusa / CNC Kitchen M4, 50 pcs](https://www.prusa3d.com/en/product/heat-set-inserts-m4-standard-50-pcs/) | USD 11.99 / 50 | |
| 4 | Heat-set insert M3 x 5.7 | 2 seat set screws, 2 proof locks | CNC Kitchen via Prusa, Ruthex RX-M3x5.7 | USD 10.99 / 100 | |
| 2 | Set screw, seat | **ISO 4026 M3x8, flat point**, A2 | any | | |
| 2 | Set screw, jacks | ISO 4026 M4x16 flat point (M4x20 if it does not reach) | any | EUR 2..3 / 20 | |
| 2 | Socket screw | ISO 4762 M3x16 (proof lock only) | any | | |
| 1 | Weak link + cord | 4 lb (≈ 18 N) nylon monofilament, 100 mm, tied between the head and a 1.5 mm cord loop | fishing shop | | or no tether |
| — | Kapton 0.065 (measure 10 layers), 2-part epoxy, Loctite 243, PTFE grease, felt dots 1 mm, plasticine | | | EUR 20..40 | |
| — | PETG ≈ 0.6 kg incl. gauges, coupons and a reprint | Prusament PETG | Prusa | EUR 25..30 / kg | |
| tools | 2 mm hex key (long leg ≈ 50 mm) + a 204 g weight on a string, **or** Wera **7430** (0.1..0.34 N m) [web, practical]; feelers, calipers + depth rod, straightedge, 0..5 / 0..10 kg spring scale (peak hold), clamp pulley, 2 kg / 5 L dead weights, glasses | | [Wera 7400 series](https://www.wera.de/en/tools/series-7400-kraftform-adjustable-torque-screwdrivers-01-30-nm-with-rapidaptor-quick-release-chuck) | Wera EUR 100..150 [E] | |

Hardware total ≈ EUR 70..130 plus EUR 20..40 of consumables [practical].

## 4. Print list

Base `0.20mm STRUCTURAL @COREONE 0.4`, `Prusament PETG @COREONE`, 250 C. The
verifier sliced rev 0 (PrusaSlicer 2.8.1 with flattened 2.9.7 profiles, not
printed) [SL]: D1 194 g / 9 h 41 (5 perimeters, 30 % gyroid, 100 % modifiers),
D3 127 g / 6 h 27 (4 per., 30 %; 97 g at 3 per. 15 %), D4 41 g / 2 h 16,
total ≈ 420 g and 21 h. Rev 1 changes them little (magnet pockets, bosses).

| Part (`out/print/`) | Qty | Orientation | Settings |
|---|---|---|---|
| `D1_mount_print` | 1 | standing on z 58 | 5 perimeters, 20..30 % gyroid, 100 % modifiers (nut cavity, seat block, jack bosses, jaw bosses); brim **outer only**; wipe on retract, avoid crossing perimeters; clean the jaw slot of strings; file the slot's ends |
| `D2_retainer_print` | 1 | on its sole | 100 %; **print first**, it is the anchor rehearsal |
| `D3_head_frame_print` | 1 | on its front face, **241 mm along X** (rev 1 rotation; 4.5 mm margin, no brim, mouse ears) | 3..4 perimeters, 15 %, 100 % round stages, arm roots, seat |
| `D4_bar_print` | 1 | standing | 3 perimeters, 15 %; no grease on the grip faces |
| `D5_footpad_print` | 2 | flat | 100 % |
| `gauge_long_168_print` | 1 | standing | 2 perimeters, 10 % (≈ 50 g, 3..4 h): bow / twist / full-length slide |
| `coupon_A..D_print` | 4 | standing | 3 perimeters; ladder (rib, jaw) = (−0.10, 0.40), (0, 0.40), (0.15, 0.55), (0.30, 0.70) |
| `feature_coupon_print` | 2 | standing (holes horizontal, as in D1) | 4 perimeters; magnet pockets 15.2..15.5, M3 inserts 4.0 / 4.2 / 4.3, M4 inserts 5.6 / 5.8 / 6.0, DIN 562 pocket, cone on the back + recess on the front (mate the two copies), MR126 seat, M5 hex pockets 4.2 / 4.4 |
| `profile_card_print` | 1 | flat | 1:1 plan: pane, strip at 45 deg, lines at 43 / 47 deg, ticks at 3 / 8.7 / 15 mm (V gaps 3.2 / 9.4 / 15.6) |
| `fuse_pin_pull/push_print` | 6 + 6 (option 6.4) | **standing** | 100 %, same spool and settings as the batch you keep |

**Material.** PETG for every structural part; **PLA only for the coupons, gauge
and card** (geometry checks lasting minutes). Not PLA elsewhere: HDT ≈ 55 C
against a 35..45 C pane and a 55 C chamber (creep under the anchor preload and
the ≈ 225 N magnet pull on the pads), brittle fatigue of the flexure blades at
1.75..2.25 % strain per stop contact [FEM], brittle in a slam.

## 5. Strength summary [C, RT, FEM]

Design: pull +30, **push −12 (rev 1)**, F_x ±30, F_z ±20 + weight; proof:
**pull +45 only** (push is tested on the sacrificial rig, E2). PETG XY 47,
Z 18 MPa [DS]; "40 C" = x 0.8.

| Element | Value | SF (40 C) | Source |
|---|---|---|---|
| D1 floor link, push 12 / 16.6 N | 2.7 / 3.7 MPa | 14 / 10 | [C] |
| D1 outrigger waist, pull 30 / 45 N | 5.0 / 7.5 MPa | 7.5 / 5.0 | [C] |
| D1 nut floor (2.5 mm) punching, pull 45 / push 16.6 | 1.0 / 2.3 MPa | 8.8 / 3.7 | [C, RT bolt force] |
| D3 head, design pull 30 N: max von Mises / worst layer check | 12.6 MPa (blade/bridge root) / spine-arm edge SF_Z 1.9 | 3.0 / 1.9 | [FEM, sharp edge] |
| D3 head, proof pull 45 N | 18.7 MPa; **spine-arm edge SF_Z 1.1** (unconverged, sharp edge) -> **R1 fillet added** (C13), not re-run | 2.0 / 1.1 -> re-check | [FEM] |
| D3 radial −30 N (NLGEOM, stops reached) | 43 MPa at the sharp blade-root corner (singular) -> R1 fillets | 0.9 (sharp) | [FEM] |
| D3 blades at the stop | 1.75 % (R1, 10.5 mm) .. 2.25 % (R1, 12 mm relative travel) | fatigue unverified (K10) | [FEM 2-D] |
| D4 bar, 45 N | 2.9 MPa max | SF_Z 5.1..5.5 | [FEM] OK |
| seat pads, F_y 30 N | 56 / 239 N (rigid statics 55 / 240) | | [FEM] |
| anchor screw (8.8 M3, 3 kN) | ≤ 201 N (push 16.6) / 106 N (pull fuse) | > 15 | [RT, C] |
| pane at the hole, pull 30 / 45 / 48 N | 6.3 / 9.5 / 10.1 MPa | | [C] |
| pane line couple, push 16.6 N | 6.7..18.8 MPa | PMMA marginal at w 60 | [RT] |
| **strip U-bend peak, push 16.6 N** | **59..73 (t 1.0) / 73..90 (t 0.9) / 93..114 (t 0.8) MPa** | **1.9 / 1.56 / 1.23 vs 140 MPa** | [RT] |

## 6. The fuse

### 6.1 Magnetic seat (default)

The head touches D1 only at the edge pads (tipping edges **y 11** and **y 48**)
and two cones. Five N42 Ø15 x 8 magnets in D1 at **y 20.5** pull five steel
discs 15 x 2 in the spine across the 0.3 mm relief plus shims. A bar force F
makes a moment 129 F about the seat:

* pull tips about y 48: 129 F = ΣF_m (48 − 20.5) -> **F_pull = 48 N** with ΣF_m = **225 N**;
* push tips about y 11: 129 F = ΣF_m (20.5 − 11) -> **F_push = 16.6 N**;
* ratio 2.9, fixed by the row's position; the level is set by the gap.

Magnet model (`loads.py` block model, equal-area square, K 0.844 fitted to
S-15-08-N = 60.8 N; it gives 36.1 N for S-15-03-N52N, vendor 37 N [DS]):
5 x N42 Ø15 x 8 = 304 / 244 / 227 / 213 / 200 N at 0.03 / 0.3 / 0.4 / 0.5 /
0.6 mm. **Target gap 0.41 mm = ≈ 0.11 mm of shim** (2 Kapton layers on both
pads); one layer changes the pull release by ≈ 1.9 N (4 %). The model is
±15 %, so **6 pockets are not needed: if the 5 magnets are too weak at zero
shim (< 48 N pull), reprint the seat block with a 0.2 mm relief instead of
0.3** (red team 2.2: shims can only lower the force).

| Check | Value [C] |
|---|---|
| releases | pull **48 N** (window 40..60), push **16.6 N** (target ≤ 15..18) |
| with F_x −30 N at the same time | pull 41.6, push 14.4 |
| F_x pull-off / F_z release | 225 N / 122 N (not fused, 1.1) |
| sag / rattle | weight moment 111 x below the holding moment; cones held by ≥ 45 N friction: none |
| slam (head deceleration for a push release) | ≈ 143 m/s² (rev 0: 314): **a brisk hand close now pops the head** (free edge ≈ 0.4..0.7 m/s over a 2..5 mm stop); close the door by hand at the pane, gently; this is the price of protecting the strip |
| after release | the head stays in the gripper or hangs on its ≤ 20 N weak link; re-seat by the **bar only** |

### 6.2 Calibration (on the bench, never on the door)

1. **Before installing D1**: clamp D1 to a board on its sole and outrigger
   (two clamps; the anchor screw into a scrap nut through a hole in the board
   holds the wedge end), with the board vertical as the door would be.
2. Seat the head (start with 2 Kapton layers on both pads). Lock screws out.
3. **Pull**: cord loop round the bar at mid-height, over a pulley, **dead
   weight** added in 0.5 kg steps (a water bottle on a kitchen scale), or a
   0..5 / 0..10 kg spring scale with peak hold pulled slowly (≈ 2 s) and
   straight. Three releases. Target **48 ± 5 N (4.4..5.4 kg)**.
4. **Push**: the same, cord led the other way. Target **16.6 ± 2 N
   (1.5..1.9 kg)**. The ratio pull/push must be 2.9 ± 15 %; if not, clean the
   pads and cones, do not shim one side.
5. Record shims and readings on a label on D1. Re-check on the bench only
   (remove D1, section 7.4) after any repair.

### 6.3 Magnet safety (read before buying)

* **Pacemaker / ICD**: rev 1's 5 x N42 (≈ 7.3 A m², 25 % less than rev 0's
  6 x N52 [E, moment ∝ Br]) make ≈ 0.4 mT at 16 cm and ≈ 0.8 mT at 12 cm
  [RT scaled]; ≈ 1 mT can switch an implant into magnet mode (keep ≥ 15 cm). **A person with a pacemaker or ICD must
  not assemble the seat, handle the loose magnets, or lean over the open door
  near the gizmo. If such a person uses this printer, build the printed fuse
  (6.4) instead.** Put a warning label on D1.
* **Pinch**: one magnet pulls ≈ 61 N on contact; two loose magnets snap
  together harder and chip their coating. Wear glasses; glue them one at a
  time; re-seat the head holding the bar only (≈ 200 N closes the seam).
* **Children and pets**: count the magnets; swallowed magnets perforate the
  bowel.
* **Electronics**: ≈ 0.2..0.4 mT at the filament sensor, a few mT at the
  Nextruder only if it parks within 6 cm of the front-right corner [RT]. Test
  E7 (sensor readings with the magnets taped on a card) before building.
* **Debris**: the open seat collects steel chips; keep the head on, wipe with
  tape monthly.

### 6.4 Non-magnetic alternative: printed breakaway pins

No magnets, no discs. Two printed PETG pins (`fuse_pin_pull_neck3.60`,
`fuse_pin_push_neck2.15`) pass through the spine's Ø4.6 holes and are glued
(CA) by their Ø4.0 tails into the D1 holes Ø4.2 at **(y 15, z 132)** (pull)
and **(y 44, z 160)** (push). Their necks sit at the seat seam. When the head
tips about y 48 (pull) the y 15 pin is pulled apart; about y 11 (push), the
y 44 pin:

| Pin | Arm to the tipping edge | Pin tension at release | Neck (printed standing: layer adhesion) | Release with Z 14..22 MPa |
|---|---|---|---|---|
| pull (y 15) | 33 mm | 188 N at 48 N | Ø3.60 (10.2 mm²) | 36.5..57 N |
| push (y 44) | 33 mm | 65 N at 16.6 N | Ø2.15 (3.6 mm²) | 13..20 N |

* **Calibration (bench, destructive):** print 6 of each from the same spool,
  settings and printer; fit pairs in the bench-clamped D1 (6.2 step 1); break 3
  pull and 3 push pins with the dead-weight method. Accept the batch if all
  three lie in 43..53 N / 15..18.5 N; otherwise change the neck by ±0.1 mm
  (≈ ±6 % force) and repeat. Keep the remaining pins as spares.
* One-time: replace both pins after any release. Scatter ±20 % [E]; creep of
  the pins under the head's weight (≈ 1 MPa) is small.
* The magnetic seat is the default because it is calibrated non-destructively
  and re-seats; the pins are for users who cannot use magnets.

## 7. Installation and removal

**Torque rule (C6):** the anchor M3 runs into a steel nut on a plastic stack
(2.5 mm PETG floor, the pane, foam on a glued door). **0.10 N m**: put the
short leg of a 2 mm hex key in the screw, hold the 50 mm long leg horizontal,
hang **204 g** (a 200 ml water bottle on a string) from its end: 9.81 x 0.204 x
0.050 = 0.100 N m; tighten by hand until the key stays horizontal under the
weight (±20 %). Or a Wera **7430** (0.1..0.34 N m). **Never above 0.15 N m.**
Brass inserts: 0.3 N m. Shoulder screws (metal nut): 1.2 N m + Loctite 243.
Seat set screws: until they touch the flange, then **1/8 turn**. Jacks: touch +
1/4 turn.

### 7.1 Before the first install

1. Measure (section 9), **E10 contact test** and **E6 droop test** (9.3).
2. Print D2, the profile card, the feature coupon (x 2), coupons A..D and the
   long gauge; fit them (section 8); set `FLANGE_DEG`, `STACK_DY` (0 screwed,
   −1.0 glued), `C_RIB`, `C_JAW`, pocket sizes; rebuild and print the parts.
3. Inserts first (245 C, flush): 2 x M4 (jacks), 2 x M3 (seat set screws), 2 x M3
   (locks / pin holes, magnetic version only). Then magnets in D1 and discs in
   D3 (epoxy, one at a time, flush 0..−0.1). Never heat D1 / D3 after gluing.
4. Head assembly (C 10), DIN 934 nuts, 1.2 N m. Check spin < 3 mN m.
5. **Bench calibration of the fuse** (6.2).
6. In D1 and D2: spring washer into the slot (concave side up, towards the
   nut), nut on it, Kapton strip over the pocket; set screws retracted
   (tips 0.6 mm inside the jaw), jacks retracted.

### 7.2 Screw-mounted handle (Prusa's plate)

1. Printer cold, unplugged; **door open 60..90 deg and propped** (book or
   clamp; with the gizmo it carries ≈ 1.3 N m about the hinge); work over a
   towel; the arm powered off and parked away.
2. Remove the **lower** Prusa M3x8rT (T10); loosen the upper one two turns;
   slide the plate out of the V towards the hinge; keep plate and screws in a
   bag.
3. **D2 first**: into the V at the lower slot; M3x12 from inside (head on the
   leg, no washer there); 0.10 N m by the hanging weight; paint line. D2 now
   holds the strip.
4. Remove the upper Prusa screw. **Practise the slide with the long gauge.**
5. **D1, lateral**: sole ≈ 20 mm off the pane, offset along the flange; slide
   along the flange towards the bend until the bridge is near the tip end. Do
   not force it; if it binds, stop.
6. **Seat it**: turn both jaw set screws until they touch, then 1/8 turn. This
   pinches the flange between screw and rib 2 and pushes D1 onto its ribs: no
   third hand needed.
7. From inside, M3x12 into the floating nut (it finds it within ±0.8 mm), 0.10
   N m, paint line. Jacks down: touch + 1/4 turn.
8. Close the door slowly: it must latch with no contact; open and look for
   marks in the plasticine / dye from E10.
9. Head: shims as calibrated, offer the head by the bar, let it snap onto the
   cones; tie the weak-link tether (or none).

### 7.3 Glued handle

As 7.2 without step 2: pierce the tape through both holes from inside (T6
Torx or awl), use the **`STACK_DY = −1.0` build** (the screw-stack build
interferes with the strip by ≈ 0.6 mm at the ribs [CAD]). There is no washer on
the head side in either version now (C7).

### 7.4 Removal

Lift the head off by the bar (tip it), untie the tether, jacks up, set screws
back 1 turn, both M3 out from inside, slide D1 back along the flange and off,
pull D2 towards the hinge. Screw-mounted handle: refit Prusa's plate and
screws, "firmly but gently". Store the head on the seat (a bare magnet
array collects steel).

## 8. Fit coupons, gauge and card (before the full print)

1. **Profile card** against the flange's top end (door open 90 deg): which of
   the 43 / 45 / 47 deg lines matches; V gaps at the ticks (3.2 / 9.4 / 15.6
   mm nominal) with drill bits.
2. **D2 + E10**: anchor stack in the lower hole, contact test in the recess.
3. **Feature coupon x 2**: magnet in the 15.2..15.5 pockets (slides in with a
   0.1 glue film), inserts in 4.0..4.3 / 5.6..6.0, DIN 562 nut in its pocket
   (floats, does not turn), cone of one copy in the recess of the other (no
   bind, no rattle), MR126 pressed into the seat, DIN 934 M5 in the 4.4 pocket.
4. **Coupons A..D** at three heights: pick the tightest that slides on by hand
   everywhere without rocking; with the set screws you no longer need to hold
   it seated by hand.
5. **Long gauge**: slides the full 168 mm without binding (bow / twist). If it
   binds but the short coupon does not, the flange is bowed: K4.
6. Update `build_D.py`, rebuild, print.

The MC study (13.2) shows why: unmeasured, about a third of doors fail; with
the angle and handle version measured and the coupon chosen, ≥ 99 %.

## 9. Measurements before printing

| # | What | How | Pass / use |
|---|---|---|---|
| M1 | handle version (plate / tape); **any third-party fastener in the V** (remove it) | look from the hinge side | `STACK_DY` |
| M2 | stack (tape), pane thickness | calipers, 3 points | pane 3.0 ± 0.2 |
| M3 | holes Ø, x from the edge (8.70), z (131.5 = 116.6 below the top) | calipers, photo with a ruler | K1 |
| M4 | recesses behind both heads (Ø8, ≥ 2 mm deep) + **E10** | calipers, plasticine / lipstick | K2 |
| M5 | flange angle top / middle / bottom | clinometer on a straightedge, profile card | `FLANGE_DEG`, K3 |
| M6 | V gap at 3 / 8.7 / 15 mm from the edge | drill bits / feelers | angle, twist |
| M7 | **bare steel thickness** at the sheared tip end (loupe + calipers, or calipers minus the coating at a scratch) | | **≥ 0.9 mm bare** (K3) |
| M8 | flange bow and twist over 170 mm | straightedge + feelers | ≤ 0.5 (K4) |
| M9 | pane material PC / PMMA | Prusa support | PMMA: one proof pull only |
| M10 | **gap pane bottom - display bar** (0.25 [S]) | feelers | first (9.3) |
| M11 | free space in front of the edge (≥ 40 mm) and beside the printer for the head (72 mm) | ruler | |
| M12 | breakaway at the handle (loads 7) | spring scale | ≤ 1.6 kg |
| M13 | hole spacing (238.4 [S]) | ruler | D2 datum |
| M14 | pane temperature after a long hot print | IR thermometer | PETG vs PC Blend |

### 9.3 Door droop: mass budget, lighter variant, the test to do first

| Item | Rev 1 [C] (g) | Lighter variant [E] (g) |
|---|---|---|
| D1 mount | 150 (4 per., 20 %) | 105 (3 per., 15 %; outrigger as two gusseted arms) |
| D2 | 8 | 6 |
| D3 head frame | 108 (3 per., 15 %) | 92 (arms 20 x 10, spine window) |
| D4 bar | 27 | 22 (2 perimeters) |
| magnets / discs | 54 + 14 | 43 + 11 (4 + 4; no shim) |
| bearings, shoulder screws, nuts, washers | ≈ 24 | 24 |
| anchors, seat screws, inserts, jacks | ≈ 11 | 4 (printed fixed pads instead of jacks) |
| **total** | **≈ 395** | **≈ 300** (not built; unverified) |
| hinge couple added (x 0.36 m) | 1.40 N m (door's own 1.56) | 1.06 N m |
| swing inertia added about the pin | 0.053 kg m² (door 0.044) | ≈ 0.040 |

* The extra hinge couple doubles the hinges' radial load (4.7 -> ≈ 9 N); with
  a hinge compliance of 0.01..0.03 mm/N the bottom free corner drops
  0.1..0.3 mm [RT] against a **0.25 mm** pane-to-display-bar gap [S], plus
  creep of the printed hinge halves at 35..50 C.
* **Do first (E6):** measure the gap (M10); hang **400 g at x ≈ −400** on a
  temporary clamp-on bracket for **7 days including one hot (55 C) print**;
  feeler the gap daily. Kill K8 if it touches or closes to < 0.1 mm; then build
  the lighter variant or stop.

## 10. Proof and acceptance (on the door: pull only)

Dead weight over a clamp pulley (30 s holds), spring scale in series as a
check; seat **locked** by the two M3x16 proof screws (or, in the pin version,
by two M3 screws in place of the pins).

| Step | Load | Pass |
|---|---|---|
| 1 | +30 N pull (3.06 kg) | paint marks intact, set < 0.5 mm (calipers to a pointer on the printer's side), door latches |
| 2 | +45 N pull (4.59 kg) | as 1; no whitening at the hole or under the pads (polarised light: phone screen + polarising glasses, before and after); PMMA: once |
| 3 | F_x ±30 N, F_z −20 N | bar back to centre within 0.5 mm |
| 4 | unlock; **no push test on the door** | — |
| 5 | 20 manual open / close cycles by the bar, gently | no marks; bar spins |
| 6 | real gripper at low speed (E9): pull-out ≥ 25 N along the approach; closed width 16 ± 2 mm from bar yaws 0 / 30 / 60 / 90 deg | |

**Push is tested on the sacrificial rig E2**, not on the door: a spare handle
(Prusa spare if sold [?], else a bent 1 mm DC01 strip as a lower bound) on a
3 mm PC offcut with the same holes, D1 installed at 0.10 N m, dead weights on a
102 mm lever in 2 N steps to **20 N push**, 30 s each, then 50 cycles at 16.6 N;
check flange and rail-end set with a straightedge, leg lifting at the bend (a
0.05 feeler under the leg), D1 creeping (pencil line), paint at the bend.

## 11. Maintenance

| When | What |
|---|---|
| 24 h, 1 week | anchor torque by the hanging weight (PETG relaxes ≈ 11 %/week), paint lines, set screws touching, jacks |
| monthly and after any 55 C print | torque; set screws; flange paint at the rib lines and the bend; blades; seat clean; **fuse check on the bench only if the head was repaired** |
| after a fuse release or a slam | inspect (section 10 list), re-seat by the bar |
| every 6 months | steps 1, 3, 5 of section 10 |

## 12. Kill criteria

* **K1** holes missing, > 1 mm off in x, not Ø3.2 class.
* **K2** no recess behind a head, < 2 mm deep, or E10 shows contact.
* **K3** flange angle outside 43..47 or spread > 1 deg; **bare steel < 0.9 mm**
  (then the strip has SF < 1.5 at the 16.6 N push fuse: lower the push release
  with 4 magnets / the pins, or stop).
* **K4** bow > 0.5 mm over 170 mm, or the long gauge binds.
* **K5** no coupon slides on without rocking after one rebuild.
* **K6** proof pull: slip, set > 0.5 mm, whitening, door not latching; **rig
  E2**: permanent set of the flange or bend, leg lifting, paint cracks below
  20 N.
* **K7** bench fuse outside pull 43..53 / push 15..18.5 N or ratio off by
  > 15 %.
* **K8** E6: display-bar gap < 0.1 mm or contact.
* **K9** real gripper clearance < 3 mm (head at the closed door, door / D1 at
  130 deg), grip pull-out < 25 N, wrong-face grasp seen in E9.
* **K10** blade whitening or crack within 1000 cycles at ±10 mm, or centring
  drift > 1 mm.
* **K11** anchor paint line moved twice in a month; set screws found loose.
* **K12** bar friction > 5 mN m, or binding at ±10 mm differential deflection
  of the two stages.
* **K13** the robot behaviour cannot guarantee "never press the closed door"
  (then do not mount the head).
* **K14** anyone with a pacemaker / ICD uses the printer and the magnetic seat
  was built (swap to the pins).

## 13. Verification evidence (CAD, rev 1) [CAD]

From `out/check_D.txt` / `check_D.json` (run 2026-12-08 11:54 on the rev 1
CAD; log `work/check_rev1_full.log`; reference `door_handle_region.step`, 53
solids, plus 38 frame bodies from `cad/work/parts` for the swing).

### 13.1 Door closed

* **Unintended interference: 0.000 mm3.** The only overlaps are the anchor
  screws through the CAD's foam-tape pads (7.07 mm3 each; the tape is pierced,
  Prusa's own step).

| Pair | Gap (mm) | Note |
|---|---|---|
| D1 sole / D2 / foot pads to pane | 0.000 | designed contact |
| D1 ribs / jaw / bridge / wedge face to the flange | 0.150 / 0.400 / 0.600 / 1.000 | ribs seated by the set screws at install |
| seat set screws (retracted 0.6) to the flange / to the head | 0.600 / 8.65 | |
| D2 to strip | 1.900 | |
| D1 / D2 to the frame profile | 5.30 | |
| head arms to D1 / to the flange tip | **0.929** (rev 0 1.5: the new R1 arm-edge fillet) / 4.555 | both fixed to the seat |
| head spine underside to D1 floor link | 0.500 | |
| head to pane / to the frame | 6.0 / 11.3 | |
| locating cones to their recesses | 0.194 (nominal CAD; 0.05..0.1 printed) | |
| magnet faces to steel discs | 0.300 (+ shims) | |
| bar swept volume (±10.5 travel) to the head / to D1 | 3.500 / 71.5 | |
| **anchor screw head to the frame (screw stack / glued stack)** | **1.049 / 1.049** (rev 0 washer: 0.602 / 0.399) | head in the Ø8 recess; the spring now sits under the nut, inside D1 |
| strip −1 y (glued) against the screw-stack build | 0.000 (interferes) | build with `STACK_DY = −1` |

### 13.2 Swing, gripper, lateral install, tolerances

**Swing 0..135 deg about the real pin** (0, 0.25, 0.5, 1, 2, 3, 5, 10, 20, 45,
90, 135 deg; gizmo incl. the bar's swept volume at ±10.5 mm, against 81 fixed
bodies): **no contact; minimum 1.049 mm at 0 deg** (anchor screw head to the
front-right profile, door closed), 1.57 at 0.25 deg, 5.68 at 1 deg, > 26 mm
from 5 deg on. Head minimum 9.3 mm (free-edge seal, door closed).

**Sim gripper** (body + 19 finger boxes per finger, fingers closed on the
bar, radial approach, door-test layout):

| deg | 0 | 30 | 60 | 90 | 120 | 125 | **130** | 135 |
|---|---|---|---|---|---|---|---|---|
| to head | 9.2 | 38.0 | 29.1 | 39.8 | 40.5 | 35.1 | 27.8 | 21.4 |
| to mount (D1, D2, hardware) | 10.6 | 49.6 | > 80 | > 80 | 25.4 | 17.3 | **9.7** | 2.7 |
| to door | 16.7 | 63.4 | > 80 | 79.7 | 25.2 | 17.6 | **10.5** | 3.6 |

Entry at the closed door, fingers open: 9.2 mm to the head (nominal), 2.8 mm at
±12 mm in z, 2.4 at +5 mm lateral, **contact at +10 mm lateral** (towards the
spine): aim the grasp 4 mm to the −lateral side. Swing target 130 deg (C18).

**Lateral installation**: D1 with nut, spring washer, retracted set screws and
their inserts slid along −u from 30 mm: **no overlap; 7.7 mm at 30 mm, 1.0 at
15..20 mm, then 0.150 (the rib clearance) to the seat**.

**Monte-Carlo tolerance study** (1000 samples per scenario; flange angle,
sheet 0.9..1.1, glued / screwed stack, hole ±0.3, printed error ±0.15 per
feature group, hole shrink 0.25 ± 0.1, nut size; procedure: slide on with
≥ 0.10 mm play, seat the ribs, the screw must reach the floating nut):

| Scenario | slides on | rigid gaps ≥ 0.05 | screw reaches nut | **success** | worst rigid gap |
|---|---|---|---|---|---|
| S1 unmeasured (43..47 deg, stack unknown), nominal build | 94.5 % | 94.8 % | 70.5 % | **64.7 %** | −0.087 |
| S2 angle measured ±0.5 deg, stack known | 100 % | 98.5 % | 99.6 % | **98.3 %** | −0.074 |
| S3 = S2 + coupon variant | 100 % | 100 % | 99.8 % | **99.8 %** | **+0.101** |

S3 picked −0.10 / 0 / +0.15 in 82 / 14 / 4 %. After seating, the other rib
stands 0.09 (median) / 0.24 (95 %) / 0.34 (max) off the flange; with the set
screws at s 19 rib 2 is the seated one, and the push table (1.1) covers
"rib 1 gap 0.09". The MC ladders the rib clearance only (not the jaw).

### 13.3 Renders

`out/img/`: `D_oblique_outer.png`, `D_exploded.png`, `D_gripper_view.png`,
`D_gripper_view_side.png`, `D_section_z131.5.png` (anchor plane, cut at
z 131.6), `D_section_z131.5_zoom.png`, `D_section_z100.png`. (The PNGs are in
`out/img/`; `out/render/` holds the STL helpers the script reads.)

![section](../cad/D_final/out/img/D_section_z131.5_zoom.png)

## 14. Unverified / open

* All Gen 2 geometry (holes, recesses, handle section, plate, pane).
* **The push path** (section 1.1) is the red team's 3-DOF hand model; the FEM
  contact model of mount + strip + pane had not landed. The strip peak at the
  16.6 N push fuse (73..90 MPa at t 0.9) and the yield of the sheet (140..300
  MPa) are the deciding numbers; rig E2 settles them.
* Rail ends square at z 58 / 226 (red team R12: round them R ≥ 1.5 or stop the
  jaw and ribs 10 mm short) **not done in this revision**.
* The arm / spine edge fillet (R1) and blade fillets were added after the FEM
  run and not re-analysed; the spine-arm edge had SF_Z 1.1 (sharp, unconverged)
  at the proof pull.
* Magnet forces (±15 %), the N42 discs' real return through 2 mm discs, the
  spring washer's preload retention, PETG creep at 35..45 C, the printed pins'
  scatter.
* The flexure's fatigue at 1.75..2.25 % strain (K10), and the path-error
  budget (δ ≤ 4 mm) in the real cell.
* Masses (shell model and the verifier's rev 0 slice), the lighter variant
  (not built), door droop (E6).
* The sim gripper model (no wrist links), grasp self-alignment of the obround
  bar (E9), nuisance releases on hand closes (E8).
