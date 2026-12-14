# Design G: all test prints (before the 8.5 h one-piece print)

Nothing here has been printed yet; times and masses are PrusaSlicer 2.8.1
estimates with the flattened 2.9.7 Core One PETG STRUCTURAL profile
(`slicer/E_final/test/slice_stats_test.json`). Every test: **supports off**,
the same 4 perimeters, seam rear, 250 C and the same orientation (front face
down) as the real part; 10 % gyroid infill (infill touches no fit surface).
TB has **no brim** (a brim would weld the bar to the arms). Older tests:
`../rev5/test/`, `../rev4/test/`, `../rev3b/test/` (superseded; G's TA and TB are rev 5's, the TA coupon now carries a 9 mm stub of the marker plate).

Order: **TB first** (it decides the hinge gap), then TA1 (+ TA2 if the door
is not at hand), then the full print.

## The list

| # | 3MF (here and in `slicer/E_final/test/`) | What it tests | Print time / PETG | What to do | Pass | Change in the real print |
|---|---|---|---|---|---|---|
| **TB** | `G_TB_core_hinge_I_II_III.3mf` (three samples on one plate) | the **cylinder-core hinge**: two 16 x 12 arm stubs joined by a spine, the Ø10 core with its 45 deg facets + flat, root cones, a 20 x 16 x 16 bar piece with the real bore and roof, one break-away tab under the core; same orientation as the real part | 1 h 57 / 38.5 g | let it cool on the bed; twist each bar once firmly (the tab clicks), then turn it a few turns; flick it; rock it across and along the axis | spins with a flick after freeing by hand, stops smoothly, radial wobble at the bar's edge ≤ 0.6 mm (II), no whitening | the smallest mark that passes: **I → `../variants/G_onepiece_hinge_I_gap_0.30.3mf`, II → `../G_onepiece.3mf`, III → `../variants/G_onepiece_hinge_III_gap_0.50.3mf`** |
| **TA1** | `G_TA1_door_end_coupon_nominal.3mf` | **door fit**: the top 40.7 mm of the mount (cap, channel round the flange and U-bend, wedge, rib, top tongue with its pimple, a stub of the top arm): channel / lip clearance 0.4, wedge 0.8, bridge 0.8, rib crest 0.2, **snap interference 0.20**, cap seat | 57 min / 20.6 g | door open: slide it down over the strip's top end until the cap sits on it (or onto TA2); pull it up with a luggage scale through the arm stub | slides on by hand, last ≈ 15 mm with a rise in force, cap seats, no rocking > 0.5 mm, **one tongue holds ≥ 4 N up**, no whitening after 5 on/off | snap: OK → keep 0.20 (`../G_onepiece.3mf`); too loose → TA4 / `G_onepiece_snap_0.30`; too tight → TA3 / `G_onepiece_snap_0.10`; channel binds → XY size compensation −0.05; rattles → +0.05 |
| TA2 | `G_TA2_strip_gauge.3mf` | printed **dummy of the strip's top end** (U-bend, 45 deg flange with its sloped top, leg, 1 mm tape, pane stub), standing; exact shape, but the PETG flange is softer than steel | 38 min / 7.6 g | try TA1 on it when the door is not at hand; measure its flange (0.95..1.1 mm) | the shape fits; the grip feels weaker than on steel | none by itself (judge the snap on the real strip) |
| TA3 / TA4 | `G_TA3_door_end_coupon_low.3mf` / `G_TA4_door_end_coupon_high.3mf` | TA1 with snap 0.10 / 0.30 | 57 min each / 20.6 g each | only if TA1 is too tight / too loose | as TA1 | snap 0.10 / 0.30 full-part 3MF |

| TC | none (no file) | the **marker plate**: a 1.0 mm flat solid printed on the bed (no gap, fit or bridge to tune); its root is in the TA1 coupon | — | on the real print: a straightedge on the plate (flat within ≈ 0.2 mm), then stick the 74 mm label (99.2 mm cut) aligned to the plate edges | flat, label flat without bubbles, edges aligned | if it is bent: warm it gently (hair dryer) and press flat; if it warps on the bed: clean the sheet, slow the first layer |

G (2026-12-14): the grip rib under the flange now has R0.5 fillets on both
flanks (it had one round and one sharp flat flank); TA1/TA3/TA4 and every
G_onepiece 3MF were regenerated with it; nothing in the tests changes.

## TB labels (verified in the STLs)

Engraved bars on the **print-top face of each sample's lower arm stub** (the
face you see when the print is still on the bed), 1.0 mm wide, 7 mm long,
0.6 mm deep, 2.2 mm apart, near the spine:

| Mark | Looks like | Radial clearance | Bore | Min gap at the core's facet corners | File |
|---|---|---|---|---|---|
| **I** | 1 engraved bar | **0.30 mm** | Ø10.6 | 0.18 | `T2_core_hinge_I_gap_0.30.stl` |
| **II** | 2 engraved bars | **0.40 mm** (default) | Ø10.8 | 0.28 | `T2_core_hinge_II_gap_0.40.stl` |
| **III** | 3 engraved bars | **0.50 mm** | Ø11.0 | 0.38 | `T2_core_hinge_III_gap_0.50.stl` |

## If a test fails everywhere: slicer knobs (Print settings)

* **All three TB samples fused**: Advanced › **Elephant foot compensation**
  0.2 → 0.3 mm; check the filament's flow (Prusa's extrusion multiplier
  test); **XY size compensation −0.05 mm** opens every gap ≈ 0.05 per side
  (it also thins every outside; PrusaSlicer 2.8 has no separate hole
  compensation). Reprint TB.
* **The core's flat or the bore roof sagged onto the bar** (rough, sticky
  spots after freeing): slow the bridges and overhangs (Speed › bridges
  25..30 mm/s, overhangs 20..25 mm/s) and full cooling for bridges
  (Filament › Cooling).
* **Everything loose** (I wobbles > 0.6 mm, TA1 rattles): XY size
  compensation +0.05 mm.
* Use the same slicer settings and the chosen I / II / III and snap values
  for the full print. A combination other than the five sliced full-part
  3MFs needs the CAD generator `build_E.py` (removed from the repo; backup
  `/home/berti/door_gizmo_generators_backup.tar.gz`; parameters `HINGE_GAP`,
  `PIMPLE_N` = 2.8 − interference).

STL / STEP of every piece: this folder (`T1_*` = TA, `T2_*` = TB, print
orientation); `T1_assembly.step` / `T2_assembly.step` show them assembled in
the door frame.
