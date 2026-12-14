# Design E rev 4: test prints (before the 7.5 h one-piece print)

Nothing here has been printed yet; times and masses are PrusaSlicer 2.8.1
estimates with the flattened 2.9.7 Core One PETG STRUCTURAL profile
(`slicer/E_final/test/slice_stats_test.json`). All tests: supports off, the
same 4 perimeters, seam rear, 250 C and the same orientation (front face
down) as the real part; 10 % gyroid infill (infill touches no fit surface).
The rev 3b tests (M5 handle) are in `../rev3b/test/` (superseded).

| 3MF (here and in `slicer/E_final/test/`) | What | Time | PETG |
|---|---|---|---|
| **`TA1_door_end_coupon_nominal.3mf`** | **TEST A "door fit"**: the top 40.7 mm of the mount (cap, channel, lip, wedge, rib, top tongue + pimple, a stub of the top arm), snap interference 0.20 mm | 57 min | 20.7 g |
| **`TA2_strip_gauge.3mf`** | printed **dummy of the strip's top end** (U-bend, 45 deg flange with its sloped top, leg, 1 mm tape, a pane stub), standing | 38 min | 7.6 g |
| `TA3_door_end_coupon_low.3mf` / `TA4_door_end_coupon_high.3mf` | the coupon with snap interference 0.10 / 0.30 mm (only if TA1 is wrong) | 57 min each | 20.7 g each |
| **`TB_hinge_gaps_0.30_0.40_0.50.3mf`** | **TEST B "spinning handle"**: three print-in-place samples of the real hinge on one plate: two 16 x 12 arm stubs with the real 45 deg cone pins (Ø12, Ø2 tip), a 20 x 16 x 16 bar piece with the real sockets, printed in place like the real bar; **1 / 2 / 3 notches on the spine = normal gap 0.30 / 0.40 / 0.50 mm** (radial play 0.42 / 0.57 / 0.71) | 1 h 44 (≈ 35 min each) | 35.3 g |

STL / STEP of every piece: this folder (`T1_*` = test A, `T2_*` = test B,
print orientation); `T1_assembly.step` / `T2_assembly.step` show them in
the door frame.

## Test B: spinning handle (print first: it decides the hinge gap)

1. Print the TB plate with **no brim** (a brim welds the bar to the arms).
   Let it cool fully on the bed.
2. Take each sample off and **free the bar**: turn it gently, then a few full
   turns both ways. A firm twist may be needed once to break first-layer or
   stringing bridges; it must not need a tool.
3. **Feel / measure** each sample:
   * spins freely with a flick and stops smoothly;
   * **side play**: hold the stubs, rock the bar across its axis: the bar's
     end moves ≤ 0.6 mm at the 0.40 sample (CAD radial play 0.57; ≤ 0.45 /
     0.75 at 0.30 / 0.50);
   * **axial play**: push the bar along the axis: ≈ 1 mm total at 0.40;
   * pull the bar off the axis by hand (≈ 30 N, a 3 kg pull): it stays on,
     no click, no whitening at the pin roots.
4. **Pick** the smallest gap that frees by hand and spins freely; if two
   pass, take the one with less wobble. Print the full part with that gap:
   `../E_onepiece.3mf` (0.40), `../variants/E_onepiece_hinge_gap_0.30.3mf`
   or `..._0.50.3mf`.
5. **Fail** (all three fused, or all wobble > 1 mm): fix the slicer first,
   then reprint TB:
   * fused at 0.50: elephant foot or over-extrusion. Check
     **Elephant foot compensation** (Print settings › Advanced, 0.2 mm in the
     profile; raise to 0.3), and the filament's flow (Prusa's extrusion
     multiplier test); **XY size compensation −0.05 mm** opens every gap by
     ≈ 0.05 mm per side (it also thins the outsides);
   * sagging 45 deg cone roofs fusing at the top: slow the external
     perimeters / overhangs (Print settings › Speed, overhangs 20..25 mm/s)
     and full cooling for overhangs (Filament › Cooling);
   * too loose everywhere (0.30 wobbles > 0.6 mm): XY size compensation
     +0.05 mm.
   PrusaSlicer 2.8 has no separate hole compensation: XY size compensation
   moves every outline, inside and outside.

## Test A: door fit (coupon + gauge)

Parameters it tests (CAD values): outer wall / lip clearance 0.4 mm round the
flange and the U-bend, wedge 0.8 under the flange, bridge 0.8 past the flange
tip, rib crest 0.2 under the flange, **snap (pimple) interference 0.20 mm**,
cap seat on the strip's top end.

1. **On the real door (best):** door open, slide the coupon down over the
   strip's top end (lip round the U-bend, slot over the flange) until the cap
   sits on the strip. Or on the **gauge**, from its top. The gauge's PETG
   flange is about as thick as the steel (measure it: 0.95..1.1 mm) but much
   softer: on the gauge the grip feels weaker; the shape and gaps are right.
2. **Feel / measure:** slides on by hand, the last ≈ 15 mm with a clear rise
   in force (the pimple), the cap lands on the strip's top end; no rocking
   > 0.5 mm; pull it up with a luggage scale on a string through the arm
   stub: **one tongue should hold ≥ 4 N** (expected 10..17 N on steel); the
   tongue moves freely in its slits and does not whiten after 5 on/off cycles.
3. **Too loose** (< 4 N): TA4 (0.30), or one layer of Kapton (0.06 mm) or
   aluminium tape (0.1 mm) on the pimple. **Too tight** (cannot seat by hand,
   > 30 N, whitening): TA3 (0.10), or file the pimple 0.1 mm. Print the full
   part with that snap value: `../E_onepiece.3mf` (0.20),
   `../variants/E_onepiece_snap_0.10.3mf` or `..._0.30.3mf` (hinge 0.40).
4. **If the channel itself binds** (not the pimple): XY size compensation
   −0.05 mm and reprint TA1; if it rattles > 0.5 mm, +0.05. Use the same
   value for the full print.

A combination of hinge gap and snap value other than the five sliced 3MFs
needs the CAD generator `build_E.py` (removed from the repo; backup
`/home/berti/door_gizmo_generators_backup.tar.gz`; `HINGE_GAP`, `PIMPLE_N` =
2.8 − interference).
