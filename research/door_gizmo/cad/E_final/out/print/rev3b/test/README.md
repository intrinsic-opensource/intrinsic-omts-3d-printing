# Design E rev 3b: test prints (before the full 9 h print)

Nothing here has been printed yet; times and masses are PrusaSlicer 2.8.1
estimates with the flattened 2.9.7 Core One PETG STRUCTURAL profile
(`slicer/E_final/test/slice_stats_test.json`). Each print is on its own
plate, supports off, same perimeters (4), seam rear, 250 C as the real part;
10 % gyroid infill (infill does not touch any fit surface).

| File (3MF here and in `slicer/E_final/test/`) | What | Time | PETG |
|---|---|---|---|
| `T1a_door_end_coupon_nominal.3mf` | **Test 1**: the top 40.7 mm of E1 (cap, channel, lip, wedge, rib, top tongue + pimple, a stub of the top arm), printed on its front face like E1 | 54 min | 19.6 g |
| `T1b_strip_gauge.3mf` | printed **dummy of the strip's top end** (U-bend, 45 deg flange with its sloped top, leg, 1 mm tape, a pane stub), standing | 38 min | 7.6 g |
| `T1c_door_end_coupon_low.3mf`, `T1d_door_end_coupon_high.3mf` | the same coupon with the pimple interference 0.10 / 0.30 mm (only if the nominal one is wrong) | 54 min each | 19.6 g each |
| `T2_handle_test.3mf` | **Test 2**: arm bracket (two 12 x 12 arm stubs with the real teardrop Ø5.4 axle holes, 33.6 mm apart inside), a 40 x 16 x 30 bar piece with the real Ø8.6 bore, a Ø8 / Ø5.5 x 33.6 sleeve | 1 h 07 | 22.0 g |

STL / STEP of every piece: this folder (`T1_*`, `T2_*`; print orientation);
`T1_assembly.step` and `T2_assembly.step` show them assembled (door frame).
In CAD the nominal coupon on the gauge overlaps by 3.12 mm3: the pimple's
interference, nothing else (`T1_fit_check.json`).

## Test 1: door-end coupon (+ gauge)

Parameters it tests (CAD values): outer wall / lip clearance 0.4 mm round the
flange and the U-bend, wedge 0.8 under the flange, bridge 0.8 past the flange
tip, rib crest 0.2 under the flange, **pimple interference 0.20 mm**
(rib-to-pimple gap 0.8 for a 1.0 mm flange), cap seat on the strip's top end.

1. **On the real door (best):** door open, slide the coupon down over the
   strip's top end (lip round the U-bend, slot over the flange) until the cap
   sits on the strip. On the **gauge**: the same from its top. The gauge's
   flange is printed PETG, about as thick as the steel (measure it: 0.95..1.1
   mm) but much softer: on the gauge the pimple pushes the flange instead of
   the tongue, so the grip feels weaker; the shape and the gaps are right.
   Measure the gauge's flange and the real strip with calipers and note both.
2. **Feel / measure:**
   * it slides on by hand, the last ≈ 15 mm with a clear rise in force (the
     pimple meeting the flange), and the cap lands on the strip's top end;
   * no rocking > 0.5 mm at the coupon's bottom end, no binding along the U;
   * pull it up with a luggage scale on a string through the arm stub's axle
     hole: **one tongue should hold ≥ 4 N** (the full part has two tongues and
     needs ≈ 8..15 N; expected 10..17 N for one tongue on steel);
   * the tongue moves freely in its slits (no strings) and shows no whitening
     after 5 on/off cycles.
3. **Pass:** slides on and off by hand, cap seats, holds ≥ 4 N up, no
   whitening.
4. **If too loose** (falls off or < 4 N): print `T1d_..._high` (0.30 mm); or
   stick one layer of Kapton (0.06 mm) or aluminium tape (0.1 mm) on the
   pimple. **If too tight** (cannot seat by hand, > 30 N for one tongue, or
   whitening): print `T1c_..._low` (0.10 mm), or file the pimple 0.1 mm.
   Then print the full mount with the interference that passed:
   `../E1_mount.3mf` (0.20), `../variants/E1_mount_interference_low_0.10.3mf`
   or `../variants/E1_mount_interference_high_0.30.3mf` (the one-plate 3MF
   has the 0.20 mount). Any other value needs the CAD generator, which was
   removed from the repo (backup: `/home/berti/door_gizmo_generators_backup.tar.gz`,
   `build_E.py`, `PIMPLE_N` = 2.8 − interference).
5. **If the channel itself binds** (not the pimple): the channel prints
   narrow. Set PrusaSlicer **XY size compensation** (Print settings ›
   Advanced, `xy_size_compensation`) to **−0.05 mm** and reprint the coupon;
   if it rattles (> 0.5 mm play), +0.05. It moves every outline, inner and
   outer (PrusaSlicer 2.8 has no separate hole compensation), so use the same
   value for the full print.

## Test 2: handle coupon

Parts: `T2_arm_bracket` (on its front face like E1), `T2_bar_piece` and
`T2_sleeve_piece` (standing). Bought: an M5 x ≥ 70 rod piece (DIN 976) or an
ISO 4762 M5 x 70 screw, 2 x DIN 125 M8 washers (thrust, 1.6 mm), 2 x DIN 125
M5 washers, 1 x DIN 985 M5 nyloc.

1. Assemble like the real one: M8 washer, bar, M8 washer on the sleeve;
   sleeve between the arm stubs; M5 through arm, sleeve, arm; washers, nut.
   Tighten until the arms just clamp the sleeve.
2. **Measure / feel:**
   * bar bore (pin gauges or drill shanks): **8.30..8.45 mm** (CAD 8.6,
     prints small) - the running clearance on the Ø8.0 sleeve is then
     0.15..0.22 per side;
   * sleeve OD: 7.95..8.1; sleeve bore takes the M5 rod without force;
   * the M5 rod passes the arm holes (CAD 5.4, prints ≈ 5.15..5.25) by
     hand, or with a light twist;
   * thrust play: the bar moves 0.2..0.6 mm along the axle (CAD 0.4);
   * **the bar spins freely with a flick** and stops smoothly, no rubbing on
     the arms.
3. **Pass:** all of the above.
4. **Too tight** (bar does not spin, rod does not pass): XY size
   compensation −0.05 and reprint T2; or ream the bore with an 8.5 mm drill
   by hand. **Too loose** (bar rattles > 0.3 mm radially): +0.05. Do not
   change the flow for this; if every outside is oversize by > 0.15 mm,
   calibrate the filament's extrusion multiplier first (Prusa's flow test).
5. Use the T1/T2 result (one XY size compensation value, one pimple
   interference) for the full print `E_all_one_plate.3mf` (or the three part
   3MFs).
