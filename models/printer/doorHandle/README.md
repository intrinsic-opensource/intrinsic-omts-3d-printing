# Door handle (design G)

The printable door handle of the Core One for the reBot, and the same handle
in the simulation. Nothing here is printed or tested on a real door yet.

One piece, PETG, printed front face down, no supports, no skirt, no brim:
a rail snapped onto the stock handle strip, two arms, a bar that turns on a
printed cylinder core, and a 100 x 100 x 1 mm plate for the ArUco label.
The robot opens the door by pulling the bar and never lifts it. It pushes the
bar only along the closing arc, holding it: the real arm's close tree
(`tools/printer/close_door_bt`,
[`research/REAL_ARM.md`](../../../research/REAL_ARM.md#closing-close_door_bt),
letting go at 20 deg) and `tools/printer/unload_printer` (simulation, letting go
at about 6 deg). It never presses the closed door.

## Limits (hand calculations, unverified on a real printer)

* **The robot pulls the bar to open; closing pushes it along the arc.** A
  10-15 N push can peel a glued handle off the pane: closing is the untested
  case (if the handle comes off,
  [`research/REAL_ARM.md`](../../../research/REAL_ARM.md#4-door-open-and-close)
  lists other options), and the closed door is never pressed. The arm's 30 N
  force limit is the protection (its enforcement in ICON is unverified); the
  design pull is 12 N.
* The weak point is the foam tape of a glued stock handle: safety factor about
  2.8 at 12 N and about 1.1 at 30 N. The flange root sees 33 MPa at 12 N and
  83 MPa at 30 N; the core's bending is about 11 MPa at 30 N.
* Whether the stock handle on your printer is glued or screw-mounted, and
  whether the pane is PC or PMMA, is not known. The geometry comes from the
  original Core One STEP, not from a measured door.
* Install it with the door open, sliding the cap down from above.
* The 0.40 mm hinge clearance and the break-away tab torque (about 0.4 N m)
  are estimates: test TB decides them.

## Files

| File | What it is |
| :--- | :--- |
| `G_onepiece.3mf` | **The part to print.** Sliced for a Core One, 0.4 nozzle, 0.20 mm STRUCTURAL, Prusament PETG, hinge clearance 0.40 mm, snap 0.20 mm. About 214 g, 8 h 27 (PrusaSlicer 2.8.1 estimate). |
| `G_TA1_door_end_coupon.3mf` | **Door fit test** (print first, with TB): the top 40.7 mm of the mount, to try on the door's handle strip. 57 min, 20.6 g. |
| `G_TB_core_hinge_I_II_III.3mf` | **Free-spin test**: three print-in-place hinge samples on one plate, clearance I = 0.30, II = 0.40, III = 0.50 mm. 1 h 57, 38.5 g. |
| `e_handle_{block,arms,bar,hardware}.obj` | The same geometry for the simulation (door_link frame, metres, +2.5 mm sim pane offset): the fixed block with rail and plate, the arms, the turning bar and the felt pad. `3d_printer.sdf` uses them. |
| `aruco_1.glb` | The marker tile (id 1, 74 mm) on the plate. Made by `//models/printer_markers:make_markers`. |

## Tests

Order: **TB first** (it decides the hinge clearance), then TA1, then the full
print. Every test uses the same settings and orientation as the real part, no
supports. TB has no brim, since a brim would weld the bar to the arms.

**TB (free spin).** Let it cool on the bed. Twist each bar once firmly (the
break-away tab clicks), then turn it a few turns, flick it, and rock it across
and along the axis. It passes when it spins with a flick, stops smoothly, has
at most 0.6 mm radial wobble at the bar's edge and shows no whitening.
The samples are marked by 1, 2 or 3 engraved bars (1 mm wide, 7 mm long) on
the top face of the lower arm stub:

| Mark | Radial clearance | Bore |
| :--- | :--- | :--- |
| I (1 bar) | 0.30 mm | 10.6 mm |
| II (2 bars) | 0.40 mm (what `G_onepiece.3mf` uses) | 10.8 mm |
| III (3 bars) | 0.50 mm | 11.0 mm |

If II is not the smallest mark that passes, the full part needs another
clearance; the CAD generator is not in the repository (a backup is outside it),
so ask for a regenerated 3MF.

**TA1 (door fit).** With the door open, slide it down over the top end of the
strip until the cap sits on it, then pull it up with a luggage scale through
the arm stub. It passes when it slides on by hand (with a rise in force over
the last 15 mm), the cap seats, it rocks no more than 0.5 mm, one tongue holds
at least 4 N upward, and there is no whitening after 5 on/off cycles.
Too tight or too loose: change the snap interference (0.10 or 0.30 mm, needs a
regenerated 3MF); the channel binds: XY size compensation -0.05 mm; it rattles:
+0.05 mm.

## Marker plate

The plate is the template for the label: print the 74 mm marker with its white
border (99.2 mm square) with `tools/printer/setup_printer`, cut it and stick
it aligned to the plate edges. A straightedge should show the plate flat
within about 0.2 mm.

## If a test fails everywhere

All three TB samples fused: Elephant foot compensation 0.2 to 0.3 mm, check
the filament's flow, XY size compensation -0.05 mm. The core's flat or the
bore roof sagged: bridges 25-30 mm/s, overhangs 20-25 mm/s, full cooling for
bridges. Everything loose: XY size compensation +0.05 mm.
