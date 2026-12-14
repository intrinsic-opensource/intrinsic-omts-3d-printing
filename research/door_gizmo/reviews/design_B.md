# Design B, "tip-clip rail": design dossier

> **Note (2026-12-09):** the geometry generator scripts this document names (`build_A/B/C/D/E.py`, `build_D_rev0.py`, the FEM geometry builders `fem_geom.py` / `blade_geom.py`, `cad/scripts/01_import_step.py`, `02_export_parts.py`, `05_export_region.py`, `export_sim_meshes.py`, `make_tests_E.py`) and the `cad/work/` cache were removed from the repo at the user's request. Their outputs (STEP/STL/3MF, JSON, renders) are kept. Backup of every script and of `cad/work/`: `/home/berti/door_gizmo_generators_backup.tar.gz` (outside the repo). Scripts that still read `cad/work/` (the `check_*`, `render_*` and `cad/scripts/03..09` analysis scripts) need it restored from that backup before they can run again.

Written 2026-12-04, for the door gizmo brief (`../BRIEF.md`, including its Update) and the fact sheets
`../facts/door_cad_forensics.md`, `real_door_research.md`, `robot_and_materials.md` and
`loads_and_physics.md`. **Everything here is simulation and CAD only.** The door geometry comes from
the original Core One STEP and is unverified on the Core One+ (Gen 2). No part has been printed,
fitted or loaded.

Tags: **[S]** measured from the STEP, **[C]** computed by my scripts from the stated inputs, **[D]**
datasheet, **[F]** forum or vendor claim, **[E]** my estimate.

## 0. Verdict

**B cannot stand alone.** The question was whether a clamp with no screw through the door can carry
the loads. It can carry a pull (+y), sideways loads (+-x) and vertical loads. It cannot carry a
push (-y) without loading the door's weakest parts.

| Load (at the bar centre) | Can B carry it on its own? | Why |
|---|---|---|
| +F_y pull, 45 N design / 70 N proof | **Yes, if it has the inboard foot.** The 1 mm flange reaches 57-86 MPa at 45 N and 89-134 MPa at 70 N. Assumed yield is 180-300 MPa, so the margin is 1.3-3.5. In the worst tolerance case the flange first yields at 76 N. | The only feature on the door a clamp can pull on is the flange's inner face (in the V). The bar's 100 mm lever has to be reacted by a foot on the pane about 95 mm inboard of the edge. Friction is not needed for this case. |
| -F_y push or brake, 45 / 70 N (also slams and people leaning on the bar) | **No.** | The foot lifts off, because a contact foot cannot pull. The 4.5 N m (design) or 7.0 N m (proof) lever then has to go into the strip's U as pliers round the pane edge. That gives about 160 MPa (design) or 250 MPa (proof) in the 1 mm U, so it yields at proof. On a glued handle, about 650 N (design) of tape tension is also needed against 105-440 N of capacity, so the handle peels off. This is the failure the forum reports. |
| +-F_x 45 N | Yes, by form fit (heel on the bend, bridge on the flange tip) | The strip passes the load to the pane through tape shear of 0.03 MPa (glued) or through the screws (screwed version). That is fine short-term. It is not a sustained rating. |
| F_z down, 20 / 45 N plus weight | Yes, by form fit: a cap rests on the flange's 35 deg top edge | |
| F_z up, 20 N | Only by friction. That needs a shoe preload of 200 N or more (4 x M3 set screws), and it falls to a margin of about 2.5 at mu 0.15 after creep. | No stop exists on the way up without a 430 mm tie to the flange's bottom end. |
| Fuse: the gizmo should break before the door | **No.** | B's load path runs through the flange and the U. Under -y a glued handle's tape lets go first (about 7-30 N) and the U yields at about 50-85 N. Under +y the flange yields first (76-187 N). The PETG mount has margins of 7-20. A fuse has to sit upstream, in the head or the interface, and set low enough for the -y case. |

**Cheapest addition: one M3 screw through the existing pane and handle hole at (x -344.9, z 131.5).**
This needs no drilling. The screw goes in from the inside, with its head in the frame recess that
forum users already use, into a heat-set insert in a tongue added to B's V-lobe. The tongue sits on
the pane's outer face, so Prusa's plate has to be removed if it is fitted; the user has allowed
this. The screw then anchors the push case:
* screw tension about 380 N at the 45 N design load and 590 N at the 70 N proof load, against 3 kN
  for the screw and about 1 kN for the insert's pull-out;
* the pane is clamped between the tongue and the handle's leg, not bent.

With that screw, B stops being B: it becomes concept A's anchor plus B's long rail. My
recommendation is to merge them. Take A's anchor through the existing holes, and keep B's
**171 mm two-rib clip on the flange and the inboard foot**. The clip is what keeps the flange below
yield (`loads_and_physics.md`: a point load at the tip yields the flange at 59-98 N). The foot
carries the pull lever.

## 1. What was built

Files are in `../cad/B_tipclip/`. All are door_link frame, mm, door closed.

| File | What |
|---|---|
| `build_B.py` | Parametric FreeCAD build (`freecad.cmd build_B.py`). Every parameter is in the dict `P`. Writes `out/B_mount`, `B_shoe`, `B_footpad` (`.step` and `.stl`), `B_assembly.step` and `B_params.json`. |
| `check_B.py` | Independent check. It reads only the exported STEP files and `cad/reference/door_handle_region.step`. It checks the closed door (overlaps and clearances), the sweep from 0 to 135 deg about the real pin (4.446, 3.276), and the designed gaps. Writes `out/check_B.json` and `out/section_z150.json`. |
| `loads_B.py` | Every hand calculation below (`python3 -I loads_B.py`). |
| `plot_section.py` | Draws `out/section_z150.png`, the plan section at z 150. |
| `work/probe*.py` | Measurement probes. The strip's top edge is `z_top(s) = 248.415 - 0.7002 s` [S], i.e. 35.0 deg. |

![section](../cad/B_tipclip/out/section_z150.png)

### 1.1 Concept and parts

Flange coordinates:
* B = bend centre (-353.603, 4.0).
* s runs along the flange from the bend; the tip end is at s = 24.5.
* n points out of the outer face. The inner face (in the V) is at n = 2 and the outer face at n = 3.

The parts:

1. **Mount** (one PETG part, extruded along z from 60 to 249.4):
   * **Outer jaw.** It runs along the flange's outer face with a 1.0 mm slot gap, and holds the
     shoe pocket.
   * **Heel.** A flat face at x -357.003 (0.40 from the bend's outermost point at -356.603). It
     reacts x.
   * **Bridge.** It goes round the flange tip with a 0.6 mm gap and reacts the outward pull, -x.
   * **V-lobe.** It sits in the V-channel above a floor at y 12.5 and carries two ribs (R1.5,
     along z) at s = 15 (the bearing rib) and s = 23 (the pinch rib), with crests 0.35 mm off the
     inner face.
   * **Cap.** It closes the slot above the flange's 35 deg top edge, 0.1 mm off it. This is the
     down-stop.
   * **Outrigger.** An 8 mm plate at y 12.5..20.5, reaching to x -248. A boss at x -262..-248
     carries 2 x M4 foot jacks at z 80 and 211.
   * **Interface face** at x_I = -362 with 4 x M4 heat-set insert holes.
2. **Shoe** (PETG, 4.7 x 3.5 mm section, 167 mm long, rib R1 at s 23.3). It sits in a pocket and
   4 x M3 set screws (in heat-set inserts, axis along -n) push it onto the outer face, opposite
   the pinch rib. The flange is pinched between the shoe and the rib at s 23. Because the contacts
   are opposite each other, the preload does not bend the flange.
3. **Foot pads** (2x): PETG, d 16, on the M4 jack screws, with a 1.5 mm felt disc on the pane.
   They are modelled 0.05 mm off the pane.

Why these features:
* The **heel** is a flat face tangent to the bend, so the mount can **rotate about the bend
  centre** until both ribs sit on the flange whatever the flange angle is (43..47 deg). The jacks
  take up the resulting movement at the foot.
* The **rib at s 15** carries the pull. It is at the shallowest depth that keeps the V-lobe above
  the space I assume Prusa's plate takes (section 3).

### 1.2 Interface to the head (fixed by the brief)

Interpretation, stated because the wording "head faces -x, mount faces +x" can be read two ways: **the
head is on the -x side of the plane x = x_I (towards the bar) and the mount is on the +x side**. The
mount's mating face therefore looks towards -x.

* **x_I = -362.0**: 0.4 mm outboard of the heel's outermost material at -359.9 plus margin. The
  head's spine then runs x -370..-362.
* **y_c = 30.0**. The flange tip at y 23.4 does not decide y_c here, because the head is entirely
  outboard of the strip. y_c is set by the lower insert row, y 18: it needs 3.4 mm of wall to the
  flange's slot. The face spans y 10..50.
* **z_c = 146.0**: the centre of the flange contact (z 60..231.6). The face spans z 76..216. Inserts
  at y 18 / 42 and z 96 / 196, 5.6 mm holes, 8 deep, along +x.
* **Bar centre (-454, 30, 146).** The head's arms must reach 92 mm beyond x_I.
* **Why z_c is not kept at 175:** a 29 mm offset of the bar from the rail's centre adds
  `1 + 6e/L` = 1.6x to the peak line load at the rail's top end. That load is in the flange, the
  door's weakest metal part.

### 1.3 Simulation constants this changes (`src/core/door.py`, `models/printer/3d_printer.sdf`)

| Constant | Sim | B |
|---|---|---|
| HANDLE_GRIP_Z (bar centre z) | 175 | **146** (-29 mm) |
| HANDLE_PLANE_Y (bar axis y) | 16 | **30** |
| Bar centre x | -454 | -454 (unchanged) |
| Mount boxes (16 x 18.5 x 16 at x -350, y 12.75, z 115/235) | | Replace with the B envelope: x -362..-248, y 2.9..50, z 60..249.4 (plus the head's own envelope) |
| Arms and corner spheres | z 115 / 235, y 16 | Now the head's (concept C); they must lie in z 76..216 at x < -362 |
| Strip / flange collision | none | Add it: B relies on the flange, and the planner must see it |
| Door mass | 0.45 kg | + about 0.16 kg (mount, est.) + head; COM of the mount about x -320 |
| `door_hinge` axis | (0, 0) | Real pin (4.446, 3.276); see `loads_and_physics.md` s.4f |

## 2. Dimensions, tolerances and fits

Rules applied ([D]/[F] from `robot_and_materials.md` C):
* holes print about 0.25 mm small;
* external features print about 0.05-0.1 mm large per face;
* moving or sliding parts get 0.3 mm or more of clearance;
* M3 heat-set insert hole 4.2 mm and M4 insert hole 5.6 mm, both as specified.

"Printed" below is my expected as-printed value [E]. Gaps listed with steel are against the strip at
its CAD position.

| Feature | Nominal (CAD) | Printed target / expected | Resulting fit | Why |
|---|---|---|---|---|
| Rib crests (s 15, s 23) to the flange inner face | 0.35 gap | 0.25 +-0.1 | sliding, for installation | slides 190 mm along a painted strip, so a slight bow must pass |
| Heel face to the bend's outermost point | 0.40 gap (x -357.003) | 0.3 +-0.1 | sliding; closes under the pull load | heel reaction 95 N at the 45 N design load |
| Slot wall to the flange outer face | 1.00 | 0.9 +-0.1 | clearance; the shoe takes it up | absorbs sheet 0.9-1.1 and the angle |
| Bridge to the flange tip end | 0.60 (s 25.1) | 0.5 +-0.15 | clearance; bears under -F_x | flange length tolerance unknown |
| Cap to the 35 deg top edge | 0.10 | 0 +-0.15 | bears: down-stop | measured edge, 35.0 deg [S] |
| Shoe in its pocket (width) | 4.7 in 5.3 (0.3 per side) | 0.2 per side | sliding | Prusa's 0.3 mm rule for moving parts |
| Shoe travel to contact (retracted) | 1.2 | 1.1 | set-screw stroke 1.2 + 0.9 reserve | sheet 0.9..1.1, angle |
| V-lobe floor | y 12.5 | +-0.1 | 1.0 mm above my assumed plate envelope (section 3) | plate not measured |
| Interface M4 inserts | d 5.6 x 8 deep, along +x | about 5.35 | heat-set M4 x 8.1 (OD about 5.7-6.0) | interface spec |
| Shoe set-screw inserts | d 4.2, along -n, from the jaw face | about 3.95 | M3 x 5.7 insert (OD 4.6), CNC Kitchen rule | |
| Foot jack inserts | d 5.6 through a 11 mm boss, along -y | about 5.35 | M4 insert; M4 x 16 set screw, +-4 mm of adjustment | flange angle +-2 deg moves the foot +-3.5 mm |
| Foot pad bore (not modelled) | d 3.6 x 4 | about 3.35 | self-taps onto the M4 tip | |
| Frame clearance, door closed | 0.61 (heel bottom at z 249.4 to the front-right profile) | 0.5..0.7 | clearance | smallest frame gap; see the kill criteria |

Geometry of the mount (from `B_params.json`):
* Section vertices are listed in that file. Bounding box x -362..-248, y 2.9..50, z 60..249.4. The
  mount is one valid solid.
* Volume 287.8 cm3. Estimated mass **about 150 g** (1.8 mm walls plus 25 % infill; 366 g if solid).
* Shoe 3.5 g, pads 1 g each.
* The interface block (x -362..-351, y up to 50) could lose about 40 g through a vertical cored
  channel. Not done yet.

## 3. Assumption: Prusa's plate in the V

The screwed handle (May 2026 on) has a "door handle plate" in the V, described as a long dark strip
with two threaded columns, held by M3 x 8 screws from inside [F]. Its size is not published.

From the screw length (8 mm = 1 leg + 3 pane + plate + 3-4 of thread) I assume [E]:
* plate thickness 2 mm or less, i.e. **y 5..7 across the V**;
* columns OD 7 mm or less, **up to y 11.5**, at x -344.9, z 131.5 and -106.9.

B's V-lobe stays above **y 12.5** everywhere (1.0 mm margin), so B fits with or without the plate.
**Kill criterion:** a column or plate higher than y 12 at the rail's z (60..231).

The cost of that assumption: with the plate absent, the bearing rib could sit deep in the V
(s about 5). That would cut the flange moment about 3x, because the flange moment at the rib is
`L (sqrt2 s_V - dx_L)`.

## 4. Installation

1. Measure first (section 8). Clean the flange with water and a little dish soap, not IPA, which is
   not safe on PC.
2. Fit heat-set inserts:
   * 4 x M4 in the interface;
   * 4 x M3 in the jaw, from the outside;
   * 2 x M4 in the outrigger boss.
   PETG at about 245 C, flush.
3. Slide the shoe into its pocket from the rail's bottom end. Thread the 4 x M3 x 10 cup-point set
   screws in until they just hold the shoe retracted.
4. Open the door to about 90 deg, so its top edge is in free air. Hold the mount above the door,
   **slot down over the strip's top end**, and slide it down 190 mm until the **cap rests on the
   flange's 35 deg top edge**. The heel rides on the bend and the ribs ride in the V.
5. Pinch the flange: tighten the 4 set screws evenly, crosswise, with a short-arm 1.5 mm hex key to
   about 0.05 N m each. That is roughly 50-80 N each, 200-320 N in total [E]. Check by eye that the
   mount seats on both ribs: it rotates about the bend until it does.
6. Turn the two foot jacks down until the felt pads touch the pane, then add **1/4 turn**
   (0.17 mm of preload).
7. Close the door slowly by hand:
   * it must close fully and latch on the magnets;
   * check by feel that the heel clears the frame corner (designed 0.6 mm).
8. Fit the head: 4 x M4 through its spine into the inserts. The jaw's set screws are reached along
   the jaw's outer face direction (-n). The head's spine does not block them, but tighten them
   before fitting the head anyway.
9. Run the proof test (section 6.6) with the luggage scale. Then mark the shoe and the set screws
   with paint so that slip and loosening show.

Removal is the reverse. Nothing is glued to the door.

## 5. Print plan

* **Material: Prusament PETG**, the user's choice.
  * PLA: no. HDT 55 C against a pane face at 35-45 C and an edge region at 45-55 C [E] leaves no
    margin, and the shoe preload would creep away.
  * PC Blend would be better (HDT 93 C), per `robot_and_materials.md` B5.
* **Orientation:**
  * The mount stands on its **cap end** (the z1 face, flat, full section) with the door's z axis
    vertical. The slot opens upward.
  * Why: the whole cross-section (slot, ribs, heel, V-lobe, outrigger) is drawn in XY, the most
    accurate axis. Every bending load (pull lever, rib, bridge, outrigger) lies in the layer plane.
    Only F_z and M_x cross the layers, and they are small (cap 59 N at proof).
  * No supports: the profile is an extrusion, and the insert holes (d 4.2 / 5.6) are short
    horizontal holes that bridge.
  * Size 114 x 47 x 189 mm; fits the Core One's 250 x 220 x 270.
  * Shoe: flat on its long side. Pads: flat.
* **Settings:**
  * `0.20mm STRUCTURAL @COREONE 0.4`, `Prusament PETG @COREONE`;
  * nozzle 250 C (CNC Kitchen's Z-strength peak is 245 C);
  * **5 perimeters** (2.25 mm walls), 30 % gyroid;
  * 100 % infill modifiers (cylinders d 12) round every insert and round the ribs (a 6 mm band
    along the V-lobe);
  * seam painted on the interface face's back corner, not on the ribs or the heel;
  * brim 5 mm, because the part is tall on a 114 x 47 footprint.
  * Not sliced yet: time and mass to be confirmed with PrusaSlicer 2.9 profiles.
* **Edges:** chamfer the slot's bottom end 1 x 45 deg as a lead-in, and round the outrigger's outer
  corners. Both are to do in the build script; the CAD has sharp edges.
* **Hardware:**
  * 4 x M4 heat-set insert 8.1 long (interface) and 2 more (jacks);
  * 4 x M3 x 5.7 insert;
  * 4 x M3 x 10 cup-point set screw (A2);
  * 2 x M4 x 16 set screw;
  * 2 x felt disc d 16 x 1.5, self-adhesive.

## 6. Load path and hand calculations

Loads are `loads_and_physics.md` s.8 at the bar centre (-454, 30, 146):
* design: F_y +-45 N, F_x +-45 N, F_z +-20 N plus weight;
* proof: +70 / -70 N in y, -70 N in x, -45 N in z;
* fuse target: 120-150 N.

Weight is taken as 0.30 kg (mount plus head, est.), i.e. 2.9 N. Rail contact length L = 171 mm.
Every number below is printed by `loads_B.py` [C], from inputs that are estimates unless tagged.

### 6.1 Pull (+F_y): why B needs the foot, and what the door sees

Plan-section statics with three bodies: the mount (rigid), the strip (1 mm steel U) and the pane.

* **Mount plus strip as one body.** The pane can push on it at two places:
  * the leg's inner face, a -y bearing at the leg resultant x_L in [-353.6, -340.2];
  * the foot, +y at x_f = -255.

  Equilibrium:

  `R_foot = F_y (454 + x_L)/(x_f - x_L)` and `L_leg = F_y + R_foot`

  At 45 N and x_L -349: R_foot 50 N, L_leg 95 N.

  The lever needs the foot. Without it, the only way to take the moment is the pull rib against
  the shoe across the flange, which gives a flange moment of `F_y x 100 mm`, about 300 MPa at
  45 N.
* **The strip on its own.** The mount can only pull it at its inner face. The rib at s_V pushes it
  along +n. The heel pushes the bend along +x, through B, so it adds no moment about B. The leg
  resultant must stay on the leg, which needs a counter-moment from the shoe on the outer face at
  s_S > s_V:

  `M_flange(s_V) = S (s_S - s_V) = L_leg (sqrt2 s_V - (x_L - x_B))`
  `V = S + sqrt2 L_leg`, `H_heel = L_leg`

  The flange moment depends only on how deep the bearing rib sits; s_S only sets the contact
  forces. With s_V 15 and s_S 23.3:

  `sigma_flange = 6 M / (L t^2) x 1.3` (the 1.3 is an end factor for the rail's ends [E])

| F_y | R_foot | L_leg | V_rib | S_shoe | sigma flange, t 1.0 (x_L -345 / -349 / -353) | sigma flange, t 0.9 | pane couple |
|---|---|---|---|---|---|---|---|
| 12.5 (D2 service peak) | 14 N | 27 N | 90 N | 53 N | 16 / 20 / 24 MPa | 25 MPa | 1.3 N m |
| **45 (design)** | 50 N | 95 N | 325 N | 191 N | 57 / **72** / 86 MPa | 89 MPa | 4.7 N m |
| **70 (proof)** | 78 N | 148 N | 506 N | 297 N | 89 / **112** / 134 MPa | 139 MPa | 7.4 N m |
| 120 | 134 N | 254 N | 868 N | 508 N | 153 / 192 / 229 MPa | | 12.6 N m |

* **First yield of the flange** (yield 180 / 240 / 300 MPa [E], grade unknown):
  * nominal (x_L -349, t 1.0): 112 / 150 / 187 N;
  * **worst (x_L -353, t 0.9): 76 / 102 / 127 N.**
  * Compared with the 70 N proof, the worst-case margin is **1.09 to 1.8**. It is uncomfortable,
    but it is a spread load. It agrees with `loads_and_physics.md`: 120-200 N for a load spread
    over 50 mm, and a point at the tip fails at 59-98 N.
* **Leg** (cantilever from the bend, resultant dx_L): 2-30 MPa at 45 N. Not critical.
* **Pane** (3 mm, PC or PMMA), local plate bending from the foot couple R_foot (x_f - x_L):
  * at 45 N: 18.4 MPa if the width is only the rail (171 mm), 11.9 MPa with a 45 deg spread
    (265 mm);
  * at 70 N: about 29 MPa (171 mm).
  * PC (yield 60-65 MPa [D]) is fine. **PMMA is at its craze range (10-20 MPa sustained, higher
    short-term)** at the proof load. Proof only if the pane is PC, or hold the proof to the design
    load.
  * Each foot pad (2 pads, 25 N each at 45 N): about 3.5 MPa local (Roark).
* **Is any of this inherent to B?** The pane moment is not. Any mount with a bar 100 mm beyond the
  edge must put about F_y x 105 mm into the pane somewhere. The flange stress is specific to B: it
  comes from having to pull on a 1 mm sheet instead of through a screw.

### 6.2 Push (-F_y): why B fails alone

The foot can only push, so it lifts. The mount's moment about the bend is
`|F_y| x (x_B - x_bar) = |F_y| x 100.4 mm`, i.e. 4.5 N m at 45 N and 7.0 N m at 70 N. It must go into
the strip. The strip can only pass it to the pane as pliers round the edge: the leg end on the
inner face, and the bend's inner top on the outer face, with a 13.4 mm arm.

| F_y | leg-end force | bend on the pane | sigma in the U (L 171, t 1) | tape tension if the 1 mm bend gap is open (top pad only, 722 mm2) |
|---|---|---|---|---|
| -12.5 | 94 N | 106 N | 44 MPa | 179 N (0.25 MPa) |
| **-45** | 337 N | 382 N | **159 MPa** | **645 N** (0.9 MPa) |
| **-70** | 525 N | 595 N | **247 MPa: yields** | 1004 N |

Generic foam tape holds about 105 N in tension for one pad; VHB-class about 440 N (scaled from
`loads_and_physics.md` s.6). In the CAD the bend's inner top stands 1.0 mm off the pane's outer face,
so the pliers only close after the tape has stretched. **On a glued handle a -45 N push peels the
handle. On a screwed handle,** the one Prusa screw inside the rail (z 131.5) carries about 400 N
through a plate of unknown strength. I cannot verify that, and it is above the PMMA pane's
out-of-plane limit (270 N) if the plate does not spread the load.

**Fix: the cheapest addition is one M3 through the existing hole**, as in section 0:
* screw tension `|F_y| x 100.4 / 12` (arm from the screw to the heel and bend), i.e. 380 N (design)
  and 590 N (proof);
* insert pull-out about 1 kN in PETG [F, CNC Kitchen PLA data], a margin of 1.7 at proof;
* the screw itself is good for 3 kN.

### 6.3 Radial (F_x +-45 N, proof -70 N)

* **-x (outward):** the bridge bears on the flange's tip end. That puts the flange in plane
  compression of 0.26 MPa.
* **+x:** the heel bears on the bend.
* **Either way** the strip passes the load to the pane through the tape in shear (0.03 MPa over
  1420 mm2; generic short-term about 0.15 MPa, i.e. 210 N) or through the two screws (screwed
  version). That is fine for short loads. **The tape's sustained rating (2.4 N) must not carry
  anything permanent.** B only puts its weight and preload on it, not a sustained x load.
* M_z from the 18 mm y offset: 0.8 N m. It is shared by the foot and the ribs.

### 6.4 Vertical (F_z)

* **Down: form fit.** The cap bears on the 35 deg top edge with N = F/cos 35:
  * 28 N at the 20 N design load;
  * 59 N at the 45 N proof load;
  * 128 N in case A6 (a person leaning, 100 N down).

  Bearing on a 1 mm edge over about 10 mm: 3 / 6 / 13 MPa. PETG is fine, but in case A6 the edge
  may print a groove into the cap.
* M_y = F_z x 100 mm (2.0 N m at 20 N; 9.9 N m in A6) goes into the pane's plane as an x-couple
  between the heel and the ribs and bridge over the rail: 18 N, or about 87 N in A6. That is form
  fit, and the pane is stiff in its own plane.
* **Up: friction only.** Friction = 2 mu S0, from the pinch preload S0 on both faces.
  * Demand: 20 N - 2.9 N weight = 17 N.
  * At S0 = 200 N: 60 N (mu 0.15), 100 N (0.25), 140 N (0.35) when new. **42 / 70 / 98 N after a
    30 % preload loss** (PETG relaxes about 11.5 % a week in a compression-creep study [F]; 30 %
    assumed for months at 35-45 C [E]). Margin 2.5 to 5.7.
  * At S0 = 100 N and mu 0.15 it falls to **1.2 after creep**, so the preload matters: re-check the
    set screws monthly.

**Friction coefficients.** I found no published value for PETG on painted (powder-coated) steel.
* Polymer-on-dry-steel reference values: polyethylene 0.2, polystyrene 0.3-0.35
  ([Engineering ToolBox](https://engineeringtoolbox.com/friction-coefficients-d_778.html)) [D];
* PETG static 0.30-0.40, dynamic 0.25-0.35 in a Prusa forum compilation with no test method
  ([forum](https://forum.prusa3d.com/forum/english-forum-general-discussion-announcements-and-releases/friction-coefficient-and-hydroscopic-tendencies))
  [F];
* a study of printed PETG friction exists, but its abstract gives no numbers
  ([Aviation 2023](https://jest.vgtu.lt/index.php/Aviation/article/view/20650)).

**Used: 0.15 (design lower bound), 0.25 (nominal), 0.35 (upper).** Unverified: a 5-minute incline
test with a printed coupon on the handle settles it (section 8).

### 6.5 The mount itself (PETG; XY yield 47 MPa, Z 18 MPa [D])

| Section | At 45 N | Margin vs XY yield |
|---|---|---|
| Outrigger root (8 x 171): R_foot x 75 mm = 3.8 N m | 2.1 MPa | 22 |
| Bridge (6 x 171): V x 13 mm = 4.3 N m | 4.2 MPa | 11 |
| Interface: M_z = 45 x 92 = 4.1 N m over rows 24 apart | 86 N per M4 insert, in tension | insert about 1.5 kN [E]: 17 |
| Rib s15, Hertz line contact R1.5 on steel (E* 2.0 GPa) | p_max 28 MPa (35 MPa at proof) | local; PETG compressive yield about 55 [E] |
| Heel, Hertz on the bend R3 | 11 MPa | |
| Shoe rib, R1 | 27 MPa | |
| Set screws | 48 N each | inserts about 1 kN |
| Cap on the 35 deg edge | 3-13 MPa | |

The mount is overdesigned for strength. Its sections are sized for stiffness (the foot must not
bend away) and for printability. **It is not a fuse.** At 120 N the flange is at 153-229 MPa while
the outrigger is at 5.5 MPa. So B as drawn breaks the door first. A fuse at 100 N or less belongs
in the head or the interface (concept C), and for the push case it would have to be at about 50 N,
below the 70 N proof. These two requirements conflict until the screw addition is made.

### 6.6 Proof test (from `loads_and_physics.md` s.8, adapted to B)

Hold each load for 30 s, using the luggage scale at the bar centre.

| Test | Load | Pass |
|---|---|---|
| Pull | +70 N (door held shut by hand) | no slip over 0.5 mm, no paint crack at the flange's rail ends, no set |
| Down | -45 N | as above |
| Outward | -70 N | as above |
| Push | -70 N | **do not run on B without the screw addition.** It is predicted to yield the U and, on a glued handle, peel the tape |

For PMMA panes, run the pull at 45 N only.

### 6.7 Sustained loads (creep case)

* Weight: 2.9 N on the cap, and M_y 0.3 N m as an x-couple.
* Preload: about 200-320 N pinching the flange tip. Steel is at no bending stress from it, because
  the contacts are opposite each other. PETG is in contact compression at about 20 MPa on R1 / R1.5
  ribs.
* Foot jack preload: about 5 N.
* PETG at a 35-45 C surface is 23-33 K below its HDT. The rib crests will flatten slowly and the
  preload falls; that only affects the up-direction friction. **Long-term creep is unverified:**
  run the creep coupon from `robot_and_materials.md` B5.

## 7. Tolerance sensitivity

| Variation | Effect | Handled by |
|---|---|---|
| Flange angle 43..47 deg | The mount rotates about the bend centre (the heel is tangent to R3), so the ribs still seat. **The bar centre moves +-3.6 mm**, mostly in y. The foot moves +-3.5 mm in y. The floor's clearance to the plate changes +-0.4. | Jacks +-4 mm. The bar position must be calibrated (marker to bar), which the sim's 2-6 mm detection chain does not. |
| Sheet 0.9..1.1 | Rib/heel gaps +-0.1; shoe travel 1.0-1.3 (stroke 2.1). Flange stress x1.23 at 0.9. | Shoe; stress table |
| Handle bowed (forum: "not always straight") | Bow over the 171 mm rail = (171/430)^2 = 0.16 of the full-length bow. A 2 mm bow gives 0.32 mm, above the 0.25 rib gap, so the slide gets tight. | Slide with the shoe loose. **Kill if the bow is over 3 mm.** |
| Tape stack-up (strip 0..1 mm lower or the door 0.5 out) | The heel face covers y 2.9..6.3 and the bend centre y 3..4, so the contact stays on the face. The frame gap of 0.61 can shrink to about 0.1. | Measure; reduce `z1` or chamfer the heel's bottom-top corner |
| Prusa's plate taller than y 12 | V-lobe clash | Kill / raise `y_floor` (each mm costs about 1.4 mm of s_V, i.e. +9 % flange stress) |
| Gen 2 differs from the Core One CAD | Everything | Measure (section 8) |

## 8. What to measure on the real door before printing

1. **Handle variant:** glued (foam pads) or screwed (plate in the V, two M3 x 8rT). This decides
   section 3 and the -y risk.
2. **Flange profile:**
   * angle to the pane (protractor app or a printed 45 deg gauge);
   * height of the flange tip above the pane (STEP: 18.45);
   * sheet thickness (calipers at the tip);
   * bend outer radius;
   * tip z range and the 35 deg top-cut geometry (top of the door to the tip end: STEP 16.6 mm);
   * straightness (a straight edge along the tip; bow at mid-length).
3. **Plate**, if present: thickness and column height above the pane (must be y 11.5 or less, i.e.
   6.5 mm or less above the pane's outer face), and its width across the V.
4. **Gap from the bend to the frame corner** with the door shut (STEP: 2.18), and the free space in
   front of the frame above the door (the cap reaches z 249.4, 1.3 mm above the door's top edge).
5. **Pane material (PC or PMMA) and thickness.** This decides whether the 70 N pull proof is
   allowed.
6. **Friction:** print a 20 x 20 PETG coupon with the rib texture, lay it on the handle's flange
   held level, tilt it, and read the slip angle (mu = tan angle). Five readings.
7. Magnet breakaway and hinge friction, per `loads_and_physics.md` s.7.

## 9. Failure modes, in the order they occur (rising load)

| # | Mode | Where | Load at the bar (est.) | Door damaged? |
|---|---|---|---|---|
| 1 | Handle peels (glued) or the U yields under a push | strip-to-pane joint | **-F_y about 7-30 N** (tape tension 14.3 x F_y against a capacity of 105-440 N) | **yes** (handle off; recoverable by re-taping) |
| 2 | Up-slip of the rail | rib and shoe friction | +F_z 20-60 N | no (the paint may scuff) |
| 3 | Flange first yield at the rail's ends | 1 mm flange | **+F_y 76-187 N** | **yes** (bent flange) |
| 4 | Pane crazes under the foot couple (PMMA) | pane, inboard of the edge | +F_y about 70-100 N | **yes** |
| 5 | Mount parts: rib crush, cap edge groove, inserts | PETG | over 300 N | no |

**What fails first is the door (1, 3, 4), not the gizmo.** This violates the brief's requirement
that the door must never be damaged. The screw addition removes mode 1. Modes 3 and 4 need a fuse
in the head, set at about 70-100 N.

## 10. Kill criteria (stop and switch to A or A+B)

* The real handle is glued **and** the robot cell can ever push the bar towards the printer at more
  than about 12 N. That includes braking at the end of a fast swing, the arm closing the door, a
  path mismatch (case f), a slam or a person. Section 6.2 shows these cases peel the handle. In my
  view this criterion is already met by the use case, so B alone is killed.
* Plate or column height above y 12 inside z 60..231.
* Flange bow over 3 mm, or flange angle outside 42..48 deg.
* Frame gap at the heel/cap corner under 0.3 mm on the real printer.
* Pane is PMMA, and the pull proof cannot be held below 20 MPa (that needs a longer foot span or
  rail).
* Measured PETG-on-handle mu below 0.12 (up-retention margin under 1 after creep).

## 11. Unverified (all of it)

* The Gen 2 door, handle, flange angle and thickness, and the plate (all from the original Core One
  STEP).
* The steel's yield (180-300 MPa assumed).
* Pane material and thickness; the tape type and capacities.
* The friction coefficients; PETG creep at 35-45 C; insert pull-out in PETG.
* Every load. The statics are 2-D, with an end factor of 1.3 and a uniform rail load, and no FEM.
* The print: not sliced. Mass and time are estimates. Printed fits are expected, not measured.
* The interface reading ("head on -x") and the head's mass (part of the 0.30 kg assumed).

What is verified, in CAD only:
* door closed: **0 overlap** with all 53 reference solids;
* smallest gaps: strip 0.083 (cap at the bend top, intended), ribs 0.35, heel 0.40, pane 0.92,
  front-right profile 0.61, magnet holder 2.60, seals 10.8, top profile 2.41;
* swept 0..135 deg about the real pin: **no clash**, and every minimum is at 0 deg (the mount
  moves away from the frame as the door opens);
* the placeholder head envelope keeps 8.1 mm from the frame.

These come from `check_B.py` (`out/check_B.json`).
