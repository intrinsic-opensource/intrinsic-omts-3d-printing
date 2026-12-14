# Door CAD forensics: Prusa Core One door, handle strip, hinges, magnets, frame

> **Note (2026-12-09):** the geometry generator scripts this document names (`build_A/B/C/D/E.py`, `build_D_rev0.py`, the FEM geometry builders `fem_geom.py` / `blade_geom.py`, `cad/scripts/01_import_step.py`, `02_export_parts.py`, `05_export_region.py`, `export_sim_meshes.py`, `make_tests_E.py`) and the `cad/work/` cache were removed from the repo at the user's request. Their outputs (STEP/STL/3MF, JSON, renders) are kept. Backup of every script and of `cad/work/`: `/home/berti/door_gizmo_generators_backup.tar.gz` (outside the repo). Scripts that still read `cad/work/` (the `check_*`, `render_*` and `cad/scripts/03..09` analysis scripts) need it restored from that backup before they can run again.

Source: `~/Downloads/core_one_assembly.step` (61 MB; STEP header name
`C1 A5 - Printables.step`, 2025-12-11, Autodesk exporter). This is the
**original Core One** assembly, not the Core One+ (Gen 2): every number below
is for that CAD and is **unverified on the real Core One+**.
Method: the whole STEP was loaded headless in FreeCAD 1.1.4 (46 s, 541 solid
bodies; no fallback to the OBJ files was needed), each body exported as B-rep
in the repo's door_link frame, and measured with B-rep slices, face
analysis, `distToShape` and boolean intersections (scripts in
`../cad/scripts/`, numbers in `../cad/work/*.json`).

Confidence tags: **[S]** measured from the STEP B-rep, **[O]** measured from an
OBJ mesh, **[E]** estimated (assumption stated), **[F]** forum/brief claim, not
checked here.

## 0. Headline numbers (door_link frame, mm, door closed)

| Item | Value | Tag |
|---|---|---|
| Pane | 360.30 (x -353.603..6.697) x 460.90 (z -212.76..248.14) x **3.00** (y 2.0..5.0), corners R1.0 | S |
| Handle strip | one 1.0 mm bent sheet, full pane height z -212.81..248.19 (461.0); outermost x **-356.603** | S |
| U-bend | centre (-353.603, 4.000), inner R **2.0**, outer R **3.0**, wraps 225 deg | S |
| Inner leg | y 1.0..2.0, x -353.603..-340.232 (13.37 flat), behind the pane's inner face | S |
| Outer flange | straight, **45 deg** to the pane, 24.5 long, tip x -337.69..-338.40, y up to **23.445** = **18.45 proud** of the pane's outer face; tip runs z -196.18..231.56 | S |
| Adhesive | two pads 15 x 54 x 1 (x -355.23..-340.23, z 118.69..172.69 and -137.31..-83.31), modelled inside the strip part; bond area on the pane **1420 mm2** total | S |
| Holes | pane: dia 3.2 hole at (x -344.90, z 131.50) and 3.2 x 5.7 slot at (x -344.90, z -106.93), matching dia 3.2 holes in the strip's leg | S |
| Hinge pin axis | **(x 4.446, y 3.276)**, not at door_link's origin; bores dia 2.05 / 2.10, pin not modelled (dia 2 assumed) | S / E |
| Hinge z | top: door half z 157.28..208.29, frame half 168.99..196.59; bottom: -172.72..-121.71 / -161.01..-133.41; knuckle centres z 182.79 / -147.21 | S |
| Hinge range (CAD) | pane meets the front-left frame profile at **174.9 deg** | S |
| Magnet holders | x -357.79..-338.79, y -6.30..0.50, z 169.78..195.78 and -160.22..-134.22 (centres 182.78 / -147.22); slot for a 20x6x2 magnet; magnets **not modelled** | S / E |
| Magnet gap closed | holder face (y 0.50) to strip leg (y 1.0): **0.50 air**; magnet face to steel >= 2.4 (1.9 plastic + 0.5 air) | S / E |
| Gaps closed | pane-seals 0.30; strip leg-frame front face 1.30; strip bend-frame corner ridge **2.18**; pane bottom-display bar 0.25; strip bottom-display bar 1.59 | S |
| Door mass | **0.76 kg** (pane 594 g at 1.20 g/cm3, strip 151 g steel 7.85) | E |
| Repo door.obj | faithful tessellation of the STEP pane + strip (with pads) + all four hinge halves: mesh-to-STEP max **0.0008 mm**, STEP-to-mesh max 0.026 (pane, strip) and 0.086 (hinges) | S/O |

## 1. Part names in the assembly

Assembly root `C1 A5 - Printables v4`. Czech names translated.

| Role | STEP product (instance label) | Notes |
|---|---|---|
| Door assembly | `Sestava dvere v4.5 LP` ("Door assembly v4.5 LP v54") | contains the five items below plus 6 hinge screws |
| Pane | `Plexi dvere LP A13` / body `plexi dvere` ("door plexi") | |
| Handle strip | `MADLO_HARD` ("Madlo plechove A6 v56" = "sheet-metal handle", rev A6) | 3 solids: the sheet + 2 adhesive pads |
| Hinges | `Panty` ("hinges"): `Pant vnejsi A9 v21` x2 ("outer hinge", the **door half**, screwed to the pane), `Pant vnitrni A7 v14` x2 ("inner hinge", the **frame half**) | printed parts |
| Hinge screws | `M3x6T (ISO 7380-1)` x6 (`92832A215` button-head Torx): 4 through the pane into the door half, 2 fixing the frame halves | |
| Magnet holders | `Drzak magnetu E1 v25` x2 ("magnet holder") in `Box assembly A2 v56`, each with an `M3x4rT (ISO 7380)` screw and a `DIN 562` square nut | magnet itself not modelled |
| Door seals | `Tesneni dveri bocni A1` x2 ("door seal, side"), `Tesneni dveri horni A1` ("door seal, top") | 6 x 2 mm strips on the frame |
| Frame at the free edge | `Profil predni pravy A4 v15` ("front right profile"), `Profil kratky uni v1.3 v35 (3)` (front top), `Profil spodni predni A4 v36` (front bottom), `Profil kratky uni v1.3 v35 (2)/(4)` (right top/bottom) | 1.0 mm sheet metal |
| Side at the free edge | `Bocnice prava zapustena A9 v53` ("right side panel, recessed"), `Plexi kryt bocni A6 v24 (1)` / `plexi prave001` (right side window, z 115..248.5) | |
| Below the door | `Display bar A5 v36` (`SOLID021`), LCD holder and knob | |
| Frame at the hinge | `Profil predni levy A4 v23` ("front left profile") | stops the door at 174.9 deg |

STEP material tags are exporter defaults ("Steel", 7850 kg/m3 for the pane,
the printed hinges, the magnets, the strip...), so they carry no material
information [S]. The material hints are the names: the strip is "plechove"
(sheet metal); the door is held by magnets acting on it, so it is
ferromagnetic steel [E] (forum reports agree [F]).

## 2. Orientation, handedness and the door_link mapping

* STEP axes [S]: +X to the printer's right seen from the front, +Y from the
  front (door at y_step -210..-207) to the back, +Z up; the door is closed.
  The free edge (handle) is at x_step +182.6 (**right, seen from the front**),
  the hinges at x_step about -170 (**left**). The door opens towards the user.
* door_link (repo) = rotation by 180 deg about Z, then a translation [S]:
  `x_dl = -x_step - 174`, `y_dl = -y_step - 205`, `z_dl = z_step - 214` (mm).
  This is exactly the repo's `door.obj` + (-0.174, -0.205, -0.214) m: the
  repo mesh is the STEP door turned 180 deg about Z (section 12). It is a
  proper rotation, not a mirror.
* In door_link: x = 0 is where the sim puts the hinge axis, the free edge is
  at x -353.603 (pane) / -356.603 (strip), +y points out of the pane towards
  the user (outer face y = 5.0, inner face y = 2.0), +z up. Opening the door
  is a rotation by **-theta about +z** through the real pin axis (4.446,
  3.276); the free edge moves to +y.
* Derived: with the door closed the SDF's base_link is
  `x_b = -x_step, y_b = -y_step, z_b = z_step + 65` (the rubber feet's
  bottom is at z_b 0.7) [S + SDF].

## 3. Pane [S]

* Flat, 3.00 thick (y 2.000..5.000), 360.30 wide (x -353.603..6.697), 460.90
  tall (z -212.760..248.140), all four corners R1.0. Volume 495 146 mm3.
* Hinge side: two rectangular notches 10.70 deep (x 6.697 to -4.003) and
  44.70 tall (z 160.34..205.04 and -169.66..-124.96), inner corners R0.6;
  four dia 3.2 screw holes at x -9.603, z 196.69, 168.69, -133.31, -161.31.
* Free edge: a dia 3.2 hole at (x -344.903, z 131.50) and a 3.2 wide slot
  z -109.783..-104.083 (5.7 long, centre -106.933) at x -344.903, 8.70 from
  the pane edge. Both line up with holes in the strip's leg (section 4) and
  lie under the adhesive pads. No fastener is modelled in them. Whether the
  real door has them is **unverified**: if it does, they are an attachment
  point that needs no drilling.
* Material: not given by the STEP. Assumed PC or PMMA, 1.20 g/cm3 [E]
  ("plexi" in the name is a generic Czech word for clear sheet).

## 4. Handle strip `MADLO_HARD` [S]

Cross-section at mid-height (z 17.69; `../cad/reference/handle_profile.json`,
plan sections `../cad/reference/plan_section_z*.png`):

* Sheet thickness **1.00** everywhere (leg y 1..2, bend R2/R3, flange faces
  1.00 apart).
* **U-bend**: centre (-353.603, 4.000), i.e. on the pane's edge plane; inner
  R 2.00, outer R 3.00; it wraps 225 deg (from the leg at -90 deg round to 135
  deg). Outermost point x -356.603 (3.00 beyond the pane's edge). The bend's
  inner gap is 4.0 across (y 2..6) for a 3.0 pane: with the leg touching the
  pane's inner face, the bend clears the pane's edge face by 2.0 and its
  outer face by 1.0.
* **Inner leg**: flat, y 1.0..2.0, x -353.603..-340.232 (13.37 from the
  bend, 16.37 from the strip's outermost x), lying on the pane's inner face
  (in the CAD; see the pads below). Full length z -195.90..231.28; beyond
  that the leg tapers at 45 deg to a 4.0 wide tab (x -353.60..-349.60) and
  ends with a 45 deg chamfer at z -212.81 / 248.19.
* **Notches in the leg** (trapezoidal "V" cut-outs in its free edge): four,
  7.0 deep (leg edge cut back from x -340.232 to -347.232), 45 deg flanks,
  3.31 flat bottom, R1 corners, about 19 wide at the edge, centred at
  z **182.78, 108.79, -73.41, -147.40**. They clear the magnet holders'
  screw heads (z 182.78, -147.22) and a frame screw head (z 109.0), with
  0.87 to spare; -73.41 has no counterpart: the strip is symmetric about
  z 17.69, so it fits either way up.
* **Holes in the leg**: dia 3.2 at (x -345.232, z 230.19) and (x -345.232,
  z -194.81), and at (x -344.901, z 131.50) and (x -344.901, z -106.93); the
  last two match the pane's hole and slot.
* **Outer flange**: leaves the bend tangentially at 45 deg to the pane, a
  straight 24.50 leg; inner face on the line y = x + 360.432, outer face
  y = x + 361.846. Tip (1.0 end face) at x -337.694..-338.401, y
  22.738..23.445. Projection beyond the pane's outer face **18.445**. The
  V-shaped channel between the flange and the pane's outer face is open
  towards the hinge: 1.83 high at the pane edge (x -353.6), 10.4 at x -345,
  17.7 at the tip (x -337.7).
* **Flange ends**: the flange's corners are cut off at 35 deg to the
  horizontal (in the flange plane), so the root runs the full z -212.81..
  248.19 while the tip runs only z -195.36..230.74 (plus R1 corner rounds:
  -196.18..231.56, 427.7 long). No end caps: every end of the strip is open.
* **One body**: the sheet is one solid (19 190 mm3, area 39 414 mm2). The
  part also holds two separate pad solids (below). No cut-outs in the flange
  or the bend.
* Mass: 150.6 g at 7.85 g/cm3 [E].

## 5. Attachment: adhesive pads [S], bond area

* The strip part contains two 15 x 54 x 1.0 boxes, x -355.232..-340.232,
  y 2.0..3.0, z 118.69..172.69 and -137.31..-83.31 (centres 145.69 and
  -110.31, symmetric about z 17.69), sitting on the leg's face y = 2.
  Unnamed in the STEP; they are the adhesive ("samolep" double-sided tape
  per forum reports [F]); thickness 1.0 suggests a foam tape [E].
* **CAD conflict**: the pads overlap the pane by 714.0 and 706.0 mm3 (the
  leg was placed on the pane with no room for the 1 mm tape). The bend's
  4.0 inner gap fits exactly pane 3.0 + tape 1.0, so in reality the strip
  sits 1.0 further in (-y) than the CAD shows, i.e. the leg at y 0..1 [E].
  Then the leg would overlap the magnet holders' faces (y 0.50) by 0.5, so
  either the door stands 0.5 further out (pane inner face at y 2.5) or the
  tape is thinner/compressed. **Unverified; measure the real stack-up.**
* Bond area (pad footprint on the pane, x -353.603..-340.232 = 13.37 by 54,
  minus the hole/slot they cover): **714.0 + 706.0 = 1420 mm2** [S]
  (pads 810 mm2 each; 1.63 of their 15 width lies inside the bend, off the
  pane). Leg-to-pane contact face, if it were all bonded: 5589.5 mm2 [S].

## 6. Hinges [S]

* Two hinges, each a printed door half (`Pant vnejsi A9`, screwed through the
  pane with two M3x6 button heads at x -9.603) wrapping a printed frame half
  (`Pant vnitrni A7`, one M3x6 into the frame at x -4.21, z 182.79 /
  -147.21).
* Pin axis: **x 4.446, y 3.276** (door_link), vertical; frame-half bore
  dia 2.05 (z 170.99..194.59 / -159.01..-135.41), door-half bores dia 2.10
  (z 160.49..170.79 + 194.79..204.89 and -169.51..-159.21 + -135.21..
  -125.11). The pin is not modelled; dia 2.0 assumed [E]. Hinge length
  51.0 (door half z 157.28..208.29 and -172.72..-121.71); knuckle gap 0.20.
* Range: rotating the door bodies about the pin axis (2 deg steps, then
  bisection to 0.05 deg), the first new contact is the pane against the
  front-left frame profile at **174.9 deg**. Two CAD interferences exist with
  the door closed and were excluded: each door half overlaps the front-left
  profile by 2.85 mm3 (corner at x 7.19, y -0.42) and that overlap changes
  3..45 mm3 over 0..135 deg (the printed hinge may rub the sheet edge;
  unverified), and each of the four pane screws' tips sits 6.6 mm3 in the
  hinge-side seal (soft; clear after 5 deg).

## 7. Magnets and their housings

* Two holders `Drzak magnetu E1` on the front-right frame profile, behind the
  strip's leg [S]: x -357.79..-338.79 (19.0), y -6.30..0.50 (6.8), z
  169.78..195.78 and -160.22..-134.22 (26.0); centres z 182.78 and -147.22.
  Each is held by an M3x4 button-head screw (head up to y 1.35) and a DIN
  562 square nut at x -343.79.
* Each holder has a slot open at the top, x -355.37..-348.97 (6.4), y -3.80
  ..-1.40 (2.4), z from 172.68 (bottom: -157.32) to the holder's top [S]:
  sized for a 20 x 6 x 2 block magnet [E] (the STEP's other magnets are
  `Magnet 20x6x2`). **The door magnets are not modelled**; the five
  modelled 20x6x2 magnets near the front are in the display bar and the
  bottom profile at z -242..-222, below the door, and do not act on it [S].
* What they act on [S]: the strip's inner leg (y 1..2) and bend, which cover
  the whole slot width (x -355.37..-348.97); the leg's notch at the holder
  (x > -347.23) is beside the slot, not in front of it. Gap when closed:
  holder face to leg **0.50**; magnet face (slot front wall, y -1.40) to the
  steel **2.40** if the magnet sits forward in its slot [E].

## 8. Clearances with the door closed [S]

Minimum distances (`../cad/work/measurements.json`, `clearances_closed`):

| Between | Gap | Where |
|---|---|---|
| pane inner face - side and top seals | 0.30 | seals y -0.3..1.7 at x -337.75..-331.75 and z 224.57..230.57 |
| pane inner face - frame front face (sheet) | 2.30 | frame face y -0.30 |
| pane - display bar (below the door) | 0.25 | x -331.4, z -212.8 (bar front y 2.7, top z -212.97..-214.40) |
| strip leg - magnet holder faces | 0.50 | y 0.50 vs 1.0 |
| pane - holder / frame screw heads | 0.65 | heads up to y 1.35 |
| strip leg - screw heads (in notches) | 0.87 | z 182.78, 109.0, -147.22 |
| strip - front-right profile front face | 1.30 | face y -0.30 |
| strip - front top profile | 1.30 | top end of the leg |
| strip bottom end - display bar | 1.59 | bar top z -214.40 at x -345 |
| strip bend - frame corner ridge | **2.18** | ridge R2, top y 2.18 at x -359.7 (2.45 only beyond the door's z range) |
| strip outermost x - printer's outermost side | 25.15 | x -356.60 vs -381.75 |
| strip leg end - side seal (in x) | 2.48 | x -340.23 vs -337.75 |

Frame shape at the free edge (plan sections): a 1.0 sheet profile whose
front face is y -0.30 behind the door, a ridge (R2, y 2.18) at x -359.7 just
beyond the strip's bend, then a 45 deg corner chamfer back to the side at
x -378..-381 (y < -21). Above the door's top edge and below its bottom edge
nothing stands in front of the frame's front plane (y > 2.45) near the free
edge; the frame's top and bottom profiles carry the same ridge (y 2.18..2.45)
at z > 249.6 and z < -248.

## 9. What is beside the free edge (gizmo region) [S]

Bodies within 150 mm of the box x -460..-356, y 5..38, z 100..250 (in front
of the pane's outer face; `../cad/work/neighbours.json`, 46 bodies):

* Within 5 mm: only the door itself (strip 0, pane 2.4), the front-right
  profile's ridge (2.55, at x -360.3, y 2.4, z 249.6), the front top
  profile's ridge (3.42), the top magnet holder (4.5, behind the pane plane).
* 8..60 mm: frame interior behind the front plane (y <= -1.5): XY plate,
  right belt tensioner and its screws, Z rod holder, smooth rods, light-bar
  holder, the right side panel and the right side window (28.3, both at
  y <= -23.3), the top plexi (35.9).
* ~147 mm: the right side's carrying handle (`Nosidlo_prave_A1`,
  `Side handle E1`) at x -357, y -140, z 74.
* Nothing in the STEP extends beyond x -381.75 (the printer's right side),
  and nothing stands in front of the frame's front plane (y > 2.45) beside
  the free edge. The spool holder (`Spoolholder E1`) sits at x -380..-300,
  y -232..-182, z -115..-66, more than 150 mm away; a spool on it, cables
  and anything next to the printer are not modelled.
* Note for the design: wrapping a clamp round the back of the bend is
  limited by the 2.18 gap to the frame ridge and the 1.30 gap behind the
  leg; the open space is in front of y 2.45 and beyond x -356.6.

## 10. Door mass and inertia [E]

Volumes [S] times assumed densities: pane 495 146 mm3 x 1.20 g/cm3 (PC or
PMMA, assumed) = 594.2 g; strip sheet 19 190 mm3 x 7.85 (steel, assumed) =
150.6 g; pads 2 x 810 mm3 x 0.80 (foam tape) = 1.3 g; door hinge halves
2 x 4 658.5 mm3 x 1.25 (PETG/PLA) = 11.6 g; four M3x6 screws 1.9 g.
**Total 759.6 g**; COM (x -206.2, y 4.6, z 17.7). Inertia about the COM
(kg m2): Ixx 0.0134, Iyy 0.0239, Izz 0.0106 (Ixy 0.0001). About the real
hinge axis: Izz = 0.0106 + 0.7596 x 0.2107^2 = **0.0443 kg m2**. Range for
other density choices: PMMA 1.18 -> 750 g; a 4 mm pane would be ~950 g.

## 11. Reference files (all door_link frame, mm)

Transform applied to every body: `x_dl = -x_step - 174, y_dl = -y_step -
205, z_dl = z_step - 214` (Rz 180 deg + translation).

* `../cad/reference/door_handle_region.step` (6.8 MB, 53 named solids; also
  `.stl`): whole pane, strip sheet, both pads, all four hinge halves and six
  hinge screws; enclosure bodies (frame profiles, side panel, plexi, seals,
  magnet holders and their screws/nuts, display bar, XY/Z frame plates, a
  foot) cut to x -416.6..-296.6, y -60..60, z -272.8..308.2 (60 mm round the
  strip). Motion parts left out. Re-imported in FreeCAD: names and
  coordinates intact.
* `../cad/reference/handle_profile.json`: strip and pane cross-section
  polylines at z 17.69 (arcs every 2 deg) plus the exact lines/arcs.
* `../cad/reference/plan_section_z0.png`, `plan_section_z100.png`
  (dimensioned), `plan_section_z115_sim_gizmo.png` (the sim's lower mount
  and arm over the real strip), `plan_section_z182.8_magnet.png`.
* `../cad/reference/view_outer_oblique.png`, `view_outer_closeup_top.png`,
  `view_inner_oblique.png` (frame hidden: leg, notches, holes, pads, magnet
  holders, seals), `view_inner_closeup_top.png`.
* Scripts `../cad/scripts/01..09_*.py` regenerate everything (FreeCAD
  `freecad.cmd <script>`, Blender for 07). `../cad/work/` (48 MB) is a
  regenerable cache (FCStd, per-body BREP, meshes, JSON results).

## 12. Repo `models/printer/door.obj` versus the STEP

Method (`../cad/scripts/08_compare_obj.py`, `../cad/work/obj_compare.json`):
door.obj (metres) mapped by `1000 v + (-174, -205, -214)` (the SDF's
`door_visual` pose), then compared with the STEP bodies in both directions.

* `models/printer/door.obj` and `~/Downloads/printer_prusa_door.obj` are the
  same mesh: the Downloads file is in STEP axes and mm, the repo file is it
  turned 180 deg about Z and scaled to metres (nearest-vertex distance
  0.00085 mm) [O].
* Mesh to STEP: all 6790 vertices lie on STEP surfaces, max **0.0008 mm**
  [S/O]. STEP to mesh (point-to-triangle, dense B-rep samples): pane max
  0.009, strip max **0.026** (the bend, tessellation chord), pads 0.0003,
  hinge halves max 0.086 mm [S/O]. **The repo mesh is a faithful copy**: max
  deviation 0.09 mm, under 0.03 mm on the pane and strip.
* What it contains: the pane, the strip with its two pads, and all four
  hinge halves, including the two frame halves (`Pant vnitrni`) that do not
  move with the real door. Not in it: hinge screws, hinge pin, magnets and
  holders, seals, frame. Bounding box x -356.603..8.272, y -6.3..23.445,
  z -212.81..248.19.
* The mesh inherits the STEP's CAD conflict: pads inside the pane (section 5).

## 13. Discrepancies with the simulation (`3d_printer.sdf`, `src/core/door.py`, BRIEF)

| Constant (sim) | Sim value | STEP value | Effect |
|---|---|---|---|
| `door_hinge` axis = door_link origin | (0, 0) | pin at **(4.446, 3.276)** | every door-frame point swings about a centre 5.5 mm off: up to 2 sin(theta/2) x 5.5 = **10.2 mm** position error at 135 deg; free-edge radius 361.05 (strip) not 356.6 |
| `door_pane_col` | 360 x 5 x 460 at (-174, 5, 20): x -354..6, y 2.5..7.5, z -210..250 | x -353.6..6.7, **y 2.0..5.0** (3.0), z -212.76..248.14 | 2 mm too thick, outer face 2.5 too far out, 2.76 mm too high at the bottom; 418 cm3 of the box is not pane, 86 cm3 of pane is outside it |
| strip / flange collision | none | flange to y 23.45 over z -212.8..248.2 | the planner does not see the 18.45 mm flange |
| `PANE_EDGE_X` | -0.354 | pane -0.353603, strip **-0.356603** | handle edge 2.6 mm further out |
| `OUTER_FACE_Y` (marker plane) | 0.0075 | **0.0050** | a marker stuck on the pane is 2.5 mm nearer the pane than the sim says (plus sticker thickness) |
| door mass / COM | 0.45 kg, COM (-174, 23.5, 18) | ~**0.76** kg [E], COM (-206.2, 4.6, 17.7) | COM y 23.5 is outside the door; real COM is 32 mm nearer the free edge |
| door inertia | diag (0.0079, 0.0128, 0.0049); about the axis ~0.0188 | diag (0.0134, 0.0239, 0.0106) [E]; about the axis **0.0443** | 2.4x the sim's swing inertia |
| sim mounts (x -358..-342, y 3.5..22, z 115/235 +-8) | | | each overlaps the pane by 278.5 mm3 and the strip by 342 (bottom) / 298 (top) mm3 |
| sim arms R6 at y 16 from x -344 | | flange crosses y 16 at x -344.4..-345.9 | arms overlap the strip by 99 / 89 mm3; the D plane y 16 is inside the flange's reach (y up to 23.45) |
| top arm z 235 | | flange tip ends at z 231.56; flange tapers from z 231.6 to 248.0 | the top arm sits on the flange's tapered end |
| lower arm z 115 | | top pad starts at z 118.69; leg notch at z 108.79 (99.3..118.3) | |
| door visual mesh | frame-side hinge halves on door_link | `Pant vnitrni` is fixed to the frame | they swing with the door in the sim (visual only) |
| `col_front_left_bezel` (door_link x -372..-336, y -17..3) | front at y 3.0 | frame front face y -0.30, ridge 2.18, 45 deg chamfer beyond x -359.7 | the box overlaps the closed pane and leg; near x -362..-372 it is up to ~11 mm proud of the real chamfer |
| `col_left_wall` (door_link x -382..-362, y up to 3) | | real side x -378..-381.75 only for y < -21; chamfer in front | the "7.5 mm to col_left_wall at the grasp" clearance is conservative near the corner |
| BRIEF "outer radius about 3.5" | 3.5 | **3.0** (inner 2.0) | |
| BRIEF "pane 365 x 461" | | pane 360.3 x 460.9; with the strip 363.3 wide | |
| BRIEF "strip z -196..231 (428)" | | flange tip -196.18..231.56; bend and leg -212.81..248.19 (461.0) | |

## 14. Open questions (all unverified)

1. Core One+ (Gen 2) versus this original Core One CAD: pane thickness,
   strip shape, magnet positions may differ. Measure the real printer.
2. Is the real strip bonded with 1 mm tape (pads) and does the real door
   have the dia 3.2 hole and slot near the free edge (8.7 from the edge, at
   z 131.5 and -106.9)? A photo with a ruler or a caliper check settles it.
3. Real magnet grade and force (not modelled; pockets fit 20 x 6 x 2).
4. Pane material (PC or PMMA) and thickness (CAD 3.0).
5. Whether the printed door hinge half rubs the front-left profile (CAD
   overlap 3..45 mm3) and what the real opening limit is (CAD 174.9 deg).
