# Door gizmo: shared brief (read this first)

Goal: a printable, bolt-on "gizmo" that lets the reBot arm open the door of a
real Prusa Core One+ (Gen 2) by grasping a free-spinning bar. It exists today
only as a simulation model (`models/printer/3d_printer.sdf`, constants in
`src/core/door.py`, behavior in `src/behaviors/open_door.py`, notes in
`research/HANDOFF.md` 5f). The printer is tended by a low-cost Seeed reBot arm
with a 2-finger pinch gripper. Everything so far is simulation only; nothing
below about the real printer is verified unless a source says so.

Work folder: `research/door_gizmo/` (this folder). Subfolders: `facts/` (fact
sheets), `cad/` (models, scripts), `slicer/` (slicer projects), `reviews/`.
Do not commit or push anything. Do not touch files outside this folder except
temporary files in your scratch area. Simulation-only: never command a robot.

## The gizmo as simulated (door_link frame; mm; x runs from the hinge axis, x=0, to the free edge at about x=-356.6; y is out of the pane towards the user; z up)

* Two horizontal arms, cylinders D12 x 110 long, axes at y=16, z=235 and z=115
  (120 apart), spanning x=-344..-454, i.e. out of the free edge by about 97 mm.
* Two mounts (boxes 16 x 18.5 x 16: x, y, z) at x=-350, y centre 12.75
  (y 3.5..22), z=235 and z=115, bridging from the pane to the arm axes.
* Two corner spheres R8 at x=-454, y=16, z=235 and z=115.
* A turning bar between the corners: rectangular prism 40 x 16 x 100 mm, free to
  rotate 360 degrees about the vertical axis through (x=-454, y=16); 2 mm gap to
  each corner; yawed 62.7 deg at rest. The gripper closes across the 16 mm side.
  Grip frame (bar centre): x=-454, y=16, z=175. Simulated bar mass 0.1 kg, pivot
  friction about zero.
* Why: the robot's base is on the opposite side of the printer from the hinge;
  the pane must never be between the robot and the bar at any door angle, so the
  bar hangs 100 mm beyond the free edge. The door is swung 0..135 deg in one
  blended joint motion; the gripper keeps its orientation while the bar turns.
* The reBot gripper (simulated): open gap 100 mm (+-50 mm per finger), finger
  length about 50 mm with flat pads; the tool goes 15 mm past the bar centre.
  Position accuracy budget at the handle: the sim's detection chain gives 2-6 mm
  (hand-eye, marker placement); side clearance of the bar between open fingers is
  7.5 mm per side if the bar were 85 mm wide: use the real numbers, not these.
* An ArUco marker (80 mm tile) sits on the pane at (x=-90, y=7.5, z=180).

## The real door, from the project's CAD (original Core One; not the Gen 2)

Source: `~/Downloads/core_one_assembly.step` (61 MB, Prusa's assembly, as the
user has it) and `~/Downloads/printer_prusa_door.obj`; the repo's
`models/printer/door.obj` is the door cut from it (metres; door_link = mesh +
(-0.174, -0.205, -0.214)). Findings already made from that mesh (Blender plan
section; verify them in the STEP):

* The pane is flat, 3 mm thick (y 2..5), 365 x 461 mm, two hinge blocks at the
  hinge side (x near 0, y -6.3..9), at about z -161..-?? and ..196.6 (see mesh).
* The door's "handle" is a 1 mm thick bent sheet strip along the whole free edge,
  roughly z=-196..231 (428 mm): a U-bend wrapping the pane's free edge (outer
  radius about 3.5 mm, the bend's outermost point x=-356.6), a short inner leg
  under the pane's inner face (y 1..2), and an outer flange that leaves the bend
  at about 45 deg, rising to y=23.4 (18.4 mm proud of the outer face y=5) with its
  end at x=-338. Forum reports say the real handle is metal (magnets hold the
  door through it) and glued to the pane with an adhesive strip, and that it
  falls off on some printers ("door handle falling off due to poor fastening").
  Prusa also sells "door handle" as a PETG part: unresolved which is on the Core
  One+ Gen 2.
* The sim's mounts (x -358..-342, y 3.5..22) occupy the same space as that flange:
  in reality the gizmo has to go around the strip or clamp onto it: "incrusted
  into the handle" in the user's words.
* The pane is a polymer ("high-end polymer, virtually indestructible", acrylic or
  PC; thickness not yet confirmed), not tempered glass. Two screw-retained
  magnets, each in a printed housing, hold the door shut.

## Hard requirements (from the user)

1. The gizmo must be 3D printable on a Prusa Core One+ (0.4 mm nozzle; Prusament
   PETG / ASA / PC are candidates) with tolerances that really work on that
   printer.
2. It must be firmly fixed to the door handle ("incrusted into the handle") and
   carry the door's opening force with a safety margin, including the lever
   effect of the bar 100 mm beyond the edge. Consider the physics of the door:
   mass, hinge friction, magnet breakaway, the arm's speed, accidental loads.
3. The bar must spin freely (the arm's wrist does not follow the door's rotation).
4. No drilling or cutting of the door, no permanent change to the printer, the
   door must still close fully and the magnets must still hold; the printer's
   side and the neighbouring parts must stay clear.
5. The final result must be ONE solid design with real dimensions, a bill of
   materials, a print plan (orientation, material, settings), an assembly and
   fit-test procedure, and verification evidence (measurements, clash checks,
   slicing, load calculations). Anything not verified must be marked unverified.
6. The simulation and the real part must stay consistent: list every constant of
   `src/core/door.py` / `3d_printer.sdf` that the real part changes.

## Tools on this machine

* FreeCAD 1.1 (snap): `freecad.cmd` / `/snap/freecad/current/usr/bin/FreeCADCmd`
  (headless; it prints harmless "update.go" mount warnings), with CalculiX
  (`ccx`) and Gmsh available for FEM. Blender 5.3: `blender -b --python x.py`
  (OBJ import: `forward_axis='Y', up_axis='Z'` keeps the mesh axes).
* PrusaSlicer 2.8.1 AppImage extracted in `~/.local/opt/prusaslicer/` (may still
  be downloading); the PrusaSlicer source (3.0.0-alpha14, tag `version_2.9.7`
  exists) is in `~/gits/PrusaSlicer`, whose `resources/profiles/PrusaResearch.ini`
  holds the Core One profiles.
* Python 3.12 with numpy and Pillow only (no trimesh/scipy); `pip install --user`
  is allowed for small packages, in a venv under the scratch area.
* Web search/fetch for research.

Report format: write your findings to the file named in your task (markdown,
sources as links, a confidence note per claim: measured / from a datasheet /
from a forum post / estimated), then reply with at most 15 lines.

---
## Update (after the research wave; read `facts/*.md`, especially `door_cad_forensics.md`, `real_door_research.md`, `robot_and_materials.md`)

User decisions: printer = Prusa Core One+ (Gen 2), assembled unit, handle "was already mounted", the user
cannot check right now which handle version it is (glued with foam tape, or screw-mounted with Prusa's
"door handle plate" since May 2026) => the design must work for BOTH: the common ground is the two existing
M3 holes (pane + strip leg: dia 3.2 at x=-344.9, z=131.5, and a 3.2 x 5.7 slot at z=-106.9) and the V-channel
between the pane's outer face and the 45 deg flange (open towards the hinge). If Prusa's metal plate is in the
V, the user removes it (two M3x8rT screws, T10 Torx) and our printed part takes its place: it must be a
drop-in replacement for that plate plus the gizmo. Filament: PETG, or PLA if that can be made to work (PLA
only if the creep/temperature case closes; otherwise say no and say why).

Real handle geometry, door_link frame, mm (from the STEP; the Core One CAD, glued version, unverified on the Gen 2):
pane y 2..5, free edge x=-353.6, z -212.76..248.14; strip 1.0 mm sheet, full height z -212.8..248.2; U-bend
centre (-353.603, 4.0) inner R2 outer R3 (outermost x -356.6); inner leg y 1..2 from the bend to x -340.2;
flange 45 deg, 24.5 long, outer face y = x + 361.846, inner face y = x + 360.432, tip x -338.4..-337.7,
y up to 23.445, tip runs z -196.2..231.6, flange corners cut at 35 deg; the V between flange and pane outer face
is 1.8 mm high at the edge, 10.4 at x -345, 17.7 at the tip. Nothing stands in front of the frame (y > 2.45)
beside the free edge; the printer's side is at x -381.75; the strip tapers to a 4 mm tab above z 231.6 / below -196.2.
Door mass about 0.76 kg, inertia about the real hinge axis 0.044 kg m2; real pin axis (4.45, 3.28).
Reference geometry: `cad/reference/door_handle_region.step` (+ .stl), `handle_profile.json`, plan-section PNGs.

Real gripper (reBot B601-RS): 50 mm per finger, 100 mm nominal gap, printed wedge fingers 38.4 mm wide at the
root tapering to 2.6 mm at the tip over 56.7 mm; holding about 62 N per finger (estimate); the arm can pull
about 45 N at the bar when stretched, budget at most about 30 N for the door; PETG HDT 68 C, PLA is worse.
Prusa: >= 0.3 mm clearance for moving parts; a printed hole comes out about 0.25 mm small; 75 deg overhangs print
unsupported; M3 heat-set insert hole 4.2 mm.

Concept seeds (a designer may reject its seed and say why):
 A. "Wedge-foot gooseneck": a printed wedge that fills the V-channel like Prusa's plate and chwiede's Printables
    1404177 fastener (community-proven, "no issues since"), held to the door by the existing M3 hole(s) from the
    inside (head in the frame's recess), with a foot plate on the pane's outer face inboard of the flange (to
    react the lever of the bar 100 mm outboard) and a riser/bridge over the flange tip, then arms outboard
    above the flange (arm plane y about 28-32 instead of the sim's 16).
 B. "Tip-clip rail": a C-profile that hooks over the flange's free tip edge along a 100+ mm rail, no screws
    through the door, locked by clamping screws and a stop; asks whether friction/form-fit is enough.
 C. (the head) "Bar and pivot module": the free-spinning bar, its pivot, the corner blocks and the arms as a
    module with a defined interface to any of the mounts.
