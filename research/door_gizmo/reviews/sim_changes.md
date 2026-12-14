# Simulation changes for the door gizmo: design G (E rev 5 + marker plate)

Written 2026-12-04 for D, revised 2026-12-08 after `sim_review_D.md`, and
**rewritten 2026-12-08 for design E** (`design_E.md`; D is superseded). No
patch was applied to the repo; `reviews/sim_patch_D.diff` (unapplied) still
carries the hinge-pin, pane, flange and marker changes of sections 1..2
unchanged, but its handle boxes and masses are D's and must be replaced by
section 3..4 below.

Units: door_link frame (door closed; x from the sim hinge to the free edge,
negative; y out of the pane; z up), metres. Tags: [S] Core One STEP
(unverified on the Gen 2), [E-CAD] design E's CAD (`cad/E_final/out/
build_E.json`), [E] estimate, [SR] sim review (ran the repo's math).

## 0c. What changes for the sim in G (2026-12-10: ArUco marker plate)

G = rev 5 + a 100 x 100 x 1.0 mm plate on the gizmo's front face carrying
the ArUco label (`design_G.md` G.1..G.6). Everything of 0b stays. Real
door_link values; **add +0.0025 m to y in the sim** (`E_SIM_OFFSET_Y`).

| Item | Rev 5 | **G** |
|---|---|---|
| marker (`door.py MARKERS[id]`) | on the pane: (−0.090, 0.0075, 0.180) sim | **centre (−0.27695, 0.0382, 0.20069) real = (−0.27695, 0.0407, 0.20069) sim**, rotation `_OUTER_ROT` (normal +y, upright: image-right = −x, image-down = −z), top-left corner (OpenCV corner 0) at (−0.23995, ·, 0.23769) |
| `MARKER_SIZE_M` / `door.marker_size_m` / skill `marker_size_m` | 0.080 | **0.074** (label 0.0992 with the 0.17 quiet zone, aligned to the plate) |
| marker plate collision box (new, door_link) | — | **centre (−0.27695, 0.0375, 0.20069), size 0.100 x 0.001 x 0.100** (real; sim y 0.0400); visual: in `e_handle_block.obj` (blue-green like the handle); draw the black/white ArUco tile (0.074 + 0.0126 quiet zone each side) on its front face at y = plate face + 0.0002 |
| plate mass | — | ≈ 0.011 kg (plate + gusset) |
| door_link mass | 0.917 kg | **0.928 kg** (door 0.758 + mount with core and plate 0.169 + felt 0.0015) |
| door_link COM | (−0.2269, 0.0073, 0.0435) | **(−0.2277, 0.0076, 0.0453)** |
| door_link inertia about the COM (kg m2) | ixx 0.0163, iyy 0.0289, izz 0.0128, ixy 0.0003, ixz 0.0025, iyz −0.0003 | **ixx 0.0166, iyy 0.0292, izz 0.0128, ixy 0.0003, ixz 0.0026, iyz −0.0004**; izz about the real pin ≈ 0.063 |
| bar (`crank_handle`) | 0.045 kg | unchanged |
| bar centre from the marker centre (CAD offset, door_link) | — | **(−0.17705, −0.0082, −0.03424) m** (lets the grasp be computed from the detected marker) |
| look poses / fallback look poses | tuned for the pane marker | **re-tune** (marker 187 mm towards the free edge, 21 mm higher, 33 mm closer) |

Meshes (G): `cad/E_final/out/sim_meshes/e_handle_{block,arms,hardware,bar}.obj`
(same names and frames; the plate and its gusset are in `e_handle_block.obj`).
Written by `export_sim_meshes.py` (removed again; in the backup tarball). The
repo's `models/printer/*.obj`, `door.py`, configs and the marker textures were
not touched.

**G, 2026-12-14:** the grip rib inside the channel got R0.5 fillets on both
flanks: `e_handle_block.obj` changes inside the channel only (regenerated in
`cad/E_final/out/sim_meshes/`); collision boxes, masses (−0.03 g) and every
number above are unchanged.

## 0b. What changes for the sim in rev 5 (2026-12-10: cylinder-core hinge)

Rev 5 replaces rev 4's cone pins by a Ø10 core from arm to arm through a bore
in the bar. **Unchanged from rev 4:** bar centre (−0.454, 0.030, 0.166445),
bar outside 0.040 x 0.016 x 0.14089 (visual yaw 0), `HANDLE_GRIP_Z`,
`HANDLE_PLANE_Y`, `HANDLE_ARM_DZ_M`, every collision box of section 0a
(block, lip, arms), top z 0.25069, hinge axis, marker. **Changed:**

| Item | Rev 4 | **Rev 5** |
|---|---|---|
| door_link mass | 0.905 kg | **0.917 kg** (door 0.758 + mount with core 0.158 + felt 0.0015) |
| door_link COM | (−0.2248, 0.0071, 0.0419) | **(−0.2269, 0.0073, 0.0435)** |
| door_link inertia about the COM (kg m2) | ixx 0.0162, iyy 0.0285, izz 0.0125, ixy 0.0002, ixz 0.0022, iyz −0.0003 | **ixx 0.0163, iyy 0.0289, izz 0.0128, ixy 0.0003, ixz 0.0025, iyz −0.0003**; izz about the real pin ≈ 0.062 |
| `crank_handle` (bar) mass | 0.041 kg | **0.045 kg** (bar with its bore; shell-model share of the 203 g print [E]) |
| `crank_handle` inertia (bar frame, 40 along x) | 6.9e-5, 7.4e-5, 6.4e-6 | **7.6e-5, 8.1e-5, 7.0e-6** |
| `crank_pivot` friction | 0.011 N m | 0.018 N m at 12 N (μ 0.3 on the Ø10 core) or 0 |
| optional collision of the core | — | a cylinder r 0.005 along z from 0.0942 to 0.23869 at (−0.454, 0.030) in **door_link** (it lies inside the bar: only if the bar's collision is a hollow mesh; with the bar's box leave it out) |
| bar play (not modelled) | radial 0.57, axial 1.13 mm | radial 0.40, axial ≈ 1.4 mm |

Meshes (rev 5): `cad/E_final/out/sim_meshes/e_handle_{block,arms,hardware,bar}.obj`
(same names, frames and +0.0025 m offset; the core is in `e_handle_arms.obj`,
the bar mesh now has the bore, the hardware mesh is the felt only). Written
by `export_sim_meshes.py` (removed again; in the backup tarball). The repo's
`models/printer/*.obj` were not touched: copy these over them.

## 0a. What changes for the sim in rev 4 (2026-12-09: one print)

Rev 4 prints the mount and the bar together; the bar spins on two printed
45 deg cone pins. **Unchanged:** bar centre (−0.454, 0.030, 0.166445), bar
size 0.040 x 0.016 x 0.14089 (visual yaw 0), `HANDLE_GRIP_Z` 0.166445,
`HANDLE_PLANE_Y` 0.030, `HANDLE_ARM_DZ_M` 0.078245, the lip box, the cap,
part top z 0.25069, hinge axis, marker. **Changed:**

| Item | Rev 3 / 3b | **Rev 4** |
|---|---|---|
| front face (block top, arms) | y 0.036 | **y 0.038** (the 16 mm bar lies on the bed with the frame) |
| `handle_block` box | centre (−0.31925, 0.02125, 0.166445), 0.0805 x 0.0295 x 0.16849 | **centre (−0.31925, 0.02225, 0.166445), 0.0805 x 0.0315 x 0.16849** (y 0.0065..0.038) |
| `handle_arm_top` / `_bottom` boxes | centre (−0.4005, 0.030, 0.24469 / 0.0882), 0.119 x 0.012 x 0.012 | **centre (−0.4025, 0.030, 0.24469 / 0.0882), 0.119 x 0.016 x 0.012** (x −0.462..−0.343, y 0.022..0.038) |
| hardware visual (`e_handle_hardware.obj`) | sleeve, M5 rod, nuts, washers, felt | **felt pad only** (8 vertices); drop it if not wanted |
| door_link mass | 0.940 kg (3b) | **0.905 kg** (door 0.758 + mount 0.146 + felt 0.0015; no rod, nuts, washers, sleeve) |
| door_link COM | (−0.2339, 0.0079, 0.0465) | **(−0.2248, 0.0071, 0.0419)** |
| door_link inertia about the COM (kg m2) | ixx 0.0167, iyy 0.0310, izz 0.0145, ixy 0.0004, ixz 0.0033, iyz −0.0004 | **ixx 0.0162, iyy 0.0285, izz 0.0125, ixy 0.0002, ixz 0.0022, iyz −0.0003**; izz about the real pin ≈ 0.060 |
| `crank_handle` (bar) mass | 0.053 kg | **0.041 kg** (solid bar, 15 % infill; shell-model share of the 187 g print [E]) |
| `crank_handle` inertia (bar frame, 40 along x) | 8.9e-5, 9.5e-5, 8.2e-6 | **6.9e-5, 7.4e-5, 6.4e-6** |
| `crank_pivot` friction | 0.015 N m or 0 | 0.011 N m at 12 N (PETG cone on PETG) or 0 |
| bar axial play (joint) | 0.4 mm | ≈ 1.1 mm total, radial ≈ 0.6 mm (not modelled) |

Meshes (rev 4): `cad/E_final/out/sim_meshes/e_handle_{block,arms,hardware,bar}.obj`
(metres, door_link, +0.0025 m sim pane offset applied, same names and frames
as before; the bar mesh now has the two conical sockets in its ends). They
were written by `export_sim_meshes.py` (removed again; in the backup
tarball `/home/berti/door_gizmo_generators_backup.tar.gz`). The repo's
`models/printer/*.obj` were not touched: copy these over them.

## 0. Summary for E rev 3 (still valid except section 0a)

Rev 3 (2026-12-08): E1 is a rail threaded onto the strip from the door's top
edge, held by shape (cap on the strip's top end, lip round the U-bend, two
spring-tongue pimples); no screws. The part now runs z 0.0822..0.25069 (the
cap is 2.5 mm above the strip's top, 0.24819). The bar is a plain straight
bar: **its visual is yaw 0** (40 mm along door x); only the joint's initial
angle may start at the approach angle. Rev 2's values are in
`cad/E_final/out/sim_changes_rev2.md.txt`.

| Constant | Old (repo) | E rev 2 | **E rev 3** |
|---|---|---|---|
| bar centre (`CRANK_PIVOT_POS` / `KNOB_POS`) | (−0.454, 0.016, 0.175) | (−0.454, 0.030, 0.16517) | **(−0.454, 0.030, 0.166445)** |
| `HANDLE_PLANE_Y` | 0.016 | 0.030 | **0.030** |
| `HANDLE_GRIP_Z` (nominal grasp: bar centre) | 0.175 | 0.16517 | **0.166445** (grasp zone ±0.028 along the bar, `design_E.md` 5) |
| `HANDLE_BAR_LENGTH_M` | 0.100 | 0.13834 | **0.14089** |
| `HANDLE_ARM_DZ_M` (arm centres from the bar centre) | 0.060 | 0.07697 | **0.078245** (arms z 0.0822..0.0942 and 0.23869..0.25069) |
| bar visual yaw | — | 1.1017 | **0** (straight CAD mesh); joint initial angle: free (approach yaw 63.12 deg = 1.1017 rad if wanted) |
| `HANDLE_GAP_M` | 0.002 | 0.0018 | 0.0018 |
| `KNOB_APPROACH_AZ_DEG` | −26.3 | −26.9 | −26.9 (unchanged bar axis; recompute with `arc_math`) |
| `OUTER_FACE_Y`, marker, hinge axis | | | unchanged (sections 1..2) |
| `E_SIM_OFFSET_Y` | | +0.0025 | +0.0025 (meshes and boxes below are on the real pane; add it in the sim) |

Meshes (rev 3b): `cad/E_final/out/sim_meshes/e_handle_{block,arms,hardware,bar}.obj`
(metres, door_link, +0.0025 m sim pane offset applied; written by the
removed `export_sim_meshes.py`, kept in the backup tarball
`/home/berti/door_gizmo_generators_backup.tar.gz`). They differ from the rev 3
meshes in `models/printer/` only by the rib's filled flank and the teardrop
axle holes (block and arms); bar and hardware are identical. Copy them over
the repo's files if wanted; no collision box, centre or offset changed.

## 1. Hinge pin (unchanged from the D revision; sim review corrections)

| Item | Old | New | Source |
|---|---|---|---|
| `door.py` `HINGE_PIN_DOOR` (new) | | (0.004446, 0.003276, 0.0) | [S] |
| `door.py` `HINGE_AXIS_IN_PRINTER` (new) | | HINGE_IN_PRINTER **+** pin = **(0.178446, 0.208276, 0.279)** | [SR] (the earlier "minus" was a sign error) |
| `door.py` `DOOR_LINK_POSE_AT_Q0` (new) | | HINGE_IN_PRINTER + 2 pin = (0.182892, 0.211552, 0.279) | [SR] |
| `door.py` `point_in_printer` | `Rz(−θ) p + HINGE_IN_PRINTER` | `Rz(−θ)(p − pin) + pin + HINGE_IN_PRINTER` | [SR] |
| SDF `door_link` pose | (0.174, 0.205, 0.279, 0, 0, −3.14159) | (0.182892, 0.211552, 0.279, 0, 0, −3.14159) | [SR] (the link pose is the pose at q = 0) |
| SDF `door_hinge` | axis at the link origin | `<pose relative_to="door_link">0.004446 0.003276 0 0 0 0</pose>` | [S] |
| SDF frame `door_hinge_axis` | (0.174, 0.205, 0.279) | (0.178446, 0.208276, 0.279) | [SR] |
| the "pane enters col_right_wall past 136.3 deg" note | | 171.5 deg with the real pin (offline box sweep) | [SR] |

Unverified: whether Intrinsic's importer and Gazebo honour `<joint><pose>`;
fallback: move door_link's origin to the pin (all door-frame constants shift
by (−4.446, −3.276) mm).

## 2. Pane, flange, marker (unchanged)

| Item | Old | New |
|---|---|---|
| `OUTER_FACE_Y` | 0.0075 | **0.005** |
| `MARKERS[1]` / frame `aruco_1` / tile | y 0.0075 / 0.0075 / 0.008 | y 0.005 / 0.005 / 0.0055 |
| config `door.markers[0].position` | [0.084, 0.2125, 0.459] | [0.084, 0.210, 0.459] |
| `PANE_EDGE_X` | −0.354 | −0.353603 (`STRIP_EDGE_X` −0.356603 for the record; the glued handle sits 1 mm further in, −y) |
| `door_pane_col` | 0.360 x 0.005 x 0.460 at (−0.174, 0.005, 0.02) | 0.3603 x 0.003 x 0.4609 at (−0.173453, 0.0035, 0.01769) |
| flange collision (new) | | box 0.0245 x 0.001 x 0.4277 at (−0.34671, **0.01343**, 0.0177), yaw 0.7854 (glued: 1 mm lower than the sim review's 0.01443) |
| bend collision (new) | | box 0.003 x 0.004 x 0.461 at (−0.3551, **0.004**, 0.0177) |

## 3. Handle and mount geometry for E rev 3

Collision boxes (door_link, m, real pane; centre, size) [E-CAD]:

| Box | Centre | Size | Note |
|---|---|---|---|
| `handle_block` | (−0.31925, 0.02125, 0.166445) | 0.0805 x 0.0295 x 0.16849 | x −0.3595..−0.279, y 0.0065..0.036, z 0.0822..0.25069 (hull; overlaps the flange and U of the same link) |
| `handle_lip` (new) | (−0.35675, 0.00495, 0.166445) | 0.0055 x 0.0031 x 0.16849 | x −0.3595..−0.354, y 0.0034..0.0065: the lip round the U-bend (stays clear of the pane, x ≥ −0.3536) |
| `handle_cap` | inside `handle_block` (z 0.24819..0.25069) | — | no separate box needed |
| `handle_arm_top` | (−0.4005, 0.030, 0.24469) | 0.119 x 0.012 x 0.012 | x −0.460..−0.341 (incl. the R4 fillet) |
| `handle_arm_bottom` | (−0.4005, 0.030, 0.0882) | same | |
| bar (`crank_handle`, `bar_c`) | (−0.454, 0.030, 0.166445) | 0.040 x 0.016 x 0.14089, **yaw 0 in the visual** | plain box (1 mm chamfers) |

## 4. Mass properties (rev 3b: 15 % infill)

Rev 3b (2026-12-09) prints E1 and the bar with 15 % instead of 25 % infill
(`design_E.md` 6.2): the masses below changed; no dimension changed.

| Item | Old | E rev 3b (rev 3) | Source |
|---|---|---|---|
| door_link mass | 0.45 kg | **0.940 kg** (0.968): door 0.758 + E1 0.138 sliced + sleeve, rod, nuts, washers, felt 0.044 | [S]/[E-CAD]/[E] |
| door_link COM | (−0.174, 0.0235, 0.018) | **(−0.2339, 0.0079, 0.0465)** ((−0.2365, 0.0082, 0.0499)) | [E] |
| door_link inertia about the COM (kg m2) | diag (0.0079, 0.0128, 0.0049) | **ixx 0.0167, iyy 0.0310, izz 0.0145, ixy 0.0004, ixz 0.0033, iyz −0.0004** | [E] |
| izz about the real pin | ≈ 0.019 | ≈ 0.068 (0.071) | [E] |
| `crank_handle` mass | 0.1 kg | **0.053 kg** (0.057), bar sliced | [E-CAD] |
| `crank_handle` inertia (bar frame, 40 along x) | 9e-5, 9e-5, 4e-5 | **ixx 8.9e-5, iyy 9.5e-5, izz 8.2e-6** | [E] |
| `crank_pivot` friction | 0 | 0.015 N m or 0 | [E] |

## 5. Behaviour and config

| Rule / key | Old | E |
|---|---|---|
| **direction** | — | **the robot only PULLS the door open; it never pushes the bar towards the printer and never closes the door with the arm.** The 30 N arm force limit (software) protects pull only: in rev 3 a push presses E1's outboard corner onto the pane's edge and pulls the flange off the pane through the rib: 12 N push ≈ 77 N on the pane edge and ≈ 51 MPa in the flange root, 30 N ≈ 190 N and 128..200 MPa (yield range) (`design_E.md` 1) |
| lift | — | the gripper must not lift the bar: E1 is held down only by its weight and the pimples' friction (≈ 8..37 N, `design_E.md` 4.3) |
| arm force limit | — | ≈ 30 N at the bar, in software (ICON force limit or a compliant mode: availability unverified) |
| `door.target_deg` | 135 | **130** (5 mm box / 10 mm CAD door clearance at 130 deg; see `design_E.md` 5) |
| grasp check | — | closed gripper width 16 ± 2 mm after the grasp, else open and retry |
| `test_open_door_behavior` | | marker y 0.2125 -> 0.210; the 135-deg tuples if the target changes [SR] |

## 6. Not modelled

The felt pad, the hook clearances, the set-screw clamp preload, the glued tape, the
door's magnets and seals, grip friction. The sim cannot show the pull/push
asymmetry: in the sim a push costs nothing, on the real door it loads the pane's edge and
can bend the handle's flange (rev 3); a lift can slide E1 up off the strip.
