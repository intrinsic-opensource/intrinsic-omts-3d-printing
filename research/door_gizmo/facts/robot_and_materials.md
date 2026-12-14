# Door gizmo: robot, gripper, materials, tolerances, slicer (fact sheet)

Written 2026-12-04 from web research, the repo's models, the reBot-DevArm repository and the PrusaSlicer
source (tag `version_2.9.7`). Nothing here was tested on hardware. Confidence tags:

* **[measured]** I measured it from a primary file (a STEP/URDF/INI/source file), not from prose.
* **[datasheet]** a manufacturer's datasheet or product page.
* **[official docs]** manufacturer documentation, wiki, repository README.
* **[independent test]** a named third-party test (CNC Kitchen etc.).
* **[forum]** forum post, blog, vendor guide, secondary summary.
* **[derived]** calculated by me from the tagged inputs (inputs and formula given).
* **[estimate]** engineering judgement; verify before relying on it.

---------------------------------------------------------------------------------------------------

## PART A. The robot: Seeed reBot Arm B601 (reBot-DevArm), RS and DM variants

### A1. Arm headline figures

| Item | B601-RS (Robstride, 48 V) | B601-DM (Damiao, 24 V) | Tag / source |
| --- | --- | --- | --- |
| Payload | 2.5 kg (recommended workspace: 70% of reach) | 1.5 kg (without gripper, 70% of reach) | [official docs] [reBot-DevArm README](https://github.com/Seeed-Projects/reBot-DevArm), [CNX Software](https://www.cnx-software.com/2026/04/17/rebot-arm-b601-dm-an-open-source-61-dof-robotic-arm-for-embodied-ai-and-teleoperation-applications/) |
| Repeatability | < +-0.1 mm | < +-0.2 mm | [datasheet] same; vendor claim, no test method given |
| Max reach | 754 mm | 767 mm with gripper (607 mm without) | [official docs] README; [datasheet] [Seeed DM page](https://www.seeedstudio.com/reBot-Arm-B601-DM-p-6740.html) |
| Weight | about 6.7 kg (URDF sums to 6.5503 kg) | about 4.5 kg | [official docs] README; [measured] URDF masses |
| DoF | 6 + gripper | 6 + gripper | [official docs] |
| Joint ranges | J1 +-150 deg, J2/J3 0..220 deg, J4/J5 +-90 deg, J6 +-180 deg (MIT CBA page) | J1 +-150, J2/J3 -220..0, J4..J6 +-90 | [forum] [MIT CBA](https://pub.cba.mit.edu/jiri.zemanek/robot-arms/site/rebot.html); [datasheet] Seeed DM page |
| Motors | 3x RobStride RS06 (J1-J3) + 4x RS00 (J4-J6 and gripper) | 3x DM-J4340P-2EC + 4x DM-J4310-2EC | [official docs] [RS BOM](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/hardware/reBot_B601_RS/README.md), [LeRobot doc](https://huggingface.co/docs/lerobot/en/rebot_b601) |
| Motor torque | RS06: 11 N m rated, 36 N m peak; RS00: 5 N m rated, 14 N m peak | J1-J3 27 N m; J4-J6 7 N m | [datasheet] [openelab (RobStride data)](https://openelab.com/blogs/learn/seeed-rebot-b601-rs-robstride-motors); CNX for DM |
| Motor no-load speed | RS06 480 rpm (50 rad/s), RS00 315 rpm (33 rad/s) | Seeed lists 50 rad/s (J1-J3), 200 rad/s (J4-J6) | [datasheet]. These are motor figures, not arm tool speeds. |
| Gripper tool length | 166 mm from flange (0.16621 m in the URDF) | | [measured] URDF `j_gripper_end`; [forum] MIT CBA page |
| Price | gripper kit US$199, full RS kit see Seeed | US$1,599 assembled with gripper | [datasheet] [RS gripper-kit datasheet (PDF)](https://robu-prod-media.s3.ap-south-1.amazonaws.com/products/attachments/YIBdGvC0C2qdAZnZvkZZiQyW02YnLbwGAQrwJLZc.pdf), Seeed DM page |

Conflicts to know about: the RS gripper-kit datasheet's marketing text says "up to 5 kg payload" while the README and FAQ say
2.5 kg; use 2.5 kg. The DM page power spec is 24 V 10 A, a third-party manual says 15 A.

Thermal limit (the real constraint for any sustained pull). Seeed's own DM test: 1.5 kg at 70% reach ran more than 2 h, 2.5 kg
overheated after 40 min, a static hold at 70% reach lasted 18 min and at 100% reach 3 min before motor #2 hit its overheat
protection; Seeed recommends load < 1.5 kg, reach < 70% (450 mm for DM), speed < 70% [official docs]
[Performance_Testing.md](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/hardware/reBot_B601_DM/performance_testing/Performance_Testing.md).
There is no equivalent RS test; I would assume the same behaviour qualitatively [estimate].

Real joint speeds and an end-effector force rating are not published. The simulated cell uses planner limits of 0.5-0.75 rad/s and
3 rad/s^2 that are explicitly placeholders (`models/rebot_b601_rs/rebot_b601_rs_limits.updates.pbtxt`) [measured].

### A2. Maximum pull force at the handle without stalling

Seeed publishes no end-effector force. I computed it [derived] with `facts/scripts/pull_force.py` (run:
`python3 -I pull_force.py ReBot_Arm_RS.urdf`, the URDF from
[Seeed's repo](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/Rebot_Arm_description/RS/urdf/ReBot_Arm_RS.urdf);
the script imports `src.core.door` from this repo): Seeed's RS URDF
kinematics and measured link masses (gripper closed), the grip point of the sim bar from `src/core/door.py` at the door-test layout
(printer at x 0.80, yaw 90 deg; bar centre at height 0.454 m), tool horizontal and pointing radially from the base (as in the
behavior tree), inverse kinematics from 60 random seeds per door angle (best elbow/wrist solution kept), static equilibrium
`tau = tau_gravity + J^T F` with the force F along the bar's tangent to its circle about the hinge (the direction the door needs).
No friction, no dynamics, no deflection. Three torque budgets:

* "peak": RS06 36 N m, RS00 14 N m (motor peak, seconds only).
* "spec": RS06 23 N m, RS00 9 N m. 23 N m is the J2 torque implied by Seeed's own rating (2.5 kg at 0.53 m = 13 N m plus about 10 N m of
  arm weight), so this is the level the vendor claims the arm can hold; thermally it is minutes, not hours (see the DM test).
* "rated": RS06 11 N m, RS00 5 N m (continuous).

| Door angle | bar radius from robot base | peak | spec | rated | joint that limits |
| --- | --- | --- | --- | --- | --- |
| 0 deg (closed) | 0.646 m | 91 N | **45 N** | 2 N | J2 (shoulder, gravity takes 10.4 N m) |
| 20 deg | 0.495 m | 101 N | 59 N | 19 N | J2 |
| 40 deg | 0.337 m | 118 N | 75 N | 35 N | J2 / J3 |
| 60 deg | 0.199 m | 92 N | 59 N | 33 N | J5 (wrist) |
| 90 deg | 0.231 m | 120 N | 77 N | 35 N | J5 / J2 |
| 120 deg | 0.459 m | 130 N | 88 N | 49 N | J2 |
| 135 deg | 0.576 m | 161 N | 117 N | 64 N | J2 / J1 |

**Result [derived, estimate-grade]:** the arm is weakest when the door is closed (first 20 deg: the arm is stretched to 0.65 m of
its 0.75 m reach and the shoulder spends 10.4 of its torque on gravity). There it can pull about **45 N** along the door's tangent
at the "spec" budget and only about 2 N continuously. Design the gizmo and the door's break-away so the **required pull is at most
about 30 N at the bar** (about 14 N m about the hinge at the 0.454 m lever arm) and treat 45 N as the stall boundary; anything the
gizmo must survive beyond that (collision, mis-grasp) is a separate accident load. The model does not include the gripper's own
limits (next section), which are lower for loads along the fingers.

### A3. The real gripper

**Mechanism [official docs/measured].** A single RobStride RS00 drives a pinion between two aluminium racks; each rack carries a
printed finger. The RS BOM lists a module-1, 16-tooth pinion (pitch radius 8 mm), two aluminium racks `2-RACK-1M` (90 x 12 x 6 mm,
measured in the STEP), an MGN9 170 mm linear rail with two MGN9 carriages, and two printed fingers
([RS BOM](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/hardware/reBot_B601_RS/README.md)). Each finger is 55.9 g: 43.9 g
metal plus a 12.0 g printed body, 0-50 mm of travel each (the finger shape was re-derived from the STEP and the sim boxes with
`facts/scripts/sim_fingers.py`)
([RS description](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/Rebot_Arm_description/RS/README.md)).

| Gripper figure | Real | Tag | Simulated (`models/rebot_b601_rs_gripper`) |
| --- | --- | --- | --- |
| Stroke | 0-50 mm per finger, 100 mm nominal open gap ("0 to 100 mm opening") [CNX]; the joint range is 325-340 deg of the pinion | [official docs] | 0-0.05 m per finger, 100 mm gap |
| Check of the stroke | 16 mm pitch diameter x pi x 325..340 / 360 = 45.4..47.5 mm per finger, i.e. about 91-95 mm usable gap at the stated joint range | [derived] | |
| Max effort | 14 N m (kit datasheet = RS00 peak) | [datasheet] | prismatic joint effort 1904 N (Seeed's other URDF: 500 N), velocity 0.243 m/s |
| Grip force, peak | 14 N m / (2 x 0.008 m) = 875 N per finger (theoretical, never used) | [derived] | |
| Grip force in practice | LeRobot RS driver caps the commanded gripper torque at 3.5 N m while moving and 1.0 N m while holding: **about 219 N per finger moving, 62 N per finger holding** (force = torque / (2 x pitch radius); assumes the pinion sits on the motor shaft, which the BOM and the 325-340 deg range support) | [official docs] [LeRobot](https://huggingface.co/docs/lerobot/en/rebot_b601), [physicalai PR 322](https://github.com/openvinotoolkit/physicalai/pull/322); [derived] | HANDOFF notes the sim closing force is far lower (0.85 N on 75 g) |
| Closing speed | RS00 315 rpm no load -> 0.26 m/s per finger at the rack; real closing is slower (impedance-limited, software) | [derived] | 0.243 m/s limit |
| Force controllable? | Yes at the motor: RS uses MIT-mode impedance with a torque cap; DM uses `force_pos` with `gripper_torque_ratio` 0.07. Whether Intrinsic's hardware support exposes force or only open/close is unknown (HANDOFF section 4.1, open question 5) | [official docs]; unknown for ICON | none (position joint) |
| Holding reliability | Seeed's DM-only features: force capping and hold detection; RS has stall cutoff on opening only | [forum] Viam module note, PR 322 | |

**Finger geometry [measured from Seeed's `1-CLIP.step`, "Gripper Finger", ABS, qty 2, 45% infill, "print from the side"].**
Bounding box 31.4 x 38.4 x 64.8 mm. The gripping face is a **wedge**: **38.4 mm wide at the root, narrowing at 17.5 deg per side to
a 2.6 mm tip over 56.7 mm**, total length 64.8 mm; the solid plate behind the face is 11.7 mm thick; a 5.9 mm thick flange with
3.2 mm and 4.0 mm holes (screw clearance for M3) carries it to the aluminium "slider extension". The face carries a T-shaped recess 1.8 mm deep (two pockets
about 9.4 x 30 mm), so the flat contact area is about 885 mm2 per finger (the trapezoid is 1438 mm2). Contact width at depth d from
the tip is about 2.6 + 0.63 d mm (15 mm wide at 20 mm from the tip, 27 mm at 40 mm). Source files:
[1-CLIP.step](https://github.com/Seeed-Projects/reBot-DevArm/blob/main/hardware/reBot_B601_RS/3D_Printed_Parts/1-CLIP.step); the DM
kit has `01_Finger.step`. Seeed also sells and publishes a TPU "soft finger" and printed mount
([Soft_Gripper](https://github.com/Seeed-Projects/reBot-DevArm/tree/main/hardware/reBot_B601_DM/3D_Printed_Parts/Soft_Gripper)),
which shows the fingers are bolt-on and replaceable.

**Compare with the simulated gripper [measured, `finger_collision_boxes.json`].** The sim fingers are the same wedge: flat inner
face, 38.4 mm wide at the root, pointed tip with a chamfer over the first 9 mm, the tapering face over about 58 mm, 73 mm from the
tip to the back of the body, 34.8 mm of body in the closing direction; open gap 100.2 mm (50.1 mm per side). So the brief's "finger
length about 50 mm with flat pads" is right for the usable pad (taper region) and the 100 mm gap matches Seeed's nominal figure.
Differences: the real usable gap may be 91-95 mm (joint range); the real pad has a recessed T on its face; the real fingers are
ABS (grip friction about 0.3-0.5 against printed PETG/ASA [estimate]) while the sim bar's collision uses mu 3.0 (`3d_printer.sdf`
`bar_c`), which is rubber-like; the sim fingers can push with 1904 N while the real hold is about 62 N.

**What this means for a bar [derived / estimate].**

* Force along the closing axis (fingers push on the bar's faces) is positive contact; it goes into the racks and rail, not the grip
  torque, so it is not limited by the 62 N hold. Force along the approach axis or vertically is carried by friction only:
  2 x mu x N = 2 x (0.3..0.5) x 62 N = **37-62 N at hold torque**, 130-220 N at the 3.5 N m moving cap. That is close to the 45 N
  arm limit, so give the bar flat faces at least 25 mm wide along the approach direction (to use the whole wedge) or a shallow
  groove/step, and a high-friction surface (printed TPU strips or a knurl) rather than relying on bare plastic.
* The wedge only reaches 24.7 mm width at 35 mm from the tip; the sim's 15 mm tool depth puts about 35 mm of the bar's 40 mm length
  between the fingers, so a triangular patch of roughly 440 mm2 per face, not a full pad.
* Bar thickness across the closing axis: any value from 0 to about 90 mm closes; the sim's 16 mm is fine. Because the arm's
  repeatability is 0.1-0.2 mm but the sim's detection chain gives 2-6 mm, the finger wedge (self-centring on closing) and a
  chamfered bar edge matter more than the bar thickness.
* Pivot friction check: a printed bar on a bearing or bushing carrying 30 N at the middle turns with a friction torque of roughly
  0.01-0.05 N m (mu 0.05-0.35 on a 3-6 mm pin); the fingers can hold against that (62 N x 0.4 x 8 mm lever = 0.2 N m)
  [estimate].

---------------------------------------------------------------------------------------------------

## PART B. Materials for a load-carrying printed part on a Core One+

Printer facts: Core One+ (Gen 2) keeps the 55 C active chamber, a 290 C hotend, brass 0.4 nozzle as stock; Gen 2 changes are bed
mount, belts, wiper [forum] ([filament2print](https://filament2print.com/en/blog/core-one-plus-gen2-core-one-l-plus-xl-plus),
[JC Printfarm review](https://www.jcprintfarm.com/blogs/3d-printing-tech/prusa-core-one-plus-gen-2-review)). I did not find a
hardened nozzle in the stock kit, so the carbon-fibre filaments below need an upgrade nozzle (the Core One profile for them sets
`filament_abrasive = 1`, which makes the start G-code check `M862.1 A1`) [measured].

### B1. Prusa datasheet figures ("Technical datasheet", Prusa Polymers)

Test pieces: 0.20 mm FAST profile, 100% rectilinear infill, 2 perimeters, MK3S. "Horizontal" = flat; "Vertical xz" = standing on
edge, layers parallel to the pull, so it is not a layer-adhesion test. The true layer-adhesion (Z) figure is the separate
"Interlayer Adhesion" line (Prusa's own method). Prusa publishes **elongation at yield only, no elongation at break**, and **no Tg**.
All values [datasheet].

| Material (TDS version) | Yield tensile XY / "vertical xz" (MPa) | Modulus XY / xz (GPa) | Strain at yield (%) | Interlayer adhesion Z (MPa) | Z / XY | HDT 0.45 / 1.8 MPa (C) | Density (g/cm3) | Water 7 d (%) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| [Prusament PETG](https://prusament.com/wp-content/uploads/2022/10/PETG_Prusament_TDS_2021_10_EN.pdf) (v1.1) | 47 +-2 / 50 +-1 | 1.5 / 1.6 | 5.1 | 18 +-4 | 0.38 | 68 / 68 | 1.27 | 0.10 |
| [Prusament ASA](https://3d.nice-cdn.com/upload/file/prusament-asa-technical-data-sheet.pdf) (v1.1) | 42 +-1 / 45 +-2 | 1.6 / 1.7 | 3.4 / 3.8 | 11 +-1 | 0.26 | 93 / 86 | 1.07 | 0.17 |
| [Prusament PC Blend](https://www.prusa3d.com/file/690443/technical-data-sheet-prusament_pcblend.pdf) (v1.1) | 63 +-1 / 63 +-1 | 1.9 / 2.0 | 5.8 | 21 +-2 | 0.33 | 113 / 93 | 1.22 | 0.15 |
| [Prusament PC Blend Carbon Fiber](https://prusament.com/wp-content/uploads/2023/04/TDS_Prusament-PCCF_2023_EN.pdf) (v2.0) | 64 +-3 / 70 +-3 | 2.6 / 3.2 | 4.6 / 3.7 | 23 +-2 | 0.36 | 114 / 106 | 1.22 | 0.11 |
| [Prusament PA11 Carbon Fiber](https://prusament.com/wp-content/uploads/2022/08/TDS_PA11CFB.pdf) (v1.0, dry) | 42 +-1 / 49 +-2 | 2.5 / 3.3 | 3.3 / 2.6 | 20 +-5 | 0.48 | 192 / 152 | 1.11 | 0.50 |
| [Prusament PETG Tungsten 75%](https://prusament.com/wp-content/uploads/2023/03/TDS_Prusament-PETG-Tungsten-75_EN-1.pdf) (v1.0) | 35 +-4 / 39 +-6 | 1.9 / 2.1 | 3.5 / 3.1 | 9 +-2 | 0.26 | 94 / 86 | 4.0 | 0.10 |
| [Prusament PETG Carbon Fiber](https://storage.googleapis.com/prusa3d-content-prod-14e8-wordpress-forum-prod/2024/10/e525c593-prusament-petg-technical-data-sheet.pdf) (v1.0) | 47 +-2 / 52 +-2 | 1.7 / 1.8 | 4.3 / 4.5 | 18 +-3 | 0.38 | 96 / 80 | 1.27 | 0.10 |

Notes. Charpy unnotched: PETG no break; PC Blend no break; ASA 25-38 kJ/m2; PA11-CF 30-51; Tungsten 19-22 (brittle: "practically no
elasticity"). Prusa does not publish PA12-CF: there is **no Prusament PA12 CF** (I searched; only PA11 CF); generic PA12-CF is
covered below. PC Blend CF v1.1 (Feb 2022) lists 55 / 65 MPa and 20 MPa interlayer adhesion; use the v2.0 sheet above [datasheet].

### B2. Independent tests

| Finding | Value | Tag / source |
| --- | --- | --- |
| Prusament PETG, tuned profile, flat vs standing | 59 MPa flat, 44 MPa standing (stock-profile reference 52 / 34) | [independent test] CNC Kitchen via [3dput.com summary](https://3dput.com/pla-vs-petg-vs-asa-which-filament-is-actually-strongest/); weak source for the exact figures |
| PETG layer adhesion vs nozzle temperature | 18 MPa at 200 C, 22 at 215, 30 at 230, **32 at 245 (peak)**, 24 at 260; flat reference 55 MPa | [independent test] [CNC Kitchen](https://www.cnckitchen.com/blog/the-influence-of-extrusion-temperature-on-layer-adhesion) |
| Prusament hook test, Z vs flat | PETG 25 kg = 46%; ASA 17 kg = 29% (20 kg, +20%, in a roughly 30 C enclosure); PLA 40 kg = 55% | [independent test] [CNC Kitchen](https://www.cnckitchen.com/blog/comparing-pla-petg-amp-asa-feat-prusament) |
| Stiffness (3-point bend) | PETG 1900 MPa, ASA 2300, PLA 3300 | same |
| Loaded oven heat test | PETG gives at 80 C and fails about 5 C later, ASA softens at 110 C, fails at 120 C | same |
| PC Blend, flat vs upright | 68-71 MPa flat; **upright 35 MPa (undried, brass), 25 MPa (dried, hardened steel nozzle), 43 MPa (brass again)**; Z/XY 63% in the chart; softens about 110 C, fails 125 C; warps without an enclosure; contains bisphenol A | [independent test] [CNC Kitchen](https://www.cnckitchen.com/blog/prusament-pc-blend-review) |
| Generic PA12-CF (not Prusa) | about 120 MPa flat; water uptake 0.7% (barely changes properties); softens 160 C, fails 170 C; bolt-creep test (0.8 N m on M4, one week): re-tightened once, like PLA and ASA | [independent test] [CNC Kitchen PA6 vs PA12](https://www.cnckitchen.com/blog/carbon-fiber-nylon-in-3d-printing-pa6-vs-pa12-tested) |
| Generic PA6-CF | 140 MPa flat but 3% water uptake, 56% of dry strength when conditioned, creeps heavily unless annealed | same |
| Teaching Tech | not used: no comparable layer-strength or creep data found for these filaments | [estimate] |

### B3. Creep near 40 C: what is and is not known

* **No Prusament creep data exists.** Prusa publishes HDT only, and ASTM D648 states HDT "is not intended to predict elevated-
  temperature endurance" ([filamentspecs.com summary](https://filamentspecs.com/creep-resistance-3d-printed-parts/)) [forum].
* Rough working ceilings quoted for sustained load (practitioner article, not a test): about 75-80 C PETG, 100-105 C ABS/ASA
  ([clt3dprinting](https://www.clt3dprinting.com/blog/creep-in-3d-printed-parts-why-plastic-sags/)) [forum]. FDM creep study
  (Dogan et al.) reports PC the most creep-resistant of PC/ABS/ASA, ASA the softest, as a secondary summary [forum].
* Preload loss in a clamped printed part over 7 days: about 3% for PLA and **11.5% for PETG** (compression-creep study, via
  filamentspecs) [forum]. This is what matters for a clamp: the screw preload relaxes.
* A load that pulls layers apart or shears across them creeps sooner than one carried along the strands [forum, same article].
* Margin to the 1.8 MPa HDT at an assumed 45 C service temperature (door pane next to a 55 C chamber; **the real surface temperature
  is unmeasured**): PETG +23 K, ASA +41 K, PC Blend +48 K, PC-CF +61 K, PA11-CF +107 K (dry; PA11 absorbs 0.5% water in 7 days and its
  Tg is low, so it is worse than the number suggests) [derived from datasheet HDT].
* Practical rule I would use [estimate]: keep sustained service temperature at least 30-40 K below the 1.8 MPa HDT for a part that
  must hold a preload for months, and keep sustained stress at or below about 10-15% of the XY yield strength across layers.

### B4. UV, chemistry, price (prusament.com pages, VAT included, retrieved 2026-12-04)

| Material | UV / chemical | Price | Spool |
| --- | --- | --- | --- |
| PETG | indoor and outdoor use; low water absorption; good general chemical resistance, IPA-safe [estimate] | 29.99 USD/EUR ([page](https://prusament.com/materials/prusament-petg/)) | 1 kg |
| ASA | UV stable; **soluble in acetone**; hygroscopic; styrene odor ([page](https://prusament.com/materials/prusament-asa/)) | 29.99 USD/EUR (profile: 35.28 per kg) | 850 g |
| PC Blend | contains BPA; PC is attacked by many solvents and cracks under stress with them [estimate]; keep IPA away from loaded parts ([page](https://prusament.com/materials/prusament-pc-blend/)) | 49.99 USD/EUR | 970 g |
| PC Blend CF | "good UV and chemical resistance", annealing at 140 C for 120 min lifts heat resistance to about 130 C, hardened nozzle ([page](https://prusament.com/materials/prusament-pc-blend-carbon-fiber/)) | 59.99 USD/EUR | 800 g |
| PA11 CF | strong chemical resistance, low friction, needs hardened nozzle, special PA sheet, odor ([page](https://prusament.com/materials/prusament-pa11-nylon-carbon-fiber/)) | 99.99 USD/EUR | 800 g |
| PETG Tungsten 75% | abrasive; "practically no elasticity", low toughness ([page](https://prusament.com/materials/prusament-petg-tungsten-75/)) | 229 USD / 249 EUR | 1 kg |

The Core One slicer profile stores per-kg prices of 29.99 (PETG), 35.28 (ASA), 51.53 (PC Blend), 74.99 (PC-CF), 124.99 (PA11-CF) [measured].

### B5. Recommendation [estimate, reasoned from B1-B4]

* **Clamp that stays on the handle for months (sustained preload, warm side of the printer): Prusament PC Blend**, with Prusament
  ASA as the fallback if PC Blend warps or you want a cheaper trial. PC Blend has the best creep margin of the unreinforced
  materials (HDT 93 C at 1.8 MPa), the best Z strength of them (Prusa 21 MPa; CNC Kitchen 25-43 MPa; PETG 18, ASA 11), no-break impact, an official
  Core One profile (chamber 55 C, minimum 40 C before starting) and no special nozzle. Costs: warping (print with the door closed,
  brim, nothing larger than needed), a hot print (275 C / 115 C), keep IPA off it. ASA is more dimensionally stable and UV-proof but
  has the weakest layer adhesion of the lot (11 MPa), so no load may pull layers apart. **Avoid PETG for the clamp body** unless
  (a) the surface is measured to stay below about 40 C and (b) the preload is held by a metal spring (Belleville washer) or the
  clamp is sized so a 10-15% preload loss still holds the door load; PETG is the fastest to creep here (HDT 68 C, 11.5% preload
  loss in 7 days in a study). **Avoid PETG-Tungsten** (9 MPa Z, brittle, 229 USD/kg, density 4) and **PA11-CF/PC-CF** unless you
  already own a hardened nozzle: they add stiffness (PC-CF 2.6-3.2 GPa) but not Z strength (20-23 MPa), cost 60-100 USD per spool,
  and nylon moves with humidity.
* **Rotating bar (short, loaded in bending and by the pad squeeze): Prusament PETG is acceptable**, because it is tough (no break),
  dimensionally the most accurate, cheap, and the loads are small and short; use PC Blend or ASA instead if you want one material
  for the whole gizmo. Do not let the bar run on a bare PETG bore against a steel pin (sticky, wears; see C5): use bearings or
  bushings.
* Whatever you choose: print a creep coupon (a clamp copy loaded with the real preload and a hanging weight in a 45 C box for a
  week; measure displacement and torque loss) before trusting it for months. This is the only evidence that will settle the
  question; none of the sources above test PC Blend or ASA at 40-45 C under a preload.

---------------------------------------------------------------------------------------------------

## PART C. Tolerances and hardware for a 0.4 mm nozzle on the Core One+

### C1. Official numbers

* Prusa's article "Modeling with 3D printing in mind" ([help.prusa3d.com](https://help.prusa3d.com/article/modeling-with-3d-printing-in-mind_164135)),
  [official docs]: a Prusa printer is accurate to "at least 0.2 mm"; **movable parts: start with at least 0.3 mm clearance**;
  friction and snap fits have no number ("depends on size, orientation, geometry, calibration, settings, material; iterate");
  clean overhangs 45-60 deg in general, **up to 75 deg without supports on MK4S/CORE One/+/L** (Nextruder, 360 deg cooling);
  "short horizontal bridges" need no supports (no length given); walls: extrusion width 0.45 mm; **1 / 2 / 3 / 4 perimeters =
  0.45 / 0.9 / 1.35 / 1.8 mm**; "walls thinner than one perimeter are not printable"; Prusa profiles use at least 2 perimeters and
  "the strength of a model is mostly defined by the number of perimeters (not the infill)" ([Layers and perimeters](https://help.prusa3d.com/article/layers-and-perimeters_1748)).
* Profile defaults in the Core One bundle [measured]: extrusion width 0.45 (first layer 0.5, top infill 0.42), elephant-foot
  compensation 0.2 mm, `xy_size_compensation` 0, `slice_closing_radius` 0.049 mm, `min_feature_size` 25% of the nozzle (0.10 mm),
  `min_bead_width` 85% (0.34 mm), arachne.

### C2. Measured and community numbers (all FDM, mostly PLA; treat as starting points, print a coupon)

| Item | Value | Tag / source |
| --- | --- | --- |
| Printed hole undersize (M3 insert holes, CORE One L, PLA) | about 0.25 mm smaller than CAD on average | [independent test] [CNC Kitchen](https://www.cnckitchen.com/blog/are-our-heat-set-insert-datasheets-wrong) |
| Printed hole undersize, general | 0.1-0.3 mm, about 0.24 mm for a 5 mm hole on a 0.4 nozzle; printed shaft about 0.1 mm oversize (0.1-0.2 community) | [forum] [creative3dp](https://tools.creative3dp.com/blog/press-fit-tolerances-3d-printing/) |
| Clearance ladder for 5-25 mm parts (diametral, designed gap) | press -0.10, snug +0.05, close running **+0.15**, free **+0.35**; snug 0.15-0.20, sliding 0.20-0.25, loose 0.30-0.40 per UF makerspace on MK4/XL | [forum] creative3dp; [forum] [UF Marston Makerspace](https://makerspace.uflib.ufl.edu/3dprocess/recommended-software-for-3d-printing/designing-for-3d-printing-tolerances-on-the-mk4-and-xl) |
| PETG | its sticky surface eats about 0.05 mm of running clearance; add 0.05-0.1 mm to the free fit | [forum] creative3dp |
| Press-fit of a bearing into a printed pocket | pocket about 0.05-0.10 mm per side under the part OD after hole compensation; 3-4 crush ribs 0.2 mm proud; 0.5 mm x 45 deg lead-in | [forum] creative3dp |
| Prusa forum | XY size compensation of -0.1 mm "worked perfectly" for a shaft fit; always better to model the tolerance into the part; print a gauge in 0.05-0.1 mm steps | [forum] [Prusa forum thread](https://forum.prusa3d.com/forum/prusaslicer/xy-size-compensation-units/) |
| Snap-fit arm | taper the arm to half its root thickness: allowable deflection +60% vs a constant arm; modelled clearance for FDM mating parts 0.5 mm | [forum] [firstlayerlab](https://firstlayerlab.com/3d-printed-joints/) |

### C3. Working rules for this gizmo [estimate; derived from the figures above]

* Holes with the axis along Z (round, best case): CAD diameter = nominal + running clearance + 0.25 mm shrink. For a 6 mm steel
  pin that must spin: 6.0 + 0.25 + 0.2 = **6.45 mm CAD** (diametral clearance 0.2 on the printed hole). Slip fit onto a 6 mm dowel:
  6.35. Press fit of a bushing: bore = OD + 0.25 - 0.10 CAD. Axis in the XY plane (horizontal holes): sag at the top, so use a
  teardrop/diamond or add a sacrificial bridge layer; expect 0.1-0.2 mm more error. Re-measure with pin gauges on the first print.
* **Layer height 0.20 vs 0.15 mm:** XY accuracy and hole shrink are set mostly by the extrusion width, not the layer height, so
  the same compensation applies; 0.15 mm gives smoother round holes and overhang/vertical-curvature surfaces (more, thinner steps),
  quantises Z dimensions to 0.15 mm multiples (use heights that are multiples of the layer height), and costs about one third more
  time. The Core One bundle already differs only in shell layers: 0.20 STRUCTURAL has 5 top / 4 bottom layers, 0.15 STRUCTURAL has
  6 / 5 [measured]. Thicker layers (0.2-0.25 mm) are usually slightly better for layer adhesion with the same hot nozzle
  [estimate; CNC Kitchen shows temperature, not layer height, as the dominant factor].
* Minimum features with 0.45 mm lines: loaded walls at least 1.8 mm (4 perimeters), rotating bosses and pin retainers at least 2.0 mm of
  wall, no printed pin thinner than 3 mm (use steel), gaps at least 0.4 mm to stay open (0.3 mm minimum clearance from Prusa for
  moving parts), embossed text at least 0.6 mm.
* Overhangs: 45 deg or steeper without support is safe; up to 75 deg works on PETG with the default 60% overhang fan [measured
  profile and official docs]. ASA and PC Blend run 25% / 20% fan in the Core One profile, so overhangs and bridges are
  worse there: design bridges at most 10-15 mm and keep overhangs at or above 45 deg [estimate].
* Snap fits: allowable strain about half the datasheet yield strain for a one-time snap along the layers (PETG 5.1%, PC Blend 5.8%,
  ASA 3.4% at yield), much less across layers. Cantilever deflection of a rectangular arm: delta = epsilon x L^2 / (1.5 h). Example,
  PC Blend, h = 2 mm, L = 15 mm, epsilon 2.5%: delta max about 1.9 mm. Do not use a snap fit for anything that stays loaded for
  months (the part relaxes); use screws.

### C4. M3 heat-set inserts and screws

* Insert M3 x 5.7 (CNC Kitchen brass, 100 pcs US$10.99, also sold by Prusa; Ruthex RX-M3x5.7 same size): OD 4.6 mm, length 5.7 mm,
  recommended hole 4.0 mm, **minimum plastic wall 1.6 mm** (CNC Kitchen's table) [datasheet/forum]
  ([3djake listing of CNC Kitchen's table](https://3djake.com/cnc-kitchen/threaded-inserts-m3-standard)).
* As-printed holes come out smaller: **model 4.2 mm** (insert pre-seats, no burr, about 90% of the maximum pull-out); pull-out in
  PLA about 1400 N average for small holes (a 3 mm-class M3 in a 4.0 mm hole), dropping sharply above 4.1 mm for drilled holes
  [independent test] [CNC Kitchen](https://www.cnckitchen.com/blog/are-our-heat-set-insert-datasheets-wrong). Blind hole depth:
  insert length + about 1 mm (**about 6.7 mm**); through holes need no extra depth [official docs]
  [CNC Kitchen tips](https://www.cnckitchen.com/blog/tipps-amp-tricks-fr-gewindeeinstze-im-3d-druck-3awey).
* Iron temperature 10-20 C above the print temperature: about 225 C PLA, **245 C PETG**, 265 C ABS (ASA similar, **PC about
  285-295 C**, estimate); press until flush, hold a few seconds; use a centring tip [official docs, same page; PC value estimate].
* Boss: wall of at least 1.6 mm (CNC Kitchen minimum) and, for a loaded joint, a boss OD of 8-9 mm (twice the 4.2 mm hole), with 4-5
  perimeters or 100% infill around it (use a modifier cylinder); keep the load along the screw axis into the insert, i.e. pull-out
  must not act across layers [estimate; forum guidance of 3+ perimeters, MakerWorld insert test].
* M3 screws in printed parts: clearance hole 3.4 mm nominal, **model 3.6 mm** (3.4 + shrink); socket-head counterbore 5.5 mm head ->
  model 6.0-6.2 mm, depth 3.2 mm; nut trap for an M3 nut (5.5 mm across flats, 2.4 mm thick) model 5.8 mm AF x 2.6 mm deep
  [estimate]. Use hardened or stainless screws A2-70/8.8 with a washer; do not over-torque into printed threads.
* Sustained clamp load: use a metal sleeve or washer under the screw head, enlarge the bearing area, and add a Belleville washer to
  hold preload (preload relaxes 3-11% per week in printed polymers) [forum, filamentspecs].

### C5. Pins, bearings and bushings for the 12-16 mm turning bar

Loads: the arm pulls up to about 30-45 N at the bar's centre (A2); with a 100 mm span between the two pivot supports
the reaction at each end is 15-23 N, and a steel pin carrying the bar through its length sees M = F L / 4 = 0.75-1.1 N m
[derived]. Bending stress in the pin for F = 30 / 45 N: 3 mm 283 / 424 MPa (too high for A2 stainless, about 210 MPa yield);
**4 mm 119 / 179; 5 mm 61 / 92; 6 mm 35 / 53; 8 mm 15 / 22 MPa** (fine for 8.8 steel or A2). Use **at least a 5 mm pin, 6 mm
preferred** [derived].

| Option | Part (dimensions mm, ISO sizes) | Notes | Source / tag |
| --- | --- | --- | --- |
| Steel pin / dowel | ISO 8734 or DIN 6325 hardened dowel 6 x 130 (h6/m6), or an M6/M5 shoulder screw ISO 7379 (6 mm shoulder, M5 thread) | easy everywhere (McMaster, Misumi, Wuerth, Amazon); polished ground surface gives the lowest friction | [estimate]; [McMaster](https://www.mcmaster.com/products/metric-steel-shoulder-screws) |
| Miniature bearing, small | 623ZZ 3 x 10 x 4 (NSK: C 695 N dynamic, C0 218 N static; SKF 538 / 173 N); MR63ZZ 3 x 6 x 2.5 | the Prusa standard size; far above a 15-23 N reaction; too small for a 5-6 mm pin | [datasheet] [NSK](https://www.oss.nsk.com/623zzmc5-apn.html) via search |
| Miniature bearing, medium | 624ZZ 4 x 13 x 5 (C 1430 N, C0 485 N); 625ZZ 5 x 16 x 5 (C 1910 N, C0 670 N); 626ZZ 6 x 19 x 6; MR126ZZ 6 x 12 x 4 | 624/625 fit a 16 mm bar only as a local round boss (1.5-2 mm walls); MR126 (12 mm OD) fits a 16 mm bar with 2 mm wall; load ratings differ by maker (MISUMI values are about half of NSK's) | [datasheet] NSK; [RS Components](https://uk.rs-online.com/web/p/ball-bearings/0644005) |
| Flanged bearing | F623ZZ, F624ZZ, F625ZZ, F626ZZ | flange locates the bar axially (the 2 mm gap to each corner); same bore sizes | [datasheet] [NSK F624ZZ](https://www.nsk.com/in-en/engineering/f624zzmc3-apn.html) |
| Plastic plain bushing | igus iglidur G sleeve bearing **GSM-0608-06** (6 mm bore, 8 mm OD, 6 mm long, DIN 75201-B, dark grey, about 0.5-0.8 EUR each; other sizes follow the GSM-bore-OD-length naming, not checked individually) | dry-running, self-lubricating, no noise; press into an 8 mm bore (model 8.1 mm CAD for a 0.1 mm press); needs a smooth steel shaft (Ra at most 0.8) | [datasheet] [RS Components](https://ph.rs-online.com/web/p/plain-bearings/2724662), [igus](https://www.igus.com/product/60) |
| Sintered bronze (Oilite type, SAE 841) bushing | 6 x 10 x 10 flanged or plain; same press fit rule | cheap, oil-impregnated, a little heavier; sticks if left dry for months | [estimate] |
| Printed bushing | bore 6.45 mm CAD onto the 6 mm pin, PETG or PC | for a few newtons at 0.1-0.2 rad/s a printed PETG bore on a polished pin works for a trial, but it is sticky, wears into a polygon and its clearance drifts; **do not rely on it for months**; if used, print the bore 0.2 mm larger than usual and expect to replace it | [estimate] |

Recommendation [estimate]: a 6 mm hardened dowel along the bar's long axis, fixed in the two corner blocks (light press: CAD bore
6.0 + 0.25 - 0.1 = about 6.15 mm, or clamped), with the bar spinning on it through two iglidur G GSM-0608-06 bushings pressed into
8 mm bores at the bar's ends (CAD 8.1-8.2 mm, then test); or, for the lowest friction, two MR126ZZ-class (6 x 12 x 4) bearings on
the same dowel. Add an axial retainer (an E-clip or a 2 mm shim) so the 2 mm gap to each corner holds. All of the above is rated far above the
15-23 N reaction, so the printed bar and clamp, not the pivot hardware, set the strength.

---------------------------------------------------------------------------------------------------

## PART D. PrusaSlicer on a Core One / Core One+

### D1. Which bundle has the profiles

* The installed `~/.local/opt/prusaslicer` is **2.8.1 with a bundle config_version 2.1.0 that contains no `COREONE` profile at all**
  (`grep -c COREONE PrusaResearch.ini` = 0) [measured]. Core One profiles arrive through the configuration update or a newer release;
  2.9.x ships them. The reference below is from `git show version_2.9.7:resources/profiles/PrusaResearch.ini` (config_version
  2.4.14, 42,247 lines); the working tree of `~/gits/PrusaSlicer` (3.0.0-alpha14, master) has no `resources/profiles` directory
  [measured]. Core One and Core One+ share one printer model: `[printer_model:COREONE]`, name "Prusa CORE One && CORE One+"
  [measured]. I did not verify that Gen 2 needs different profiles.
* The name **"0.20mm QUALITY @COREONE" does not exist for the 0.4 nozzle**; QUALITY appears only as "0.40mm QUALITY @COREONE 0.8".
  The 0.4 nozzle print profiles are named SPEED, BALANCED and STRUCTURAL [measured].

### D2. Exact profile names (2.9.7) [measured]

| Kind | Name |
| --- | --- |
| Printer, standard nozzle (Core One+ stock) | `Prusa CORE One 0.4 nozzle` (high-flow: `Prusa CORE One HF0.4 nozzle`; MMU3: `Prusa CORE One MMU3 0.4 nozzle`) |
| Print, 0.20 mm | `0.20mm SPEED @COREONE 0.4` (the printer's default), `0.20mm STRUCTURAL @COREONE 0.4`, `0.20mm BALANCED @COREONE HF0.4` (HF nozzle only) |
| Print, 0.15 mm | `0.15mm SPEED @COREONE 0.4`, `0.15mm BALANCED @COREONE 0.4`, `0.15mm STRUCTURAL @COREONE 0.4` |
| Filament, standard nozzle | `Prusament PETG @COREONE`, `Prusament ASA @COREONE`, `Prusament PC Blend @COREONE`, `Prusament PC Blend Carbon Fiber @COREONE`, `Prusament PA11 Carbon Fiber @COREONE`, `Prusament PETG Carbon Fiber @COREONE` (HF variants carry `HF0.4`); **no PETG Tungsten profile** in the bundle (Prusa says so on the material page) |

### D3. Key settings per profile [measured, resolved through the `inherits` chains]

Print profiles (0.4 nozzle): extrusion width 0.45 (external 0.45, first layer 0.5), arachne, **2 perimeters** (all three),
top/bottom solid layers 5/4 at 0.20 mm and 6/5 at 0.15 mm (STRUCTURAL), 5/3 and 6/4 for SPEED/BALANCED, infill 15% grid,
`seam_position = aligned`, `elefant_foot_compensation = 0.2`, bridge speed 50 (45 at 0.15), `thick_bridges = 0`,
`enable_dynamic_overhang_speeds = 1`, `first_layer_height = 0.2`.

| Profile | Perimeter / external perimeter / infill / solid-infill speed (mm/s) | Notes |
| --- | --- | --- |
| 0.20 STRUCTURAL | 70 / 50 / 120 / 140 | slowest, "strength" intent; accelerations 2500 / 1500 / 6000 |
| 0.20 BALANCED (HF) | 150 / 200 / 150 / 150 | |
| 0.20 SPEED | 170 / 170 / 200 / 200 | |

Filament profiles [measured]:

| Filament profile | Nozzle / first layer (C) | Bed (C) | **Chamber nominal / minimum (C)** | Fan min / max / bridge (%) | First fan-off layers | Max volumetric (mm3/s) | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- |
| PETG @COREONE | 250 / 250 | 85 | 35 / 0 | 30 / 60 / 60 | 3 | 12 | idle 130, retract 0.8 mm |
| ASA @COREONE | 260 / 260 | 110 | **55 / 40** | 20 / 25 / 25 | 4 | 15 | waits for 40 C chamber (M191) before printing |
| PC Blend @COREONE | 275 / 275 | 115 (first 110) | **55 / 40** | 15 / 25 / 25, `fan_always_on = 0` | 4 | 12 | |
| PC Blend CF @COREONE | 285 / 285 | 115 (first 110) | 55 / 40 | 15 / 30 / 25 | 4 | 9 | extrusion multiplier 1.04, abrasive |
| PA11 CF @COREONE | 285 / 275 | 115 (first 90) | 55 / 40 | 15 / 20 / 20 | 4 | 6.5 | extrusion multiplier 1.05, abrasive |

For strength (Prusa: "strength is mostly defined by the number of perimeters") the STRUCTURAL base is the right starting
point; I would override [estimate]: **perimeters 4-5, top/bottom solid layers 5-6, infill 30-40% gyroid or cubic (or 100% inside a
modifier around the clamp and bosses), layer height 0.20 mm, seam on a face that is not in bending (painted), nozzle temperature at
the upper half of the filament's range (PETG 245-255 C; CNC Kitchen's Z-strength peak was 245 C), fan at the profile minimum for
PC/ASA (cooling hurts layer adhesion), chamber at the profile's 55 C for ASA/PC, and a minimum solid-wall of 1.8 mm everywhere a
load passes.** Z-strength levers with measured evidence: hotter nozzle, a warm enclosure (ASA +20% at about 30 C), brass not steel
nozzle for PC Blend (43 vs 25 MPa). `binary_gcode = 1` in the Core One printer profile, so a slice with that profile writes `.bgcode` (the help text adds that the
Preferences > Other switch must also be on); add `--binary-gcode=0` (or `--no-binary-gcode`; tested on 2.8.1, `--save` shows
`binary_gcode = 0`) to get text G-code, which is what to use for any G-code-based geometry check.

### D4. PrusaSlicer features useful here

| Feature | What it does | Where / source |
| --- | --- | --- |
| Ensure vertical shell thickness | adds solid infill near sloping surfaces so the wall keeps the top+bottom solid-layer thickness; **enum Enabled (default) / Partial / Disabled in 2.9.x** (default `Enabled` in `PrintConfig.cpp` 2.9.7); the 2.8.1 build does not list the option at all and the Prusa article says it is not available 2.6.0-2.8.1 | [measured] source; [official docs] [Layers and perimeters](https://help.prusa3d.com/article/layers-and-perimeters_1748) |
| Arachne perimeter generator | variable line width, fewer gap-fills and gaps in thin walls; Detect thin walls is disabled; classic generator if gap fill matters; min feature size 25%, min bead width 85% | [official docs] [Arachne](https://help.prusa3d.com/article/arachne-perimeter-generator_352769); default in all Core One profiles |
| Variable layer height | thinner layers where the shape needs accuracy (hole bores, snap arms), thicker elsewhere; per-object, painted or smoothed profile; `variable_layer_height = 1` in the Core One printer profile, `min_layer_height 0.07 / max 0.3` | [measured] profile; Expert/Advanced mode editor |
| Modifiers (height-range, shape modifier, "Add part > Modifier") | local override of perimeters, infill density, layer height or solid layers; use a cylinder modifier with 100% infill and 6 perimeters around insert bosses and the clamp's screw lines | PrusaSlicer object list |
| Seam painting | paint enforcers (left mouse) and blockers (right mouse); spherical or circular brush; Aligned seam sits mid-enforcer; in 2.9: scarf joint placement (`scarf_seam_placement`, `scarf_seam_only_on_smooth`), `seam_gap_distance`, `staggered_inner_seams` | [official docs] [Seam painting](https://help.prusa3d.com/article/seam-painting_168620); [measured] option names in 2.9.7 |
| XY size compensation / elephant foot | `xy_size_compensation` (negative = inwards, "useful for fine-tuning hole sizes", moves every outline, 0 in all Core One profiles); `elefant_foot_compensation` 0.2 mm in the bundle; no hole-only compensation in 2.9.7 | [measured] `PrintConfig.cpp` |
| 3MF project export | File > Export > Export project as 3MF stores the geometry, per-object settings, modifiers, painted seams, variable layer height and the three presets; `--export-3mf` on the CLI; config priority when slicing: CLI keys > `--load` files > 3MF | [official docs] `--help`, [measured] |
| CLI | `--export-gcode` (or `--gcode`, `-g`) slices and writes G-code; `--load FILE` loads a config (repeatable, overrides 3MF config); `--info` prints model size/volume/facets without slicing; `--output`, `--datadir`, `--printer-profile`, `--print-profile`, `--material-profile` (present in 2.8.1 and 2.9.7; the profiles must exist in the data directory), `--merge`, `--center`, `--scale`, `--rotate*`, `--split`, `--query-printer-models`, `--query-print-filament-profiles` | [measured] `AppRun --help` on 2.8.1 and `PrintConfig.cpp` 2.9.7 |

Example (needs the 2.9.x profiles in the data directory; flatten with `resolve_ini.py` for `--load` if they are not installed):

```
prusa-slicer --export-gcode --binary-gcode=0 \
  --printer-profile "Prusa CORE One 0.4 nozzle" \
  --print-profile  "0.20mm STRUCTURAL @COREONE 0.4" \
  --material-profile "Prusament PC Blend @COREONE" \
  --perimeters 5 --fill-density 40% --output clamp.gcode clamp.3mf
prusa-slicer --info clamp.stl      # tested on 2.8.1 with a 20 x 10 x 5 mm test STL: prints size, min/max, facets, manifold, parts, volume
```

Flattening a profile chain for `--load` when the bundle is not installed: `python3 -I facts/scripts/resolve_ini.py
PrusaResearch.ini print "0.20mm STRUCTURAL @COREONE 0.4"` (same for `filament` and `printer`). The 2.8.1 binary may reject keys
that are newer than it (for example `chamber_minimal_temperature`); I did not test a Core One slice end to end.

---------------------------------------------------------------------------------------------------

## Consequences for the simulation and the design (for the synthesis step)

1. The sim gripper's finger shape, 100 mm gap and 0.243 m/s limit match the real arm; its **grip force (effort 1904 N) and the bar's
   collision friction mu 3.0 do not**: the real hold is about 62 N per finger at 1.0 N m, friction 0.3-0.5 unless the bar gets
   a grip surface. Consider lowering `bar_c` mu and the gripper effort when validating the design in sim.
2. The arm's usable pull at the bar is about 45 N at the closed door and 60-115 N further into the swing (A2). Budget the door's
   break-away (magnets plus hinge friction) and the gizmo at no more than about 30 N tangential at the bar.
3. The sim's `door_hinge` has friction 0.2 N m and damping 0.5 N m s/rad and no magnets (`3d_printer.sdf`); at the 0.454 m lever arm
   the arm's 45 N is about 20 N m about the hinge, two orders above that friction, so the sim opens easily and does not
   exercise the real limits, which are the magnets, the real hinge friction and the arm (A2).
4. The turning bar's real pivot needs bearings or bushings (C5); the sim's `crank_pivot` damping 0.002, friction 0 is a frictionless
   pivot that real hardware will not reach, but its 0.01-0.05 N m is well inside the fingers' holding torque.
5. Material choice drives the clearances in C3: use the 0.25 mm hole shrink plus 0.2 mm running clearance for the pivot bore and
   re-measure before finalising; the wedge-shaped fingers contact the bar on a triangular patch (A3).

Unverified: all real-printer, real-door and real-arm behaviour; the door surface temperature (assumed 35-45 C); every [estimate]
tag; the RS gripper force model (pinion directly on the RS00 shaft); the arm's pull force (static model only); PC Blend creep.
