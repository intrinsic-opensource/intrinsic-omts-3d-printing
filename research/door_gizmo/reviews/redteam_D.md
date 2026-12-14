# Red-team review of design D (door gizmo)

> **Note (2026-12-09):** the geometry generator scripts this document names (`build_A/B/C/D/E.py`, `build_D_rev0.py`, the FEM geometry builders `fem_geom.py` / `blade_geom.py`, `cad/scripts/01_import_step.py`, `02_export_parts.py`, `05_export_region.py`, `export_sim_meshes.py`, `make_tests_E.py`) and the `cad/work/` cache were removed from the repo at the user's request. Their outputs (STEP/STL/3MF, JSON, renders) are kept. Backup of every script and of `cad/work/`: `/home/berti/door_gizmo_generators_backup.tar.gz` (outside the repo). Scripts that still read `cad/work/` (the `check_*`, `render_*` and `cad/scripts/03..09` analysis scripts) need it restored from that backup before they can run again.

Written 2026-12-07. Reviewer role: adversarial senior reviewer (mechanical
design, structural safety, human factors). Inputs: `BRIEF.md`,
`reviews/design_D.md` (under review), `design_A.md`, `design_B.md`,
`design_C_head.md`, `facts/*.md`, `cad/D_final/` (`build_D.py`, `calc_D.py`,
`check_D.py`, `out/calc_D.txt`, `out/check_D.txt`, `out/build_D.json`,
renders), and `practical_D.md` (read so as not to repeat it; where I agree
with it I say so and cite it as P1..P8).

My own numbers come from three numpy scripts in `reviews/redteam_scripts/`:

| Script | What it recomputes |
|---|---|
| `push_statics.py` | levers, strip and mount equilibrium, a preloaded-bolt-joint stiffness model of the push path, rib-seat friction, flange/bend stress for t 0.8..1.0 |
| `fuse_magnets.py` | the seat as a moment fuse, release scatter, slam release speed, the seat's magnetic field (pacemaker, printer sensors) |

Run each with `python3 -I <script>` (a few seconds). Tags: **[R]** recomputed
by me (script or hand arithmetic shown), **[D]** design D's own number,
**[F]** fact sheet, **[E]** my estimate, **[?]** not verified. **Nothing was
built, measured or tested. Every real-door statement below is unverified**,
like D's.

## 0. Verdict

**BUILD AFTER CHANGES. Do not build D as specified.**

The pull side (opening the door, the only load the door really needs:
1.6..12 N at the bar [F]) is sound. The problems are all on the push (−y)
side, the fuse and the procedure:

1. **D's push statics are wrong in structure, not only in detail.** The handle
   strip cannot carry the rib load "in parallel" with the screw. To stay in
   equilibrium the strip has to be held down at its bend side, and the only
   things that can do that are the **same M3 screw head** and, on a glued
   door, the **foam tape in tension**. So the screw carries **150..240 N**
   between the design push and the push fuse, not 43..63 N. The leg's clamp
   at the hole drops to 17..60 N of its 167 N preload. On a glued door the tape
   near the bend is **peeled, not compressed**, which is the known failure of
   this handle (section 1).
2. **At the 37 N push fuse the strip is at or past yield** in the plausible
   bad cases. Peak stress is in the U-bend, not at the flange root:
   **132..162 MPa at t 1.0, 163..200 at t 0.9, 207..254 at t 0.8**, against
   140..300 MPa for an unknown sheet grade. The fuse is set too high for the
   door's weakest part. I estimate the push the strip can take with
   SF 1.5 at about **18 N** (t 0.9, 140 MPa).
3. **The procedure loads the user's own door to the fuse level on purpose**:
   the push proof (35 N) and every push calibration (37 ± 4 N, section 6.2).
   It also contains a tightening rule ("washer just flattens + 1/8 turn") that
   gives about **1.3 kN + 1 kN**, not 170 N (P1 in `practical_D.md`; I
   confirm it below).
4. **The tether defeats the fuse.** It is a 1.5 mm Dyneema cord, good for
   ≈ 1..2 kN [E]. Once the arm has carried the released head 150 mm, the cord
   connects the arm to the door again with no limit.
5. **Six N52 Ø15 × 8 discs** are ≈ 9 times the magnetic moment of all the
   door's own magnets. They give ≈ 0.5 mT at 16 cm. That is a real
   pacemaker/ICD exclusion zone, and nobody in the dossier says so.

The fixes are cheap and keep D's architecture (section 8). The most
important are a lower push release (or a push bumper to the frame), a bench
fuse calibration, and a sacrificial-handle rig test before anything is
loaded on the user's door.

## 1. Load paths and the claim "push is carried by the ribs in parallel with the screw"

### 1.1 Levers (recomputed)

[R] `push_statics.py` §1. Rib contact on the flange's inner face: s 12 at
(−346.53, 13.90) and s 19 at (−341.58, 18.85). The rib force on the mount
acts along −n = (+0.707, −0.707).

* **Mount arms about the sole pivot O (−352, 5): 10.16 and 17.16 mm.** D uses
  9.1 / 16.1. D subtracted 1.5·cos 45 for the rib radius, but a force's
  moment does not change when it slides along its own line of action. D's
  value is conservative by 10 / 6 %, so this is a minor error.
* Bar lever about O: 102 mm (D: 102). So the push moment is **2.55 N m at
  25 N and 3.77 N m at 37 N**.

### 1.2 The strip's own equilibrium (D left this out)

D treats the steel flange as a cantilever with a fixed root, sitting in
parallel with the screw. It is not fixed. The rib force pushes the flange
along +n (up and outwards), and the strip is a free body that the pane holds
only by contact.

* The rib forces' lines of action cross the pane's inner face (y 2) at
  **x −334.6 and −324.7**. That is inboard of the leg tip (−340.2), so it is
  **not on the leg**. D says the resultant "lands at x ≈ −342.6, on the leg,
  [C] 2-D statics". No script computes that, and it is wrong.
* So the strip rotates about its leg tip, and the **bend side of the leg lifts
  off the pane**. The only things that can hold it down are the screw head
  (+y on the leg) and the tape (glued door; it would then be in tension).
* Moments about the leg tip: arms 3.96 (rib 1) and 10.96 (rib 2) mm, against
  4.67 mm for the screw head. **The screw head must push the leg with 0.85 N
  per N of rib 1 force and 2.35 N per N of rib 2 force.**
* Rigid-body bound at the 25 N design push (`push_statics.py` §2): rib 1 alone
  needs T_s 213 N, rib 2 alone 349 N, and D's own 157:70 split 271 N. **D
  claims the screw carries 43 N.**

So the rib path does not bypass the screw: it goes **through** it. The "two
paths in parallel" are really one coupled joint, and its stiffness is set by
the bolt preload.

### 1.3 Stiffness split with the preloaded bolt joint

D's split model (`calc_D.py` §2c) uses a pane-strip spring for the screw path
and a fixed-root cantilever for the ribs. It ignores the preload and the
strip's equilibrium, and it finds 88 % of the push in the ribs.

I replaced it with a 3-DOF model (`push_statics.py` §4):

* mount rotation about O, strip rotation about the leg tip, and a local pane
  spring at the hole (D's own 960 N/mm);
* a bolt preloaded to 167 N, with two clamped interfaces: mount floor/pane
  k_f 20 kN/mm, and leg/pane k_l 30 kN/mm (screwed door) or 0.5 kN/mm
  (glued, foam in the clamp);
* bolt plus DIN 6796 at 4.8 kN/mm;
* rib springs as flange cantilevers with D's ×0.5 effectiveness;
* the rib gaps from D's Monte Carlo.

Results at the bar [R, E], t 1.0, stresses uniform over 168 mm as D assumes:

| Case | V1 / V2 (N) | bolt S | mount-side T_m | strip-side T_s | leg clamp left C_l | root / bend σ (MPa) | ribs slip at μ 0.3 |
|---|---|---|---|---|---|---|---|
| 25 N, D's nominal (gaps 0) | 72 / 38 | 212 | 163 | 151 | 61 | 57 / 78 | no |
| 25 N, rib-2 gap 0.24 (MC 95 %) | 146 / 0 | 207 | 151 | 124 | 83 | 62 / 88 | **yes** |
| 25 N, glued (foam in the clamp) | 76 / 34 | 299 | 168 | 145 | 154 | 56 / 77 | no |
| 25 N, preload relaxed to 120 N | 72 / 38 | 165 | 163 | 151 | **14** | 57 / 78 | no |
| 37 N (push fuse), nominal | 107 / 57 | 241 | 241 | 224 | **17** | 84 / 116 | no |
| 37 N, flange fully effective | 113 / 56 | 235 | 235 | 227 | **8** | 86 / 119 | **yes** |
| 37 N, rib-2 gap 0.24 | 216 / 0 | 226 | 223 | 183 | 43 | 92 / 131 | **yes** |

What this says:

* **The split is about 55 % ribs / 45 % screw, not 88 / 12.** Two hand models
  disagree by a factor of 4 on the screw's share, so **neither can be
  trusted**. The governing variable is the bolt preload. At 0.10 N m with
  K 0.2 ± 30 % that preload is 120..220 N, and it relaxes ≈ 11 % a week in
  PETG [F] (more on a foam stack). Only a test (E2) settles it.
* **The screw carries 150..240 N, not 43..63 N.** At the push fuse the leg's
  clamp at the hole is close to separation (C_l 8..43 N). One more pull and
  the leg lifts off the pane at the bend side.
* **Pane at the hole.** D's own pane formula with T_m 163 / 241 N gives
  **18 / 27 MPa** at the design push / fuse. D says 4.8 / 7.1. With the moment
  spread over a narrower width than 168 mm (the strip is held at one z only,
  see 1.5) the pane's line couple goes **10 → 17..28 MPa at 25 N and
  15 → 25..42 MPa at 37 N** (§6). PMMA crazes from ≈ 20 MPa short-term
  [F, s.6].
* **"The tape is in compression and cannot peel" is false.** On a glued door
  the strip's bend side must be held by the tape in tension or by the screw
  (1.2). So the push path loads exactly the bond that is known to fail.

### 1.4 Can the ribs stay seated? (friction)

The rib reaction pushes the mount **+x** with 0.707 ΣV. The only +x
restraints are friction under the clamp, then the jaw. The floating nut lets
the mount move ±0.8 mm before the shank bears.

* Slip starts when ΣV > μ(F + P0) / (0.707 (1 − μ)) [R, §3]: **116 N** at
  μ 0.3 / P0 167, **88 N** at P0 120, **68 N** at μ 0.2. The design push needs
  110..220 N of rib force.
* So the seated condition D's whole push case relies on is **marginal at the
  design load and lost at the fuse** in several rows of the table.
* After slipping, the mount moves +x until the jaw (gap 0.4) touches the
  flange's outer face. The flange is then pinched between ribs and jaw, and
  the jaw's reaction (+n on the mount) has a lifting (+y) component. That adds
  to the overturning moment. Nobody has modelled this state.
* **D's "seat the ribs and keep it there" is a friction-held setting, and
  every push cycle can undo it.** This is also how D's inspection item K11
  ("ribs found unseated") would arise in service.

### 1.5 Flange and bend stress

* **The highest moment in the strip is in the U-bend, not at the flange
  root.** The reactions are on the leg, so the moment keeps growing round the
  bend. The largest distance from the bend's mid-surface to each rib line is
  **14.5 mm (rib 1, root 12) and 21.5 mm (rib 2, root 19)**: +21 % and +13 %
  [R]. A curved beam with R/c = 5 adds ≈ 1.17 on the inner fibre [E]. The
  bend is cold-worked (higher yield), but it is also painted and carries
  residual stress from forming. Paint cracks there are the visible symptom.
* **Load distribution along z.** The strip is held at its bend side only at
  z 131.5 (and far away at −106.9). D's "uniform over 168 mm" therefore needs
  the strip to carry the twist along z. My estimate from the strip's bending
  about the leg-tip line is a rail-end deflection of 0.06..0.1 mm. That is the
  same size as the flange's own deflection at the rib (0.05 mm), so the load
  peaks near the screw. Take **1.14 (D's eccentricity) to 1.4** on top [E].
  This is the number an FEM run (CalculiX is installed) or E2 must replace.

Peak strip stress = bend σ × 1.14..1.4, scaled by 1/t² [R, §5]:

| t (bare steel) | 25 N design | 37 N fuse | 41 N (K7 top of window) | SF at 37 N vs 140 / 180 MPa |
|---|---|---|---|---|
| 1.0 | 89..109 | **132..162** | 147..181 | 1.06 / 1.36 (low end of the range) |
| 0.9 | 110..135 | **163..200** | 182..223 | 0.86 / 1.10 |
| 0.8 | 139..171 | **207..254** | 230..282 | 0.68 / 0.87 |

* **140 MPa is not a pessimistic yield.** Painted cold-rolled sheet (DC01/DC04
  class) or galvanised DX51D commonly yields at 140..220 MPa [E].
* **0.8 mm is not exotic.** The 1.0 mm in the CAD is the painted outline. The
  orange coating is typically 0.06..0.1 mm per side [E], so a caliper reading
  of 1.0 can hide 0.8..0.9 mm of steel.
* D's own table already reaches 150 (t 1.0) / 185 (t 0.9) MPa at the fuse,
  before the bend factor. **Its conclusion "the push fuse sits low in its
  window" does not protect the strip.**
* With SF 1.5 on 140 MPa at t 0.9, the push the strip can take is **≈ 18 N at
  the bar** [R, §7].

### 1.6 Pull, radial and vertical

* **Pull (+y)**: I agree with D. Screw 66 N and jacks at 30 N; pane 6..15 MPa.
  It is benign as long as the pull fuse limits it. Note the arm's "spec"
  force mid-swing is 59..117 N [F, A2], so the pull fuse is not redundant.
* **Radial F_x**: is not fused (seat pull-off 295 N). The flexure stops are
  reached at the expected path error: ±10.5 mm of travel against 10.2 mm
  from the sim hinge error alone at 135°, or 3.7..11 mm from detection error
  [F]. Beyond that the stiff arm's full force (45..161 N) goes into the stops,
  then friction, then the shank. Structurally that is acceptable (pane bearing
  ≤ 17 MPa at 161 N), but the flexure has no margin over the error it exists
  to absorb.
* **Vertical misuse is not fused.** A person leaning 100 N on the bar makes
  M_y ≈ 10.9 N m in the pane plane. After friction (≈ 2 N m) that leaves
  **≈ 50 N at each rail end**. It goes in through the jaw (s 15..24.5, i.e.
  near the flange tip) or the ribs. For a 20..40 mm contact, first yield of
  the tip is ≈ 37..60 N [R, using the fact sheet's tip formula]. **A hand
  resting on the bar can kink the flange at a rail end.** The F_z release is
  160 N [D], so the fuse does not see it.

### 1.7 Plan B if the flange cannot take push

In order of preference:

1. **Never push the closed door with the arm.** The behaviour only opens
   today: `src/behaviors/open_door.py` closes via a separate tool. Keep it
   that way. If the arm ever closes, it should stop at ≈ 5° and let the
   magnets finish.
2. **Lower the push release to ≤ 15..18 N without lowering the pull release.**
   The pull/push ratio is (48 − y_m)/(y_m − 11). Moving the magnet row from
   y 27 to **y ≈ 20** gives pull 48 / push 15 N with ΣF_m ≈ 220 N, i.e. 4..5
   magnets instead of 6 (lighter and cheaper). The cost is more nuisance
   releases on slams (section 2.4).
3. **A push bumper on the head** that bears on the frame's front corner (beyond
   the ridge at x −359.7) with 1..2 mm of clearance when the door is closed.
   A push at the closed door then goes into the printer frame, and the seat
   sees shear on its cones and a pull on D1, both benign. It needs a CAD and
   swing check, and must keep ≥ 1.5 mm when the door bows hot. [E, idea]
4. **One long rail spanning both holes** (z ≈ −120..226, ≈ 346 mm, two screws,
   D2 absorbed). Flange stress and screw load per screw roughly halve [E].
   This is the structural plan B if push must stay ≥ 30 N. Cost: ≈ +60 g of
   PETG, and the part no longer fits the bed standing (it must be printed
   lying down or split).

## 2. The magnetic fuse

### 2.1 It is a moment fuse, and that is mostly right

[R, `fuse_magnets.py` §1] With ΣF_m 295 N the seat releases at
**M_pull 6.19 N m and M_push 4.72 N m** about the pad edges. The 116..129 mm
arm makes the moment, not the force, the quantity that matters.

* For loads outboard of the flange pivot, the strip's moment at release is
  never higher than with the load at the bar centre. A push at the bar's far
  edge (x −474) releases at 31.7 N and gives 3.86 N m on the flange against
  3.77 at the centre. Loads nearer the edge release later but lever less. So
  the flange is limited by M_push × 102/129 ≈ 3.7..3.9 N m. **The trouble is
  that this limit is itself too high** (1.5).
* **Not fused at all:** F_z (160 N), F_x outward (295 N), and anything
  through the tether (2.3).

### 2.2 Can 6 magnets + Kapton give a repeatable 48 / 37 N?

[R, §2] Sensitivity of the pull release (push follows at ×0.76):

| Effect | Pull release (N) |
|---|---|
| nominal, gap 0.6 | 48.0 |
| ±0.05 mm gap (printed pad flatness, D's own "flat 0.1") | 46.6..49.5 |
| +0.10 mm (bow of a 140 mm printed spine) | 45.2 |
| Br −3 % (grade spread) / 45 °C | 45.2 each |
| model −15 % (D's own band) | 40.8 |
| Ø15 × 3 disc instead of a thick plate, −20 % [E] | 38.4 |

* **Shims can only lower the force.** With no shim the gap is 0.3 mm (the
  printed relief) and the model gives 58.6 N. If the real magnets or discs are
  20 % weaker than modelled (a Ø15 disc of the same diameter as the magnet
  returns less flux than the vendor's thick test plate), the most you can
  reach is ≈ 47 N. That is at the edge of K7 (43..53), and the only remedy is
  a reprint. `practical_D.md` also found **no N52 Ø15 × 8 on sale** (N42 only).
* **Repeatability.** A ±5 % calibration is credible as a *bench* number if the
  pads are lapped flat. In service, add ±3 % for temperature, a few % for
  Kapton silicone adhesive creeping under 295 N, and debris. Realistic
  **±10..15 %**.
* **Hysteresis.** Release is a snap: once the head tips, the gap opens and the
  force falls. So there is no hysteresis in release, but **no self-reset**
  either. Every release needs a person (re-seat by hand) and, per D's own
  section 11, a full inspection.
* **Debris and rust.** The seat is an open N52 trap at 0.3..0.6 mm.
  * One 0.1 mm steel chip on a pad changes the gap by 0.1 → −6 % and
    tilts the head.
  * Iron-filled "magnetic" filaments exist; workshop swarf and loose M3 nuts
    are common near printers.
  * Ni-coated NdFeB rusts where the coating chips, which happens when the
    magnets snap together during assembly.
  * Rating: moderate. Inspect monthly, wipe with tape.

### 2.3 What happens when it lets go

* **The tether bypasses the fuse.** In pull the released head usually stays
  in the gripper, and the arm keeps moving. After 150 mm the 1.5 mm
  Dyneema/nylon cord (≈ 1..2 kN [E]) pulls D1 by its tether hole at the top
  end cap with whatever the arm can give (45 N spec, up to 161 N peak [F]).
  A −x pull on D1 goes straight into the ribs and so the flange root.
  **Fix: a weak link of ≤ 20 N** (e.g. 10..20 lb mono) **or no tether.**
* **In push** the head tips towards the printer about y 11. The arm, still
  pushing, can press the head's spine edge onto D1 or the pane at up to the
  stall force. This is a scratching risk, not a structural one.
* **If dropped** (no tether), 187 g falling ≈ 0.75 m carries ≈ 1.4 J. It is
  harmless to people. It may break the head and could land inside the robot
  cell.
* **The open seat on the door is then six bare N52 faces**, each ≈ 75 N in
  contact (model). They will grab steel tools, the gripper's steel screws or
  a dropped screw and hold it at the door's edge.

### 2.4 Slams and nuisance releases

[R, §3] The head (187 g, first moment ≈ 15 kg mm about the seat) releases
in push when decelerated at ≈ 314 m/s² (32 g). That corresponds to a door
stopped over 2..5 mm while its free edge moves at **0.75..1.19 m/s**: an
ordinary brisk hand close (1..2 m/s [F]). The door's own magnets snapping it
shut give only 35..145 m/s² (no release).

* **Every hard human close therefore loads the strip to the push-fuse level
  (132..162 MPa above) and then pops the head.** That is repeated near-yield
  cycling of the bend. It is one more reason to lower the push release, and
  it is a usability problem: frequent re-seating.
* Lowering the push release to 15 N (2.1/2) drops the release speed to ≈
  0.5..0.75 m/s. A **self-resetting** mechanism (a spring-return fold with a
  hard pull stop) would be better than magnets here. [E, design option]

### 2.5 Magnets near people and the printer

[R, §4] Each N52 Ø15 × 8 has a moment of 1.61 A m², so the seat has 9.7 A m²
when aligned. That is **9 times all four of the door's own 20 × 6 × 2 magnets
together**.

**Pacemakers and ICDs, plainly.** The seat makes about **0.5 mT at 16 cm and
1 mT at 12 cm**. Implant makers advise keeping strong magnets at least about
15 cm from the device, because ≈ 1 mT can switch a pacemaker or ICD into
magnet mode [E/general guidance; check the specific device's leaflet].

* **Anyone with a pacemaker or ICD should not assemble the seat, handle the
  loose magnets, or lean on or over the open door near the gizmo.**
* If such a person uses this printer, **do not build the magnetic seat**: use
  a non-magnetic fuse (2.1/2 option 3, or the spring-return fold).
* Put a warning label on D1.

**Pinch and crush.**

* One magnet pulls ≈ 75 N on contact. Two loose magnets snap together harder
  and can **pinch skin to a blood blister and chip the nickel coat**, so wear
  eye protection.
* Re-seating the head pulls ≈ 94 N at 3 mm and 235 N at 1 mm across a 140 mm
  seam. A finger in the seam at that moment is crushed (painful; fractures
  unlikely). Re-seat by holding the bar only. Never hold the spine.
* **Swallowed magnets** (children, pets) can perforate the bowel. Count them.

**Printer electronics** [R, dipole field, aligned, worst case]:

* the right-side filament sensor at ≈ 17 cm: 0.2..0.4 mT;
* the xLCD at ≈ 30 cm: < 0.1 mT;
* the Nextruder, if the toolhead parks within ≈ 6 cm of the front-right
  corner behind the pane: **4.5..9 mT**. The Nextruder carries a hall-type
  filament sensor whose magnet gives tens of mT, so a few mT is a few-percent
  offset.

Stepper motors and the loadcell are not affected at mT levels. **Risk: low
but unverified. Test E7.** The door's own magnets are unaffected: ≈ 3 mT at
44 mm, against NdFeB coercivity of ≈ 1 T.

**Temperature.** Standard N52 is rated to 60 °C. The seat sits in room air at
35..45 °C [F], so this is fine, but N42 (80 °C) is the more robust and
available choice (P-BOM note).

## 3. The door

| Topic | Finding | Rating |
|---|---|---|
| **Extra mass, hinge couple, droop** | The gizmo adds a hinge couple of 0.416 kg × 9.81 × 0.36 m = **1.47 N m to the door's 1.56** (×1.94). Hinge radial load goes **4.7 → 9.2 N each** [R]. The play is already taken up by the door's own weight, so the added droop is elastic plus creep of the printed hinge halves and their pane screws at 35..50 °C. With a hinge compliance of 0.01..0.03 mm/N [E] the bottom free corner drops **0.1..0.3 mm**, against a **0.25 mm** pane-to-display-bar gap [S]. D's M10 is a short test and misses creep. | **real risk**; E6 |
| **Inertia** | The gizmo alone adds 0.056 kg m² to the door's 0.044 [D calc]: **×2.3**. A hand-swung door slams 2.3 × harder into the frame and the hinge-side detents. | moderate |
| **Holding shut while hot** | With a vertical hinge the extra mass makes no opening torque (1° out of level: 0.03 N m against 0.7..5.5 N m of magnet holding). The jacks press the pane towards the frame with only a few N. **The real hot-door risk is the anchor stack in the frame recess**: CAD gap 0.6 mm (screwed) / 0.4 mm (glued), against ±0.5 mm door scatter, hinge play and the documented warp at 50..55 °C. Forum: "the bottom handle screw head touches the chassis... pressing the bottom of the door can pop the top out" [F]. A head or washer touching the frame props the door, and the door sensor pauses the print. | **high**; R4, E10 |
| **PETG creep at 35..45 °C** | The sustained loads are the preload (167 N on the 3 mm floor: 8 MPa) and 295 N on the pads (≈ 0.3 MPa, negligible). At 40 °C and 8 MPa, PETG creeps ≈ 0.5..1.5 % in 1000 h [E]: 0.015..0.045 mm on 3 mm. Against the clamp stiffness (DIN 6796 ≈ 5 kN/mm in series) that is **70..200 N of preload, i.e. most of it**. The DIN 6796 at 13 % of its 1.3 kN flat load does not hold preload: it is too stiff for this joint. On a glued door the foam in the clamp creeps further. Since the push split is governed by the preload (1.3), creep moves the load onto the screw and pane over weeks. | **high**; R6 |
| **Warp from the added moment** | Out of plane: weight × 25 mm ≈ 0.1 N m on a steel-stiffened edge, negligible. In plane: the hinge couple above. Thermal bow: the jacks sit on a soft outrigger (≈ 8 N/mm [E]), so a 0.76 mm bow over 90 mm (8 K gradient, PC) changes the jack force by ≈ 6 N. D does not fight the bow. | low |

## 4. Process: install, tighten, remove

* **Variants.** Plate-mounted (May 2026+): remove plate and screws (T10) and
  keep them. That is reversible, fine. Glued: pierce the tape (Prusa's step),
  fine, but the clamp is then on foam (3, R6). A community fastener
  (Printables 1404177 and similar) may already be in the V on a printer
  "already mounted" by someone else. Then the screw thread length and the
  wedge shape differ. **Add a step: identify and remove any third-party
  fastener, then measure.**
* **Door closed or open.** The lateral slide works with the door closed (40 mm
  free in front). The screw needs the door open. At ≥ 30° the inner face of
  the free edge faces the printer's right side, **where the robot stands**.
  Do the install with the arm powered off and parked away.
* **Reaching the screw.** Yes: the head is in the frame recess only when the
  door is closed. With the door open it sits on the inner face. But step 4..5
  asks one person to hold D1 pushed −x (outside), hold the floating nut's
  Kapton (outside), and drive the screw (inside): **three hands, on both sides
  of the pane**. Add a printed seating wedge (a temporary shim between bridge
  and tip end, or a clamp) that holds D1 seated while you work from inside.
* **0.10 N m by hand.** Two methods:
  * **Gravity method (no tool):** put the short leg of a 2 mm hex key (long leg
    ≈ 50 mm) in the screw, door open, long leg horizontal, and hang
    **204 g** (a 200 ml bottle on a string) from its end. The screw turns
    until 0.10 N m balances: 9.81 × 0.204 × 0.050 = 0.100 N m. Accuracy ±20 %
    (stick-slip, key angle). That beats "finger torque" by an order of
    magnitude.
  * **Torque driver:** one whose range starts at ≤ 0.1 N m. D's "Wera 7440,
    0.1..0.34" is unverified [?]: several Wera 7440 listings give
    0.3..1.2 N m. Check the model before buying. Drivers are least accurate
    at the bottom of their range.
* **The fallback rule must go** (agree with P1). "Turn until the washer just
  flattens, then 1/8 turn" means ≈ 1.32 kN to flatten [practical_D, fasten.it],
  then 1/8 turn = 0.0625 mm more on a ≈ 20 kN/mm PETG stack, i.e. **≈ +1 kN**.
  Total **≈ 2.3 kN = 14 × the specified preload**. Under the nut that is
  ≈ 115 MPa: the nut pulls through or crushes the 3 mm PETG floor.
* **Over-tightening and the pane.** The clamp itself puts the pane in
  compression (7.5 MPa at 0.25 N m; 23 MPa at the "flatten" torque), which PC
  and PMMA tolerate. The cracking risk is bending at the hole if the PETG
  floor is not flat, and the push case (1.3). Cracks start at the hole edge.
  **Inspect in polarised light (phone screen + polarising sunglasses) before
  and after.**
* **Removal.** Fine, except that the head-off D1 is a bare magnet array
  (2.5). Store the head on the seat, or cover the seat.
* **Install as a one-person job.** Lateral slide, seating shim in, screw from
  inside, shim out. Then torque by the gravity method, re-check at 24 h and
  1 week. With the creep in 3 this will not hold the preload; plan a disc
  spring (R6).

## 5. Robot side

| Item | Finding |
|---|---|
| **Grasp failure: wrong face** | The bar spins freely, so its yaw at grasp time is unknown (the sim assumes 62.7°). Fingers closing near 90° to the nominal face can end **across the 40 mm faces**, contacting the 16 × 100 faces: a stable but wrong grasp with a smaller pad. **Check the gripper's closed width after every grasp: 16 ± 2 mm, else open and retry.** |
| **Holding force** | The 37..62 N slip estimate assumes a 1.0 N m hold cap (LeRobot) and μ 0.3..0.5 ABS on PETG. Under ICON the gripper may be position-only. If it is commanded to the bar width (16 mm), the holding force is whatever the position error gives, possibly ≈ 0. **Command closing well past the bar width**, at the hold-torque cap. Printed-on-printed μ can be 0.2 (25 N). PTFE grease from the bar's bearings migrating onto the grip faces gives μ ≈ 0.1 (12 N): the bar then slips out at the high breakaway (12 N). Keep grease off and consider TPU skins (D lists them as optional; make them standard). |
| **Arm stall** | 45 N spec at the closed door, but **only ≈ 2 N continuous** [F, A2]. A stuck door makes the arm stall, which is a pull case: benign for the gizmo, a thermal problem for the arm. Mid-swing the arm reaches 59..117 N [F], so the pull fuse (48 N) is what protects the pane there. Keep it. |
| **Door slam** | 2.4: the head pops at 0.75..1.19 m/s of free-edge speed, and the strip sees push-fuse stress first. |
| **±10.5 mm flexures** | Travel equals the expected path error (10.2 mm from the sim hinge alone at 135°), so there is no margin. Moving the sim hinge to the real pin (forensics s.13) is a prerequisite, not an option. |
| **Bar spin vs grip** | Fine as a torque ratio: friction < 3..5 mN m against a grip torque of ≈ 0.2..0.4 N m, and the rectangular bar is a form fit in the fingers. Watch for **bearing binding** when the two flexure stages deflect differently. A 2 mm difference over 100 mm is a 1.1° tilt, beyond a deep-groove MR126ZZ's ≈ 0.2° misalignment tolerance [E]. Check bar spin at ±10 mm differential deflection (add to K12). |
| **Finger geometry** | The wedge touches over a triangle of 15..27 mm wide strips (2.6 + 0.63 d) [F]. The bar's 1.5 × 45° end chamfers and R4 vertical edges are fine. The real usable gap is 91..95 mm, not 100 [F]. The bar's 43 mm diagonal still leaves ≥ 24 mm per side. |

## 6. The assumption chain (original Core One CAD versus the user's Core One+ Gen 2)

Damage if wrong: **H** = the design fails or harms the door; **M** = reprint
or rework; **L** = a parameter change. "Caught by" says which existing check
detects it before the door is loaded.

| # | Assumption from the original CAD | Evidence for the Gen 2 | Damage if wrong | Caught by |
|---|---|---|---|---|
| 1 | Pane hole Ø3.2 at x −344.9 / z 131.5 and slot at z −106.9 | holes exist on all variants [F]; positions only from the CAD | **H** (no anchor) | M3, K1 |
| 2 | Handle section: 45° flange, 24.5 long, R2/R3 bend, 13.37 leg | same "Metal parts 2/3" part [F], but the screw-mounted revision ("latest version... no adhesive layer") may have a new rev | **M→H** (rib/jaw/bridge fits; push arms) | M5..M7, coupons |
| 3 | **Steel 1.0 mm** | only the CAD's painted outline | **H** (σ ∝ 1/t²: ×1.23 at 0.9, ×1.56 at 0.8) | M7, but only if measured **bare**, at the sheared tip end |
| 4 | **Yield 180..300 MPa** | none | **H** (140 MPa makes the fuse case SF < 1) | nothing; E2 |
| 5 | Frame recesses Ø8, ≥ 2 mm deep, behind **both** screw heads | forum: one head touches the frame on some units [F] | **H** (door does not latch, prints pause) | M4, K2; E10 better |
| 6 | Pane 3.0 mm, PC | PC likely, unconfirmed; thickness from the CAD only | M (pane stress, screw length) | M2, M9, K13 |
| 7 | Glued stack +1.0 mm tape, foam stiffness | CAD conflict (pads inside the pane) [S] | M (build variant); **H** for preload and peel (1.3, 3) | M1, M2 |
| 8 | Leg bears on the pane, U-bend 1 mm off the outer face | CAD | M (strip equilibrium, 1.2) | nothing; E2 |
| 9 | Door mass 0.76 kg, hinge stiffness, 0.25 mm display-bar gap | estimate [F] | M→H (droop rubs or holds the door open) | M10 (short-term only); E6 |
| 10 | Flange straight within 0.5 mm over 170 mm | **forum: factory handles bowed** [F] | M (coupons pass on a short slice, rail binds) | M8, K4; P2's long gauge |
| 11 | Nothing beside the free edge beyond x −381.75 | Gen 2 right side carries the filament sensor and PTFE entry; spool placement is the user's | M (head and swing clash) | not in K-list; measure |
| 12 | Printer top z 274.8; head top 266.5 inside | CAD | L | look |
| 13 | Hinge pin at (4.45, 3.28) for the arc | CAD; the sim still uses (0, 0) | M (radial error eats the flexure travel) | sim change |
| 14 | Door magnets: 2 holders, 1 or 2 magnets each | Gen 2 stacks two [F] | L (opening force only) | M12 |
| 15 | Handle orientation (hinge left, free edge right) | default; the door is reversible [F] | **H** (everything mirrors; frame recess on one side only [F]) | look |

## 7. Over-engineering, and what would meet the real need

The real need is to pull the door open against **1.6..12 N at the bar**
(2..16 N at the handle) and swing it with **< 1 N** after the first degree
[F]. D answers with:

* 416 g (the door goes 0.76 → 1.18 kg, inertia ×2.3);
* ≈ 35 bought parts, including 6 magnets, 6 cut steel discs, 2 shoulder
  screws, 4 inserts, Kapton, epoxy and a torque driver;
* 5 printed parts plus 4 coupons;
* a 1.5 h CAD check;
* a calibration procedure that loads the door to the fuse.

Parts cost ≈ €60..90 plus €40..100 for a low-range torque driver [E].

What I would cut or change:

| Item | Verdict |
|---|---|
| 6 × N52 + 6 steel discs + cones + proof-lock inserts + Kapton calibration (≈ 90 g) | Keep a fuse, but **4..5 magnets at y ≈ 20** (pull 48 / push ≈ 15 N). Calibrate on a bench copy of the seat. Or replace with a spring-return fold: hard stop in pull, ≈ 10 N spring in push, self-resetting. |
| DIN 6796 under the head | Wrong place, wrong rate. Move a soft disc spring under the **nut**, inside D1: DIN 2093-type, ≈ 200..300 N to flat [?], so it rides through creep. This frees 0.85 mm at the frame face. |
| Two M4 jacks with inserts, felt and set screws | They work; fixed printed pads with paper shims would do the same with 6 fewer parts. Optional. |
| Head 187 g | Hollow or 30 × 12 bar, thinner arms: ≈ 120 g [E]. The slam release speed rises ×1.25 and the hinge couple falls. |
| Separate D2 | Absorb into a full-length rail (1.7 option 4) if push capacity must stay ≥ 30 N. |

**No-fuse variant.** Defensible only if all three hold:

1. the arm never pushes the closed door (behaviour);
2. the push the arm can apply is capped in software or by compliance (ICON
   force limit, unknown [F]);
3. the long two-screw rail halves the strip stress.

Then pull is protected by grip slip (approach direction) and the pane
bending at 45 N (13..22 MPa, PC), but **not** at the arm's mid-swing 59..117 N
in the closing axis. So a no-fuse build also needs a pull limit (software).
Without those, do not build a no-fuse version.

**Lighter variant ("D-lite")**, ≈ 270..300 g [E]:

* D1 as is, plus a seating shim and a disc spring under the nut;
* a head with a 4-magnet seat at y ≈ 20 (or a fold), a hollow bar, a weak-link
  tether;
* no proof-lock inserts; bench calibration.

It meets every real load with margin. The push proof is replaced by the rig
test E2.

## 8. Required changes (ranked; each with its trigger)

| # | Change | Trigger number |
|---|---|---|
| R1 | **Cut the push the strip sees to ≤ 15..18 N**: magnet row to y ≈ 20 (or a fold), and/or a frame bumper, and a behaviour rule: the arm never presses the closed door. | bend + concentration **132..162 MPa at the 37 N fuse (t 1.0), 207..254 (t 0.8)** against 140..180 MPa yield; ≈ 18 N allowed at SF 1.5 |
| R2 | **No push proof or push calibration on the user's door.** Calibrate the fuse on a bench copy of the seat. Replace proof steps 3..4 by the sacrificial-handle rig (E2). Keep the pull proof. | each push calibration or proof cycle takes the strip to the fuse level (row above); D11 asks for monthly checks |
| R3 | **Delete "washer flattens + 1/8 turn"**; specify the gravity method (204 g at 50 mm) or a verified ≤ 0.1 N m driver. | ≈ 2.3 kN = 14 × preload; ≈ 115 MPa under the nut |
| R4 | **Nothing on the head side but the button head**: move the spring under the nut. Do the door-close test E10 before printing D1. | CAD gap 0.4..0.6 mm against ±0.5 mm scatter and hot warp; forum reports heads hitting the frame |
| R5 | **Tether weak link ≤ 20 N, or no tether.** | cord ≈ 1..2 kN; bypasses the 37/48 N fuse after 150 mm |
| R6 | **Correct the push statics in the dossier and size the joint for them**: screw 150..240 N, pane at the hole 18..27 MPa, tape in tension near the bend on glued doors, ribs ≈ 55 % not 88 %. Add a soft disc spring so the preload survives creep. Run a CalculiX model of strip + pane + mount, or rely on E2. | strip equilibrium: 0.85 V1 + 2.35 V2 at the screw head; leg clamp left 8..61 N; preload loss 70..200 N from creep |
| R7 | **Make the rib seat positive**: add a +x stop that is not the jaw (an adjustable stop screw pushing D1 −x against the tip end, or a wedge step), and a seating shim for installation. | friction holds the seat only to ΣV ≈ 68..181 N (μ 0.2..0.4); the design push needs 110..220 N |
| R8 | **Measure the bare steel thickness** at the sheared tip end (loupe + caliper, or caliper minus the coating measured at a scratch); scale push limits by t². K3 lower bound 0.95 bare. | σ ×1.23 at 0.9, ×1.56 at 0.8 |
| R9 | **Magnet safety**: pacemaker/ICD rule and label, eye protection at assembly, count magnets (children/pets), re-seat by the bar only. | 0.5 mT at 16 cm; 75 N per magnet; 94..235 N re-seat pull |
| R10 | **Grasp check**: closed width 16 ± 2 mm after every grasp; command closing past the bar; TPU grip skins standard; no grease on the bar faces. | slip 12..62 N depending on μ and hold; wrong-face grasp possible |
| R11 | **Droop and creep test** (E6) before trusting K8. | hinge couple ×1.94; 0.1..0.3 mm predicted against a 0.25 mm gap |
| R12 | Keep the jaw and rib ends ≥ 10 mm short of the rail ends, or round them R ≥ 1.5, so a vertical misuse load does not kink the flange tip at a rail end. | 100 N lean gives ≈ 50 N per rail end against 37..60 N tip first-yield |

### Nice to have (ranked)

1. One rail over both holes (plan B, 1.7 option 4): about halves the strip stress, one part fewer.
2. N42 instead of N52: available, 80 °C, no shims for a first try (agree with `practical_D.md`).
3. Head to ≈ 120 g: higher slam release speed, smaller inertia and droop.
4. A spring-return fold instead of magnets: self-resetting, no magnet hazards.
5. Fixed foot pads instead of jacks.
6. Bearing-binding check at differential flexure deflection (K12 extension).
7. A long flange gauge and a feature coupon (agree with P2).

## 9. Experiments that retire each risk cheaply

| # | Experiment | Cost and time | Retires |
|---|---|---|---|
| E1 | D's M1..M12, plus **bare steel thickness** at the sheared flange tip end; a magnet test that the strip is steel; photos of both screw positions with the door closed (recess); look for any third-party fastener; note the hinge side. | 30 min, calipers | assumptions 1..7, 10, 14, 15 |
| E2 | **Sacrificial rig.** A spare Core One door handle (Prusa spare if sold [?]; otherwise a 1 mm DC01 bent strip as a lower bound) on a 3 mm PC offcut (≈ €10) with the same holes. Install a printed D1 at 0.10 N m. Hang a bucket of water from a 102 mm lever in **5 N steps to 45 N push**, 30 s each. Measure the flange tip and both rail ends with feeler/dial or macro photos against a straightedge (permanent set), whether the leg lifts at the bend side (a 0.05 feeler or paper under the leg), and whether D1 creeps +x (pencil line). Repeat at a 120 N preload. | €10..20, an afternoon | the whole of section 1: split, slip, yield, the screw's share, pane at the hole |
| E3 | The same rig, 50 cycles at the chosen push release: set and paint cracks at the bend. | 1 h | slam / fuse cycling of the bend |
| E4 | **One magnet + one Ø15 × 3 disc** with 0 / 0.3 / 0.6 mm shims, luggage scale, 5 pulls each. Then the full seat on a **bench copy of the interface block**, never on the door. | €5, 30 min | fuse level, model error, shim range, K7 |
| E5 | Torque: gravity method against a borrowed torque driver on a spare stack (PETG floor + 3 mm sheet + leg offcut); then 1 week at 45 °C (on the bed, heated) and check the residual torque. | 1 week, €0 | R3, R6 creep |
| E6 | **Droop**: 420 g hung at x ≈ −400 on a temporary bracket, 7 days including one ABS print at 55 °C. Feeler at the display bar daily. | 1 week | K8, hinge creep |
| E7 | **Electronics**: tape the 6 magnets in the seat's layout to a card at the gizmo position. Move the toolhead to the front-right corner and read the printer's filament sensor values (Sensor info) with and without the card, on both sensors. | 15 min | 2.5 sensors |
| E8 | **Slam**: head on the seat (proof screws out), close the door by hand at increasing speed and film it with a phone slow-motion camera. Note the release speed and any flange marks. | 15 min | 2.4 nuisance releases |
| E9 | **Grip**: real gripper under ICON on a printed bar. Pull-out along the approach with the luggage scale; grasp from bar yaws of 0, 30, 60 and 90°; read the closed width. | 1 h | 5 holding, wrong-face grasp |
| E10 | **Door-close stack test before printing D1**: M3x12 + washer stack + a 3 mm spacer + nut in each hole. Close the door, check it latches, hot and cold, with plasticine or marker in the recesses for contact. | 10 min, €0 | assumption 5, R4 |

## 10. Things D gets right (so they are not lost in a redesign)

* The lateral installation along the flange, with no heel and no cap, is
  clever and checked (`check_D.txt` §5).
* The floating nut plus the MC tolerance study and the coupon ladder is the
  right way to handle an unmeasured door. The finding "unmeasured, a third of
  doors fail" is valuable.
* The pull path is right, and the jacks inboard make it benign.
* z_c 146 (centred on the rail) is a real gain.
* Choosing PETG over PLA, with reasons; the kill-criteria list; and the
  honesty of section 14 ("the single most doubtful number"). This review
  mostly shows that the doubtful number is worse than D thought, and why.
