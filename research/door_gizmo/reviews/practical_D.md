# Practical review of design D (makers' view: buy, print, install, test)

> **Note (2026-12-09):** the geometry generator scripts this document names (`build_A/B/C/D/E.py`, `build_D_rev0.py`, the FEM geometry builders `fem_geom.py` / `blade_geom.py`, `cad/scripts/01_import_step.py`, `02_export_parts.py`, `05_export_region.py`, `export_sim_meshes.py`, `make_tests_E.py`) and the `cad/work/` cache were removed from the repo at the user's request. Their outputs (STEP/STL/3MF, JSON, renders) are kept. Backup of every script and of `cad/work/`: `/home/berti/door_gizmo_generators_backup.tar.gz` (outside the repo). Scripts that still read `cad/work/` (the `check_*`, `render_*` and `cad/scripts/03..09` analysis scripts) need it restored from that backup before they can run again.

Reviewer role: hands-on 3D-printing / fasteners / assembly review.
Written 2026-12-07. Inputs read: `BRIEF.md`, `reviews/design_D.md`,
`facts/robot_and_materials.md`, `facts/real_door_research.md`,
`cad/D_final/build_D.py`, the renders in `cad/D_final/out/img/`, and the print
STLs in `cad/D_final/out/print/` (I measured them with a small numpy script:
bounding boxes, solid volume, horizontal downward faces). Web research for the
hardware. **Nothing was printed, bought or fitted; every real-printer and
real-door statement is unverified.** Confidence tags: **[web]** a vendor/standard page I
read, **[CAD]** read from `build_D.py` or the STLs, **[calc]** my arithmetic,
**[exp]** maker experience / estimate, **[?]** could not verify.

Short verdict: the design is buildable by one careful person with household
tools, but **eight points would stop or hurt a first-time builder** and four of
them are errors or contradictions in the dossier. They are numbered P1..P8 and
repeated at the end of the reply.

| # | Problem | Severity |
|---|---|---|
| P1 | "Tighten until the DIN 6796 washer just flattens, then 1/8 turn" gives about **1.3 kN**, not 170 N (about 8x the intended preload, crushes the PETG floor and loads the pane). The washer flattening load for M3 is about 1320 N [web, fasten.it table]. Delete that rule. | high |
| P2 | The coupons (`with_holes=False` in `build_D.py`) test **only the plan profile on a 28 mm slice**. They do not test: the 168 mm rail on a possibly bowed flange (allowed bow 0.5 mm vs a 0.15 mm rib gap), the nut pocket, the floating-nut slot, the magnet/disc pockets, the insert holes, the cones. Add a long gauge and a feature coupon (section 3). | high |
| P3 | Magnet and disc pockets: CAD 15.3 -> "printed 15.05" for a 15.0 (+-0.1) magnet = 0.05 mm clearance with epoxy. Some magnets will not go in; the epoxy gets squeezed out. Model about 15.5 (printed about 15.2). | high |
| P4 | "M5 shoulder screw 6 x 16, ISO 7379" is a naming trap: real ISO 7379 pairs **M5 with a 6.5 mm shoulder**; the 6.0 mm shoulder with M5 thread is a JIS/Misumi/McMaster-style size [web, ANSI preview of ISO 7379 and Elesa note]. A 6.5 mm shoulder does not fit the 6.0 bore of an MR126ZZ. Buy by dimensions, not by "ISO 7379". | high |
| P5 | The bar's M5 nut: BOM says ISO 4032 (thickness m = 4.4..4.7 mm [exp, standard tables]) but the bar's pocket is 4.2 mm deep. Use DIN 934 (m = 4.0) or deepen the pocket. | medium |
| P6 | M4 insert hole: CAD 5.6 with no shrink compensation -> printed about 5.35, vs a 5.6 mm hole that CNC Kitchen / Accu charts give [web]. Model 5.8. | medium |
| P7 | The 0.25 mm "hole shrink" is applied to every printed target in the dossier, but it is an XY effect. Features whose size is set by **print height** (the nut pocket's 5.75 mm, the z width of the M3 slot) do not shrink. See section 2.5. | medium |
| P8 | Frame recess: a DIN 6796 washer (O.D. 7.0) goes into a recess of nominal O.D. 8.0 (**0.5 mm radial margin, [?] the Gen 2 recess is unmeasured**) and the CAD min gap is 0.6 mm. Door position scatter of +-0.5 mm is normal. Do a plasticine/dye contact test with a sacrificial D2 before printing anything big. | medium |

---

## 1. Bill of materials, checked

Prices are what I could see in search results (many shop pages returned 403 to
my fetcher, so some prices are blank). "Est." = my estimate, not a quote.
Currency as listed. Check the exact page before ordering.

| Qty | Item (as in design_D.md) | Exists as stated? | Where, with link | Price | Comment / mismatch / substitute |
|---|---|---|---|---|---|
| 2 (+spares) | ISO 7380-1 M3x12 button head, hex 2 | **Yes.** Head O.D. 5.7, height 1.65 confirmed [web: [Zoro listing](https://www.zoro.com/zoro-select-m3-050-socket-head-cap-screw-button-black-oxide-steel-12-mm-length-100-pk-m071500300012/i/G2651960/)]. | [RS PRO zinc-plated, 100 pcs](https://ie.rs-online.com/web/p/socket-screws/4839565); [RS PRO stainless, 50 pcs](https://ie.rs-online.com/web/p/socket-screws/2328164); [Aspen 10.9](https://www.aspenfasteners.com/m3-0-5-x-12mm-iso-7380-1-metric-button-head-hex-socket-cap-screws-class-10-9-steel-plain/); Fabory | EUR 17.58 /100 zinc; EUR 8.32 /50 stainless (ex VAT) [web] | Buy a 50/100 box; you need 2 + 2 spares + the glued-handle variant. **A2 stainless is weaker (A2-70 = 700 MPa) but fine at 170 N.** Some "M3x12 button head" are DIN 7380 (same dimensions). Avoid "flanged button" (ISO 7380-2: the flange is O.D. about 7.5, fouls the washer). |
| 2 | DIN 6796 conical spring washer M3 (3.2 x 7 x 0.6, h 0.72..0.85) | **Yes**, dimensions confirmed [web: [fasten.it DIN 6796 table](https://fasten.it/Norms/Norm/DIN_6796)]. | [norelem](https://norelem.es/en/Product-overview/Flexible-standard-component-system/07000/Nuts-screws-washers-securing-elements/Conical-spring-washers-DIN-6796/p/agid.18394); [Monroe Engineering M3](https://catalog.monroeengineering.com/item/flat-springs/din-6796-conical-washers/m3?plpver=10); McMaster; Würth | norelem shows "0.15" EUR (the page snippet; pack size [?]) | Load to flat **about 1320 N** [web]. At 0.10 N m the washer is barely loaded: it is a soft spacer, not a "torque indicator" (P1). Washer thickness 0.6 + cone height: stack 0.85. See P8 for the recess. |
| 2 | DIN 562 M3 square nut, 5.5 AF x 1.8 | **Yes** [web: [Fabory DIN 562 M3 m 1.8 s 5.5](https://www.fabory.com/en/square-thin-nut%2c-large-pack-din-562-steel-zinc-plated-11h-large-pack-m3/p/24770030001)]. | [McMaster 18-8 stainless DIN 562](https://www.mcmaster.com/products/jam-nuts/thread-size~m3/); [Aspen zinc](https://www.aspenfasteners.com/m3-0-5-din-562-metric-thin-square-nuts-class-4-steel-zinc-plated/); Fabory; Prusa spare "M3nS" [? not checked] | Est. EUR 3..8 per 100 | **Pitfall:** DIN 557 square nuts are thicker (M4: 3 mm vs 2.2 mm for DIN 562 in McMaster's tables [web]); Amazon "M3 square nut" listings often do not say which. A thicker nut still fits the open pocket but then the 12 mm screw engages less beyond the nut: measure the nut (1.8 mm) before use. **Class 4 (soft) nuts are fine at 170 N.** |
| 6 | NdFeB disc **N52, O.D. 15 x 8**, axial | **N52 not found.** Only N42 found for 15 x 8: [first4magnets 15 x 8 N42](https://www.first4magnets.com/product/15mm-dia-x-8mm-thick-n42-neodymium-magnet-69kg-pull-19749) (GBP 9.73 ex VAT, pack size [?], 6.9 kg quoted pull); supermagnete S-15-08-N is N42 too (page 403, dossier says 60.8 N [DS]). N52 15 x 3 and 15 x 5 exist (first4magnets F215-N52). | first4magnets, supermagnete, AliExpress / Amazon "15x8 N52" (unvetted) | Est. EUR 2..4 each; 6 = EUR 12..24 | **Use N42 and skip shims? The dossier says 6 x N42 = 292 N at 0.3 mm gap [C]: that is the same release force as the N52 + 0.3 mm shim target.** That is a better buy (grade is available, no shim needed for a first try), but then you cannot trim the force *down* with shims to below about 292 N without an extra gap; plan to trim with Kapton **up** (each layer lowers the force). Check O.D. tolerance (supermagnete states +-0.1 [? page not read]). **Safety:** a single 15 x 8 N42/N52 can pinch skin and shatter a nickel coat if allowed to slam onto steel; wear glasses. |
| 6 | Steel disc O.D. 15 x 3, low-carbon, zinc-plated | **No exact product found.** Closest: [first4magnets 15 x 2 mm countersunk mild steel disc](https://www.first4magnets.com/product/15mm-dia-x-2mm-thick-x-42mm-c-sink-nickel-plated-mild-steel-disc-20455) (hole in the middle), [supermagnete 15 x 15 x 3 plate with a countersunk hole](https://www.supermagnete.de/eng/magnet-counterparts-to-screw-on/metal-plates-with-countersunk-hole-15-x-15-x-3mm_MC-15-15-03) (square). | Cut 3 mm slices from O.D. 15 round bar S235 / 1018 / 1.0037 (hacksaw + file; about EUR 5..8 per metre), or a laser-cut shop, or order "blank steel discs 15x3" | Est. EUR 5..15 | **Substitute that works:** 2 mm discs. Flux check [calc]: face field about 0.45 T x 177 mm2 spread over the disc rim cross section pi x 15 x 2 = 94 mm2 gives about 0.85 T, well below saturation (about 2 T), so a 2 mm disc loses almost nothing; the dossier modelled 3 mm. **Do NOT buy stainless (A2/304): non-magnetic or weak.** Test every disc with a magnet. A hand-sawn slice is not flat: face it on sandpaper on a flat plate until the gap under a straightedge is below 0.05 mm, or the 0.3 mm gap budget goes. |
| 2 | MR126ZZ bearing 6 x 12 x 4 | **Yes**, standard miniature size. | [AndyMark MR126ZZ](https://www.andymark.com:443/products/6-mm-round-id-shielded-bearing), [Zoro EZO stainless](https://zoro.com/ezo-bearings-shielded-600mm-bore-dia-85-lb-mr126zzp6mc3srl/i/G4575901), [123bearing](https://www.123bearing.com/bearing-housing/deep-groove-bearing/single-row/mr126), [Lily 10-pack](https://www.lily-bearing.com/products/mr126zz/), Walmart/Amazon 20-packs | USD 1..4.40 each, packs 10..20 at USD 11..20 [web] | **Pitfalls:** "MF126ZZ" / "SMF126ZZ" are **flanged** (RS lists one at GBP 11.68): wrong; 686ZZ (6 x 13 x 5) and 606 (6 x 17 x 6) are different; "MR126-2RS" has contact seals that add drag: the bar must spin at < 3 mN m, so use **ZZ** (open shield) and wash out the factory grease or use light oil. Buy a 10-pack. |
| 2 | Shoulder screw, O.D. 6 f9 x 16 shoulder, M5 x 9.5, head O.D. 10 x 4.5 | **The dimensions exist, but not as "ISO 7379".** ISO 7379 covers shoulders from **6.5 mm** [web: [ANSI preview of ISO 7379](https://webstore.ansi.org/preview-pages/ISO/preview_ISO+7379-1983.pdf)]; M5 goes with 6.5. The 6 mm / M5 / 9.5 mm thread / head 10 x 4.5 size is commercial (JIS-like). | [Zoro Select M5-0.80, 9.5 mm thread, 16 mm shoulder, alloy steel, 5-pack](https://www.zoro.com/zoro-select-shoulder-screw-m5-080-thr-sz-95-mm-thr-lg-16-mm-shoulder-lg-alloy-steel-5-pk-m071110600016/i/G2958952/) (listing text says shoulder 6, head 10 x 4.5, thread 9.5); [McMaster metric shoulder screws](https://www.mcmaster.com/products/metric-steel-shoulder-screws); [Misumi catalogue pages](https://tw.c.misumi-ec.com/book/BMJ1_ENG_M01/pdf/1080.pdf) | price not retrieved (Est. USD 4..10 for 2..5) | P4. The dossier's own BOM line contradicts itself ("Elesa ISO 7379-6-M5-16" and "not ISO 7379 size"); drop the Elesa part number. Order by **"shoulder 6 mm, 16 mm long, thread M5, thread length 9.5, head 10 x 4.5"** and **measure the shoulder with calipers when it arrives (must read 5.97..5.99 = f9)**. Hex socket is 3 mm. The shoulder length 16 is load-bearing (the head's stack height is computed from it, `LIP_T` in `build_D.py`): 15 or 20 mm is not a substitute. |
| 2 | Hex nut M5 | ISO 4032 M5: s = 8, **m = 4.4..4.7 mm** [exp: standard tables]. Pocket depth in the bar is **4.2 mm** [CAD `nut_pocket_h_cad`]. | any | Pence | P5: use **DIN 934 M5 (m = 4.0)** or model the pocket 4.9 deep. Class 8 is fine; do not use a nyloc (the dossier is right): thickness. |
| 2 | Washer DIN 433 6.4 x 11 x 1.6 | Matches ISO 7092 M6 small series [exp]. | any | Pence | Buy steel, not nylon. Check that the washer thickness is 1.6, not 1.0 (the M5 DIN 433 is thinner); a wrong thickness changes the stack and axial play 0.2..0.8. |
| 2 | M4 heat-set insert, L about 8 | [Prusa M4 standard 50 pcs (CNC Kitchen, 8.1 mm long)](https://www.prusa3d.com/en/product/heat-set-inserts-m4-standard-50-pcs/) | Prusa, Ruthex, Amazon | USD 11.99 for 50 [web] | Recommended hole **5.6 mm (-0/+0.1)** [web: [Accu chart](https://accu-components.com/au/p/488-threaded-insert-hole-size-charts-for-3d-printing-pla-petg-resin)]. See P6. |
| 2 | Set screw ISO 4026 M4x16, flat point | Yes (hex socket 2 mm). | any hardware shop | EUR 2..3 / 20 pcs | Do **not** buy cone-point (ISO 4027) or dog-point: the foot pad bore is Ø3.6 and the flat tip must bear on the pad. The 16 mm length is tight: tip is 2 mm inside the pad bore, only 6 mm of thread reaches into an 8 mm insert [CAD, my layout read; verify in the first dry fit]. If the screw cannot reach the pane with the jack retracted, use M4x20. |
| 2 | M3 heat-set insert x 5.7 (proof lock) | Yes. | CNC Kitchen via Prusa, Ruthex RX-M3x5.7 | USD 10.99 / 100 [facts file] | hole 4.2 CAD -> about 3.95..4.0 printed, consistent with the 4.0 recommendation. The lock holes are horizontal in the print (axis along x): expect a slightly egg-shaped hole; fine for an insert. |
| 2 | ISO 4762 M3x12 | Yes. | any | cents | The socket head of a 4762 is 5.5 O.D.; counterbore 5.95 printed. Fine. |
| 2 | Felt dot O.D. 12..14 x 1 | Yes. | furniture felt (hardware store) | cents | Use the thin 1 mm felt, not 3 mm. |
| 1 | Cord O.D. 1.5 x 150 mm | Yes. | any | cents | |
| - | Kapton tape, **0.065 mm** | Polyimide tape with adhesive is typically 0.06..0.07 mm (3M 5413 about 0.069 mm [exp]). Buy 19 or 25 mm wide. | Amazon / electronics shop | about EUR 6..10 | Measure one layer with calipers or by stacking 10 layers; **use the measured value in the shim table.** The shims go between two hard faces under 295 N: tape compresses a little. |
| - | Loctite 243 / PTFE grease (Super Lube 21030) / epoxy | Yes. | hardware | EUR 8..15 each | **Epoxy on PETG is weak (PETG is a poor glue surface); the magnets rely on the pocket walls (see 2.4).** A 5-minute epoxy is easier than a 24 h one for 6 magnets in a row; use the slow one only if you can wait. Use a PETG-compatible choice: sand the pocket walls with 240 grit and degrease. |
| 1 | Filament: PETG about 0.4 kg + coupons | | Prusament PETG | Est. EUR 25..30 for a 1 kg spool | **My solid volumes [CAD, STL]:** D1 217 g, D3 188 g, D4 76 g if 100 % solid; the dossier's 149 / 109 / 29 g are for 4 perimeters + 15..20 % infill: plausible, but with 5 perimeters and the 100 % modifiers D1 will be nearer 170..190 g. Plan **0.6 kg** (fit coupons, a second try of D1, strings). |

**Tools missing from the dossier's list (buy or borrow):** feeler gauges 0.05..1.0 mm
(about EUR 8); a 300 mm steel straightedge; a set of drill bits (also used as pin
gauges); calipers (0.02 mm) and a depth rod; a spring scale 0..5 or 0..10 kg
(a hanging scale with peak hold if possible); a small clamp pulley; plasticine; a
paint pen or nail polish for witness marks; craft knife, small files, 240 grit;
glasses. **Torque driver (see 4.4):** the dossier names "Wera 7440 series,
0.1..0.34 N m": **wrong**. The 7440 covers 0.3..1.2 N m; the 0.10..0.34 N m
model is the **7430** (graduation 0.015 N m, +-6 % [web:
[Wera 7400 series](https://www.wera.de/en/tools/series-7400-kraftform-adjustable-torque-screwdrivers-01-30-nm-with-rapidaptor-quick-release-chuck),
[RS listing 0.1..0.34 N m](https://sg.rs-online.com/web/p/torque-screwdrivers/1231828)]);
price not retrieved (Est. EUR 100..150 [exp]). A cheap lever method is given in
4.4.

**Cost.** Hardware (3D-printer owner with common tools and glue): about
**EUR 70..130** [est., from the prices above and my estimates for the rest],
filament EUR 15..30, gauges and consumables EUR 20..40. A torque screwdriver
adds EUR 100..150; the lever method costs nothing. Total about **EUR 105..200**
without a torque driver. Lead time: the shoulder screws and N42/N52 magnets are
the long items; order them first.

---

## 2. Printability, part by part

Printer: Prusa Core One+ 0.4 mm nozzle, PrusaSlicer, `Prusament PETG @COREONE`
(250/250 C, bed 85 C, fan 30..60 %, bridge fan 60 %, chamber nominal 35 C
[facts, measured profile]). Perimeters are 0.45 mm wide: 1/2/3/4/5 perimeters
= 0.45/0.9/1.35/1.8/2.25 mm. Overhangs: 45 degrees from vertical is safe, up to
about 60..75 degrees is workable in PETG [facts, official docs].

### 2.1 D1 mount (print standing on its z 58 end, 106 x 43 x 168 mm) [STL]

* **What I measured** [STL]: the bottom contact patch is only **about 1200 mm2**
  (the profile of a thin, bent section) under a 168 mm tall, 217 g solid part. The
  outrigger is a **5 mm thick, 68 mm long plate standing on its edge 168 mm tall**
  with three diamond windows. Horizontal downward faces (the only true
  bridges), clustered by print height: 45 mm2 at print z 76.4 (the nut pocket
  ceiling, 8 mm wide: fine), **136 mm2 at print z 159.5 (a 9 x 16 mm ceiling
  under the top end cap above the spine's slot)**, and a few mm2 of tiny items.
  Everything else leans 45..48 degrees from vertical (diamond windows, jack
  boss undersides). So **"no supports" is credible**; worst case is the 9 mm
  wide cap ceiling, which PETG bridges with a little sag (0.2..0.4 mm, not a
  functional face: 1.5 mm clearance above the head's spine). If it sags into the head's slot, shave it
  with a knife.
* **Stringing in the flange slot:** the jaw-to-body groove is only about 1.9 mm
  wide and 14 mm deep, with 168 mm of height. PETG will string across it every
  layer; the strings stack up into a curtain that **eats the 0.25..0.55 mm jaw
  gap** and the 0.15 mm rib gap. Print with retraction at the profile value, **wipe on retract on**, "avoid crossing
  perimeters" on, and plan to clean the groove with a razor blade and dental floss
  before the first fit.
* **Brim:** use **"outer only"**; an "outer and inner" brim fills the 1.9 mm slot
  and the nut pocket mouth and costs 20 minutes of knife work. The 5 mm brim in
  the dossier is right for a 1200 mm2 footprint of a 168 mm part; consider
  **mouse ears at the rail's two outer corners** instead and a 3 mm brim where
  the slot starts.
* **First layer / elephant foot:** the profile's 0.2 mm elephant-foot
  compensation [facts] helps, but **the bottom 0.4 mm of every rib, the jaw and
  the wedge face will still be slightly fatter**. This bottom edge is the lead
  edge when the rail meets the flange, because the rail enters the flange sideways
  along its whole length. Chamfer the bottom (z 58) and top (z 226) edges of the slot
  with a file or blade before the first fit (30 seconds).
* **Thin walls and gaps vs a 0.4 nozzle:**
  * the jaw is 1.8 mm = 4 perimeters: OK; ribs R 1.5 (3 mm wide): OK as two
    perimeters plus gap fill; the rib crest radius is 1.5 mm, well above the 0.2
    mm the nozzle can follow;
  * the wedge-face gap of 0.85..1.15 mm and slot widths of 1.8 mm: resolved;
  * the bridge's clearance of 0.45..0.75 and the 0.15 mm rib clearance are
    **below what you can trust** (the nozzle repeats to about +-0.1 mm on a good
    day): this is why coupons are required; the dossier says so, and I agree.
  * the **floor under the nut is 3 mm = 15 layers of 0.2 mm**; the nut pocket
    ceiling bridges 8 mm: fine; **the thread engages the nut, not the plastic.**
* **Nut pocket and M3 slot:** the pocket opens at the wedge face, so the nut goes in
  from the V side; it prints without supports because the ceiling bridges only
  7.3 x 8.5 mm. Its height (5.75 mm) is a print-height dimension and is **not
  reduced by hole shrink** (P7): printed about 5.75..5.85, a DIN 562 nut (5.32..5.5 AF)
  has about 0.3 mm play in z, which is right. Its x width (7.3 -> 7.05) is an XY
  hole and does shrink. The M3 slot (3.6 x 5.0 CAD) is a horizontal slot with axis along y: the
  z width stays about 3.6 and the x length shrinks: **a printed slot of about 3.6 x 4.75**,
  not "3.35 x 4.75".
* **Magnet pockets (6 x Ø15.3 CAD, 8 mm deep, axis horizontal, teardrop):**
  fine to print (45 degree tip, 8 mm depth, 24 mm pitch, 8.7 mm webs). But the
  printed size is the issue (P3): horizontal circles come out squashed in the
  horizontal direction (-0.25) and about right in the vertical one, so **15.3 CAD
  gives about 15.05 across, 15.25 vertically**; with a magnet of 15.0 +0.0/-0.1
  [? tolerance as vendor-stated; read it on the page] it is a press fit at
  best. Set the CAD to **15.5** (printed about 15.2 across) and put in a 0.3 mm
  chamfer; the glue then has a 0.1 mm film. **Pocket depth:** an 8 mm blind
  depth in XY also loses 0.1..0.2 mm: the magnet sits 0.1 proud, and the air gap
  of 0.6 mm drops to 0.5 (force +10 %). Measure the depth with the depth rod
  on a coupon and set it to 8.2.
* **Cones, pads:** the pad faces are vertical walls 140 mm tall: good flatness.
  A cone is an outside feature (+0.05..0.1 per face) while its recess is an
  inside feature (-0.25 on diameter): the dossier counts the recess shrink but
  not the cone's growth, so **the real radial clearance is about 0.05..0.1,
  not 0.15** [calc]; some cones will bind. Include a cone/recess pair in the
  feature coupon.
* **M4 insert holes** (axis along y, horizontal): P6.
* **Warping:** a 168 mm PETG rail does **not** warp like a flat long part
  because it stands up (the long axis is z, the layers are 106 x 43 mm).
  Risks in this orientation are different: (a) the thin outrigger plate wobbles
  at 168 mm height (ringing marks; slow the layers at the end); (b) corner lift
  of the 106 mm base (PETG on a smooth PEI sheet needs glue stick as a
  release agent per Prusa [exp]; textured sheet: no issue); (c) top layers of a
  tall part cool differently: keep the chamber door closed, no extra fans;
  (d) **dimensional creep in z**: the rail's length matters little (+-0.2).
  If the base lifts, rebuild with the brim and print at 85 C bed; do not try
  ABS/ASA/PC for a first trial.
* **Seam:** aligned seam on the outrigger's back is right.
* **Time/mass:** my guess for the structural profile at 50 mm/s outer wall:
  **9..13 hours, 160..190 g** [exp].

### 2.2 D2, D5

D2 (7 g) lies on its sole: trivial, 100 % infill; **print it first (about 20
minutes)** and use it as the hardware / recess / torque rehearsal (section 3).
D5 foot pads (Ø14 x 2.5, Ø3.6 bore): flat, trivial. Note [CAD]: the pad bore is cut so
that only **0.6 mm (3 layers)** of the pad remains under the screw tip; the
screw's flat end pushes on that 0.6 mm skin: at 26 N it is fine (about 3 MPa), but print the
pads 100 % solid, with the bore at the top, and expect the tip to cut into them.

### 2.3 D3 head frame (flat, 241 x 155.5 x 37 mm) and D4 bar

* **Bed fit:** 241 mm along X on a 250 mm bed leaves 4.5 mm each side; there is
  no room for a skirt or brim and the purge/prime line must not be placed in
  that strip. **Check that the slicer places it** (`--center` and a skirt of 0).
  If it does not fit, split the head into arm and spine pieces with dovetails
  (that is a design change): do not rotate to fit the diagonal (it needs 273 mm).
  Use 3 mm mouse ears on the two corners of the arm ends, plus glue stick.
* **Warping:** 5600 mm2 of contact is a good base; the long arm ends are the lift
  risk (PETG, 241 mm). Bed 85 C, door closed, no brim: expect 0.2..0.5 mm
  lift at the corners; use mouse ears.
* **Flexure blades 1.0 mm x 22 x 46:** 1.0 mm is two perimeters (0.9 mm
  nominal, arachne may give 0.95..1.1). Stiffness scales with the cube of the
  thickness: **+-10 % thickness is +-33 % stiffness** [calc]. The dossier lists
  1.36 N/mm; **the real value must be measured on the first print**
  (hang 500 g, measure deflection) and nothing else is calibrated. Add this to the
  coupons (3.2).
* **Bearing pockets** (Ø12.40 CAD with 3 crush ribs): horizontal-axis teardrop with ribs. The press fit is a
  matter of 0.05..0.1 mm on three ribs: a trial pocket in the feature coupon is cheap;
  press the bearing on the outer ring with a socket, never on the shield.
* **Steel-disc pockets:** P3 applies (15.3 -> 15.5 CAD).
* **D4 bar** (stands on the end face): 443 mm2 contact, 100 mm tall, U slot: use a brim 3 mm,
  3 perimeters. The hex pockets are vertical (nut drops in from the end); their
  ceilings are 8 mm hex bridges: fine.
* **Bar friction:** bearings, washers and a 3.5 mm gap: nothing printed rubs.

### 2.4 Magnets and glue

Epoxy bonds PETG weakly; a 15 mm magnet in a pocket also gets pulled **out**
by the steel with up to about 60 N when the head tips off. The cylinder area
of an 8 mm deep pocket is about 377 mm2: even a 1 MPa bond holds 377 N, but
only with a real glue film. Fix: pocket 15.2 printed, roughen with 240
grit, degrease with IPA, 2-part epoxy, **press the magnet to the pocket floor**
and check protrusion with the depth rod (the face must be flush to 0.0 .. -0.1
below the relieved face; a 0.1 mm proud magnet raises the force about 10 %).
Do the soldering (inserts) **before** the magnets go in; N52 loses strength
above 60..80 C [exp], and never heat the part after gluing.

### 2.5 Are the dossier's printed targets consistent with the shrink and clearance rules?

Rules in `facts/robot_and_materials.md` C2..C3: holes -0.25 mm in diameter
(XY), outside features +0.05..0.1 per face, moving parts at least 0.3 mm.

| Target in the dossier | My check | Verdict |
|---|---|---|
| Magnet pocket 15.05 for a 15.0 magnet | 0.05 mm, vs a glue fit that needs 0.15..0.2 | **inconsistent (P3)** |
| Steel disc pocket 15.05 | same | inconsistent |
| M3 insert hole 4.2 -> 3.95 | matches CNC Kitchen's "model 4.2" | OK |
| M4 insert hole 5.6 -> 5.35 | no compensation applied; the chart value is 5.6 | **inconsistent (P6)** |
| M3 floor slot "3.35 x 4.75" | z width is not an XY shrink (P7) | wrong z value, harmless |
| Nut pocket 5.75 -> "5.5" | z is a print-height dimension: stays 5.75; a DIN 562 nut (5.32..5.5) gets about 0.25 play | the dossier's number is pessimistic, the real one is fine |
| Nut pocket x 7.3 -> 7.05 | XY: shrinks; float +-0.78 | OK |
| Cones: "radial clearance 0.15 printed" | cone grows, recess shrinks: about 0.05..0.1 | **optimistic** |
| Bearing pocket 12.15 + crest 11.85, MR126ZZ 12.000 | consistent with the 0.05..0.1 per side rule for crush ribs | OK (needs a trial) |
| Shoulder lip hole 6.85 CAD (6.6 printed) for a 6.0 shoulder, washer cbore 11.6 for 11.0 | 0.3 mm radial / 0.3 mm radial: consistent with "0.3 mm moving clearance" | OK |
| Bar shoulder hole 6.40 -> 6.15, thread hole 5.6 -> 5.35 | locating fit 0.15 diametral: slip fit, OK | OK |
| Bar nut pocket 8.45 AF -> 8.2 for s = 8.0 | OK; **depth 4.2 < 4.4..4.7 (ISO 4032)** | **depth wrong (P5)** |
| Rib clearance 0.15 CAD (variants -0.10..+0.30) | ribs are outside features: printed clearance about 0.05..0.10 smaller; intended as a sliding fit, not a "moving 0.3" one; the coupon ladder decides | acceptable only because of the coupons |
| Jaw 0.25..0.55, bridge 0.45..0.75, wedge 0.85..1.15 | within +-0.15; not repeatable to better than +-0.1 | acceptable with coupons |
| Head-to-D1 gaps 0.5 (floor link) and 1.5 (arms), flexure stops | >= 0.3 mm moving rule; the 0.5 mm one has +-0.15 | OK |
| Pads flat 0.1 | vertical walls, 140 mm tall | OK |

### 2.6 Corrected print settings (all PETG, 0.4 nozzle, 0.20 mm layer)

| Setting | D1 | D2 | D3 head | D4 bar | D5 pad | coupons |
|---|---|---|---|---|---|---|
| Profile base | 0.20 STRUCTURAL, Prusament PETG @COREONE | same | same | same | same | same, or PLA for a quick first fit only |
| Nozzle / bed | 250 / 85 (keep the profile; the dossier's 245..250 is fine) | | | | | |
| Perimeters | 5 (not 4) | 4 | 3, **4 round the stage roots** | 3 | 4 | 3 |
| Infill | 20..25 % gyroid; **100 % modifier** around the nut pocket, M3 floor, seat block, jack bosses, the two M3 insert bosses, and the magnet pockets (6 perimeters) | 100 % | 15 % gyroid; 100 % round stages, arm roots, seat | 15 % | 100 % | 100 % |
| Top/bottom layers | 5/4 | 5/4 | 5/4 | 5/4 | | |
| Brim | **outer only**, 3..5 mm | none | none (no room); mouse ears | outer only, 3 mm | none | none |
| Seam | aligned, on the outrigger's back | rear | on a non-seat face | on a face away from the grip | | |
| Supports | none; **delete or knife-trim the 9 x 16 cap ceiling sag**; check every first-layer slot | none | none | none | | |
| Retraction / stringing | as profile; **wipe while retracting on, avoid crossing perimeters on**; clean slots afterwards | | | | | |
| Fan | profile (30..60 %), bridge fan 60 %; do **not** lower the fan to "improve strength" on 45-degree faces | | | | | |
| Elephant foot | 0.2 (profile); file the bottom edge | | | | | |
| Orientation | as dossier | | | | | |
| Estimated time | 9..13 h | 0.3 h | 7..10 h | 2 h | 0.2 h | 0.7 h each |
| Mass (my estimate) | 160..190 g | 8 g | 110..130 g | 30 g | 1 g | 12 g each |

---

## 3. Fit-coupon plan and measurement list

### 3.1 Is the dossier's plan enough? No. What it covers, what is missing

Covers [CAD, `build_D.py`]: four 28 mm slices of the plan profile, x -352..-318 only, rib
variants -0.10/0/+0.15/+0.30, marked 1..4 by notches, **built with
`with_holes=False`**.

Missing:

1. **No full-length test.** The rail is 168 mm long and enters the flange along its
   whole length at once. The dossier allows a flange bow of 0.5 mm over 170 mm (K4)
   but the rib gap is 0.15 mm. A bowed or twisted painted flange will bind a stiff
   168 mm rail that four short 28 mm coupons pass at all three heights.
   **Add a "long gauge":** the same plan profile, the full 168 mm, printed in
   PETG (or PLA for a first look) with 2 perimeters and 10 % infill (about 45..60 g,
   3..4 h), 4 mm walls ground off the interface block and outrigger. It tells you
   about bow, twist, sliding friction over the whole length and the real lead-in.
2. **No test of the anchor stack:** hole location, slot play (the MC says play
   0.11..0.46 mm), nut pocket, the screw reaching the nut, head and washer vs the
   frame recess. This is what D2 gives you; **print D2 first** (7 g, 20 minutes)
   and use it as the anchor coupon at the lower slot z -106.93.
3. **No feature coupon for pockets:** magnet/disc pocket ladder (15.2 / 15.3 / 15.4
   / 15.5 CAD), M3 insert hole (4.0 / 4.2 / 4.3), M4 insert hole (5.6 / 5.8 / 6.0),
   a cone and a recess, a bearing pocket with crush ribs, nut pocket (z 5.75), M5 nut pocket
   4.2/4.9 deep. One print, 40 x 60 x 24 mm, about 1 hour. This is the cheapest
   insurance in the whole project.
4. **Only the rib clearance is laddered.** If the jaw or the bridge binds (angle
   error, thicker sheet), none of the four variants fixes it. Make the ladder
   two-dimensional: A = (rib -0.10, jaw +0.0), B = (0, 0), C = (+0.15, +0.15), D = (+0.30, +0.30).
5. **Flexure blade stiffness:** one blade-pair coupon (1.0 mm wall, 22 x 46) printed in the
   head's orientation; hang 0.5 kg and read the deflection. It also checks the
   blade thickness your slicer really produces (0.9 / 1.0 mm).
6. PLA vs PETG: the dossier notes PETG prints "about 0.05 fatter": **do the final
   choice in PETG**; if you have time print all coupons in PETG; PLA coupons are
   only to see whether the part fits at all.

### 3.2 Handle gauge (printable, recommended)

A "profile card": a 2 mm thick, 100 % PETG or PLA plate 60 x 60 mm printed flat
(20 minutes) with, at 1:1, the nominal pane edge (3 mm), the strip, the bend R2/R3,
and **the flange as three lines at 43, 45 and 47 degrees** with scale ticks
at x = 3, 8.7 and 15 mm from the pane edge giving the expected V gap (3.2, 9.4,
15.6 mm). Hold it against the top end of the flange, where the 35 degree cut lets
you see the profile from above (door open 90 degrees), or against a photo at 1:1.
A second item, **a stepped go/no-go block** (gap steps 3.0 / 9.2 / 9.4 / 9.6 and 15.4
/ 15.6 / 15.8 mm), slides into the V from the hinge side, since the V is open
there. Drill bits do the same job if you lack printing time.

### 3.3 Measurements (dossier section 9), doable with calipers and a phone? And what is missing

| # | Doable? | Comment |
|---|---|---|
| M1 handle version | yes | look into the V from the hinge side; the Prusa plate is dark metal with two threaded columns; foam tape = soft grey strips. With a **screw-mounted handle the plate is behind a loose strip**: be ready (4.1). |
| M2 stack, pane thickness | yes | calipers over pane + leg at the free edge, 0.02 resolution. Measure at 3 points. |
| M3 holes | partly | the leg hole is visible; the pane hole behind it only through the leg hole: measure x from the strip's inner edge with a depth rod; **z has no datum**: use the printer's top edge or the strip's top end (z 248.2 [S]) with a ruler. A phone photo with a ruler in frame (rectified) gives about +-0.3 mm. |
| M4 frame recess O.D. and depth | **hard** | you need to measure with the door open: calipers (inside jaws) for O.D., a drill bit or the caliper depth rod for depth; look from the side with a torch. **Add a plasticine/dye test (P8):** put a D2-sized screw + washer in, smear lipstick or a dot of oil paint on the head and washer, close the door, open: look for a mark on the frame. Do this before printing D1. |
| M5 flange angle | yes, with a trick | a phone clinometer needs a flat reference: lay a 300 mm steel ruler on the flange's outer face and the phone on it; the resolution is 0.1 degree but the repeatability is about +-0.3; or use the profile card from a top photo. Measure top, middle, bottom. |
| M6 V gap at x 3 / 8.7 / 15 mm | yes | open to the hinge side: slide drill bits or feeler stack in; a caliper depth rod is awkward. |
| M7 sheet thickness at the tip and tip height | yes | calipers at the free tip. |
| M8 straightness over 170 mm | yes | straightedge along the tip edge (the flange is 24.5 mm wide; put the edge on the outer face), 0.05 mm feelers; **be sure to measure the bow in the direction that matters (normal to the flange, not just along z)**, and also **twist**: measure the V gap at both ends. |
| M9 pane material | weak | ask Prusa support; the "dull ring" tap test is unreliable. Treat as PMMA (fragile) until proven otherwise: do not run the proof pull. |
| M10 droop: pane bottom to display bar gap 0.25 [S] | yes | feelers; hang 400 g with a cord loop at the handle's mid-height and measure the free-edge drop with a ruler (resolution 0.5): **needs a dial gauge for 0.2 mm; otherwise use a camera and a straightedge line.** |
| M11 free space 40 mm in front of the free edge, strip to frame corner 2.18 mm | yes | ruler. |
| M12 breakaway force at the handle | yes | luggage scale; note units: 1.6 kg = 15.7 N. |

**Missing, add these:**

* **M13 recess/clearance contact test** (see M4): head + washer vs the frame (P8).
* **M14 hole spacing** between the two holes (z 131.5 and -106.93 gives 238.4 mm in the CAD): confirms the plate and the datum for D2.
* **M15 Prusa's own screw type** and the two screws' heads: take a photo; the M3x8rT head O.D. (about 5.5 [?]).
* **M16 door mass** with a kitchen scale (hold the door while the printer sits on the scale? simpler: compute: skip unless needed) and **hinge detents / how far the door stays open unaided**: a heavier free edge (+0.37 kg) may let the door swing while you work; plan a prop (a book, a clamp).
* **M17 painted flange surface:** paint thickness (0.05..0.15 mm) adds to the rib sliding fit; measure the strip with and without paint at a chipped spot, or scratch-test with a fingernail. Try the first coupon on a hidden spot at the strip's top tab.
* **M18 free space for the finished part:** the head sits 72 mm beyond the printer's side (x -454 vs -381.75): **check the room/shelf sides**.
* **M19 temperature of the pane** after a long print (with a thermocouple or IR thermometer) before you decide on PETG: the dossier uses 35..45 C [E].

### 3.4 Order of events

1. Order the long-lead parts: shoulder screws (check the shoulder O.D.), magnets,
   discs.
2. Measure on the real printer (cold, unplugged): M1..M3, M5..M8, M11, M14..M18.
3. Print (in this order): **D2 + profile card (about 40 minutes)**, **feature coupon (1 h)**, 4 rib coupons (about 3 h total), **long gauge (3..4 h)**.
4. Dry fit on the real door with the Prusa plate in place or removed (4.1): D2 screw test, **M13/M4 contact test**, 4 coupons at three heights, long gauge.
5. Update `P` in `build_D.py` (FLANGE_DEG, STACK_DY, C_RIB, 15.5 pockets, 5.8 insert
   hole, nut pocket depth), rebuild, check the print STLs.
6. Print D1 (9..13 h), D3 (7..10 h), D4 (2 h), D5 x 2.
7. Prepare hardware: heat-set inserts first, then magnets and discs (24 h glue),
   bearings, bar, head assembly.
8. First install of D1 + D2 without the head (4.2); droop test M10 (K8).
9. Add the head locked with the proof screws; acceptance test (section 5).
10. Unlock, calibrate the fuse, record shims and torque; 20 open/close cycles; only
    then bring the arm.

---

## 4. Install and removal, walked step by step

### 4.1 Preconditions

Printer cold and unplugged; door open; clear 40 mm (and a free hand) in front of
the free edge; both hands needed: **work with the door open 60..90 degrees**
(the dossier's "30 degrees" is the minimum that a hex key can reach, but at 30
degrees the free edge's inner face is shaded by the frame and you cannot see the
head or the nut). The door must be **propped** (book, clamp, helper): the door
mass 0.76 kg plus a 0.37 kg load 360 mm from the hinge produce about 1.3 N m
about the hinge, which can swing it [calc; hinge friction unknown].

### 4.2 Reach and geometry, answering the questions in the task

* **"Can a hand reach the screw whose head sits behind the strip's inner leg?"**
  The head is on the chamber side of the door (inner face), at x -344.9, 8.7
  mm from the pane's free edge, and nothing is behind it when the door is open.
  A 2 mm hex key (a ball-end or a short T-handle) or a Torx bit reaches it
  easily with the door open at 60 degrees or more. When the door is closed the head
  disappears into the frame recess (Ø8 [S]).
  **The hand trouble is elsewhere:** D1 must be held in place on the outside with one
  hand while the other drives the screw, and the screw has to find the floating
  nut; so you need either a helper or **a clamp that holds D1 against the
  flange** (a spring clamp on the sole and the pane edge works).
* **"Does the door need to be open, how far?"** Yes, 60..90 degrees for the screw
  steps; lateral D1 sliding works at any angle (dossier 1.3), but doing it with the door
  open is easier.
* **"Is the sideways slide-on really free of the frame, seals and the display bar?"**
  In the CAD yes: the slide passes with a minimum gap to the strip of 0.150 mm
  (the rib clearance) at the end, the frame is >= 37 mm away and the display bar is below the door [CAD].
  **Unverified:** the CAD has no door seal or gasket (the Core One's door has a thin
  edge seal on the frame, [?]), the real frame is not the STEP's frame, and
  the display bar gap is 0.25 mm at the door's bottom edge only. Also, **the
  insertion path needs the whole 168 mm rail at the right angle within about
  0.2 degrees at once** (0.3 mm over 168 mm): it is not a "light even friction" operation for a first-timer.
  The real tolerance helper is the 1 mm steel sheet, which flexes slightly:
  expect to wiggle; start with the lead end (bridge end) at the lowest or highest position
  and rotate on.
* **"The torque 0.10 N m without a torque tool?"** See 4.4.

### 4.3 Install (screw-mounted handle, Prusa plate) with times

Time: first time **60..90 minutes** with all parts prepared (not counting glue
cure and printing); the second time about 15 minutes.

1. **Door open 60..90 degrees, propped.** With both Prusa M3x8rT (T10) out
   the strip is only a spring clip over the pane edge and can slide off.
   **Sequence that works:** remove the lower screw; slide the plate out of the V
   (towards the hinge) while the **upper Prusa screw stays in, loosened two turns**
   so the strip still hangs on it. (The plate's threaded columns are at both
   holes, so the loosened upper screw is held by the strip only: keep a hand on
   it.) Fit **D2** (step 3); only then remove the upper screw and fit D1.
2. Keep the plate and both screws in a labelled bag: you need them again.
3. **D2** in the lower slot first (the dossier's order is right): nut pocket loaded with the DIN 562
   nut held with a Kapton strip; M3x12 + DIN 6796 from inside; **hand-tight + lever
   method (4.4)**. D2 now holds the strip while you work on D1. **Check the D2
   screw really finds the nut** (you can feel it: a smooth 3..4 turns, no jam).
4. **D1, lateral slide.** Retract both jacks first (the dossier says so). Hold D1 with the sole
   about 20 mm off the pane, offset along the flange; the jaw must pass over the flange tip
   edge. **Use the long gauge as practice**: it takes five minutes and shows the feel.
   If it does not slide freely, **stop**: forcing it bends the 1 mm flange.
5. Push D1 outwards (-x) until the ribs stop. **Do not "tap" it with a hammer.**
6. From inside, M3x12 + DIN 6796 into the floating nut. **Do not use the screw
   to pull D1 into position**; the nut floats 0.8 mm, D1 must already sit.
   Tighten with the lever method (4.4).
7. Jacks: run them down until the pad touches, then 1/4 turn (0.18 mm for an
   M4x0.7 thread: 1/4 turn = 0.175 mm [calc]). A feeler or a piece of 0.05 mm paper
   between pad and pane shows the contact.
8. **Close the door slowly**: it must latch (magnets), the heads go into the
   recesses; open and look for contact marks (P8).
9. Fit the head: shims on the pads (4 layers), the head snaps on; **keep your
   fingers away from the pads: there is a 295 N pinch between steel and magnets
   (6 magnets + discs)**. Fit the proof-lock screws (M3, 0.3 N m: a short
   screwdriver, no tool: stop when snug; the inserts are brass in PETG).
10. **If anything goes wrong at step 3..6, put Prusa's plate and screws back at
    once.** The printer is usable with the plate.

Glued handle: same but **no plate**; the tape is under the strip; pierce the tape
with an awl through the leg hole (Prusa's own step); use the `STACK_DY = -1`
build; the dossier's note about the washer 0.4 mm from the frame applies
(P8: **leave the DIN 6796 washer out in this version**).

### 4.4 Getting 0.10 N m without a torque screwdriver (and why the dossier's rule is wrong)

* **Dossier rule:** "turn until the washer just flattens, then 1/8 turn". The M3
  DIN 6796 flattens at about 1320 N [web] and that is the force at which it stops
  being a spring: the torque for 1.3 kN preload at K = 0.2 is T = 0.2 x 0.003 m x 1320 N = **0.8 N m**, eight times the dossier's limit of 0.10 N m and above
  its "never above 0.15 N m". That would crush the 3 mm PETG floor (about 8 MPa at
  170 N becomes about 60 MPa) and load the pane. **Delete the rule.**
  (The washer is still useful as a soft spacer, but at 170 N it is almost
  undeflected: only about 0.03 mm of its 0.25 mm range [calc].)
* **A hanging-weight lever:** a 2 mm hex key with a measured arm length L
  (distance from the screw axis to the point where you hang a weight). A
  weight of m kg at the end gives T = m g L. With L = 100 mm, **m = 100 g gives
  0.098 N m**; with L = 50 mm use 200 g. Method: tighten the screw by feel, then
  hang the weight (a bag with 100 g of coins, checked on a kitchen scale) at the
  arm's end with the arm horizontal; add one turn at a time **until the arm stays
  horizontal and no longer drops** under the weight: it is at about 0.1 N m
  [exp: breakaway torque is about 1.1..1.3 x tightening torque for a lubricated
  screw]. The accuracy is +-20 %, which is the same as a hand torque
  screwdriver's real-world accuracy at the bottom of its range (the Wera 7430 is
  +-6 % at best [web]).
* **Check it twice:** paint a line over head and leg; re-torque after 24 h and 1 week (PETG relaxes about 11 % per week [dossier]).
* **Cheaper still:** buy the Wera 7430 only if you plan to build more than one.

### 4.5 Is the order safe for the door and the handle plate? Remaining risks

* With the plate and strip released the strip can slide; **D2 first** (right).
* The door's polymer pane is brittle at the hole: never use the screw to pull
  parts together; never exceed 0.15 N m.
* Dropping the strip (0.15..0.17 kg) on the floor will bend it: do the work over a towel.
* The proof test is on the door's own steel flange: see section 5.
* Do the install when the printer is cold: the pane warms up to 35..45 C [E] and PETG at 40 C is
  not far from its glass transition (HDT 68 C).

### 4.6 Removal (dossier 7.4) and how long

Door open 60 degrees, propped. Head off the seat (tip it: about 48 N pull or 37 N push; or remove
the two lock screws and pull straight in -x with 300 N: **do not do the 300 N pull by hand**; tip it),
untie the tether, jacks up, **remove the two M3 screws from the inside**, slide D1 back along
the flange (+u) and off, pull D2 toward the hinge. Refit Prusa's plate and its two M3x8rT
("firmly but gently", the same torque as before: the plate's threaded columns are
steel, so about 0.3 N m). Time: about 15..20 minutes.

---

## 5. Proof / acceptance test with a spring or luggage scale

The test in the dossier (section 10) is right in structure. Practical notes:

* **Units:** 1 kgf = 9.81 N. 25 N = 2.55 kg, 30 N = 3.06 kg, 35 N = 3.57 kg, 37 N = 3.77 kg, 45 N = 4.59 kg, 48 N = 4.89 kg, 60 N = 6.1 kg.
* **Hand pulling for 30 s drifts +-10 %.** For the **30 s holds** (design 30 N, proof 45 N) use **a dead weight over a pulley** (a water bottle bag: 3.06 kg and 4.59 kg, weigh it on a kitchen scale) with the luggage scale in series as a check, not the hand. For the push (-y) direction route the cord along the printer's side to the back with a clamp pulley at the printer's rear corner. For the F_z test hang the weight straight down.
* **Peak release (fuse calibration):** a luggage scale usually shows the last stable
  value, not the peak. Film the display (phone, 60 fps) and read the frame before the
  head tips; or use a hanging scale with "peak hold"; pull slowly (about 2 s) and straight (a 15 degree error moves 25 % of the load into the radial axis).
* **Scale quality:** a luggage scale's accuracy is +-1 %..+-2 % of full scale (a 50 kg scale: +-0.5..1 kg), **which is +-5..10 N and the same size as the fuse window**. **Use a 0..5 kg or 0..10 kg spring scale (Pesola-type, +-1 %) or a digital 10 kg hook scale** and calibrate against known weights (a 2 kg bag of sugar x 2, a 5 L water bottle).
* **Zero check:** hang the 3.06 kg dead weight on the scale before trusting it.
* **Cord loop:** the bar spins, so a loop round it at mid-height will turn the bar until the cord rides on a face or corner; accept about +-5 % scatter and always load in the same arrangement.
* **Pass/fail:** use the dossier's criteria, with these measurements:
  step 1/2 no slip (paint marks intact), **set < 0.5 mm**: measure it with calipers between a fixed pointer (tape a bent paper clip to the printer's side) and the bar before/after; **door latches**.
  step 3/4 (push): the flange paint is the witness: look with a magnifier at the rail ends and rib lines for cracks; **white lines in the paint = stop (K6)**. The flange root reaches 101..150 MPa [C, dossier]; mild steel yields 180..300 MPa [?]: **a permanent set of the flange is not a safe outcome**; check the flange straightness again (M8) before and after.
  step 5 radial/vertical: bar returns to centre within 0.5 mm.
  step 6 fuse: pull 48 +-5 N = 4.4..5.4 kg, push 37 +-4 N = 3.4..4.2 kg, three times each; if the ratio pull/push differs from 1.31 by more than 15 %, **inspect the pads and cones for dirt or glue** before shimming.
  step 7 20 open/close cycles; bar spins free; no new marks.
* **Calibrating with Kapton:** one 0.065 mm layer per pad changes the pull release by about 2.1 N (4 %) [dossier]; confirm the layer thickness with calipers over a 10-layer stack. Start with **4 layers on both pads**; log (layers, pull, push) on a label.
* **Check after every test:** screw paint line (torque), the nut floor through the pane (white stress marks in the PETG), the pane at the hole and under the pads in raking light, the flange paint, the head's blade roots, the cones and pads (burnished marks), the tether.
* **Hazard:** at the fuse release the head leaves the mount with a snap: you are holding a 187 g part on a 150 mm tether next to your face: safety glasses.

---

## 6. What a first-time user will get wrong, and a short DO NOT list

Most likely mistakes (ordered by how likely and how costly):

1. Buying the wrong hardware: "ISO 7379 M5 shoulder screw" (6.5 mm shoulder), 686ZZ/flanged bearings,
   stainless steel discs, DIN 557 nuts, M5 nuts of 4.7 mm.
2. Over-torquing the M3 (the washer rule, or a normal screwdriver): cracked pane.
3. Skipping the coupons and printing the 12-hour D1 first (62 % success unmeasured, 99 % with measurements and
   coupons, per the dossier's own Monte-Carlo [CAD]).
4. Forcing the slide-on: a 1 mm flange bends and the paint cracks.
5. Starting the install with the door closed or the strip loose; dropping the strip.
6. Letting magnets slam: pinched fingers, chipped coating; or heating the part after gluing.
7. Not cleaning the flange slot of strings (jaw gap lost) or leaving brim in the slot.
8. Measuring the 0.1 mm things with a ruler.
9. Gluing the magnets in loose: neighbouring magnets (24 mm pitch) and the steel tools can flip or pull a magnet out of its pocket during curing. Glue them one at a time, polarity the same for all six (easier handling; the steel discs do not care), and keep steel away until cured.
10. Forgetting to put Prusa's plate back (or to keep it) and then reinstalling the screws too tight.
11. Running the arm before the acceptance test and the K1..K13 checks.

**DO NOT**

* Do not drill, cut, glue or paint anything on the door; never tighten above 0.15 N m.
* Do not use the washer-flattens rule; do not use a power screwdriver anywhere on D1/D2.
* Do not buy "ISO 7379" shoulder screws without checking the 6.0 mm shoulder.
* Do not force D1 on, and do not tap it with a hammer.
* Do not install with the door closed, un-propped, or the printer hot.
* Do not put fingers between head and mount when it snaps on; do not stack magnets.
* Do not use stainless steel for the discs.
* Do not use PLA for the mount (HDT about 55 C).
* Do not run the proof pull on a PMMA pane more than once; do not skip the long gauge.
* Do not drive the arm into the head until the acceptance test is signed off.

---

## 7. Printable checklist (one page)

```
DOOR GIZMO D: BUILD / INSTALL / TEST CHECKLIST     date ______   printer S/N ______

A. BUY (check dimensions, not names)
[ ] ISO 7380-1 M3x12 (head O.D. 5.7 x 1.65) x4   [ ] DIN 6796 M3 washers x4
[ ] DIN 562 square nuts M3 (m 1.8, NOT DIN 557) x4   [ ] MR126ZZ 6x12x4 (not flanged) x2 + spare
[ ] shoulder screw: shoulder 6.0 mm (NOT 6.5), 16 mm long, M5 x 9.5 thread, head 10x4.5 x2
    shoulder measured ____ (5.97..5.99)   [ ] M5 nut DIN 934 (m 4.0) x2   [ ] washers 6.4x11x1.6 x2
[ ] magnets 15x8 N42 or N52 x6   [ ] steel discs 15 x 2..3, magnetic (test with a magnet!) x6
[ ] M4 inserts x2   [ ] M3 inserts x2   [ ] M4x16 flat-point set screws x2   [ ] ISO 4762 M3x12 x2
[ ] Kapton 0.065 mm  [ ] epoxy  [ ] Loctite 243  [ ] PTFE grease  [ ] felt dots  [ ] cord
[ ] feeler gauges, calipers + depth rod, straightedge, drill bits, spring scale 0..5/10 kg,
    clamp pulley, 2 kg + 5 L dead weights, plasticine, paint pen, glasses

B. MEASURE (printer cold)                                       value   OK?
[ ] M1 handle: plate / tape ____   [ ] M2 stack ____   [ ] M3 hole x ____ z ____ dia ____
[ ] M4 recess dia ____ depth ____   [ ] M13 dye test head+washer: contact? Y / N
[ ] M5 flange angle top/mid/bot ____ / ____ / ____ (43..47, spread <= 1 deg)
[ ] M6 V gap at x3/8.7/15: ____ / ____ / ____   [ ] M7 sheet ____ (0.9..1.1) tip ____
[ ] M8 flange bow ____ (<= 0.5 over 170) twist ____   [ ] M11 free space >= 40 mm
[ ] M14 hole spacing ____ (238.4)   [ ] M18 room beside the printer for the head (72 mm)
STOP if K1..K4 fail.

C. PRINT FIRST (cheap, fast)
[ ] D2 + profile card   [ ] feature coupon (pockets, inserts, cone, bearing, nut)
[ ] 4 rib/jaw coupons (in PETG)   [ ] long gauge 168 mm
[ ] Fit: slides on at 3 heights ___   long gauge slides full length ___ variant chosen ____
[ ] pockets measured: magnet ____ disc ____ M4 ____ M3 ____ nut pocket ____
[ ] update build_D.py: FLANGE_DEG ___ STACK_DY ___ C_RIB ___ pockets 15.5, M4 5.8, nut depth

D. PRINT PARTS   (PETG, 0.20, 5 perimeters, brim OUTER ONLY, clean the slots)
[ ] D1  [ ] D3  [ ] D4  [ ] D5 x2   [ ] chamfer slot ends   [ ] strings cleaned

E. PREPARE
[ ] inserts first (245 C), flush   [ ] magnets and discs glued, protrusion 0..-0.1 ____
[ ] bearings pressed (outer ring only), bar spins, friction ok   [ ] head assembled, M5 1.2 N m + Loctite
[ ] nuts taped into D1/D2   [ ] jacks retracted

F. INSTALL (door open 60..90 deg, propped, over a towel; Prusa plate kept in a bag)
[ ] lower screw out, plate out, D2 in (lever torque 0.1 N m, paint line)
[ ] D1 slid on laterally, no force   [ ] pushed out until the ribs stop
[ ] anchor screw + washer (glued handle: no washer), lever torque, paint line
[ ] jacks touch + 1/4 turn   [ ] door closes, latches, no frame contact
[ ] head on pads, 4 Kapton layers, tether, proof-lock screws   [ ] droop <= 0.2 mm (K8)

G. PROOF (dead weights over a pulley, 30 s holds)             result
[ ] +30 N (3.06 kg)  slip? ___  set ___ mm        [ ] +45 N (4.59 kg) pane marks? ___ (PMMA: once)
[ ] -25 N (2.55 kg)  paint cracks? ___            [ ] -35 N (3.57 kg) flange straight? ___
[ ] F_x +-30 N, F_z -20 N: bar back to centre <= 0.5 mm
[ ] unlock; fuse pull ____ ____ ____ (4.4..5.4 kg)  push ____ ____ ____ (3.4..4.2 kg)
    shims ____  ratio ____ (1.31 +- 15 %)
[ ] 20 open/close cycles; bar free; no new marks   [ ] torque paint lines intact
PASS only if every box is ticked. Any K6 / K7 / K8 -> remove, do not run the arm.

H. AFTER
[ ] re-torque at 24 h ____ and 1 week ____   [ ] label on the mount: shims, readings, date
[ ] Prusa plate + screws stored with the printer

Signed ______________
```

---

## 8. What I could not verify

* Anything about the real Gen 2 door, handle, plate, holes, recesses, seals: the
  dossier's geometry is the Core One STEP; I did not see a real printer.
* Vendor prices where the page returned 403 (supermagnete, first4magnets
  product pages, Zoro shoulder screw, McMaster); the quantity in the first4magnets
  15 x 8 N42 listing; whether a 15 x 8 **N52** disc exists in a metric shop.
* Whether ISO 7379's table really has no 6 mm entry: I read the ANSI preview summary
  (scope 6.5..25 mm) and an Elesa note via search results, not the standard itself.
  Either way **measure the shoulder**.
* The M4 jack screw's real reach (read from the CAD parameters only).
* Print times and masses (my experience-based estimates, not sliced).
* The wedge/rib "slides on at 168 mm" claim; the CAD slide check says yes for a
  rigid rail on an ideal flange.
* Magnet forces, epoxy on PETG strength, PETG creep at 35..45 C, N52 temperature limits.
