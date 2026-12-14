# The real door and handle of the Prusa Core One / One+ / One+ (Gen 2): web research

Researched 2026-12-04. Nothing here was measured on a printer. Everything is
from the sources linked next to each claim.

Confidence tags used below:

* **[official guide]**: Prusa's help.prusa3d.com guide or Prusa's own product page or blog. The PDFs were downloaded and read in full (not just summarised).
* **[datasheet]**: Prusa spec line (product page / handbook).
* **[forum]**: Prusa forum post (user claim; Prusa staff rarely answer in these threads).
* **[community CAD]**: Printables model description.
* **[estimate]**: my own calculation or inference; labelled with the inputs.
* **[secondary]**: a search-engine summary of a page I could not open myself.

**Access limits.** printables.com (and the 3dgo.app mirror) answer every automated request with
HTTP 403 / a Cloudflare block, so no Printables page, comment section, licence field or file list could be
opened. I did not try to get round the block. All Printables facts below are tagged
[secondary] (search-engine summary of the page) and every reviewer/comment claim on Printables is
**not found**. Forum posts and Prusa help pages were read directly.

---

## 0. Headline answers

1. **The handle on every variant is a metal part** (Prusa calls it "Door handle ... found in the *Metal parts 2/3* package"). It is not the Core One original only: the Core One kit guide, the Core One+ kit guide and the Core One+ (Gen 2) kit guide all use it. What changed is the *fixing*: glued with two foam-tape strips (Core One, Core One+ until about May 2026) versus **screw-mounted with a metal "door handle plate" and 2 x M3x8rT (from May 2026; the only method in the Gen 2 kit guide)**. The Gen 2 upgrade kit changes nothing on the door.
2. **The Prusa PETG "Door handle" on prusa3d.com is a spare for the Original Prusa Enclosure (MKx)** and is explicitly *not compatible* with CORE One/+ and Gen 2. That resolves the "plastic vs metal" conflict (see section 7).
3. **Door pane**: Prusa calls it "high-end polymer, virtually indestructible"; forum experts say polycarbonate; many users say acrylic. **No Prusa source gives thickness or mass.** (3 mm in the project's STEP is not confirmed by any web source.)
4. **Door mass is not published**; my estimate is about 0.8 to 0.9 kg including handle (section 2.3).
5. **Two magnets** in printed "Magnet Holder" parts in the right-side frame profile, each a 20 x 6 x 2 mm magnet (Core One, Core One+ kit); the **Gen 2 kit stacks two 20x6x2 magnets per holder** (4 in total). No pull force, grade or opening force is published anywhere I could find.
6. **The factory glue is the known weak point** (many threads; one user says the tape is "not rated for 50 C"), and the printer's frame has pre-made recesses for screw heads, so people bolt the handle through the two existing holes in pane and handle.
7. **No robot-arm / cobot door gizmo for a Prusa printer exists** in anything I could find. The nearest prior art is the FarmLoop kit (printed hinge + door bracket + actuator linked to the handle) and print-farm door openers for Bambu printers.
8. **Official CAD exists** (Printables "Prusa CORE One - Full CAD Assembly", STEP + Fusion, Open Community License v1.1, published 2025-12-19), but it predates the May 2026 screw-mounted handle, so the user's STEP shows the *glued* handle.

---

## 1. Door handle: material and fixing

### 1.1 Official statements (primary)

| Fact | Source | Tag |
|---|---|---|
| Core One kit, "8. Trim, Door & xLCD", step 33: "Door handle (1x) found in the **Metal parts 2/3** package". Step 36: "Remove the protective foil from both the adhesive strips on the inside." Step 37: "Align the handle so that the front chamfered part is flat to the door. The top of the handle must be flush with the door. While pushing the handle against the door ... slowly rotate it counterclockwise until the adhesive strips bond to the door. Push the door and handle together firmly in the adhesive strip areas." | [Core One kit chapter 8](https://help.prusa3d.com/guide/8-trim-door-xlcd_835538), PDF read: `prusa-core-one-kit-assembly_2251_guide_835538_en_2026-09-08-115949.pdf` | official guide |
| Core One+ kit, step 35 "Important: new parts": "**Starting May 2026, the door handle is supplied in a screw-mounted version (instead of the glued version).** ... Door handle plate (1x), M3x8rT screw (2x). You can still assemble the door handle using the glued method, but the screw-mounted version provides a more secure, long-lasting fit." | [Core One+ kit chapter 8](https://help.prusa3d.com/guide/8-trim-door-xlcd_982300), PDF `prusa-core-one-kit-assembly_2321_guide_982300_en_2026-09-14-112926.pdf` | official guide |
| Same guide, step 38: "Use a thin T6 Torx key to **pierce the adhesive layer through the screw hole** from the underside of the door handle. NOTE: The latest version of the door handle **no longer includes an adhesive layer and is mounted using a metal counterpart**." So the older handle already has two screw holes, covered by the tape. | same | official guide |
| Same guide, step 38/39 (screw-mounted): "Slide the door handle onto the panel" (Prusa logo on the top side; align handle holes with the two door holes). "Lift the door panel into a vertical position... Insert the door handle plate into the gap between the door panel and the handle on the outer side (the one with graphics). Make sure the threaded columns on the plate face away from the panel. Align these columns with the screw holes in the door panel and the door handle. Secure the handle with two **M3x8rT** screws. Tighten firmly, but gently." (T10 Torx; "rT" is Prusa's torx round-head code.) | same | official guide |
| Core One+ (**Gen 2**) kit, step 34-36: parts "Door handle (1x) found in the Metal parts 2/3 package", "Door handle plate (1x) found in the Metal parts 2/3 package", "M3x8rT screw (2x)"; plate goes "into the grip side of the handle (the outward-tilting side)". Only the screw-mounted method is shown. Parts-preparation image: the plate is a long dark metal strip nearly as long as the handle, with two threaded columns. | [Gen 2 kit chapter 8](https://help.prusa3d.com/guide/8-trim-door-xlcd_1117481), PDF `prusa-core-one-gen-2-kit-assembly_2454_guide_1117481_en_2026-10-14-112551.pdf` (page images viewed) | official guide |
| Step images (Gen 2 guide p. 32/33): the handle is an **orange, bent-sheet U/C-channel that slides over the pane's free edge**, with a short inner leg and an outward-tilting grip flange; the inset cross-section shows a thin sheet, not a solid bar. The inner leg has notches/V-cutouts along it (the door-reversal guide calls them "V-shaped cutouts on the inner side of the door handle" used to orient the door). | same; [door reversal guide](https://help.prusa3d.com/guide/how-to-reverse-the-door-orientation-core-one_828818) (PDF `printer-maintenance_247_guide_828818_en_2026-06-26.pdf`) | official guide (images) |
| The Gen 2 **upgrade kit** (CORE One+ to Gen 2) contains belts, pulleys, expansion joints, a nozzle wiper and spare rivets only; the page says nothing about door/handle/panels. The Gen 2 upgrade guide's disassembly chapter removes the door only by unscrewing "two M3x5rT screws securing the door panel in both hinges". The Gen 2 kit guide even says the door "is pre-labeled CORE ONE+ ... You will apply the Gen 2 upgrade + decal as the final step", i.e. **the door panel part is the same for One+ and Gen 2**. | [Gen 2 upgrade product page](https://www.prusa3d.com/product/prusa-core-one-to-prusa-core-one-gen-2/); Gen 2 upgrade guide PDF `prusa-core-one-to-gen-2-upgrade_2435_guide_1110664_en_2026-08-31.pdf` | official guide |
| The Core One to Core One+ upgrade article lists vent block, filament-sensor lever, printhead cover, spool holder: **no door or handle change**. | [help article](https://help.prusa3d.com/article/prusa-core-one-to-core-one-upgrade-community-version_979820) | official guide |

### 1.2 What is not published (searched, not found)

* Handle sheet thickness, developed width, cross-section dimensions, steel grade, coating, mass.
* The plate's dimensions and material (only "metal counterpart" / "Metal parts 2/3").
* Hole centre distance and hole diameters in the pane and the handle (only "two pairs of holes", M3; see 1.3).
* Tape make/type, width, thickness, area (only "two adhesive strips"; forum: "two strips of glued sponge-like material", i.e. foam tape).
* Whether *assembled* Core One+ (Gen 2) printers shipped after May 2026 carry the screw-mounted handle. The kit guides say so for kits; no document I found states it for assembled units. **Which variant the user's real door has is unverified: measure it.**

### 1.3 Forum / community facts on the fixing

* Handle length is about **43 cm** (Mercur12 says the small printed fastener "cuts the handle length from 43 cm to 37 cm"), which matches the 428 mm strip seen in the project's STEP. [forum] [thread](https://forum.prusa3d.com/forum/prusa-core-one-hardware-firmware-and-software-help/door-handle-falling-off-due-to-poor-fastening-a-nuisance/)
* "There are two convenient pairs of holes in the handle and the door, and enough spare screws and nuts in the kit" and "one of the screw heads touches the printer's frame, so I will have to switch to counter-sunk screws" (Jürgen, 2025-04-05). [forum] [kit thread p2](https://forum.prusa3d.com/forum/prusa-core-one-general-discussion-announcements-and-releases/prusa-core-one-kit-assembly-instructions/paged/2/)
* A Core One+ **assembled** unit (April 2026): "The door and handle have small holes suggesting they should be bolted together ... The exposed side of the tape is mildly tacky"; no bolts were shipped. [forum] [thread](https://forum.prusa3d.com/forum/prusa-core-one-assembly-and-first-prints-troubleshooting/core-one-assembled-setup-issues/)
* The pane's two M3 holes plus recesses in the printer frame take the bolt heads: "M3x8 socket head bolts with nuts. The heads recess into existing holes in the printer frame" (Robert Hill, 2026-06-15). The frame has a recess for only one screw head on the hinge-side upright when the door is reversed, so bolting does not work after flipping the hinges unless a hole is drilled (Teakdamar; Jay drilled a second hole on the left upright). [forum] [thread 1](https://forum.prusa3d.com/forum/prusa-core-one-hardware-firmware-and-software-help/door-handle-keeps-falling-off/), [thread 2](https://forum.prusa3d.com/forum/user-mods/door-handle-replacement/paged/2/), [thread 3](https://forum.prusa3d.com/forum/prusa-core-one-hardware-firmware-and-software-help/door-bouncing-open-just-enough-to-trigger-the-door-switch-pausing-print/?language=en)
* Handle tape cannot be repositioned: "Even if the adhesive has not been pressed on yet, you can't pull it off again; it will rather rip apart the foam tape" (Jürgen); "That adhesive tape is really strong and stubborn"; removal needs a heat gun or hairdryer plus solvent, with the warning that polycarbonate/acrylic scratches and crazes. [forum] [replacement thread p1](https://forum.prusa3d.com/forum/user-mods/door-handle-replacement/)
* Removing the original handle without destroying it needed a 300 W heat gun, a plastic scraper and a cleaner (ron-f). [forum] [door deform thread](https://forum.prusa3d.com/forum/prusa-core-one-hardware-firmware-and-software-help/door-deform-when-printing-abs-50c-enclosure-temperature/)
* The factory handle is **bendable and not always straight**: one owner reported it was curved so the door hit the frame top and bottom; straightening buckled it. Prusa-support replacement was suggested by two users. [forum] [replacement thread p2](https://forum.prusa3d.com/forum/user-mods/door-handle-replacement/paged/2/)
* Jürgen: the original handle "keeps the door straight as the plastic heats inside and cools outside" (a stiffening function worth keeping). [forum] same thread.

---

## 2. Door panel, hinges, magnets

### 2.1 Panel material, size, mass

* **Material**: Prusa's launch blog: the door "made from a high-end polymer", "virtually indestructible", glass rejected as "way too fragile"; the same blog says polycarbonate filled with carbon fibre is for *plastic parts*. [official guide / blog] [blog](https://blog.prusa3d.com/introducing-prusa-core-one-fully-enclosed-corexy-3d-printer-with-active-temperature-control_105477/)
  * Forum experts (Jürgen, others) say **polycarbonate**, "not plexi" (2025-12-18; 2026-03-06). Others and Prusa's own spare-part names say acrylic/plexi ("Plexi set"; "CORE One L door ... plexiglass panel"). Tom's Hardware: "translucent black polymer". Product pages never name the polymer. **Not resolved officially**; PC is the stronger-supported reading (solvent/IPA advice thread: handbook section 11.2 warns against alcohol cleaners on the transparent panels). [forum] [thread](https://forum.prusa3d.com/forum/prusa-core-one-hardware-firmware-and-software-help/remove-adhesive-from-the-core-one-front-acrylic-panel/), [Tom's Hardware](https://www.tomshardware.com/3d-printing/prusa-core-one-review)
* **Thickness**: not stated by Prusa (Plexi set page and CORE One L door page both say nothing). No forum post gives the stock figure. Third-party: community filament doors use 2.5 / 4 mm PC; 3 mm PC panels for an aftermarket top enclosure; none of these are the stock door. **The 3 mm in the project's STEP is the only figure; it is unconfirmed by the web.** [secondary] 
* **Panel size**: whole printer 415 x 444 x 555 mm (X x Y x Z) with 22.5 kg [datasheet] ([product page](https://www.prusa3d.com/product/prusa-core-one/)); "at least 360 mm of clearance in front to fully open the door" [official handbook v1.01, p. 14](https://3dee.at/wp-content/uploads/2025/12/prusa-core-one-manual.pdf). The forum notes the 444 mm depth includes door handle and LCD, chassis depth 415 mm, so handle plus LCD add about 29 mm [forum] ([thread](https://forum.prusa3d.com/forum/prusa-core-one-general-discussion-announcements-and-releases/core-one-build-dimension/?language=en)); the handle's outward flange therefore protrudes roughly 18 to 29 mm beyond the pane's outer face, consistent with the STEP (18.4 mm). [estimate]
* The panel spare ("Plexi set": 2 side panels, top panel, door panel, vent cover) is $57.90; its compatibility list is contradictory (tags "CORE One/+" but also lists CORE One+ (Gen 2) as not compatible); the handle is not part of it. [official guide] [Plexi set](https://www.prusa3d.com/product/plexi-set/)

### 2.2 Hinges

* Two hinges at the left side (default "left-hand" door, hinge side left, magnets right). Each hinge = **Door-hinge-in** (screwed into the frame with one M3x5rT through a rectangular opening in the profile) + **Door-hinge-out** + **Hinge Pin 2 x 40 mm** (steel, chamfered end first). The door's cut-outs slide into grooves on the hinge leaves and the pane is fixed to each hinge with **two M3x5rT** (four in total). [official guide] [kit chapter 8 steps 29-35](https://help.prusa3d.com/guide/8-trim-door-xlcd_835538); Gen 2 kit guide steps 30-33 identical.
* Prusa's launch blog: **the door opens to 180 degrees**, and "you can even flip the hinges and the door to the other side". [official guide / blog] (blog link above) The default handedness is "left-hand". [official guide] [door reversal guide](https://help.prusa3d.com/guide/how-to-reverse-the-door-orientation-core-one_828818)
* Material of the hinge parts is not stated. Prusa's PETG "Door Hinge" spare listed on prusa3d.com is for the MKx/MINI enclosures and is *not compatible* with CORE One/+, Gen 2 ([page](https://www.prusa3d.com/product/door-hinge)). A reseller lists a CORE One door hinge set (door-hinge-out + door-hinge-in + pin 2x40, $6.98) [secondary] ([Partsbuilt](https://partsbuilt.com/door-hinge-set-for-core-one-original-prusa/)).
* **Friction/torque**: nothing numeric. Forum: the rounded hinge corners "rub against the metal frame to act as a kind of detent" at about 0, 90 and 110+ degrees (poster's guess, "I think"); squeak after roughly 300 h to 1 year with plastic dust at the contact points, cured by Prusa grease (one user over 2,500 h without relubricating). [forum] [thread](https://forum.prusa3d.com/forum/prusa-core-one-hardware-firmware-and-software-help/core-one-door-started-squeaking/). **No torque, no swing-friction, no opening-force measurement exists in the sources.**
* **Door sensor**: a mechanical microswitch with an adjustable lever, on the **hinge-side** corner profile ("door switch lever poking through an opening in the profile"; user reports it at the upper left hinge; calibration by a tension bolt). The printer will not print with the door open. [official guide + forum] [door sensor guide](https://help.prusa3d.com/guide/how-to-replace-the-door-sensor-core-one_458290) (PDF read), [Door Open article](https://help.prusa3d.com/article/door-open-31110-core-one-35110-core-one-l-36110-core-one-indx_822480). Disabling: Settings > Hardware > Door Sensor.

### 2.3 Mass (estimate, not found anywhere)

* Pane: 365 x 461 x 3 mm x 1.2 g/cm3 (PC; acrylic 1.19) = about 0.6 kg. [estimate; sizes and 3 mm from the project STEP, not from the web]
* Handle (bent sheet, assumed 1 mm steel, 428 mm long, developed width about 40-50 mm) = about 0.13-0.17 kg; handle plate (screw version) perhaps 0.05-0.1 kg. [estimate]
* **Door including handle: roughly 0.8-0.9 kg (+/- 30 %).** Use a measured value (kitchen scale on the removed door) before sizing loads.

### 2.4 Door magnets

* **Parts** (Core One / One+ kit): 2 x "Magnet Holder" (a **printed** part from the "Printed parts" package), each with one **20x6x2 Magnet**, one M3nS nut and one M3x5rT screw; "The orientation of the magnets does not matter" (so they pull on steel, i.e. on the metal handle, not on a second magnet). The holders are inserted "from the inside" into the bottom and top openings of the **right-side metal profile**. "Keep the magnets apart ... They can break each other!" [official guide] [Core One kit ch. 8 steps 26-28](https://help.prusa3d.com/guide/8-trim-door-xlcd_835538)
* **Gen 2 kit**: "20x6x2 Magnet (4x)" and "Insert **two magnets stacked on each other** into the corresponding pockets in the holders" [official guide] [Gen 2 kit ch. 8 steps 27-29](https://help.prusa3d.com/guide/8-trim-door-xlcd_1117481). This is Prusa's own answer to weak holding; it roughly doubles the holding magnet material in each holder. Whether assembled/upgraded Gen 2 printers have it is not stated for upgrades (the upgrade kit lists no magnets).
* The door-reversal guide calls the holder the "Door-magnet" ("there is a magnet inside the printed part").
* Magnet grade, coating, pull force, holder wall thickness: **not published**. Community holders move the magnet "closer to the front" (stronger hold) or use three 5x5 magnets per holder; no force figures.
* **Holding quality**: "not terribly firmly", "not super firm" (forum). At chamber temperatures above about 50 C the door warps and pops open (see section 3). Prusa support, per a Core One L thread, blamed door warping and pointed to a thinner-walled holder with "thus a stronger force". [forum] [Core One L thread, secondary](https://forum.prusa3d.com/forum/prusa-core-one-l-hardware-firmware-and-software-help/door-pops-open-while-printing/)
* **Order-of-magnitude estimate (not sourced)**: a 20x6x2 neodymium block pulls about 5-10 N against thick steel in direct contact; through a printed wall and a 1 mm steel handle probably a few N each, so **the door's closed holding force is of order 5-20 N in total**. [estimate; verify with a spring scale on the real door]
* **Force to open by hand**: no measurement in any source (searched forum, Printables search snippets, Prusa help).

---

## 3. Known failures and what people did

Threads read directly:

| Thread | Problem | Fixes reported | Outcome |
|---|---|---|---|
| [Door handle falling off due to poor fastening](https://forum.prusa3d.com/forum/prusa-core-one-hardware-firmware-and-software-help/door-handle-falling-off-due-to-poor-fastening-a-nuisance/) (Oct 2025) | handle detaches (adhesive "feet") | Printables 1404177 (two small printed PETG wedges, wider contact on the panel); plain nuts; printed wedges (hyiger) | nuts "work fine" (hyiger, Jürgen); Mercur12: nuts load the panel around the holes by the handle's lever action. Jürgen: Prusa uses bare screw heads on the hinge side, "much higher forces". No Prusa reply. |
| [Door Handle Keeps Falling Off](https://forum.prusa3d.com/forum/prusa-core-one-hardware-firmware-and-software-help/door-handle-keeps-falling-off/) (Jun 2026, "Core 1 Plus") | tape strips let go | (a) Printables 1404177 ("no issues since", marked best answer, ebruchez); (b) screw from the back + nut on the front (gooner; M3 from an MK4S build); (c) M3x8 socket-head bolts + nuts, heads sit in frame recesses (Robert Hill, "elegant"); (d) white construction glue (mnentwig, "held for weeks", excess peeled off without damage); (e) printed parts + carbon-fibre arrow shaft (Conrad) | all reported working; none stress-tested |
| [Metal handle not sticking to the door](https://forum.prusa3d.com/forum/prusa-core-one-assembly-and-first-prints-troubleshooting/metal-handle-not-sticking-to-the-door/) (Jan 2026; assembled printer) | handle never attached; re-gluing failed | 1404177; white construction glue ("Benzisothiazol variant"), held | Luke: "Manual doesn't mention it. Wish it used the screw holes" |
| [Door handle replacement](https://forum.prusa3d.com/forum/user-mods/door-handle-replacement/) p1 and [p2](https://forum.prusa3d.com/forum/user-mods/door-handle-replacement/paged/2/) (2025) | tape tears when repositioned; "incredibly weak" adhesive; handle bows so door cannot close | 2 screws + 2 nuts in existing holes (Kyosuke_14); Plasti Dip / paint / printed covers (cosmetic); carbon rod handle + steel strapping + printed blocks (Conrad, 6 mm pultruded tube; "plexi tends to crack around mounting screws", so strapping spreads load) | Jürgen (Dec 2025): "I don't think I have read about any cracked doors yet" |
| [Door deform when printing ABS (50 C+)](https://forum.prusa3d.com/forum/prusa-core-one-hardware-firmware-and-software-help/door-deform-when-printing-abs-50c-enclosure-temperature/) (Mar 2025) | door warps and its edge sits open, magnets cannot hold | tightened hinge screws without play; moved handle inward; **re-taped the full length of the handle with new double-sided tape** (heat gun 300 W, scraper, cleaner); tomtim: two small screws + tape, "glue isn't rated for 50 C" | ron-f: "quite perfect warm sealing" at 58 C. Biomech: door stays flat at 55 C; stoneymonster saw it at only 33 C. Prusa not involved. |
| [Door bouncing open ...](https://forum.prusa3d.com/forum/prusa-core-one-hardware-firmware-and-software-help/door-bouncing-open-just-enough-to-trigger-the-door-switch-pausing-print/?language=en) | door cracks open when chamber about 55 C, trips the sensor | stronger magnet holder (Printables 1316457, "door stays VERY shut now"); rubber band; a second drilled screw hole on the hinge-side upright | worked |

Other facts from these threads:

* Adhesive brands: **none named by anyone** (no VHB, no 3M number). White construction glue, "Essence F" cleaner, Goo Gone, Plasti Dip are the only products mentioned.
* The bottom handle screw head touches the chassis side; pressing the bottom of the door can pop the top out (Jay). Heads that stick out hit the frame: use low-profile or countersunk screws, or the existing frame recesses.
* Acrylic/PC cracking around screw holes is a **worry**, not a reported failure, in all threads.
* Nothing reports the handle itself (metal) deforming under the door's heat except bowing at the factory.

---

## 4. Prior art (all [community CAD] unless stated; details are [secondary] because Printables could not be opened)

| Model | How it attaches | Dimensions / material | Reported results |
|---|---|---|---|
| [Prusa Core One Door Fastener, chwiede (1404177)](https://www.printables.com/model/1404177-prusa-core-one-door-fastener) | small wedge behind the metal handle; **2 x M3 screws (M3x8 or M3x10 torx) through the existing holes, threaded into the printed part, no nuts**; heat-insert variants since Oct 2025; long, short and "grip" versions | PETG per forum ("two small pieces of PETG"); the small version leaves 37 of 43 cm grip length | best answer in 2 forum threads; "no issues since" (ebruchez); Printables comments not readable |
| [Hex Nut/Bolt Mount, asassano (1545750)](https://www.printables.com/model/1545750-prusa-core-one-door-handle-fastener-hex-nutbolt-mo) | block, flared and round styles; 2 x M3 nuts + M3x10 or **M3x12 if there is no foam tape** | not stated | n/a |
| [CoreOne door handle fix, BogoRin (1452660)](https://www.printables.com/model/1452660-coreone-door-handle-fix) | **M3 countersunk bolts** spreading the load; threads into the part or takes a nut | recommends PETG or better; PLA "not tested for prolonged high temperature" | n/a |
| [Prusa Core One door handle, kermit (1341943)](https://www.printables.com/model/1341943-prusa-core-one-door-handle) and [larger magnets remix, Localwost (1425849)](https://www.printables.com/model/1425849-prusa-core-one-door-handle-by-kermit-for-larger-ma) | printed replacement handle on the two door holes: short M3 threaded inserts, 2 x M3x8, **10x6x2 magnets** (remix: 20x6x2); v1.1 no-magnet and large variants | printed | Localwost: the original "kept falling off", reprint "holds well" |
| [Door Handel, stwebi (1442972)](https://www.printables.com/model/1442972-prusa-core-one-door-handel) | printed handle, 2 x M3x8 through the two door holes; two original 20x6x2 magnets behind the panel | PETG 0.2 mm | n/a |
| [Dowel Door Handle, le1parrain (1485417)](https://www.printables.com/model/1485417-prusa-core-one-dowel-door-handle) | adapter that takes a **19 mm (3/4 in) wooden dowel**; M3x8/10 torx; two 20x10x3 magnets | PETG-CF (PLA works) | n/a |
| [Assistive door handle, Uca (1238522)](https://www.printables.com/model/1238522-assistive-door-handle-prusa-core-one) | covers the original handle, attached with magnets (2 x 12x2, 6 x 4x2) | about 23 g, 1 h 28 min, PETG, 0.2 mm; last update 2025-03-22; about 26 likes | made because the paint peeled |
| [Clip-on cover, Ryan Barnett (1536731)](https://www.printables.com/model/1536731-core-one-door-handle-clip-on-cover/files) | clip-on cover over the *provided metal handle* | 18 g PLA, 0.15 mm, STL + 3MF, updated 2026-01-01 | n/a |
| [Door Handle Cover, Nick Avila (1275006)](https://www.printables.com/model/1275006-prusa-coreone-door-handle-cover) | removable sleeve over the metal handle, double-sided tape along the inner edge | PETG, flat on the bed with grid supports (author: needs an XL-size bed; a split two-piece version was added later) | n/a |
| [Door magnet holder, stronger hold, Ray J (1316457)](https://www.printables.com/model/1316457-prusa-core-one-magnet-door-holder-stronger-hold) and [5x5 magnets, Jason Englert (1340153)](https://www.printables.com/model/1340153-strong-door-holder-for-core-one-w-5x5-magnets) | replace Prusa's magnet holder | PCTG in the second | reported to keep a bouncing door shut |

**Robot / cobot / automation prior art (searched):**

* **No robot-arm door-opening gizmo for any Prusa printer found** (Printables, forum, web). The reBot arm project's own PR for the Core One in this repo's upstream ([intrinsic-omts-3d-printing PR #4](https://github.com/intrinsic-opensource/intrinsic-omts-3d-printing/pull/4)) tilts the grasp and moves the printer but never addresses the door or handle.
* **FarmLoop (3D Farmers) for the Core One**: replaces the stock door hinge with a printed hinge and "door bracket" (2 x M3 bolts + nuts), connects the door handle to the bracket with an M3 bolt and a quick-release pin, and drives it with a **linear actuator via an M4 bolt**. Kit includes a door-opener button. [help article](https://help.3d-farmers.com/getting-started/assembly/prusa-core-one/) [official third-party guide]. This is the only door-automation hardware for the Core One I found; it modifies the hinge (not allowed by our requirement 4).
* Bambu printers: 3DQue $129 auto door opener ([Tom's Hardware](https://www.tomshardware.com/3d-printing/new-auto-ejection-tool-for-bambu-lab-print-farms-automatically-ejects-finished-3d-prints-from-the-machine-usd129-kit-includes-auto-door-opener-and-special-bed-surface-for-frictionless-part-ejection)); MakerWorld "Motorized door opener for P1S" (20 kg servo + Raspberry Pi). Not applicable to the Core One's door.
* [SimplyPrint](https://simplyprint.io/compatibility/prusa-core-one): bed ejection on the Core One is done by the toolhead pushing the print out through the front door, "which must stay open"; the Core One door sensor must be disabled for this; robot arms signal "plate is clear" over API/webhook.
* Prusa's own farm page ([Pro AFS](https://www.prusa3d.com/p/prusa-farm/)) says nothing about doors, handles or Core One modifications.

---

## 5. Temperatures, gaps and the neighbourhood of the free edge

### 5.1 Chamber and door temperature

* Max chamber temperature **55 C** for the Core One / One+ (datasheet, [product page](https://www.prusa3d.com/product/prusa-core-one/) "Max chamber temperature 55 C / 131 F"); "heat up to 55 C using only the heatbed" ([handbook, p. 27](https://3dee.at/wp-content/uploads/2025/12/prusa-core-one-manual.pdf)). A comparison page lists Gen 2 as "not stated"; Prusa's Gen 2 pages do not change it. [datasheet / secondary]
* PLA/PETG: chamber kept under 30 C by fans with the door closed (Tom's Hardware). ABS/ASA/PC: forum reports **50 to 58 C** (ron-f: 58 C; Biomech: 55 C; Jay: about 55 C then the exhaust fans start). [forum]
* **No measurement of the door's outer-surface temperature or of the handle region exists in the sources** (searched; no thermal-camera review found).
* **Estimate**: 1-D steady state, chamber air 55 C, room 22 C, 3 mm polycarbonate (k about 0.2 W/mK), assumed film coefficients about 7 (inside) and about 9 W/m2K (outside): outer face about 35-38 C, inner face about 38-45 C (more near the bed's radiation). The handle's inner leg (inside the chamber) and the pane edge sit at about 45-55 C. The part of any gizmo that lies on the outer face of the pane is at about 35-40 C; a bar 100 mm beyond the free edge is in room air (about 22-30 C). [estimate: choose PETG/ASA/PC, not PLA, for anything touching the pane edge or the metal handle]
* Heat damage already seen at the door: warping above about 50 C (some at 33 C), foam tape not trusted at 50 C (tomtim), door edge sits open and then the microswitch pauses the print. A gizmo that pulls the door at those temperatures must not depend on the magnets holding, and must not add a rigid tie that fights the pane's thermal bow.

### 5.2 Gaps, seals, and what lies beside the free edge

* **Seals**: the door seats against adhesive door seals on the frame: "Side door seal (longer, 2x)", "Top door seal (shorter, 1x)" (thickness not stated; the guide starts the seal "offset from the corner by a distance equal to the seal thickness"). [official guide] [kit chapter 8 steps 23-25](https://help.prusa3d.com/guide/8-trim-door-xlcd_835538). Numeric door-to-frame gaps: **not found** (the STEP is the better source).
* **Free-edge side (default hinge left = free edge right)**: magnets in the right-side metal profile (top and bottom); the front sheet-metal panel with the xLCD ("the panel is held by magnets", unhooks from the corner profile) is, I infer, below the door [estimate; check in the STEP]. On the right side panel sit the **orange side carry handle with the filament sensor and PTFE entry** (Gen 2 guide step 7: "two M3x8rT screws securing the handle and the filament sensor") and the **spool holder** (Core One+ upgrade article: "Right side panel: Kept, but the spool holder is removed"); the right side recess is deeper than the left; a 5 kg spool does not fit the side compartment [forum]. Handbook: handles "on both sides, used for lifting". The side indent is recessed behind the front plane, so a bar hanging 100 mm out of the free edge hangs in front of this region, not in it. [official guide + forum; distances **not found**, measure in the STEP]
* The front-door handle's outward flange plus the LCD give the 444 mm depth (against 415 mm chassis depth). [forum + datasheet]
* **Hinge side**: the door switch and its lever are in the hinge-side corner profile; do not load there.

---

## 6. Official and community CAD

| Resource | Content | Licence | Notes |
|---|---|---|---|
| [Prusa CORE One - Full CAD Assembly (Printables 1520471)](https://www.printables.com/model/1520471-prusa-core-one-full-cad-assembly) | "full STEP + Fusion assemblies" for CORE One(+) and CORE One L (L variant: [1520379](https://www.printables.com/model/1520379-prusa-core-one-l-full-cad-assembly)); published **2025-12-19** | **Open Community License (OCL) v1.1**; download/modify allowed, share-alike under OCL for derivatives, internal business use and spare parts allowed, **"YOU MUST NOT copy or in any way replicate the product"** commercially without a separate licence | [Prusa blog](https://blog.prusa3d.com/core-one-cad-files-release-under-the-new-open-community-license-ocl_127290/), [OCL repo](https://github.com/OpenCommunityLicence/OpenCommunityLicence), [open-source page](https://www.prusa3d.com/page/open-source-at-prusa-research_236812/). Not legal advice; a gizmo geometrically derived from the handle/door STEP is a derivative of the CAD; keep it internal or publish under OCL. The Printables page itself was not readable. |
| Forum thread on the CAD release | OP: model "fairly complete"; linear bearings and planetary gears missing | per OP: personal and in-house commercial use; selling components barred | [thread](https://forum.prusa3d.com/forum/prusa-core-one-general-discussion-announcements-and-releases/core-one-design-files-published/) [forum] |
| Community "Full CAD Assembly - English, Color V2" ([1524540](https://www.printables.com/model/1524540-prusa-core-one-full-cad-assembly-english-color-v2)) | relabelled, colour-coded, joint-based motion; some added parts are not functional | OCL | [secondary] |
| CORE One/+/Gen 2 printable parts ([1167816](https://www.printables.com/model/1167816-core-onegen-2-printable-parts)) | Prusa's printed parts as STEP and STL (door-magnet holder is a printed part); Prusa's recommended print profile "0.20mm STRUCTURAL, PETG / PC / PCCF, 15 % grid infill", tested on an MK4S in an enclosure | not seen | updated Nov 2026 per search snippet [secondary]; useful as the print-settings baseline for printable parts |
| Side Panels ([1086498](https://www.printables.com/model/1086498-side-panels-prusa-core-one)) | STEP assembly + STL of the two *side* panels (Nov 2024), for magnet add-ons | not seen | the door is **not** in it (Sembazuru in [this thread](https://forum.prusa3d.com/forum/user-mods/mechanical-drawing-to-create-coreone-mods/): "the only officially published models ... are for the two side panels") |

Because the full CAD was released on 2025-12-19 (Prusa's blog) and the screw-mounted handle appeared "starting May 2026" (Prusa's kit guide), **the STEP the user has almost certainly shows the glued handle** [estimate]. The screw version (handle plate, hole positions) must be measured on the real door if that is what the printer has.

---

## 7. Conflicts and which evidence is strongest

| Conflict | Evidence | Verdict |
|---|---|---|
| "Handle is plastic" (Kyosuke_14's warning that a plastic handle would no longer hold the door; Prusa's e-shop "Door handle ... Prusament PETG" at $3.77) vs "handle is metal" | Strongest: Prusa's own kit guides: handle comes from the "Metal parts 2/3" package, orange, with a metal plate in the new version; forum users also say "metal", "orange metal handle". The e-shop PETG handle is listed under "MKx Enclosure" and its "Not compatible with" list includes CORE One+, CORE One+ (Gen 2), CORE One L+. Printed Core One handles on Printables are community designs with their own embedded magnets. | **Metal on Core One, One+, Gen 2** [official guide]. The PETG part is for the old Original Prusa Enclosure. |
| "Metal-strip handle is Core One only" | The Core One+ and Gen 2 kit guides use the same "Door handle ... Metal parts 2/3" part; Gen 2 upgrade changes nothing on the door; the Gen 2 door is "pre-labeled CORE ONE+" | **Not Core One only**; what changed is the fixing (glue to screws+plate, May 2026) [official guide] |
| Door "acrylic" vs "polycarbonate" | Forum experts, Prusa's "high-end polymer ... virtually indestructible" blog line vs Prusa's "Plexi set"/"plexiglass" naming and user usage | Probably polycarbonate [forum]; unresolved officially; matters for solvents, crack behaviour around screw holes and thermal bow |
| Handle fixed by tape only vs by screws | Prusa: glued (older), screws + plate (from May 2026). Forum: two M3 holes in pane and handle, covered by tape | Both exist; the two holes are real and in both variants |
| Door "stays flat at 55 C" (Biomech) vs warps at 50 C or even 33 C | threads read above | unit-to-unit variation; assume the door can bow and the magnets can lose the door at chamber temperature |
| Core One+ magnet count: 1 magnet/holder (Core One and One+ kit guides) vs 2 stacked/holder (Gen 2 kit guide) | official guides | a Prusa change between versions; count the magnets in the user's holders |

---

## 8. What this means for the gizmo (brief, for the integrator)

1. The documented, no-drill anchor points are the **two existing M3 holes** in pane and handle (M3x8rT, T10 Torx) and, for the V2 handle, the **steel plate with threaded columns** behind the outer flange. A gizmo should reuse the same two holes or clamp the handle, not drill. The frame already has recesses for the screw heads.
2. **Do not load the pane through the holes alone**: owners and Conrad warn the plastic cracks around mounting screws; a wide contact (chwiede's wedge, Conrad's steel strapping) is the community's answer; Prusa's own plate spreads the load across the handle's grip flange.
3. The metal handle is thin sheet and has already been seen **bowed** from the factory; do not clamp it hard against a rigid printed part without allowing for that.
4. The door's holding force is small (two 20x6x2 magnets, one or two stacked each) and drops at chamber temperature; the door also has detents at about 0, 90, 110+ degrees from hinge-corner rub. The expected opening force is therefore low, of order 5-20 N plus a few N of hinge friction (all estimates; measure).
5. **Door mass about 0.8-0.9 kg** (estimate): small, so the door's own inertia is not the design driver; the magnet breakaway, hinge detents and accidental loads on a 100 mm lever are (all unmeasured).
6. The robot opens the door only when the printer is idle, so the door sensor is not an issue; with the door open the printer refuses to start, which is the desired interlock.
7. Gizmo material that touches the handle or the pane edge: PETG, ASA, PC or PETG-CF (BogoRin explicitly warns PLA is untested at chamber temperature).

## 9. Not found (stated plainly)

* Door panel thickness, mass; handle dimensions; plate dimensions; hole spacing/diameter; tape product; magnet grade and pull force; hinge friction/torque; manual opening force; door-to-frame gaps; surface temperatures of the door; Printables comments, ratings, licences and file lists (page access blocked); any Prusa-staff statement about the handle's material/fastening change; whether assembled (not kit) Gen 2 printers carry the screw-mounted handle; any robot/cobot door gizmo for a Prusa printer.
