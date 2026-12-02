# Staxi standard chair, occupant–seat friction, and wheelchair motion loads (for the 400 lb no-seatbelt hold-in-place simulation)

Researched 2026-11-28. Labels used: **[official]** = Staxi's own published material; **[standard]** = text of a standard (here read through a published test report); **[peer-reviewed]**; **[third-party]** = distributor, trade or clinical web page, conference abstract; **[snippet]** = number seen only in a search-result excerpt, not read in the full source; **[estimate]** = my own calculation or judgement from the cited numbers.

---

## 1. Staxi standard chair: ratings and geometry, versus the bariatric models

### Takeaway
Staxi's current official cut sheet (ST010, dated 02.24) rates the **Standard** chair for **600 lb (272 kg)**, so a 400 lb (181 kg) occupant is about 67% of the rating, **not above it**. Older third-party listings say 500 lb, and 400 lb is under that too. The seat is **20 in (508 mm) wide at its widest point (the cushion fold)**, which is narrow for a BMI-56 occupant. Staxi's wider chairs are the **Ranger** (800 lb, 24 in seat) and the **Max** (1,000 lb, 27 in seat).

### Cited Findings
- **Staxi Standard (SKU ST010) official cut sheet, "Technical specification" [official]** — [Staxi Standard cut sheet PDF, ST010:02.24](https://staxi.com/wp-content/uploads/2024/02/Standard-Cut-sheet-Printable.pdf):
  - Occupancy capacity **600 lb (272 kg)**. Chair weight 57 lb (26 kg).
  - Width, outside the rear wheels: 27 in / 686 mm. Length, back of anti-tip wheel to front of front caster cap: 38 in / 966 mm.
  - **Seat to floor, front of frame: 21.7 in / 552 mm.** **Seat to floor, at cushion fold: 19.5 in / 496 mm.**
  - Back height, frame at cushion fold to top of push bar: 22 in / 559 mm.
  - **Seat width, widest point at the cushion fold: 20 in / 508 mm.**
  - **Armrest height, floor to top of the front of the armrest: 31 in / 788 mm.**
  - Feature callouts: "Lifting armrests", "Lifting footrests", "Never-fail brake", "Anti-tip design", "Comfortable, easy clean" cushion, "600lbs weight capacity".
  - Not given anywhere on the sheet: seat depth, clear width between the armrests, backrest angle, seat angle, cushion material. The sheet also has no seatbelt statement (I searched its extracted text).
- **The Staxi healthcare product page lists the same family [official]** — [staxi.com/healthcare-3](https://staxi.com/healthcare-3/):
  - Standard ST010: 600 lb / 272 kg, 20 in seat, 21.7 in seat to floor, 22 in back, 57 lb.
  - Ally AL010: 600 lb, 20 in seat.
  - Staxi-MR MR010: 600 lb, 24 in seat, 21.8 in seat to floor.
  - Ranger RA010: 800 lb, 24 in seat.
  - Max ST310: 1,000 lb, 27 in seat, 22 in seat to floor, 40.5 in back height, 90 lb.
  - Cub CB010 (pediatric): 300 lb, 18 in seat.
- **Staxi Ranger (RA010:02.24) cut sheet [official]** — [Ranger cut sheet PDF](https://staxi.com/wp-content/uploads/2024/02/Ranger-Cut-Sheet-Printable.pdf):
  - 800 lb (363 kg), 79 lb chair.
  - Seat width at the cushion fold 24 in / 610 mm.
  - Seat to floor 21.8 in / 554 mm at the front of the frame and 19.5 in / 496 mm at the cushion fold.
  - Armrest height 31 in / 788 mm, the same as the Standard.
  - Footrest: the front of the footrest is 4 in / 102 mm ahead of the front caster cap.
- **Staxi Max (ST310:02.24) cut sheet [official]** — [Max cut sheet PDF](https://staxi.com/wp-content/uploads/2024/02/Max-Cut-Sheet.pdf):
  - 1,000 lb (454 kg), 27 in / 686 mm seat width, 22 in / 559 mm seat to floor, 38 in wide.
  - "Foot rest: Steel. Non-removable. Lifts for comfort". "Cushion: Microbial resistant treated upholstery". "Arm rest: … Steel oval tubing. Non-porous sleeve. Lift for easy transfer".
  - Footnote: "STAXI Corporation Limited recommend that each Staxi transportation chair is fitted with a Staxi seatbelt."
- **Seatbelt guidance in Staxi manuals [snippet]**: the Staxi Airport/Commercial chair owner's manual "recommends that each staxi transportation chair is fitted with our optional seatbelt" and says "Always use the seatbelt, if one is provided" — [ManualMachine copy of the Staxi Airport Chair owner's manual](https://manualmachine.com/staxi/airportchair/20196648-owners-manual-and-maintenance-instructions). The page returned 403 to my fetch, so this wording is from the search excerpt only.
- **Older third-party listings give the standard Staxi a 500 lb capacity** [third-party]. They also list "liftable armrest", "fail-safe braking system", "antimicrobial cushion", "no-lift side patient transfer" and a non-folding frame — [Easter Seals Crossroads, 2016](https://www.eastersealstech.com/2016/05/05/staxi-leading-nestable-transport-chair/), [TZ Supplies listing, "500 Lb. Capacity"](https://www.tzsupplies.com/staxi-medical-airport-hospital-transport-i6209095/). This conflicts with the current official 600 lb. The 2024 cut sheet postdates these listings.
- **Staxi's aviation page**: the Ranger is 800 lb (363 kg); a Stadium & Arena chair is 600 lb (272 kg) [official, via search summary] — [staxi.com/aviation](https://staxi.com/aviation/).
- **The project's own model already uses Staxi's published values** — 27 in wide, 21.7 in seat to floor, 8 in rear wheels, 5 in casters, 57 lb — per `Modeling/staxi/README.md` (local file).

### Inferences
- **400 lb vs rating [estimate]:** 181 kg / 272 kg = 0.67 of the current official rating, or 0.80 of the older 500 lb figure. Weight capacity is not the limiting issue. Seat width and posture are.
- **Seat slope: the official sheet conflicts with the model [estimate].**
  - Staxi gives 552 mm at the front of the frame and 496 mm at the cushion fold, a 56 mm difference.
  - Over a seat depth of about 0.45–0.50 m that is a rear-down seat angle of roughly **6.4–7.1°**.
  - The model has a 15 mm rise, about 1.9° over 0.45 m.
  - The two Staxi points may not be measured on the same surface. "Front of frame" may be a frame tube, while the fold is the lowest point of a moulded L cushion. Still, the gap is large enough to re-measure on the real chair. Seat angle directly changes the forward-sliding margin (see section 4).
- **Model heights vs official [estimate]:**
  - The model's seat top at 0.55 m matches the official "front of frame" 552 mm.
  - The model's armrest pads at 0.69–0.77 m sit within about 2% of the official 788 mm "front of armrest" if the high end is the front.
- **Footrest material:** the Max's "Steel" footrest suggests the Standard's lifting footrests are also painted steel, but the Standard sheet does not say so.
- **Which model is "the bariatric one":** Staxi does not market a model by that name on these pages. The **Ranger** (24 in seat, 800 lb) and the **Max** (27 in seat, 1,000 lb) are its bariatric-class chairs.

### Gaps
- Not published for the Standard:
  - seat depth;
  - clear width between the armrest bars;
  - backrest recline angle;
  - seat plane angle;
  - cushion cover material (presumably vinyl or PU-coated fabric; Staxi only says "easy clean" or "microbial resistant treated upholstery");
  - footplate surface (bare steel, coating or tread).
- I found no Staxi statement on maximum ramp or incline angle, and no statement of compliance with ISO 7176 or ANSI/RESNA WC-1.
- The full text of the Staxi owner's manual could not be retrieved (403).

---

## 2. Friction between a clothed occupant and the seat, backrest, armrests and footplates

### Takeaway
Clothing on wheelchair-type **vinyl** measures **μs ≈ 0.49–0.61 on a rigid backing and ≈ 0.55–0.66 when the vinyl sits over foam**, which matches our foam-cored cushion. Kinetic friction is only 2–9% lower than static. Measured on real people, vinyl was so grippy that seated participants did not slide until the seat was tilted past 30°, which implies μs > 0.58. Low-friction nylon covers fall to about 0.27–0.30. I found no measured value for shoe sole on painted steel; 0.4–0.8 is an estimate.

### Cited Findings
- **Scott & Reid Bush 2023, *J. Biomech.* 147:111450, [doi:10.1016/j.jbiomech.2023.111450](https://doi.org/10.1016/j.jbiomech.2023.111450) [peer-reviewed]** (full text via [NSF PAR](https://par.nsf.gov/servlets/purl/10524545)). Rigid sled on a tilting seat pan, and 10 able-bodied participants; participants over 250 lb were excluded. Table 2:

  | Pants on cover | Vinyl μs / μk (sled) | 1-layer nylon μs / μk (sled) | 2-layer nylon μs / μk (sled) | 1-layer nylon μs / μk (humans) | 2-layer nylon μs / μk (humans) |
  |---|---|---|---|---|---|
  | Denim (100% cotton) | 0.61±0.02 / 0.58±0.02 | 0.55±0.05 / 0.52±0.03 | 0.27±0.01 / 0.27±0.01 | 0.50±0.04 / 0.48±0.06 | 0.29±0.06 / 0.29±0.06 |
  | Sweatpants (60/40 cotton-polyester) | 0.58±0.02 / 0.53±0.01 | 0.43±0.02 / 0.39±0.01 | 0.27±0.01 / 0.26±0.01 | 0.44±0.07 / 0.43±0.07 | 0.30±0.04 / 0.29±0.04 |

  - Human values on vinyl could not be measured: "the angle of tilt needed start the participant sliding was too great (>30°), so participants were unable to keep their backs from contacting the back of the chair". That means μs(human, vinyl) > tan 30° = 0.58.
  - Kinetic was 2–9% below static on the sled, and 2.5–3.5% below static for humans.
  - Human and sled coefficients agreed within 10%, so "coefficients of friction found using rigid bodies may be applied to deformable bodies".
  - Increasing back recline (5°, 10°, 15°) increased the anterior shear force on the seat pan for every cover.
  - The authors add: "Most manual and powered wheelchairs have foot plates mounted in front of the seat pan that provide some protection against the chair occupant sliding forward".
- **Lamsal, MSU PhD dissertation (Lamsal & Bush), 7 pant fabrics, sled at 110 N normal load [peer-reviewed thesis]** — [d.lib.msu.edu/etd/51266](https://d.lib.msu.edu/etd/51266/FULL_TEXT/view):

  | Pant fabric | Vinyl, no foam μs / μk | **Vinyl over foam μs / μk** | Office fabric, no foam μs | Office fabric over foam μs |
  |---|---|---|---|---|
  | Women's pull-on pants (100% polyester) | 0.492 / 0.457 | 0.548 / 0.510 | 0.376 | 0.381 |
  | Women's khakis (93/7 cotton-spandex) | 0.502 / 0.497 | 0.549 / 0.544 | 0.343 | 0.375 |
  | Sweatpants (60/40 cotton-polyester) | 0.539 / 0.512 | 0.572 / 0.518 | 0.414 | 0.449 |
  | Men's khakis (100% cotton) | 0.540 / 0.509 | 0.555 / 0.530 | 0.345 | 0.379 |
  | Women's jeans (75/24/1) | 0.546 / 0.524 | 0.610 / 0.573 | 0.428 | ~0.493 |
  | Men's jeans (100% cotton denim) | 0.585 / 0.552 | 0.635 / 0.612 | 0.422 | 0.486 |
  | Basketball shorts (100% polyester) | 0.590 / 0.553 | 0.661 / 0.597 | 0.281 | 0.308 |

  - Adding foam under the cover raised μs for every fabric.
  - The load was not varied, so there is no load dependence.
  - Denim was among the highest and women's khakis among the lowest.
- **Lamsal & Bush in-vivo study, *Exp. Tech.* 2024, [doi:10.1007/s40799-024-00733-w](https://link.springer.com/article/10.1007/s40799-024-00733-w) [snippet]:** μ was "higher with the vinyl seat cover common on wheelchairs (0.503–0.572) compared to the office seat cover (0.336–0.448) with all pant fabrics." Paywalled; the numbers come from the search excerpt.
- **Skin friction review, Derler & Gerhardt 2012, *Tribol. Lett.* 45:1–27, [doi:10.1007/s11249-011-9854-y](https://link.springer.com/doi/10.1007/s11249-011-9854-y) [peer-reviewed, via abstract]:** dry skin gives "relatively low and pressure-independent friction coefficients (>0.2, typically ~0.5)". Moist or wet skin gives "significantly higher (typically >1)" coefficients that rise as contact pressure falls. Scatter is driven mainly by skin hydration.
- **Skin on cotton ≈ 0.54** (Zhang & Mak 1999, as cited by Scott & Bush 2023 above) [peer-reviewed, secondary citation].
- **Vehicle occupant friction:** Cummings, Osterholt, Calhoun & Biller, "Occupant Friction Coefficients on Various Combinations of Seat and Clothing", SAE 2009-01-1672 ([SAE Mobilus](https://saemobilus.sae.org/papers/occupant-friction-coefficients-various-combinations-seat-clothing-2009-01-1672)). They pulled a dummy forward off automotive seats to get static and dynamic μ. The values are behind a paywall and not obtained.
- **Shoe sole on footplate:**
  - The ASTM F489 James-machine method is the standard test for shoe-sole static COF, and DTIC report ADA280794 tested soling on dry, wet and oily steel ([DTIC ADA280794](https://apps.dtic.mil/sti/pdfs/ADA280794.pdf)). The PDF returned 403, so no values.
  - Ranking of sole materials can reverse between unpainted and painted steel ([CDC/NIOSH document](https://stacks.cdc.gov/view/cdc/204346/cdc_204346_DS1.pdf)) [snippet].
  - Building-code practice treats static μ ≥ 0.50 as the minimum slip-resistant floor ([JEST article](https://jest.journals.ekb.eg/article_80407_c8943a71b2d95a159e2956da50cdf13d.pdf)) [snippet].
- **Clinical sources on covers:** foam is a "higher friction material"; microclimate covers "will have more friction (which can help reduce sliding)"; four-way-stretch covers "may increase sliding" — [Sunrise Medical, "Preventing Sliding in Wheelchairs", 2025](https://www.sunrisemedical.com/education-in-motion/resources/seating/preventing-sliding-in-wheelchairs) [third-party, clinical].

### Inferences
- **Seat cushion** (vinyl-covered moulded foam, everyday trousers) **[estimate]:** use μs ≈ 0.55–0.66 (nominal 0.60) and μk ≈ 0.95 × μs (≈ 0.51–0.61). For a conservative "slippery clothes" case use μs ≈ 0.45–0.50, the lowest vinyl values (polyester, no foam). For a worst case (nylon or silky outerwear, or a stretch cover) use μs ≈ 0.27–0.30.
- **Backrest and armrest pads (vinyl or PU sleeve) [estimate]:** take the same clothing-on-vinyl range. On the arm pads the contact may be a bare forearm. Use μ ≈ 0.5 dry, and up to ≥1 if skin is moist (Derler & Gerhardt).
- **Physics-engine note [estimate]:** most engines combine two materials' friction (average, min or product). Set the pair values directly so that the effective seat μ is around 0.55–0.6.
- **Footplates:** the footplates on our model are tilted about 28°. If they are tilted toe-up, foot loading produces a rearward normal-force component. That geometric stop is likely to matter more than sole friction. Check the tilt direction in the model.

### Gaps
- No measurements for:
  - clothing on PU-coated nylon or PVC-coated polyester upholstery other than "vinyl";
  - the effect of normal load or pressure. Lamsal used only 110 N; a 181 kg occupant gives much higher contact pressures, and polymer friction usually drops somewhat as pressure rises;
  - shoe soles on painted steel footplates;
  - bare skin on vinyl, or sweaty skin on vinyl.
- The SAE 2009-01-1672 automotive values are paywalled.

---

## 3. Speeds and accelerations of attendant-pushed and manual wheelchairs

### Takeaway
Measured attendant pushing is slow and gentle: about **0.4–0.5 m/s** mean speed and **≈0.5 m/s² peak acceleration** in the one lab study found. Self-propelled community bouts average 0.4–0.8 m/s. The only "hard stop" figures found are **2.2 m/s²** (powered stand-up chair) and a deliberately conservative **0.25 g (2.45 m/s²)** screening case. **Curb drops** put **8–33 m/s²** peaks into the seat. I found no measured cornering lateral accelerations.

### Cited Findings
- **Suzuki, Boampong, Utsuno, Papadosifos, Holloway & Tyler 2021, *J. Biomech. Sci. Eng.* 16(4) (UCL PAMELA lab), [J-STAGE PDF](https://www.jstage.jst.go.jp/article/jbse/16/4/16_20-00474/_pdf/-char/en) [peer-reviewed]:**
  - Setup: attendant-propelled chair with 61 kg ballast, 108.5 kg total; 3 male attendants.
  - Without power assist, **mean speed 0.48 m/s on flat** and **0.39 m/s on a 3.6° (6.5%) slope**.
  - **Maximum acceleration without assist 0.54 m/s² on flat, 0.51 m/s² on the slope.**
  - Steady pushing sat around 0.3–0.4 m/s. Mean push force on the slope was 62.4 N; maximum 94.4 N.
- **Attendant push force at walking speed [snippet]:** "push force was 10.2 N (± 2.5 N) at a velocity of 1.25 m/s and a push handle height of 1.2 m" (rolling-resistance measurement with a handle-bar dynamometer) — [VU Amsterdam report](https://research.vu.nl/ws/files/1913688/160924.pdf).
- **Hard stop, used as a screening case:**
  - A 2025/26 structural paper on a halo-gravity traction mobility system uses a "deliberately conservative abrupt-stop scenario" of **0.25 g (≈2.45 m/s²)**. It notes this is above "the upper experimental deceleration of 2.2 m/s² reported in a wheelchair fall-risk study" — [*Bioengineering* 13:1048, PMC13603588](https://pmc.ncbi.nlm.nih.gov/articles/PMC13603588) [peer-reviewed].
  - That 2.2 m/s² comes from Ikeda, Araie, Kakimoto & Takahashi 2019, "Development of Compact and Lightweight Stand-up Powered Wheelchair — Fall Risk Analysis When at Rest and Decelerating", *Int. J. Model. Optim.* 9:329–333, [doi:10.7763/IJMO.2019.V9.731](https://doi.org/10.7763/IJMO.2019.V9.731). It is a powered chair, not attendant-pushed.
  - The same halo paper gives a forward-tip moment balance, FoS = M_R/M_O with an inertial term (a_stop/g)·ΣW_i·h_i. It found a nominal forward-tip threshold of ≈1.17 g for its own device.
- **Self-propelled community speeds:**
  - Mean bout speed 0.46 m/s (SD 0.21), median 0.42 m/s — [Sonenblum et al., RESNA 2011](https://www.resna.org/sites/default/files/legacy/conference/proceedings/2011/RESNA_ICTA/sonenblum-69681.pdf) [snippet].
  - Bouts are 0.5 ± 0.2 m/s outside the home vs 0.4 ± 0.1 m/s inside [snippet, same search].
  - Older adults: 0.64–0.76 m/s; veterans: 0.77 ± 0.17 m/s [snippet, search summary].
- **Curbs and thresholds:**
  - A systematic review reports seat peak acceleration "ranged from 8 to 33 m/s² for curb descent and from 3 to 8 m/s² for propulsion on a simulated road course" — [*Vibration* 4(2), doi:10.3390/vibration4020029](https://doi.org/10.3390/vibration4020029) [peer-reviewed, via search excerpt].
  - Curb-descent landings give "mean peak vertical head accelerations of approximately 1.3–1.7 g" — Requejo et al. 2009, *J. Rehabil. Med.* 41:459–466, [doi:10.2340/16501977-0360](https://doi.org/10.2340/16501977-0360) (as quoted in PMC13603588).
  - A drum bump struck at 2.5 mph (1.1 m/s) gave a 1.06 g peak head acceleration on a rigid Quickie GPV. Curb drops were run at about 0.5 and 1.0 mph — [Kerdanyan et al., RESNA 2005](https://www.resna.org/sites/default/files/legacy/conference/proceedings/2005/Research/OUT/Kerdanyan.html) [third-party conference].
- **Collision:** a simulated impact at 1.5 m/s gave peak deceleration "on the order of 4 g", "sufficient to passively lift the thighs from the seating surface and flex the trunk forward" — [J. NeuroEng. Rehabil. 2018, doi:10.1186/s12984-018-0362-2](https://jneuroengrehab.biomedcentral.com/articles/10.1186/s12984-018-0362-2) [peer-reviewed, via search excerpt]. This is a collision, not a braked stop.

### Inferences
- **Normal start or stop [estimate]:** 0.3–0.6 m/s² (about 0.03–0.06 g).
- **Firm attendant stop [estimate]:** about 1–2.5 m/s². A walking attendant at 1.0–1.25 m/s stopping in 0.5–1 s gives 1–2.5 m/s².
- **Abrupt stop for screening:** 2.45 m/s² (0.25 g).
- **Caster jam or obstacle strike [estimate]:** a short pulse of several g, by analogy to the 4 g collision.
- **Cornering [estimate]:** a_lat = v²/r. At 1.0 m/s, r = 1 m gives 1.0 m/s² and r = 0.5 m gives 2.0 m/s². At 1.5 m/s, r = 1 m gives 2.25 m/s². A careful attendant turning on the spot at 0.5 m/s gives ≤0.5 m/s². These are physics estimates, not measurements.
- **Typical attendant speed [estimate]:** for "brisk walking" use 1.0–1.5 m/s as the upper case. The one measured attendant study pushed at 0.4–0.5 m/s, but that was in a lab with a 61 kg load.

### Gaps
- No peer-reviewed accelerometer study of **attendant** start, stop or cornering on manual chairs was found. The halo paper explicitly says such measurements are still needed.
- No measured lateral accelerations for wheelchair turning.
- I did not read the curb and threshold seat peaks for 2 cm thresholds in the full text of the review (the table was garbled in the excerpt).

---

## 4. Slopes, standards on stability and posture, and when an unbelted occupant slides or pitches forward

### Takeaway
- **Ramps:** ADA ramps are at most **1:12 (4.76°)**. Existing sites may use 1:10 (5.71°, rise ≤ 6 in) or 1:8 (7.13°, rise ≤ 3 in), and nothing steeper.
- **Brakes:** EN 12183 tests parking brakes on **7°**.
- **Rearward tipping:** EN 12183 requires rearward static stability **≥ 10°**, or provision for anti-tip devices that achieve at least 10°.
- **Sliding risk:** EN 12183 §8.4 says that if risk analysis shows the occupant may tip or **slide forwards when the wheelchair decelerates**, a posture-holding means (e.g. a pelvic belt) must be **supplied with the chair**.
- **Rigid-body margin:** with μs ≈ 0.55, the occupant does not slide on the seat until the effective tilt reaches about 29° plus the seat's rear-down angle. That is roughly 5–7 m/s² of braking on the level, which is several times any realistic attendant stop. Real occupants fail by pelvic sliding and posterior pelvic tilt ("sacral sitting"), not whole-body slip.

### Cited Findings
- **ADA 2010 §405.2 and §405.3 [standard/official guide]:**
  - Running slope max 1:12 (8.33%), and use the least slope possible.
  - Cross slope max 1:48.
  - Max rise 30 in per run. Clear width ≥ 36 in.
  - Existing sites where space is limited: 1:10 for a max 6 in rise, 1:8 for a max 3 in rise; steeper than 1:8 is prohibited.
  - Source: [US Access Board guide, Ch. 4 Ramps and Curb Ramps](https://www.access-board.gov/ada/guides/chapter-4-ramps-and-curb-ramps/).
- **EN 12183:2022, manual wheelchairs [standard, read through an accredited test report]** — [TÜV test report 713293481-3, hmi-basen.dk](https://www.hmi-basen.dk/en/blobs/testrapporter/134649_1086.pdf):
  - Scope: one occupant of **25–250 kg**.
  - **§7.1.1:** "If the static stability of the wheelchair in the rearward direction is less than 10°, the wheelchair shall have provision for anti-tip devices that increase the static stability in the rearward direction to at least 10°."
  - **§7.1.2:** test per ISO 7176-1:2014. If max occupant mass is over 100 kg, the rearward test is repeated with a 100 kg dummy.
  - **§9.2.2.1:** parking brakes must hold the loaded chair facing uphill and downhill on a test plane at **7° (+1/−0°)**, or the manufacturer's stated maximum slope if greater. The manufacturer must declare "the maximum slope for use of parking brakes, expressed in degrees" in the user information.
  - **§8.4, "Means for maintaining a sitting posture":** "The wheelchair shall have provision for a means to be fitted that enables the occupant to maintain a sitting posture. EXAMPLE Anterior pelvic support, pelvic positioning support." Then: "If the risk management process (5.1) indicates a risk of the occupant tipping or sliding forwards when the wheelchair is decelerating, the means shall be provided with the wheelchair; otherwise the manufacturer … shall make available such means as an option."
  - **ISO 7176-8 static strength, as applied there:** for max occupant mass over 125 kg, each **armrest** must resist **952 N downward** and each **foot support 1226 N downward**.
  - **Tilting fatigue (§7.3):** the chair is tipped back on the push handles to the balance point 20,000 times, with a dummy of the max occupant mass or 150 kg, whichever is lower.
  - In that report the tested chair's ISO 7176-1 results include forward tipping at 15° (front wheels unlocked) and lateral at 15°, with 15° marked "maximum angle of the inclined plane". Rearward was 10° (rear wheels unlocked) and 4.9° (locked). These are one chair's results, not requirements.
- **ISO 7176-1:2014** specifies the static stability test methods: forward, rearward and lateral, least and most stable configurations, plus anti-tip devices. It measures tipping angles on a tilting plane and does not consider sliding on the ground. It sets no pass angles itself; requirements come from EN 12183, EN 12184 or ISO 7176-1-based regional rules — [ISO 7176-1:2014 catalogue](https://www.iso.org/standard/56817.html), [iTeh preview](https://standards.iteh.ai/catalog/standards/iso/11ab8b4a-d1a7-4b04-997c-413e14734f51/iso-7176-1-2014) [standard summary].
- **ISO 7176-19** covers belt-type restraints for wheelchairs used as seats in motor vehicles (crash conditions). EN 12183 only points to it ("ISO 7176-19 provides related requirements for belt-type restraints"). No ISO 7176 part sets an occupant-sliding test for ordinary pushing — [same test report](https://www.hmi-basen.dk/en/blobs/testrapporter/134649_1086.pdf).
- **Manufacturer incline warnings for other transport chairs [snippet]:** a Graham-Field EJ78X-1 transport chair manual warns against inclines over 6°; an Invacare manual uses 9° (search summary of [manualsonline](https://cellphone.manualsonline.com/manuals/mfg/ejeverestjennings/ej78x1.html?p=8) and an Invacare manual). Not Staxi.
- **Sacral sitting and shear, Kamegaya 2016, *J. Phys. Ther. Sci.* 28(10):2830–2833, [doi:10.1589/jpts.28.2830](https://www.jstage.jst.go.jp/article/jpts/28/10/28_jpts-2016-470/_article) [peer-reviewed]:**
  - Setup: 26 healthy adults in a wheelchair.
  - Sacral sitting (posterior pelvic tilt, ischia slid forward) significantly increased seat shear [abstract].
  - Estimated seat shear was "15.5 ± 12.4 N in the standard position, 34.4 ± 8.5 N in the 5-cm forward position, and 53.2 ± 16.7 N in the 10 cm forward position" [snippet; the 10 cm condition was not visible on the abstract page].
- **Clinical causes of forward sliding** — [Sunrise Medical 2025](https://www.sunrisemedical.com/education-in-motion/resources/seating/preventing-sliding-in-wheelchairs) [third-party clinical]:
  - Seat too deep ("front edge of the cushion hits the back of their knees").
  - Backrest too tall, vertical or short.
  - Footrests too low ("may slide forward to properly support and load their feet").
  - Incorrect seat width, posterior pelvic tilt, tight hamstrings, extensor tone.
  - A belt "should only be used after seating and configuration have been optimized". Tilt-in-space alone will not prevent sliding.
- **Anti-thrust seat:** "a rear section which is lower than the front section, designed to hold the pelvis to the rear of the seat" [snippet; clinical/patent source in the search results, not individually verified].
- **Recline increases forward seat shear** (0→15° recline, every cover) — Scott & Reid Bush 2023, [doi:10.1016/j.jbiomech.2023.111450](https://doi.org/10.1016/j.jbiomech.2023.111450) [peer-reviewed].

### Inferences
- **Sliding rule [estimate, rigid-body physics]:**
  - A rigid occupant resting only on the seat slides forward when tan⁻¹(a/g) + (downhill ramp angle) − (seat rear-down angle θ) exceeds tan⁻¹(μs).
  - On a downhill slope α, the deceleration needed is **a\* = g·[cos α·tan(φ+θ) − sin α]**, with φ = tan⁻¹ μs.
  - Values of a\* (m/s²):

    | μs | θ (seat rear-down) | Level | 1:12 downhill | 1:8 downhill |
    |---|---|---|---|---|
    | 0.55 | 1.9° (model) | 5.8 | 5.0 | 4.6 |
    | 0.55 | 6.4° (Staxi points) | 6.9 | 6.1 | 5.7 |
    | 0.49 (slippery polyester, no foam) | 1.9° | 5.2 | 4.4 | 4.0 |
    | 0.27 (nylon / stretch cover) | 1.9° | 3.0 | 2.2 | 1.8 |

  - On a standing ramp with no braking, sliding needs a slope above about 31° (μs 0.55, θ 1.9°). It never happens on code ramps.
  - So with vinyl-level friction, even the 0.25 g screening stop on a 1:8 ramp (needs 4.6 m/s², stop gives 2.45 m/s²) leaves about a 1.9× margin.
  - With a low-friction cover (μ ≈ 0.27), a 0.25 g stop on a 1:12 ramp would already exceed the threshold.
- **Backrest effect [estimate]:** at rest, a backrest reclined about 20° pushes the pelvis forward by roughly (back normal force) × sin 20°. Seat friction must react this, which is consistent with Scott & Bush's recline–shear trend. During braking the torso leaves the backrest, so that thrust disappears.
- **Footplates [estimate]:** footplates take part of the forward load through the shins and feet. A real occupant is far more likely to "submarine" by pelvic rotation (sacral sitting) than to translate as a block. A rigid mannequin cannot show this mode, so the sim will be **optimistic**.
- **Pitching forward [estimate]:** a rigid seated body pivoting about its front support (front seat edge or feet) needs a/g ≥ x/h. Here x is the horizontal distance from the CoM to the pivot and h is the CoM height above it. For typical seated geometry this is of order 1 g, so rigid-body pitching is not expected at attendant accelerations. Real trunks flex forward at much lower decelerations; the 4 g collision lifted the thighs.
- **Chair forward tip [estimate]:** use the same moment balance on the chair plus occupant about the front caster contacts, with the Staxi geometry. The halo device's ≈1.17 g shows the order of magnitude, not the Staxi value.
- **Tilting back onto the anti-tips:** EN 12183's 10° rearward minimum and the tilting-fatigue test (tipped to the balance point) suggest test cases. Tilt to the balance point and to anti-tip contact. On a recline, the occupant is pressed into the backrest, which is not a sliding risk.

### Gaps
- No RESNA position paper with numeric forward-sliding thresholds was found.
- No published experimental deceleration at which an unbelted wheelchair occupant begins to slide or pitch was found.
- The ISO 7176-1 full text was not available, so its test-plane maximum is unconfirmed beyond the 15° rig limit seen in the report.
- I could not confirm which standard (EN 12183 or ANSI/RESNA) Staxi certifies to.

---

## 5. Heavy occupants in narrow seats

### Takeaway
High-BMI adults (mean BMI ≈ 47) have a seated waist/hip breadth around **527–545 mm on average, and about 630–650 mm at the 90th–95th percentile**. A BMI-56 occupant is therefore very likely **wider than the Staxi Standard's 508 mm seat**. Expect firm contact with, or overhang past, the armrest bars, and possibly a seat width that keeps the flip-up armrests from closing. The Ranger's 610 mm seat is the better-matched Staxi.

### Cited Findings
- **Wiggermann, Bradtmiller, Bunnell, Hildebrand, Archibeque, Ebert, Reed & Jones 2019, "Anthropometric Dimensions of Individuals With High Body Mass Index", *Hum. Factors* 61(8):1277–1296, [doi:10.1177/0018720819839809](https://pmc.ncbi.nlm.nih.gov/articles/PMC6820124/) [peer-reviewed]:**
  - Sample: n = 288, BMI 30.7–87.2; 87 participants had BMI ≥ 50.
  - **Waist/hip breadth, sitting**, defined as the larger of hips or waist:

    | | Mean (SD) | 50th | 90th | 95th | Max |
    |---|---|---|---|---|---|
    | Men | 526.9 mm (75.2) | 527 | 629 | 649 | 700 |
    | Women | 545.2 mm (58.5) | 546 | 620 | 646 | 704 |

  - Knee-to-knee breadth sitting, men: mean 578 mm. Bideltoid breadth sitting, men: mean 614 mm.
  - No values are broken out by BMI stratum.
- **Older regression [peer-reviewed review, units uncertain in snippet]:** Reed's seat-design review gives civilian women's hip breadth ≈ −61.1 + 0.1642·stature + 7.63·BMI — [Reed 2000 seating literature review](https://mreed.umtri.umich.edu/mreed/pubs/Reed%20Seating%20Literature%20Review%202000.pdf) [snippet]. Taken at face value (mm), 1800 mm and BMI 56 give ≈ 660 mm. This extrapolates far outside the data.
- **Severely obese adults [snippet]:** above 136 kg, "for each increase of 10 kg … above 136 kg, body diameter measurements increase by 0.9 ± 1.1 cm" — [Quantitative prediction of body diameter in severely obese individuals](https://www.researchgate.net/publication/11403985_Quantitative_prediction_of_body_diameter_in_severely_obese_individuals).
- **Bariatric chair selection guidance:** add about an inch to the measured width to avoid pinch points with the upholstery — [Direct Supply blog](https://directsupply.com/blog/how-to-select-the-best-bariatric-wheelchairs) [third-party, snippet].
- **Armrest load requirement:** for chairs rated above 125 kg, each arm support must withstand a **952 N** downward static load (ISO 7176-8 via EN 12183) — [test report](https://www.hmi-basen.dk/en/blobs/testrapporter/134649_1086.pdf) [standard].
- **Incorrect seat width is a listed equipment cause of sliding** — [Sunrise Medical 2025](https://www.sunrisemedical.com/education-in-motion/resources/seating/preventing-sliding-in-wheelchairs) [third-party clinical].

### Inferences
- **Hip width for this occupant [estimate]:** a 181 kg, 180 cm, BMI-56 male is likely at or above the high-BMI median width. Use about **0.55–0.66 m** seated hip/waist breadth, nominal about 0.60 m. That is roughly 45–150 mm wider than the 508 mm seat.
- **Consequences for the sim [estimate]:**
  - With the armrests down, a rigid mannequin wider than the inter-armrest gap will interpenetrate or wedge. That produces lateral normal forces, and therefore friction, that artificially "hold" it.
  - The real person's soft tissue would bulge over or under the bar instead.
  - Either model the mannequin's hip width at the clear width between the bars (no wedging) as a conservative case, or treat armrest contact as a separate case.
- **Armrests as a load path [estimate]:** an occupant pushing up or out on flip-up armrests loads hinged bars that are rated through ISO 7176-8 only for downward loads (952 N). Lateral or upward loads may flip a bar up. Check the hinge's resistance to upward load in the model.
- **Thigh overhang [estimate]:** thighs overhanging the side rails carry part of the weight on the rail edges rather than the cushion. That reduces effective cushion friction, a small effect.

### Gaps
- Clear width between the Staxi Standard's armrest bars is not published. Measure it on the chair or the scan.
- No study was found of hip wedging or armrest loading for obese occupants in non-bariatric chairs.
- High-BMI seated hip breadth by BMI stratum (≥ 50) is not published in Wiggermann 2019.

---

## Values for the hold-in-place test

| Quantity | Value or range | Source | Confidence |
|---|---|---|---|
| Staxi Standard weight capacity | 600 lb / 272 kg (older listings: 500 lb) | [Staxi ST010 cut sheet 02.24](https://staxi.com/wp-content/uploads/2024/02/Standard-Cut-sheet-Printable.pdf) [official]; [Easter Seals 2016](https://www.eastersealstech.com/2016/05/05/staxi-leading-nestable-transport-chair/) [third-party] | High (official) |
| Test occupant vs rating | 181 kg = 67% of 272 kg (80% of 500 lb) | calculation | High |
| Seat width (widest, at cushion fold) | 20 in / 508 mm | Staxi cut sheet [official] | High |
| Seat height | 552 mm at front of frame; 496 mm at cushion fold | Staxi cut sheet [official] | High (but the measurement points are ambiguous) |
| Seat rear-down angle | model 15 mm ≈ 1.9°; Staxi heights imply up to ≈ 6.4–7.1° (56 mm over 0.45–0.50 m) | Staxi cut sheet + estimate | Low; re-measure |
| Back height (fold to push-bar top) | 22 in / 559 mm | Staxi cut sheet [official] | High |
| Backrest recline | ≈ 20° from vertical (model); not published | project model | Medium |
| Armrest height (floor to front top) | 31 in / 788 mm | Staxi cut sheet [official] | High |
| Clear width between armrests | not published; ≈ seat width 508 mm (assumption) | gap | Low |
| Seat depth | not published | gap | n/a |
| Chair mass | 57 lb / 26 kg | Staxi cut sheet [official] | High |
| Bariatric-class Staxi | Ranger: 800 lb / 363 kg, 24 in (610 mm) seat; Max: 1,000 lb / 454 kg, 27 in (686 mm) seat | Staxi Ranger / Max cut sheets [official] | High |
| Seatbelt | Staxi recommends a Staxi seatbelt on every transport chair | [Max cut sheet](https://staxi.com/wp-content/uploads/2024/02/Max-Cut-Sheet.pdf) [official]; owner's manual [snippet] | High |
| μs clothing on vinyl over foam (seat, back) | 0.55–0.66 (nominal 0.60) | [Lamsal MSU dissertation](https://d.lib.msu.edu/etd/51266/FULL_TEXT/view); [Scott & Bush 2023](https://doi.org/10.1016/j.jbiomech.2023.111450) | High (lab, ≤ 110 N loads) |
| μs clothing on vinyl, rigid backing | 0.49–0.61 | same | High |
| μs humans on vinyl (in vivo) | > 0.58 (no slide below 30° tilt); 0.50–0.57 reported in vivo [snippet] | Scott & Bush 2023; [Lamsal & Bush 2024](https://link.springer.com/article/10.1007/s40799-024-00733-w) | Medium–High |
| μk / μs ratio | 0.91–0.98 (μk 2–9% below μs) | Scott & Bush 2023 | High |
| μ on low-friction nylon cover (worst case) | 0.27–0.30 | Scott & Bush 2023 | High |
| μ clothing on office-type fabric | 0.28–0.49 | Lamsal dissertation | High |
| μ skin (forearm) on vinyl armrest pad | ≈ 0.5 dry; ≥ 1 moist | [Derler & Gerhardt 2012](https://link.springer.com/doi/10.1007/s11249-011-9854-y) (general skin, not vinyl-specific) | Low–Medium |
| μ shoe sole on painted-steel footplate | 0.4–0.8 (nominal 0.5); 0.5 is the common slip-resistance threshold | estimate; [JEST](https://jest.journals.ekb.eg/article_80407_c8943a71b2d95a159e2956da50cdf13d.pdf) [snippet] | Low |
| Attendant pushing speed | measured 0.4–0.5 m/s (lab); upper case 1.0–1.5 m/s (walking) | [Suzuki et al. 2021](https://www.jstage.jst.go.jp/article/jbse/16/4/16_20-00474/_pdf/-char/en); estimate | Medium |
| Normal start/stop acceleration | ≈ 0.5 m/s² (max 0.54 measured) | Suzuki et al. 2021 | Medium (n = 3) |
| Firm attendant stop | 1–2.5 m/s² | estimate from speed and stopping time | Low |
| Abrupt-stop screening case | 0.25 g = 2.45 m/s² (2.2 m/s² measured on a powered chair) | [PMC13603588](https://pmc.ncbi.nlm.nih.gov/articles/PMC13603588); [Ikeda 2019](https://doi.org/10.7763/IJMO.2019.V9.731) | Medium |
| Cornering lateral acceleration | 0.25–2.25 m/s² (v²/r for v 0.5–1.5 m/s, r 0.5–2 m); careful ≤ 0.5 | estimate | Low |
| Curb descent seat peak | 8–33 m/s² (head 1.3–1.7 g) | [Vibration 4(2) review](https://doi.org/10.3390/vibration4020029); [Requejo 2009](https://doi.org/10.2340/16501977-0360) | Medium |
| Rough-surface / threshold seat peaks | 3–8 m/s² (road course) | Vibration review | Medium |
| Collision (caster jam / wall) | ≈ 4 g at 1.5 m/s impact | [JNER 2018](https://jneuroengrehab.biomedcentral.com/articles/10.1186/s12984-018-0362-2) | Medium (simulation) |
| ADA max ramp | 1:12 = 4.76°; cross slope 1:48 = 1.19° | [US Access Board](https://www.access-board.gov/ada/guides/chapter-4-ramps-and-curb-ramps/) | High |
| Steepest allowed short ramp (existing sites) | 1:10 = 5.71° (≤ 6 in rise); 1:8 = 7.13° (≤ 3 in rise) | US Access Board | High |
| Parking-brake test slope | 7° (+1/−0), up and downhill | EN 12183:2022 §9.2.2.1 via [test report](https://www.hmi-basen.dk/en/blobs/testrapporter/134649_1086.pdf) | High |
| Minimum rearward static stability | ≥ 10° (or anti-tip provision that achieves it) | EN 12183:2022 §7.1.1 | High |
| ISO 7176-1 tilt rig maximum seen | 15° (forward/lateral, "maximum angle of the inclined plane") | same test report | Medium |
| Armrest / footrest static strength (rating > 125 kg) | 952 N per armrest down; 1226 N per foot support down | ISO 7176-8 via EN 12183 report | High |
| Standard on forward sliding | EN 12183 §8.4: if risk of sliding forward on deceleration, a posture means must be supplied | EN 12183:2022 via test report | High |
| Rigid-body slide threshold, level, μs 0.55 | a ≈ 5.8 m/s² (θ 1.9°) to 6.9 m/s² (θ 6.4°) | calculation a\* = g[cos α·tan(φ+θ) − sin α] | High (physics), Medium (inputs) |
| Rigid-body slide threshold, 1:8 downhill, μs 0.55 | a ≈ 4.6–5.7 m/s² | calculation | Medium |
| Rigid-body slide threshold, nylon μ 0.27, 1:12 downhill | a ≈ 2.2 m/s² (below a 0.25 g stop) | calculation | Medium |
| Static ramp angle to slide (no braking) | ≈ 31–35° (μs 0.55) | calculation | High |
| Seated waist/hip breadth, high BMI | mean 527 mm (men) / 545 mm (women); 90th–95th pct 620–650 mm | [Wiggermann et al. 2019](https://pmc.ncbi.nlm.nih.gov/articles/PMC6820124/) | High (for that sample) |
| Assumed hip breadth for this occupant | 0.55–0.66 m (nominal 0.60) vs 0.508 m seat | estimate | Low–Medium |
| Seat shear in normal vs sacral sitting | 15.5 N (normal), 34 N (5 cm slid), 53 N (10 cm) | [Kamegaya 2016](https://doi.org/10.1589/jpts.28.2830) [snippet for numbers] | Medium |
