# Anthropometry and mass distribution of a seated very obese adult male (stature 180 cm, mass 181 kg, BMI 55.9): inputs for the wheelchair-occupant mannequin

Target subject: man, stature S = 180 cm, body mass W = 181 kg (400 lb), BMI = 181 / 1.80² = **55.9 kg/m²**, seated upright in a standard Staxi chair (20 in / 51 cm seat).

Data-status labels used throughout:
- **M**: measured data from real men close to the target (NHANES men with BMI 51–61 and stature 172–188 cm).
- **R**: regression prediction inside the range of the data it was fitted on.
- **X**: regression *extrapolated* beyond the data range. ANSUR II men only go up to BMI 43.5 and 144 kg.
- **E**: engineering/geometric estimate (assumption-driven, no direct data).

All ANSUR II and NHANES numbers below come from my own analysis of the public microdata. I downloaded the files listed in section 1 and ran ordinary least squares in Python. The scripts are in the session scratchpad (temporary); the formulas and coefficients are given below so the results can be reproduced.

---

## 1. Which data cover a BMI-56 man, and how were the values derived?

### Takeaway
No published seated-anthropometry source measures men at BMI 56 directly. The best option is to fit regressions on ANSUR II, which has all the seated dimensions but stops at BMI 43.5, and then check the extrapolation against NHANES, which measured hundreds of men above BMI 50 but only for girths and two lengths. Seated *heights* and *lengths* barely change with BMI, so they are reliable. Seated *breadths, depths and girths* are extrapolations, uncertain by roughly ±2–4 cm, and are checked against NHANES girths.

### Cited Findings
- ANSUR II (US Army 2012) public male file: 4,082 men with about 93 directly measured dimensions, including the seated ones used here: sitting height, eye height sitting, elbow rest height, hip breadth sitting, abdominal extension depth sitting, forearm–forearm breadth, thigh clearance, buttock–knee and buttock–popliteal length, knee height sitting and popliteal height — [OpenLab PSU ANSUR II page](https://www.openlab.psu.edu/ansur2/); [CSV](https://tools.openlab.psu.edu/publicData/ANSUR_II_MALE_Public.csv); summary statistics report [Gordon et al. 2014, NATICK/TR-15/007](https://tools.openlab.psu.edu/publicData/ANSURII-TR15-007.pdf).
- ANSUR II male range, from my analysis of the CSV: stature 175.6 ± 6.9 cm, mass 85.5 ± 14.2 kg (max **144.2 kg**), BMI 27.7 ± 4.0 (max **43.5**). Only 187 men have BMI ≥ 35 and 18 have BMI ≥ 40. The target (BMI 55.9, 181 kg) is therefore **12 BMI units and 37 kg beyond the data**. — [ANSUR II CSV](https://tools.openlab.psu.edu/publicData/ANSUR_II_MALE_Public.csv)
- The columns "Heightin" and "Weightlbs" are self-reported and should not be used. I used `stature` (mm) and `weightkg` (tenths of kg) — [OpenLab PSU](https://www.openlab.psu.edu/ansur2/).
- The ANSUR II seated measurements were taken on a **cushionless flat surface**, thighs parallel, knees at 90°, feet on an adjustable rest, trunk erect, upper arms hanging and elbows flexed 90° — [ANSUR II Measurer's Handbook, NATICK/TR-11/017, §6.1.2](https://tools.openlab.psu.edu/publicData/ANSURII-TR11-017.pdf).
- NHANES body measures for adult men (age ≥ 20; cycles 1999–2006, 2015–16 and 2017–18; n = 13,812) include 83 men with BMI ≥ 50 and 33 with BMI ≥ 55 (max BMI 130). The measures are waist (iliac crest), hip (2017–18 only), mid-thigh and calf girth (1999–2006), mid-upper-arm girth, upper-arm and upper-leg length, and supine sagittal abdominal diameter (2015–16) — my analysis of [BMX_J](https://wwwn.cdc.gov/Nchs/Data/Nhanes/Public/2017/DataFiles/BMX_J.xpt), [BMX_I](https://wwwn.cdc.gov/Nchs/Data/Nhanes/Public/2015/DataFiles/BMX_I.xpt), [BMX_D](https://wwwn.cdc.gov/Nchs/Data/Nhanes/Public/2005/DataFiles/BMX_D.xpt), [BMX_C](https://wwwn.cdc.gov/Nchs/Data/Nhanes/Public/2003/DataFiles/BMX_C.xpt), [BMX_B](https://wwwn.cdc.gov/Nchs/Data/Nhanes/Public/2001/DataFiles/BMX_B.xpt), [BMX](https://wwwn.cdc.gov/Nchs/Data/Nhanes/Public/1999/DataFiles/BMX.xpt) (+ matching DEMO files for sex and age).
- UMTRI's parametric **seated** whole-body shape model (Park, Jones, Ebert & Reed 2022, *Ergonomics* 65(6):795–803) predicts body shape from stature, BMI, sitting-height/stature ratio, sex and age. It is built from laser scans of 155 US adults and is public at HumanShape.org. I could not access the full text, so I could not confirm the BMI range it was fitted on. — [doi:10.1080/00140139.2021.1992020](https://doi.org/10.1080/00140139.2021.1992020); [record](https://bvbvf1.bib-bvb.de/vufind/PrimoRecord/cdi_proquest_miscellaneous_2580938305)

### Method (applied to every ANSUR II dimension D, in cm)
- Model **A** (main): D = b0 + bS·S + bBMI·BMI, fitted on all 4,082 men.
- Model **B**: D = b0 + bS·S + bW·W.
- Model **C** (log-log, so gains taper at high BMI): ln D = c0 + cS·ln S + cW·ln W.
- Model **H**: model A refitted on BMI ≥ 30 men only (n ≈ 1,100).
- All models were evaluated at S = 180, W = 181 (BMI 55.86). They were also evaluated at S = 180, W = 81 (BMI 25), for contrast with a normal-weight man of the same height.
- **Top-of-range check.** For the 40 heaviest ANSUR men (W ≥ 125 kg; mean S 185.4, W 130.9, BMI 38.2), model A reproduces the observed means almost exactly. Observed vs predicted: hip breadth sitting 46.0 vs 45.8; abdominal depth sitting 35.0 vs 34.6; waist circumference 123.3 vs 123.3; forearm–forearm breadth 68.9 vs 70.4; thigh clearance 22.2 vs 21.9; sitting height 96.1 vs 96.2. The linear model is therefore unbiased up to BMI ≈ 40.
- **Check of the extrapolation against NHANES.** NHANES men measured near the target serve as ground truth: a window of n = 38 men with BMI 51–61 and stature 172–188 (mean S 178.0, W 174.2, BMI 55.0, age 44), plus an NHANES regression on men with BMI ≥ 35 evaluated at the target.

| Girth at target (cm) | ANSUR model A (linear) | ANSUR model C (log-log) | NHANES measured window (mean ± SD, n) | NHANES regression, BMI ≥ 35, at target |
|---|---|---|---|---|
| Waist (ANSUR at omphalion; NHANES at iliac crest) | 165.4 | 159.4 | 156.0 ± 6.8 (30) | 160.8 |
| Hip / buttock circumference | 150.5 | 142.7 | 152.9 ± 9.8 (10) | 156.9 |
| Calf circumference | 56.3 | 53.3 | 52.5 ± 4.0 (15) | 53.8 |

- **Conclusion from the check.** For limb girths the truth lies between models A and C, closer to C. For hip/buttock girth it lies at or above A. I therefore adopt the **mean of A and C** for most breadths, depths and girths, use the A–C spread as the uncertainty band, and prefer the NHANES value wherever NHANES measured the same quantity.
- **Ratio calibration.** Some ANSUR shape ratios are almost constant across BMI. Hip breadth sitting ÷ buttock circumference is 0.373, 0.372, 0.371 and 0.371 in the BMI bands 18–25, 25–30, 30–35 and 35–44. Multiplying that ratio by the NHANES-measured hip girth gives an independent estimate that does not depend on extrapolating the regression.

### Regression results (ANSUR II men; coefficients rounded; predictions computed with unrounded coefficients)

| Dimension (ANSUR II name) | b0 | bS | bBMI | R² (A) | RMSE (A) | @BMI 25 | **A** @target | **C** @target | Status |
|---|---|---|---|---|---|---|---|---|---|
| sitting height | 19.50 | 0.41 | 0.04 | 0.61 | 2.2 | 93.5 | 94.7 | 94.4 | X (weak BMI effect) |
| eye height sitting | 14.68 | 0.37 | 0.04 | 0.58 | 2.1 | 82.0 | 83.2 | 82.9 | X (weak) |
| acromion height sitting (derived*) | – | – | – | 0.49 | 2.2 | 61.1 | 66.3 | 65.0 | X |
| elbow rest height | 5.69 | 0.07 | 0.22 | 0.12 | 2.7 | 24.2 | 30.9 | 29.3 | X (poor fit) |
| head breadth | 13.08 | 0.01 | 0.05 | 0.12 | 0.5 | 15.3 | 16.8 | 16.4 | X |
| head length | 12.13 | 0.04 | 0.04 | 0.20 | 0.6 | 20.0 | 21.3 | 21.0 | X |
| tragion–top of head | 9.64 | 0.02 | 0.01 | 0.05 | 0.6 | 13.2 | 13.5 | 13.4 | X |
| head circumference | 39.10 | 0.08 | 0.15 | 0.27 | 1.4 | 57.4 | 62.2 | 61.0 | X |
| menton–sellion (face) length | – | – | – | 0.12 | 0.6 | 12.3 | 13.1 | 12.9 | X |
| neck circumference | 12.94 | 0.07 | 0.51 | 0.67 | 1.5 | 38.7 | 54.4 | 51.4 | X |
| bideltoid breadth | 6.54 | 0.15 | 0.67 | 0.79 | 1.5 | 49.8 | 70.6 | 66.9 | X |
| biacromial breadth | 10.43 | 0.15 | 0.18 | 0.43 | 1.4 | 41.7 | 47.4 | 46.0 | X |
| chest breadth | 5.21 | 0.09 | 0.28 | 0.50 | 1.3 | 28.6 | 37.3 | 35.5 | X |
| chest depth | −4.68 | 0.08 | 0.56 | 0.78 | 1.2 | 24.2 | 41.4 | 39.6 | X |
| chest circumference | −2.91 | 0.31 | 1.94 | 0.87 | 3.2 | 101.8 | 162.0 | 153.6 | X |
| waist breadth (omphalion) | −9.71 | 0.13 | 0.73 | 0.79 | 1.6 | 31.1 | 53.9 | 51.4 | X |
| waist depth (standing) | −10.62 | 0.08 | 0.74 | 0.77 | 1.7 | 22.0 | 45.1 | 43.9 | X |
| waist circumference (omphalion) | −33.52 | 0.34 | 2.48 | 0.85 | 4.4 | 88.6 | 165.4 | 159.4 | X |
| abdominal extension depth, sitting | −10.25 | 0.08 | 0.80 | 0.77 | 1.8 | 23.6 | 48.3 | 47.1 | X |
| hip breadth (standing) | −1.63 | 0.13 | 0.45 | 0.72 | 1.3 | 33.9 | 48.0 | 45.4 | X |
| **hip breadth, sitting** | −6.92 | 0.16 | 0.60 | 0.78 | 1.4 | 36.9 | **55.6** | **52.6** | X (B 56.3, H 54.9) |
| buttock depth (standing) | −5.85 | 0.08 | 0.58 | 0.83 | 1.1 | 23.3 | 41.3 | 39.5 | X |
| buttock circumference | −10.51 | 0.38 | 1.67 | 0.88 | 2.6 | 98.9 | 150.5 | 142.7 | X |
| **forearm–forearm (elbow-to-elbow) breadth** | 1.85 | 0.16 | 1.04 | 0.72 | 2.7 | 55.8 | **87.9** | **83.4** | X |
| buttock–knee length | −7.10 | 0.36 | 0.23 | 0.73 | 1.6 | 62.7 | 69.7 | 68.0 | X |
| buttock–popliteal length | −5.46 | 0.30 | 0.08 | 0.59 | 1.8 | 51.4 | 53.9 | 53.2 | X (weak) |
| knee height, sitting | −10.28 | 0.36 | 0.07 | 0.80 | 1.2 | 56.8 | 59.0 | 58.4 | X (weak) |
| popliteal height | −7.54 | 0.31 | −0.11 | 0.75 | 1.3 | 44.6 | 41.1 | 42.1 | X |
| thigh clearance | −0.48 | 0.06 | 0.31 | 0.71 | 0.8 | 17.4 | 27.1 | 25.6 | X |
| acromion–radiale length | −2.73 | 0.20 | 0.02 | 0.64 | 1.1 | 34.4 | 35.1 | 34.9 | X (weak) |
| shoulder–elbow length | −1.68 | 0.22 | 0.00 | 0.67 | 1.1 | 37.3 | 37.3 | 37.3 | R-like (no BMI effect) |
| radiale–stylion length | −1.59 | 0.16 | 0.01 | 0.51 | 1.1 | 27.5 | 27.6 | 27.6 | R-like |
| forearm–hand length | −0.08 | 0.27 | 0.04 | 0.62 | 1.4 | 49.1 | 50.4 | 50.0 | X (weak) |
| biceps circumference, flexed | −0.45 | 0.10 | 0.70 | 0.71 | 1.9 | 34.3 | 56.0 | 53.3 | X |
| forearm circumference, flexed | 2.77 | 0.10 | 0.41 | 0.66 | 1.3 | 30.3 | 43.0 | 40.8 | X |
| wrist circumference | 2.94 | 0.06 | 0.12 | 0.55 | 0.6 | 17.5 | 21.4 | 20.5 | X |
| hand length | 1.35 | 0.10 | 0.03 | 0.47 | 0.7 | 19.7 | 20.6 | 20.4 | X (weak) |
| hand breadth | 2.50 | 0.03 | 0.04 | 0.35 | 0.4 | 8.9 | 10.1 | 9.8 | X |
| thigh circumference (gluteal furrow) | −10.96 | 0.22 | 1.28 | 0.85 | 2.3 | 59.8 | 99.6 | 95.1 | X |
| lower thigh circumference | −1.66 | 0.14 | 0.66 | 0.78 | 1.5 | 39.7 | 60.1 | 56.9 | X |
| calf circumference | 2.84 | 0.11 | 0.59 | 0.71 | 1.6 | 38.1 | 56.3 | 53.3 | X |
| ankle circumference | 2.85 | 0.08 | 0.23 | 0.53 | 1.0 | 22.6 | 29.7 | 28.2 | X |
| foot length | 1.51 | 0.14 | 0.05 | 0.54 | 0.9 | 27.6 | 29.3 | 28.8 | X (weak) |
| foot breadth | 2.72 | 0.03 | 0.05 | 0.36 | 0.4 | 10.2 | 11.8 | 11.4 | X |
| shoulder circumference | 21.54 | 0.36 | 1.21 | 0.74 | 3.3 | 116.0 | 153.4 | 146.0 | X |

\*ANSUR II has no seated acromion height column. I derived it as sitting height − (stature − standing acromial height); the head-to-shoulder vertical distance is assumed to be the same seated and standing. Source for all rows: [ANSUR II male CSV](https://tools.openlab.psu.edu/publicData/ANSUR_II_MALE_Public.csv), my regressions.

### Inferences
- ANSUR II is a military sample: younger, fitter, and with relatively more muscle at a given BMI than civilian obese men. At BMI 56 a civilian man most likely carries more abdominal and gluteal fat and less shoulder and arm muscle than the ANSUR trend implies. The NHANES check supports this: the log-log model fits limb girths better, while hip girth runs at or above the linear model.
- A single individual will differ from these population-mean predictions. For BMI ≈ 55 men, NHANES between-subject SDs are about 7 cm for waist, 10 cm for hip girth, 3.5 cm for arm girth, 5 cm for thigh girth and 4 cm for calf girth. Treat the build values as a "typical" man, not a worst case.

### Gaps
- I could not run the UMTRI HumanShape seated model (an interactive web tool) or confirm its BMI range. It would be the natural way to get a realistic seated *mesh* for these inputs, as a cross-check on the primitive mannequin.
- I found no published dataset of seated breadths and depths measured on men with BMI > 50.

---

## 2. Seated heights (sitting height, eye, shoulder, elbow rest)

### Takeaway
Seated heights depend mainly on stature. For a 180 cm man they are about 94.6 cm (top of head), 83 cm (eye), 65.6 cm (acromion) and about 30 cm (elbow rest), all measured above a *hard* seat. Obesity raises them only slightly, except elbow rest height, which rises about 6 cm because the arms rest on the fatter flanks.

### Cited Findings
- Sitting height: 94.7 (A) / 94.4 (C) cm, vs 93.5 at BMI 25. Eye height sitting: 83.2 / 82.9 cm. Seated acromion height (derived): 66.3 / 65.0 cm. Elbow rest height: 30.9 / 29.3 cm, but R² is only 0.12 — my regressions on the [ANSUR II CSV](https://tools.openlab.psu.edu/publicData/ANSUR_II_MALE_Public.csv).
- Elbow rest height is "the vertical distance between a sitting surface and the olecranon landmark on the bottom of the flexed right elbow". The handbook warns that it "is difficult to measure with a high degree of reliability" — [ANSUR II Measurer's Handbook §6.4.34](https://tools.openlab.psu.edu/publicData/ANSURII-TR11-017.pdf).
- Staxi standard chair: seat-to-floor height 21.7 in (55.1 cm), overall width 27 in (68.6 cm), seat width 20 in, back height 22 in — [MedicalExpo Staxi "Standard" listing](https://www.medicalexpo.com/prod/staxi/product-129316-957962.html). The same 27 in / 21.7 in figures were used to scale the project CAD (`Modeling/staxi/README.md`).

### Inferences
- Above the floor in the Staxi chair, using 55.1 cm seat height and ignoring cushion/sling sinkage: top of head ≈ 150 cm, eyes ≈ 138 cm, acromion ≈ 121 cm. A sling seat and cushion under 181 kg will probably sink 2–5 cm (E), so expect a top of head around 145–148 cm.
- In a wheelchair the armrest sets the elbow height, so the elbow rest value matters only for where the forearm sits relative to the armrest pad.

### Gaps
- I found no measured seat sinkage for a 181 kg occupant on a Staxi sling seat; the physics simulation should set this.
- These are erect postures. The UMTRI/Auburn driving-posture studies report that obesity changes preferred postures (e.g. more reclined, hips further forward), but I could not access quantitative coefficients ([Jeong 2011 Auburn thesis](https://etd.auburn.edu/handle/10415/2653); [Jones et al. ESV 2017](https://www-nrd.nhtsa.dot.gov/pdf/ESV/Proceedings/25/25ESV-000310.pdf), which returned 403).

---

## 3. Head and neck

### Takeaway
The head grows only slightly with obesity: about 16.6 cm breadth, 21.2 cm length, roughly 24 cm vertex-to-chin height and 61.5 cm circumference. The neck grows a lot: circumference about 53 cm versus about 39 cm at BMI 25.

### Cited Findings
- Head breadth 16.8 / 16.4; head length 21.3 / 21.0; tragion–top of head 13.5 / 13.4; head circumference 62.2 / 61.0; menton–sellion (face) length 13.1 / 12.9; neck circumference 54.4 / 51.4 (A / C, cm) — my regressions on the [ANSUR II CSV](https://tools.openlab.psu.edu/publicData/ANSUR_II_MALE_Public.csv).
- Vertical distance from vertex to acromion (stature − acromial height): 28.4 (A) / 29.5 (C) cm, vs 32.4 at BMI 25 — same source.

### Inferences
- Head height (vertex–menton) is not in ANSUR II. Menton–sellion (≈13 cm) plus a typical sellion-to-vertex distance (≈11 cm) gives **≈24 cm** (E). A double chin adds soft tissue below the menton but little height.
- Neck breadth is not in ANSUR II. A 53 cm circumference corresponds to about 17 cm diameter if circular. Obese necks are wider than deep, so use about **17–18 cm breadth × 15–16 cm depth** (E).
- The vertex-to-acromion distance shrinks with BMI. Shoulder fat raises the acromion landmark relative to the head, so the neck looks short: use about 9 cm of visible neck between chin and shoulders (E).

### Gaps
- No direct head height or neck breadth measurements exist for this population; the values above are estimates.

---

## 4. Shoulders, chest, abdomen and waist (torso outline)

### Takeaway
The seated torso is about 69 cm wide across the deltoids, about 46–47 cm biacromial, about 53 cm across the waist, about 40 cm deep at the chest and **about 47 cm deep at the abdomen when seated**. The abdomen protrudes about 7 cm beyond the chest and rests on the proximal part of the thighs.

### Cited Findings
- Bideltoid 70.6 / 66.9; biacromial 47.4 / 46.0; chest breadth 37.3 / 35.5; chest depth 41.4 / 39.6; chest circumference 162.0 / 153.6; waist breadth (at omphalion) 53.9 / 51.4; waist depth (standing) 45.1 / 43.9; waist circumference 165.4 / 159.4; **abdominal extension depth, sitting 48.3 / 47.1**; shoulder circumference 153.4 / 146.0 (A / C, cm) — my regressions on the [ANSUR II CSV](https://tools.openlab.psu.edu/publicData/ANSUR_II_MALE_Public.csv).
- Abdominal extension depth, sitting, is "the maximum depth of the abdomen when participant is sitting": "the horizontal distance between the anterior point of the abdomen and the back at the same level", measured with a beam caliper at quiet respiration — [ANSUR II Measurer's Handbook §6.4.1](https://tools.openlab.psu.edu/publicData/ANSURII-TR11-017.pdf).
- The ANSUR ratio of abdominal depth sitting ÷ waist circumference rises with BMI: 0.265 (BMI 18–25), 0.269, 0.276, 0.282 (BMI 35–44). Waist breadth ÷ waist circumference falls: 0.354 → 0.337 — my analysis of the [ANSUR II CSV](https://tools.openlab.psu.edu/publicData/ANSUR_II_MALE_Public.csv).
- NHANES men near the target (BMI 51–61, stature 172–188): waist (iliac crest) **156.0 ± 6.8 cm** (n = 30); regression at the target 160.8 cm. Supine sagittal abdominal diameter 39.7 ± 1.0 cm (n = 5); regression 39.0 cm — my analysis of [NHANES BMX files](https://wwwn.cdc.gov/Nchs/Data/Nhanes/Public/2015/DataFiles/BMX_I.xpt).

### Inferences
- Waist circumference ≈ **160 cm** (M/R). Abdominal depth sitting ≈ 0.29 × 160 = 46.4 cm by the ratio method, and 47.7 cm by the mean of A and C, so adopt **≈ 47 cm** (X, medium confidence). It exceeds the supine sagittal diameter (≈ 40 cm, M) because the abdomen sags forward when sitting.
- **Forward protrusion over the thighs** (E): measured from the backrest plane, the front of the abdomen is about 47 cm plus the lumbar gap between back and backrest (3–5 cm), so **≈ 50 cm**. Buttock–knee length is about 69 cm, so the abdomen overhangs roughly the proximal 70% of the thigh length. The front of the knees stays about 18–20 cm ahead of the abdomen.
- The lower abdomen (pannus) rests on the thighs, whose tops are about 26.5 cm above the seat. The most forward point of the abdomen is probably 20–30 cm above the seat (E, low confidence).
- ANSUR chest breadth (≈ 36 cm) is an anterior caliper breadth taken with the arms down. It is inconsistent with the chest girth (≈ 158 cm): a 36 × 40 ellipse has a perimeter of only about 120 cm. The full trunk cross-section is therefore wider at the back and flanks than the caliper breadth suggests.
- For a primitive torso (E), use:
  - chest section: a rounded box about **50 wide × 40 deep with ≈ 12 cm corner radii** (perimeter ≈ 159 cm, matching chest girth);
  - abdomen section: an ellipse about **53 wide × 47 deep** (perimeter ≈ 157 cm, matching waist girth ≈ 160);
  - shoulder level: torso width between the arms about 69 − 2 × 15.6 (upper-arm diameter) ≈ 38 cm.

### Gaps
- I found no published measurement of the height of maximum abdominal protrusion, or of the pannus overhang length, for seated people with BMI > 50.

---

## 5. Hip and elbow breadth versus a 51 cm (20 in) Staxi seat and the armrests

### Takeaway
**Yes, he exceeds the seat.** Seated hip breadth is about **56 cm (range 53–58)**, versus a 51 cm seat. That is 2–7 cm too wide, so tissue will be compressed by the side guards or armrests, or bulge over and under them. Elbow-to-elbow breadth is about **86 cm (range 83–89)**, about 17 cm wider than the chair's 68.6 cm overall width. The arms are the widest part of the occupant and will stick out roughly 8–9 cm beyond each side of the chair.

### Cited Findings
- Hip breadth, sitting: 55.6 (A), 56.3 (B), 52.6 (C), 54.9 (H, fitted on BMI ≥ 30) cm. The maximum observed in all 4,082 ANSUR men is 50.9 cm, and the BMI-25 value is 36.9 cm — my regressions on the [ANSUR II CSV](https://tools.openlab.psu.edu/publicData/ANSUR_II_MALE_Public.csv).
- Ratio calibration: hip breadth sitting ≈ 0.371 × hip girth. With NHANES hip girth near the target (152.9 measured, 156.9 regression), this gives **56.7–58.2 cm** — my analysis of [ANSUR II](https://tools.openlab.psu.edu/publicData/ANSUR_II_MALE_Public.csv) and [NHANES BMX_J](https://wwwn.cdc.gov/Nchs/Data/Nhanes/Public/2017/DataFiles/BMX_J.xpt).
- ANSUR "Hip breadth, sitting" is the maximum breadth of the hips or thighs (whichever is broader). It is measured with the participant sitting erect **with feet and knees together**, using minimal caliper pressure — [ANSUR II Measurer's Handbook §6.4.52](https://tools.openlab.psu.edu/publicData/ANSURII-TR11-017.pdf).
- Forearm–forearm breadth: 87.9 (A) / 83.4 (C) cm, vs 55.8 at BMI 25. It is measured in the anthropometric sitting position (upper arms hanging, elbows at 90°) as "the maximum horizontal distance across the upper body between the outsides of the forearms" — [regressions on ANSUR II](https://tools.openlab.psu.edu/publicData/ANSUR_II_MALE_Public.csv); [Handbook §6.4.40](https://tools.openlab.psu.edu/publicData/ANSURII-TR11-017.pdf). The ratio check (0.544 × chest girth ≈ 158) gives 86 cm.
- Staxi standard: seat width 20 in, overall width 27 in — [MedicalExpo](https://www.medicalexpo.com/prod/staxi/product-129316-957962.html). A reseller lists the Staxi ST010 Standard Chair with a **600 lb weight capacity**, so 181 kg (400 lb) is within the rating — [CME Corp](https://www.cmecorp.com/staxi-st010-standard-chair.html). I did not find an official Staxi spec sheet confirming the capacity.
- Clinical seat-width rules conflict, and I found no primary standard:
  - An NSW (Australia) clinical training document reportedly says to base seat width on the widest point (hips or mid-thighs) and to *subtract* up to 1–2 in for support — [NSW ACI m07](https://aci.health.nsw.gov.au/__data/assets/pdf_file/0003/156180/m07_translating.pdf). Search summary only; the PDF returned 403.
  - A Queensland Health document reportedly notes that bariatric users with a lot of soft tissue measure wider sitting than lying, and that "up to 50+ mm width on each side may be needed" for custom backs — [Qld Health](https://www.health.qld.gov.au/__data/assets/pdf_file/0038/1477199/Will-this-wheelchair-fit-1-Seating-width-and-depth-considerations.pdf). Search summary only; 403.
  - Sunrise Medical's bariatric guide says to take "Level 2" measures (maximum lower-body width, ischial depth, waist depth, individual knee width), to record how adipose tissue changes from supine to sitting, and to measure without squeezing tissue — [Sunrise Medical](https://www.sunrisemedical.com/education-in-motion/resources/other-articles/bariatric-wheelchair-assessment-measuring-guide).
  - The "hip width + 2 in" rule mentioned in the brief could not be traced to a primary source.

### Inferences
- Adopt **hip breadth sitting = 56 cm** (X, medium confidence; plausible range 53–58). This is 5 cm (2–7 cm) wider than a 51 cm seat. By any of the clinical rules above, this man would be prescribed a 22–24 in bariatric seat.
- The ANSUR breadth was measured with the *knees together*. Sitting naturally with knees apart, the lateral thigh breadth near the seat front can be equal or larger.
- For the occlusion study, the **elbows (≈ 86 cm) and deltoids (≈ 69 cm)** set the occupant's widest outline. Both reach or exceed the 68.6 cm chair width, so a push-handle or rear LiDAR will see shoulders and elbows past the chair's side profile.
- For the physics check, the hips (≈ 56 cm) interfere with a 51 cm space between armrests. The simulation should either use a compliant or soft-contact hip shape about 5 cm wider than the seat, or narrow the hip primitive to the seat width and add lateral "spill" volumes above the armrests. In reality, soft tissue fills the gap under the armrest pad and pushes out above it.

### Gaps
- I did not obtain Paquet & Feathers (2004) or the IDeA Center AWM tables of hip breadth for wheelchair users. The AWM report notes it included "manual bariatric wheelchair users", but its text gives no hip-breadth values — [AWM Final Report](https://idea.ap.buffalo.edu/wp-content/uploads/sites/110/2020/01/AnthropometryofWheeledMobilityProject_FinalReport.pdf).
- I did not find the actual clear width between the Staxi armrests. Measure it on the project CAD.

---

## 6. Thigh, knee and lower-leg dimensions

### Takeaway
Leg *lengths* barely change with obesity: buttock–knee about 69 cm, buttock–popliteal about 53.5 cm, knee height about 58.7 cm, popliteal height about 41.6 cm. The thighs are very thick: about 26.5 cm thigh clearance and about 97 cm girth at the top of the thigh. The hip joint sits about 22 cm forward of the buttock surface (E).

### Cited Findings
- Buttock–knee 69.7 / 68.0; buttock–popliteal 53.9 / 53.2; knee height sitting 59.0 / 58.4; popliteal height 41.1 / 42.1; thigh clearance 27.1 / 25.6; thigh circumference at the gluteal furrow 99.6 / 95.1; lower-thigh circumference 60.1 / 56.9; calf 56.3 / 53.3; ankle 29.7 / 28.2 (A / C, cm) — my regressions on the [ANSUR II CSV](https://tools.openlab.psu.edu/publicData/ANSUR_II_MALE_Public.csv).
- NHANES near the target: mid-thigh circumference 79.9 ± 5.2 (n = 14; regression 80.9); calf 52.5 ± 4.0 (n = 15; regression 53.8); upper-leg length 42.6 ± 3.1 (n = 28) — my analysis of [NHANES BMX/BMX_B/BMX_C/BMX_D](https://wwwn.cdc.gov/Nchs/Data/Nhanes/Public/2005/DataFiles/BMX_D.xpt).
- Thigh clearance is "the vertical distance between a sitting surface and the highest point on top of the right thigh", measured with the thighs parallel and knees at 90° — [Handbook §6.4.80](https://tools.openlab.psu.edu/publicData/ANSURII-TR11-017.pdf).
- Standing-landmark proxies for segment lengths (ANSUR, A / C): trochanterion height − lateral femoral epicondyle height (≈ thigh length) 40.5 / 40.9 cm; lateral femoral epicondyle height − lateral malleolus height (≈ shank length) 42.1 / 42.4 cm — [ANSUR II CSV](https://tools.openlab.psu.edu/publicData/ANSUR_II_MALE_Public.csv).

### Inferences
- Joint-centre thigh length is about 41 cm and shank length (knee centre to ankle centre) about 42 cm. Buttock–knee length (69 cm) minus 41 cm minus about 6–7 cm of tissue in front of the knee centre leaves **≈ 22 cm of buttock tissue behind the hip joint centre** (E). A normal-weight man has about 15 cm: 62.7 − 42.3 − 5.5. The hip joint therefore sits further forward from the backrest in this occupant, which moves the trunk and thigh masses forward.
- The thigh-clearance ratio (thigh clearance ÷ gluteal-furrow girth ≈ 0.284) times about 97 cm gives 27.5 cm, so adopt **26.5 cm** (X, medium confidence).
- **Knee-to-knee breadth, natural sitting** (E, low confidence): no data. Large proximal thigh girth (each thigh about 30 cm across near the hip) keeps the thighs apart. With the knees allowed to drift outward, expect **about 45–60 cm** between the outer knee surfaces. With the knees pressed together, the minimum is about 2 × 18.6 cm ≈ 37 cm, from the lower-thigh girth.

### Gaps
- No dataset gives knee-to-knee breadth for obese men sitting naturally. Sunrise's bariatric guide asks clinicians to measure "individual knee width", which implies the knees are typically apart, but gives no values.

---

## 7. Arms, hands, feet and limb circumferences

### Takeaway
Arm lengths are normal for a 180 cm man: acromion–radiale about 35 cm, radiale–stylion about 27.6 cm, hand about 20.5 × 9.9 cm. Arm girths are large: upper arm about 49 cm relaxed, forearm about 42 cm. Feet are about 29 × 11.6 cm.

### Cited Findings
- Acromion–radiale 35.1 / 34.9; shoulder–elbow 37.3; radiale–stylion 27.6; forearm–hand 50.4 / 50.0; biceps circumference flexed 56.0 / 53.3; forearm circumference flexed 43.0 / 40.8; wrist 21.4 / 20.5; hand length 20.6 / 20.4; hand breadth 10.1 / 9.8; foot length 29.3 / 28.8; foot breadth 11.8 / 11.4 (A / C, cm) — my regressions on the [ANSUR II CSV](https://tools.openlab.psu.edu/publicData/ANSUR_II_MALE_Public.csv).
- NHANES near the target: relaxed mid-upper-arm circumference **48.9 ± 3.5 cm** (n = 34; regression 49.1); upper-arm length (acromion to olecranon) 41.2 ± 2.1 cm (n = 33) — my analysis of [NHANES BMX_J](https://wwwn.cdc.gov/Nchs/Data/Nhanes/Public/2017/DataFiles/BMX_J.xpt). The NHANES upper-arm length uses a different landmark protocol from ANSUR shoulder–elbow length, so the two are not interchangeable.

### Inferences
- For primitives, use an upper arm of about 30 cm between joint centres. Its girth tapers from about 53 cm at the axilla to about 40 cm above the elbow, roughly matching the 49 cm relaxed mid-arm girth (E for the taper).
- Use a forearm of about 27.6 cm, tapering from about 42 cm to 21 cm girth.
- Hand thickness is not in ANSUR II; use about 3.5–4 cm (E).

### Gaps
- No direct hand thickness or foot height data were used.

---

## 8. Soft-tissue behaviour and surface-shape notes

### Takeaway
In the chair this occupant behaves like a soft body. The hips and thighs are wider than the seat, the abdomen sits on the thighs, and the arms are pushed outward by the trunk. Primitive shapes should be sized to the *free* (uncompressed) dimensions above, then allowed to interpenetrate or compress where they meet the chair.

### Cited Findings
- Bariatric seating guidance says to "document how adipose tissue affects measurements from supine to sitting", to label "effective" measurements, and to take measurements without squeezing the tissue — [Sunrise Medical bariatric measuring guide](https://www.sunrisemedical.com/education-in-motion/resources/other-articles/bariatric-wheelchair-assessment-measuring-guide).
- A bariatric user with a lot of soft tissue may measure wider when seated than when lying, and extra width (up to 50+ mm per side) may be needed for custom backs — [Qld Health seating width and depth considerations](https://www.health.qld.gov.au/__data/assets/pdf_file/0038/1477199/Will-this-wheelchair-fit-1-Seating-width-and-depth-considerations.pdf) (search summary; the PDF itself returned 403).
- ANSUR seated breadths use "only enough pressure to ensure that the caliper blades are on the body", so they are free-tissue dimensions — [Handbook §6.4.52, §6.4.40](https://tools.openlab.psu.edu/publicData/ANSURII-TR11-017.pdf).

### Inferences (E)
- **Lateral spill.** About 2.5 cm per side of hip/thigh tissue cannot fit between 51 cm side guards. Model it either as a hip primitive about 56 cm wide colliding with soft contact, or as a seat-width hip plus two small lateral bulges above the armrest/side-guard top edge.
- **Rear "posterior shelf".** Buttock depth is about 40 cm (standing, vs 23 cm at BMI 25), so the buttocks extend well behind the pelvis. Against a sling backrest they fill the lower backrest, and there is a lumbar gap above.
- **Front.** The pannus overlies the proximal thighs, so seen from the front the thighs are partly hidden for about 45–50 cm forward of the backrest.
- **Arms.** Upper arms cannot hang vertically against a trunk this wide. Elbows rest out at about 86 cm total width, typically on or outside the armrest pads.

### Gaps
- I found no quantitative data on how much obese buttock or thigh tissue compresses under a 181 kg load on a sling seat.

---

## 9. Segment masses, centres of mass and inertias

### Takeaway
Standard tables (de Leva) put the trunk at 43.5% of body mass. DXA studies of obese men show the trunk share rising with BMI, to about 47–53% at BMI 43.6 depending on where the trunk–thigh boundary is drawn. Extrapolated to BMI 56 and checked against a volume budget built from the predicted girths, **the trunk (shoulders to hip joints, including pelvis and buttocks) is ≈ 55% (≈ 100 kg)**. The thighs are ≈ 10.5% each (19 kg), shanks ≈ 3.3% each, upper arms ≈ 3.7% each and head+neck ≈ 4.5%. The trunk centre of mass sits lower in the trunk (≈ 56% of acromion→hip length) than in lean men (≈ 52.5%).

### Cited Findings
- **Merrill, Perera, Chambers & Cham 2019** (*J Biomech* 88:38–47; whole-body DXA of 280 working adults; 132 men). The morbidly obese male group: n = 20, BMI 43.6 ± 2.5 (40.0–48.8), mass 136.3 ± 13.5 kg, stature 176.7 cm. Values are % body weight for mass and % segment length (SL) from the proximal (superior for torso) end; Rg is from DXA slices. Normal → morbidly obese:
  - torso (acromion → hip joint) mass 41.8 → **47.0**, COM 52.5 → 54.6, Rg 27.8 → 26.5;
  - thigh 11.0 → 10.5 (COM 45.9, Rg 25.2);
  - shank 4.4 → 3.5 (COM 40.5, Rg 26.2);
  - upper arm 3.7 → 3.8 (COM 49.1, Rg 25.5);
  - forearm 1.8 → 1.4 (COM 41.7, Rg 26.5).
  Hands, feet and head were not reported — [doi:10.1016/j.jbiomech.2019.03.016](https://doi.org/10.1016/j.jbiomech.2019.03.016); [CDC Stacks full text](https://stacks.cdc.gov/view/cdc/207222).
- In that study, segments were cut into 3.9 cm slices and "modeled as sets of point masses along their longitudinal axes", with Rg derived from the slice distribution — [Merrill et al. 2019](https://stacks.cdc.gov/view/cdc/207222). Rg therefore ignores the cross-sectional spread of mass, which is large in obese segments.
- **Merrill, Woolley & Cham 2020** (*Ergonomics* 63(11):1425–1433; same cohort, torso split at T12/L1 and the iliac crest). Morbidly obese men (n = 20): thoracic 19.86% (COM 57.12% SL, Rg 27.48), lumbar **14.44%** (COM 50.80, Rg 27.95), pelvis 18.68% (COM 35.80, Rg 23.92). Normal-weight men: thoracic 20.61, lumbar 9.88, pelvis 16.64. Most of the obesity gain is in the lumbar (abdominal) slice — [doi:10.1080/00140139.2020.1792560](https://doi.org/10.1080/00140139.2020.1792560); [CDC Stacks](https://stacks.cdc.gov/view/cdc/225183).
- **Chambers, Sukits, McCrory & Cham 2010** (*Clin Biomech* 25(2):131–136; DXA, adults aged 65+). Obese older men (BMI ≈ 34, ≈ 102 kg): head 5.2%, neck 1.6–1.7%, trunk (acromion → hip joint) 48.2–50.7%, upper arm 2.6%, forearm 1.5–1.6%, thigh 10.4–11.1%, shank 3.8–4.1%. Trunk COM 53.6–53.9% from proximal. "Obese elderly adults had significantly greater trunk segment mass with less thigh and shank segment mass" — [PMC2820296](https://pmc.ncbi.nlm.nih.gov/articles/PMC2820296); [PubMed 20005028](https://pesquisa.bvsalud.org/ses/resource/es/mdl-20005028).
- **Matrangola et al. 2008** (*J Biomech* 41:3278; **MRI**, 19 obese men, BMI 32.6 ± 3.2, 102.7 kg). Fractions of body mass *excluding head, neck, hands and feet* (≈ 12% of body mass): trunk **53.50%**, thigh 13.73%, shank 4.40%, upper arm 3.64%, forearm 1.52%. Three-axis radii of gyration (% SL), given in the axis order reported: trunk 33.24 / 20.76 / 30.80; thigh 42.88 / 17.76 / 43.10. After a 14% weight loss the trunk mass fell 15.3% — [PMC2628808](https://pmc.ncbi.nlm.nih.gov/articles/PMC2628808); [doi:10.1016/j.jbiomech.2008.08.026](https://doi.org/10.1016/j.jbiomech.2008.08.026).
- **de Leva 1996** standard male values (reference man 73 kg, 174 cm). Mass %: head 6.94, trunk 43.46, upper arm 2.71, forearm 1.62, hand 0.61, thigh 14.16, shank 4.33, foot 1.37. COM % from origin: head (vertex → mid-gonion) 59.76, trunk (suprasternale → mid-hip) 44.86, upper arm 57.72, forearm 45.74, hand (wrist → MET3) 79.0, thigh 40.95, shank 43.95, foot 44.15. Rg sagittal / transverse / longitudinal (% SL): trunk 37.2 / 34.7 / 19.1, upper arm 28.5 / 26.9 / 15.8, forearm 27.6 / 26.5 / 12.1, hand 62.8 / 51.3 / 40.1, thigh 32.9 / 32.9 / 14.9, shank 25.1 / 24.6 / 10.2, foot 25.7 / 24.5 / 12.4, head 36.2 / 37.6 / 31.2 — [de Leva 1996, doi:10.1016/0021-9290(95)00178-6](https://doi.org/10.1016/0021-9290(95)00178-6); table transcription [BMClab BSPmale_ZdeLeva.txt](https://raw.githubusercontent.com/BMClab/BMC/master/data/BSPmale_ZdeLeva.txt).
- Merrill et al. note that de Leva-type predictions had "average errors of up to 60%" against DXA in this population — [Merrill, Perera & Cham 2019, J Biomech 96:109349](https://stacks.cdc.gov/view/cdc/83569).

### Calculation (my extrapolation and cross-check)
1. **Linear extrapolation of the Merrill 2019 male group means** (group BMIs 22.5 / 27.4 / 33.4 / 43.6) to BMI 55.9:
   - torso: slope +0.247 %/BMI → **49.9%**
   - thigh: −0.018 → 10.6%
   - shank: −0.041 → 3.0%
   - upper arm: flat → 3.9%
   - forearm: −0.019 → 1.2%
   - torso COM: +0.105 → **55.8% SL**
   - torso Rg: −0.061 → 25.7% SL

   The reported Merrill segments (torso + 2 × limbs) add up to only about 85% of body mass. Adding about 7–8% for head, neck, hands and feet still leaves about 7% unassigned, apparently tissue at the trunk–limb boundary planes. The fractions must therefore be renormalised.
2. **Merrill 2020 torso split extrapolated the same way:** thoracic 19.6%, lumbar 16.8%, pelvis 19.5%, total **56.0%**. The 2020 pelvis segment extends lower than the 2019 hip-joint plane.
3. **Extremities in absolute kg, scaled from published values by the predicted dimensions** (E):
   - head 5.6 kg (Chambers obese ≈ 5.3 kg, plus facial fat);
   - neck 2.6 kg (Chambers 1.7 kg × (53/43)² girth scaling);
   - hand 0.6 kg each (de Leva 0.45 kg × (9.9/8.83)² × (20.5/19.3));
   - foot 1.4 kg each (de Leva 1.0 kg × (11.6/10.2)² × (29.0/27.1)).
4. **Limbs:** thigh 19.0 kg (10.5%), shank 6.0 kg (3.3%; between the Merrill extrapolation of 3.0% and the volume estimate of 3.8%), upper arm 6.7 kg (3.7%), forearm 2.35 kg (1.3%).
5. **Trunk by difference** = 181 − (5.6 + 2.6 + 2×(6.7 + 2.35 + 0.6) + 2×(19.0 + 6.0 + 1.4)) = **100.7 kg = 55.6%**. This agrees with the Merrill 2020 extrapolation (56.0%) and with the volume budget below (55.2%).
6. **Volume budget.** I built circle-equivalent frustum volumes from the adopted girths and lengths:
   - trunk 120 → 158 → 160 → 153 cm girth over 56 cm, with a 0.95 shape factor;
   - thighs 97 → 80.5 → 58.5 over 41 cm;
   - shanks 50 → 53.5 → 29 over 42 cm;
   - upper arms 53 → 40 over 30 cm;
   - forearms 42 → 21 over 27.6 cm;
   - head as an ellipsoid plus the neck.

   Total = **181.8 L**, i.e. about 182 kg at 1.00 g/cm³; obese whole-body density is near 1.0. The predicted girths are therefore consistent with 181 kg. Volume shares: trunk 55.2%, thighs 22.9%, shanks 7.6%, upper arms 5.7%, forearms 2.5%, head+neck 3.9%, hands+feet 2.2%.
7. **Inertias.** Uniform-density geometric primitives were checked against de Leva %SL scaled to these lengths (table below). DXA radii of gyration (Merrill) leave out the cross-section term, so for transverse axes I used I = m·[(k_DXA·L)² + (half-width)²/4]. The DXA-based trunk values are 11–16% below the de Leva-scaled transverse values. The *longitudinal* (yaw) inertia of this obese trunk is about 2.5× de Leva's (2.85 vs 1.14 kg·m²), because the trunk is so wide.

### Inferences
- For the simulation, build each segment as a primitive with the dimensions in the build table. Set each segment's density so that its mass matches the segment mass table (roughly 0.95–1.05 g/cm³), and let the engine compute inertia from the shape. Use the inertia table only as a sanity check.
- **Rough seated whole-body COM** (E, low confidence; recompute from the built mannequin): about **28 cm above the compressed seat** and **about 28–29 cm forward of the backrest plane**. This assumes the trunk COM is 21 cm forward of the backrest and 34.5 cm above the seat, and the thigh COMs are 41 cm forward. Because the hip joint sits about 22 cm forward of the buttock surface, the COM is further forward than for a lean occupant. This matters for forward-tip and caster loading.

### Gaps
- No DXA, MRI or CT segment data exist for men at BMI > 49; everything at BMI 56 is extrapolated.
- Head, hand and foot masses for obese adults were not measured in the obese DXA studies (only Chambers measured head and neck).
- All of these studies image subjects **supine**. In sitting, the pannus mass moves forward and down, onto the thighs. No study quantifies this seated redistribution.
- The reference axis for the Matrangola radii of gyration (about the COM or the segment origin) is ambiguous in the extracted text, so treat those values with caution.

---

## 10. ISO 7176-11 wheelchair test dummies

### Takeaway
ISO 7176-11 dummies are block-shaped mass carriers for testing wheelchairs (stability, strength), not body-shaped surrogates. They are useful for mass distribution and centre-of-mass position, but not for occlusion geometry. The current 2012 edition covers any dummy mass ≥ 25 kg, with formulas for segment masses and CoM and informative tables up to 300 kg. Its numbers are behind a paywall and were not obtained. The withdrawn 1992 edition stops at 100 kg.

### Cited Findings
- **ISO 7176-11:2012** "specifies requirements for test dummies of any mass greater than or equal to 25 kg". It "provides formulae that specify the location of the overall centre of mass of test dummies, the masses of the segments… and the locations of pivots". It includes "informative tables of mass and locations of centre of mass… corresponding to example test dummy masses up to 300 kg in 25 kg increments". The target CoM "is approximately the same as that of a human being of the corresponding mass when seated in a wheelchair" — [ISO catalogue page](https://www.iso.org/standard/53056.html), quoted via search results (the page returned 403 to direct fetch); [CSA store](https://www.csagroup.org/store/product/iso_053056/).
- The table of contents of ISO 7176-11:2012 includes §7.5 "Masses of segments", §7.6 "Locations of centres of mass", Annex B (informative) "Nominal location of overall centre of mass" and Annex C (informative) "Nominal masses and recommended CoM locations of segments" — [DIN TOC PDF](https://www.din.de/de/mitwirken/normenausschuesse/nagesutech/veroeffentlichungen/wdc-beuth:din21:170357110/toc-1939628/download).
- **ISO 7176-11:1992** (withdrawn) defined four dummies of 100, 75, 50 and 25 kg, built from plywood, aluminium angles, about 6 kg and 3 kg steel plates and foam pads. Their CoM is "located at approximately the same positions as those of an average human being of the same mass seated in the wheelchair" — [ISO 7176-11:1992 preview, p.1](https://cdn.standards.iteh.ai/samples/13787/3858cfcd54704b898d0085b0863efde1/ISO-7176-11-1992.pdf).
- 1992 Table 1, **100 kg dummy** make-up: "Trunk" 61 ± 3 kg (9 × 6 kg + 1 × 3 kg plates + 4 kg construction); "Upper legs" 31 ± 3 kg (4 × 6 + 1 × 3 + 4); "Lower legs" 7 ± 1 kg. That is **61% / 31% / 7%**. The 75 kg dummy is 46 / 22 / 7 kg — [same preview, p.2](https://cdn.standards.iteh.ai/samples/13787/3858cfcd54704b898d0085b0863efde1/ISO-7176-11-1992.pdf).
- 1992 geometry for the 100/75/50 kg dummies (from Figs 2–3):
  - seat/"upper legs" block 350 ± 3 mm long, 245 mm wide, 110 ± 3 mm thick; 100 kg seat CoM dimensioned at x = 98 mm, y = 67 mm;
  - back/"trunk" block 460 ± 3 mm tall, 245 mm wide; 100 kg trunk CoM at x = 68 mm, y = 188 mm above the hip pivot (R48 mm pivot);
  - 30 mm closed-cell and 50 mm open-cell foam pads — [same preview, pp.4–5](https://cdn.standards.iteh.ai/samples/13787/3858cfcd54704b898d0085b0863efde1/ISO-7176-11-1992.pdf).

### Inferences
- In the dummy's 61/31/7 split, the "upper legs" block carries the pelvis/buttock mass, so it is not comparable segment-for-segment with anatomical tables. For a 181 kg man, the anatomical trunk + head + arms ≈ 128 kg (71%), thighs ≈ 38 kg (21%), shanks + feet ≈ 15 kg (8%).
- To compare the mannequin's overall CoM with the standard's heavy-dummy CoM, get the 2012 Annex B/C values (175 kg and 200 kg rows, then interpolate to 181 kg). This would be a good acceptance check for the physics model.
- The 1992 dummy body is only 245 mm wide. Even the current dummies are not suitable for estimating LiDAR occlusion by a bariatric occupant.

### Gaps
- I did not obtain the ISO 7176-11:2012 formulae or Annex C values (paywalled). I also did not find an ISO or RESNA "bariatric" dummy specification giving dimensions for heavier occupants.
- I did not check ISO 16840-2 (seat-cushion loading indenters) or RESNA WC-1 for bariatric surrogates.

---

## Mannequin build values

Seated values (cm) for a 180 cm / 181 kg man, measured above a hard, uncompressed seat surface unless noted. Status: M = measured near target; R = regression within data; X = extrapolated beyond ANSUR II (BMI ≤ 43.5); E = estimate. Confidence: **High** ≈ ±2 cm, **Med** ≈ ±3–5 cm, **Low** > ±5 cm or assumption-driven. "A/C" = ANSUR II linear / log-log predictions (section 1); the adopted value is usually their mean or the NHANES-calibrated value.

| Dimension | Value (cm) | Source / derivation | Status | Confidence |
|---|---|---|---|---|
| Sitting height (seat → vertex) | **94.6** | ANSUR A 94.7 / C 94.4 | X (weak BMI effect) | High |
| Eye height, sitting | **83.0** | ANSUR A 83.2 / C 82.9 | X (weak) | High |
| Acromion (shoulder) height, sitting | **65.6** | ANSUR sitting ht − (stature − acromial ht): A 66.3 / C 65.0 | X | Med |
| Elbow rest height (above seat) | **30** | ANSUR A 30.9 / C 29.3; R² 0.12 | X | Low |
| Top of head above floor in Staxi | ≈ 150 (≈ 146–148 with 2–5 cm sinkage) | 55.1 cm seat height + 94.6 | E | Med |
| Head breadth | **16.6** | ANSUR A 16.8 / C 16.4 | X | High |
| Head length (glabella–opisthocranion) | **21.2** | ANSUR A 21.3 / C 21.0 | X | High |
| Head height (vertex–menton) | **≈ 24** | menton–sellion 13.0 + ≈ 11 sellion–vertex | E | Low–Med |
| Tragion – top of head | 13.5 | ANSUR A 13.5 / C 13.4 | X | High |
| Head circumference | 61.5 | ANSUR A 62.2 / C 61.0 | X | Med |
| Vertex → acromion (vertical) | 29 | ANSUR A 28.4 / C 29.5 | X | Med |
| Neck circumference | **53** | ANSUR A 54.4 / C 51.4 | X | Med |
| Neck breadth × depth | **≈ 17.5 × 15.5** | from circumference, elliptical | E | Low |
| Visible neck length (chin → shoulder line) | ≈ 9 | geometric | E | Low |
| Bideltoid (shoulder) breadth | **69** | ANSUR A 70.6 / C 66.9 | X | Med |
| Biacromial breadth | **46.7** | ANSUR A 47.4 / C 46.0 | X | Med |
| Chest breadth (between arms, nipple level) | **36.4** | ANSUR A 37.3 / C 35.5 | X | Med |
| Chest depth | **40.5** | ANSUR A 41.4 / C 39.6 | X | Med |
| Chest circumference | 158 | ANSUR A 162 / C 153.6 | X | Med |
| Torso primitive at chest level (W × D) | ≈ 50 × 40 rounded box (corner r ≈ 12) | perimeter matches chest girth 158; ANSUR chest breadth is a narrower anterior caliper value | E | Med |
| Torso width between arms at shoulder level | ≈ 38 | bideltoid 69 − 2 × upper-arm diameter 15.6 | E | Med |
| Abdomen primitive (W × D, seated) | ≈ 53 × 47 ellipse | waist breadth × abdominal depth sitting; perimeter ≈ 157 ≈ waist girth | E | Med |
| Waist breadth (omphalion) | **52.7** | ANSUR A 53.9 / C 51.4 | X | Med |
| Waist depth (standing) | 44.5 | ANSUR A 45.1 / C 43.9 | X | Med |
| Waist circumference | **160** | NHANES window 156.0 ± 6.8; NHANES regression 160.8; ANSUR A 165 / C 159 | M/R | Med–High |
| **Abdominal depth, sitting** (back → abdomen front) | **47** | ANSUR A 48.3 / C 47.1; ratio 0.29 × 160 = 46.4 | X | Med |
| Abdomen front ahead of backrest plane | **≈ 50** | 47 + 3–5 cm lumbar gap | E | Low |
| Abdomen overhang of thigh length | ≈ proximal 70% (front of knees ≈ 18–20 cm ahead of abdomen) | 50 vs buttock–knee 69 | E | Low |
| Height of max abdominal protrusion above seat | ≈ 20–30 | pannus rests on thighs (thigh top 26.5) | E | Low |
| Supine sagittal abdominal diameter (reference only) | 39–41 | NHANES window 39.7, regression 39.0 | M | High |
| Shoulder circumference | 150 | ANSUR A 153 / C 146 | X | Med |
| **Hip breadth, sitting** (knees together) | **56 (range 53–58)** | ANSUR A 55.6, B 56.3, C 52.6, H 54.9; 0.371 × NHANES hip girth 153–157 = 56.7–58.2 | X (calibrated with M) | Med |
| Excess over 51 cm Staxi seat | **+5 (+2 to +7)** | 56 − 51 | derived | Med |
| Hip breadth, standing | 46.7 | ANSUR A 48.0 / C 45.4 | X | Med |
| Hip (buttock) circumference | **153** | NHANES window 152.9 ± 9.8, regression 156.9; ANSUR A 150.5 / C 142.7 | M/R | Med–High |
| Buttock depth (standing) | 40.4 | ANSUR A 41.3 / C 39.5 | X | Med |
| Hip joint centre forward of buttock/backrest surface | ≈ 22 | buttock–knee − thigh length − knee tissue | E | Low |
| Hip joint centre height above seat | ≈ 10 | typical, plus thicker tissue under the ischia | E | Low |
| **Elbow-to-elbow breadth** (forearm–forearm, sitting) | **86 (83–89)** | ANSUR A 87.9 / C 83.4; ratio 0.544 × 158 = 86 | X | Med |
| Elbow protrusion beyond 68.6 cm chair width | ≈ 8.7 per side | (86 − 68.6) / 2 | derived | Med |
| Buttock–knee length | **68.9** | ANSUR A 69.7 / C 68.0 | X (moderate BMI effect) | High–Med |
| Buttock–popliteal length | **53.5** | ANSUR A 53.9 / C 53.2 | X (weak) | High |
| Knee height, sitting | **58.7** | ANSUR A 59.0 / C 58.4 | X (weak) | High |
| Popliteal height | **41.6** | ANSUR A 41.1 / C 42.1 | X | High–Med |
| Thigh clearance (thigh thickness on seat) | **26.5** | ANSUR A 27.1 / C 25.6; ratio 0.284 × 97 = 27.5 | X | Med |
| Knee-to-knee breadth, natural sitting | **≈ 45–60** (min ≈ 37 knees together) | geometric from thigh girths | E | Low |
| Thigh length, hip → knee joint centre | ≈ 41 | ANSUR standing landmarks 40.5 / 40.9 | X | Med |
| Shank length, knee → ankle joint centre | ≈ 42.2 | ANSUR 42.1 / 42.4 | X | Med–High |
| Thigh circumference, proximal (gluteal furrow) | **97** | ANSUR A 99.6 / C 95.1 | X | Med |
| Thigh circumference, mid-thigh | **80** | NHANES window 79.9 ± 5.2, regression 80.9 | M/R | High |
| Thigh circumference, distal (above knee) | 58.5 | ANSUR A 60.1 / C 56.9 | X | Med |
| Calf circumference (max) | **53.5** | NHANES window 52.5 ± 4.0, regression 53.8; ANSUR A 56.3 / C 53.3 | M/R | High |
| Ankle circumference | 29 | ANSUR A 29.7 / C 28.2 | X | Med |
| Upper arm length, acromion–radiale | **35.0** | ANSUR A 35.1 / C 34.9 | X (weak) | High |
| Upper arm, shoulder → elbow joint centre | ≈ 30 | acromion–radiale minus ≈ 5 cm acromion→joint-centre offset | E | Med |
| Shoulder–elbow length (ANSUR) | 37.3 | no BMI effect | R-like | High |
| Forearm length, radiale–stylion | **27.6** | ANSUR | R-like | High |
| Forearm–hand length | 50.2 | ANSUR A 50.4 / C 50.0 | X (weak) | High |
| Upper arm circumference, relaxed (mid) | **49** | NHANES window 48.9 ± 3.5, regression 49.1 | M/R | High |
| Upper arm girth taper (axilla → above elbow) | ≈ 53 → 40 | E, consistent with 49 mid / ANSUR flexed 54.7 | E | Med |
| Forearm circumference (max, flexed) | **42** | ANSUR A 43.0 / C 40.8 | X | Med |
| Wrist circumference | 21 | ANSUR A 21.4 / C 20.5 | X | Med |
| Hand length | **20.5** | ANSUR A 20.6 / C 20.4 | X (weak) | High |
| Hand breadth | **9.9** | ANSUR A 10.1 / C 9.8 | X | Med |
| Hand thickness | ≈ 3.5–4 | no data | E | Low |
| Foot length | **29.0** | ANSUR A 29.3 / C 28.8 | X (weak) | High |
| Foot breadth | **11.6** | ANSUR A 11.8 / C 11.4 | X | Med |
| Seated whole-body COM (illustrative) | ≈ 28 above seat, ≈ 28–29 forward of backrest plane | segment-weighted, assumed positions | E | Low |

### Segment mass table (181 kg; recommended build values)

COM is given as % of the segment length from the proximal end (superior end for trunk and head). Rg sources: Merrill = DXA frontal-plane value, which excludes cross-section spread; dL = de Leva sagittal / transverse / longitudinal. Inertias are principal values about the COM in kg·m², about the medio-lateral (ML), antero-posterior (AP) and longitudinal axes. "Geom" uses uniform-density primitives with the build dimensions; "dL" is de Leva %SL × segment length.

| Segment | Mass (kg) | % body mass | Segment length used (cm) | COM location | Rg (% SL) | Inertia ML / AP / long (kg·m²) | Basis | Confidence |
|---|---|---|---|---|---|---|---|---|
| Head | 5.6 | 3.1 | vertex–menton ≈ 24 | 59.8% vertex → mid-gonion (dL) ≈ 12 cm below vertex | dL 36.2 / 37.6 / 31.2 | geom ellipsoid 0.029 / 0.024 / 0.020 | Chambers obese head ≈ 5.3 kg + facial fat; dL COM | Med |
| Neck | 2.6 | 1.4 | ≈ 9 | mid-length | – | ≈ cylinder, negligible | Chambers 1.7 kg × (53/43)² | Low |
| **Trunk total** (acromion → hip joint plane, incl. pelvis and buttocks) | **100.7** | **55.6** | 55.6 (acromion height sitting 65.6 − HJC ≈ 10) | **55.8% from acromion** ≈ 31 cm below acromion ≈ 34.5 cm above seat; AP ≈ 21 cm forward of backrest (E) | Merrill 25.7 (extrap.); dL 37.2 / 34.7 / 19.1 | geom (DXA distribution + cross-section) **3.33 / 3.63 / 2.85**; dL 3.75 / 4.31 / 1.14 | Merrill 2019 extrapolation, normalised; volume budget 55.2%; Merrill 2020 extrapolation 56.0% | Med |
| — thorax (to T12/L1) | 35.2 | 19.4 | – | 57.1% of thoracic length (Merrill 2020 MO) | 27.5 | – | trunk × (19.9 / 56.9) | Low–Med |
| — abdomen / lumbar (T12/L1 → iliac crest; includes pannus) | 30.3 | 16.7 | – | 50.8% | 28.0 | – | trunk × (17.1 / 56.9) | Low–Med |
| — pelvis + buttocks (below iliac crest) | 35.2 | 19.4 | – | 35.8% from iliac crest | 23.9 | – | trunk × (19.9 / 56.9) | Low–Med |
| Upper arm (each) | 6.7 | 3.7 | ≈ 30 (joint centres) / 35 (acromion–radiale) | 49.1% from acromion (Merrill MO); 57.7% from shoulder joint centre (dL) | Merrill 25.5; dL 28.5 / 26.9 / 15.8 | geom 0.049 / 0.049 / 0.020; dL 0.044 / 0.049 / 0.015 | Merrill 3.8–3.9%; Matrangola 3.2% of total | Med |
| Forearm (each) | 2.35 | 1.3 | 27.6 | 41.7% from elbow (Merrill MO) | Merrill 26.5; dL 27.6 / 26.5 / 12.1 | geom 0.014 / 0.014 / 0.003; dL 0.013 / 0.014 / 0.003 | Merrill extrapolated 1.2%; Matrangola 1.34% | Med |
| Hand (each) | 0.6 | 0.33 | 20.5 long | 79% wrist → MET3 (dL), ≈ 36% of wrist → fingertip | dL 62.8 / 51.3 / 40.1 (of wrist–MET3) | box 20.5 × 9.9 × 3.5: ≈ 0.0022 / 0.0026 / 0.0005 | de Leva scaled by hand dimensions | Med |
| Thigh (each) | 19.0 | 10.5 | 41 (HJC–KJC) | 45.9% from hip joint centre (Merrill MO) | Merrill 25.2; dL 32.9 / 32.9 / 14.9 | geom **0.278 / 0.278 / 0.151**; dL 0.346 / 0.346 / 0.071 | Merrill MO 10.5%; Chambers 10.4–11.1%; volume 11.5% | Med |
| Shank (each) | 6.0 | 3.3 | 42.2 (KJC–AJC) | 40.5% from knee (Merrill MO) | Merrill 26.2; dL 25.1 / 24.6 / 10.2 | geom 0.081 / 0.081 / 0.016; dL 0.065 / 0.067 / 0.011 | Merrill extrapolated 3.0%; volume 3.8% | Med |
| Foot (each) | 1.4 | 0.77 | 29.0 heel–toe | 44.2% heel → toe (dL) | dL 25.7 / 24.5 / 12.4 | dL 0.0071 / 0.0078 / 0.0018 | de Leva scaled by foot dimensions | Med |
| **Total** | **181.0** | **100** | | | | | | |

Notes for use:
- The segment masses sum exactly to 181 kg: 5.6 + 2.6 + 100.7 + 2 × (6.7 + 2.35 + 0.6 + 19.0 + 6.0 + 1.4). The three trunk sub-segments sum to the trunk total.
- If the mannequin uses one combined "buttocks/pelvis" primitive and a separate "torso with abdomen" primitive, give the pelvis + buttocks primitive ≈ 35 kg and the torso with abdomen ≈ 65.5 kg. Put the abdomen's ≈ 30 kg in the forward-protruding volume, which shifts the trunk COM forward.
- Segment-mass uncertainty: trunk ±5 kg; thighs ±2 kg each; other segments ±15–20%.
