# Figures track — independent verification (red team), 2026-12-05

Branch verified: `claude/figures-17965066888974` @ `ad3f650` (round 1) and `cd1ce1e` (round 2). Machine: 4 CPUs, no GPU, load ≤ 0.7
for timings. Scripts: `bench/world/figures/verify/` (own code; the Rust helper only calls the
track's public API to build and export). Data and pictures: `verify/` beside this file.
Tokenizer: tiktoken `o200k_base` (and `cl100k_base`).

## Round 2 — figures @ `cd1ce1e` (merged into this branch), 2026-12-06

Fresh inputs: 60 ANSUR II rows (30 per sex) from the odd-id half the builder does not fit on,
excluding its 250 held-out rows and my 26 round-1 rows (`select_fresh.py`; 6 shape extremes per
sex + random); body shapes of my own (`verify_r2_shapes.jpg`, `joint_extra.py`). Data:
`verify/r2_fresh_rows.csv`, `r2_fresh_summary.txt`, `r2_joint_volume.csv`. New failing tests:
`verify/dump/tests/round2.rs` (3). Round-1 tests: `survey_rows.rs` now passes (2/2);
`planner_collapse.rs` still fails (3/3, planner untouched).

| item | builder's claim | fresh result (median; p05…p95) | verdict |
|---|---|---|---|
| 1a real rows | 0 misses | 60/60 built, 0 refused, 0 defects, max solver residual 0.29 % (mass); my ruler: stature ≤ 0.07 %, hip −0.6…+0.1 %, foot −0.8…−0.5 %, crotch ≤ 0.05 % median (max 3.7 %) | holds (hip now copies my referee's definition — agreement by construction) |
| 1b bideltoid arms-down | −0.7 % W / −3.1 % M | theirs +0.8 % / −2.5 %; **mine** (own DQS, arms vertical) +0.3 % / −2.9 % | holds |
| 1c girths vs person | chest +1.2, waist +2.4, buttock −0.8, thigh +2.2, calf +2.1 % | theirs: +2.6/+0.9, +2.8/+2.3, −1.8/−0.6, +1.2/+0.3, +1.9/+1.5 % (W/M); **mine**: waist at each person's omphalion height +3.3/+2.5 %, thigh +2.6/+1.3 %, calf +1.9/+1.4 %, buttock at max protrusion **−5.0 %** W / −1.2 % M; chest not judged (A-pose arms join the trunk loop near chest height). Tails to ±11–17 % | holds, except female buttock on my ruler |
| 1d refusal > 3 SD | refuses | refuses girth outliers (male 1.95 m 55 kg; hips 0.50 m on 1.60 m woman) but **builds stated lengths/breadths 4–6 SD out**: legs 0.95 m on 1.75 m man (no warning), feet 0.30 m on 1.65 m woman, shoulders 0.52 m on 1.60 m man (WARN only) | partly (failing test) |
| 2 shoulder ruling | see below | | builder's landmark; mesh shoulder ~2 cm too high (failing test) |
| 3 sitting height | +4–5 %, unexplained | theirs +3.5/+3.8 %, mine +3.4/+4.0 %; real people sit at stature − crotch + 1.7/1.4 cm, the mesh at + 4.5/4.7 cm; stature − crotch + 1 cm predicts the person within −0.8/−0.4 % | **measure artefact** (≈ 3 cm of uncompressed seat tissue), not a long trunk |
| 4 joint volume (contact path, my 3 bodies) | knee, hip, wrist ±10 %; elbow 140 +13 %, shoulder 100 +22 % | elbow 140 +6.5…+9.4 %, elbow 105 −2…−7 %, knee/hip/wrist/spine/ankle within ±10 %; **shoulder 100 +34 %, 50 +18 %** (1.55 m 86 kg woman); flipped up to 46 (knee 140), 41 (hip 110), 36 (elbow 140); new poses: spine twist ≈ 0 %, ankle ≤ 0.7 %, neck 60° 12–26 flipped, **index finger 90°: −13…−18 % and 115–182 flipped vs 3–5 with plain DQS** | confirmed; the contact pass *adds* inversions (failing test) |
| 5 visual | own read | see below | not yet people |

**Shoulder ruling.** ANSUR's acromion is the palpated bony lateral tip of the acromion, marked on
the skin, measured arms hanging. My 30°-normal point is a slope rule, not that landmark; on the
rounded female shoulder it is ill-defined and drifts onto the deltoid — the builder is right,
and my women's +10 % is withdrawn as evidence of a wrong breadth. The builder's point is the
better reading but is still a construct. Third measurement, independent of both: the survey's
own acromion point (x = biacromial/2, z = acromial height). The skin there is **+2.4 cm
(women, +0.4…+4.4) and +1.9 cm (men, −0.4…+4.5) above the person's acromion**; equivalently the
skin reaches the person's acromial height +12 % / +9 % wider. The mesh shoulder top is about
2 cm too high/square in both sexes — a shape the solver never sees; part may be the A-pose
(raised arms lift the girdle), not quantified.

**What makes a viewer reject them** (sheet_twelve, extremes, my renders): clothes are painted
on — T-shirts show nipples on men and women, sleeves follow deltoid and biceps ("muscle
suit"), trousers inflate into pillows with knee bulges, hems ragged, shoes are toe-socks; hair
reads as straw, brooms and wire with a bald parting stripe; one flat face with swollen lips, a
long nose and small eyes, men and women alike (male rows read female); waxy uniform skin;
heavy thighs show a horizontal ledge above the knee; an 85-year-old has a young body; hands
open and stiff while walking. Fixed: heavy women are no longer "hulks".

**Recommendation: merge with conditions** — round-1 conditions on rows, bideltoid, girths and
eyes are met; open: refuse stated lengths/breadths beyond 3 SD, lower the shoulder top (or
show it is the A-pose), fix contact-pass inversions (fingers, knee, hip) and shoulder
abduction volume, keep sitting height out of claims or model seat compression, and no walking
claim until the COM QP is fixed.

## Round 1 final report (figures @ `ad3f650`, ≤ 500 words)

| # | reproduced | my independent number | verdict |
|---|---|---|---|
| 1 anthropometry | T35 tables bit-identical | stature, crotch, foot, volume agree (≤ 0.04 %, 0.04 %, 0.8 %, 0.14 %); hip breadth +2.9 % median, max +8.3 %; biacromial is a joint construct, skin landmarks −22…+37 %; **26 real ANSUR rows: 3 over gate on their own ruler** (+8.5 %, −3.2 %, −3.6 %) | by construction only |
| 2 rig, 0 defects | 0 / 226 | weights, order, limits, L/R length ≤ 0.04 %, roll ≤ 0.07° clean; body joints ≥ 7.6 mm deep; 12–18 face bones outside skin (excluded by design); 9–42 inverted triangles at ≥ 105° | holds (body) |
| 3 deformation | CSV identical | twist (true area) ≥ 0.928; **local** joint volume −21…−24 % (elbow/knee 140°), +26…+28 % (hip, shoulder); depth 23–26 mm at 140° | twist holds; volume claim does not; failure confirmed |
| 4 tokens | 19 + 40, 295 | 66 figures: 277–291 | holds |
| 5 Blender | ≤ 6.6e-8 m | **posed** Blender vs engine DQS ≤ 1.6e-6 m (3 bodies × 3 poses) | holds, posed too |
| 6 density/time | 103–106 / 495–525 ms; build median 81, p95 159, max 254 ms | "99.6 MB" is array bytes, peak RSS 432 MB | holds (2/200 > 200 ms) |
| 7 determinism | release×2 = debug | — | holds |

**8 Planner: the planner is at fault; the rig is valid** (metres, Z up, rest on heads). A 1 nm rigid move, ±0.5 kg, or 3 m vs 6 m flips the same rig between walking
(pelvis 0.885 of rest) and collapse (0.028). Instrumented copy: the COM QP
(`motion/loco/mod.rs`) accepts an IPM result whose COM starts 206 m from its anchor; the next
pass gets g + z̈ < 0, i.e. negative ω² (`hzk` down to −8.4), and the pelvis-height QP
collapses. When it "works", ADMM stops at its 8,000-iteration cap.
Minimal rig: `bench/world/figures/verify/planner_collapse_rig.json` (22 bones), 3 failing
tests in `verify/dump/tests/planner_collapse.rs`.

**9 Visual**: bald, eyeless (orange empty sockets), generic face, no brows or nails, blob toes,
plastic skin. Heavy women extrapolated on weight+girth become deformed
"hulks" (trapezius hump, balloon calves); a 1.41 m / 43 kg woman looks stocky and male. Men and
mid-range women pass as mannequins. Elbow/knee 140° pinch and interpenetrate; hip 110°
drives the thigh into the belly.

**10 Honesty**: no `unsafe`, skipped tests, fixture special-cases or bridge exec/eval. But T35 targets are draws from their own regression (independent residuals, all age
30), so "spread matches ANSUR" is by construction; `figure_build.rs` asserts their own residual;
digits are moved to 1.5 mm and checked at 1 mm; the volume gate divides by whole segments; the
`ask` bideltoid is A-pose, ~10 cm too wide (failing test `survey_rows.rs`).

**Recommendation: merge with conditions**: restate claim 1 and add the survey-row test; flag or
refuse female weight/girth extrapolation; measure bideltoid arms-down; report local joint
volume; ship eyes by default; claim no walking until the COM QP is fixed.

## Details

### 1. Anthropometry
- Reproduction: `t35` example regenerated `anthropometry.csv` and `deformation.csv` identical in
  every column except `build_ms`.
- Targets: `spec.rs` regressions refit from the public files to all printed digits
  (`select_survey.py`), but T35 samples residuals independently (real residual correlation up to
  +0.44, crotch–arm) and every figure is age 30. 156/200 use extrapolation; the largest
  excursion is 0.30 beyond the slider range (at the bound).
- My ruler (`measure_indep.py`, ANSUR-text landmarks) on 24 T35 figures (5 most extrapolated,
  extremes, random) + 26 real rows: `verify/anthro_compare.txt`, `anthro_indep.csv`. The
  shoulder landmark is definition-sensitive (45° corner vs 30° tangent differ by ~17 %); that
  is the point — the track's 0.02 % is the optimiser's residual on its own construct.
- Untargeted dimensions vs the real person (26 rows): track's chest girth +9 % median (max
  +23 %), waist −4 % (−18…+6 %), radiale–stylion −14 %. My chest ruler mislocates the bust on
  heavy bodies, so no verdict on chest beyond the track's own bias.
- Mass = Σ segment voxels × Dempster density scaled to the divergence volume − lung gas;
  nothing is scaled to the requested mass. Implied density 984–1027 kg/m³; my voxel volume ×
  that density reproduces their mass within 0.14 %. The 0.19 % is a volume residual under a
  fixed density model.

### 2–3. Rig and deformation
`rig_check.py` → `verify/rig_checks.csv`; `deform_indep.py` → `verify/deformation_indep.csv`.
My angles are rotations from rest (theirs are anatomical), metrics are local (fan volume within
0.6 bone lengths of the joint), twist uses the true loop area (theirs a convex hull).

### 5. Blender
`blender_pose.py` poses the bridge's own `.blend`; `verify/blender_posed.jsonl`. Blender vs
engine LBS differs 1–2 cm, confirming Blender runs DQS (preserve volume) as the bridge sets.

### 6. Timing
`verify/build_times.txt` (200 T35 statements, one process, assets loaded once, 0.5 s).

### Pictures
`verify/verify_people.jpg` (8 survey people × front/side/¾), `verify_extrapolated.jpg` (5
most extrapolated), `verify_poses.jpg` (tall male, 4 poses, Blender DQS),
`verify_closeups.jpg` (faces, hands, feet). Cycles CPU, 32 spp, denoised, 820×1100 per view.

### Untested
Stairs scenario of claim 8 beyond reading the track's table; Cycles renders of the track's
clothes/eyes example; GPU paths (no GPU).
