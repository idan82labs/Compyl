# Figures track — independent verification (red team), 2026-12-05

Branch verified: `claude/figures-17965066888974` @ `ad3f650`. Machine: 4 CPUs, no GPU, load ≤ 0.7
for timings. Scripts: `bench/world/figures/verify/` (own code; the Rust helper only calls the
track's public API to build and export). Data and pictures: `verify/` beside this file.
Tokenizer: tiktoken `o200k_base` (and `cl100k_base`).

## Final report (≤ 500 words)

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
