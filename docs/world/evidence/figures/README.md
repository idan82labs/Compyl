# Figures evidence (T35), slice 1 2026-12-05, slice 2 2026-12-06

All produced on this machine (4 CPUs, no GPU) from the commands named in each file. Assets:
`bench/world/figures/fetch_assets.sh` (sha256-pinned, not committed).

| file | what | command |
|---|---|---|
| `t35.md`, `anthropometry.csv` | 200 survey figures: requested vs realised, population spread vs ANSUR II, rig defects, build time, segment masses vs de Leva, deformation at standard poses | `cargo run --release -p forma-world --example figure_t35 -- <dir> 200` |
| `deformation.csv` | every pose × method × figure | same |
| `density.md`, `densities.png` | Catmull–Clark levels 0–3, timing, memory, posed validity | `--example density`, `--example pictures` |
| `walk.md` | no walking claim: the failing walk test and the planner-collapse repro | `cargo test -p forma-world --release --features figure-assets --test figure_walk -- --nocapture`; `cargo run --release -p forma-world --example figure_walk_repro` |
| `blender.md` | bridge round trip; independent checker with positive and negative controls | `bench/world/figures/bridge_roundtrip.py`, `check_blend.py`, `make_controls.py` |
| `clothes.md` | tights and eyes, culling, poke-through per pose | `--example clothes` |
| `tokens.md` | tokens to create and to query a figure (o200k_base, cl100k_base) | `forma-world world/ask` + tiktoken |
| `people.png` | 8 sampled people front/side: engine path tracer (rows 1–2) and Cycles (rows 3–4) | `--example pictures`; `bench/world/figures/cycles_panels.py`; `compose_sheets.py` |
| `poses.png` | standard poses, LBS (top) and DQS (bottom) | `--example pictures` |
| `deformation_population.md`, `.csv` | slice 2: 200 figures × 22 poses, DQS vs contact skinning | `cargo run --release -p forma-figure --example deform_pop -- <dir> 200` |
| `outfits.md` | slice 2: garments on 3 bodies × 4 outfits × 22 poses, mass, poke-through | `--example outfit` |
| `hair.md` | slice 2: 11 styles and beards, strands, time, collisions | `--example hair` |
| `skin.md` | slice 2: skin tones, CIELAB, ITA, subsurface, regions, maps | `--example skin_tones` |
| `faces.md` | slice 2: five face dimensions vs the survey over 200 figures, uniqueness | `--example faces -- 200` |
| `expressions.md` | slice 2: expressions and gaze measured on 20 faces | `--example expressions` |
| `grasp.md` | slice 2: grasps, penetration, contacts | `--example grasp` |
| `blender.md` (slice 2 section) | whole person through `forma-figure/2` and the bridge, poses checked | `forma-figure person …`; `bench/world/figures/person_roundtrip.py` |
| `range.md` | slice 2 D: children vs CDC medians, silhouettes vs survey girths, elderly stance, limb difference, the ratite through the engine | `--example children`, `silhouette`, `elderly`; `forma-figure make "… limb=…"`; `cargo run --release -p forma-world --example figure_creature` |
| `sheet_*.png` | slice 2 picture sheets (engine path tracer, 2×) | `bench/world/figures/render` modes `dressed`, `faces`, `grasp`, `range`; `compose_sheets.py` |

Baseline package for the Blender-agent trials: `bench/world/figures/baseline/briefs.md` (eight
people, variants with and without MPFB) and `bench/world/figures/check_blend.py` (any .blend).
The agent trials themselves are the lead's to run.
| `survey_rows.md`, `survey_rows.csv` | 250 held-out real ANSUR II rows (never fitted): solver residuals, misses, defects | `bench/world/figures/fit_survey.py <ansur> <dir>`; `cargo run --release -p forma-figure --example survey_rows -- <dir>/holdout.stmts <out> 5` |
| `referee_holdout.md` | the verifier's `measure_indep.py` (unchanged) on every 5th held-out row vs the person's own values | `python3 -I bench/world/figures/referee_holdout.py <holdout.json> <out>/xchg <md>` |
| `plausibility.md` | girths vs each held-out person's own; 200 sampled figures' z; extremes grid with refusals | `cargo run --release -p forma-figure --example plausibility -- <dir> <md>` |
| `shape_truth.md` | bideltoid and sitting height vs each held-out person; ratio distributions vs ANSUR II | `cargo run --release -p forma-figure --example shape_truth -- <holdout.stmts> <dir> 200`; `python3 -I bench/world/figures/shape_truth.py` |
| `shape_sheet.md`, `sheet_shape_medians.jpg` | six people per sex at the survey's medians and ±1 SD, with percentiles | `bench/world/figures/shape_sheet.py stmts/table`; render `list` |
| `joint_volume.md`, `joint_volume.csv` | local joint volume, depth, flipped triangles by the verifier's `deform_indep.metrics` (unchanged) | `python3 -I bench/world/figures/joint_volume.py <stmts> <dir> <md>` |
| `shoulder_landmarks.md` | our acromion vs the referee's, with shoulder profiles | (see file) |
| `sheet_extremes_before_after.jpg`, `extremes.tsv` | 5 lightest, 5 heaviest, 5 most extrapolated per sex (held-out rows), before (4ba1b4e) and after | `bench/world/figures/extremes.py`; render `list`; `compose_compare.py beforeafter` |
| `sheet_twelve.jpg`, `comparison_brief.md` | the twelve-person comparison (4 tones × 3 builds, both sexes, 2 ages; A-pose front/side, walk, seated, smile) and the brief for a fresh agent | render `twelve`; `compose_compare.py twelve` |
| `build_time.md` | build time over 100 sampled figures | `figure-verify-dump time <stmts>` |
