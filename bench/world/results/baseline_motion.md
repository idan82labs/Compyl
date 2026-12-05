# Baseline motion results (B0 / B1) — World-Bench T4

Generated 2026-12-05T16:08:31Z by `run_baselines.py`. Verifier `verify_blend.py` (wb-verifier 1.0). Every number below is measured from Blender-evaluated data of the saved `.blend`; nothing is predicted.

**Verdict rule (stated before results):** each metric is PASS/WARN/FAIL against the thresholds in `README.md`. A run's *verdict* is FAIL if any applicable metric FAILs, else WARN if any WARNs, else PASS. The *key verdict* applies the same rule to the R3 §6 key metrics of the scenario plus M13 (task). `score_r3` = product over applicable metrics of 1 / 0.9 / 0.5 for PASS / WARN / FAIL.

Cell format: `P|W|F value` (value in the metric's unit, see README). `*` marks a key metric. `-` = not applicable.

## 1. Scenario × verdict (rig a = Mixamo-style adult, seed 0)

| scenario | B0 key | B0 overall | B1 key | B1 overall | key metrics failing (B0 / B1) |
|---|---|---|---|---|---|
| S1_flat_walk | FAIL | FAIL | FAIL | FAIL | M1 / M1 |
| S2_turns | FAIL | FAIL | FAIL | FAIL | M1 / M1 |
| S3_stairs_up | FAIL | FAIL | FAIL | FAIL | M2, M5, M13 / M2, M5 |
| S4_stairs_down | FAIL | FAIL | FAIL | FAIL | M2, M3, M5, M13 / M2, M5, M8 |
| S5_step_over | FAIL | FAIL | FAIL | FAIL | M2 / M2 |
| S6_sit_stand | FAIL | FAIL | FAIL | FAIL | M2, M3, M5 / M2, M3, M5 |
| S7_reach_cup | FAIL | FAIL | FAIL | FAIL | M13, M5 / M13, M5 |
| S8_jump_down | FAIL | FAIL | FAIL | FAIL | M4, M3 / M4, M3 |
| S9_push_crate | FAIL | FAIL | FAIL | FAIL | M5, M15, M1 / M5, M15, M1 |
| S10_lunar_walk | FAIL | FAIL | FAIL | FAIL | M7u, M14 / M7u, M14 |
| S11_carry_box | FAIL | FAIL | FAIL | FAIL | M5, M13, M15 / M5, M13, M15 |
| S12_jump_up_earth | FAIL | FAIL | FAIL | FAIL | M4 / M4 |
| S12_jump_up_moon | FAIL | FAIL | FAIL | FAIL | M4, M8 / M4, M8 |

B0 key verdict FAIL in **13 / 13** scenarios.

## 2. Per-metric matrix (rig a, seed 0)

| run | M1 | M2 | M3 | M4 | M5 | M7u | M8 | M11 | M13 | M14 | M15 | score |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S1_flat_walk B0 | F 0.411* | F 0.0354 | P 0 | - | F -3.27 | P 0.498 | P 1.55* | F 4.08 | P 0.012 | P 0.177* | - | 0.0625 |
| S1_flat_walk B1 | F 0.411* | F 0.0354 | P 0 | - | F -3.28 | P 0.498 | P 1.55* | F 4.08 | P 0.012 | P 0.177* | - | 0.0625 |
| S2_turns B0 | F 0.379* | F 0.0354 | P 0 | - | F -3.27 | P 0.498 | P 1.55 | F 4.08 | P 0.012* | P 0.177 | - | 0.0625 |
| S2_turns B1 | F 0.379* | F 0.0354 | P 0 | - | F -3.28 | P 0.498 | P 1.55 | F 4.08 | P 0.012* | P 0.177 | - | 0.0625 |
| S3_stairs_up B0 | F 1.12 | F 0.425* | P 0* | - | F -3.25* | P 0.5 | P 1.57 | F 8.02 | F 0.012* | P 0.155 | - | 0.0312 |
| S3_stairs_up B1 | F 0.392 | F 0.119* | P 0* | - | F -3.27* | F -4.64 | F 6.66 | F 63.7 | P 0.012* | P 0.155 | - | 0.0156 |
| S4_stairs_down B0 | F 0.356 | F 0.0357* | F 0.85* | F 1.83 | F -3.25* | P 0.5 | P 1.47* | F 8.02 | F 0.012 | P 0.155 | - | 0.0078 |
| S4_stairs_down B1 | F 0.392 | F 0.0357* | P 0* | - | F -3.29* | F -4.78 | F 6.11* | F 23.8 | P 0.012 | P 0.155 | - | 0.0156 |
| S5_step_over B0 | F 0.411 | F 0.0876* | P 0 | - | F -3.27 | P 0.498 | P 1.55 | F 4.08 | P 0.012* | P 0.177 | - | 0.0625 |
| S5_step_over B1 | F 0.411 | F 0.0864* | P 0 | - | F -3.28 | F -0.408 | P 1.6 | F 25.4 | P 0.012* | P 0.177 | - | 0.0312 |
| S6_sit_stand B0 | F 0.0938 | F 0.0707* | F 0.0381* | F 1.06 | F -0.233* | P 0.792 | P 1.04 | P 0.08 | W 0.03* | P 0.018 | - | 0.0281 |
| S6_sit_stand B1 | F 0.0938 | F 0.0706* | F 0.0381* | F 1.06 | F -0.233* | P 0.792 | P 1.04 | P 0.16 | P 0.03* | P 0.018 | - | 0.0312 |
| S7_reach_cup B0 | F 0.419 | F 0.0354 | P 0 | - | F -3.27* | P 0.498 | P 1.55 | F 4.07 | F 0.222* | P 0.127 | P 0 | 0.0312 |
| S7_reach_cup B1 | F 0.419 | F 0.0354 | P 0 | - | F -3.28* | P 0.366 | W 1.92 | F 8.23 | F 0.222* | P 0.127 | P 0 | 0.0281 |
| S8_jump_down B0 | F 0.0675 | F 0.0775 | F 0.46* | F 3.97* | F -0.299 | F -0.108 | P 3.21* | F 1.32 | P 0 | P 0.118 | - | 0.0078 |
| S8_jump_down B1 | F 0.0675 | F 0.0775 | F 0.46* | F 3.97* | F -0.312 | F -0.107 | P 3.21* | F 1.32 | P 0 | P 0.118 | - | 0.0078 |
| S9_push_crate B0 | F 0.514* | F 0.0304 | P 0 | - | F -1.17* | F -0.61 | W 2.46 | F 9.58 | P 0.02 | P 0.051 | F 1* | 0.0141 |
| S9_push_crate B1 | F 0.514* | F 0.0304 | P 0 | - | F -1.15* | F -0.61 | W 2.46 | F 9.58 | P 0.02 | P 0.051 | F 1* | 0.0141 |
| S10_lunar_walk B0 | F 0.411 | F 0.0354 | P 0 | -* | F -1.41 | F -2.04* | W 4.33 | F 4.08 | P 0.012 | F 1.07* | - | 0.0141 |
| S10_lunar_walk B1 | F 0.411 | F 0.0354 | P 0 | -* | F -1.42 | F -2.04* | W 4.33 | F 4.08 | P 0.012 | F 1.07* | - | 0.0141 |
| S11_carry_box B0 | F 0.682 | F 0.213 | P 0 | - | F -1.82* | F -0.0169 | W 2.27 | F 13.7 | F 0.15* | P 0.144 | F 3* | 0.007 |
| S11_carry_box B1 | F 0.35 | F 0.196 | P 0 | - | F -1.79* | F -1.12 | W 2.27 | F 65 | F 0.15* | P 0.144 | F 3* | 0.007 |
| S12_jump_up_earth B0 | F 0.0674 | F 0.0775 | F 0.461 | F 2.7* | F -0.299 | F -0.202 | W 2.76* | F 1.32 | P 0 | P 0.146* | - | 0.007 |
| S12_jump_up_earth B1 | F 0.0674 | F 0.0775 | F 0.461 | F 2.7* | F -0.312 | F -0.201 | W 2.76* | F 1.32 | P 0 | P 0.146* | - | 0.007 |
| S12_jump_up_moon B0 | F 0.0674 | F 0.0775 | F 0.461 | F 20.2* | F -0.237 | F -6.28 | F 11.6* | F 1.32 | P 0 | P 0.884* | - | 0.0039 |
| S12_jump_up_moon B1 | F 0.0674 | F 0.0775 | F 0.461 | F 20.2* | F -0.24 | F -6.27 | F 11.6* | F 1.32 | P 0 | P 0.884* | - | 0.0039 |

## 3. R3 §6 predictions vs measurement

| scenario | R3 predicted (B0 -> B1) | measured key metrics B0 / B1 | assessment |
|---|---|---|---|
| S1_flat_walk | B0 skate ~4.5 mm/frame, ~7 cm drift per contact at 10% stride mismatch -> M1 FAIL; B1 the same | M1 F 0.411, M8 P 1.55, M14 P 0.177, M13 P 0.012 / M1 F 0.411, M8 P 1.55, M14 P 0.177, M13 P 0.012 | **confirmed**: steady-state drift per contact matches the R3 estimate (see controls); the max drift and the WARN on M8 come from the abrupt start/stop cross-fades, which R3 did not model |
| S2_turns | B0 feet pivot-slide 10-20 cm on turns -> M1 FAIL (M12/M16 not implemented here) | M1 F 0.379, M13 P 0.012 / M1 F 0.379, M13 P 0.012 | **confirmed**: the worst contact phase is the 180 deg in-place turn (feet planted while the root yaws), far beyond R3's 10-20 cm because the feet rotate with the pelvis through the whole turn |
| S3_stairs_up | B0 penetration ramps to ~0.85 m (root at z=0) -> M2 FAIL; B1 penetration fixed, stretched legs / pops | M2 F 0.425, M3 P 0, M5 F -3.25, M13 F 0.012 / M2 F 0.119, M3 P 0, M5 F -3.27, M13 P 0.012 | **partly wrong**: B0 as predicted (M2 reports escape depth to the nearest face, which saturates below the 0.85 m height deficit). B1 does NOT fix penetration: foot IK traces only the ankle, so toes clip the risers; the capsule's stepped pelvis adds GRF/pop failures |
| S4_stairs_down | as S3 (B0 floats on descent); B1 ZMP behind the heels on descent | M2 F 0.0357, M3 F 0.85, M5 F -3.25, M8 P 1.47, M13 F 0.012 / M2 F 0.0357, M3 P 0, M5 F -3.29, M8 F 6.11, M13 P 0.012 | **confirmed**: B0 floats at the landing height for the whole descent; B1 replaces float with stepped-capsule GRF spikes |
| S5_step_over | B0/B1 swing foot passes through the log (depth ~ log height) -> M2 FAIL | M2 F 0.0876, M13 P 0.012 / M2 F 0.0864, M13 P 0.012 | **confirmed**: swing foot passes through the log; B1 does not change it (the swing foot is not traced) |
| S6_sit_stand | B0 thigh-seat penetration 2-8 cm or float; ZMP behind heels before seat contact -> M5 FAIL | M2 F 0.0707, M3 F 0.0381, M5 F -0.233, M13 W 0.03 / M2 F 0.0706, M3 F 0.0381, M5 F -0.233, M13 P 0.03 | **confirmed**: pelvis eased above the seat with feet off the floor (float), feet through the floor during the descent, ZMP outside |
| S7_reach_cup | B0 hand short of the cup -> M13 FAIL (or arm hyperextension); ZMP | M13 F 0.222, M5 F -3.27 / M13 F 0.222, M5 F -3.28 | **confirmed**: hand stops short of the cup |
| S8_jump_down | B0 eased arc -> M4 residual 30-100% BW FAIL; stiff landing -> implied peak GRF > 8 BW FAIL | M4 F 3.97, M8 P 3.21, M3 F 0.46, M13 P 0 / M4 F 3.97, M8 P 3.21, M3 F 0.46, M13 P 0 | **partly wrong**: M4 confirmed (far above R3's 30-100% because the ease-out stops the body in mid-air); the >8 BW landing GRF is NOT seen: the ease-in at the landing key brings the body to rest before touchdown, so there is no impact to measure |
| S9_push_crate | B0 no lean -> ZMP moves ~0.22 m behind stance -> M5 FAIL; feet skate; (b) 300 kg not animated-checked | M5 F -1.17, M15 F 1, M1 F 0.514, M13 P 0.02 / M5 F -1.15, M15 F 1, M1 F 0.514, M13 P 0.02 | **confirmed**: ZMP and skate fail; the crate also moves without hand contact (lockstep rule) |
| S10_lunar_walk | B0 Earth cycle on the Moon: ground must pull mid-stance (M7u FAIL); Fr ~1.2 > 1 (M14 FAIL) | M4 -, M7u F -2.04, M14 F 1.07, M13 P 0.012 / M4 -, M7u F -2.04, M14 F 1.07, M13 P 0.012 | **confirmed**: unilaterality and Froude fail on the Moon as predicted (measured Fr from the realised speed, below R3's 1.2 because of the start/stop) |
| S11_carry_box | B0 no counter-lean: combined CoM ~4 cm forward, ZMP margin shrinks (WARN); placement teleport/float (M15) | M5 F -1.82, M13 F 0.15, M15 F 3 / M5 F -1.79, M13 F 0.15, M15 F 3 | **worse than predicted**: ZMP FAILs (R3 said WARN) and the box is released 25 cm above the table (float), with the knees driven into the stand while grabbing |
| S12_jump_up_earth | B0 eased curve: ballistic FAIL | M4 F 2.7, M8 W 2.76, M14 P 0.146, M13 P 0 / M4 F 2.7, M8 W 2.76, M14 P 0.146, M13 P 0 | **confirmed**: eased curve fails the ballistic check |
| S12_jump_up_moon | B0 same curve as Earth: ballistic FAIL; flight time wrong by ~2.5x | M4 F 20.2, M8 F 11.6, M14 P 0.884, M13 P 0 / M4 F 20.2, M8 F 11.6, M14 P 0.884, M13 P 0 | **confirmed**: identical curve to Earth; the residual is ~7x larger in BW units, landing GRF explodes because BW is 1/6 |

## 4. Verifier controls (not baselines)

* **HOLD** — the character stands still in the idle pose for 3 s. Physically trivial: every physical metric must PASS and only M13 (task) may fail.
* **CLIP** — the canned walk at its own natural speed for a whole number of cycles (no stride/speed mismatch). Separates what the canned clip itself scores from what B0's rules add.

| run | M1 | M2 | M3 | M4 | M5 | M7u | M8 | M11 | M13 | M14 | M15 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| S10_lunar_walk CLIP | F 0.362 | F 0.0358 | P 0 | - | F -1.41 | F -2.07 | W 4.43 | F 2.99 | W 0.406 | F 1.01 | - |
| S1_flat_walk CLIP | F 0.362 | F 0.0358 | P 0 | - | F -3.18 | P 0.493 | P 1.57 | F 2.99 | W 0.406 | P 0.166 | - |
| S10_lunar_walk HOLD | P 0 | P 0 | P 0 | - | P 0.0678 | P 1 | P 1 | P 0 | F 6 | - | - |
| S11_carry_box HOLD | P 0 | P 0 | P 0 | - | P 0.0678 | P 1 | P 1 | P 0 | F 4 | - | P 0 |
| S12_jump_up_earth HOLD | P 0 | P 0 | P 0 | - | P 0.0678 | P 1 | P 1 | P 0 | F 1 | - | - |
| S12_jump_up_moon HOLD | P 0 | P 0 | P 0 | - | P 0.0678 | P 1 | P 1 | P 0 | F 1 | - | - |
| S1_flat_walk HOLD | P 0 | P 0 | P 0 | - | P 0.0678 | P 1 | P 1 | P 0 | F 6 | - | - |
| S2_turns HOLD | P 0 | P 0 | P 0 | - | P 0.0678 | P 1 | P 1 | P 0 | F 4.24 | - | - |
| S3_stairs_up HOLD | P 0 | P 0 | P 0 | - | P 0.0678 | P 1 | P 1 | P 0 | F 2.92 | - | - |
| S4_stairs_down HOLD | P 0 | P 0 | P 0 | - | P 0.0678 | P 1 | P 1 | P 0 | F 2.92 | - | - |
| S5_step_over HOLD | P 0 | P 0 | P 0 | - | P 0.0678 | P 1 | P 1 | P 0 | F 6 | - | - |
| S6_sit_stand HOLD | P 0 | P 0 | P 0 | - | P 0.0678 | P 1 | P 1 | P 0 | F | - | - |
| S7_reach_cup HOLD | P 0 | P 0 | P 0 | - | P 0.0678 | P 1 | P 1 | P 0 | F 2.14 | - | P 0 |
| S8_jump_down HOLD | P 0 | P 0 | P 0 | - | P 0.0678 | P 1 | P 1 | P 0 | F 0.9 | - | - |
| S9_push_crate HOLD | P 0 | P 0 | P 0 | - | P 0.0678 | P 1 | P 1 | P 0 | F 1 | - | P 0 |

HOLD passes every physical metric in every scene: **yes**.

Steady-state walking (frames 25–120 of S1, contact phases fully inside the window):

| run | median drift per contact | p90 | max | ZMP margin median | frames ZMP < −2 cm |
|---|---|---|---|---|---|
| S1 CLIP | 0.0 cm | 0.9 cm | 1.0 cm | +1.2 cm | 29% |
| S1 B0 | 5.0 cm | 5.4 cm | 5.4 cm | +1.8 cm | 32% |
| S1 B1 | 5.0 cm | 5.4 cm | 5.4 cm | +1.8 cm | 32% |

Reading: with no mismatch the canned clip plants its feet (CLIP drift ≈ 0–1 cm), so B0's per-contact drift is the stride/speed mismatch R3 predicted. The clip itself, however, does not keep the ZMP inside the support polygon for a large share of steady walking frames: **M5 on walking scenarios is not diagnostic of B0 vs B1** with this clip, and the M5 FAILs on walks must not be credited to B0's rules alone.

## 5. Rig styles (S1 / S3 / S6 / S8, seed 0)

| scenario | rig | mode | role source | role map vs truth | key verdict | M1 | M2 | M3 | M4 | M5 | M7u | M8 | M11 | M13 | M14 | M15 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S1_flat_walk | generic | B0 | topology | 21/21 | FAIL | F | F | P | - | F | P | P | F | P | P | - |
| S1_flat_walk | generic | B1 | topology | 21/21 | FAIL | F | F | P | - | F | P | P | F | P | P | - |
| S1_flat_walk | mixamo_child | B0 | names | 21/21 | FAIL | F | F | P | - | F | P | P | F | P | P | - |
| S1_flat_walk | mixamo_child | B1 | names | 21/21 | FAIL | F | F | P | - | F | P | P | F | P | P | - |
| S1_flat_walk | rigify | B0 | rigify | FK controls (20 roles; truth lists DEF bones) | FAIL | F | F | P | - | F | P | P | F | P | P | - |
| S1_flat_walk | rigify | B0DEF | rigify | 21/21 | FAIL | P | P | P | - | P | P | P | P | F | - | - |
| S1_flat_walk | rigify | B1 | rigify | FK controls (20 roles; truth lists DEF bones) | FAIL | F | F | P | - | F | P | P | F | P | P | - |
| S1_flat_walk | unreal | B0 | names | 21/21 | FAIL | F | F | P | - | F | P | P | F | P | P | - |
| S1_flat_walk | unreal | B1 | names | 21/21 | FAIL | F | F | P | - | F | P | P | F | P | P | - |
| S3_stairs_up | generic | B0 | topology | 21/21 | FAIL | F | F | P | - | F | P | P | F | F | P | - |
| S3_stairs_up | generic | B1 | topology | 21/21 | FAIL | F | F | P | - | F | F | F | F | P | P | - |
| S3_stairs_up | mixamo_child | B0 | names | 21/21 | FAIL | F | F | P | - | F | P | P | F | F | P | - |
| S3_stairs_up | mixamo_child | B1 | names | 21/21 | FAIL | F | F | P | - | F | F | W | F | P | P | - |
| S3_stairs_up | rigify | B0 | rigify | FK controls (20 roles; truth lists DEF bones) | FAIL | F | F | P | - | F | P | P | F | F | P | - |
| S3_stairs_up | rigify | B0DEF | rigify | 21/21 | FAIL | P | P | P | - | P | P | P | P | F | - | - |
| S3_stairs_up | rigify | B1 | rigify | FK controls (20 roles; truth lists DEF bones) | FAIL | F | F | P | - | F | F | F | F | P | P | - |
| S3_stairs_up | unreal | B0 | names | 21/21 | FAIL | F | F | P | - | F | P | P | F | F | P | - |
| S3_stairs_up | unreal | B1 | names | 21/21 | FAIL | F | F | P | - | F | F | F | F | P | P | - |
| S6_sit_stand | generic | B0 | topology | 21/21 | FAIL | F | F | F | F | F | P | P | P | P | P | - |
| S6_sit_stand | generic | B1 | topology | 21/21 | FAIL | F | F | F | F | F | P | P | P | P | P | - |
| S6_sit_stand | mixamo_child | B0 | names | 21/21 | FAIL | P | P | F | F | P | P | P | P | W | P | - |
| S6_sit_stand | mixamo_child | B1 | names | 21/21 | FAIL | P | P | F | F | P | P | P | P | W | P | - |
| S6_sit_stand | rigify | B0 | rigify | FK controls (20 roles; truth lists DEF bones) | FAIL | F | F | F | F | F | P | P | P | P | P | - |
| S6_sit_stand | rigify | B0DEF | rigify | 21/21 | FAIL | P | P | P | - | P | P | P | P | F | - | - |
| S6_sit_stand | rigify | B1 | rigify | FK controls (20 roles; truth lists DEF bones) | FAIL | F | F | F | F | F | P | P | P | P | P | - |
| S6_sit_stand | unreal | B0 | names | 21/21 | FAIL | F | F | F | F | F | P | P | P | W | P | - |
| S6_sit_stand | unreal | B1 | names | 21/21 | FAIL | F | F | F | F | F | P | P | P | P | P | - |
| S8_jump_down | generic | B0 | topology | 21/21 | FAIL | F | F | F | F | F | F | P | F | P | P | - |
| S8_jump_down | generic | B1 | topology | 21/21 | FAIL | F | F | F | F | F | F | P | F | P | P | - |
| S8_jump_down | mixamo_child | B0 | names | 21/21 | FAIL | F | F | F | F | F | P | P | F | P | P | - |
| S8_jump_down | mixamo_child | B1 | names | 21/21 | FAIL | F | F | F | F | F | P | P | F | P | P | - |
| S8_jump_down | rigify | B0 | rigify | FK controls (20 roles; truth lists DEF bones) | FAIL | F | F | F | F | F | F | P | F | P | P | - |
| S8_jump_down | rigify | B0DEF | rigify | 21/21 | FAIL | P | P | P | - | P | P | P | P | F | - | - |
| S8_jump_down | rigify | B1 | rigify | FK controls (20 roles; truth lists DEF bones) | FAIL | F | F | F | F | F | F | P | F | P | P | - |
| S8_jump_down | unreal | B0 | names | 21/21 | FAIL | F | F | F | F | F | F | P | F | P | P | - |
| S8_jump_down | unreal | B1 | names | 21/21 | FAIL | F | F | F | F | F | F | P | F | P | P | - |

B0DEF = Rigify keys written straight onto DEF bones (R3 §9.10): the rig's constraints override them, the body never moves, every physical metric passes and only M13 catches it.

## 6. Seed robustness (rig a, seeds 1, 2 vs 0)

| scenario | mode | seed 0 | seed 1 | seed 2 | metric verdicts identical to seed 0 |
|---|---|---|---|---|---|
| S1_flat_walk | B0 | FAIL | FAIL | FAIL | 2/2 |
| S1_flat_walk | B1 | FAIL | FAIL | FAIL | 2/2 |
| S2_turns | B0 | FAIL | FAIL | FAIL | 2/2 |
| S2_turns | B1 | FAIL | FAIL | FAIL | 2/2 |
| S3_stairs_up | B0 | FAIL | FAIL | FAIL | 2/2 |
| S3_stairs_up | B1 | FAIL | FAIL | FAIL | 1/2 |
| S4_stairs_down | B0 | FAIL | FAIL | FAIL | 2/2 |
| S4_stairs_down | B1 | FAIL | FAIL | FAIL | 0/2 |
| S5_step_over | B0 | FAIL | FAIL | FAIL | 2/2 |
| S5_step_over | B1 | FAIL | FAIL | FAIL | 0/2 |
| S6_sit_stand | B0 | FAIL | FAIL | FAIL | 0/2 |
| S6_sit_stand | B1 | FAIL | FAIL | FAIL | 2/2 |
| S7_reach_cup | B0 | FAIL | FAIL | FAIL | 2/2 |
| S7_reach_cup | B1 | FAIL | FAIL | FAIL | 2/2 |
| S8_jump_down | B0 | FAIL | FAIL | FAIL | 2/2 |
| S8_jump_down | B1 | FAIL | FAIL | FAIL | 2/2 |
| S9_push_crate | B0 | FAIL | FAIL | FAIL | 2/2 |
| S9_push_crate | B1 | FAIL | FAIL | FAIL | 2/2 |
| S10_lunar_walk | B0 | FAIL | FAIL | FAIL | 2/2 |
| S10_lunar_walk | B1 | FAIL | FAIL | FAIL | 2/2 |
| S11_carry_box | B0 | FAIL | FAIL | FAIL | 2/2 |
| S11_carry_box | B1 | FAIL | FAIL | FAIL | 2/2 |
| S12_jump_up_earth | B0 | FAIL | FAIL | FAIL | 2/2 |
| S12_jump_up_earth | B1 | FAIL | FAIL | FAIL | 2/2 |
| S12_jump_up_moon | B0 | FAIL | FAIL | FAIL | 2/2 |
| S12_jump_up_moon | B1 | FAIL | FAIL | FAIL | 2/2 |

Identical per-metric verdict vectors: 45/52.

## 7. Keying read-back (baseline bookkeeping, not a metric)

B0/B1 on all rigs: max bone head position error between the intended pose and the evaluated pose 0.00 mm, max rotation error 0.054 deg (the keyer itself is exact).
B0DEF (keys on Rigify DEF bones): evaluated DEF pose differs from the keyed one by up to 6.112 m -- the constraints discard the keys (R3 §9.10).

