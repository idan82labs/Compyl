# Our motion results vs baselines (B0 / B1 / ours) — World-Bench T4

Generated 2026-12-05T18:10:30Z by `ours/run_ours.py`. Verifier `verify_blend.py` unchanged; every number is measured from Blender-evaluated data of the saved `.blend`. Our arm drives only the `forma-world` CLI with the fixed scripts in `ours/scripts/` (one per scenario, all rigs); `force` writes clips our own lint FAILs, and our lint verdict is listed next to the verifier's. B0/B1 numbers are read from the baseline runs.

Cell format: `P|W|F value` (value in the metric's unit, see README). `*` marks a key metric. `-` = not applicable.

## 1. Scenario × verdict (rig a = Mixamo-style adult, seed 0)

| scenario | B0 key | B1 key | ours key | ours overall | key metrics failing (ours) | our lint | bake read-back | written |
|---|---|---|---|---|---|---|---|---|
| S1_flat_walk | FAIL | FAIL | WARN | WARN | — | FAIL 5F 10W | 2.2e-05° / 8.8e-04 mm | yes |
| S2_turns | FAIL | FAIL | WARN | WARN | — | FAIL 12F 30W | 2.4e-05° / 5.2e-04 mm | yes |
| S3_stairs_up | FAIL | FAIL | PASS | PASS | — | FAIL 13F 11W | 2.3e-05° / 5.2e-04 mm | yes |
| S4_stairs_down | FAIL | FAIL | PASS | PASS | — | FAIL 12F 2W | 2.4e-05° / 5.0e-04 mm | yes |
| S5_step_over | FAIL | FAIL | FAIL | FAIL | M2 | FAIL 5F 10W | 2.2e-05° / 8.8e-04 mm | yes |
| S6_sit_stand | FAIL | FAIL | FAIL | FAIL | M13 | — | — | no: ERR PLAN_FAILED action 1 (sit): sitting needs more than 60 deg trunk lean to keep the centre of mass over the feet at 60% of the descent; seat too low or too deep |
| S7_reach_cup | FAIL | FAIL | PASS | FAIL | — | FAIL 31F 22W | 2.5e-05° / 6.6e-04 mm | yes |
| S8_jump_down | FAIL | FAIL | PASS | FAIL | — | FAIL 19F 1W | 2.0e-05° / 2.5e-04 mm | yes |
| S9_push_crate | FAIL | FAIL | FAIL | FAIL | M13 | — | — | no: ERR PLAN_FAILED action 2 (reach): reach target 0.40 m beyond reach from here and no stance found within 1.5 m |
| S10_lunar_walk | FAIL | FAIL | PASS | PASS | — | FAIL 8F 9W | 1.9e-05° / 1.0e-03 mm | yes |
| S11_carry_box | FAIL | FAIL | FAIL | FAIL | M13 | FAIL 7F 25W | 2.0e-05° / 8.5e-04 mm | yes |
| S12_jump_up_earth | FAIL | FAIL | FAIL | FAIL | M13 | — | — | no: ERR PLAN_FAILED action 1 (jump): jump needs take-off speed 3.70 m/s; legs give at most 2.50 m/s under g=9.81 (push 0.29 m) |
| S12_jump_up_moon | FAIL | FAIL | WARN | FAIL | — | FAIL 17F 1W | 2.3e-05° / 3.4e-04 mm | yes |

Ours key verdict PASS in **5 / 13** scenarios (gate: ≥ 10 of 12).

## 2. Per-metric matrix (rig a, seed 0)

| run | M1 | M2 | M3 | M4 | M5 | M7u | M8 | M11 | M13 | M14 | M15 | score |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S1_flat_walk B0 | F 0.411* | F 0.0354 | P 0 | - | F -3.27 | P 0.498 | P 1.55* | F 4.08 | P 0.012 | P 0.177* | - | 0.0625 |
| S1_flat_walk B1 | F 0.411* | F 0.0354 | P 0 | - | F -3.28 | P 0.498 | P 1.55* | F 4.08 | P 0.012 | P 0.177* | - | 0.0625 |
| S1_flat_walk ours | W 0.0119* | P 0 | P 0 | - | P 0.0438 | P 0.68 | P 1.37* | P 2.6 | P 0.107 | P 0.144* | - | 0.9 |
| S2_turns B0 | F 0.379* | F 0.0354 | P 0 | - | F -3.27 | P 0.498 | P 1.55 | F 4.08 | P 0.012* | P 0.177 | - | 0.0625 |
| S2_turns B1 | F 0.379* | F 0.0354 | P 0 | - | F -3.28 | P 0.498 | P 1.55 | F 4.08 | P 0.012* | P 0.177 | - | 0.0625 |
| S2_turns ours | W 0.011* | P 0 | P 0 | - | P 0.045 | P 0.684 | P 1.35 | P 2.93 | P 0.079* | P 0.104 | - | 0.9 |
| S3_stairs_up B0 | F 1.12 | F 0.425* | P 0* | - | F -3.25* | P 0.5 | P 1.57 | F 8.02 | F 0.012* | P 0.155 | - | 0.0312 |
| S3_stairs_up B1 | F 0.392 | F 0.119* | P 0* | - | F -3.27* | F -4.64 | F 6.66 | F 63.7 | P 0.012* | P 0.155 | - | 0.0156 |
| S3_stairs_up ours | P 0.0062 | P 0* | P 0* | - | P 0.0324* | P 0.658 | P 1.31 | P 4.75 | P 0.078* | P 0.023 | - | 1.0 |
| S4_stairs_down B0 | F 0.356 | F 0.0357* | F 0.85* | F 1.83 | F -3.25* | P 0.5 | P 1.47* | F 8.02 | F 0.012 | P 0.155 | - | 0.0078 |
| S4_stairs_down B1 | F 0.392 | F 0.0357* | P 0* | - | F -3.29* | F -4.78 | F 6.11* | F 23.8 | P 0.012 | P 0.155 | - | 0.0156 |
| S4_stairs_down ours | P 0.0065 | P 0* | P 0* | - | P 0.0361* | P 0.513 | P 1.4* | P 2.63 | P 0.076 | P 0.022 | - | 1.0 |
| S5_step_over B0 | F 0.411 | F 0.0876* | P 0 | - | F -3.27 | P 0.498 | P 1.55 | F 4.08 | P 0.012* | P 0.177 | - | 0.0625 |
| S5_step_over B1 | F 0.411 | F 0.0864* | P 0 | - | F -3.28 | F -0.408 | P 1.6 | F 25.4 | P 0.012* | P 0.177 | - | 0.0312 |
| S5_step_over ours | W 0.0119 | F 0.109* | P 0 | - | P 0.0438 | P 0.68 | P 1.37 | P 2.62 | P 0.107* | P 0.144 | - | 0.45 |
| S6_sit_stand B0 | F 0.0938 | F 0.0707* | F 0.0381* | F 1.06 | F -0.233* | P 0.792 | P 1.04 | P 0.08 | W 0.03* | P 0.018 | - | 0.0281 |
| S6_sit_stand B1 | F 0.0938 | F 0.0706* | F 0.0381* | F 1.06 | F -0.233* | P 0.792 | P 1.04 | P 0.16 | P 0.03* | P 0.018 | - | 0.0312 |
| S6_sit_stand ours | P 0 | P 0* | P 0* | - | P 0.0661* | P 1 | P 1 | P 0 | F* | - | - | 0.5 |
| S7_reach_cup B0 | F 0.419 | F 0.0354 | P 0 | - | F -3.27* | P 0.498 | P 1.55 | F 4.07 | F 0.222* | P 0.127 | P 0 | 0.0312 |
| S7_reach_cup B1 | F 0.419 | F 0.0354 | P 0 | - | F -3.28* | P 0.366 | W 1.92 | F 8.23 | F 0.222* | P 0.127 | P 0 | 0.0281 |
| S7_reach_cup ours | W 0.0149 | F 0.0285 | P 0 | - | P 0.0103* | P 0.804 | P 1.12 | P 9.73 | P 0.006* | P 0.026 | P 0 | 0.45 |
| S8_jump_down B0 | F 0.0675 | F 0.0775 | F 0.46* | F 3.97* | F -0.299 | F -0.108 | P 3.21* | F 1.32 | P 0 | P 0.118 | - | 0.0078 |
| S8_jump_down B1 | F 0.0675 | F 0.0775 | F 0.46* | F 3.97* | F -0.312 | F -0.107 | P 3.21* | F 1.32 | P 0 | P 0.118 | - | 0.0078 |
| S8_jump_down ours | P 0 | P 0 | P 0* | P 0.0026* | F -0.285 | P 0.568 | P 3.04* | P 3.57 | P 0.013 | P 0.111 | - | 0.5 |
| S9_push_crate B0 | F 0.514* | F 0.0304 | P 0 | - | F -1.17* | F -0.61 | W 2.46 | F 9.58 | P 0.02 | P 0.051 | F 1* | 0.0141 |
| S9_push_crate B1 | F 0.514* | F 0.0304 | P 0 | - | F -1.15* | F -0.61 | W 2.46 | F 9.58 | P 0.02 | P 0.051 | F 1* | 0.0141 |
| S9_push_crate ours | P 0* | P 0 | P 0 | - | P 0.0661* | P 1 | P 1 | P 0 | F 1 | - | P 0* | 0.5 |
| S10_lunar_walk B0 | F 0.411 | F 0.0354 | P 0 | -* | F -1.41 | F -2.04* | W 4.33 | F 4.08 | P 0.012 | F 1.07* | - | 0.0141 |
| S10_lunar_walk B1 | F 0.411 | F 0.0354 | P 0 | -* | F -1.42 | F -2.04* | W 4.33 | F 4.08 | P 0.012 | F 1.07* | - | 0.0141 |
| S10_lunar_walk ours | P 0.0045 | P 0 | P 0 | -* | P 0.027 | P 0.641* | P 1.59 | P 0.93 | P 0.107 | P 0.173* | - | 1.0 |
| S11_carry_box B0 | F 0.682 | F 0.213 | P 0 | - | F -1.82* | F -0.0169 | W 2.27 | F 13.7 | F 0.15* | P 0.144 | F 3* | 0.007 |
| S11_carry_box B1 | F 0.35 | F 0.196 | P 0 | - | F -1.79* | F -1.12 | W 2.27 | F 65 | F 0.15* | P 0.144 | F 3* | 0.007 |
| S11_carry_box ours | F 0.0261 | F 0.183 | P 0 | - | P 0.0152* | P 0.869 | P 1.14 | P 5.61 | F 4* | P 0.081 | P 0* | 0.125 |
| S12_jump_up_earth B0 | F 0.0674 | F 0.0775 | F 0.461 | F 2.7* | F -0.299 | F -0.202 | W 2.76* | F 1.32 | P 0 | P 0.146* | - | 0.007 |
| S12_jump_up_earth B1 | F 0.0674 | F 0.0775 | F 0.461 | F 2.7* | F -0.312 | F -0.201 | W 2.76* | F 1.32 | P 0 | P 0.146* | - | 0.007 |
| S12_jump_up_earth ours | P 0 | P 0 | P 0 | -* | P 0.0661 | P 1 | P 1* | P 0 | F 1 | -* | - | 0.5 |
| S12_jump_up_moon B0 | F 0.0674 | F 0.0775 | F 0.461 | F 20.2* | F -0.237 | F -6.28 | F 11.6* | F 1.32 | P 0 | P 0.884* | - | 0.0039 |
| S12_jump_up_moon B1 | F 0.0674 | F 0.0775 | F 0.461 | F 20.2* | F -0.24 | F -6.27 | F 11.6* | F 1.32 | P 0 | P 0.884* | - | 0.0039 |
| S12_jump_up_moon ours | P 0.0002 | P 0 | P 0 | P 0.0044* | F -0.723 | P 0.659 | W 4.84* | P 2.14 | P 0.035 | P 0.377* | - | 0.45 |

## 5. Rig styles (S1 / S3 / S6 / S8, seed 0)

| scenario | rig | mode | key verdict | M1 | M2 | M3 | M4 | M5 | M7u | M8 | M11 | M13 | M14 | M15 | our lint | written |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S1_flat_walk | rigify | B0 | FAIL | F | F | P | - | F | P | P | F | P | P | - | |  |
| S1_flat_walk | rigify | B1 | FAIL | F | F | P | - | F | P | P | F | P | P | - | |  |
| S1_flat_walk | rigify | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S1_flat_walk | unreal | B0 | FAIL | F | F | P | - | F | P | P | F | P | P | - | |  |
| S1_flat_walk | unreal | B1 | FAIL | F | F | P | - | F | P | P | F | P | P | - | |  |
| S1_flat_walk | unreal | ours | WARN | W | P | P | - | P | P | P | P | P | P | - | FAIL 5F 10W | yes |
| S1_flat_walk | generic | B0 | FAIL | F | F | P | - | F | P | P | F | P | P | - | |  |
| S1_flat_walk | generic | B1 | FAIL | F | F | P | - | F | P | P | F | P | P | - | |  |
| S1_flat_walk | generic | ours | WARN | W | P | P | - | P | P | P | P | P | P | - | FAIL 5F 12W | yes |
| S1_flat_walk | mixamo_child | B0 | FAIL | F | F | P | - | F | P | P | F | P | P | - | |  |
| S1_flat_walk | mixamo_child | B1 | FAIL | F | F | P | - | F | P | P | F | P | P | - | |  |
| S1_flat_walk | mixamo_child | ours | PASS | P | P | P | - | P | P | P | P | P | P | - | FAIL 16F 16W | yes |
| S3_stairs_up | rigify | B0 | FAIL | F | F | P | - | F | P | P | F | F | P | - | |  |
| S3_stairs_up | rigify | B1 | FAIL | F | F | P | - | F | F | F | F | P | P | - | |  |
| S3_stairs_up | rigify | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S3_stairs_up | unreal | B0 | FAIL | F | F | P | - | F | P | P | F | F | P | - | |  |
| S3_stairs_up | unreal | B1 | FAIL | F | F | P | - | F | F | F | F | P | P | - | |  |
| S3_stairs_up | unreal | ours | PASS | P | P | P | - | P | P | P | P | P | P | - | FAIL 12F 11W | yes |
| S3_stairs_up | generic | B0 | FAIL | F | F | P | - | F | P | P | F | F | P | - | |  |
| S3_stairs_up | generic | B1 | FAIL | F | F | P | - | F | F | F | F | P | P | - | |  |
| S3_stairs_up | generic | ours | PASS | P | P | P | - | P | P | P | P | P | P | - | FAIL 13F 11W | yes |
| S3_stairs_up | mixamo_child | B0 | FAIL | F | F | P | - | F | P | P | F | F | P | - | |  |
| S3_stairs_up | mixamo_child | B1 | FAIL | F | F | P | - | F | F | W | F | P | P | - | |  |
| S3_stairs_up | mixamo_child | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S6_sit_stand | rigify | B0 | FAIL | F | F | F | F | F | P | P | P | P | P | - | |  |
| S6_sit_stand | rigify | B1 | FAIL | F | F | F | F | F | P | P | P | P | P | - | |  |
| S6_sit_stand | rigify | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S6_sit_stand | unreal | B0 | FAIL | F | F | F | F | F | P | P | P | W | P | - | |  |
| S6_sit_stand | unreal | B1 | FAIL | F | F | F | F | F | P | P | P | P | P | - | |  |
| S6_sit_stand | unreal | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S6_sit_stand | generic | B0 | FAIL | F | F | F | F | F | P | P | P | P | P | - | |  |
| S6_sit_stand | generic | B1 | FAIL | F | F | F | F | F | P | P | P | P | P | - | |  |
| S6_sit_stand | generic | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S6_sit_stand | mixamo_child | B0 | FAIL | P | P | F | F | P | P | P | P | W | P | - | |  |
| S6_sit_stand | mixamo_child | B1 | FAIL | P | P | F | F | P | P | P | P | W | P | - | |  |
| S6_sit_stand | mixamo_child | ours | FAIL | P | F | P | - | F | P | P | P | W | - | - | FAIL 10F 7W | yes |
| S8_jump_down | rigify | B0 | FAIL | F | F | F | F | F | F | P | F | P | P | - | |  |
| S8_jump_down | rigify | B1 | FAIL | F | F | F | F | F | F | P | F | P | P | - | |  |
| S8_jump_down | rigify | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S8_jump_down | unreal | B0 | FAIL | F | F | F | F | F | F | P | F | P | P | - | |  |
| S8_jump_down | unreal | B1 | FAIL | F | F | F | F | F | F | P | F | P | P | - | |  |
| S8_jump_down | unreal | ours | PASS | P | P | P | P | F | P | P | P | P | P | - | FAIL 19F 1W | yes |
| S8_jump_down | generic | B0 | FAIL | F | F | F | F | F | F | P | F | P | P | - | |  |
| S8_jump_down | generic | B1 | FAIL | F | F | F | F | F | F | P | F | P | P | - | |  |
| S8_jump_down | generic | ours | PASS | P | P | P | P | F | P | P | P | P | P | - | FAIL 19F 2W | yes |
| S8_jump_down | mixamo_child | B0 | FAIL | F | F | F | F | F | P | P | F | P | P | - | |  |
| S8_jump_down | mixamo_child | B1 | FAIL | F | F | F | F | F | P | P | F | P | P | - | |  |
| S8_jump_down | mixamo_child | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |

## Not written

Scripts whose `act` call wrote nothing. The verifier then grades the unchanged, unanimated scene: its P cells and 0.5 scores in those rows measure a character standing still, not our motion. Every such row still fails its key metric (M13: the task was not done).

* S6_sit_stand / mixamo: `ERR PLAN_FAILED action 1 (sit): sitting needs more than 60 deg trunk lean to keep the centre of mass over the feet at 60% of the descent; seat too low or too deep`
* S9_push_crate / mixamo: `ERR PLAN_FAILED action 2 (reach): reach target 0.40 m beyond reach from here and no stance found within 1.5 m`
* S12_jump_up_earth / mixamo: `ERR PLAN_FAILED action 1 (jump): jump needs take-off speed 3.70 m/s; legs give at most 2.50 m/s under g=9.81 (push 0.29 m)`
* S1_flat_walk / rigify: `ERR CHAR_NOT_BUILT CharacterRig could not be built: NOT_HUMANOID: no bone has two descending leg chains ending in feet and one ascending spine chain`
* S3_stairs_up / rigify: `ERR CHAR_NOT_BUILT CharacterRig could not be built: NOT_HUMANOID: no bone has two descending leg chains ending in feet and one ascending spine chain`
* S6_sit_stand / rigify: `ERR CHAR_NOT_BUILT CharacterRig could not be built: NOT_HUMANOID: no bone has two descending leg chains ending in feet and one ascending spine chain`
* S8_jump_down / rigify: `ERR CHAR_NOT_BUILT CharacterRig could not be built: NOT_HUMANOID: no bone has two descending leg chains ending in feet and one ascending spine chain`
* S6_sit_stand / unreal: `ERR PLAN_FAILED action 1 (sit): sitting needs more than 60 deg trunk lean to keep the centre of mass over the feet at 60% of the descent; seat too low or too deep`
* S6_sit_stand / generic: `ERR PLAN_FAILED action 1 (sit): sitting needs more than 60 deg trunk lean to keep the centre of mass over the feet at 60% of the descent; seat too low or too deep`
* S3_stairs_up / mixamo_child: `ERR PLAN_FAILED action 1 (walk): no surface under the foot at (0.87, -0.02)`
* S8_jump_down / mixamo_child: `ERR PLAN_FAILED action 1 (jump): jump needs take-off speed 2.38 m/s; legs give at most 1.96 m/s under g=9.81 (push 0.18 m)`

Scenario `.blend` files untouched (sha256 before = after) in every run: **yes**.
