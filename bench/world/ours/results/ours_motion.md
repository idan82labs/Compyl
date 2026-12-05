# Our motion results vs baselines (B0 / B1 / ours) — World-Bench T4

Generated 2026-12-05T13:43:53Z by `ours/run_ours.py`. Verifier `verify_blend.py` unchanged; every number is measured from Blender-evaluated data of the saved `.blend`. Our arm drives only the `forma-world` CLI with the fixed scripts in `ours/scripts/` (one per scenario, all rigs); `force` writes clips our own lint FAILs, and our lint verdict is listed next to the verifier's. B0/B1 numbers are read from the baseline runs.

Cell format: `P|W|F value` (value in the metric's unit, see README). `*` marks a key metric. `-` = not applicable.

## 1. Scenario × verdict (rig a = Mixamo-style adult, seed 0)

| scenario | B0 key | B1 key | ours key | ours overall | key metrics failing (ours) | our lint | bake read-back | written |
|---|---|---|---|---|---|---|---|---|
| S1_flat_walk | FAIL | FAIL | FAIL | FAIL | M1 | FAIL 49F 1W | 2.3e-05° / 7.6e-04 mm | yes |
| S2_turns | FAIL | FAIL | FAIL | FAIL | M1, M13 | FAIL 53F 5W | 2.5e-05° / 5.5e-04 mm | yes |
| S3_stairs_up | FAIL | FAIL | FAIL | FAIL | M13 | — | — | no: ERR PLAN_FAILED action 1 (walk): foothold at (1.27, -0.06) has 80% sole support (needs 85% and every contact point) |
| S4_stairs_down | FAIL | FAIL | FAIL | FAIL | M13 | — | — | no: ERR PLAN_FAILED action 1 (walk): foothold at (0.67, 0.03) has 20% sole support (needs 85% and every contact point) |
| S5_step_over | FAIL | FAIL | FAIL | FAIL | M2 | FAIL 49F 1W | 2.3e-05° / 7.6e-04 mm | yes |
| S6_sit_stand | FAIL | FAIL | FAIL | FAIL | M13 | — | — | no: ERR PLAN_FAILED action 1 (sit): seat 'chair' is 0.91 m high = 1.80x knee height 0.50 m (allowed 0.6-1.4x) |
| S7_reach_cup | FAIL | FAIL | FAIL | FAIL | M13 | — | — | no: ERR PLAN_FAILED action 2 (reach): reach target 0.49 m beyond reach from here and no stance found within 1.5 m |
| S8_jump_down | FAIL | FAIL | FAIL | FAIL | M13 | — | — | no: ERR PLAN_FAILED action 1 (jump): jump needs take-off speed 2.02 m/s; legs give at most 2.01 m/s under g=9.81 (push 0.19 m) |
| S9_push_crate | FAIL | FAIL | FAIL | FAIL | M13 | — | — | no: ERR PLAN_FAILED action 2 (reach): reach target 0.47 m beyond reach from here and no stance found within 1.5 m |
| S10_lunar_walk | FAIL | FAIL | FAIL | FAIL | M7u | FAIL 126F 2W | 2.2e-05° / 9.2e-04 mm | yes |
| S11_carry_box | FAIL | FAIL | FAIL | FAIL | M5, M13 | FAIL 39F 18W | 1.9e-05° / 8.0e-04 mm | yes |
| S12_jump_up_earth | FAIL | FAIL | FAIL | FAIL | M13 | — | — | no: ERR PLAN_FAILED action 1 (jump): jump needs take-off speed 3.70 m/s; legs give at most 2.01 m/s under g=9.81 (push 0.19 m) |
| S12_jump_up_moon | FAIL | FAIL | WARN | FAIL | — | FAIL 20F 0W | 2.5e-05° / 3.6e-04 mm | yes |

Ours key verdict PASS in **0 / 13** scenarios (gate: ≥ 10 of 12).

## 2. Per-metric matrix (rig a, seed 0)

| run | M1 | M2 | M3 | M4 | M5 | M7u | M8 | M11 | M13 | M14 | M15 | score |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S1_flat_walk B0 | F 0.411* | F 0.0354 | P 0 | - | F -8.76 | P 0.397 | W 1.74* | F 11.9 | P 0.012 | P 0.177* | - | 0.0563 |
| S1_flat_walk B1 | F 0.411* | F 0.0354 | P 0 | - | F -8.69 | P 0.398 | W 1.74* | F 11.9 | P 0.012 | P 0.177* | - | 0.0563 |
| S1_flat_walk ours | F 0.0809* | P 0.0004 | P 0 | - | F -46.2 | F -1.29 | W 3.33* | F 51.2 | P 0.12 | P 0.142* | - | 0.0563 |
| S2_turns B0 | F 0.783* | F 0.0354 | P 0 | - | F -8.76 | P 0.397 | W 1.74 | F 11.9 | P 0.012* | P 0.177 | - | 0.0563 |
| S2_turns B1 | F 0.783* | F 0.0354 | P 0 | - | F -8.69 | P 0.398 | W 1.74 | F 11.9 | P 0.012* | P 0.177 | - | 0.0563 |
| S2_turns ours | F 0.0929* | P 0.0004 | P 0 | - | F -52.5 | F -0.82 | W 3.04 | F 51.5 | F 0.079* | P 0.111 | - | 0.0281 |
| S3_stairs_up B0 | F 1.81 | F 0.425* | P 0* | - | F -8.79* | P 0.398 | W 1.79 | F 12.4 | F 0.012* | P 0.155 | - | 0.0281 |
| S3_stairs_up B1 | F 0.392 | F 0.119* | P 0* | - | F -8.72* | F -13.3 | F 15.6 | F 91.4 | P 0.012* | P 0.155 | - | 0.0156 |
| S3_stairs_up ours | P 0 | P 0* | P 0* | - | P 0.0661* | P 1 | P 1 | P 0.01 | F 2.92* | - | - | 0.5 |
| S4_stairs_down B0 | F 0.365 | F 0.0357* | F 0.85* | F 4.11 | F -8.79* | P 0.398 | P 1.47* | F 12.4 | F 0.012 | P 0.155 | - | 0.0078 |
| S4_stairs_down B1 | F 0.392 | F 0.0357* | W 0.0102* | - | F -8.72* | F -14.3 | F 16.2* | F 23.9 | P 0.012 | P 0.155 | - | 0.0141 |
| S4_stairs_down ours | P 0 | P 0* | P 0* | - | P 0.0661* | P 1 | P 1* | P 0.01 | F 2.92 | - | - | 0.5 |
| S5_step_over B0 | F 0.411 | F 0.0876* | P 0 | - | F -8.76 | P 0.397 | W 1.74 | F 11.9 | P 0.012* | P 0.177 | - | 0.0563 |
| S5_step_over B1 | F 0.411 | F 0.0864* | P 0 | - | F -8.69 | F -4.13 | W 3.05 | F 33.7 | P 0.012* | P 0.177 | - | 0.0281 |
| S5_step_over ours | F 0.207 | F 0.12* | P 0 | - | F -46.2 | F -1.29 | W 3.33 | F 51.2 | P 0.12* | P 0.142 | - | 0.0281 |
| S6_sit_stand B0 | F 0.0693 | F 0.0707* | F 0.0381* | F 1.07 | F -0.233* | P 0.794 | P 1.06 | P 1.68 | W 0.03* | P 0.018 | - | 0.0281 |
| S6_sit_stand B1 | F 0.0693 | F 0.0706* | F 0.0381* | F 1.07 | F -0.233* | P 0.794 | P 1.06 | P 1.68 | P 0.03* | P 0.018 | - | 0.0312 |
| S6_sit_stand ours | P 0 | P 0* | P 0* | - | P 0.0661* | P 1 | P 1 | P 0.01 | F* | - | - | 0.5 |
| S7_reach_cup B0 | F 0.419 | F 0.0354 | P 0 | - | F -8.76* | P 0.397 | W 1.74 | F 11.9 | F 0.222* | P 0.127 | P 0 | 0.0281 |
| S7_reach_cup B1 | F 0.419 | F 0.0354 | P 0 | - | F -8.69* | F -1.03 | W 3.33 | F 78.8 | F 0.222* | P 0.127 | P 0 | 0.0141 |
| S7_reach_cup ours | P 0 | P 0 | P 0 | - | P 0.0661* | P 1 | P 1 | P 0.01 | F 2.28* | - | P 0 | 0.5 |
| S8_jump_down B0 | F 0.0675 | F 0.0775 | F 0.46* | F 6.56* | F -12.4 | F -1.15 | W 2.79* | F 16 | P 0 | P 0.118 | - | 0.007 |
| S8_jump_down B1 | F 0.0675 | F 0.0775 | F 0.46* | F 6.56* | F -12.4 | F -1.15 | W 2.79* | F 16 | P 0 | P 0.118 | - | 0.007 |
| S8_jump_down ours | P 0 | P 0 | P 0* | -* | P 0.0661 | P 1 | P 1* | P 0.01 | F 0.9 | - | - | 0.5 |
| S9_push_crate B0 | F 0.539* | F 0.0304 | P 0 | - | F -10.3* | F -1.32 | W 2.83 | F 21.4 | P 0.02 | P 0.051 | F 1* | 0.0141 |
| S9_push_crate B1 | F 0.539* | F 0.0304 | P 0 | - | F -10.3* | F -1.32 | W 2.83 | F 21.4 | P 0.02 | P 0.051 | F 1* | 0.0141 |
| S9_push_crate ours | P 0* | P 0 | P 0 | - | P 0.0661* | P 1 | P 1 | P 0.01 | F 1 | - | P 0* | 0.5 |
| S10_lunar_walk B0 | F 0.411 | F 0.0354 | P 0 | -* | F -17.2 | F -2.65* | W 5.47 | F 11.9 | P 0.012 | F 1.07* | - | 0.0141 |
| S10_lunar_walk B1 | F 0.411 | F 0.0354 | P 0 | -* | F -17.2 | F -2.65* | W 5.47 | F 11.9 | P 0.012 | F 1.07* | - | 0.0141 |
| S10_lunar_walk ours | F 0.0793 | P 0 | P 0 | -* | F -24 | F -9.24* | F 17.4 | F 48.2 | P 0.12 | P 0.224* | - | 0.0312 |
| S11_carry_box B0 | F 0.42 | F 0.213 | P 0 | - | F -11.1* | F -1.3 | W 3.96 | F 26.7 | F 0.15* | P 0.144 | F 3* | 0.007 |
| S11_carry_box B1 | F 0.332 | F 0.196 | P 0 | - | F -11* | F -6.84 | W 4.77 | F 80.1 | F 0.15* | P 0.144 | F 3* | 0.007 |
| S11_carry_box ours | F 0.518 | F 0.189 | P 0 | - | F -122* | F -0.717 | W 3.44 | F 16.8 | F 4* | P 0.093 | P 0* | 0.0141 |
| S12_jump_up_earth B0 | F 0.0634 | F 0.0775 | F 0.461 | F 4.02* | F -12.4 | F -1.15 | W 3.97* | F 16 | P 0 | P 0.146* | - | 0.007 |
| S12_jump_up_earth B1 | F 0.0634 | F 0.0775 | F 0.461 | F 4.02* | F -12.4 | F -1.15 | W 3.97* | F 16 | P 0 | P 0.146* | - | 0.007 |
| S12_jump_up_earth ours | P 0 | P 0 | P 0 | -* | P 0.0661 | P 1 | P 1* | P 0.01 | F 1 | -* | - | 0.5 |
| S12_jump_up_moon B0 | F 0.0634 | F 0.0775 | F 0.461 | F 28.5* | F -5.45 | F -12 | F 19* | F 16 | P 0 | P 0.884* | - | 0.0039 |
| S12_jump_up_moon B1 | F 0.0634 | F 0.0775 | F 0.461 | F 28.5* | F -5.45 | F -12 | F 19* | F 16 | P 0 | P 0.884* | - | 0.0039 |
| S12_jump_up_moon ours | P 0.0022 | P 0 | F 0.223 | P 0.0051* | F -0.647 | F -1.29 | W 5.6* | F 8.28 | P 0.005 | P 0.363* | - | 0.0563 |

## 5. Rig styles (S1 / S3 / S6 / S8, seed 0)

| scenario | rig | mode | key verdict | M1 | M2 | M3 | M4 | M5 | M7u | M8 | M11 | M13 | M14 | M15 | our lint | written |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| S1_flat_walk | rigify | B0 | FAIL | F | F | P | - | F | P | W | F | P | P | - | |  |
| S1_flat_walk | rigify | B1 | FAIL | F | F | P | - | F | P | W | F | P | P | - | |  |
| S1_flat_walk | rigify | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S1_flat_walk | unreal | B0 | FAIL | F | F | P | - | F | P | W | F | P | P | - | |  |
| S1_flat_walk | unreal | B1 | FAIL | F | F | P | - | F | P | W | F | P | P | - | |  |
| S1_flat_walk | unreal | ours | FAIL | F | P | P | - | F | F | W | F | P | P | - | FAIL 49F 1W | yes |
| S1_flat_walk | generic | B0 | FAIL | F | F | P | - | F | P | W | F | P | P | - | |  |
| S1_flat_walk | generic | B1 | FAIL | F | F | P | - | F | P | W | F | P | P | - | |  |
| S1_flat_walk | generic | ours | FAIL | F | P | P | - | F | F | W | F | P | P | - | FAIL 50F 1W | yes |
| S1_flat_walk | mixamo_child | B0 | FAIL | F | F | P | - | F | P | P | F | P | P | - | |  |
| S1_flat_walk | mixamo_child | B1 | FAIL | F | F | P | - | F | P | P | F | P | P | - | |  |
| S1_flat_walk | mixamo_child | ours | FAIL | F | P | P | - | F | F | W | F | P | P | - | FAIL 52F 10W | yes |
| S3_stairs_up | rigify | B0 | FAIL | F | F | P | - | F | P | W | F | F | P | - | |  |
| S3_stairs_up | rigify | B1 | FAIL | F | F | P | - | F | F | F | F | P | P | - | |  |
| S3_stairs_up | rigify | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S3_stairs_up | unreal | B0 | FAIL | F | F | P | - | F | P | W | F | F | P | - | |  |
| S3_stairs_up | unreal | B1 | FAIL | F | F | P | - | F | F | F | F | P | P | - | |  |
| S3_stairs_up | unreal | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S3_stairs_up | generic | B0 | FAIL | F | F | P | - | F | P | W | F | F | P | - | |  |
| S3_stairs_up | generic | B1 | FAIL | F | F | P | - | F | F | F | F | P | P | - | |  |
| S3_stairs_up | generic | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S3_stairs_up | mixamo_child | B0 | FAIL | F | F | P | - | F | P | P | F | F | P | - | |  |
| S3_stairs_up | mixamo_child | B1 | FAIL | F | F | P | - | F | F | F | F | P | P | - | |  |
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
| S6_sit_stand | mixamo_child | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S8_jump_down | rigify | B0 | FAIL | F | F | F | F | F | F | W | F | P | P | - | |  |
| S8_jump_down | rigify | B1 | FAIL | F | F | F | F | F | F | W | F | P | P | - | |  |
| S8_jump_down | rigify | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S8_jump_down | unreal | B0 | FAIL | F | F | F | F | F | F | W | F | P | P | - | |  |
| S8_jump_down | unreal | B1 | FAIL | F | F | F | F | F | F | W | F | P | P | - | |  |
| S8_jump_down | unreal | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S8_jump_down | generic | B0 | FAIL | F | F | F | F | F | F | W | F | P | P | - | |  |
| S8_jump_down | generic | B1 | FAIL | F | F | F | F | F | F | W | F | P | P | - | |  |
| S8_jump_down | generic | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |
| S8_jump_down | mixamo_child | B0 | FAIL | F | F | F | F | F | F | W | F | P | P | - | |  |
| S8_jump_down | mixamo_child | B1 | FAIL | F | F | F | F | F | F | W | F | P | P | - | |  |
| S8_jump_down | mixamo_child | ours | FAIL | P | P | P | - | P | P | P | P | F | - | - | — | no |

## Not written

Scripts whose `act` call wrote nothing. The verifier then grades the unchanged, unanimated scene: its P cells and 0.5 scores in those rows measure a character standing still, not our motion. Every such row still fails its key metric (M13: the task was not done).

* S3_stairs_up / mixamo: `ERR PLAN_FAILED action 1 (walk): foothold at (1.27, -0.06) has 80% sole support (needs 85% and every contact point)`
* S4_stairs_down / mixamo: `ERR PLAN_FAILED action 1 (walk): foothold at (0.67, 0.03) has 20% sole support (needs 85% and every contact point)`
* S6_sit_stand / mixamo: `ERR PLAN_FAILED action 1 (sit): seat 'chair' is 0.91 m high = 1.80x knee height 0.50 m (allowed 0.6-1.4x)`
* S7_reach_cup / mixamo: `ERR PLAN_FAILED action 2 (reach): reach target 0.49 m beyond reach from here and no stance found within 1.5 m`
* S8_jump_down / mixamo: `ERR PLAN_FAILED action 1 (jump): jump needs take-off speed 2.02 m/s; legs give at most 2.01 m/s under g=9.81 (push 0.19 m)`
* S9_push_crate / mixamo: `ERR PLAN_FAILED action 2 (reach): reach target 0.47 m beyond reach from here and no stance found within 1.5 m`
* S12_jump_up_earth / mixamo: `ERR PLAN_FAILED action 1 (jump): jump needs take-off speed 3.70 m/s; legs give at most 2.01 m/s under g=9.81 (push 0.19 m)`
* S1_flat_walk / rigify: `ERR CHAR_NOT_BUILT CharacterRig could not be built: NOT_HUMANOID: no bone has two descending leg chains ending in feet and one ascending spine chain`
* S3_stairs_up / rigify: `ERR CHAR_NOT_BUILT CharacterRig could not be built: NOT_HUMANOID: no bone has two descending leg chains ending in feet and one ascending spine chain`
* S6_sit_stand / rigify: `ERR CHAR_NOT_BUILT CharacterRig could not be built: NOT_HUMANOID: no bone has two descending leg chains ending in feet and one ascending spine chain`
* S8_jump_down / rigify: `ERR CHAR_NOT_BUILT CharacterRig could not be built: NOT_HUMANOID: no bone has two descending leg chains ending in feet and one ascending spine chain`
* S3_stairs_up / unreal: `ERR PLAN_FAILED action 1 (walk): foothold at (1.27, -0.06) has 80% sole support (needs 85% and every contact point)`
* S6_sit_stand / unreal: `ERR PLAN_FAILED action 1 (sit): seat 'chair' is 0.91 m high = 1.80x knee height 0.50 m (allowed 0.6-1.4x)`
* S8_jump_down / unreal: `ERR PLAN_FAILED action 1 (jump): jump needs take-off speed 2.02 m/s; legs give at most 2.01 m/s under g=9.81 (push 0.19 m)`
* S3_stairs_up / generic: `ERR PLAN_FAILED action 1 (walk): foothold at (1.27, -0.06) has 80% sole support (needs 85% and every contact point)`
* S6_sit_stand / generic: `ERR PLAN_FAILED action 1 (sit): seat 'chair' is 0.91 m high = 1.80x knee height 0.50 m (allowed 0.6-1.4x)`
* S8_jump_down / generic: `ERR PLAN_FAILED action 1 (jump): jump needs take-off speed 2.02 m/s; legs give at most 2.01 m/s under g=9.81 (push 0.19 m)`
* S3_stairs_up / mixamo_child: `ERR PLAN_FAILED action 1 (walk): no surface under the foot at (0.87, -0.04)`
* S6_sit_stand / mixamo_child: `ERR PLAN_FAILED action 1 (sit): seat 'chair' is 0.91 m high = 2.94x knee height 0.31 m (allowed 0.6-1.4x)`
* S8_jump_down / mixamo_child: `ERR PLAN_FAILED action 1 (jump): jump needs take-off speed 2.06 m/s; legs give at most 1.59 m/s under g=9.81 (push 0.12 m)`

Scenario `.blend` files untouched (sha256 before = after) in every run: **yes**.
