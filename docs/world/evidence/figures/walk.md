# Walk and stairs through the rig path (figures vs references)

Command: `cargo test -p forma-world --release --test figure_walk -- --nocapture` (2026-12-05). Output-clip lint at default thresholds. "min pelvis / rest" is the lowest hips-joint height over the clip divided by its rest height — a posture check the motion lint does not make.

| rig | scenario | min pelvis / rest | FAIL | WARN | score | skate mm/f | pen mm | min ZMP cm | FAIL codes |
|---|---|---|---|---|---|---|---|---|---|
| rig_b (A-pose, 1.62 m) | flat 6 m | 0.89 | 7 | 12 | 0.125 | 0.03 | 0.00 | -9.90 | M5_ZMP×1 M9_JOINT×4 M11_JUMP×2 |
| rig_b (A-pose, 1.62 m) | stairs up | 0.88 | 9 | 13 | 0.125 | 0.02 | 0.00 | -6.85 | M5_ZMP×1 M9_JOINT×5 M11_JUMP×3 |
| mixamo import (1.75 m) | flat 6 m | 0.03 | 163 | 12 | 0.002 | 22.17 | 99.95 | -742.69 | M1_DRIFT×8 M2_PENETRATION×1 M3_FLOAT×2 M5_ZMP×1 M6_FRICTION×1 M7_FORCE×1 M7_MOMENT×1 M7_UNILATERAL×22 M8_GRF×1 M9_JOINT×35 M11_POP×37 M11_JUMP×53 |
| mixamo import (1.75 m) | stairs up | 0.02 | 64 | 10 | 0.002 | 2075.43 | 99.88 | -1548.92 | M1_DRIFT×4 M2_PENETRATION×1 M3_FLOAT×4 M3_BODY_FLOAT×2 M5_ZMP×1 M6_FRICTION×1 M7_FORCE×1 M7_MOMENT×1 M9_JOINT×17 M11_POP×6 M11_JUMP×25 M14_FROUDE×1 |
| mannequin 1.52 m | flat 6 m | 0.90 | 10 | 6 | 0.125 | 0.05 | 0.00 | -9.61 | M5_ZMP×1 M9_JOINT×6 M11_JUMP×3 |
| mannequin 1.52 m | stairs up | 0.88 | 10 | 6 | 0.225 | 0.03 | 0.00 | -4.61 | M9_JOINT×7 M11_JUMP×3 |
| mannequin 1.75 m | flat 6 m | 0.91 | 3 | 9 | 0.225 | 0.04 | 0.00 | -6.44 | M5_ZMP×1 M11_JUMP×2 |
| mannequin 1.75 m | stairs up | 0.84 | 10 | 7 | 0.225 | 0.02 | 0.00 | -4.64 | M9_JOINT×5 M11_JUMP×5 |
| mannequin 1.95 m | flat 6 m | 0.90 | 9 | 6 | 0.113 | 0.04 | 0.00 | -11.33 | M5_ZMP×1 M9_JOINT×4 M11_JUMP×4 |
| mannequin 1.95 m | stairs up | plan error: action 1 (walk): foothold at (1.06, 0.06) has 20% sole support (needs 85% and every contact point) |
| figure short (1.52 m, 58 kg) | flat 6 m | 0.89 | 17 | 15 | 0.148 | 0.03 | 7.05 | -26.81 | M5_ZMP×1 M11_POP×2 M11_JUMP×14 |
| figure short (1.52 m, 58 kg) | stairs up | 0.88 | 11 | 6 | 0.203 | 0.02 | 6.85 | -3.87 | M9_JOINT×6 M11_JUMP×5 |
| figure tall (1.95 m, 105 kg) | flat 6 m | 0.90 | 2 | 10 | 0.225 | 0.03 | 3.29 | -12.98 | M5_ZMP×1 M11_JUMP×1 |
| figure tall (1.95 m, 105 kg) | stairs up | 0.88 | 8 | 6 | 0.225 | 0.02 | 3.26 | -2.68 | M9_JOINT×6 M11_JUMP×2 |
| figure heavy (1.75 m, 115 kg) | flat 6 m | 0.89 | 2 | 13 | 0.203 | 0.03 | 3.37 | -24.00 | M5_ZMP×1 M11_JUMP×1 |
| figure heavy (1.75 m, 115 kg) | stairs up | 0.84 | 7 | 6 | 0.125 | 0.02 | 3.37 | -7.70 | M5_ZMP×1 M9_JOINT×5 M11_JUMP×1 |

Reading: on these two scenarios the tall and heavy figures have fewer FAILs than every reference; the short figure has more on the flat walk (17 vs 10 for a 1.52 m mannequin, 7 for rig_b). The Mixamo-style armature through the same import path collapses (pelvis 0.02–0.03 of rest).

## Planner collapse (open, outside this track's files)

Over the first 40 T35 figures (6 m flat walk) the planner keeps the pelvis up for 20 and collapses it to the floor for 20 (list in t35.md); the lint reports no posture failure for them. Reproduction: `cargo run --release -p forma-figure --example walk_repro` (mannequin fine; Mixamo-style import and an age-30 1.68 m figure collapse on a 3 m walk; frame-0 hips `loc` of hundreds of metres).
