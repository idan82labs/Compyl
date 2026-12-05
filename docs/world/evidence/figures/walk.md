# Walk and stairs through the rig path (figures vs references)

Command: `cargo test -p forma-world --release --test figure_walk -- --nocapture` (2026-12-05, final revision). Output-clip lint at default thresholds. "min pelvis / rest" is the lowest hips-joint height over the clip divided by its rest height — a posture check the motion lint does not make.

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
| figure short (1.52 m, 58 kg) | flat 6 m | 0.88 | 20 | 12 | 0.082 | 0.03 | 7.05 | -26.78 | M5_ZMP×1 M9_JOINT×3 M11_POP×2 M11_JUMP×14 |
| figure short (1.52 m, 58 kg) | stairs up | 0.04 | 118 | 7 | 0.001 | 815.04 | 347.11 | -1096.06 | M1_DRIFT×5 M2_PENETRATION×1 M3_FLOAT×3 M3_BODY_FLOAT×1 M5_ZMP×1 M6_FRICTION×1 M7_FORCE×1 M7_MOMENT×1 M7_UNILATERAL×13 M8_GRF×1 M9_JOINT×21 M11_POP×26 M11_JUMP×42 M14_FROUDE×1 |
| figure tall (1.95 m, 105 kg) | flat 6 m | 0.91 | 2 | 10 | 0.225 | 0.03 | 3.29 | -13.11 | M5_ZMP×1 M11_JUMP×1 |
| figure tall (1.95 m, 105 kg) | stairs up | 0.88 | 8 | 6 | 0.225 | 0.02 | 3.26 | -2.61 | M9_JOINT×6 M11_JUMP×2 |
| figure heavy (1.75 m, 115 kg) | flat 6 m | 0.90 | 2 | 13 | 0.203 | 0.03 | 3.37 | -24.04 | M5_ZMP×1 M11_JUMP×1 |
| figure heavy (1.75 m, 115 kg) | stairs up | 0.84 | 7 | 6 | 0.125 | 0.02 | 3.37 | -7.67 | M5_ZMP×1 M9_JOINT×5 M11_JUMP×1 |

Reading: tall and heavy figures have fewer FAILs than every reference on both scenarios (flat 2 vs rig_b 7 and same-height mannequins 3–9; stairs 7–8 vs 9–10). The short figure is worse on the flat walk (20 vs 10 for a 1.52 m mannequin) and **collapses on the stairs** (pelvis 0.04 of rest), as the Mixamo-style armature through the same import path collapses on both scenarios. The test asserts contact integrity and therefore fails on the short figure's stairs clip; the cause is the planner (below), not a contact or sole defect of the figure.

## Planner collapse (open, outside this track's files)

Over the first 40 T35 figures (6 m flat walk) the planner keeps the pelvis up for 20 and collapses it to the floor for 20 (list in t35.md); the motion lint reports no posture failure for them. The outcome flips with small changes of the character (age 30 vs 40 at the same height; the hips-joint fix moved which figures collapse), and the frame-0 hips `loc` reaches hundreds of metres — a numerical failure in planning, not a rig mapping error (engine FK of the clip and our skinning agree to 1e-3 m). Reproduction: `cargo run --release -p forma-figure --example walk_repro`.
