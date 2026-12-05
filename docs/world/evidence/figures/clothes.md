# Clothes, eyes and skin on one figure

Command: `cargo run --release -p forma-figure --example clothes` (female age=34 height=1.68m mass=62kg seed=3), dual-quaternion skinning for body and garment, 2026-12-05.

tights: 2674 vertices 2650 quads; body quads hidden 5486 of 13378; eyes 1064 vertices; fit+cull 88 ms

| pose | angle | hidden skin vertices outside the garment | max outside mm |
|---|---|---|---|
| rest | - | 0 | 0.00 |
| elbow_flex | 0 | 0 | 0.00 |
| elbow_flex | 35 | 0 | 0.00 |
| elbow_flex | 70 | 0 | 0.00 |
| elbow_flex | 105 | 13 | 9.24 |
| elbow_flex | 140 | 23 | 7.32 |
| knee_flex | 0 | 0 | 0.00 |
| knee_flex | 35 | 1 | 0.50 |
| knee_flex | 70 | 2 | 3.90 |
| knee_flex | 105 | 22 | 48.31 |
| knee_flex | 140 | 35 | 48.68 |
| shoulder_abd | 0 | 18 | 23.29 |
| shoulder_abd | 50 | 1 | 0.19 |
| shoulder_abd | 100 | 3 | 2.69 |
| shoulder_abd | 150 | 12 | 7.94 |
| hip_flex | 0 | 0 | 0.00 |
| hip_flex | 55 | 0 | 0.00 |
| hip_flex | 110 | 34 | 18.79 |
| wrist_twist | -80 | 11 | 39.50 |
| wrist_twist | -40 | 0 | 0.00 |
| wrist_twist | 0 | 0 | 0.00 |
| wrist_twist | 40 | 0 | 0.00 |
| wrist_twist | 80 | 6 | 42.58 |

A hidden skin vertex pokes through when its outward normal ray no longer meets the garment within 5 cm but the inward ray does (depth = that distance). Rest and moderate poses: 0. Deep flexion and full adduction: skin-on-skin intersection (see t35.md) carries the hidden skin through the other limb's garment — the same cause as the intersection gate miss.
