# Density: one figure at Catmull–Clark levels 0–3

Command: `cargo run --release -p forma-figure --example density` (male age=30 height=1.80m seed=5), single thread, 4-CPU machine at load average 1.6, 2026-12-05. Posed = elbow 90°, dual-quaternion skinning. Memory = bytes of positions, quads, UVs and weights.

| level | vertices | triangles | subdivide ms | DQS pose ms | memory MB | posed bounds finite | normals valid | max influences | max weight-sum error | volume L |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 13380 | 26756 | 1 | 0.5 | 1.6 | true | true | 8 | 4.4e-16 | 87.2768 |
| 1 | 53514 | 107024 | 25 | 1.6 | 6.1 | true | true | 8 | 4.4e-16 | 86.6163 |
| 2 | 214050 | 428096 | 124 | 6.7 | 24.7 | true | true | 8 | 4.4e-16 | 86.4521 |
| 3 | 856194 | 1712384 | 585 | 26.2 | 99.6 | true | true | 8 | 5.6e-16 | 86.4112 |

Gates: ≥ 200k triangles (level 2: 428,096) and ≥ 1M (level 3: 1,712,384) — met; posed bounds and normals valid at every level. Volume shrinks 0.98 % from level 0 to 3 (toward the limit surface). Picture: densities.png.
