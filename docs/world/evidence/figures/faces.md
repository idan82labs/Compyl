# Faces solved to the survey

`cargo run --release -p forma-figure --example faces -- 200` (2026-12-06): 200 sampled figures (seeds 5000–5199, half male). Targets: ANSUR II conditional mean on stature + a residual from the survey's covariance; measured on the final mesh (ANSUR II definitions, `face.rs`).

| dimension | mean abs error mm | max abs error mm |
|---|---|---|
| head breadth | 1.19 | 5.87 |
| head length | 0.27 | 11.76 |
| bizygomatic breadth | 2.46 | 10.65 |
| interpupillary breadth | 0.05 | 2.49 |
| menton-sellion length | 0.22 | 6.97 |
pairs 19900, smallest head-shape RMS difference 1.45 mm; build median 142 ms p95 215 ms

Means are within 2.5 mm; maxima are the population's tails, where a lever reaches its ±1 asset range (face levers are not extrapolated), and bizygomatic breadth, which follows head breadth because the cheek-bones target moves the front of the cheek, not the zygomatic arch. No two faces are alike: the closest pair of 19,900 differs by 1.45 mm RMS over the head.
