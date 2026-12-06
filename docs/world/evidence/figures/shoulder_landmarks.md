# Shoulder landmarks: ours vs the referee's, for the verifier to rule

Open finding: on held-out real rows the referee's `biacromial_30` agrees with the survey for
men (within ±2.5 %) but reads women +10…+13 %; `acromion_radiale_30` −10 % for women.

**Our landmark** (`measure.rs`, `Landmarks::skin_acromion`): the bony acromion is estimated
from the glenohumeral joint centre (the asset's skeleton), then the landmark is the highest skin
vertex within 12 mm horizontally of that estimate (the palpation point on the skin). Stated
error ±5 mm per side, ±7 mm on the breadth. The solver puts this breadth on the survey's
biacromial breadth.

**The referee's landmark** (`verify/measure_indep.py`, unchanged): in the coronal slab
|y − y_GH| < 2 cm, z between the GH centre and 10 cm above it, x beyond half the GH's x, the
skin vertex maximising `0.5·x + 0.866·z` — the point whose outward normal is 30° from
vertical (`biacromial_30`; the 45° variant `biacromial` maximises x + z).

**Why they part on women.** Top-of-shoulder profile (highest skin point per 1 cm of x in the
slab, only points above the GH centre), left side, two held-out rows built by the engine:


**Row 135, female, 1.625 m, 66.5 kg** — survey biacromial 35.4 cm; ours 35.4 cm by construction (landmark at x ≈ 17.7 cm); referee biacromial_30 39.5 cm (x ≈ 19.7 cm), 45° 43.0 cm. GH centre x 16.0 cm, z 129.4 cm.

| x cm | top z cm | slope to next (°) |
|---|---|---|
| 10.5 | 135.1 | -51 |
| 11.5 | 136.3 | 14 |
| 14.5 | 135.6 | 19 |
| 17.5 | 134.6 | 29 |
| 19.5 | 133.5 | 35 |
| 21.5 | 132.1 | 59 |
| 22.5 | 130.4 |  |

**Row 5, male, 1.879 m, 97.8 kg** — survey biacromial 45.5 cm; ours 45.5 cm by construction (landmark at x ≈ 22.8 cm); referee biacromial_30 44.6 cm (x ≈ 22.3 cm), 45° 49.5 cm. GH centre x 20.5 cm, z 151.8 cm.

| x cm | top z cm | slope to next (°) |
|---|---|---|
| 9.5 | 161.7 | 63 |
| 10.5 | 159.7 | -59 |
| 11.5 | 161.4 | 41 |
| 13.5 | 159.6 | -43 |
| 14.5 | 160.6 | 19 |
| 17.5 | 159.6 | 17 |
| 20.5 | 158.6 | 27 |
| 22.5 | 157.6 | 35 |
| 24.5 | 156.2 | 57 |
| 25.5 | 154.7 | 30 |
| 26.5 | 154.1 | 59 |
| 27.5 | 152.5 |  |

Reading: where the top of the shoulder falls at close to 30° over several centimetres (the
women's rounded cap from about 17 to 22 cm), the 30°-normal point is not determined — `0.5·x +
0.866·z` is nearly constant along that stretch and the maximum lands at its lateral end, on the
deltoid. Our point sits where the flat top ends. Which definition matches the survey's
palpated acromion is the verifier's call; we have not moved our landmark toward the referee's.

