# Range of people (slice 2, D)

## Children 1–17 y (CDC 2000 growth charts, medians)

`cargo run --release -p forma-figure --example children`

| age y | sex | stature m (CDC median) | mass kg (CDC median) | worst solved residual | defects | ms |
|---|---|---|---|---|---|---|
| 1 | female | 0.738 (0.738) | 9.5 (9.5) | mass -0.28 % | 0 | 159 |
| 1 | male | 0.759 (0.755) | 10.3 (10.3) | mass -0.02 % | 0 | 88 |
| 2 | female | 0.852 (0.850) | 12.1 (12.1) | mass -0.01 % | 0 | 86 |
| 2 | male | 0.867 (0.865) | 12.7 (12.7) | mass -0.02 % | 0 | 82 |
| 3 | female | 0.939 (0.939) | 13.8 (13.9) | mass -0.16 % | 0 | 81 |
| 3 | male | 0.950 (0.950) | 14.3 (14.3) | mass -0.42 % | 0 | 74 |
| 5 | female | 1.077 (1.077) | 17.9 (17.9) | mass -0.32 % | 0 | 68 |
| 5 | male | 1.089 (1.089) | 18.4 (18.4) | mass -0.21 % | 0 | 95 |
| 7 | female | 1.215 (1.215) | 22.7 (22.8) | mass -0.07 % | 0 | 80 |
| 7 | male | 1.218 (1.218) | 23.0 (23.1) | mass -0.11 % | 0 | 107 |
| 9 | female | 1.329 (1.329) | 29.0 (29.0) | mass -0.11 % | 0 | 80 |
| 9 | male | 1.335 (1.335) | 28.5 (28.6) | mass -0.04 % | 0 | 82 |
| 11 | female | 1.440 (1.440) | 37.1 (37.2) | mass -0.30 % | 0 | 81 |
| 11 | male | 1.435 (1.435) | 35.9 (35.9) | mass -0.03 % | 0 | 92 |
| 13 | female | 1.572 (1.572) | 45.8 (45.8) | mass -0.11 % | 0 | 87 |
| 13 | male | 1.561 (1.561) | 45.6 (45.6) | mass -0.08 % | 0 | 82 |
| 15 | female | 1.619 (1.619) | 52.0 (52.0) | mass -0.14 % | 0 | 84 |
| 15 | male | 1.699 (1.699) | 56.3 (56.3) | mass -0.01 % | 0 | 79 |
| 17 | female | 1.629 (1.629) | 55.1 (55.1) | mass -0.14 % | 0 | 88 |
| 17 | male | 1.753 (1.753) | 64.5 (64.6) | mass -0.11 % | 0 | 138 |
worst solved residual 0.42 %

Adult survey dimensions (shoulders, hips, legs, arms, feet, girths) are left free for children; the asset's baby (1 y), child (11 y) and young targets give the proportions.

## Thin, average and very heavy adults: silhouette against the survey

`cargo run --release -p forma-figure --example silhouette`: chest, waist (at the survey's navel height) and buttock circumference against ANSUR II regressions on stature and mass (z = (ours − survey) / residual SD). The better fat lever: for BMI < 18.5 or ≥ 30 the solve carries these three girths as soft targets (2 cm units) with a separate chest lever, so fat sits where the population carries it; inside the typical range the asset's own blend is kept. Before, the very heavy figures were +2.2 to +4.9 SD at chest, waist or buttock.

| figure | BMI | chest cm (survey ± SD) z | waist at navel cm z | buttock cm z | flags |
|---|---|---|---|---|---|
| male height=1.80m mass=55kg | 17.0 | 88.0 (85.6 ± 3.2) +0.8 | 64.5 (67.9) -0.8 | 82.1 (85.0) -1.1 | plausible; levers at bound: belly |
| male height=1.78m mass=75kg | 23.7 | 101.9 (98.6 ± 3.2) +1.0 | 85.2 (84.6) +0.1 | 92.8 (96.0) -1.2 | plausible |
| male height=1.75m mass=105kg | 34.3 | 119.8 (118.2 ± 3.2) +0.5 | 111.7 (109.8) +0.4 | 111.4 (112.4) -0.4 | plausible |
| male height=1.75m mass=130kg | 42.3 | 134.9 (133.4 ± 3.2) +0.5 | 127.8 (129.3) -0.3 | 126.6 (125.5) +0.4 | plausible |
| male height=1.75m mass=150kg | 49.0 | 147.0 (146.2 ± 3.2) +0.2 | 140.3 (145.6) -1.2 | 138.2 (136.5) +0.7 | plausible; levers at bound: weight |
| female height=1.68m mass=45kg | 15.9 | 83.9 (76.4 ± 4.3) +1.8 | 61.9 (62.9) -0.2 | 83.2 (85.5) -0.8 | plausible; levers at bound: belly |
| female height=1.65m mass=62kg | 22.7 | 99.5 (89.6 ± 4.3) +2.3 | 80.8 (79.6) +0.2 | 93.7 (97.6) -1.3 | outside 2 SD (chest) |
| female height=1.62m mass=95kg | 36.2 | 115.8 (114.7 ± 4.3) +0.3 | 116.9 (111.1) +1.2 | 116.6 (120.9) -1.5 | plausible; levers at bound: weight |
| female height=1.62m mass=125kg | 47.6 | 140.8 (136.5 ± 4.3) +1.0 | 141.1 (138.3) +0.6 | 140.4 (141.5) -0.4 | plausible; levers at bound: weight,girth |

8 of 9 within 2 SD. The miss is the average 62 kg woman's chest (+2.3 SD): the asset's own female bust in the typical range, where girths are not solved.

## Elderly standing posture

`cargo run --release -p forma-figure --example elderly`: thoracic kyphosis 26° + 0.33°/y after 30 (Fon et al. 1980 age means, linear fit [estimated]), the excess spread over three thoracic bones, the neck extending by 80 % of it; a pose (`posture::stance`, exported as the `stance` pose), the rest pose and solved stature unchanged.

| figure | kyphosis ° (excess) | stance height loss mm | head forward mm | gaze pitch ° |
|---|---|---|---|---|
| female age=30 seed=61 | 26.0 (+0.0) | 0.0 | -0.0 | +0.0 |
| female age=55 seed=61 | 34.2 (+8.2) | 6.0 | 49.7 | -1.6 |
| female age=70 seed=61 | 39.2 (+13.2) | 14.5 | 78.4 | -2.6 |
| female age=85 seed=61 | 44.2 (+18.2) | 24.9 | 106.4 | -3.6 |
| male age=30 seed=62 | 26.0 (+0.0) | 0.0 | -0.0 | +0.0 |
| male age=70 seed=62 | 39.2 (+13.2) | 19.7 | 86.0 | -2.6 |
| male age=88 seed=62 | 45.1 (+19.1) | 33.8 | 121.4 | -3.8 |

## Limb difference

`limb=below_elbow_left|right` (half the forearm kept) and `limb=above_knee_left|right` (55 % of the thigh): the skin beyond the cut is folded onto a rounded stump (dome 0.55 × the local radius) so every index stays valid; the body is voxelised again; bones beyond are kept (engine roles) and excluded from the joint-depth check.

```
FIGURE fig male 35y 1.756m 83.4kg BMI 27.0 build=average seed=71 190ms
 mass kg [estimated: volume x Dempster density]: head 6.4 trunk 41.6 thigh 8.8 shank 3.8 foot 1.0 uarm 2.6 farm 1.0 hand 0.0
 rig 163 bones fingers 5x3 toes 5 weights<=8 normalised limits 70 defects 0
 limb below_elbow_left: 1.0 kg removed (mass above is the residual body); 20 bones beyond kept without skin
FIGURE fig female 40y 1.629m 59.6kg BMI 22.5 build=average seed=72 178ms
 mass kg [estimated: volume x Dempster density]: head 4.2 trunk 29.5 thigh 9.2 shank 3.4 foot 0.8 uarm 2.0 farm 0.8 hand 0.3
 rig 163 bones fingers 5x3 toes 5 weights<=8 normalised limits 70 defects 0
 limb above_knee_right: 7.1 kg removed (mass above is the residual body); 17 bones beyond kept without skin
```

Removed: below the elbow 1.0 kg (de Leva: hand 0.61 % + half forearm ≈ 0.81 % of 84 kg ≈ 1.2 kg); above the knee 7.1 kg (de Leva ≈ 8.5 kg; our thigh is light, see t35.md).

## Non-human biped: a ratite

`forma_figure::creature::ratite(height, mass)`: procedural, asset-free — long neck, digitigrade legs (femur, tibiotarsus, tarsometatarsus, toes), folded wings in the arm roles, tail; capsule and ellipsoid skin, rigid weights blended at joints, mass from the 1 cm voxel union × densities solved by the parts' radius. Engine path `forma-world/src/figure/creature.rs` (role mapper with every role given by construction). `cargo run --release -p forma-world --example figure_creature`:

```
ratite: height 2.100 m, mass 105.0 kg, 22 bones, 4160 vertices, part-radius scale 0.807
roles mapped: 20 (unmapped [], ambiguous 0, blockers [])
walk 6 m: 150 frames, pelvis rest 1.100 m, min 0.341 m (0.31 of rest), end pelvis at x -21475.35 m
```

The character is accepted (20 roles, none ambiguous) but the walk planner, built for plantigrade human gait, does not walk it: the pelvis drops to 31 % of its rest height and the clip's end position diverges (−21 km). Reported to the motion owner; `src/motion` is not this track's.
