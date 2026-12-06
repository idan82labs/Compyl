# Figures baseline: eight people for a Blender agent

Each person is one task. Deliver `person_<k>.blend` containing one skinned mesh driven by one armature (metres, Z up, facing -Y, standing on z = 0). Measured afterwards by `bench/world/figures/check_blend.py` (stature, mass estimate, rig validity, deformation).

Variant A: Blender with Python only (no add-ons). Variant B: the MPFB add-on may be used.

## person_0

An adult man, about 30 years old: stature 1.873 m, body mass 85.1 kg, shoulder (biacromial) breadth 42.9 cm, standing hip breadth 33.9 cm, crotch height 87.3 cm, upper-arm (acromion-radiale) length 35.4 cm, foot length 29.3 cm. Rigged for walking: spine, neck, head, arms with hands and five fingers, legs with feet and toes; every vertex weighted; joint limits anatomical. Neutral standing pose, arms relaxed. Dressed (slice 2): t-shirt, trousers and sneakers over underwear and socks, cloth not passing through skin in the standard poses; short hair; eyes with iris and cornea, teeth and tongue; the face posable to neutral, smile, blink and jaw open (one keyframe each, named by timeline markers).

Engine statement: `world make person_0 : person male vary=1 seed=1000 wearing "t-shirt, trousers, sneakers" hair=short`

## person_1

An adult woman, about 30 years old: stature 1.574 m, body mass 76.4 kg, shoulder (biacromial) breadth 35.0 cm, standing hip breadth 37.0 cm, crotch height 70.3 cm, upper-arm (acromion-radiale) length 28.2 cm, foot length 24.9 cm. Rigged for walking: spine, neck, head, arms with hands and five fingers, legs with feet and toes; every vertex weighted; joint limits anatomical. Neutral standing pose, arms relaxed. Dressed (slice 2): t-shirt, trousers and sneakers over underwear and socks, cloth not passing through skin in the standard poses; long hair; eyes with iris and cornea, teeth and tongue; the face posable to neutral, smile, blink and jaw open (one keyframe each, named by timeline markers).

Engine statement: `world make person_1 : person female vary=1 seed=1001 wearing "t-shirt, trousers, sneakers" hair=long`

## person_2

An adult man, about 30 years old: stature 1.717 m, body mass 72.1 kg, shoulder (biacromial) breadth 40.5 cm, standing hip breadth 34.3 cm, crotch height 79.8 cm, upper-arm (acromion-radiale) length 32.2 cm, foot length 26.5 cm. Rigged for walking: spine, neck, head, arms with hands and five fingers, legs with feet and toes; every vertex weighted; joint limits anatomical. Neutral standing pose, arms relaxed. Dressed (slice 2): t-shirt, trousers and sneakers over underwear and socks, cloth not passing through skin in the standard poses; short hair; eyes with iris and cornea, teeth and tongue; the face posable to neutral, smile, blink and jaw open (one keyframe each, named by timeline markers).

Engine statement: `world make person_2 : person male vary=1 seed=1002 wearing "t-shirt, trousers, sneakers" hair=short`

## person_3

An adult woman, about 30 years old: stature 1.556 m, body mass 68.9 kg, shoulder (biacromial) breadth 34.5 cm, standing hip breadth 36.3 cm, crotch height 73.7 cm, upper-arm (acromion-radiale) length 30.1 cm, foot length 22.9 cm. Rigged for walking: spine, neck, head, arms with hands and five fingers, legs with feet and toes; every vertex weighted; joint limits anatomical. Neutral standing pose, arms relaxed. Dressed (slice 2): t-shirt, trousers and sneakers over underwear and socks, cloth not passing through skin in the standard poses; long hair; eyes with iris and cornea, teeth and tongue; the face posable to neutral, smile, blink and jaw open (one keyframe each, named by timeline markers).

Engine statement: `world make person_3 : person female vary=1 seed=1003 wearing "t-shirt, trousers, sneakers" hair=long`

## person_4

An adult man, about 30 years old: stature 1.802 m, body mass 85.0 kg, shoulder (biacromial) breadth 42.7 cm, standing hip breadth 34.9 cm, crotch height 90.2 cm, upper-arm (acromion-radiale) length 34.6 cm, foot length 28.2 cm. Rigged for walking: spine, neck, head, arms with hands and five fingers, legs with feet and toes; every vertex weighted; joint limits anatomical. Neutral standing pose, arms relaxed. Dressed (slice 2): t-shirt, trousers and sneakers over underwear and socks, cloth not passing through skin in the standard poses; short hair; eyes with iris and cornea, teeth and tongue; the face posable to neutral, smile, blink and jaw open (one keyframe each, named by timeline markers).

Engine statement: `world make person_4 : person male vary=1 seed=1004 wearing "t-shirt, trousers, sneakers" hair=short`

## person_5

An adult woman, about 30 years old: stature 1.580 m, body mass 68.8 kg, shoulder (biacromial) breadth 36.4 cm, standing hip breadth 35.9 cm, crotch height 74.1 cm, upper-arm (acromion-radiale) length 29.7 cm, foot length 22.1 cm. Rigged for walking: spine, neck, head, arms with hands and five fingers, legs with feet and toes; every vertex weighted; joint limits anatomical. Neutral standing pose, arms relaxed. Dressed (slice 2): t-shirt, trousers and sneakers over underwear and socks, cloth not passing through skin in the standard poses; long hair; eyes with iris and cornea, teeth and tongue; the face posable to neutral, smile, blink and jaw open (one keyframe each, named by timeline markers).

Engine statement: `world make person_5 : person female vary=1 seed=1005 wearing "t-shirt, trousers, sneakers" hair=long`

## person_6

An adult man, about 30 years old: stature 1.882 m, body mass 96.1 kg, shoulder (biacromial) breadth 44.7 cm, standing hip breadth 32.9 cm, crotch height 92.6 cm, upper-arm (acromion-radiale) length 36.8 cm, foot length 28.7 cm. Rigged for walking: spine, neck, head, arms with hands and five fingers, legs with feet and toes; every vertex weighted; joint limits anatomical. Neutral standing pose, arms relaxed. Dressed (slice 2): t-shirt, trousers and sneakers over underwear and socks, cloth not passing through skin in the standard poses; short hair; eyes with iris and cornea, teeth and tongue; the face posable to neutral, smile, blink and jaw open (one keyframe each, named by timeline markers).

Engine statement: `world make person_6 : person male vary=1 seed=1006 wearing "t-shirt, trousers, sneakers" hair=short`

## person_7

An adult woman, about 30 years old: stature 1.710 m, body mass 65.4 kg, shoulder (biacromial) breadth 39.3 cm, standing hip breadth 33.9 cm, crotch height 85.6 cm, upper-arm (acromion-radiale) length 31.7 cm, foot length 23.9 cm. Rigged for walking: spine, neck, head, arms with hands and five fingers, legs with feet and toes; every vertex weighted; joint limits anatomical. Neutral standing pose, arms relaxed. Dressed (slice 2): t-shirt, trousers and sneakers over underwear and socks, cloth not passing through skin in the standard poses; long hair; eyes with iris and cornea, teeth and tongue; the face posable to neutral, smile, blink and jaw open (one keyframe each, named by timeline markers).

Engine statement: `world make person_7 : person female vary=1 seed=1007 wearing "t-shirt, trousers, sneakers" hair=long`

