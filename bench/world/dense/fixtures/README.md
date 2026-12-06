# Referee fixtures (dense track)

Reproduce the smooth-shaded instanced bolt check against the Mitsuba referee
(`../verify/scripts/referee_direct.py`; pip `mitsuba`, `bpy` for Cycles). From a scratch directory:

1. `dense-bench export warehouse exp_w --frames 1`, then set the sun angle to 0 and the world
   radiance to 0 in `exp_w/scene.json` and `exp_w/params.txt` (delta sun only, direct light).
2. `bolt_fixture.py exp_w exp_id id` and `bolt_fixture.py exp_w exp_rot rot`: the floor plus one
   `bolt0` scaled ×25 in front of the camera, unrotated or rotated as in the warehouse.
3. For each: `referee_direct.py exp_X ref_X --step 1`; `dense-bench ours exp_X --mode two --spp 64
   --bounces 0 --frames 0 --img ours_X`; `cycles_dense.py exp_X rc.jsonl --spp 64 --bounces 0
   --frames 0 --threads 4 --img cyc_X`; compare interior pixels per class.
4. Full warehouse with a supersampled referee: set the export's camera resolution to 4× (1920×1080),
   run the referee, box-average 4×4 and compare pixels whose 16 sub-samples hit one class
   (`supersampled_compare.py`).

Measured 2026-12-06 (ours/referee, Cycles/referee): bolt ×25 unrotated 1.0007 / 1.0007, rotated
1.0005 / 1.5843; full warehouse, supersampled referee: bolts 1.022 / 1.604, racks 1.0009 / 1.0017,
bins 1.0016 / 1.0013, crates 0.9994 / 0.9993, floor 0.9999 / 0.9999.
