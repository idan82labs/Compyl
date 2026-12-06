# Blender bridge round trip and the independent checker

Blender 5.3 as a Python module (`bpy`), CPU only, 2026-12-05.

## Round trip (`bench/world/figures/bridge_roundtrip.py`)

Figure `female age=34 height=1.68m mass=62kg seed=3` exported as `forma-figure/1`, created
by the fixed bridge command `figure.create`, saved, read back by `figure.pull`.

```
{"created": {"mesh": "fig", "armature": "fig_rig", "collection": "fig", "vertices": 13380, "faces": 13378, "bones": 163, "vertex_groups": 124, "materials": 1, "saved": "fig.blend"}, "max_vertex_m": 6.085399000432813e-08, "max_weight": 2.9787422750615633e-08, "max_bone_m": 5.650278629462586e-08, "max_roll_axis_deg": 0.04944363234176056, "faces_equal": true, "parents_equal": true, "result": "PASS"}
```

Gates: vertices ≤ 1e-5 m, weights ≤ 1e-6, bone heads/tails ≤ 1e-6 m — all met (Blender
stores float32; the residuals are its rounding). Bone roll: Z axes agree within 0.05°.

## Checker controls (`bench/world/figures/check_blend.py`, `make_controls.py`)

The checker reads only the .blend (no engine code): stature, mass estimate (closed volume ×
1010 kg/m³), weights, finger and toe chains by topology, joint centres inside the mesh
(5-ray majority), and Blender's own skinning at elbow 140°, knee 140°, wrist twist 80°.

| file | exit | stature m | mass est. kg | unweighted | finger tips | defects | deformation (Blender, preserve volume) |
|---|---|---|---|---|---|---|---|
| fig.blend | 0 | 1.680 | 62.2 | 0 | 10 | none | elbow_flex_140 dV -0.14%, knee_flex_140 dV -0.12%, wrist_twist_80 dV -0.00% twist 0.952 |
| broken_rig.blend | 1 | 1.680 | 62.2 | 0 | 10 | NO_ARMATURE_MODIFIER | elbow_flex_140 dV 0.00%, knee_flex_140 dV 0.00%, wrist_twist_80 dV 0.00% twist 1.000 |
| unweighted.blend | 1 | 1.680 | 62.2 | 1541 | 10 | UNWEIGHTED: 1541 vertices | elbow_flex_140 dV -0.17%, knee_flex_140 dV -0.12%, wrist_twist_80 dV -0.00% twist 1.000 |
| wrong_scale.blend | 1 | 16800.258 | 62171289219406.5 | 0 | 10 | SCALE: stature 16800.258 (expected 1.2-2.3 m; wrong units?); JOINTS_OUTSIDE: 64 deforming bone heads outside the mesh | elbow_flex_140 dV 0.09%, knee_flex_140 dV 1.38%, wrist_twist_80 dV 0.97% twist 1.000 |

Positive control passes; each negative control (armature modifier removed, one hand's
vertex groups deleted, ×100 scale applied) is flagged. The checker's mass estimate
(62.2 kg, single effective density) agrees with the engine's segment model (62.0 kg) to
0.3 %. The checker was first run with a 2-ray inside test and flagged the valid figure (its
hips joint was a skin vertex, as the asset defines it); that found a real defect, fixed in
the engine (hips joint at the hip-joint midpoint), and the checker moved to a 5-ray vote.

## Slice 2: a whole person (`forma-figure/2`)

`forma-figure person <dir> ann 2048 'female age=34 height=1.68m wearing="jeans, t-shirt, sneakers" hair=long_curly+auburn skin=light eyes=green seed=7'`
then `FORMA_BLENDER_PY=<venv>/bin/python bench/world/figures/person_roundtrip.py <dir>/ann.json <dir>`:

```
{"created": {"mesh": "ann", "armature": "ann_rig", "collection": "ann", "parts": ["ann_eyes", "ann_mouth", "ann_underwear", "ann_t-shirt", "ann_jeans", "ann_sneakers"], "hair": "ann_hair", "poses": 8, "vertices": 13380, "faces": 13378, "bones": 163, "vertex_groups": 125, "materials": 12, "saved": "ann.blend"}, "rest_max_vertex_m": 6.136968086713805e-08, "pose_max_m": {"neutral": 1.81e-07, "smile": 4.44e-07, "frown": 2.84e-07, "surprise": 3.43e-07, "blink": 3.47e-07, "jaw_open": 4.38e-07, "gaze_left": 1.81e-07, "gaze_up": 1.81e-07}, "result": "PASS"}
```

Every expression and gaze frame, keyed on the armature from the exchange's pose-bone
rotations, deforms the body within 4.4e-7 m of the engine's dual-quaternion skinning (gate
1e-4 m). Person build 1.2 s (body 161 ms, garments 89, hair 938 for long curly, rest 15);
export with 2048² maps 1.8 s; JSON 10.8 MB.
