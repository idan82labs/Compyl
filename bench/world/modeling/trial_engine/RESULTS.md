# Engine trial (T25): cutaway inline four, 97 frames

Ask: `../ASK_engine.md` (unchanged for every entrant). Judge: `../check_assembly.py --engine`
(tolerances fixed before any entrant was looked at) and the fixed studio.

## Blender baseline (an agent with Blender Python only) — measured 2026-12-05

| | |
|---|---|
| Parts / moving / joints | 334 / 221 / 229 (116 revolute, 89 fixed, 20 prismatic, 4 coupling) |
| Triangles | 1,164,528 (749,190 unique) |
| Agent cost | 171,398 tokens · 123 tool calls · 143.6 min · 12 build runs + 7 diagnostic scripts · 4 looks |
| Script | `blender_baseline/build_engine.py`, 76,588 characters |
| Independent checker | **0 FAIL, 12 WARN** (375.8 s) |
| Crank | 720.00°, step deviation 4.5e-5° (gate 0.05°) |
| Piston law | ≤ 2.9e-5 mm on all four (gate 0.10 mm), stroke 86.000 mm |
| Cam ratio | 0.5000; every valve opens once per cycle, lift 8.90 mm |
| Interpenetration | none between unjointed parts (24 frames checked) |
| Warnings | 8 valve springs change length by scaling (15–24 %); 4 pulley bolts overlap their pulley by 11.5 mm (no bores) |
| Self-rating | looks 7/10, motion 8/10 |
| Self-reported gaps | accessory belt static; no gaskets; sprocket chamfers dropped after a boolean fault; springs shorten by scale |

Pictures: `blender_baseline/hero_f0025.jpg`, `hero_frames.jpg`, `front_frames.jpg` (frames 1, 13, 25, 37, 49, 73).

This is a strong baseline: the motion is right at every frame and the model is dense. What it cost
is the opening for us — 76.6 thousand characters of procedural script, 2.4 hours, and motion that
is right only because the agent typed the slider-crank formula into keyframes itself (nothing in
the file knows it is a mechanism: change the stroke and every key is wrong).

To beat it on the same ask: 0 checker FAILs, at least the same density, ≥ 50 % fewer tokens
(≤ 85 thousand), and an edit test the baseline cannot pass cheaply (change stroke and rod length;
the mechanism must still be right without re-authoring motion).

## Correction to the checker, found on this entrant

The first run of the checker reported 19 FAILs on this file. Two independent methods (exact
boolean intersection volume; generalized winding number with an inside/outside control on the
block's own faces) showed none of the 11 penetrations existed, and the 8 "sliding part rotates"
failures were stretch misread as rotation. Causes, both in the checker:

1. The collision tree was built from polygons; concave n-gons with holes (what a boolean cutaway
   produces — the block has faces of up to 385 vertices) were fanned into triangles that covered
   the bores. Now Blender's own triangulation is used and "inside" is decided by the generalized
   winding number.
2. Rotation was read after normalising matrix columns, which turns a stretch along a tilted axis
   into a small apparent rotation. Now the rotation is the polar factor of the matrix.

Controls (`../check_assembly_controls.py`) were extended with the cases that would have caught
this — `ngon` (must pass), `ngon_crash` (must be caught), `stretch` (a size-change warning, not a
rotation failure) — and all ten variants behave as intended: `ok`, `ngon`, `stretch` 0 FAIL; `rod`,
`cam`, `valve_twice`, `order`, `crash`, `detach`, `ngon_crash` each caught by the named check.
Tolerances are unchanged.

## Ours

Not run yet: the mechanisms work is not merged. The entry is made by a fresh agent on the
unchanged ask once it is.
