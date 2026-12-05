# Trial zero — where the modelling kernel stands before MODELING.md is built

One ask (`../ASK.md`: an ultra-realistic stovetop moka pot), two fresh agents of the same model
and effort, one entrant each (n = 1 per arm). Same fixed studio and renderer for both
(`../studio_shot.py`: Cycles, 160 spp, denoised, AgX). The machine was shared (load 10–20), so wall
times are indicative only.

| | A — Forma-Pipe (`ours/pot.fp`) | B — Blender Python (`blender/build_pot.py`) |
|---|---|---|
| Total tokens (agent) | 124,620 | 118,253 |
| Tool calls | 34 | 31 |
| Wall time | 30.0 min | 36.3 min |
| Program size | 4,050 chars | 16,126 chars |
| Evaluations | 10 (3 failed on language limits) | 5 |
| Looks (renders inspected) | 4 | 7 |
| Result | 6 watertight parts, 147 × 93 × 157 mm | 144.5 × 98.3 × 164.6 mm |
| Self-rated realism | 6 / 10 | 6 / 10 |

![hero](hero_pair.jpg)
![views](views.jpg)

## Reading

- Both are recognisable, clean CG. **Neither is ultra-realistic.** B looks somewhat better: brighter
  facet reflections, procedural roughness and bump, a visible inner tube. A has flat constant
  materials (the kernel has no textures or procedural surface) and a clumsier spout.
- The program is 4× shorter in our language, but **end to end there is no token or time advantage**:
  the agent spent the savings finding the language's limits (no list concatenation, a 2,048
  macro-call cap, no `//` comments, `bevel` falling back to chamfer, linear-only `loft`) and
  iterating blind — it had no cheap way to see or measure the model between full renders.
- A kernel-built model cannot go through the product's `shot` tool at all (`shot` accepts only
  `.blend` sessions), so entrant A rendered through a side script. That gap is itself a finding.
- The `back` view in the sheets was shot from behind the backdrop wall (a studio-script bug, fixed
  after the trial: the wall now turns with the camera for side and back views). It affected both
  entrants equally and neither hero image.

This is the "before" for the modelling plan: markers G1–G9 in `docs/world/MODELING.md` are measured
against it. With one run per arm, differences of this size (5 % in tokens, 20 % in time) are inside
what a re-run could reverse; the qualitative gaps (surface detail, language limits, no look loop) are not.
