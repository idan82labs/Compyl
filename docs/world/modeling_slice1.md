# Modelling, slice one — what an agent can say, see and check

The first vertical slice of `docs/world/MODELING.md`. It covers the language fixes, parts as objects,
`look` under `ask`, the G and P critics, named finishes, and `shot` on kernel-built models. It is
measured against trial zero (`bench/world/modeling/trial0/RESULTS.md`). Numbers carry the machine
load next to every timing, because the four cores were shared at a load of 10–26 throughout.

## 1. What the agent can say

### Language (Forma-Pipe), fixed traps

Tests are in `crates/forma-lang/tests/lang_slice1.rs` (11 tests). Every error names the line,
the construct and a one-line `fix:`.

| Trap in trial zero | Now |
|---|---|
| No list concatenation | `xs + ys`, `xs + [p]`, `xs[i]` (negative indices too), `len`, `min`, `max`, `sum`. Out-of-range indices say the valid range. |
| No `//` comments | `//` and `#` both comment to the end of the line, outside strings. |
| 2,048 macro-call cap | Replaced by a work budget of 20 M steps and 200 k calls. Recursion is detected and named. A depth of 16 stays: 32 overflowed the stack. |
| `bevel` fell back to a chamfer | `fillet(edges, r, segs=6)` is a true rolling-ball fillet on convex and concave edges; `bevel(segs≥2)` is the same fillet. Where a fillet is impossible it says where, and the largest radius that fits. It never substitutes a chamfer (`segs=1` is the only chamfer, by request). |
| Linear-only `loft` | `loft(..., smooth="c1"\|"c2", steps=)` passes through every section (Catmull–Rom C1 or natural-cubic C2). |

Five more traps were fixed. The evidence for each is in `trial0/ours/iterations.log` and `pot.fp`.

- **Profile builders.**
  - The builders are `circle`, `ellipse`, `rrect(w, d, r)`, `ngon(n, flat=across_flats, r=corner)` and `squircle`.
  - Trial zero spent evals 1–3 hand-building a rounded octagon (a `def oct` macro, the "floor-trick octagon" that hit the call cap) and a `def sq` squircle for the handle section (eval 12).
  - A flat of `ngon(flat=)` faces +x.
- **`extrude2d(..., plane="xy"|"xz"|"yz")`.** The spout slant was cut with *rotated* `extrude2d` cutters (eval 6), after the first cut landed in the wrong place (eval 5).
- **Boolean no-op warnings.** A `cut` that removes nothing, and a union of parts that do not touch, now warn with a fix. The misplaced cut of eval 5 evaluated "OK", and the fault was found only at the next look.
- **Degree trigonometry and polar points.** `sind`, `cosd`, `tand`, `polar(r, deg)`. Trial zero's polygon macros compute angles as `pi / 4 * (i + 0.5)`.
- **Unit literals.** `12mm`, `3.5cm`, `150ml`, `0.2l` convert to the scene unit.
  - A metre default with millimetre dimensions is a silent factor-1000 error, and capacities need a volume unit.
  - This one is a predicted trap, not observed in trial zero.

### Parts as first-class objects

Every top-level assignment is a part. Each part has:

- a frame (rigid `world_from_local`);
- a parent: the first part it relates to;
- named connectors (origin, axis, ref):
  - automatic: `top`, `bottom`, `center`, `axis`, `±x`, `±y`;
  - user-defined: `connector(name, at, axis, ref)`;
- relations, kept as data `{kind, part_a, connector_a, part_b, connector_b, params, contact, free_kind, free_axis, range}`. The relation kinds are:
  - `on(part[.conn], gap)`
  - `attach(part.conn, at, gap, spin)`
  - `flush(part.conn, gap)`
  - `coaxial(part[.axis])`
  - `through(part)`
  - `hinge(part.conn, range=(a,b))` and `slide(part.conn, range)`, which record their free axis and range
  - `onto(part, az, z, gap, at)`, which raycasts onto a surface
- a finish: `finish(name, knob=…, seed=, color=)`;
- an optional capacity: `capacity(150ml, fill=z)`.

Parameters are `param NAME = 84mm in 70mm..100mm`, with unit and range. A value outside the range is an error with a fix.

All of this is exported as the `forma.model/1` sidecar (`forma_core::model::ModelInfo::to_json`), with one mesh per part, for the mech track.

Old programs keep working. `on(base)` with a bare part keeps its meaning, and the upstream lang and core suites are unchanged and green.

Tests: `crates/forma-lang/tests/parts_slice1.rs`.

### Delta edits

`world edit` takes one of three forms:

- `set NAME = v` keeps a param's range;
- `NAME = …` replaces or appends a definition;
- `drop NAME` removes one.

Statements are keyed by the name they define. Only statements whose inputs changed are evaluated again; `def` lines always run again but are not counted.

| Measured (`delta_slice1.rs`) | Value |
|---|---|
| Edit size vs resending the program | 16 / 344 chars = **4.7 %** (target ≤ 15 %) |
| Re-evaluation | 21.9 ms incremental vs 138 ms full (debug build, load ≈ 12) |

The reply names the statements it re-evaluated. A cold process (one CLI call per command) evaluates the whole program and says `(cold: whole program)`. The saving is in-process: the MCP server holds the models.

## 2. Reply formats and token counts (tokens ≈ chars / 4, `surface::approx_tokens`)

### `ask look`

The sketch is one header line plus one line per part. For the moka pot (7 parts) it is **1,276 chars ≈ 319 tokens** (target ≤ 400).

```
MODEL pot.fp r8 mm 7 parts 88.1x134x143 mass 321g~ com(0.602,4.55,70.1) views front 0.616:1 side 0.939:1 top 0.656:1
boiler 83.9x83.9x65.8 at(0,0,32.9) cast_aluminium 129g~ wall 2.2~ edges sharp 55.2 sym mx,my,r8 fill 94/94/82% | collector touch, valve through 0.788~
collector attach(boiler.top) 79.9x79.9x62.2 at(0,0,96.9) cast_aluminium 105g~ wall 2.2~ edge r0.591~ sym mx,my,r8 fill 93/93/82% | handle through 2.01~, lid touch, spout through 1.34~
…
~ estimated (samples, density table), rest exact; mm; edges sharp = length of unrounded convex edges; fill = silhouette share of bbox front/side/top
```

Each part line carries:

- bbox and centre;
- relations;
- finish and mass;
- wall thickness, min/median;
- sharpest edge: the length of perfectly sharp convex edges, or else the tightest rounding radius;
- symmetry;
- silhouette fill per view;
- contacts and gaps (`touch`, `through d`, `gap d`, `overlap d`).

The header carries the total mass, the centre of mass and the silhouette proportions.

Provenance: `~` marks an estimate; everything else is exact. The JSON form carries `how` on every number.

The other `look` forms:

- `look part <name>`: connectors, relations and edge statistics (≈ 60–120 tokens).
- `look section [part] z=<h>`: section loops with size, area and wall at that height. Example: `boiler: 2 loops 80.1x80.1 area 5299; 75.7x75.7 area 4736 wall 2.2..2.21` (≈ 30 tokens).
- `look dist <a> <b>`: signed gap and the two closest points (≈ 25 tokens).
- `look image [view]`: a labelled preview PNG from the in-process rasteriser.
  - Pot: **0.107 s at load 26.1** (960×720), 0.025–0.036 s at load 15–16 for the hammer. Target ≤ 5 s at load ≤ 4 is met; the load was never ≤ 4 while I measured.
  - The reply is one line with the path, the seconds and the load (≈ 45 tokens).
- `look delta [view]`: a before/after sheet against the program before the last `world edit`.
  - The before-version is kept on disk (`work.before.fp`), so it also works in a new process.

### `ask critique`

One line per finding, as `SEVERITY CODE subject: message [provenance] -> fix`, then a count line. A clean model replies in one line (≈ 18 tokens). The pot today gives 2 lines (≈ 66 tokens):

```
WARN G_RAZOR boiler: has 55.2 mm of perfectly sharp convex edges (72 edges) -> | fillet("convex", 0.8) — cast aluminium … parts have edge radius about 0.8 mm
critique: 0 fail, 1 warn over 7 parts (G geometry, P physics)
```

## 3. Critics and their controls

Findings use the existing `Finding` shape: stable code, value, limit, unit, message, one-line fix, and provenance. Gravity comes from `WorldRules::gravity`.

The controls are in `crates/forma-world/tests/model_critics.rs`:

- 20 seeded clean models and 20 seeded defects per critic;
- seeds via `rng::Rng`;
- a clean model counts as a false alarm if **any** finding fires on it, not only the critic under test.

| Code | Checks | Seeded defect | Caught | False alarms |
|---|---|---|---|---|
| G_OPEN | watertight | one face removed | 20/20 | 0/20 |
| G_SELF_X | self-intersection (faces ≤ 40 k) | a box pushed into the cap's own mesh | 20/20 | 0/20 |
| G_THIN | wall below the process minimum | shell 0.4–1.3 mm on cast Al (min 1.5) | 20/20 | 0/20 |
| G_RAZOR | exposed perfectly sharp convex edges | base fillet removed | 20/20 | 0/20 |
| G_FLOAT | touches nothing | ball 80–200 mm away | 20/20 | 0/20 |
| G_NO_CONTACT | a touch relation that does not touch | post lifted 0.5–8 mm | 20/20 | 0/20 |
| G_OVERLAP | interpenetration not declared `through` | post sunk 0.5–4 mm | 20/20 | 0/20 |
| P_TOPPLE | centre of mass over the support hull under gravity | heavy cap moved 70–160 mm out | 20/20 | 0/20 |
| P_HINGE | 25-pose sweep of the hinge range | hinge axis reversed (lid swings into the box) | 20/20 | 0/20 |
| P_CAPACITY | liquid held below the fill line (priority-flood voxels) vs the stated capacity | capacity ×0.5–0.85 or ×1.15–2 | 20/20 | 0/20 |
| P_MASS | implausibly heavy solid part (cast, moulded, fired and blown processes) | solid cast-Al block 50–90 mm | 20/20 | 0/20 |

There is also a positive-only control: solid polished steel blocks (forgings, hammer heads) raise no `P_MASS` in 20/20 seeds.

Every critic meets the targets (≥ 95 % of defects caught, 0 false alarms). Read the rates with these caveats:

- The defects are clearly past the limits. Detection near the limits, such as a 0.1 mm lift or a 3 % capacity error, is not measured.
- The clean models come from two templates.
- `P_NO_FINISH` is not controlled.

Two critic rules were changed after the controls and the dry run showed them wrong. Neither change loosened a limit to pass a control:

- `P_MASS` flagged a solid steel hammer head as "should be hollow". Machined, rolled and forged parts are now out of its scope, and its defect control uses a cast part.
- `G_NO_CONTACT` flagged a handle seated 0.85 mm into a wall when 1 mm was asked. A negative `gap` now means "seated", and any overlap counts as contact.

## 4. Finishes

There are 14 named finishes: `forma_core::finishes::FINISHES`, sources in `SOURCES`. The agent names a finish and turns 0–1 knobs with a seed. It never sets a roughness.

| Finish | Process | Base colour (linear) / metallic | Roughness | IOR | Density kg/m³ | Edge (process) | Own knobs | Sources |
|---|---|---|---|---|---|---|---|---|
| cast_aluminium | cast | 0.913, 0.922, 0.924 / 1 | 0.42 | — | 2680 | 0.8 mm cast fillet | pits | hoffman13, toolbox, nadca, burley12 |
| brushed_aluminium | machined | 0.913, 0.922, 0.924 / 1 | 0.28 | — | 2700 | 0.2 mm chamfer | grain | hoffman13, toolbox, iso13715 |
| polished_steel | rolled/ground | 0.62, 0.60, 0.58 / 1 | 0.08 | — | 8000 | 0.3 mm ground | — | hoffman13, toolbox, iso13715 |
| brushed_steel | rolled/ground | 0.62, 0.60, 0.58 / 1 | 0.30 | — | 8000 | 0.3 mm | grain | hoffman13, toolbox, iso13715 |
| brass | machined | 0.887, 0.789, 0.434 / 1 | 0.22 | — | 8500 | 0.2 mm chamfer | tool_marks, tarnish | pbdb, toolbox, iso13715 |
| copper | rolled | 0.955, 0.638, 0.538 / 1 | 0.15 | — | 8960 | 0.3 mm spun | tarnish | hoffman13, toolbox |
| phenolic_black | moulded | 0.018, 0.017, 0.016 / 0 | 0.38 | 1.62 | 1350 | 0.5 mm moulded | — | matweb, moulding |
| abs_matte | moulded | 0.40 grey, tintable / 0 | 0.62 | 1.54 | 1050 | 0.4 mm | texture | matweb, moulding |
| abs_gloss | moulded | 0.40 grey, tintable / 0 | 0.14 | 1.54 | 1050 | 0.4 mm | — | matweb, moulding |
| rubber | moulded | 0.025 / 0 | 0.78 | 1.52 | 1150 | 0.5 mm | — | pbdb, matweb |
| glazed_ceramic | fired | 0.80, 0.78, 0.74, tintable / 0 | 0.06 (coat) | 1.50 | 2400 | 1.0 mm glaze-rounded | pooling | matweb |
| clear_glass | blown | transmission 1 | 0.0 | 1.52 | 2500 | 1.0 mm fire-polished | — | pbdb, toolbox |
| oak | cut wood | 0.42, 0.27, 0.14 / 0 | 0.48 | 1.53 | 700 | 0.5 mm sanded arris | grain | toolbox, iso13715 |
| painted_metal | painted | 0.05, 0.12, 0.35, tintable / 0 | 0.30 (coat) | 1.50 | 7850 | 0.5 mm under paint | orange_peel | toolbox |

Every finish also takes `wear` and `fingerprints`. Source values marked "recalled" in `finishes.rs` come from the cited compilations, recalled from memory. I did not re-measure them, and nothing was downloaded.

The finishes are realised in two places.

**Cycles.** One new fixed bridge command pair, `model.build` and `model.render`, lives in `blender/forma_bridge/model.py`. `model.build` builds each part's material with `finishes.build`, a fixed node graph parameterised only by the finish record, the knobs and the seed. The graph contains:

- roughness mottling;
- linear or circular brushing;
- oak rings, running along the part's longest side;
- Voronoi casting pits;
- orange peel;
- wear from Pointiness;
- fingerprints;
- shading Bevel at the process edge radius;
- bump.

The agent never authors a node or any Python.

**Our renderer.** It uses a constant approximation (base colour, metallic, mean roughness), flagged `Estimated`. The preview has no textures, reflections or shadows, and says so in its JSON (`renderer`).

## 5. `shot` on kernel-built models

`shot` now accepts a `.fp` session:

- `shot preview [view]` uses the in-process rasteriser.
- `shot final [view] spp= res=` uses Cycles with the `studio_shot.py` rig, copied into `model.py`: same lights, backdrop, views and depth of field on hero. Output is capped at 1280×720.

The E2E test (`crates/forma-world/tests/model_e2e.rs`) runs program → look → critique → edit → `look delta` → critique of a seeded fault → preview → Cycles final (320×180, 8 spp) and checks the PNG. The final step runs only when `FORMA_BLENDER_PY` is set; it was set here and the test passed.

Final render timings:

| Image | Time | Load |
|---|---|---|
| Pot hero, 1280×720, 128 spp | 601 s | 16.6 |
| Hammer hero, 1280×720, 128 spp | 337 s | 15.6 |
| Hammer hero again (wood fix), same settings | 365 s | 24.9 |
| Hammer front, 960×540, 64 spp | 113 s | 17.4 |

## 6. Trial one, dry run

I rebuilt both objects myself; this was not a fresh agent. Each image is a Cycles final through `shot`. The sheet is `docs/world/evidence/modeling/contact_sheet.jpg`, with trial zero's published pair on top.

The pot cells are centre-cropped to 75 %. Trial zero's panels show the same rig's object about 1.34× larger, which matches a 960×540 crop of a 1280×720 frame. That is inferred from the object sizes; the script that built the sheet is not in the repository.

The other evidence files are:

- `trial1_pot_hero.jpg` and `trial1_pot_front.jpg`: the pot finals;
- `trial1_pot_preview.jpg`: the labelled raster preview;
- `trial1_pot_delta_wall.jpg`: `look delta` after `world edit set wall = 2.4mm`, made in a new process;
- `trial1_hammer_hero.jpg`: the hammer final.

**Plainly: the trial-one pot image is not better than either trial-zero entrant.**

- Its shape is simpler: a tab spout with no pouring lip, a slab handle, no waist band and no hinge knuckle.
- Its aluminium reads whiter and flatter.

The gains of this slice are in the process, not yet in the picture:

- a program 2.2× shorter (1,853 vs 4,050 chars);
- a look and critique loop that costs a few hundred tokens instead of a Cycles render;
- critics that caught real faults while I built these models:
  - in the pot, the lid hitting the handle at 66.7° of a 0–100° hinge range;
  - in the E2E kettle, a body left solid under a stated capacity and a hinge axis inside the rim;
- `shot` working on kernel models.

| | Moka pot (`bench/world/modeling/trial1/pot.fp`) | Claw hammer (`trial1/hammer.fp`) |
|---|---|---|
| Program | 1,853 chars ≈ 463 tokens (trial zero A: 4,050 chars) | 1,123 chars ≈ 281 tokens |
| Parts, params | 7 parts, 5 params | 2 parts, 2 params |
| Logged calls | 31: 12 opens, 6 looks, 6 critiques, 3 previews, 4 finals | 27: 12 opens, 2 looks, 8 critiques, 3 previews, 2 finals |
| Failed evals | 2, both modelling errors answered with a fix (fillet radius > 0.77, `onto` height outside the part). **0 lost to language limits.** | 3: a reserved name (`len` shadows a built-in, fix given — a language rule, **1 eval**), a fillet radius, a fillet after a union that folds |
| Tokens read back (all replies) | 2,573 | 1,299 |
| Final critique | 0 fail, 1 warn (G_RAZOR, 55 mm of boiler inner rim) | 0 fail, 0 warn |

**Tokens-equivalent.** This is the agent's input and output on the surface, not its reasoning: 12 full program sends × 463 + 2,573 read back ≈ 8.1 k tokens for the pot. A delta edit is about 5 % of a program send, so `world edit` would cut the sends further. That cannot be compared with trial zero's 124.6 k: the 124.6 k counts all agent tokens, reasoning included. **The ≥ 40 % fewer-tokens target is unverified until a fresh agent runs the ask.**

What separates each image from a photograph:

- **Pot hero/front.**
  - The shape is a correct octagonal two-chamber pot, but the spout is a flat tab, not a pouring lip.
  - The lid has no hinge knuckle, the handle is a plain swept bar, there is no funnel, filter or gasket, and the lower body has no waist.
  - The aluminium reads too white and too uniform at this distance. Mottling and pits show only on the front view.
  - Edges are still visibly perfect on the boiler's inner rim.
  - There is no contact shadow detail, dust or ambient occlusion from a real kitchen, and the studio is plain grey.
- **Hammer hero.**
  - The proportions read as a claw hammer, but the head is a union of primitive blocks: no forged transitions, no bevelled cheek, no claw notch visible.
  - In the first final, the oak rings ran across the handle. This is fixed: rings now follow the part's longest side, and the second final shows it.
  - The head's polish reflects only the studio, so it reads as chrome. There are no hammer marks, scale or engraving.

## 7. Limits

These are known and not hidden.

- **Fillets.**
  - Shelled round lofts keep some sharp convex edges on their inner rims (boiler: 72 edges, 55 mm), and G_RAZOR flags them.
  - Fillets after a boolean often fail with "folds back"; fillet the pieces, then union.
  - A fillet that does not fit says the largest radius that would.
- **Placement.** There is no `rest`/settle operator. Laying the hammer on its side needed a hand-computed tilt and still toppled, because the real resting pose is three-point. I chose standing on its head.
- **Incremental evaluation** is only in-process. The CLI is one process per call, so every CLI call is cold.
- **The preview** has no shadows, reflections or textures (`Estimated` look, exact geometry).
- **Cycles finals** take 2–10 min at load 15–17.
- **Finish parameters** are from cited compilations recalled from memory, not re-measured. There are no textures, scans or HDRIs (that is the materials track).
- **Critic controls** are coarse; see §3.

## 8. Next slice, in order

1. **SDF/subdivision kernel** for organic transitions (pot waist, forged hammer neck, pouring lips), which polyhedral booleans and fillets cannot make. This includes fillets on boolean results.
2. **Archetypes** (vessel, tool, hinge box, handle) as parameterised programs the agent starts from.
3. **`fit`** of params to targets (bbox, mass, capacity) with CMA-ES, plus a `rest` operator that settles an assembly under `WorldRules::gravity`.
4. **Textures** via the materials track: finishes keep their names and knobs and gain measured maps.
5. **A fresh-agent trial one** to measure G1 tokens and turns against trial zero.
