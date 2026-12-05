# Realistic modelling for agents — build plan (v2, 2026-12-05)

Scope: only the part of the product that lets an LLM agent **create realistic, multi-part,
multi-layer models**. Physics, motion, rendering, effects and data generation keep their plans
(`PLAN.md` §1–§11); this document says where modelling plugs into them.

Status of the evidence: the kernel map is verified from the code. Prior art is in
`research/R15_generative_3d.md` and `research/R16_agent_modelling_loop.md` (each claim there is
marked verified or recalled; several 2026 benchmarks are preprints or self-reported). **[M]** =
measured here. Numbers marked *target* are goals, not results.

### What the literature says (R15, R16), and what it changed in this plan

| Finding | Numbers | Consequence |
|---|---|---|
| Relations beat coordinates | human-preference rank 0.706 vs 0.364, with LLM absolute coordinates no better than random (0.369); removing the solver drops in-bounds 94.9 → 14.1; removing the relation graph drops constraint score 88.9 → 3.2. All scene-level; the object-level version is our inference | part graph + solver stays the core (§3, §5.1) |
| Code beats raw meshes; the library's vocabulary sets the ceiling | raw-mesh LLMs top out near 500 faces in 8k context; edits through semantically named templates preferred 73–75 % over a geometry-only library; agents execute ≈ 100 % of Blender code yet the best shape similarity is 0.564 and the best agent fully passes 42 % of tasks at ≈ 79k output tokens each | archetypes with semantic names are the lever (§5.2) |
| Measurements beat pictures | numeric geometry feedback 0.102 point-cloud distance vs 0.132 (VLM checklist) vs 0.150 (renders); adding a render to a reasoning loop moved pass rate 0.480 → 0.485; best VLM 41.9 % vs humans 97.2 % on a spatial benchmark | `look` is text first (§6.1) |
| Looking and self-critiquing plateaus after 1–2 rounds | gains only when feedback gets more specific or compute goes to choosing among candidates | `fit` and `best_of`, not more rounds (§6.3) |
| Optimisation helps only on the right structure | ≈ 1 % gain from a wrong starting structure | structure first, numbers second |
| No single learned score is a reliable judge | best text-to-3D scorer agrees with humans 72.5 % pairwise; CLIP 66 %; two popular scores at chance; a normal-consistency check 83 % on geometry | **changed**: the semantic critic is reference-based and never judges alone (§6.2) |
| Tripo-class systems are pipelines of typed stages | dense geometry (2–5 M faces), separate low-poly model (≤ 50k triangles / 25k quads), separate PBR texturing, retopology, UV, part segmentation, rigging; $0.20–1.30 and 40–120 s per asset; outputs deleted after 7 days | **changed**: the generator adapter is per-stage with provenance per layer (§7) |
| Generated assets are not physically usable | no parts, no metric scale; generated part assemblies stay stable under gravity 0–2 % of the time without a physics repair step | the physical layer is ours to own (§3 L4, §8) |
| Latent editing exists but needs a GPU | encode → edit → decode leaves unchanged regions within Chamfer 0.005–0.018; every such model needs CUDA | Tier 1 only (§7) |

## 1. The problem, stated precisely

A triangle mesh is the worst medium for a language model: thousands of unnamed numbers, no
locality of meaning, every error global, nothing to point at when the picture looks wrong.
Today's agents therefore model by trial and error through a renderer. Published costs: 45.6
turns and 84.5k output tokens for the best previs score; $2.00 and 382 s per object (R9).

Three things are missing, and each has a counterpart we already built for motion:

| Missing | Motion counterpart (built) | Modelling answer (this plan) |
|---|---|---|
| A medium whose tokens carry meaning | `walk(to=…)` instead of keyframes | a layered asset written as parts, relations and semantic parameters |
| A judge that returns numbers, not pictures | motion lint + independent referee, validated on real mocap and injected defects | a critic stack (geometry, priors, embeddings), validated on real assets and injected defects |
| An optimiser that iterates so the agent does not | planner + `best_of` + whole-body projection | `fit`: the engine searches parameters against the critics |

Design rule carried over unchanged: **the agent chooses structure and intent; the engine sets
numbers, enforces rules, and reports itemised numeric findings with a fix.**

## 2. Where the kernel is today [verified from code]

Forma-Pipe is a good hard-surface base: named parts, exact booleans, bevels by edge selector,
sweep/loft/revolve, baked Catmull–Clark, strict validity checks, feature queries, text diffs, a
GBNF grammar for constrained decoding, a 485-token core reference.

Gaps for realism: no implicit/SDF modelling (no smooth blends, no organic forms); subdivision is
baked, creases are not stored; hierarchy is name paths only (vertices baked to world, no local
frames, no parent-relative placement); no dependency graph (editing a part does not update what
was built from it); no textures or detail layers; deformers are global; importers drop names,
hierarchy and UVs; `forma-world` flattens scenes (instances and groups dropped, one material per
body); strict mode rejects open surfaces.

## 3. The asset: six layers, one object

An **Asset** is a content-addressed stack. Each layer has its own compact text form, its own
provenance, and can be edited without touching the others.

| Layer | Holds | Written by the agent as | Produced by the engine |
|---|---|---|---|
| L0 Structure | part graph: typed parts, sockets (named frames), attachments, symmetry, repeats, joints with axes and limits; real units | `asm { … }`, relations, `joint` | solved placement, hierarchy with local frames |
| L1 Form | the shape of each part, in one of five form kernels (§4) | a form expression per part, or an archetype call | evaluated field or cage, then mesh at the requested level of detail |
| L2 Detail | bevel highlights, seams, stitches, panel lines, wear, cavities | `detail(...)` programs bound to parts | displacement and normal fields in the part's canonical parameterisation |
| L3 Surface | layered materials by name (substrate / coat / dirt / decals) | `mat(oak, wear=worn)` | textures, texel density, atlas (materials track, `PLAN.md` §11.2) |
| L4 Physical | mass, inertia, collision proxies, friction, stiffness, joint limits | nothing by default | from material density, wall thickness and geometry; exports MJCF/URDF through `idyn` |
| L5 Rig | skeleton, skin weights, blendshapes (characters) | `rig(humanoid)` | through the existing rig module |

Provenance extends the existing three labels with a fourth: `Generated { model, seed, prompt
hash }` for anything that came from a learned generator. It never upgrades to `Exact`.

## 4. Five form kernels (L1)

One language, five evaluators, chosen per part by kind. All produce the same thing downstream: a
watertight surface (or a declared open sheet) with a canonical parameterisation.

1. **Solid** — today's Forma-Pipe (CSG, bevel, sweep, loft). Hard-surface parts.
2. **Field** — new. Signed-distance modelling on a sparse narrow-band grid shared with the
   volumes track: primitives, smooth union/subtraction with a blend radius, skeleton-driven
   surfaces (`limb(path, radii)`: generalised cylinders and convolution surfaces), ellipsoids and
   capsules, twist/bend as domain warps. Interval bounds prune empty space. Meshing by dual
   contouring with sharp-feature preservation, then field-aligned quad-dominant remeshing. This is
   the organic kernel: bodies, animals, plants, handles, soft furniture.
3. **Cage** — new. A subdivision control cage with stored semi-sharp creases; the limit surface
   is evaluated at render and at collision time, not baked. Cages come from ops (`extrude`,
   `loop`, `bridge`), from fitting a Field part, or from `lift` (§8) — never typed vertex by
   vertex.
4. **Sheet** — panels with thickness and seams: garments as sewing patterns [R: GarmentCode-style],
   upholstery, tarps. Draped by the `soft` track, so cloth on a body is simulated, not sculpted.
   Strands (hair, fur, grass) are guide curves plus interpolation.
5. **Latent** — a part whose form is a code in a learned generator's latent space (§7), stored by
   content hash and decoded by the engine. The agent holds a handle, never the vector. A latent
   part can be *lifted* into kernels 1–3 for editing.

All five are differentiable with respect to their parameters by forward-mode dual numbers
through the evaluator (Rust generic over the scalar type; no ML framework). For a field
`f(x, θ) = 0`, a surface point moves along its normal by `−(∂f/∂θ) / |∇f|`; that gives exact
derivatives of silhouette, depth and normal images with respect to any parameter, which `fit`
(§6) uses.

## 5. The language: token efficiency as a specification

Forma-Pipe 2 is a superset of Forma-Pipe. Budgets are part of the contract and are tested.

**5.1 Structure, not coordinates.** Parts live in parent frames and attach by sockets and
relations solved by the existing relation solver (extended with `flush`, `coaxial`, `centered`,
`spaced`, `equal`, `sym`):

```
lamp = asm {
  base  = disc(r=90mm, h=18mm) | edge(top, r=4mm)
  stem  = limb([(0,0,0),(0,0,380mm),(120mm,0,500mm)], r=[9mm,7mm]) on base.top @center
  shade = revolve(bell(r0=40mm, r1=110mm, h=140mm), t=1.2mm) at stem.end facing down
  joint stem~shade = hinge(y, -40..40deg)
}
```

**5.2 Archetypes: one line for a whole object.** A library of parametric generators with
semantic parameters and real-world priors: `chair(style=windsor, arms=none)`. Omitted
parameters take the category prior's median. An archetype is an ordinary program in the same
language: `expand chair_1` reveals its part graph, and from then on it is edited like anything
else. Describing by difference is first-class: `stool = chair_1 but back=none, seat_h=0.65`.

**5.3 Edits are deltas on semantic paths.** `set chair_1.legs.r *= 1.2`,
`swap chair_1.back -> slatted(7)`, `move mug.handle up 8mm`. A dependency graph re-evaluates
only what changed; every node is memoised by the hash of its op, arguments and inputs. Nothing
is ever restated.

**5.4 Latent operations by name.** `vary(a, 0.3, seed=4)`, `blend(a, b, 0.5)`,
`more(a, "ornate")`, `regen(a.armrest, "curved, padded")`. Vectors stay in the engine.

**5.5 Budgets** (*targets*, measured with the tokenizer already used for the spec test):

| Item | Budget |
|---|---|
| Core reference in the tool schema | ≤ 900 tokens (unchanged); modelling topics load on demand |
| An archetype instance | ≤ 25 tokens |
| A novel 10-part object | ≤ 400 tokens |
| One edit | ≤ 20 tokens |
| `look` text reply | ≤ 200 tokens |
| `look` image | one 768×512 sheet (≈ 525 image tokens [R: w·h/750]) only when asked |
| Accepted asset, end to end | ≤ 1,500 output tokens median, ≤ 6 turns (baseline 84.5k / 45.6) |

Constrained decoding keeps syntax errors at zero (the grammar file already exists).

## 6. Seeing, judging, fitting

**6.1 `look` — what the agent is shown.** Text first: a *sketch* with overall dimensions, the
part table (size, attachment, material), symmetry, mass, stability, and each proportion's
z-score against the category prior. Images on request, always annotated: a six-view sheet with
part-colour overlay and numbered marks, dimension call-outs, a cross-section, a silhouette, a
before/after sheet with the changed region outlined, and a reference overlay (onion skin plus
silhouette IoU) when a reference image exists. Rendered by the engine's proof path [M: 0.9 s
proof, 0.28 s label pass today]; *target* ≤ 300 ms warm.

**6.2 Critics — the "vectors".** Four families, each returning located numeric findings with a
fix, each validated before use on positive controls (real scanned and artist assets must pass)
and negative controls (injected defects must be caught), exactly as the motion judges were.

| Family | Checks | How | Cost *target* (4 CPU cores) |
|---|---|---|---|
| G geometry (exact) | manifold, self-intersection, thin walls, part interpenetration, attachment gaps, symmetry error, rest stability | kernel invariants + physics oracle | ≤ 50 ms |
| P priors (statistical) | absolute size, part proportions, part counts against real-object distributions per category | tables built from annotated datasets [R: PartNet, ABO, GSO, 3D-FUTURE] | ≤ 1 ms |
| S semantics (embedding) | perceptual distance to a **reference image** from matched views, silhouette IoU, a patch heat-map of where they differ; shape-embedding similarity for retrieval | self-supervised image features (DreamSim, DINOv2-S) through ONNX Runtime — published at < 1 s on CPU for 4 views, to be re-measured here; a 3D-native encoder (Uni3D) for retrieval only. Text–image similarity alone agrees with people only 66 %, so it is not used as a judge | ≤ 1 s for 4–8 views |
| A realism | distance of render features to real photographs of the category; flat-shaded or untextured regions; baked-lighting detection on generated textures | feature-distribution distance per category | ≤ 1 s |

Example finding: `MODEL_PROPORTION chair_1.legs.r 11 mm, prior 18–30 mm (z −2.4) fix: set chair_1.legs.r=20mm`.

The reference image is part of the design: when the request has none, a text-to-image model
(or a retrieved photograph) supplies one, the agent confirms it in one turn, and from then on
the target is concrete and measurable.

An asset is **accepted** when G is clean, every P z-score is within 2 or declared intentional,
and S passes thresholds calibrated on the positive controls; a vision-model checklist runs once,
at the accept gate only. No learned score is trusted alone (best published agreement with
people: 72.5 %), which is why G and P exist.

**6.3 `fit` — the engine iterates, not the agent.** `fit(asset, to=prompt | image | mesh,
free=auto, budget=10s)` searches the asset's exposed parameters against the critic stack.
Seeded CMA-ES for up to ~50 parameters on label-pass renders; exact shape derivatives (§4) for
silhouette, depth and normal targets where a reference exists; `best_of(n)` seeded candidates
as in motion, with the runner-ups reported. The reply is the parameter changes and the score
movement, not a picture.

## 7. Learned generators: the draft, never the truth

How Tripo works (R15): not one model but a chain, each stage its own endpoint and price. A flow
model over a compressed shape latent (open ancestors: a vector-set latent trained on about 2 M
objects, and a sparse-voxel latent up to 1024³) produces a dense mesh of 2–5 M faces; a separate
native-mesh model produces clean low-poly topology; separate models add PBR textures (with an
optional de-lighting switch), UVs, part segmentation, rigging. Its peers (Hunyuan3D, TRELLIS,
Rodin, Meshy) have the same shape. The output is realistic to look at and, without further work,
unusable to edit, simulate or scale: one fused surface, no metric size, parts as a weak add-on.
We use these systems as a **prior**, stage by stage, and own everything after.

| Tier | Runs | Source of form |
|---|---|---|
| 0 | CPU, offline | archetypes + retrieval from a local embedding index of real assets + `fit` |
| 1 | local GPU, optional | open weights behind a fixed-command worker (same pattern as the Blender bridge: no code execution). 24 GB: TRELLIS.2 for geometry and PBR plus its masked editors; 8–12 GB: TripoSG for its round-trip encoder. On CPU only the older feed-forward class runs (estimated 1–5 min per asset, well below current quality) |
| 2 | hosted API, opt-in per project | a provider-neutral, per-stage adapter (geometry, low-poly, texture, parts, rig), Tripo first. The prompt leaves the machine, so it needs explicit consent and is recorded in provenance; results are copied locally at once (vendors delete after days) |

Every generated asset goes through **normalisation** before the agent sees it: metric scale from
priors, up axis, watertightness, part separation, de-lit albedo, physical layer, critics.

Generators also serve the critics: a text-to-image model makes the reference image (§6.2), and
an image-to-3D model makes an organic base mesh for `lift`.

Ambitious, ours, and deliberately last (R15's advice is not to train foundation models; this is
not one): a **program prior**. Our asset language has a tiny vocabulary, and our own
generators can emit unlimited (program, render, mesh) triples. A small transformer trained on
them maps an image or text embedding straight to an archetype call or part graph — an
amortised inverse of the modelling language. That makes the language's parameter space the
latent space: every point in it is editable, simulable and exact by construction, which no
mesh-latent has. Needs a GPU to train; inference is CPU-sized.

## 8. `lift`: from any mesh to an editable asset

`lift(mesh)` turns a generated, scanned or imported mesh into layers: segment into parts
(geometric cues plus learned part features [R]), retrieve the nearest archetype in embedding
space, fit its parameters, fit primitives, limbs and cages to what the archetype does not
explain, and keep the remainder as a **residual** displacement and texture bound to the
canonical parameterisation.

`asset = program(params) ⊕ residual`. The program gives handles; the residual gives fidelity.
When a parameter is edited, the residual rides along through the parameterisation. Round-trip
error and program length are both reported, so the trade is visible.

Import keeps what it finds: names, hierarchy, UVs, materials, skins.

## 9. Bodies and layered characters

A parametric body in the Field kernel driven by anthropometric parameters, rigged by the rig
module, with segment masses computed from its own volume (replacing template mass tables where
geometry is known, which tightens `idyn`). Garments as Sheet parts draped by `soft`; hair as
strands. Layers stay separate through animation and simulation: body, then cloth, then hair.
Faces and hands are where this will look worst for longest; said plainly in §12.

## 10. Markers and tests (World-Bench tiers T19–T22)

Baselines: the same model driving (a) Blender through its official MCP, (b) today's
Forma-Pipe; plus a Tripo-class generator alone. Positive control: real assets. All with contact
sheets (ours | baseline | reference).

| # | Marker | Baseline | *Target* |
|---|---|---|---|
| G1 | Tokens and turns per accepted asset | ≈ 79k–84.5k output tokens, 45.6 turns (best published agents) | ≤ 1,500 / ≤ 6 median |
| G2 | Shape fidelity to a reference (shape-embedding similarity, Chamfer) | best agent 0.564 similarity, 0.061 Chamfer on a code-to-3D benchmark; best agent 7.36 vs humans 2.43 on an editing benchmark's distance metric | beat the best agent on both; approach the human number on edits |
| G3 | Realism: feature distance to real photographs, per category | Tripo-class output; real assets as floor | better than the Blender-agent baseline at Tier 0; within 10 % of Tripo-class at Tier 1 |
| G4 | Semantic edit success over 20 scripted edits, with no collateral change | regenerate-and-hope with a generator; Blender agent | ≥ 90 %, ≤ 20 tokens each |
| G5 | Usable in simulation without a manual fix (watertight, metric, stable, mass within 2×, joints right) | to measure on generator output | ≥ 95 % |
| G6 | `lift` round trip: surface error and program length | — | ≤ 1 % of bounding diagonal at ≤ 300 tokens of program |
| G7 | Latency: `look`, critics, `fit` (30 parameters), incremental edit | — | 0.3 s, 1 s, 30 s, 20 ms on CPU |
| G8 | Determinism | generators are seeded at best | same seed, same asset hash |
| G9 | Critic validity | — | ≥ 95 % of real assets accepted; every injected defect class caught at a stated size |

External head-to-heads (R16 §markers): an editing benchmark (best agent 7.36, humans 2.43), a
code-to-3D benchmark (0.564 / 0.061), an agent task suite (score 79.9, 42 % perfect, ≈ 79k
tokens per task), text-to-CAD test pass rates (0.625 detailed / 0.810 abstract prompts),
mesh-to-CAD IoU (90.2 / 85.0 / 67.9 on three sets) for `lift`. Not in the literature, so ours to
publish: an object-level relations-versus-coordinates ablation, a benchmark for LLM-authored
organic shapes, and any study of visual-diff feedback.

### 10.1 Trial zero (measured)

One ask — an ultra-realistic stovetop moka pot — given to two fresh agents of the same model: one
restricted to today's Forma-Pipe, one to Blender Python, same fixed studio for both
(`bench/world/modeling/studio_shot.py`). Results, sources and renders:
`bench/world/modeling/trial0/RESULTS.md`.

| | Forma-Pipe | Blender Python |
|---|---|---|
| Tokens / tool calls / minutes | 124.6k / 34 / 30.0 | 118.3k / 31 / 36.3 |
| Program size | 4,050 chars | 16,126 chars |
| Evaluations + looks | 10 (3 failed on language limits) + 4 | 5 + 7 |
| Self-rated realism | 6 / 10 | 6 / 10 |

Neither result is ultra-realistic; Blender's is somewhat better looking (procedural surface
variation). Today's kernel gives a 4× shorter program and no end-to-end advantage: the saving is
spent on language limits and blind iteration, surfaces are constant colours, and a kernel-built
model cannot be rendered through `shot`. n = 1 per arm on a shared machine. This is the "before"
that §4 (`look`), §5 (critics), §3 (Forma-Pipe 2) and the surface layer are built to move.

## 11. Build order

| Track | Delivers | Depends on | Runs on this CPU box |
|---|---|---|---|
| `ir` | part frames and hierarchy, dependency graph, parameters, relations, delta edits, `expand`; `forma-world` consumes hierarchy, instances and multi-material parts | — | yes |
| `look` | sketch text, annotated sheets, sections, deltas, G critics | `studio` (merged) | yes |
| `field` | SDF kernel, dual contouring, quad remesh, live subdivision cages with creases | sparse grid shared with `volumes` | yes |
| `critics` | P tables from datasets, S and A encoders via ONNX Runtime, controls and calibration report | `look` | yes (encoders are small); host access to fetch weights |
| `archetypes` | first 40 categories with semantic parameters, priors and seeded variation; each must pass the critics on defaults and on 20 random samples | `ir`, `field`, `critics` | yes |
| `fit` | CMA-ES, shape derivatives, `best_of` | `critics` | yes |
| `lift` | mesh to program plus residual; hierarchy-preserving import | `fit`, `archetypes` | yes, slowly |
| `prior` | generator worker (Tier 1/2), normalisation | `lift` | needs a GPU or an API key |
| `detail` | detail programs, wear, layered materials | `materials` | yes |
| `bodies` | parametric body, garments, hair | `field`, `soft`, rig | yes |
| `physical` | mass, collision proxies, joints; MJCF/URDF | `idyn` | yes |
| `program-prior` | the learned encoder into the language | `archetypes` at scale | training needs a GPU |

First slice, chosen so the loop closes end to end before anything is polished: `ir` + `look` +
G/P critics + 6 archetypes + `fit` on CMA-ES. That alone should move G1 and G4. `field` and the
embedding critics run beside it; `prior` waits on a hardware decision.

No new tool: modelling lives in `world` (make, set, swap, expand, lift), `ask` (look, critique),
and `tx` (checkpoints), with the same reply format and provenance as everything else.

## 12. Limits, said plainly

- Without a learned prior (Tier 0), organic realism is bounded by the archetype library and the
  Field kernel; expect good furniture, tools, containers and architecture, plausible plants,
  and stiff creatures.
- Faces, hands and hair will lag everything else.
- Embedding critics inherit their encoders' blind spots; they are advisory until the controls
  say otherwise, per family.
- Priors pull toward the average object. Deliberate departures must be declared, or the critics
  will fight the design.
- Tier 1 and the program prior cannot be built or measured on this machine (no GPU).
- Every *target* above is a goal. None is a result yet.
