# Assemblies: dense, complex models with many moving parts (v2)

The next line to cross: an agent asks for an engine, a gearbox, an excavator, a robot or an
articulated figure and gets a model with **hundreds of parts, millions of triangles and dozens of
joints that move correctly** — checked, animated, simulated and rendered without the agent
knowing how any of that is done.

This plan sits beside `MODELING.md` (how one part gets its form and surface) and `PLAN.md` (world,
motion, rendering). v2 folds in `research/R17_articulated_assemblies.md`.

### What the literature says (R17), and what it changed here

- **Raw robot formats fail; a domain language with named frames, mates and checks works.** The
  same model goes from 0 % to 60 % on 20 hard mechanisms when it writes a kinematic graph with
  sockets, loop closures and couplings and gets solver errors localised to a joint (MARC, 2026);
  raw URDF ranked second to last in a user study where the SDK version ranked first (Articraft);
  one-shot MuJoCo scenes are valid "nearly 0 %" of the time (AID-SR). → §4 is the product, and
  solver feedback must name the body, joint and connector.
- **Mechanisms are unsolved for everyone**: best agent pass rate on CAD assemblies with required
  motion is 0.50, trained engineers 0.22 in two hours, at 2.69 M tokens per task (Workflow-CAD);
  best simulated operability 22.1 (LMBuild). → the markers in §7 are reachable targets, not
  catch-up.
- **How they fail**: 57 % of failed motion targets simply lack the moving part, 17 % have the
  part and no joint; then wrong joint type, wrong axis or pivot, closure that separates, parts
  touching at rest. Stating functional requirements adds +12 points, two revision rounds add ≈ 2.
  → archetypes that arrive with their joints (§4), mobility and "what does not move" findings
  (§3), and expectations the agent states once (§4).
- **Nobody checks the continuous range of motion** — published validity is sampled at about ten
  poses. → the sweep in §3 is a differentiator and gets its own test tier.
- **Rapier 0.36** multibodies are trees; loops need impulse joints; its coordinate coupling is
  linear and velocity-level, so gear phase drifts; no cam or belt. → kinematics is ours and
  exact; dynamics is opt-in with a drift monitor against the kinematic solution.
- **Density on four cores** (Embree-class figures): 26–70 bytes per triangle, 5–7 M triangles/s
  for a quality BVH build, ≈ 2 M rays/s per core → about 10⁷ unique and 10⁹ instanced triangles
  are in reach; rigid parts need only the top level rebuilt per frame.
- Sources in R17 dated 2026 were read by the research worker, not by the lead; treat single
  numbers as indicative until re-checked.

## 1. Where we are [verified from code]

- No joints between ordinary bodies. Rapier's joints are reachable only through an escape hatch
  in `sim/engine.rs`; characters have their own skeleton and inverse dynamics (`idyn`).
- A modelled scene is flattened on the way into the world: no part hierarchy, no instances.
- The frame contract (`film.rs`) has no instancing; every copy of a bolt is its own mesh, and the
  renderer builds one flat BVH. No level of detail.
- `shot` does not accept kernel-built models (being fixed by the `model` track).
- Baseline for the ask in §7 is being measured now: one agent with Blender Python; today's
  engine cannot attempt it at all.

## 2. The object: `Assembly`

One typed object, the same in the language, the solver, the simulator, the renderer and every
export:

- **Part** — rigid, with a name, a dense mesh (plus LOD chain and collision proxy, both derived),
  mass properties from its material, a finish, and named **connectors** (a frame: origin, axis,
  reference direction — `rod.small_end`, `block.bore_3`, `lid.hinge`).
- **Instance** — a part used many times (bolts, teeth, links, valves) is stored once.
- **Mate** — a relation between two connectors that removes degrees of freedom:
  `fixed`, `revolute` (limits or continuous), `prismatic`, `cylindrical`, `ball`, `universal`,
  `planar`, `pin_slot`.
- **Coupling** — a scalar relation between joint coordinates, g(q_a, q_b) = 0:
  `gear(ratio | teeth, internal?)`, `rack(pitch radius)`, `screw(lead)`,
  `belt/chain(r1, r2, crossed?)`, `linear(k, c)`, `cam(profile)` (follower position as a function
  of cam angle, from the lobe geometry), `geneva(n)` (piecewise: index and dwell).
  The set is the union of what Onshape and FreeCAD expose and maps onto MuJoCo equalities,
  Drake couplers and Rapier's linear coupling; the non-linear ones stay kinematic.
- **Drive** — which coordinates are inputs, and their motion (constant speed, profile, or "driven
  by the simulation").
- **Limits** — ranges, plus what the solver finds (§3).

Closed loops (slider-crank, four-bar, scissor, suspension) are ordinary: a mate that closes a
loop is still a mate.

## 3. Kinematics first: the mechanism is solved, not animated

The agent never keys a piston. It states mates and one drive; the engine solves positions.

- **Assembly solve.** Parts start where the kernel put them; mates are constraints on SE(3);
  a damped Gauss–Newton solve over the free coordinates closes them to 1e-9 m. Reported as
  `Exact` provenance, with the residual.
- **Mobility analysis.** Rank of the constraint Jacobian at the solved pose: degrees of freedom,
  which coordinates are driven, what is redundant. Findings in plain words: "1 degree of freedom,
  driven by crank", "lid is free (no stop)", "over-constrained: rod_2 and rod_3 disagree by
  0.4 mm", "locked: cam cannot turn".
- **Motion.** For each frame the drive coordinates are set and the loops re-solved from the
  previous frame's solution (continuation), so a 720° cycle is exact at every frame, at any frame
  rate, forwards or backwards. Singular poses (dead centres) are detected and passed through by
  continuation, reported if the branch is ambiguous.
- **Range-of-motion sweep.** Continuous collision between every pair of parts over the whole
  motion (swept bounding volumes, then exact triangle tests on the proxies, then on the dense
  mesh where it matters). Findings: "piston_1 meets valve_in_1 at crank 372°, 0.8 mm deep →
  reduce lift or add a valve relief". Clearance minima are reported even when nothing collides.
- **Derived answers** through `ask`: stroke, compression ratio, gear ratio between any two
  shafts, valve timing diagram as text, travel of any point, required motor torque for a stated
  load (through `idyn`), natural question forms ("does it clear?", "what turns when I turn X?").

Dynamics is a second stage, not the source of truth for motion: the same assembly goes into the
simulator (reduced-coordinate multibody for a spanning tree, impulse joints for loop closures,
linear couplings where Rapier has them) when forces matter — falling, collisions with the world,
a character operating it, motor sizing. A drift monitor compares every simulated step with the
kinematic solution and reports phase error. Agreement with MuJoCo on standard mechanisms is a
test (§7).

**Feedback is localised.** Every solver or sweep message names the part, the mate and the
connector and says what to change; that, not more revision rounds, is what moved published
systems from 0 % to 60 %.

## 4. The language: mates, patterns, standard parts

The unit of cost is **tokens per correctly moving degree of freedom**. Budgets: ≤ 30 output
tokens per standard part, ≤ 60 per mate or coupling, O(1) for a pattern of n copies, ≤ 20k for a
50-part mechanism end to end, and no numeric frames in agent text except drive parameters and
archetype sizes — connectors turn "regress a pose" into "pick a name".

- **Expectations, stated once**: `expect piston_1 travel 86mm`, `expect cam : crank = 1 : 2`,
  `expect clear`, `expect lid opens 110deg`. They are checked on every edit and reported only
  when they break, which gives the agent the benefit of explicit functional requirements
  without re-reading the model.
- **Mates over coordinates**: `mate rod_1.small_end to piston_1.pin revolute`;
  `couple cam to crank chain 1:2`.
- **Patterns**: `pattern cylinder along x count 4 pitch 92mm phase [0,180,180,0]` creates parts,
  mates and phases in one line; instances stay instances.
- **Standard parts** as parametric archetypes with connectors and relation hints already on them
  (a gear exposes `bore`, `pitch_circle`, `teeth`, so meshing two derives ratio and centre
  distance; dimension tables ported from the Apache-2.0 libraries bd_warehouse and cq_gears with
  attribution): metric bolts,
  nuts, washers, spur/helical/bevel gears, sprockets and chain, timing belt and pulleys, ball and
  roller bearings, compression/extension/torsion springs (which deform with their mate), shafts,
  keys, circlips, O-rings, hinges, pistons, valves. "M8×30 hex bolt" is a few tokens, not a mesh.
- **Fasten** — `fasten head to block with 10 × M10 bolts on the bolt circle/pattern` places
  instances, makes the holes and counterbores, and records the fixed mates.
- **Detail that scales with nothing the agent writes**: threads, knurling, fins, ribs, chamfers,
  fillets by manufacturing process (from the `model` track's finishes), tessellated to the
  density the shot needs.
- Delta edits and the dependency graph from `MODELING.md` apply: changing the stroke re-solves
  the crank, rods, deck height and valve reliefs, and re-runs the sweep.

## 5. Density: millions of triangles, hundreds of moving parts, on four cores

- **Instancing end to end**: kernel → assembly → frame contract → renderer → Blender export
  (shared mesh data). Memory is paid per unique part.
- **Two-level acceleration in our renderer**: one BVH per unique part, built once; a small top
  level over part instances, refitted per frame. Rigid articulated motion then costs nothing to
  rebuild — a structural advantage for exactly this class of model.
- **Level of detail**: per-part simplification chain with a geometric error bound; previews and
  distant parts take the level whose error projects under a pixel; finals take the dense mesh.
  Cluster-based (meshlet) selection is the later step if per-part levels are not enough.
- **Tessellation on demand**: the kernel keeps the exact form; triangles are produced for a
  stated tolerance (per shot, per part), so "high density" is a rendering decision, not something
  stored and edited.
- **Collision proxies**: per part, a primitive or hull taken from the modelling operation that
  made it (a shaft is a cylinder, a plate a box), convex decomposition only for freeform parts,
  and the dense mesh for the kinematic sweep's last stage; all cached by content hash.
- **Blender/Cycles path**: one fixed bridge command pushes one object per *moving* part with
  shared mesh data, static parts merged per material, the hierarchy, and baked transforms per
  frame; no constraints, drivers or per-object modifiers, and the object count kept in the low
  tens of thousands, where Blender's per-object cost stays tolerable.
- **Budget** (four cores, from Embree-class published figures; ours to be measured): ≤ 48 bytes
  per unique triangle, ≤ 100 bytes per instance, ≥ 5 M triangles/s build, 10⁷ unique and 10⁹
  instanced triangles in ≤ 32 GB.
- **Deforming members** (springs, belts, chains, hoses, cables) are generated per frame from
  their mates (a spring between two seats, a chain around its sprockets), not simulated, unless
  the `soft` track's solver is asked for.

## 6. Figures

An articulated figure is an assembly whose joint graph is a body.

- **Rigid-part figures** (robots, action figures, armour, mechanical creatures): parts + ball,
  hinge and universal joints with limits; the joint graph is mapped onto the character rig, so
  `act` (walk, sit, reach…) drives a kernel-built or imported figure and the motion lint judges
  it; joint limits and self-collision of the dense parts are part of the plan, not an afterthought.
- **Imported robots** (URDF/MJCF) become the same assembly (`PLAN.md` T14).
- **Skinned organic figures** (dense, layered: skeleton, muscle volumes, skin, cloth, hair) stay
  with `MODELING.md` §9 (`bodies`); what this plan gives them is the joint model and the density
  machinery.

## 7. Tests and markers (World-Bench T23–T27)

Tolerances are fixed before results are seen; every checker has positive and negative controls.

| Tier | Question | Test | Target |
|---|---|---|---|
| T23 mechanism truth | Does it move as mechanics says? | closed forms: slider-crank, four-bar coupler curve, gear trains incl. planetary (Willis), rack-pinion, screw, Geneva drive, cam lift from lobe geometry, scissor lift | position error ≤ 1e-6 m, ratio error ≤ 1e-9, at every frame |
| T23b mobility | Does it know what can move? | 30 mechanisms with known degrees of freedom, incl. over- and under-constrained and locked ones | 30/30 with the right explanation |
| T23c clearance | Does it find collisions through the motion? | seeded engines with valve/piston and rod/block interference from 0.05 to 5 mm | 100 % found at ≥ 0.2 mm, 0 false alarms at ≥ 0.2 mm clearance |
| T24 density | Does it stay fast when the model is huge? | the same assembly at 1, 10, 50 M triangles and 100, 1k, 10k part instances: memory, build time, time per frame of rigid animation, preview latency — ours vs Blender/Cycles on the same scene | memory per instanced triangle ≈ 0; no BVH rebuild per frame; preview ≤ 5 s at 10 M triangles; numbers vs Blender reported whatever they are |
| T25 agent trial | Is it cheaper and better for an agent? | `bench/world/modeling/ASK_engine.md` (cutaway inline four, 97 frames), judged by `check_assembly.py` and the fixed studio; baseline = an agent with Blender Python; then a second ask (an articulated figure that walks) | 0 checker FAILs; ≥ 50 % fewer tokens than the baseline; clearly better looking |
| T25b mechanism suite | How often does a fresh agent get a working mechanism from a text brief? | 20 briefs in the style of the published hard set (scissor and parallelogram linkages, closed chains, gear trains, a folding desk, an excavator arm, a Geneva drive, a planetary stage), each with stated functional requirements, judged by the checker over a continuous sweep | ≥ 60 % at first release (the best published with a harness), ≥ 85 % after archetypes and feedback; tokens per moving degree of freedom reported |
| T26 same object | Is an imported articulated object the same object? | URDF/MJCF round trip on public models; joint axes, limits, masses | exact to file precision |
| T27 dynamics | Do forces agree? | driven slider-crank, four-bar and gear train against MuJoCo with equality constraints | joint torques within 1 % |

### Markers (published best → our target; sources in R17)

| Capability | Best published | Target |
|---|---|---|
| Agent success on real mechanisms | 60 % (20 hard mechanisms, with harness; 0 % without); 0.50 pass@1 on CAD assembly with motion; humans 0.22 | ≥ 60 % first release, ≥ 85 % later (T25b) |
| Joint accuracy | axis error 6.3–6.6° when inferred from a mesh | exact by construction; checked to 1e-9 |
| Validity through the range of motion | overlap 0.1 % at 10 sampled poses; 14/18 pass a dynamics check | 0 interpenetration above 0.2 mm over a continuous sweep |
| Tokens | 2.69 M per assembly task (≈ 2×10⁵ per component); 0.9–2.6×10⁵ per robot | ≤ 20k per 50-part mechanism; ≤ 30 per standard part; ≤ 60 per mate |
| Parts / triangles | 39.3 M instances (Moana Island); 1.64 B unique triangles into a cluster hierarchy on 16 cores | 10⁴–10⁵ parts; 10⁷ unique / 10⁹ instanced triangles in ≤ 32 GB |
| Memory per triangle | 26 B compact, 70 B fast (Embree) | ≤ 48 B unique, ≤ 100 B per instance |
| BVH build, 4 cores | 5–7 M triangles/s quality build | ≥ 5 M triangles/s |
| Step rate with N joints | not found | kinematic solve of 100 closures ≥ 1 kHz; dynamics of 500 joints ≥ 240 Hz (to be measured) |
| Our baseline | Blender Python agent on the engine ask (measured 2026-12-05, `bench/world/modeling/trial_engine/RESULTS.md`): 0 checker FAILs, 334 parts, 1.16 M triangles, at 171 k tokens, 123 calls, 144 min, 76.6 k characters of script | same ask: 0 FAILs, ≥ same density, ≤ 85 k tokens, and a stroke/rod-length edit that stays correct without re-authoring motion |

## 8. Build order

| Track | Delivers | Depends on | Notes |
|---|---|---|---|
| `mech` | `Assembly`, connectors, mates, couplings, kinematic solve, mobility, sweep with findings, `ask` answers, standard parts (first 12), patterns/fasten, the fixed bridge push with baked motion, T23/T23b/T23c, dry run of T25 | — | starts now; own files under `src/assembly/**` |
| `dense` | instances in the frame contract, two-level BVH, per-part LOD, tessellation by tolerance, memory accounting, T24 | `materials` (it is revising the frame contract and the renderer's scene now) | starts when `materials` lands |
| `figures` | joint graph → character rig, `act` on rigid-part figures, limits and self-collision in planning | `mech`, `loco`/`actions` | |
| `robots` | URDF/MJCF import/export onto `Assembly`, T26, T27 | `mech` | already in `PLAN.md` |
| `mech-dyn` | assemblies in the simulator: multibody + loop closures, motors, contact with the world, a character operating a mechanism | `mech`, `wbto` | |

The language surface for mates is defined in `mech` and adopted by the `model` track's part
relations at merge (its relations are kept as data with named connectors for this purpose).

## 9. Limits, said plainly

- Nothing in this plan is merged yet. The baseline is measured and it is strong: it passes the checker outright, so correctness alone will not separate us — cost, editability and density must.
- Image, scan or mesh → articulation (inferring joints of an existing model) and learned
  auto-rigging need a GPU or a hosted model; everything else here runs on CPU.
- Kinematic truth is exact; realism of dense surface detail still depends on the `model` and
  `materials` tracks.
- This machine has four shared cores and no GPU: 50 M-triangle finals will be slow here whatever
  we do; the claim to test is scaling and the absence of per-frame rebuilds, not absolute speed.
- Flexible bodies inside mechanisms (belts under tension, tyres, cables) are generated shapes,
  not simulated, in the first slice.
