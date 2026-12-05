# Assemblies: dense, complex models with many moving parts (v1)

The next line to cross: an agent asks for an engine, a gearbox, an excavator, a robot or an
articulated figure and gets a model with **hundreds of parts, millions of triangles and dozens of
joints that move correctly** — checked, animated, simulated and rendered without the agent
knowing how any of that is done.

This plan sits beside `MODELING.md` (how one part gets its form and surface) and `PLAN.md` (world,
motion, rendering). v1 is written from the code and from what the earlier research established;
the numbers and the choice between alternatives are revised when `research/R17` lands.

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
  `fixed`, `revolute`, `prismatic`, `cylindrical`, `screw(lead)`, `ball`, `planar`.
- **Coupling** — a relation between joint coordinates: `gear(ratio)`, `rack(pitch radius)`,
  `belt/chain(ratio)`, `screw(lead)`, `cam(profile)` (follower position as a function of cam
  angle, from the lobe geometry), `mimic(a·q + b)`.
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
simulator (reduced-coordinate multibody for the tree, loop-closure constraints for the rest) when
forces matter — falling, collisions with the world, a character operating it, motor sizing.
Agreement with MuJoCo on standard mechanisms is a test (§6).

## 4. The language: mates, patterns, standard parts

Token cost per part is the budget (trial numbers set the baseline; target is in §6).

- **Mates over coordinates**: `mate rod_1.small_end to piston_1.pin revolute`;
  `couple cam to crank chain 1:2`.
- **Patterns**: `pattern cylinder along x count 4 pitch 92mm phase [0,180,180,0]` creates parts,
  mates and phases in one line; instances stay instances.
- **Standard parts** as parametric archetypes with connectors already on them: metric bolts,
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
- **Collision proxies**: per part, convex decomposition for dynamics and the dense mesh for the
  kinematic sweep's last stage; both cached by content hash.
- **Blender/Cycles path**: one fixed bridge command pushes parts as objects with shared meshes,
  the hierarchy, and baked transforms per frame; no constraints or drivers are needed in Blender
  because the motion is ours.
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
| T26 same object | Is an imported articulated object the same object? | URDF/MJCF round trip on public models; joint axes, limits, masses | exact to file precision |
| T27 dynamics | Do forces agree? | driven slider-crank, four-bar and gear train against MuJoCo with equality constraints | joint torques within 1 % |

Markers (to be filled from R17 and from the baseline run): tokens per part; agent success on
articulated objects in published work; parts/triangles/joints handled; step and frame rates.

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

- Nothing in this plan exists yet; the baseline is being measured.
- Kinematic truth is exact; realism of dense surface detail still depends on the `model` and
  `materials` tracks.
- This machine has four shared cores and no GPU: 50 M-triangle finals will be slow here whatever
  we do; the claim to test is scaling and the absence of per-frame rebuilds, not absolute speed.
- Flexible bodies inside mechanisms (belts under tension, tyres, cables) are generated shapes,
  not simulated, in the first slice.
