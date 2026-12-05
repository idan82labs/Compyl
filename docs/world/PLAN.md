# Forma World — master plan

Status: v6 (v5 + surface realism and effects, section 11). v5: markers to beat from the field, section 10. v4: the engine as a simulation and data substrate, section 9. v3: hybrid + in-engine ray tracing. v2 kept Blender as the only final renderer; v3 adds
our own ray-traced renderer that runs on any GPU or CPU and uses hardware ray tracing when present.
Research behind every decision: `docs/world/research/R1…R7`.

## 1. Goal

An agent states **intent** ("she walks to the table, sits, picks up the mug; medium shot, soft light")
and gets a physically believable, correctly framed, correctly exposed ray-traced render in **one or two
tries**, with no Blender or renderer expertise in the prompt. Frames come from the engine's own
renderer by default; Blender Cycles/EEVEE remains an optional alternative.

### North-star metric

**Tries-to-good-output** against an agent driving stock headless Blender with raw `bpy`
(the same thing the official Blender MCP server exposes).

| Measure | Definition |
|---|---|
| Pass@1 / Pass@3 | Independent verifier passes after 1 / 3 agent attempts |
| Iterations | Render-inspect-fix cycles until pass (cap 6) |
| Tokens | Total input + output tokens until pass |
| Wall time | Start to passing frames |
| Know-how load | Count of Blender-specific settings/API facts the agent had to state |

### Non-goals (v1)

- Matching Cycles feature for feature. The in-engine renderer covers glTF-class PBR materials,
  area/sun/environment lights and skinned characters; hair, true subsurface scattering, volumes,
  displacement and shader node graphs are out of v1 and stay available through the Blender path.
- Mocap-natural motion. v1 motion is physically consistent and will look somewhat mechanical.
- Cloth, hair, fluids, soft bodies, facial animation, quadrupeds, multi-character contact.
- Running agent-written Python inside Blender.

## 2. Fixed constraints

| Constraint | Source | Consequence |
|---|---|---|
| Blender runs headless | user | Primary transport is a long-lived `blender -b` worker; no interactive add-on needed |
| Any user, not one setup | user | Rig type, Blender version, OS, GPU are auto-detected; ambiguity is reported, never guessed silently |
| Remove know-how and trial loops | user | Expert defaults live in presets and preflight checks; checks run before any render |
| Ray tracing must not need RTX | user | One path-tracing core with three backends: CPU, GPU software traversal (any Vulkan/Metal/DX12 GPU), GPU hardware ray queries when available |
| No GPU in this container | environment | CPU backend is fully testable here; GPU backends are validated functionally where a software adapter exists and timed on the user's machine by a "doctor" script |
| GPL-3.0-or-later | Forma licence; code in Blender is GPL | The fork stays GPL |
| Forma core stays tiny | upstream rules | Everything lives in the opt-in crate `crates/forma-world`; core gets two accessors only |

## 3. Decisions and the evidence for them

| # | Decision | Evidence | Confidence |
|---|---|---|---|
| D1 | The LLM chooses structure (objects, relations, actions); the engine sets numbers and enforces physics | Direct-coordinate LLM layouts stay in bounds 24% of the time; simulator-checked pipelines reach 99.9% stable vs 64–68% without (R2) | High |
| D2 | Checks run automatically on every action and report itemized, located, numeric findings with a fix hint; silent when clean | Numeric solver feedback was the best feedback type; agents rarely fix what they only see in their own renders (R2) | High |
| D3 | Every answer is labelled `exact`, `simulated` or `estimated`, with seeds and tolerances | Real Blender meshes are often open; mass from a hull is an estimate (R1) | High |
| D4 | One long-lived headless Blender worker speaking ~20 fixed JSON commands; no `exec` | Per-call restarts measured 6–19× slower; both existing Blender MCP servers execute LLM code unguarded (R7) | High |
| D5 | User work is never overwritten: motion goes to a new Action on an NLA track `FORMA`, saved to a copy or side library, with a revert log | R7 | High |
| D6 | Motion is planned on the rig's own measured skeleton, so retargeting only changes bone-frame conventions | Removes proportion mismatch as a source of foot skate (R3 §9) | High |
| D7 | Plain deform-bone rigs get keys directly; control rigs (Rigify, Auto-Rig Pro) go through a constraint-free proxy and Blender's visual bake; every bake is read back and its error reported | Keys on constraint-driven deform bones are silently overridden (R3, R7) | High for the mechanism, low for name tables until tested |
| D8 | Training-free motion: footstep planning on scene geometry, capture-point (DCM) centre-of-mass planning using the declared gravity, Froude-number gait scaling, analytic + whole-body IK | Every learned controller needs GPU training on licensed mocap (R3) | High for the maths, low for how natural it looks |
| D9 | Motion lint by inverse dynamics: skate, penetration, float, ballistic consistency, balance margin, friction feasibility, residual "invisible support" force | Thresholds from PhysDiff, Rempe 2020, Hicks 2015 (R3 §4) | High |
| D10 | Rigid-body props via Rapier `rapier3d-f64 =0.36.1` (`enhanced-determinism`) inside the opt-in crate; mass properties always supplied by our own exact solver; multibody joints; default friction model | Measured spike: incline slide/stick right in 5 of 5, rolling +0.04–0.10%, pendulum period error ≤1e-5 (multibody), bit-identical repeat runs; 64 rollouts × 5 s of a 5-body scene in 46 ms (R4) | High for measurements; medium for dynamic concave props |
| D11 | Our CPU preview uses Blender's exact camera model; acceptance is a 9-sphere calibration at ≤0.5 px RMS | Framing and occlusion decisions must transfer 1:1 (R5) | High |
| D12 | Five agent tools, compact text replies, images opt-in | Tool-selection accuracy drops with tool count and schema size (R2) | High |
| D14 | The engine owns a ray-traced renderer (`forma-render`, separate opt-in crate; `forma-world` never depends on it): one path tracer written for two targets over the same flat buffers — Rust/rayon on CPU (fallback and test oracle) and WGSL compute through `wgpu` with software BVH traversal (any Vulkan/Metal/DX12/GL adapter) — plus an optional hardware ray-query traversal (`hw-rt` feature, runtime-detected). Own binned-SAH BVH with refit for skinned frames; optional OIDN denoise, built-in à-trous for previews. Input is the `film::FrameScene` contract. Cycles through the bridge stays available as an alternative final renderer and is the test oracle. Tiers `proof` / `preview` / `final` | R8 spike, measured here: brightness ratio vs Cycles 1.000 on both test scenes at 4096 spp (PSNR 46.4 / 56.4 dB); equal-spp wall time within ±25% of Cycles CPU; with OIDN a clean 640×360 frame in 1.1–1.7 s on 4 shared vCPUs (Cycles 0.6–1.1 s); BVH refit 1.9 ms vs 180 ms rebuild at 239k triangles; the WGSL tracer matches the CPU tracer at 113 dB on a software GL adapter | High for architecture and CPU correctness; medium for the portable GPU path; **GPU speed and the hardware ray-query path are unverified (no GPU here)** |
| D13 | Supported Blender: 5.3, 5.2 LTS, 4.5 LTS; 4.2 best effort | 5.0 removed the legacy animation API; 4.2 is past end of life (R7) | High |

## 4. Architecture

```
 Agent ──MCP/CLI──> forma-world (Rust, headless, ms-fast)
                      ├─ world     mass, materials, gravity, bodies, provenance
                      ├─ sim       rigid props, kinematic character colliders, seeded ensembles
                      ├─ oracle    stable? supported? reach? line of sight? fits? affordances
                      ├─ motion    footsteps → centre-of-mass plan → IK → clip (on the rig's skeleton)
                      ├─ lint      motion + prop findings (M1–M16), shot checks
                      ├─ render    ray-traced: CPU | GPU compute | GPU hardware RT; proof/preview/final
                      │            Blender-matched camera, contact sheet, strobe, plan view
                      └─ bridge    scene manifest in, bake package out, worker supervisor
                               │ JSON lines over stdio
                               ▼
                    Blender worker (Python inside `blender -b`, fixed commands)
                      pull scene · map rig · push motion/physics/camera/lights
                      preflight + safe fixes · proof render · final render jobs · save copy
                               │
                               ▼
                    Optional alternative final frames: Cycles/EEVEE
```

A Forma-Pipe script is a second scene source: model in Forma, then `parts.push` into the `.blend`.

### 4.1 Agent surface (5 tools, CLI mirrors them)

| Tool | Purpose | Example |
|---|---|---|
| `world` | Open a `.blend` or Forma script, set rules and body roles, place by relation | `world open shot.blend` · `world set gravity=1.62` · `world place mug on(table) near(edge,0.1)` |
| `ask` | Read-only physics and geometry queries | `ask stable()` · `ask reach(hero, mug)` · `ask settle(seeds=64)` |
| `act` | Character actions and prop simulation; plans, lints, previews, pushes | `act hero: walk(to=chair) > sit(on=chair) > reach(R, mug)` |
| `shot` | Camera, light, preflight, proof, final render | `shot frame(hero, medium) light(three_point) render(proof)` |
| `tx` | Checkpoint and revert | `tx revert push_12` |

Target reply shape (compact, failures first, silent when clean):

```
WORLD r3 blender=5.3 fps=24 g=(0,0,-9.81) bodies=14 (static 9, dynamic 4, unknown 1) chars=1
 hero rig=mixamo conf=0.97 H=1.74m mass=70kg[estimated] roles 21/21
 WARN MASS_EST crate: open mesh, hull volume x wood density [estimated]
ACT hero 6.2s 149f seed=0  LINT PASS skate 0.3mm/f  pen 2mm  zmp>=1.8cm  bake 0.04deg
 FAIL M6 friction f88-f97: needs mu 0.71, floor 'ice' has 0.05 -> shorten steps or change surface
```

### 4.2 Relation vocabulary (one published predicate each, shared by language, solver and verifier)

`on` (contact + centre of mass inside support polygon) · `in` · `against(margin)` · `near(min,max)` ·
`facing(target, offset)` · `aligned(axis)` · `beside`.
Hard rules (non-penetration, support, in-bounds) are enforced; unmet soft relations are listed.

## 5. Scope

### v1 — this build

| Track | Contents | Out of v1 |
|---|---|---|
| A Foundations | Math, BVH with ray cast, convex hull, mass properties with provenance, physical material table, world model | Convex decomposition |
| B Simulation | Rapier wrapper, static/dynamic/kinematic bodies, settle/drop/predict, contact events, seeded ensembles with Wilson intervals, custom gravity/drag/wind | Joints for articulated props, ragdolls |
| C Oracle + lint | `mass com inertia support stable tip slide settle reach los fits affordances`; relations solver; lint M1–M9, M11, M13–M15; lint of motion pulled from an existing Blender action | M10 torques, M12 self-collision, M16 |
| D Motion | Skeleton from rig manifest or built-in mannequin; walkable grid + footstep A*; DCM planning with declared gravity; Froude gait choice; IK; `walk turn stairs sit stand reach jump`; seeded variation; best-of-8 by lint | `push carry step_over` (v1.1 unless time allows) |
| E Renderer (`forma-render`) | Path-tracing core (BVH, glTF-class PBR, area/sun/environment light, next-event estimation, denoise, tone mapping), CPU backend, GPU compute backend, hardware ray-query backend, skinned characters, Blender-matched camera, ID/depth/normal passes, contact sheet, strobe, plan view, PNG/mp4 | Hair, subsurface, volumes, displacement, node graphs; control passes for video models |
| F Bridge | Python worker; `hello open summary pull rig.map rig.confirm_map motion.push physics.push camera.push lighting.apply parts.push preflight.run preflight.fix render.proof render.final job.status save undo.revert`; Rust schema, loader, bake writer, supervisor | Interactive add-on, cross-machine runner |
| G Surface | CLI, MCP (5 tools), `SKILL.md`, spec under a token budget | WASM build |
| V Verification | World-Bench (section 6), independent verifier, evidence report | — |

### Later

- **v1.1:** push/carry/step-over, ragdoll on loss of balance, interactive add-on, cross-machine runner, GPU doctor run on the user's machine.
- **v2:** learned motion priors as optional data, control passes for video models, USD, articulated props.

## 6. World-Bench: tests against baselines, with visual evidence

Rule: **the verifier is independent of the thing it grades.** Motion and physics are measured by a
Python verifier that reads evaluated data from Blender and uses MuJoCo and trimesh. It never calls
our lint.

### Baselines

| ID | Baseline | Used in |
|---|---|---|
| BL-raw | LLM agent with headless Blender and raw `bpy`, may render and look, ≤6 iterations | T9 |
| BL-key | Scripted naive keyframes: linear root, canned walk cycle, eased poses, no IK, gravity ignored (R3 §6 B0) | T4 |
| BL-ik | BL-key + per-frame foot ray-cast IK (typical game retargeting) | T4 |
| BL-bullet | Blender's own rigid-body bake | T2 |
| Ref-mujoco | MuJoCo 4.1 as independent referee | T2, T3 |
| Ref-analytic | Closed-form solutions | T1 |
| BL-stock | Stock Forma at `5cecae8`: 182/182 tests, no time/physics/skeleton/camera | T10 |

### Tracks, gates and evidence

| Track | What is measured | Gate | Visual evidence |
|---|---|---|---|
| T1 Physics vs analytic | Free fall, projectile, incline slide/stick at μ = tan θ ± 5%, rolling sphere 5/7 g sin θ, restitution e², pendulum period, box tipping angle, 10-box stack drift, energy drift, momentum in collision, lunar gravity scaling | Each within its stated tolerance (from R4) | Strobe image with the analytic curve overlaid, per experiment |
| T2 Cross-engine outcomes | 60 randomized scenes (stack, topple, slide, drop into bowl, shelf clutter): final rest/topple/slide outcome vs MuJoCo and Blender Bullet | ≥95% outcome agreement with MuJoCo; disagreements listed | Side-by-side final-pose renders for every disagreement |
| T3 Oracle correctness | Mass, COM, inertia vs trimesh on watertight meshes; `stable()` vs MuJoCo on 200 randomized placements; provenance label present on every answer | Mass props relative error ≤1e-6; stability precision and recall ≥0.95; 100% labelled | Confusion-matrix figure; gallery of misclassified scenes |
| T4 Motion plausibility | 12 scenarios (flat walk, turns, stairs up/down, sit+stand, reach, jump down, jump up Earth vs Moon, lunar walk, plus v1.1 items when built) × BL-key / BL-ik / ours × 4 rig styles; metrics measured from Blender's evaluated bones and meshes | Ours passes ≥10 of 12; BL-key fails ≥8 of 12 (proves the test discriminates); Monte-Carlo pass rate over 32 seeds reported | Side-by-side contact sheets and mp4 per scenario with contact markers and penetration highlighted; Cycles frames for 3 hero scenarios |
| T5 Bridge fidelity | Round trip pull→push→pull, keyframe error per rig style, user F-curves hashed before/after, idempotent push, revert, rig-role mapping incl. a deliberately ambiguous rig | Deform rigs <0.05° / 0.1 mm; control rigs <0.5° / 1 mm; user data byte-identical; ambiguous rig refused | Overlay render of target skeleton vs Blender result |
| T6 Know-how removal | 20 deliberately broken `.blend` shots (no camera, CPU-only device, black frame, blown exposure, subject out of frame, occluded, clip planes, rest position, NLA override, wrong fps…) | Preflight + safe fixes yield an acceptable proof frame for ≥18 of 20 with zero agent edits; every check has a trigger and a non-trigger fixture | Before/after frame grid for all 20 |
| T7 Preview = Blender camera | 9-sphere calibration; subject mask from our preview vs Blender render on 50 random cameras | ≤0.5 px RMS; mask IoU ≥0.9 | Difference images |
| T11 Renderer | Furnace test, analytic irradiance, convergence vs samples, CPU-vs-GPU backend agreement, agreement with Cycles on a scene set after exposure matching (PSNR/SSIM vs a high-sample reference), flicker across frames, time-to-quality vs Cycles CPU on this machine | Thresholds from R8; GPU timings marked "needs user machine" | Side-by-side ours vs Cycles at equal time and at equal quality; difference images |
| T8 Speed | Preview ms/frame, oracle query latency, time to verified motion; Blender Workbench and Cycles CPU on the same scenes | Reported, no gate; GPU numbers marked "needs user machine" | Bar chart |
| T9 North star | 8 task briefs × {BL-raw, ours} × 2 models × 2 seeds, graded by the independent verifier | Reported honestly; target is ≥2× fewer iterations and higher Pass@1 | Final frames from both arms side by side, per task |
| T10 No regression | Core tests still 182/182; core binaries byte-identical in size; same seed gives identical output hashes; clippy 0 warnings | All hold | — |

All evidence lands in `bench/world/evidence/` and in one HTML report.

### What cannot be verified here

No GPU in this container: OptiX/CUDA device selection, GPU denoise, EEVEE timings and the 5.3
viewport-contention issue need the user's machine. A `forma-world doctor` script produces that
report in one run.

## 7. Orchestration

| Phase | Work | Who | Exit gate |
|---|---|---|---|
| 0 | Plan, crate scaffold, shared contracts (types, JSON schemas), worktrees | lead | `cargo check -p forma-world` green; core untouched |
| 1a | Tracks A (world), B (sim), D (motion), H (rig), F1 (bridge core), V1 (motion referee) · renderer spike R8 | 7 workers | A: unit tests green; F: T5 round trip on bpy 5.3; V: BL-key/BL-ik reproduce the predicted failures |
| 1b | Tracks C (lint), E (renderer, 2–3 workers), F2 (preflight and presets), V2 (physics and render referee), one worktree each, disjoint files | 5–6 workers | Per-track tests green, clippy clean |
| 2 | Merge, Track G surface, end-to-end smoke | lead + 1 | One command sequence goes `.blend` → verified motion → proof frame |
| 3 | World-Bench T1–T10 | 3 workers, none of whom wrote the code they grade | Gates above |
| 4 | Red-team review of physics claims, provenance labels, security of the command set; fix findings | 2 reviewers + fixers | No open high-severity finding |
| 5 | Evidence report, docs, push | lead | — |

Rules: one owner per file cluster; workers are Opus at medium/high effort; every merge needs green
tests; any gate that fails is reported as failed, not tuned until it passes.

## 8. Risks and honest limits

| Risk | Mitigation |
|---|---|
| Motion looks mechanical | State it; best-of-N by lint; seeded variation; learned priors are a v2 option |
| Rig name tables are wrong for some rigs | Topology fallback with confidence; refuse to push on ambiguity; fixtures per rig family |
| Control-rig bakes drift | Read-back error is measured and reported on every push |
| Silent CPU rendering | Device discovery plus a tiny confirming render on every worker start |
| Blender API changes every ~4 months | All version branches in one compatibility module; matrix tested on 4.5 / 5.2 / 5.3 |
| Preview diverges from Blender (subdivision, displacement, alpha cut-outs) | Flag such scenes; confirm with one proof frame |
| Real meshes are not watertight | Colliders never require it; mass falls back to hull or voxel volume and is labelled estimated |
| Scope is large for one build | Tracks are independently shippable; each gate is reported pass/fail on its own |
| GPU behaviour unverified here | CPU backend is the reference; doctor script on the user's machine times the GPU backends |
| In-engine renderer will not match Cycles on complex materials | Stated as a non-goal; Blender path stays available; agreement with Cycles is measured on the supported material set |

## 9. Direction v4: a physical layer between models and the world

Added 2026-12-05 from the owner's direction. The same engine that makes a video believable should
be usable as (a) a simulator for robots and embodied agents and (b) a generator of labelled
synthetic data for world models. Motion is therefore the first priority, and "looks right" is no
longer the bar: every trajectory must say how physically valid it is, and the top tier must be
executable by a simulated body.

### 9.1 Fidelity ladder (provenance for motion)

| Level | Guarantee | Judge | State |
|---|---|---|---|
| L0 geometric | contacts planted, no penetration, joint limits | lint M1–M3, M9 | built |
| L1 centroidal | whole-body COM and angular momentum explained by contact forces inside friction cones and the support polygon | lint M4–M8 (centroidal inverse dynamics) | built; planner passes 4/34 gates |
| L2 articulated | full rigid-body inverse dynamics: joint torques within actuator limits, per-contact forces; torques and forces exported as labels | new M10 + cross-check against MuJoCo `mj_inverse` | track `idyn` |
| L3 executed | the trajectory is the state of a torque-driven articulated body in the simulator, two-way coupled with props; `Provenance::Simulated` | replay in our simulator and in MuJoCo; tracking error, time upright | spike in `idyn`, then track `exec` |

Every clip, episode and label carries its level. A clip that reaches only L1 is still useful for
video; it is never presented as simulation-grade.

### 9.2 What is added

- **Articulated dynamics (`idyn`)**: segment inertias with provenance, recursive Newton–Euler
  inverse dynamics, contact-force distribution, torque/power limits from published human data
  (robots: from the model file), MJCF export of character + world so any trajectory can be
  replayed in MuJoCo.
- **Execution (`exec`)**: tracking controller (feed-forward inverse-dynamics torques + feedback)
  on the articulated body in the simulator; loss of balance becomes a simulated fall, not a lint
  line. Depends on `loco` producing L1-clean references.
- **Episodes (`gen`)**: one seeded call produces a scene (layout by the relations solver inside
  declared ranges), an action script, the trajectory, and labels: RGB, depth, normals, instance
  IDs, optical flow, camera intrinsics/extrinsics, object and joint poses and velocities, contact
  points and forces, joint torques, physical parameters, text description, provenance per field.
  Randomization is declared, not ad hoc: gravity, friction and mass ranges, materials, lights,
  camera, body proportions, motion variation. Same seed, same episode.
- **Bodies other than humans (`robots`)**: URDF/MJCF import to the same articulated model
  (arms, quadrupeds, wheeled bases), actuator limits from the file, task primitives for
  manipulators first (`reach grasp place push`).
- **Interchange**: MJCF and USD export of worlds and episodes so the data and scenes are usable in
  MuJoCo, Isaac-class simulators and common dataset loaders (RLDS / LeRobot-style adapters).

### 9.3 Tests added to World-Bench

| Tier | Question | Gate |
|---|---|---|
| T12 dynamics | Do our inverse dynamics agree with an independent engine? Are torques within limits? Does the clip survive execution? | RNEA vs MuJoCo `mj_inverse` on 1000 random states: relative error ≤ 1e-6; clip torque labels reproduce the motion in forward simulation over 0.5 s windows; L3 replay: time upright and tracking RMSE reported per scenario |
| T13 data | Are labels right, episodes reproducible, and the set diverse? | depth vs analytic ≤ 1e-4 relative; instance masks IoU ≥ 0.99 vs Blender ID pass; flow vs reprojection ≤ 0.1 px; Σ contact force = m(a − g) within 1 %BW; same seed → identical state arrays; declared ranges are covered (KS test against the declared distributions); episodes/hour reported |
| T14 robots | Is an imported robot the same robot? | mass, inertia, joint limits round-trip; forward dynamics agree with MuJoCo on three public models (an arm, a quadruped, a humanoid) |

Real recorded human motion (track `control`) is the positive control for L0–L2: a judge that
rejects it is fixed before the planner is blamed.

### 9.4 Order

1. `loco` (running): L1-clean walking, turns, stairs on the real pipeline. `control` (running)
   calibrates the judges. `studio` (running) puts the engine renderer behind `shot`.
2. `idyn` (now): L2 and the MuJoCo cross-check; independent of `loco`'s files.
3. `actions`: sit, reach, jump, push, carry on the new locomotion core.
4. `gen`: episodes and labels, after `studio`.
5. `exec`, then `robots`.

### 9.5 Honest limits

- L3 for a humanoid is a research-grade control problem; a model-based tracker may hold a walk
  for seconds, not minutes. The spike will say which.
- The rigid-body engine agrees with MuJoCo on 55/60 marginal-outcome cases (gate 57). For
  robotics use the MuJoCo replay is the reference until that gap is closed.
- No real GPU has run any of this yet; throughput numbers are CPU numbers.

## 10. Markers to beat (v5)

Added 2026-12-05. The target is state of the art, so the comparison is the field's published
numbers and runnable public benchmarks, not only Blender. Sources: `research/R9` (agent-driven
3D), `R10` (simulators and data engines), `R11` (character motion), `R12` (rendering). Numbers
quoted from papers are as their authors report them; `R*` files carry the verification tags.

### 10.1 The product

A headless physics-and-rendering engine that a language model drives in plain words: one binary
plus a tool server. Intent in; a world, motion, images and labels out that obey the declared
physical rules, each answer stating how it is known (exact, simulated, estimated). One core, three
uses: video without Blender know-how; simulation with torque-driven bodies and export to
MuJoCo/Isaac-class simulators; seeded synthetic data for world models with physical labels.
Not the product: an artist-facing Blender replacement, or a rival to GPU-batched simulators on raw
step rate (we export to them).

### 10.2 Marker table

| # | Marker | Field's best / baseline | Ours today | Target | Tier |
|---|---|---|---|---|---|
| A1 | Task pass rate of an agent on 3D creation tasks | BlenderWorld all-pass 42.2 %; VWE-Bench verified Pass@1 64.5 %; humans beat all models on BlenderGym | not run | beat a same-model agent on Blender + official MCP on VibePrevisBench script tasks, SceneEval-100 and BlenderGym placement/lighting | T15 |
| A2 | Tries, turns, tokens, cost per passing task | 45.6 turns / 84.5k output tokens at the top previs score; $2.00 and 382 s per object | not run | ≤ 1/3 of the baseline agent's tokens and turns at equal or better pass rate | T9, T15 |
| A3 | Silent-failure rate (agent claims success on a failing result) | 0 % in one CAD study; unmeasured in 3D; in one previs benchmark agents said the render matched in 53 % of commented runs, with no lower error rate than the rest | not run | ≤ 2 % with our verifier in the loop; publish the measurement (field gap) | T9 |
| A4 | Scene physical plausibility: collision / out-of-bounds / stability | 1.2 % / 0.2 % (SceneSmith); 99.9 % stable (SAGE) | relations solver + static/simulated stability oracle (P/R 1.000/0.952, 0.981/1.000 on own set) | ≤ 1 % collision, ≥ 99.9 % stable by one stated simulation definition, with tries and tokens reported | T15 |
| M1 | Kinematic contact quality (skate, penetration, float) | reported as "close to real mocap": real skate ratio 0.057; best generators 0.058, 0 mm penetration | judges repaired against real mocap and injected defects (referee v2, lint v2); old planner passes 6 / 34 lint gates; rebuild in progress (`loco`) | at real-mocap level by our repaired estimators on every scenario | T4 |
| M2 | Clip survives execution in simulation (torso within 0.25 m) | 89.5 % of generated clips (best-of-8, G1 robot, pretrained tracker); 23–26 % when flight ≥ 0.4 s | not run | ≥ 90 % on our scenario set with a public tracker as external referee; report per flight band | T12 |
| M3 | Execution on any rig, any gravity, within torque limits | unreported by anyone | L1 only | L2 on every scenario (torque limits, MuJoCo-checked inverse dynamics); L3 on our own model at Earth, Moon and one other gravity, 3 body proportions | T12 |
| M4 | Scene-interaction success (sit, climb, carry, stairs) | 99.6 / 99.8 / 92.2 % (TokenHSI, one body, trained on GPU); stairs 96.2 % | 0 / 13 scenarios (old judges) | ≥ 10 / 12 scenarios on the independent referee, then ≥ 95 % over seeded layout variations | T4 |
| M5 | Compute per second of motion (CPU) | whole-body MPC ≈ 2.4 s/s (8 cores); MJPC humanoid ≈ 186 s/s | 6 m walk planned in 0.54–0.59 s (L1 planner only) | L1 ≤ 0.2 s/s; L2 projection ≤ 10 s/s on 4 cores | T12 |
| R1 | Cold start to first labelled proof frame | Blender 1–3 s process start + scene sync; GPU kernel compiles 20–210 s | 7.0 s cold through the tool (1.0 s of it Blender worker + .blend + ingest, 0.9 s render; rest display and contact sheet), under load | ≤ 0.5 s CPU cold | T8 |
| R2 | Warm proof frame, 640×360 character | Cycles + OIDN in-process 0.61 s | 6-frame proof sheet 5.6 s warm vs Blender 30.7 s cold / 27.6 s warm: 5.5× and 4.95× (provisional, load 10–24) | ≥ 10× vs `blender -b`, ≥ 3× vs warm bpy | T8 |
| R3 | Time to equal quality, final, same CPU (FLIP ≤ 0.05 / 44 dB) | tuned Cycles (Embree, light tree, adaptive, OIDN) | per-sample parity with Cycles CPU; vs fixed-sample Cycles at equal quality 2.7–2.8× faster at 44 dB on two character scenes, 0.8× at 50 dB, 0.45× on the interior; **bias floor vs Cycles** (FLIP ≥ 0.016, interior +4.3 % luminance, cause open) so FLIP ≤ 0.01 is never reached; all provisional (load 10–24) | ≥ 3× faster than tuned Cycles, geometric mean over the suite | T11 |
| R4 | Same, on GPU | Cycles OptiX | no real GPU run yet | parity with OptiX first; ≥ 2× with sample reuse | T11 |
| R5 | Labels only (ID, depth, normal), 720p | needs a full render in Blender | 0.28 s warm on 4 loaded cores (≈ 3.3 M rays/s) | ≤ 50 ms on 8 cores | T13 |
| R6 | Animation frame update | seconds of re-sync per frame | refit 0.24 ms vs rebuild 4.96 ms on the walk clip; engine 1.13 s/frame vs Cycles 1.61 s (persistent data) at 16 spp | ≤ 10 ms | T8 |
| S1 | Single-environment CPU step rate, humanoid | MuJoCo 4.1 measured here: 58k steps/s per thread (17.2 µs; the earlier 14k figure was stale) | not measured | ≤ 34 µs per step first, a draw (≤ 20 µs) as top target; on our own core (`DYNAMICS.md`) | T16 |
| S2 | Accuracy on analytic tests / agreement with MuJoCo | no maintained cross-engine suite | 26/26 analytic; 55/60 marginal outcomes vs MuJoCo (gate 57) | keep 26/26; ≥ 57/60; publish the suite | T1, T2 |
| S3 | Determinism | bitwise across platforms shown only for Rapier | same seed → identical plan and simulation on one machine | hash-identical run-to-run, 1 vs 4 threads, debug vs release | T16 |
| D1 | Labelled frames per CPU-core-hour at matched image quality | nobody publishes it; Kubric (Blender 2.93 + PyBullet) is the de facto generator; Blender pipelines ≈ 3,000 frames/h on a GPU | not built | ≥ 3× Kubric on a MOVi-style scene at matched FLIP/PSNR | T13 |
| D2 | Label richness | depth, normals, segmentation, flow, boxes; physical parameters, forces, contacts, counterfactuals only in hand-made Kubric forks | passes + physics state exist separately | all of them from one seeded text request, with provenance | T13 |
| D3 | Install footprint, hardware need | Isaac Sim: RTX GPU, 16 GB VRAM, ~8 GB image; MuJoCo 9.9 MB | renderer 0.9–7.6 MB; engine CPU-only | ≤ 100 MB, no GPU required | T16 |

### 10.3 Where we do not compete

Massively parallel GPU physics (Genesis 11.1 M frames/s on an arm, Isaac Lab 472k on a contact
pile, one RTX 5070), batch rendering at Madrona scale (> 100k frames/s at 128²), and Cosmos-scale
video. We export MJCF/USD and dataset shards (LeRobot/RLDS/WebDataset) and act as the ground-truth
source.

### 10.4 Head-to-heads to run (added tiers)

- **T15 agent benchmarks**: our tool surface vs the same model on Blender 5.x + the official MCP
  server: VibePrevisBench script tasks (CPU-only scorer), SceneEval-100 non-VLM metrics plus our
  stability check, BlenderGym placement and lighting (80 tasks). Report pass rate, turns, tokens,
  cost, wall time, silent failures.
- **T16 simulator**: MuJoCo `testspeed` protocol on its humanoid and three Menagerie models;
  speed–accuracy curves; determinism hashes; cold start; install size.
- **T13 (extended)**: frames per core-hour vs Kubric and BlenderProc at matched quality.
- **T12 (extended)**: external execution referee — retarget to a Unitree G1 and track with a
  public pretrained controller in CPU MuJoCo; the field's 0.25 m rule, per flight band.

### 10.5 What the field's results change in our design

- Deterministic, numeric, located feedback from the engine beats more renders (measured: more
  images +0.8 points; verifier in the loop cut penetration 0.675 → 0.061). `ask`/`tx` stay the
  centre; add "measured facts before claiming done" to the tool contract (A3).
- A separate reviewer naming unmet items lifts pass rate 74.7 → 85.6 %: `tx` should return the
  unmet-item list in that form.
- Motion architecture: keep the footstep/centre-of-mass planner; add a whole-body optimisation
  with torque and friction constraints on the rig's own model (track `wbto`, after `idyn` and
  `loco`); execute in simulation with our own tracker (`exec`); learned trackers only as referees;
  recorded motion as a style reference (licensing is not a constraint for this personal tool).
- Renderer order: resident scene service with an error estimate on proofs; label fast path;
  better sampler and light tree; adaptive sampling; wide-BVH SIMD traversal (parity with Cycles so
  far); then sample reuse across pixels and frames (the first lead Cycles cannot match); GPU when
  real hardware is available.

### 10.6 Order after the running tracks

1. Judges repaired (`control`, `jlint`) → re-score baselines and ours.
2. `loco` → `actions` → `wbto` → `exec`, with `idyn` underneath (M1–M5).
3. `studio` → `render2` (R1–R6) → `gen` (D1–D3).
4. `t9`/`t15` agent trials as soon as `studio` lands (A1–A4).
5. `t16` simulator head-to-heads; `robots`.

## 11. Surface realism and effects (v6)

Added 2026-12-05 from the owner's direction. Both were outside v1; both are now in the product.
Sources: `research/R13` (materials and textures), `R14` (particles, fluids, effects).

### 11.1 Where we are

- **Surfaces**: one constant material per triangle (base colour, metallic, roughness, emission),
  a uniform-colour world, no UVs, textures, normal maps, displacement, subsurface, transmission or
  volumes. Inputs driven by Blender nodes are replaced by their unlinked defaults and flagged
  `Estimated`. The BSDF is a diffuse/glossy mix, not Principled v2 (no multiscatter GGX, no F82).
  Useful pieces already present: a UV unwrapper in `forma-core`, a 29-class physical material
  table with provenance, the bridge's fixed-command worker.
- **Effects**: none. But the pinned Rapier (0.36) ships soft bodies — ropes, cloth, volumes with
  tearing, simulated with the rigid bodies (verified in the vendored source).

### 11.2 Surfaces: build order (track `materials`, after `studio`)

1. Frame contract v2 (`film/2`): per-corner UVs, tangents (MikkTSpace, as Blender) and colours;
   texture references per material map; an image list; an HDRI world; material source and
   provenance. Textured core: image cache, ray-cone mip selection, software texture sampling from
   buffers on CPU and GPU (keeps the bit-exact CPU/GPU tests), pass-through import when a Blender
   material is image textures feeding Principled.
2. HDRI world lighting.
3. `materials.bake` bridge command for every other node graph: classify, bake each Principled
   input, cache by content hash, report what could not be baked (view-dependent nodes, mixed
   BSDFs, shader displacement) with machine-coded reasons.
4. Principled-v2 parity: multiscatter GGX, F82 tint, specular level, coat, sheen.
5. Transmission, thin wall, alpha cut-out; then subsurface and displacement (to dense meshes via
   Blender).
6. Materials by name: `material(oak, wear=worn)` resolves in a fixed order — the scene's own
   material, a CC0 library match (ambientCG 2,047, Poly Haven 874 with physical size and wear
   tags, MatSynth 4,069), a native parametric recipe, a generator — and always carries the
   physical class (density, friction, restitution) and provenance, plus a per-material FLIP score
   against Cycles.

Internal parameter set: OpenPBR 1.1; import dialect: Principled v2; exchange: glTF + KHR, MaterialX.

| # | Marker | Baseline | Target | Tier |
|---|---|---|---|---|
| X1 | Share of materials in a `.blend` corpus rendered without approximation | constant-Principled only | ≥ 95 % | T17 |
| X2 | Per-material fidelity vs Cycles | — | mean FLIP ≤ 0.05 | T17 |
| X3 | Texture memory, 4K four-map material | Cycles before 5.2 had no texture cache (one user test: 15.8 GB vs 1.6 GB with it) | ≈ 90 MiB (BC7/BC5) vs ≈ 341 MiB raw | T17 |
| X4 | Realism of generated data | physically based renders beat render-and-paste by +24 % / +11 % mAP@.75 (Hodaň 2019) | distribution distance (CMMD/KID) no worse than Cycles + 5 %; material-recognition agreement ≥ on Cycles renders | T13 |
| X5 | Named-material coverage with linked physics | none in Blender | ≥ 3,000 materials indexed, each with physics class and provenance | T17 |

Delegated to Blender through the bridge: node-graph evaluation (baking), fallback UV unwrap,
tangents, displacement to dense meshes, reference renders.

### 11.3 Effects: build order (tracks `soft`, then `mpm`, then `volumes`)

1. Effects contract: frame contract for particles, volumes and strands; material registry with
   provenance (reuses 11.2); effect lints (mass conservation, penetration, energy, CFL).
2. `soft`: cloth, rope and soft props on Rapier's soft bodies, coupled with rigid bodies and
   characters, validated against analytic cases (catenary, pendulum period, drape area), rendered
   through the existing deforming-mesh path.
3. `mpm`: one new solver — sparse-grid MLS-MPM on CPU with deterministic transfers — for water,
   sand, snow and dough, two-way coupled to rigid bodies; wgpu compute later for scale.
4. Oracle answers from seeded ensembles: "does the glass overflow?", "how long until the sand
   settles?".
5. `volumes`: NanoVDB-style grid in the path tracer (delta/ratio tracking), then smoke and fire
   on the same sparse grid; sphere and strand primitives; surfacing for liquids.

| # | Marker | Baseline | Target | Tier |
|---|---|---|---|---|
| F1 | 250k-particle splash, preview | Mantaflow 500k particles, 150 frames: 73.7 min CPU (one uncontrolled report; GPU solvers 2.2–5.9 min) | ≤ 60 s on 8 CPU cores; 1 M particles ≤ 30 s on a mid GPU | T18 |
| F2 | Particle-substeps per CPU core | ≈ 4 M/s per core (16 M on 4 cores, published MPM) | ≥ 3 M/s, deterministic | T18 |
| F3 | Garment on a moving character | Blender classic cloth: 12.3k vertices at 0.5 fps with self-collision | 20k vertices at ≈ 40 ms/frame on 4 cores | T18 |
| F4 | Penetrations per frame | unverified in Blender | 0, checked by a verifier | T18 |
| F5 | Determinism | Newton's particle-grid and cloth solvers are not deterministic | bitwise on CPU | T18 |
| F6 | Cache | bake to disk before render | none by default: re-simulate from seed and checkpoints | T18 |
| F7 | Sparse 128³ smoke; single-scatter volume proof | Cycles volumes costly (5.0 unbiased volumes slowed CPU renders) | ≤ 60 s simulate; ≤ 1 s proof on CPU | T18 |

Not built: a VFX node graph, hero-scale solvers (> 10 M particles), learned simulators as ground
truth. Delegated: hero re-simulation in Houdini/EmberGen/Blender through NanoVDB/Alembic/USD
caches; imports come back labelled as imported.

### 11.4 Order

`materials` right after `studio` (same crate; affects every frame and the data product).
`soft` as soon as a build slot frees (cheap, disjoint files). `mpm` and `volumes` after the
motion tracks, which stay the critical path.

## 12. Realistic modelling for agents (v7)

Added 2026-12-05 from the owner's direction: models must be realistic and layered, and the agent
must not model in triangles or iterate by eye. Full plan: `MODELING.md`. In one paragraph: an
asset is six layers (structure, form, detail, surface, physical, rig) written as parts,
relations and semantic parameters; five form kernels (solid, signed-distance field, subdivision
cage, sheet, latent) evaluate it; `look` shows annotated views and a numeric sketch; a critic
stack (geometry, real-object priors, embeddings, realism), validated on real assets and injected
defects, returns findings with fixes; `fit` runs the search inside the engine; learned
generators are a draft that `lift` turns into an editable program plus residual. Markers G1–G9
and tiers T19–T22 are in `MODELING.md` §10; tracks and order in §11. First slice: `ir` + `look`
+ geometry and prior critics + 6 archetypes + `fit`. Research R15 (generative 3D, incl. how Tripo works) and R16
(agent modelling loops) are in and folded into `MODELING.md` v2.

## 13. The bar (v8): best on every axis, proven

Added 2026-12-05 from the owner's direction: solve what is unsolved for everyone, rewrite
whatever stands in the way (a new language is allowed), and be the best engine for realism and
world simulation of any kind — robots, drones, mechanisms, rooms, games. "Best" has four
measurable meanings; each has an owner document, a head-to-head, and a number to beat.

| Axis | "Best" means | Proven by | Plan |
|---|---|---|---|
| **Understanding** | an agent works on worlds far beyond its context, with the fewest tokens and tool calls, without depending on screenshots | T28 scale, T29 locality, T30 no-look, T31 persistence; trials against a Blender-Python agent and a game-engine agent; published benchmarks where runnable | `LANGUAGE.md` — the World Graph: the world is a database, text is a budgeted view, edits are patches, expectations persist |
| **Mechanisms and complex models** | hundreds of parts and dozens of joints that move correctly, from a brief | T23 closed forms, T23c continuous clearance, T25 engine trial, T25b 20-mechanism suite against the published 60 % / 0.50 | `ASSEMBLIES.md` |
| **Physics** | accuracy and speed at or beyond the reference simulators, for articulated robots, contact, drones and vehicles, deterministic | 34-test closed-form and conservation suite (T33), step-by-step parity with MuJoCo on public models, step-rate protocol (T14, T16, T27), flight and tyre validation data | `DYNAMICS.md` (research R18): decided — our own articulated-dynamics and contact core in staged gates S0–S10; the current library keeps collision detection |
| **Realism and density** | photographic surfaces and dense geometry rendered faster than Blender on the same hardware | T17 materials vs Cycles, T24 density scaling, trial one (moka pot) and its successors, equal-quality time (R-markers) | `MODELING.md`, PLAN §11, `ASSEMBLIES.md` §5 |

Rules that follow from this bar:

- No claim of "best" without a baseline we ran or a published number with its protocol; a draw
  is reported as a draw.
- Every checker has positive and negative controls and tolerances fixed before results.
- Where a public benchmark exists we run it; costly runs (external APIs, weeks of compute) are
  put to the owner first.
- Redesign is preferred to patching when a measured limit is structural (the legacy modelling
  language; tree-only multibodies; a flat scene without instances).

Track order from here (CPU-bound on this machine, so at most five builders at once):
running — `model`, `mech`, `materials`, `soft`; next — `actions` (motion passes its own judge),
`graph` (World Graph read side, T28/T29), `dyn` (physics core, after R18); then `dense`,
`lang`, `expect`, `figures`, `robots`, `exec`.

## 14. GPU: Metal first, then RTX (v9)

Added 2026-12-05 from the owner's direction: the engine must use the GPU on Apple silicon
(their machine: MacBook Pro, M5 Max) and on NVIDIA RTX, Metal first.

Where we stand [verified from code]: the renderer's GPU backend is written against a portable
layer (wgpu 31) that targets Metal, Vulkan and DX12 from one set of compute kernels, with a
software traversal and an optional hardware ray-query path, and CPU/GPU agreement tests — but it
has **only ever run on a software adapter**. Nothing has been measured on real hardware. The
Blender bridge already discovers Metal for Cycles. Physics and cloth are CPU-only.

Policy:

- **One codebase**: kernels are authored once and run on Metal, Vulkan and DX12; a native Metal
  or CUDA/OptiX path is added only where a measurement shows the portable path loses something
  that matters (hardware ray tracing on Apple silicon is the first thing to check).
- **Precision**: the CPU in f64 stays the reference; GPU paths run in f32 (Metal has no f64)
  and are checked against it with stated tolerances.
- **Order**: renderer on real Metal (correctness, then speed) → instancing and top-level
  acceleration for dense scenes → cloth/rope solver written GPU-first → batched physics →
  learned generators.
- **Acceptance on the owner's machine**: `bench/world/gpu/gpu_check.sh` builds the renderer with
  its GPU backend, records what the adapter supports, runs the agreement tests on the real
  adapter and times CPU, GPU compute and hardware ray queries. Its report is the first real
  data point; the plan is revised from it and from research R20.

### 14.1 What research R20 changed (2026-12-05)

Full report: `research/R20_gpu_metal_rtx.md`. Nothing below has run on real hardware yet.

- **Hardware ray tracing on the Mac needs no new code path** [verified in the library source by
  the lead]: the portable layer at our pinned version exposes ray queries on Apple silicon
  (macOS 15 or newer), so the existing `hw-rt` feature should run on an M5 Max as is.
- **First suspect if CPU and GPU disagree on Metal**: the layer compiles Metal shaders with
  Apple's default fast-math setting (the source sets no override). Fix if seen: ship shaders
  precompiled with fast math off, before touching any tolerance.
- **Limits to design around**: one storage binding ≤ 4 GiB (chunk large scenes), 29 buffers per
  stage, 65,535 work groups per dimension, no f64, no acceleration-structure refit on any backend
  (deforming meshes are rebuilt; static ones stay resident).
- **Expectation, not a result**: Cycles on an M5 Max scores about half an RTX 5090 with OptiX
  (Blender Open Data 5.2.0: 8,151 vs 16,127; RTX 4090 11,553). A 14-inch chassis loses 7–25 %
  under sustained load; the 16-inch holds. The kit therefore records a five-minute sustained run.
- **Physics on Apple GPUs is open ground**: the major batched simulators are CPU-only on macOS;
  small Metal-native engines report 0.3–1.9 M environment steps/s on M4-class chips.
- **OIDN ≥ 2.5.0 is required on M5** (earlier versions corrupt output there): the bridge's
  `doctor` must check it.

Markers (targets are estimates until the kit has run; R20 §9 has sources):

| Capability | Best published | M5 Max via Metal (target) | RTX 5090-class (target) |
|---|---|---|---|
| Path tracing, software traversal | ≈ 5 G rays/s (RTX 5080 laptop) | ≥ 0.4 G rays/s | ≥ 1.5 G rays/s |
| Path tracing, hardware traversal | ≈ 3.5 G primary rays/s on M5 Max (community) | ≥ 1 G incoherent rays/s | ≥ 3 G rays/s |
| Hardware vs software, same GPU | 2.1× (M5) | ≥ 2× | ≥ 2× |
| Batched articulated physics with contact | 1.86 M env-steps/s (M4 Max, community); 3.35 M humanoid (NVIDIA) | 0.2–0.5 M humanoid-class | 0.5–1.5 M |
| Cloth | ≈ 1.8 × 10⁹ vertex-iterations/s (RTX 4090) | 100 k vertices × 80 iterations ≤ 16 ms | ≥ 1.5 × 10⁹/s |

Decisions (confidence in brackets):

1. Run the kit on the owner's Mac before building anything GPU-specific [high]. Results that
   change the plan: ray queries failing or slower than software → native Metal path early;
   agreement tests failing only on Metal → fast math; software traversal under 0.2 G rays/s →
   restructure the kernel before anything else; more than 15 % slowdown in the sustained run →
   quote sustained numbers, not peaks.
2. Renderer kernels stay in the current shading language over the portable layer [medium-high].
   Physics and cloth kernels: a one-week spike of Rust-authored kernels against hand-written
   ones, on a shared core used by both CPU and GPU, decides the authoring route [medium].
3. No direct CUDA/OptiX path now [high for rendering, medium for physics]; RTX is reached through
   Vulkan/DX12. Revisit if measured more than 1.5× behind Cycles OptiX at equal samples.
4. A native Metal side path only for what the portable layer lacks and a measurement shows we
   need: refit for skinned characters, curves, Apple's real-time denoiser for previews [medium].
5. Order: kit → renderer correct on Metal → speed → hardware traversal with instancing for dense
   scenes → cloth/rope GPU-first → batched physics (S11, after the CPU contact gate) → preview
   denoiser → learned models as a sidecar.

Test T34 (GPU acceptance, on the owner's hardware): agreement tests pass on the real adapter;
hardware and software traversal give the same picture within the existing tolerance; timings
recorded for the three backends on four scenes; sustained-load curve recorded. Baseline: Cycles
on the same machine and device, same scene, time to equal noise.

`DYNAMICS.md` said a GPU solver was "not built now"; that stands for the first slices (parity
with the reference comes first) but batched GPU simulation is now a planned stage, not excluded.
