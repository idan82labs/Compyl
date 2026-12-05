# Forma World — master plan

Status: v4 (v3 + the engine as a simulation and data substrate, section 9). v3: hybrid + in-engine ray tracing. v2 kept Blender as the only final renderer; v3 adds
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
