# R18 — An "ultra-grade" physics core: state of the art, markers, tests, and a build plan (Dec 2026)

Date: 2026-12-05. Scope: articulated rigid-body dynamics and contact for robots, drones, mechanisms, characters and general worlds; Rust, f64, deterministic, CPU-first (4 cores, no GPU).
Tags: **[P]** published, with URL and the date it was accessed or published. **[M]** measured in this session (scripts: `/tmp/claude-0/s/929233847937/scratchpad/work/r18bench/scripts/`). **[I]** my inference. **[P-nr]** published, recalled but not re-checked this session.
Every web source was accessed on 2026-12-05 unless another date is given.

## 0. Findings that change earlier internal research

1. **PLAN §10 marker S1 is stale and about 4× too low.**
   - S1 says "MuJoCo ≈ 14k steps/s per thread". R10 derived that from a 128-thread aggregate.
   - Measured [M], MuJoCo 4.1.0 single thread on this machine: `humanoid.xml` costs **17.2 µs/step (≈58k steps/s)**. Conditions: dt 5 ms, Euler, Newton solver, 13.5 contacts and 50 constraint rows per step. This shared 4-core Xeon @2.3 GHz ran at load average 8–11, so the figure is a pessimistic bound.
   - Older figures agree: 33.6–44.6 µs (22–30k steps/s) per thread on a Ryzen 5950X under MuJoCo 2.3.x (2023, https://github.com/google-deepmind/mujoco/issues/986 , https://gist.github.com/breakds/14fdbbfc911177dacfefaa7439eab5c1) [P]. MuJoCo 4.1 (2026-12-01) reports a further "~1.4× faster" CPU step from a new 4-wide SIMD layer (https://mujoco.readthedocs.io/en/latest/changelog.html) [P].
   - **New S1 target: humanoid ≤ 34 µs/step on this machine (within 2×), with ≤ 17 µs as the stretch goal.**
2. **R4's "do not write an in-house dynamics engine" holds for general worlds, not for the new bar.**
   - R4's own data: impulse-joint loops lose 25 % amplitude in 10 periods.
   - Rapier couplings act at velocity level, and there are no cams (R17).
   - Dimforge still lists a robotics solver as future work; its Q3 2026 report adds AVBD to its GPU engine instead (https://dimforge.com/blog/2026/01/09/the-year-2025-in-dimforge/ , https://dimforge.com/blog/2026/10/25/dimforge-Q3-technical-report/) [P].
3. **"Newton rigid = MuJoCo Warp" (R4 §4, R10) is stale.** Newton now has Featherstone, Kamino (maximal-coordinate proximal ADMM with loops and restitution, beta) and Skild's Steel (generalized, experimental), most with a run-to-run deterministic mode (https://newton-physics.github.io/newton/latest/solvers/index.html) [P].
4. **MuJoCo changed since R4/R10 [P, changelog]:**
   - `ipc` flag, flex only (3.14, 2026-09-22);
   - speculative contacts (4.0.0, 2026-11-06);
   - batch API bit-identical at any thread count (3.17) — [M] confirmed here for 1 vs 4 threads;
   - `implicitfast` gyroscopic derivatives (3.11).
5. Still true: **no engine publishes gear-phase or loop-closure drift numbers** (R17; I found none either).

## 1. Engines, late 2026 (Q1)

| Engine | Coordinates / integrator | Contact model | Loops & coupling | Determinism | Gradients | Licence | Evidence |
|---|---|---|---|---|---|---|---|
| **MuJoCo 4.1** (C) | generalized; Euler (semi-implicit, implicit damping), implicitfast, RK4, discrete | convex soft constraints (solref/solimp), primal Newton/CG/PGS, pyramidal or elliptic cones; no restitution coefficient | `connect`/`weld`, joint polynomial (quartic), fixed/spatial tendons; all soft | bitwise across thread counts [M] | finite differences (`mjd_transitionFD`), analytic smooth derivatives for the implicit integrators | Apache-2.0 | §2, §3 |
| **MJX / MuJoCo Warp** | same model on JAX / Warp (NVIDIA) | same; Warp has no PGS and no implicitfast | same | MJX: no run-to-run variance; Warp showed variance (R10 GPUSimBench) | MJX via JAX; Warp "not yet" (issue #500) | Apache-2.0 | humanoid 950k SPS on an A100, batch 8192 (https://mujoco.readthedocs.io/en/3.5.0/mjx.html) [P] |
| **Newton 1.x** (Linux Foundation) | multiple solvers: generalized (MuJoCo, Featherstone, Steel), maximal (XPBD, SemiImplicit, Kamino, VBD) | per solver | Kamino: loops and hard contact (beta) | most solvers run-to-run with deterministic mode | "basic" for Featherstone/SemiImplicit only | Apache-2.0 | docs above |
| **Genesis 1.5** | generalized (Taichi) plus MPM/SPH/PBD/FEM | MuJoCo-like | equality | deterministic mode ≈ −15 % (R14) | partial | Apache-2.0 | claimed 43 M FPS on a Franka; independent re-run **0.29 M** after fixing substeps, idle actions and disabled self-collision (https://stoneztao.substack.com/p/the-new-hyped-genesis-simulator-is , 2024-12-20) [P] |
| **Drake 1.58** | generalized MultibodyPlant; discrete SAP, or CENIC error-controlled integration | compliant point contact plus **hydroelastic** (pressure fields); SAP is convex with global convergence (https://arxiv.org/html/2110.10107v2) [P] | coupler, distance, ball, weld; automatic loop breaking | CPU deterministic [P-nr] | AutoDiffXd | BSD-3 | humanoid 1000 steps at 10 ms: Drake 5.46 s vs MuJoCo 1.51 s (with gradients, Dojo Table V, https://arxiv.org/html/2203.00806v5) [P] |
| **Isaac Lab / PhysX 5** | reduced-coordinate articulations (tree), TGS/PGS | iterative impulse | loops via a joint excluded from the articulation; mimic joints | deterministic on the same platform, build and thread-independent; **not** across platforms or compilers; enhanced determinism not on GPU (https://nvidia-omniverse.github.io/PhysX/physx/5.6.0/docs/API.html) [P] | none | BSD-3 (PhysX) | G1 rough 94k FPS on a 4090 (R10) |
| **Brax / Bullet 3.2.7 / Jolt / Simbody** | Brax wraps MJX; Bullet Featherstone + MLCP; Jolt maximal sequential impulses; Simbody generalized, error-controlled | — | Bullet gear [P-nr] | Jolt cross-platform build (R4) | Brax JAX | various | Bullet stale (no cp313 wheel, R4) |
| **Chrono** | maximal DAE; HHT, NSC or SMC | complementarity or penalty | gears with phase enforcement, pulleys, rack-pinion (R17) | — | none | BSD-3 | validation reports (§6) |
| **RaiSim** | generalized; per-contact **bisection** solver on the exact friction cone | hard | — | — | — | proprietary | 18-DoF quadruped step < 20 µs (2018, https://doi.org/10.1109/lra.2018.2792536) [P]; best ANYmal speed in SimBenchmark (https://leggedrobotics.github.io/SimBenchmark/) [P] |
| **Dojo** | **maximal** coordinates; variational (midpoint) integrator | NCP with exact second-order friction cone; primal-dual interior point | joints as constraints | — | implicit-function gradients, smoothed by a central-path parameter κ | MIT; **unmaintained since 2023-04** (https://github.com/dojo-sim/dojo.jl) [P] | humanoid 1.75 s vs MuJoCo 1.51 s (Table V) [P] |
| **Pinocchio 3 / Simple** | generalized; ABA, CRBA, RNEA plus analytic derivatives, constrainedABA, LCABA | Simple: proximal **ADMM on the NCP** with the de Saxcé correction, rigid or compliant (RSS 2024, https://arxiv.org/html/2405.17020) [P] | loops via LCABA / proxBBO | — | analytic and codegen | BSD-2 / BSD-3 (Simple released 2025-05-26, https://github.com/Simple-Robotics/Simple) [P] | §2 |
| **Rapier 0.36.1** | multibody (tree, reduced) plus impulse joints; soft-TGS substeps | soft springs, "twist" friction | velocity-level linear DoF coupling; impulse loops | bitwise across platforms and WASM (R4) | none | Apache-2.0 | R4 |

**Takeaway [I]:**
- Robotics consensus: generalized coordinates plus a convex or proximal constraint solve.
- Maximal coordinates win piles, GPU throughput and deformables.
- Exact-contact front-runners: Drake SAP/CENIC and Simple ADMM.

## 2. Speed markers (Q2)

**MuJoCo 4.1 on this machine [M]** (Python `mj_step` loop, best of 5 runs, loop overhead subtracted, load average 8–11; testspeed-like control noise):

| Model (Menagerie scene) | nv | Integrator / cone | Contacts, rows | µs/step | steps/s |
|---|---|---|---|---|---|
| humanoid.xml (falls, then lies) | 27 | Euler / pyramidal | 13.5, 50.5 | **17.2** | 58k |
| Unitree G1 | 35 | implicitfast / pyramidal | 5.5, 51 | **46.9** | 21k |
| Franka Panda | 9 | implicitfast | 0, 1 | **8.4** | 119k |
| Unitree Go2 | 18 | Euler / elliptic | 10.3, 58 | **22.4** | 45k |
| ANYmal C | 18 | Euler / elliptic | 4.0, 36 | **15.3** | 65k |

**Per-algorithm costs [M].** Each figure includes about 0.2–0.5 µs of Python call overhead, so the sub-µs entries are upper bounds.

| Algorithm | humanoid (nv 27) | G1 (nv 35) |
|---|---|---|
| kinematics | 1.1 µs | 2.2 µs |
| CRBA | 0.63 µs | 0.90 µs |
| factorM | 0.54 µs | 0.74 µs |
| RNEA | 0.81 µs | 1.08 µs |
| collision | 3.8 µs | 5.7 µs |
| full forward | 15.3 µs | 23.0 µs |
| full inverse | 10.5 µs | 16.8 µs |
| `mjd_transitionFD` (centred) | 1.54 ms | 3.03 ms |

On the humanoid, RK4 costs **54.8 µs** against 15.0 µs for Euler.

So **collision plus building and solving the constraint problem is ~75 % of the step**, not the tree algorithms [M]. This matches the 2023 profiler: position 51 % (collision 25 %), constraint 36 % (issue #986) [P].

**Pinocchio [P]:**
- RSS 2018 (single core at 2.2 GHz, turbo off), https://www.roboticsproceedings.org/rss14/p38.pdf :

  | Algorithm | KUKA (7 DoF) | HyQ (18 DoF) | Atlas (36 DoF) |
  |---|---|---|---|
  | RNEA | 1.20 µs | 2.14 µs | 5.51 µs |
  | analytic ∂RNEA | 3.34 µs | 7.01 µs | 16.72 µs |
  | ABA | 1.78 µs | 4.28 µs | 9.81 µs |
  | analytic ∂ABA | 5.78 µs | 14.24 µs | 45.20 µs |
  | finite differences of ABA | 22.7 µs | 94.2 µs | 470 µs |

- Pinocchio paper (SII 2019, https://doi.org/10.1109/sii.2019.8700380): ~1 µs for arms, ~3 µs for legged robots; code generation gives ÷3 to ÷8.
- Humanoid CRBA 1.43 µs (0.73 µs with codegen); ∂RNEA 5.0 µs (https://github.com/stack-of-tasks/pinocchio/discussions/2383, 2024).
- constrainedABA (T-RO 2025, https://doi.org/10.1109/tro.2024.3502515): Talos 5.43 µs vs 10.6 µs for LTL.
- LCABA (https://www.ajaysathya.com/assets/pdf/LCABA.pdf):
  - Digit 9.1 µs vs 25 µs (ABA alone 5.3 µs);
  - two Digits holding a box: 22 µs vs **160 µs**.

**Batched CPU [M]:**
- `mujoco.rollout`, 16 rollouts × 1000 steps:
  - humanoid: 48k steps/s on 1 thread, 75k on 4;
  - G1: 28.7k on 1, 46k on 4.
- Results were **bitwise identical** between 1 and 4 threads.
- The poor scaling here comes from the shared load.
- On an idle 5950X, the 2023 runs had 16–20 threads giving 366–434k humanoid steps/s (issue #986, gist) [P].

**GPU (cite only; we cannot run it):**

| Engine / model | Throughput | Source |
|---|---|---|
| MJX humanoid | 950k SPS (A100) | [P] |
| MJX-Warp humanoid | 3.35 M | R10 |
| Isaac Lab G1 | 94k | R10 |
| Franka, no contact | Genesis 11.1 M | R10 |
| 27-cube pile | Genesis 22k vs Isaac 472k | R10 |
| Aerial Gym, 2¹⁶ quadrotors | 4.43 M SPS (3090) | https://arxiv.org/pdf/2503.01471 [P] |
| AVBD, 110k blocks | 3.5 ms solve (4090) | https://graphics.cs.utah.edu/research/projects/avbd/Augmented_VBD-SIGGRAPH25.pdf [P] |

Caveats:
- Contact-free figures overstate contact-rich throughput by 10–500×.
- Real-time factor scales with dt: a 15 ms vs 2 ms step is 7.5× (Tassa, issue #986) [P].

**What matching MuJoCo single-thread on a humanoid requires [I]** (17 µs, ~13 contacts):

| Part | Budget |
|---|---|
| tree algorithms (RNEA ≤ 1 µs) | ≤ 4 µs |
| capsule/plane collision | ≤ 4 µs |
| constraint assembly and solve (~50 rows, warm-started, 2–5 Newton iterations) | ≤ 8 µs |

It also needs zero allocation per step and monomorphized joints.

- **1.0–1.5× MuJoCo's time is realistic.** Beating its single-instance latency needs per-model code generation.
- **Throughput can be beaten** by SoA batching of 4 or 8 environments per f64 SIMD lane. This machine has AVX-512F [M]; MuJoCo batches by thread.

## 3. How accuracy is tested (Q3)

**What the field publishes [P]:**
- **Erez, Tassa & Todorov, ICRA 2015** (https://roboti.us/lab/papers/ErezICRA15.pdf):
  - "consistency" speed–accuracy curves for h from 1/64 ms to 32 ms;
  - "MuJoCo wins the robotics-related tests, while the gaming engines win the gaming-related tests";
  - RK4's advantage "lost in the presence of contact";
  - Cartesian coordinates conserve linear momentum better.
- **SimBenchmark:** MuJoCo "cannot simulate" bouncing and elastic tests, and "has consistent slip without no-slip iteration".
- **Acosta, Yang & Posa, RA-L 2022**, 550 real cube tosses (https://dair.engineering.upenn.edu/assets/pdf/Acosta2022.pdf):
  - position error 13.5 % of cube width (Drake), 14.9 % (Bullet), 25.1 % (MuJoCo);
  - all engines "fail to reproduce elasticity".
- **GAUGE 2026** found "no uniformly faithful engine" (R4).
- **SAP/ICF**: convex relaxations glide during slip by φ = μ(δt+τ_d)‖v_t‖, which "does not vanish as the time step is reduced" when dissipation is non-zero (https://arxiv.org/html/2312.03908 , https://arxiv.org/html/2511.08771).
- **CENIC**, Spot drop at 1 ms with default settings: MuJoCo allowed 3.1 cm of penetration against 6.4 mm for CENIC. On a dish rack, error control at 10⁻³ removed the visible artefacts at 342 % real time, while fixed 2 ms steps still showed them.

**The suite to adopt** (≥ 25 tests; closed form or reference; tolerance = "best published or best measured" → our gate). Tolerances not otherwise sourced are [I], based on R4 [M] and the MuJoCo RK4 result in R4.

| # | Test | Reference | Gate |
|---|---|---|---|
| 1 | Free fall | bias = g t h/2 (symplectic Euler) | exact to 1e-12 |
| 2 | Projectile range and apex | v² sin2α/g | 1e-9 relative, contact-free |
| 3 | Large-angle pendulum | T = 4√(I/mgL)·K(sin θ₀/2) | RK4 ≤ 1e-9 (MuJoCo 1.3e-9, R4); Euler ≤ 1e-5 |
| 4 | Double pendulum / 7-link chain energy over 10⁴ steps | E constant | ≤ 1e-8 relative (RK4 or variational); report drift slope for Euler |
| 5 | Free-floating "astronaut" | linear and angular momentum conserved | linear ≤ 1e-12, angular ≤ 1e-9 |
| 6 | Torque-free symmetric top | precession Ω = (I₃−I₁)ω₃/I₁ (body frame) | ≤ 1e-8 |
| 7 | Dzhanibekov, intermediate axis | ‖L‖ and E constant; flip period from elliptic integrals | ‖L‖ ≤ 1e-9 over 100 s; period ≤ 1e-4. Explicit gyroscopic terms blow up — a known failure |
| 8 | Heavy (Lagrange) top / gyroscope | Ω ≈ mgl/(I₃ω₃); nutation bounds from a cubic | ≤ 1e-4 |
| 9 | Spring–mass / damped oscillator | T = 2π√(m/k); log decrement | ≤ 1e-6 |
| 10 | Block sliding on incline | a = g(sinθ − μcosθ) | ≤ 1e-3 m/s² (Rapier 1.3e-3 at h = 1/960, R4) |
| 11 | Stick/slip threshold | sticks iff μ ≥ tanθ | correct at \|μ/tanθ − 1\| ≥ 0.01; creep ≤ 0.1 mm/s (MuJoCo creeps 0.4 mm, R4) |
| 12 | Rolling sphere, cylinder, hoop | a = g sinθ/(1+I/mr²); slips iff tanθ > μ(1+mr²/I) | ≤ 0.1 % |
| 13 | Bowling ball | rolls after t = 2v₀/(7μg), at v = 5v₀/7 | ≤ 0.5 % |
| 14 | Spinning disk with torsional friction | uniform pressure: τ = (2/3)μmgR, so t_stop = 3Rω₀/(4μg) | ≤ 2 % (needs a torsional-friction model) |
| 15 | Diagonal sliding box | path stays straight; friction is anti-parallel to slip | ≤ 0.1° deviation (a pyramidal cone fails; elliptic passes) |
| 16 | Gliding artefact | resting height during slip at 1 m/s | ≤ 0.1 mm offset |
| 17 | Restitution | h_{n+1}/h_n = e²; Zeno total time t₀(1+e)/(1−e) | ±0.01 on e² (Rapier ±0.012, R4) |
| 18 | Head-on two-sphere collisions, e = 0 and e = 1 | momentum conserved; swap or common velocity | momentum 1e-12; velocity 1 % |
| 19 | Newton's cradle, 5 balls | one in → one out; E and p conserved | out-ball speed ≥ 95 % of in (needs sequential impacts or stiff compliance) |
| 20 | Painlevé rod | no energy gain, no NaN, finite impulses | qualitative plus E non-increasing |
| 21 | Stack of 10 cubes; 20-level pyramid | at rest | drift ≤ 1 mm over 10 s; sag reported (MuJoCo 1.6 mm, R4) |
| 22 | House of cards; masonry arch | static if the thrust line and friction admit it (equilibrium LP oracle) | outcome matches the LP; MuJoCo models exist (changelog) |
| 23 | Mass ratio 1000:1 (heavy box on light box; 50-link chain with heavy end, AVBD Fig. 7) | constraint error | ≤ 1e-6 m |
| 24 | Four-legged table, symmetric load | each leg carries mg/4 (with compliance; undefined when rigid) | ≤ 1 % |
| 25 | Hertz impact duration, sphere on plane | t_c = 2.87(m*²/(R*E*²v))^{1/5} | ≤ 5 % (compliant or hydroelastic only) |
| 26 | Slider-crank and four-bar under load | kinematic closed forms (R17 §3.3); loop residual | position residual ≤ 1e-10 m over 10⁵ steps |
| 27 | Gear train, rack-pinion, belt | ω ratio; **phase after 10⁴ rev** | phase ≤ 1e-9 rad (position-level); report the velocity-level baseline |
| 28 | Cam with flat and roller follower | lift table s(θ); contact force ≥ 0 | lift ≤ 1e-9 (holonomic); contact-cam ≤ 0.1 mm |
| 29 | Hooke joint | ω₂/ω₁ = cosβ/(1 − sin²β cos²θ₁) | ≤ 1e-9 |
| 30 | Inverse dynamics round trip | ABA(RNEA(q, q̇, q̈)) = q̈; RNEA vs `mj_inverse` | ≤ 1e-12 (ours already 1e-14) |
| 31 | Contact-force sum at rest | Σf = mg | ≤ 1e-6 relative |
| 32 | Quadrotor hover and step response | Σk_fω² = mg; first-order motor τ | ≤ 0.1 % |
| 33 | Ground effect | T_IGE/T_OGE = 1/(1−(R/4z)²) (Cheeseman–Bennett, [P-nr]; same form as gym-pybullet-drones Eq. 5) | exact to the model |
| 34 | Vehicle steady-state cornering | understeer gradient K = (m/L)(b/C_αf − a/C_αr) | ≤ 1 % against the bicycle model |

Also run Erez-style consistency curves on the humanoid and G1, the energy slope per integrator, and native/WASM/1-vs-4-thread hashes for every test.

## 4. Contact and friction model (Q4)

| Model | Physics | Cost / scaling | Artefacts | Derivatives |
|---|---|---|---|---|
| MuJoCo convex soft (primal Newton) | regularized Coulomb, elliptic or pyramidal | ~8 µs for 50 rows [M]; dense Delassus per island (sparse in generalized coordinates) | creep and slip under load, softness, glide; no restitution | smooth, via the implicit function theorem; FD in practice |
| Drake SAP + hydroelastic | physically parameterized compliance (k, τ_d), pressure fields | Newton with exact line search, global convergence, quadratic locally; 25–50× faster than Gurobi below 40 bodies [P] | glide μ(δt+τ_d)‖v_t‖; none during stiction | yes |
| Simple ADMM-NCP (de Saxcé) | exact Coulomb cone, rigid **or** compliant, no glide | wins on ill-conditioned problems (hands, stacks, humanoid) against PGS/SCS [P]; per-iteration Cholesky via the tree | needs iterations to tight tolerance | yes (implicit) |
| PGS / TGS / soft-step (Rapier, PhysX, Box2D-family) | velocity-level, cone approximations | cheapest per contact, linear in contacts; Gauss–Seidel ordering | mass-ratio failure, drift, weak friction (Rapier's Coulomb mode ~6.5 % weak, R4) | poor |
| XPBD / AVBD | positional, primal (AVBD) | GPU-parallel; AVBD handles 50,000:1 mass ratios [P] | XPBD stretching at high mass ratio | no |
| Dojo interior point | exact cone, hard contact, smooth gradients via κ | Newton plus a KKT solve per iteration; humanoid ≈ MuJoCo, A1 4.7× slower [P] | — | yes, best-in-class smooth |
| IPC / Rigid-IPC / ABD | guaranteed intersection-free | Rigid-IPC 13–5,800 s per scene; ABD 2.5–34× faster but still seconds to minutes (https://github.com/Autodesk/affine-body-dynamics) [P] | none geometric | yes (barrier) |

**Recommendation [I]:**
- **Primary:** a SAP-style convex, compliant, primal Newton solve in generalized coordinates.
  - MuJoCo's solref/solimp is an exact special case, so contacts can be checked one for one against MuJoCo.
  - Defaults are physical parameters (k, τ_d, e).
  - Why: unique solution, proven convergence, gradients, good in stiction.
- **Fallback / accuracy mode:** Simple's ADMM-NCP for exact Coulomb with no glide or creep. It shares the Cholesky machinery.
- **Piles:** islands, sleeping and PGS/CG on the same cost; Rapier until measured.
- **Do not build:** IPC or XPBD for robots.

## 5. Algorithms with enough published detail to implement (Q5)

All of these can be implemented and checked against a reference implementation:

- **Tree algorithms and source pipeline:**
  - Featherstone ABA, RNEA, CRBA and sparse LTLᵀ (2008 book) [P-nr];
  - MuJoCo's documented pipeline, with Apache source to diff against.
- **Derivatives:** Carpentier–Mansard analytic derivatives, 3–4× the base cost [P].
- **Constrained and loop dynamics:** constrainedABA/proxPV (T-RO 2025) and LCABA/proxBBO (2025), both O(n+m) and proximal-robust to redundant constraints — our mate case [P].
- **Contact solvers:**
  - SAP (Hessian in Appendix D, convergence in Appendix E);
  - ICF/CENIC;
  - Simple ADMM (Alg. 1, BSD code) [P].
- **Integration and scaling:**
  - implicitfast;
  - variational integrators (Dojo eqs. 16–17);
  - union-find islands (MuJoCo 3.11);
  - 4-wide SIMD (MuJoCo 4.1) [P].
- **Defer [I]:** per-model code generation, which gives 2–8× [P].

## 6. Robots, drones, vehicles (Q6)

**Robot-learning minimum [I, from the MuJoCo/Newton feature tables]:**
- MuJoCo actuator semantics: motor, position (kp), velocity (kv), and gain/bias with a first-order filter for delay; armature, frictionloss, damping and soft limits; fixed and spatial tendons.
- Sensors: IMU, framequat, joint position/velocity, actuator force, F/T and touch, each with noise, bias and latency.
- Per-episode randomisation hooks.
- Import: MJCF first, so T14 becomes "every Menagerie arm, quadruped and humanoid within tolerance of MuJoCo"; URDF next; USD later.

**Drones:**
- **Simulators:**
  - gym-pybullet-drones (CPU) models drag D = −k_D(Σ2πP_i/60)ẋ, ground effect k_G k_F (r_P/4h)² P², and Gaussian downwash (https://arxiv.org/html/2103.02142v3) [P];
  - Aerial Gym adds motor dynamics and linear/quadratic drag [P];
  - Flightmare, RotorS, Pegasus and PX4/ArduPilot SITL [P-nr].
- **Validation data: NeuroBEM** (RSS 2021, https://rpg.ifi.uzh.ch/docs/RSS21_Bauersfeld.pdf) [P]:
  - 96 flights, 1.8 M samples, up to 18 m/s; motor τ = 33 ms;
  - x–y force RMSE: quadratic 1.536 N, BEM 0.803 N, BEM+NN 0.204 N;
  - closed-loop position RMSE about 0.8 m for prior models against < 0.3 m;
  - the quadratic model fails above about 5–7 m/s.
- **Minimum credible set [I]:**
  - rotors: k_f ω² and k_m ω², motor lag, saturation;
  - linear rotor drag (Faessler 2018 [P-nr]);
  - ground effect;
  - optional BEM;
  - Dryden/von Kármán wind (MIL-HDBK-1797 [P-nr]);
  - strip-theory fixed wing;
  - IMU noise.
- **Gate:** replay NeuroBEM motor speeds and report force RMSE against the BEM row.

**Wheeled vehicles:**
- **Models:** Pacejka (Pac89, Pac02), TMeasy, Fiala/brush.
- **Chrono's validation** [P]:
  - Pac02 against Adams/Car: agrees in pure slip, differs in combined transient slip (TR-2014-14);
  - against KRC steady-state cornering data (https://api.projectchrono.org/wheeled_tire.html).
- **Minimum [I]:** brush/Fiala for robots, Pac02 TIR files for cars, relaxation length, joint-based suspension.
- **Gate:** test #34 plus a Chrono cross-check.

## 7. Gradients and system identification (Q7)

- **Users:** trajectory optimisation and MPC (iLQR/DDP every step; MJPC uses finite differences), system identification (finite differences are usually enough), and niche RL.
- **Best available:**
  - Pinocchio analytic derivatives: Atlas ∂ABA 45 µs against 470 µs by finite differences [P];
  - MuJoCo finite differences: 1.5 ms per humanoid transition [M];
  - Dojo and Simple: implicit derivatives through contact [P];
  - MJX: JAX; MuJoCo Warp: none yet [P].
- **Design impact [I]:** yes, from day one, but cheaply:
  1. make the smooth-dynamics layer (spatial algebra, RNEA/ABA/CRBA) generic over a scalar trait, so dual numbers verify the analytic derivatives;
  2. keep the state copyable and deterministic, so finite differences are exact and repeatable;
  3. pick a contact solve with a well-defined optimality system (convex SAP or proximal NCP), so implicit-function derivatives can be added later.

  Do not make the whole engine AD-generic.

## 8. Determinism (Q8)

| Engine | Guarantee | Source |
|---|---|---|
| Rapier enhanced-determinism | bitwise across x86, WASM and thread counts | R4 [M] |
| Jolt, Box3D | cross-platform deterministic builds | R4 [P] |
| MuJoCo | bitwise across thread counts in the batch API | [P][M]; cross-ISA not claimed [I] |
| PhysX | same platform and build only; not on GPU for enhanced mode | [P] |
| Newton | run-to-run on GPU for several solvers with a deterministic mode | [P] |
| Genesis | deterministic mode costs ~15 % | R14 |

**Cost for us [I]:** about 0–10 %:
- fixed-order reductions;
- explicit `mul_add` only (Rust does not contract FMA by itself);
- `libm` transcendentals (R4);
- deterministic island order;
- no hash-map iteration in the solver.

## 9. Markers

| Capability | Best published / measured | Holder, source, date | Protocol | Our target (CPU f64) |
|---|---|---|---|---|
| Humanoid single-thread step | 17.2 µs [M]; 33.6–44.6 µs on a 5950X with v2.3 (2023) [P], ≈ 1.4× less with v4.1 [I] | MuJoCo 4.1; this machine, 2026-12-05 | testspeed-like, dt 5 ms, Euler, Newton, noise 0.01 | ≤ 34 µs (2×) at v1; **draw (≤ 20 µs) is the honest top target** |
| G1 / Go2 / Panda step | 46.9 / 22.4 / 8.4 µs [M] | MuJoCo 4.1 | Menagerie scene.xml defaults | within 1.5× |
| RNEA, 36 DoF | 5.5 µs (2018 laptop, no turbo); MuJoCo humanoid ≤ 0.8 µs [M] | Pinocchio; MuJoCo | random states | ≤ 1 µs at 27–35 DoF |
| ∂ABA, 36 DoF | 45 µs analytic | Pinocchio RSS 2018 | random states | ≤ 30 µs; ≥ 10× faster than finite differences |
| Constrained FD with loops | LCABA 9.1 µs (Digit) | Sathya & Carpentier 2025 | 1 proximal iteration | ≤ 15 µs |
| Batched CPU humanoid | 366–434k SPS on 16–20 threads of a 5950X (2023) | MuJoCo | testspeed nthread | per-core ≥ MuJoCo with 4-lane SoA |
| Pendulum period | 1.3e-9 (RK4) | MuJoCo (R4) | 10 periods | ≤ 1e-9 |
| Loop/gear phase drift | **unpublished** | — | 10⁴ revolutions | ≤ 1e-9 rad — **a field first** |
| Sim-to-real cube toss | 13.5 % of cube width (Drake) | Acosta 2022 | 550 tosses, tuned | ≤ Drake — **draw** |
| Penetration at 1 ms, Spot drop | 6.4 mm (CENIC) vs 3.1 cm (MuJoCo) | Kurtz & Castro 2025 | defaults | ≤ 5 mm |
| Drone force model | 0.204 N x–y RMSE (BEM+NN); 0.803 N BEM | NeuroBEM 2021 | held-out test set | BEM-level (≤ 0.85 N) without learning |
| Determinism | bitwise x86 = WASM = threads | Rapier (R4) | hash | same, plus x86 = ARM |
| GPU batched | 0.95–3.35 M SPS humanoid | MJX / MJWarp | — | **do not compete**; export MJCF |

## 10. Recommended architecture

**Ranked alternatives:**

1. **(Recommended, confidence medium-high)** Our own generalized-coordinate core for everything articulated, including free bodies as 6-DoF roots. Components:
   - Featherstone algorithms with sparse LTLᵀ;
   - a constraint layer with soft and holonomic equality (loops, gears, cams, belts, screws), limits, and contacts;
   - a SAP/MuJoCo-compatible convex primal Newton/CG solver per island;
   - an ADMM-NCP accuracy mode;
   - position-level projection of holonomic constraints after each step;
   - integrators: semi-implicit Euler (default), implicitfast, RK4 (verification) and an optional variational midpoint.

   parry stays for collision detection. Rapier stays for loose-prop piles and soft bodies, coupled one-way at first (props see robots as kinematic), until the island PGS path is measured.
2. **(Alternative, medium-low)** Maximal coordinates with AVBD/proximal ADMM (Kamino-style): uniform, GPU-ready, good at loops. But joint drift and mass-matrix conditioning hurt robots, and MuJoCo agreement becomes approximate.
3. **(Reject for now)** Wrapping MuJoCo via FFI: fastest route to robotics fidelity, but no Rust ownership of cams, gears or determinism-on-WASM, and it is a C dependency. Keep it as the reference oracle only.

**Staged build order** (each stage gates on a verification test):

| Stage | Build | Gate |
|---|---|---|
| S0 | Model IR from MJCF/URDF; joint types; Menagerie loader | mass/inertia round-trip 1e-12 against MuJoCo `mj_setConst` |
| S1 | Kinematics, CRBA, sparse factor, ABA, RNEA, bias forces | M, qfrc_bias, qacc ≤ 1e-12 against MuJoCo on 1,000 random states × 6 Menagerie models; ABA∘RNEA identity |
| S2 | Contact-free integrators (Euler, implicitfast, RK4) and actuators (MuJoCo gain/bias/dyn) | trajectories equal MuJoCo ≤ 1e-10 over 1 s (contacts disabled); suite tests 1–9, 30 |
| S3 | Holonomic constraints: connect, weld, joint polynomial, fixed tendon; **gear/cam/belt as g(q)=0**; constrainedABA/LCABA or KKT; projection | tests 26–29; loop residual 1e-10; gear phase 1e-9 after 10⁴ rev; MuJoCo equality agreement at matched solref |
| S4 | Collision via parry (primitives, convex, heightfield) to MuJoCo-style contact frames; exclusion rules | contact sets equal MuJoCo `mj_collision` on 10⁴ random poses (count, depth ≤ 1e-9) |
| S5 | Convex soft-contact solve (MuJoCo-param special case, then physical SAP params), elliptic cone, warm start, islands, sleeping | `qacc` equals MuJoCo ≤ solver tolerance (1e-8) per step; humanoid/G1 1-s trajectories within chaos-limited bands; tests 10–18, 21, 24; **S1 speed gate** |
| S6 | Batching: SoA 4-lane environments; thread pool; determinism hashes | bitwise 1 vs 4 threads; native = WASM; throughput ≥ MuJoCo per core |
| S7 | ADMM-NCP accuracy mode; restitution; torsional/rolling friction | tests 14–16, 19, 22, 23 beat MuJoCo; glide ≤ 0.1 mm |
| S8 | Analytic derivatives (RNEA/ABA), finite differences on deterministic copies; implicit contact derivatives later | dual-number check ≤ 1e-10; Pinocchio-style timing |
| S9 | Drone module (rotors, motor lag, drag, ground effect, Dryden); tyre module (brush/Fiala, Pac02) | tests 32–34; NeuroBEM open-loop replay; Chrono cross-check |
| S10 | Error-controlled integration (CENIC-like) | work–precision plot against fixed step |

**Keep from Rapier/parry:**
- parry narrow-phase, BVH and queries: indefinitely, behind our contact-frame adapter;
- Rapier: soft bodies and large free-body piles until S5/S6 measure our island path; re-decide then [I].

**Do not build now:**
- GPU solver;
- IPC;
- XPBD/AVBD for robots;
- hydroelastic pressure fields (add after S7 if grasp fidelity requires it);
- per-model code generation;
- learned actuator nets;
- deformable–articulated two-way coupling;
- fixed-wing aerodynamics beyond strip theory;
- FEA tyres.

## 11. Could not verify

- **Benchmark pages I could not read:** MuJoCo's official 5950X table (image only); MuJoCo Warp nightly numbers (JS page); Simple's speeds (bar chart only).
- **Engine facts not found:** Drake hydroelastic speed; MuJoCo x86/ARM bitwise equality after the 4.1 SIMD/FMA layer; Bullet gear constraint; any published gear or loop drift figure.
- **Drone and vehicle data:** Blackbird and UZH-FPV specifics; Faessler coefficients; Dryden spec text; public tyre datasets.
- **My own measurements** ran on a loaded machine through Python bindings. Re-run idle with C `testspeed` before publishing.
