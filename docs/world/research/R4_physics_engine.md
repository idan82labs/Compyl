# R4 — Physics engine for `forma-world`: build vs buy (hands-on)

Date: 2026-12-05. Author role: physics-simulation engineer.
Spike code and raw outputs: `/tmp/claude-0/s/929233847937/scratchpad/work/physics_spike/`
(`spike/src/main.rs` = all Rapier experiments; `crosscheck_mujoco.py` = MuJoCo cross-check;
`minimal/` + `hello/` = size measurement; `run_wasi.mjs` = WASM runner; `RESULTS_native.txt`,
`results_*.txt` = raw outputs). Nothing was changed in the forma repo, and no cargo command ran in it.
I only read its root `Cargo.toml`, the `forma-core` manifest and a grep of `forma-core/src`.

Legend: **[V]** = verified against a primary source (URL given) or measured in this spike.
**[R]** = recalled from my own knowledge and not re-checked this session.

---

## 0. Recommendation

**Option D, a hybrid.** `forma-world` owns a thin engine-neutral world description (IR) and
trait. It also owns an exact analytic oracle and the world-rules and ensemble layer. A single backend
handles dynamics: **Rapier `rapier3d-f64 = "=0.36.1"`** with `features = ["enhanced-determinism"]`
(default features stay on: `dim3`, `f64`, `std`, `block-solver`; **no `simd8`**). Do not write an
in-house dynamics engine. Do write in-house the parts where Rapier is weak or where provenance must be exact:

1. mass properties (Eberly/Mirtich polyhedral integrals and a Jacobi eigen-solver, so the results are deterministic),
2. support polygon, tipping and sliding thresholds, and a static-equilibrium LP,
3. world-rule force fields (drag, wind, buoyancy, radial gravity),
4. a counter-based-RNG ensemble runner that reports Wilson confidence intervals.

**Exact solver settings (measured and justified in §2):**

| Profile | `dt` | `num_solver_iterations` (= substeps) | contact softness | use |
|---|---|---|---|---|
| `fast` (ensembles) | 1/60 s | 4 (h = 1/240) | default (30 Hz, ζ=10; static 60 Hz) | Monte-Carlo rollouts |
| `accurate` (single answers, validation) | 1/240 s | 4 (h = 1/960) | `contact_softness.natural_frequency = 60`, static 120 | rest poses, thresholds |
| `stiff-stack` | 1/60 s | 8 | 60 Hz (static 120 Hz) | tall stacks, low sag |

Settings that apply to every profile:
- `friction_model = FrictionModel::Simplified` (the default). **Do not use `Coulomb`**: §2(ii) measured it about 6.5 % weak.
- Keep `contact_recycling`/`contact_clustering` on. They measured identical to off.
- `max_ccd_substeps = 1`, the default. Set `ccd_enabled(true)` per body for thin or fast props.
- `can_sleep = true` for ensembles.
- Articulated props and ragdolls use **multibody joints with `damping_mut().fill(0.0)`**. Rapier injects 0.1 N·m·s/rad of damping by default.
- Impulse joints only for closed loops.
- **Always pass mass properties from the oracle** through `ColliderBuilder::mass_properties(..)`. Never derive them from VHACD hulls or from parry's eigen path. See the determinism and accuracy findings.
- All scene-construction math uses `libm`, not `std` trig.

Rapier itself uses a stiffness above 60 Hz safely only with at least 8 substeps at 1/60.
120 Hz at 4 substeps/1/60 blew up a 10-box stack (§2(iv)).

---

## 1. Options

### 1A Rapier 3D (dimforge) — **chosen backend**

| Item | Value | Source |
|---|---|---|
| Current release | `rapier3d-f64` / `rapier3d` **0.36.1** (2026-10-10); 0.36.0 2026-09-25; 0.35.x Aug 2026 | [V] crates.io API |
| Collision lib | `parry3d-f64` **0.31.1** (0.31.0 yanked) | [V] crates.io |
| Math | glam via `glamx` 0.3.1, plus `nalgebra` 0.35 for multibody/SIMD code | [V] `src/lib.rs`, `cargo tree` |
| Declared MSRV | rapier 1.86. **Effective MSRV with current transitive deps is 1.90**: `ordered-float` 5.5.1 needs 1.90; `nalgebra` 0.35, `wide`, `safe_arch` need 1.89 | [V] `cargo metadata` |
| Licence | Apache-2.0 (rapier, parry, nalgebra). The transitive set is MIT/Apache/Zlib/Unicode-3.0/Unlicense, all GPL-3.0-compatible one-way. Keep NOTICE/attribution | [V] `cargo tree -f {l}`; GPLv3 compatibility of Apache-2.0 is [R] (FSF licence list) |
| Dependency count | `cargo tree \| wc -l` = **101** lines. **50 unique crates** apart from the root (`-e normal`) | [V] |
| Build | clean release build **59.9 s** (4 cores, thin LTO, cgu=4); clean debug **33 s**; incremental release relink 15–18 s; wasm32-wasip1 release **52 s** | [V] |
| Size (minimal sim: ball, stack, hull, trimesh, revolute joint, ray cast) | native stripped **2.47 MB** at O3 / **1.72 MB** at Oz vs a 0.33 MB hello-world, i.e. **+1.4 to +2.1 MB**. `wasm32-unknown-unknown` cdylib **1.97 MB** at O3 / **1.39 MB** at Oz; gzip -9 **0.75 / 0.50 MB** | [V] |
| WASM | builds for `wasm32-unknown-unknown` and `wasm32-wasip1` with no C toolchain. Official JS bindings exist (`@dimforge/rapier3d`) [R] | [V] |
| Solver | TGS-soft (soft-step). Each "solver iteration" is a **substep**: dt is divided by `num_solver_iterations` (code: `staged_island_solver/init.rs: params.dt /= num_solver_iterations`). Each substep runs 1 biased PGS pass and 1 relax (stabilisation) pass with warm-starting. Contacts are springs given as natural frequency and damping ratio. Optional 2×2 block solver (default feature). Friction model `Simplified` (default, one friction constraint per 4-point manifold plus a twist constraint) or `Coulomb`. Legacy PGS was removed in 0.29 | [V] source; https://rapier.rs/docs/user_guides/rust/integration_parameters/ ; CHANGELOG https://github.com/dimforge/rapier/blob/master/CHANGELOG.md |
| Joints | impulse joints (fixed, revolute, prismatic, spherical, rope, spring, pin-slot, generic with limits and motors) and **multibody (reduced-coordinate) joints** with armature, per-DoF springs and DoF coupling (0.34). `rapier3d-urdf` and `rapier3d-mjcf` import crates exist | [V] source tree, CHANGELOG |
| CCD | per-body `ccd_enabled` (motion clamping plus CCD substeps), `soft_ccd_prediction`. Automatic CCD of fast dynamic bodies against fixed colliders unless `max_ccd_substeps = 0` | [V] `integration_parameters.rs`, `rigid_body.rs` |
| Kinematic bodies | `kinematic_position_based` / `kinematic_velocity_based`, `set_next_kinematic_*` | [V] measured §2 |
| Queries | `cast_ray`, `cast_ray_and_get_normal`, `cast_shape` (TOI), `cast_shape_nonlinear`, `project_point`, `intersect_shape`, `intersect_aabb_conservative`, contact-pair iteration; results report the hit sub-shape (triangle) since parry 0.31 | [V] `physics_world.rs` |
| Sleeping / islands | yes. 49–50 of 50 boxes asleep after 5 s in the pile test | [V] |
| Trimesh | `TriMeshFlags::{ORIENTED, FIX_INTERNAL_EDGES(_TWO_SIDED), MERGE_DUPLICATE_VERTICES, …}`. The docs say a trimesh "is assumed to have no interior", that "it is easy for another object to get stuck into them", and that "It is discouraged to use a triangle meshes … for colliders attached to dynamic rigid-bodies". They recommend convex decomposition (VHACD) into a compound. Voxel colliders exist | [V] https://rapier.rs/docs/user_guides/rust/colliders/ |
| Trimesh-vs-trimesh | supported (composite-composite). Internal-edge handling was reworked in 0.29 "to improve stability of collisions between two triangle meshes". In the spike, a 0.5 m drop of a dynamic trimesh bowl onto a fixed trimesh slab rested correctly (penetration under 0.5 mm). Robustness under deep or fast penetration is not guaranteed because there is no volume | [V] CHANGELOG + measured |
| Determinism | docs: locally deterministic by default. **Cross-platform deterministic with `enhanced-determinism`** on IEEE-754 targets "including WASM". `simd8` is incompatible. The `parallel` feature "results … don't depend on the number of threads". Initialisation values must come from deterministic math (`ComplexField::sin`, not `f64::sin`) | [V] https://rapier.rs/docs/user_guides/rust/determinism |
| Maturity caveat | Dimforge's 2025 review: "The multibody implementation needs some love as there are several outstanding known bugs and limitations", and a more accurate robotics solver is planned | [V] https://dimforge.com/blog/2026/01/09/the-year-2025-in-dimforge/ |
| API churn | 0.29 (Sep 2025) solver rework; 0.30+ glam migration; 0.34 multibody features; 0.35 block solver, clustering; 0.36 soft bodies/FEM. Expect a breaking minor about every 1–2 months, so **pin exactly** | [V] crates.io dates, CHANGELOG |
| Not Clone | `PhysicsWorld` is not `Clone` in 0.36.1 (serde snapshot is available with `serde-serialize`). Rebuild each rollout from the IR. It is cheap | [V] source |

### 1B Avian and other Rust-usable engines

| Engine | Status (late 2026) | Usable headless without Bevy? | Verdict |
|---|---|---|---|
| **Avian 3D** 0.8.0 (2026-10-20, MIT/Apache) | XPBD heritage (feature `xpbd_joints`), parry-based collision | **No.** `bevy ^0.20` is a non-optional normal dependency, along with `bevy_math`, `bevy_transform_interpolation` and others. It is an ECS plugin | Reject: brings in Bevy ECS and app, large dependency tree [V] crates.io deps |
| **Box3D** (Erin Catto, C17, MIT; announced 2026-06-30) | "alpha software"; substepping soft-step solver, CCD, trimesh/heightfield/baked compound, **cross-platform determinism**, recording and replay | Rust bindings `boxddd` 0.4 (MSRV 1.92, WASM "experimental") and `box3d` 0.3 | Watch list. C toolchain, alpha, WASM path immature [V] https://box2d.org/posts/2026/06/announcing-box3d/ , crates.io |
| **Jolt** (C++) via `oxijolt` 1.6 (Jolt 5.6), `orrin-jolt`, `joltc-sys`/`rolt` | mature engine, AAA usage, `cross-platform-deterministic` and `double-precision` features | yes, but C++ build/prebuilt `.a`; wasm32-unknown-unknown impractical | Best non-Rust alternative if Rapier fails. Breaks the "pure Rust + trivial WASM" property [V] https://crates.io/crates/oxijolt |
| PhysX bindings (`physx` crate) | Embark archived [R] | — | Reject |
| nphysics | deprecated in favour of Rapier [R] | — | Reject |

### 1C In-house minimal engine

| Component | Approx. LOC (Rust, with tests ×1.5) |
|---|---|
| Rigid-body state, integrator, islands and sleeping | 800 |
| XPBD rigid solver (Müller et al. 2020): positional and angular corrections, substeps, static/dynamic friction, restitution in the velocity pass | 1,200 |
| *or* sequential-impulse PGS + warm start + soft step (Catto) | 1,500 |
| Broadphase (dynamic AABB tree / SAP) | 800 |
| Convex: GJK + EPA, SAT + face clipping for box/hull manifolds, contact persistence | 2,500 |
| Quickhull (3D, robust) | 900 |
| Trimesh contacts (BVH, per-triangle, internal-edge/ghost-collision fix) | 1,500 |
| Concave dynamic: VHACD-like decomposition (2.5–3k) **or** point-shell vs SDF (voxel SDF build + sampling ≈ 1k) | 1,000–3,000 |
| Joints (fixed, revolute, spherical, prismatic, limits, motors) + kinematic bodies | 1,500 |
| CCD (conservative advancement / speculative contacts) | 800 |
| Ray and shape casts | 800 |
| **Total** | **≈ 12–16k LOC**, roughly 4–8 engineer-months to reach Rapier-spike parity on the tests below |

Accuracy characteristics [R, consistent with Müller et al. 2020, "Detailed Rigid Body Simulation with
Extended Position Based Dynamics", SCA 2020, and Macklin et al. 2019 "Small Steps in Physics Simulation"]:
- XPBD with many substeps and one iteration gives stiff joints and good stacking.
- Friction is handled as a static positional constraint plus a dynamic velocity update. Coulomb thresholds come out right if the normal force is estimated from λ/h².
- Energy is mostly dissipative.
- Restitution needs a separate velocity pass.
- Sequential impulses with warm start give good stacking only with soft step or substeps.

Risks:
- months of edge cases (degenerate hulls, ghost edges, tunnelling, jitter),
- no independent pedigree,
- we would re-derive what Rapier's TGS-soft already does.

Verdict: **not justified.** Rapier passed every analytic test in §2 once it was configured correctly.

### 1D Hybrid (recommended)

`forma-world` defines `trait DynamicsBackend { build(&WorldIR) -> Handle; step(n); query(..); snapshot() }`
and an IR that is engine-neutral: shapes, materials (μ, e, ρ), joints, rules, seed, and solver profile.
The Rapier backend is about 2.5–4k LOC. The oracle is about 1.5–2.5k LOC and has no dependencies.
Benefits:
- every answer can be labelled EXACT, CERTIFIED, SIMULATED or ESTIMATED;
- Rapier can be swapped out (Jolt or Box3D later) without touching the agent-facing contract;
- MSRV and size cost stay confined to the addon. It needs its own `rust-version = "1.90"`, excluded from `default-members`; forma's workspace is `resolver = "2"`, `rust-version = 1.82` [V read-only].

---

## 2. Hands-on spike — Rapier 0.36.1 f64 + enhanced-determinism

Setup:
- `rapier3d-f64 = "=0.36.1"` with `["enhanced-determinism"]`, rustc 1.97.0, x86_64 Linux, 4 vCPU.
- Unless stated otherwise, g = 9.81, `num_internal_pgs_iterations = 1`, `num_internal_stabilization_iterations = 1`, warm-start 1.0.
- "h" = dt / substeps. All errors are against closed-form values.

### Measurement table

| # | Experiment | Settings | Result | Analytic | Error |
|---|---|---|---|---|---|
| i | Free fall 1 s from 100 m | 1/60×1 | y = 95.013250 | 95.095000 | 8.18e-2 m |
| | | 1/60×4 ≡ 1/240×1 | 95.074562 | | 2.04e-2 m |
| | | 1/240×4 | 95.089891 | | 5.11e-3 m |
| | | 1/1000×1 | 95.090095 | | 4.91e-3 m |
| | | **error = g·t·h/2 exactly** (symplectic Euler). MuJoCo at 1/240 gives the identical 2.044e-2 | | | |
| ii | Unit box on a 30° incline, μ = k·tan30° (Simplified friction) | 1/60×4 | k = 0.5: a = 2.45761 (an 2.45250); k = 0.9: 0.49152 (0.49050); k = 0.98: 0.09830 (0.09810); **k = 1.02 and 1.1 stick (disp 0.0000 m)** | g(sinθ−μcosθ) | 5.1e-3 / 1.0e-3 / 2.0e-4 m/s² (≈0.2 %); slide/stick correct 5/5 |
| | | 1/240×4 | 2.45378 / 0.49075 / 0.09815; stick at 1.02, 1.1 | | 1.3e-3 / 2.6e-4 / 5.0e-5 (0.05 %) |
| | **FrictionModel::Coulomb** | all dt | a = 2.614 / 0.773 / 0.405; **k = 1.02 slides 0.56 m (WRONG)** | | effective μ ≈ 0.935·μ (6.5 % weak). Unchanged with `friction_in_bias_pass`, 4 PGS iterations, or recycling/clustering off |
| ii' | Sphere rolling without slip, 20°, μ = 0.8 | 1/60×4 / 1/240×4 | a = 2.39888 / 2.39756 | 5/7·g·sinθ = 2.39658 | +0.10 % / +0.04 % |
| iii | Ball r = 0.1 dropped 1 m, e = 0.5 | 1/60×4 | h1/h0 = 0.2413, h2/h1 = 0.2107 | e² = 0.25 | −0.009 / −0.039 |
| | | 1/240×4 | 0.2382, 0.2440 | | −0.012 / −0.006 |
| | | 1/1000×1 | 0.2473, 0.2448 | | −0.003 / −0.005 |
| iv | Stack of 10 one-metre cubes, μ = 0.5, 5 s (default 30 Hz contacts) | 1/60×4 | drift 2.97 cm, top sag 2.20 cm, tilt 0.24°, 10/10 asleep | 0 | sag is soft-contact compliance |
| | | 1/60×8 | drift 2.5 mm, sag 2.36 cm, tilt 0.018° | | |
| | | 1/240×4 | drift 3.4 mm, sag 2.24 cm | | |
| | 60 Hz contacts | 1/60×4 | drift 0.09 mm, **sag 6.5 mm**, all asleep | | |
| | 120 Hz contacts | 1/60×4 | **unstable**: drift 8 cm, 0/10 asleep | | |
| | 120 Hz contacts | 1/60×8 | drift 1.2 mm, sag 1.6 mm | | |
| | ray cast onto stack top | all | hit distance error ≤ 1.2e-4 m (pose noise; the query itself is exact) | | |
| v | Pendulum L = 1 m, bob r = 0.05 (physical pendulum, exact K(k)), 10 periods | **multibody revolute, damping zeroed** 1/60×4 | period rel. err −7.0e-6 (10°), −5.0e-6 (45°), +4.9e-10 (90°); amplitude ratio 1.0000 | T = 4√(I_p/mgL)·K(sin θ0/2) | ≤ 1e-5 |
| | | same, 1/240×4 | −4.4e-7, −3.1e-7, −1.9e-10 | | |
| | multibody with default damping 0.1 | any | amplitude ratio 0.18, 0.16, 0.12 after 10T; period −0.1 %…−13 % | | damping, not numerics |
| | impulse revolute = spherical (identical) | 1/60×4 | −1.6e-5, −3.6e-3, **−4.8e-2**; amplitude ratio 0.996, 0.920, **0.754** | | energy dissipation |
| | | 1/240×4 | −2.8e-6, −9.7e-4, −1.7e-2; amplitude ratio 0.999, 0.978, 0.916 | | |
| | | 1/1000×4 | −5.9e-7, −2.4e-4, −4.5e-3; amplitude ratio 1.000, 0.995, 0.978 | | |
| vi | Determinism: 50-box pile, 600 steps (10 s), seeded SplitMix64 | 1/60×4 | run1 = run2 = 4 concurrent threads = **debug build** = **wasm32-wasip1 under Node**: hash `9e29d507d17d6397` | bit-identical | ✔. A different seed gives a different hash ✔ |
| | Full experiment outputs (free fall, incline, bounce, stack, pendulum, mass properties) native vs WASM | | byte-identical text output | | ✔ |
| | Trimesh bowl scenes (A, C, D) native vs WASM | | identical **after** building the mesh with `libm::sin/cos`. With `std` sin/cos they **diverged** | | user-side trap |
| | VHACD compound bowl native vs WASM | | **diverged** at step ≤ 100. Root cause: `glamx-0.3.1/src/eigen3.rs` calls `std` `acos()`/`cos()` when the `std` feature is on. Principal-inertia frame differs by about 1 ULP (verified by printing `MassProperties`). VHACD output itself is bit-identical (hash `1dc78d022e850148` on both) | | **fix verified**: supply mass properties from an in-house Jacobi eigen-solver, after which native = WASM |
| | `std` trig vs `libm` over 500k arguments | | native std ≠ libm in 78,390 values; wasm std ≠ libm in 9,674; std hash differs native/wasm; libm hash is identical | | std trig is not portable |
| vii | Throughput, 50 boxes 0.5 m dropped into a pile, 1 thread native | 1/60×4 | **15.3–15.9k steps/s** (5 s sim = 19 ms) | | |
| | | 1/60×8 | 11.8k steps/s | | |
| | | 1/240×1 | 33k steps/s | | |
| | | 1/240×4 | 19–20k steps/s (5 s = 61 ms) | | |
| | **Ensemble 64 × 5 s** | 50-box pile, 1/60×4 | **583 ms (4 threads)**, 1,156 ms (1 thread) | | |
| | | 5-body scene | **46 ms (4 threads)**, 70 ms (1 thread) | | |
| | WASM (Node 22, 1 thread) | 50-box, 1/60×4 | 3.5k steps/s (4.4× slower) | | |
| | | 1/240×1 | 15.7k steps/s (2.1×) | | |
| | | 64×5 s ensembles | 2,487 ms (50-box) / 142 ms (5-body) | | |
| viii | **Concave**: sphere r = 0.1 into a closed hemispherical bowl (ro = 1, ri = 0.9; 8,192 triangles) | A1 fixed trimesh (ORIENTED \| FIX_INTERNAL_EDGES), 1/60×4, no damping | stays inside. Over the last 5 s, \|p\| ∈ [0.7997, 0.8027] (exact contact radius 0.8), max y = −0.64 (rim at 0). It keeps rolling, which is physically correct with no rolling resistance | | contact-radius error ≤ 2.7 mm |
| | | A2 same with angular damping 2 | settles and sleeps 2.8 cm from the bottom point (0.48 mm above the minimum) | | ✔ |
| | | B dynamic **VHACD** compound on box ground (concavity 0.01) | 23 convex parts, decomposition **0.36–0.57 s**; sphere ends inside, 3–11 cm from the bottom, bowl rocking 5–10° | | ✔ inside. **Hull volume 0.817 m³ vs exact 0.568 m³ (+44 %)**, so density-derived mass is wrong |
| | | C dynamic trimesh bowl on box ground | bowl y = 0.9999 (exact 1.0), sphere on the inner surface | | ✔ (discouraged by docs) |
| | | D dynamic trimesh bowl onto fixed **trimesh** slab (0.5 m drop) | final y = 0.9997, min 0.9995, tilt 1.5° | | ✔ no tunnelling in this case |
| x | Kinematic paddle at 1 m/s pushing a box (μ = 0) | 1/60×4 | box vx = 1.037 m/s, 7 cm ahead of the paddle after 3 s | 1.0 | +3.7 % (soft-contact push-out) |
| xi | Mass-property oracle (Eberly) vs analytic hemispherical shell | 16×32 / 64×128 / 256×512 mesh | volume rel. err −8.8e-3 / −5.5e-4 / −3.5e-5; COM_y −0.47549 / −0.47585 / −0.47587 (exact −0.475877); Ixx −1.6e-2 / −9.7e-4 / −6.1e-5 | | O(N⁻²) tessellation error only. Unit cube I = 1/6 exactly. parry `from_trimesh` agrees once winding is consistent |

How error changes with step size:
- Translational and free-flight error is first-order in h. It depends only on h = dt/substeps: 1/60×4 and 1/240×1 gave bit-identical results in free fall, incline and pendulum.
- Friction acceleration error also scales as h (5.1e-3 at h = 1/240, 1.3e-3 at h = 1/960).
- Restitution error does not shrink much until h ≤ 1 ms.
- The pendulum's energy loss under impulse joints scales roughly as h.
- Multibody (reduced-coordinate) pendulums are essentially exact. Rapier's undamped multibody period errors match MuJoCo's Euler integrator to every printed digit (−6.98e-6, −5.01e-6, +4.95e-10), because both use semi-implicit Euler in joint coordinates.

Spike lessons that change design:
1. Winding errors are silent. My first bowl had an inverted rim, which gave a −41 % parry volume.
   The oracle must check that the mesh is closed: the volume must not change when the mesh is translated, and every edge must be used exactly twice in opposite directions.
2. Never derive mass from VHACD hulls; compute it from the original watertight mesh.
3. Zero multibody default damping.
4. Use `FrictionModel::Simplified`.
5. Use `libm` for every float function that feeds the engine.

---

## 3. Accuracy-validation practice and the canonical experiment list

What the literature does:
- **Erez, Tassa & Todorov, ICRA 2015** compared Bullet, Havok, MuJoCo, ODE and PhysX. They used speed–accuracy curves, a self-consistency metric (the deviation of a large-h run from a reference run at h = 1/64 ms over short windows), and energy and momentum drift on "astronaut" and chain models. Gaming engines (PhysX, Havok) were the least consistent [V] https://roboti.us/lab/papers/ErezICRA15.pdf , doi 10.1109/ICRA.2015.7139807.
- **SimBenchmark** (ETH leggedrobotics) compared RaiSim, Bullet, ODE, MuJoCo and DART. Tests:
  - rolling (friction, analytic),
  - bouncing (e = 1, energy),
  - 666 balls (penetration),
  - elastic 666 balls (energy),
  - ANYmal PD, momentum and energy.

  It notes that "MuJoCo's soft contact model cannot control elasticity" and that there is no one-to-one solref↔e mapping [V] https://leggedrobotics.github.io/SimBenchmark/.
- **GAUGE (2026)** is real-world-grounded, with 22 task families. It finds "no uniformly faithful physics engine", with the largest errors in impulsive contact: the best bouncing-ball RMSE was 15.6× the real-trial spread [V] https://arxiv.org/html/2608.05948v1.
- **GPUSimBench (IROS 2026)** runs an inclined-plane collision task, scored by Earth Mover's Distance (EMD) against real distributions [V].
- Chrono, Drake and Bullet ship regression and validation demos (Chrono validation reports, Drake's hydroelastic examples) [R].

**Canonical analytic suite.** Target: game-class engine at dt = 1/240 (h ≤ 1/240). The tolerances are set from the measurements in §2 plus margin.

| # | Experiment | Closed form | Tolerance (h = 1/240 unless noted) |
|---|---|---|---|
| 1 | Free fall | y = y0 − g t²/2; engine bias = g t h/2 | \|err − g t h/2\| < 1e-9 m (exact bias check); \|err\| ≤ 2.1e-2 m at 1 s |
| 2 | Projectile, no drag | range R = v² sin 2α / g, apex v² sin²α / 2g, time of flight 2 v sinα / g | ≤ 0.5 % |
| 3 | Block on incline, slide | a = g(sinθ − μ cosθ) | ≤ 0.01 m/s² (measured 5e-3) |
| 4 | Stick/slip threshold | sticks iff μ ≥ tanθ | correct for \|μ/tanθ − 1\| ≥ 0.02; creep < 1 mm over 2 s |
| 5 | Rolling sphere / cylinder | a = g sinθ / (1 + I/mr²) = 5/7 g sinθ (sphere), 2/3 g sinθ (cylinder) | ≤ 1 % |
| 6 | Restitution | h_{n+1}/h_n = e² ; bounce times t_n ∝ e^n | ±0.02 absolute on e² (measured ≤ 0.012) |
| 7 | Simple / physical pendulum, large angle | T = 4√(I_p/(m g L)) K(sin θ0/2) | multibody ≤ 1e-4; impulse joint ≤ 2 % at 90° with h ≤ 1/960 |
| 8 | Energy over 10 periods (no friction) | E const | multibody ≤ 0.1 %; impulse joint ≤ 10 % amplitude loss (h ≤ 1/960) |
| 9 | Stack of 10 cubes, 5 s | stays upright | drift ≤ 5 mm, sag ≤ 2.5 cm (default) or ≤ 7 mm (60 Hz); all asleep |
| 10 | Slide-vs-topple on incline (block width b, COM height h_c) | slides if tanθ > μ; topples if tanθ > (b/2)/h_c; the smaller threshold wins | correct outcome outside ±2° of the thresholds |
| 11 | Edge-balance release | tips back iff tilt < atan((b/2)/h_c) | correct outside ±1° |
| 12 | Two-sphere head-on collision, e = 1 and e = 0 | velocity swap / common velocity; momentum conserved | momentum ≤ 1e-9 relative; velocities ≤ 2 % |
| 13 | Torque-free rigid body (Dzhanibekov, intermediate axis) with gyroscopic forces on | \|L\| and E conserved; flip period from elliptic integrals | \|L\| drift ≤ 1 % over 10 s |
| 14 | Spring-mass (spring joint or multibody spring) | T = 2π√(m/k) | ≤ 0.5 % |
| 15 | Concave containment (ball in bowl) | contact radius ri − r; final rest at the bottom with damping | inside 100 %; contact radius err ≤ chordal err + 5 mm |
| 16 | Kinematic pusher | pushed body speed = paddle speed | ≤ 5 % |
| 17 | Mass properties (cube, sphere, hemispherical shell, L-shape) | closed forms | ≤ chordal-tessellation error; exact (≤ 1e-12) for polyhedra |

Each test asserts both the analytic tolerance and **bit-identical native/WASM hashes**.

---

## 4. Independent cross-check engine (Python 3.13)

| Candidate | pip on Py 3.13? | Assessment |
|---|---|---|
| **MuJoCo 4.1.0** (2026-12-01) | **yes.** `pip install mujoco` worked; the wheel is `py3-none-any` and pulls `mujoco-core` | **Primary reference.** Mature, well documented, independent code base, analytic-grade multibody integrators (RK4). Measured below |
| Drake 1.58.0 | yes (`cp312-abi3`, Linux/macOS) | **Secondary**, for contact-rich quasi-static checks: hydroelastic and point contact, rigorous. Heavier install [V PyPI] |
| PyBullet 3.2.7 (Jan 2025) | **no cp313 wheel**; sdist needs a compile | Stale. Last resort [V PyPI] |
| Genesis World 1.5.0 | yes | GPU-oriented. A July 2026 contact-fidelity issue against MuJoCo turned out to be a default-armature bug. Not a reference [V GitHub issue #3051, docs.dodao.io summary] |
| Newton 1.0 / Warp 1.20 | yes | Its rigid path uses MuJoCo-Warp, so it is not independent of MuJoCo. GPU-first [V GAUGE paper notes Newton rigid = MuJoCo] |

Measured MuJoCo cross-check (`crosscheck_mujoco.py`, dt = 1/240):
- Free fall: err 2.044e-2, identical to Rapier.
- Incline: k = 0.5 / 0.9 / 0.98 gives a = 2.4566 / 0.5006 / 0.1037 (err 4e-3 / 1.0e-2 / 5.6e-3). k ≥ 1.02 sticks, with 0.4 mm soft-contact creep.
- Pendulum: Euler errors −7.0e-6 / −5.0e-6 / +5e-10, matching Rapier multibody; RK4 errors ≤ 1.3e-9.
- 10-cube stack: drift 6e-15, sag 1.6 mm.
- Restitution: dampratio chosen for e = 0.5 gave h1/h0 = 0.52, i.e. e_eff ≈ 0.72. MuJoCo has no restitution coefficient.
- Bowl as a mesh geom: the **ball rested on the convex-hull "lid"** at z ≈ 0.1. MuJoCo convexifies mesh geoms, so concave props need convex decomposition or an SDF plugin.

Why trajectories cannot agree exactly:
- MuJoCo contacts are soft convex-optimisation constraints (solref/solimp) with creep and no e. Rapier uses soft springs with its own frequency and damping.
- Friction cones differ: pyramidal or elliptic versus Rapier's simplified twist model.
- Restitution models differ.
- Mesh collision differs: hull versus trimesh/VHACD.
- Integrators differ (Euler/implicit/RK4 vs TGS substeps).
- Sleeping thresholds differ.
- Chaos amplifies all of these.

**Fair outcome-level comparisons:**
- rest pose after settling (position ≤ 1 cm, orientation ≤ 2°);
- slide/stick and topple/no-topple verdicts away from thresholds;
- containment (inside/outside);
- time of flight and first-impact time (≤ 1 %);
- pendulum and spring periods;
- contact or no-contact between A and B (Physion's OCP);
- **ensemble outcome probabilities** compared with overlapping Wilson intervals (or a two-proportion test).

Never compare bounce sequences or post-impact trajectories point-wise.

Cross-check plan:
1. Run the 17-test suite in both engines nightly.
2. Generate MJCF from the forma-world IR (bodies, boxes, spheres, capsules; concave items decomposed into the same VHACD hulls; `cone="elliptic"`, `impratio=10`).
3. Compare outcomes using the table above.
4. Store results as validation evidence.

---

## 5. Static and quasi-static "oracle" (answers without simulating)

### 5.1 Polyhedral mass properties (Mirtich 1996, JGT 1(2); Eberly "Polyhedral Mass Properties (Revisited)", Geometric Tools) — [V] implemented as `poly_mass()` in the spike

Input: a closed, consistently outward-oriented triangle mesh with uniform density ρ. For each triangle (p0, p1, p2) let
`d = (p1 − p0) × (p2 − p0)`. For each axis w ∈ {x, y, z}, with w0, w1, w2 the coordinates of the three vertices:
```
t0 = w0 + w1;   f1 = t0 + w2;   t1 = w0*w0;   t2 = t1 + w1*t0
f2 = t2 + w2*f1;   f3 = w0*t1 + w1*t2 + w2*f2
g0 = f2 + w0*(f1 + w0);   g1 = f2 + w1*(f1 + w1);   g2 = f2 + w2*(f1 + w2)
```
Accumulate:
```
S1   += d.x*f1x
Sx   += d.x*f2x        Sy  += d.y*f2y        Sz  += d.z*f2z
Sxx  += d.x*f3x        Syy += d.y*f3y        Szz += d.z*f3z
Sxy  += d.x*(y0*g0x + y1*g1x + y2*g2x)
Syz  += d.y*(z0*g0y + z1*g1y + z2*g2y)
Szx  += d.z*(x0*g0z + x1*g1z + x2*g2z)
```
Scale: S1/6; Sx, Sy, Sz /24; Sxx, Syy, Szz /60; Sxy, Syz, Szx /120. Then:
```
V = S1;  m = ρV;  c = (Sx, Sy, Sz)/V
Ixx = ρ(Syy+Szz) − m(cy²+cz²)   Iyy = ρ(Sxx+Szz) − m(cz²+cx²)   Izz = ρ(Sxx+Syy) − m(cx²+cy²)
Ixy = −(ρSxy − m cx cy)         Iyz = −(ρSyz − m cy cz)         Ixz = −(ρSzx − m cz cx)
```
The inertia tensor about the COM is `[[Ixx,Ixy,Ixz],[Ixy,Iyy,Iyz],[Ixz,Iyz,Izz]]`. **Principal axes:** eigen-decompose it with cyclic Jacobi rotations, which use only +, −, ×, ÷ and √, all correctly rounded, so results are bit-identical on every platform (`jacobi_eigen3()` in the spike). Make the frame right-handed by flipping one axis if det < 0.

An equivalent form is a signed-tetrahedron decomposition: V = Σ p0·(p1×p2)/6, c = Σ V_t (p0+p1+p2)/4 / V (Tonon 2004 gives the tetrahedron inertia) [R].

Validity checks to run before trusting a result:
- V > 0;
- every undirected edge is used exactly twice with opposite orientation;
- **translation invariance**: recompute after translating the mesh by (3, −7, 2); V must agree to about 1e-12 relative. The spike measured 0.56726772427391**36** vs …**59**;
- the result agrees with parry's `MassProperties::from_trimesh`.

Measured error against the analytic hemispherical shell is pure tessellation error, O(N⁻²) (§2 xi).

### 5.2 Support polygon, static margin and tipping

- Contacts: take the resting contact points on support surface(s) from forma's contact graph (`CONTACT` pairs) or from a ray-cast or plane fit. Project them along gravity ĝ onto a plane ⟂ ĝ. Call the convex hull S (2D quickhull).
- **Statically stable on level support** iff the COM projection c⊥ lies in the interior of S. **Margin** δ = signed distance from c⊥ to ∂S. δ ≤ 0 means it falls. A small δ means fragile.
- **Tipping angle about edge e**: θ_e = atan2(δ_e, h_c). Here δ_e is the horizontal distance from c⊥ to edge e and h_c is the COM height above the plane of the edge. **Energy barrier**: ΔU_e = m g (√(δ_e² + h_c²) − h_c). The weakest direction is argmin_e θ_e.
- **Push at height H**: it tips before sliding iff δ_e / H < μ. Then F_tip = m g δ_e / H; otherwise F_slide = μ m g.
- **On an incline of angle θ** (downhill edge distance δ, COM height h_c):
  - slides iff tan θ > μ (static = kinetic friction in Rapier);
  - topples iff tan θ > δ / h_c;
  - the lower threshold happens first.
- **Critical friction** for a single body on an incline is μ* = tan θ. For an assembly, see 5.3, then bisect on μ.

### 5.3 Static equilibrium of an assembly as an LP

Based on Livesley 1978, Whiting, Ochsendorf & Durand 2009 "Procedural Modeling of Structurally-Sound Masonry Buildings" (ACM TOG 28(5)), and Kao et al. 2017 "Coupled rigid-block analysis" [R].

For every contact polygon vertex i between bodies A and B, take its normal n_i (pointing into A) and tangents t1, t2. Linearise the Coulomb cone with K generators: `d_ik = n_i + μ_i (cos φ_k t1 + sin φ_k t2)`, φ_k = 2πk/K. The contact force is `f_i = Σ_k β_ik d_ik`, β ≥ 0 (no tension). For each dynamic body b:
```
Σ_i s_ib f_i + m_b g = 0                       (3 eq)
Σ_i s_ib (p_i − c_b) × f_i = 0                  (3 eq)     s_ib = ±1 (action/reaction)
```
Stacking these gives `A β = −w`, β ≥ 0, which is an **LP feasibility problem**. Solve it with a dense deterministic phase-1 simplex (about 400 LOC, no deps), or minimise ‖f‖² as a QP to get a "most plausible" force distribution.

Provenance-friendly bracketing:
- An **inscribed** pyramid (generators scaled by cos(π/K)) proves "can stand", since it is a conservative cone.
- The **circumscribed** pyramid (scaled by 1/cos(π/K)) proves "cannot stand".
- If the inscribed problem is infeasible but the circumscribed one is feasible, the verdict is **UNDETERMINED**; send it to simulation.
- K = 8 gives a 7.6 % cone gap.

Load margin: maximise a scalar α such that the LP is feasible with w scaled by α (or with an added lateral load); this is a safety factor. Critical μ: bisect on μ over LP feasibility.

Caveat to state in output: feasibility is a **necessary** condition (an admissible force distribution exists). For statically indeterminate frictional assemblies it does not prove that no motion occurs. Pang & Trinkle discuss the non-uniqueness of rigid frictional contact [R]. Label the result CERTIFIED-FEASIBLE, not "stable".

### 5.4 What to compute exactly vs simulate (provenance labels)

| Label | Meaning | Examples |
|---|---|---|
| **EXACT** | closed form or exact mesh integral; error is only float/tessellation | volume, mass, COM, inertia, principal axes; support polygon and margin; tipping angles and energy barriers; incline slide/topple thresholds; ballistic flight (no drag); pendulum/spring periods; ray hits; buoyancy equilibrium waterline (bisection on exact clipped volume) |
| **CERTIFIED** | LP/QP verdict with a stated cone linearisation and tolerance | "this stack can stand", critical μ, safety factor |
| **SIMULATED** | one Rapier rollout; settings, seed, h and convergence check (re-run at h/2) attached | rest pose after a drop, rolling in a bowl, settle after a push, ragdoll fall, kinematic interaction |
| **ESTIMATED** | ensemble probability with Wilson CI and a sensitivity note | dice, dominoes, near-threshold topples, "will it fall if bumped?" |

---

## 6. Stochastic and ensemble simulation, and world rules

**Seeding.**
- Use counter-based randomness. A draw is `x = H(world_seed, rollout_id, param_id, draw_idx)`, where H is SplitMix64 finalisation of a mixed 64-bit key or Philox4x32-10 (Salmon et al., SC'11 "Parallel random numbers: as easy as 1, 2, 3" [R]; SplitMix64: Steele, Lea & Flood, OOPSLA 2014 [R]).
- Outcomes then do not depend on thread count or scheduling. Measured: 4 concurrent threads gave the same bits as sequential (§2 vi).
- Convert to doubles with `(u >> 11) * 2⁻⁵³`. Use only `libm` for transforms (Box–Muller `ln`, `cos`).

**Perturbation model**, declared in the IR and reported back. Suggested defaults:
- pose: σ_pos = 1 mm, σ_rot = 0.5°;
- μ: log-normal with σ_ln = 0.15 (or uniform ±20 %);
- e: ±0.05;
- mass: ±3 %, plus COM offset σ = 1 % of the bounding box;
- initial velocity noise for "drops".

Use **common random numbers** for what-if A/B comparisons (the same seeds in both arms), then a paired test (McNemar). Use Sobol/LHS sequences for parameter sweeps.

**Reporting.** p̂ = k/n with a **Wilson 95 % interval**:
`(p̂ + z²/2n ± z√(p̂(1−p̂)/n + z²/4n²)) / (1 + z²/n)`, z = 1.96.
- n = 64 gives a half-width up to about ±0.12.
- ±0.05 needs about 384 rollouts. Use sequential stopping: run batches of 64 until the half-width is below the target.
- Also report the numerical-uncertainty check: re-run at h/2. If p shifts by more than the CI, flag "dt-sensitive".

**Chaos caveats.** Dice, domino chains, bouncing on edges and near-threshold balance are sensitive to tiny changes. Never present one rollout as "the" outcome. Report the outcome distribution and a **sensitivity index**: the fraction of flips under ε-perturbation of pose. Nagler & Richter 2008 (PRE) on dice sensitivity is relevant here [R].

**Cost** (measured, native, 4 threads):
- 64 × 5 s rollouts: 46 ms (5 bodies), 583 ms (50-box pile).
- 1 thread: 70 ms / 1.16 s.
- WASM: about 2–4× slower.

The goal of "64 rollouts in well under a second for simple scenes" is met with about 10× headroom.

**World rules beyond gravity.** Rules are declarative IR entries, applied as forces once per step through `add_force` / `add_force_at_point`, after `reset_forces`. They are piecewise-constant over substeps, an O(dt) approximation; label it so.

| Rule | Model | Exposure |
|---|---|---|
| Uniform gravity | `world.gravity = g⃗` (any vector); per-body `gravity_scale` | `{gravity: [gx,gy,gz]}` |
| Radial/central gravity | global g = 0; F = −G M m r̂ / r² (or linear inside a sphere) | `{central_gravity: {center, mu, softening}}` |
| Linear drag | Rapier `linear_damping` is v ← v/(1 + c·dt) per step, **not** exactly F = −c v; prefer explicit forces | `{drag: {linear: c}}` |
| Quadratic drag / wind | F = −½ ρ C_d A_proj \|v_rel\| v_rel, v_rel = v − w(x, t); A_proj from the projected hull; C_d per shape class | `{air: {rho: 1.2}, wind: {field: uniform\|gust, v, sigma, seed}}` |
| Buoyancy | F_b = ρ_f g V_sub at the centre of buoyancy. V_sub and its centroid are exact by clipping each convex part, or the oracle mesh, against the fluid plane (polyhedral clipping + §5.1). Add fluid drag | `{fluid: {level, rho, drag}}` |
| Friction and restitution tables | per material-pair μ and e (Rapier combine rules or a custom `PhysicsHooks`) | `{materials: {...}}` |

---

## 7. LLM + simulator prior art: lessons

- **Mind's Eye** (Liu et al., ICLR 2023): an LM writes MuJoCo MJCF from a question. Simulation results are injected as short textual "hints". Accuracy rose by +27.9 % (zero-shot) and +46.0 % (few-shot) absolute across 39 UTOPIA tasks: motion, friction, free fall, projection, collision, incline. Wrong or mismatched sim hints hurt accuracy. [V] https://arxiv.org/abs/2210.05359
  → **Short, outcome-level textual summaries work. Correctness of the sim is crucial.**
- **LLMPhy** (Cherian et al., AISTATS 2025): the LLM writes programs that set simulator parameters (friction, damping, …) and iterates on simulator error. The task (TraySim) is outcome-level: which objects remain upright. Programs give "a semantic handle", e.g. `sliding_friction = 0.4`. [V] https://arxiv.org/html/2411.08027v3
  → **Expose named physical parameters and a fast error/feedback loop. Analysis by inference beats one-shot guessing.**
- **PhysGen** (ECCV 2024): VLM-inferred parameters feed a rigid-body sim, then a video renderer. **GPT4Motion** (CVPRW 2024): GPT-4 writes Blender physics scripts. [V] https://arxiv.org/abs/2409.18964 , https://gpt4motion.github.io/
  → LLMs are good at scene and parameter specification. The simulator supplies the dynamics.
- **Gen2Sim / RoboGen / GenSim / Eureka**: LLMs generate URDF/MJCF assets, tasks and rewards [R].
  → An IR that can be **exported to MJCF/URDF** gives agents a familiar format and enables the MuJoCo cross-check. Rapier ships `rapier3d-urdf` and `rapier3d-mjcf` importers [V CHANGELOG].
- **PHYRE** (Bakhtin et al., NeurIPS 2019), **Physion** (Bear et al., NeurIPS 2021 D&B), **IntPhys** (Riochet et al. 2018): benchmarks are binary outcome predictions, e.g. object-contact prediction "will A touch B by rest?", across dominoes, support, collide, contain, drop, link, roll and drape. [V Physion] https://arxiv.org/html/2106.08261v3 ; PHYRE/IntPhys [R].
  → **The most valuable queries are outcome predicates**: stable? tips? slides? contained? A contacts B? final resting pose and region? time to event?
- **Battaglia, Hamrick & Tenenbaum, PNAS 2013**, "Simulation as an engine of physical scene understanding": human judgments match *noisy* Monte-Carlo simulation [R].
  → Probabilistic ensemble answers are the right primitive.
- **GAUGE 2026**: impacts are the least faithful area in every engine [V]. Down-weight confidence for bounce-heavy answers.

**Compact report format** (one line per query, about 60–120 tokens):
```json
{"q":"tower_falls","answer":"yes","p":0.81,"ci95":[0.70,0.89],"n":64,
 "provenance":"ESTIMATED","engine":"rapier3d-f64@0.36.1/fast(h=1/240)","seed":42,
 "sensitivity":0.22,"dt_check":"stable","oracle":{"static_margin_m":-0.004,"label":"EXACT"}}
```
- Always pair simulated answers with the oracle's EXACT facts (margins, thresholds).
- Return the minimal sufficient statistic, not trajectories.
- Offer `explain` to fetch key events: first contact time, max penetration, which body moved first.

---

## 8. Risks and mitigations

| # | Risk | Evidence | Mitigation |
|---|---|---|---|
| 1 | Rapier API churn (breaking minors every 1–2 months) | 0.29 → 0.36 in 13 months | pin `=0.36.1`; thin adapter trait; upgrade only with the validation suite green |
| 2 | MSRV ≥ 1.90 vs forma's 1.82 | `cargo metadata` | the addon declares its own `rust-version = "1.90"`; stays out of `default-members`; core CI unchanged. The shared `Cargo.lock` gains about 50 entries that core builds ignore |
| 3 | Cross-platform determinism leaks | glamx `eigen3` std `acos`/`cos`; user-side std trig | supply mass properties from the oracle (Jacobi); `libm` everywhere; CI hash test native vs wasm32-wasip1 (Node). Never enable `simd8` |
| 4 | **forma-core itself uses std `sin`/`cos`/`atan2` (33 call sites)** | measured: std trig bits differ native vs WASM (hash `6cf7…` vs `aca6…`) | its "byte-identical native/WASM" claim may hold only for tested inputs. Physics amplifies 1-ULP mesh differences into divergent trajectories (seen in the bowl test). Recommend forma audit, or route trig through `libm` |
| 5 | `FrictionModel::Coulomb` about 6.5 % weak, wrong stick verdict near threshold | §2 ii | use `Simplified`; regression test #3/#4 |
| 6 | Impulse joints lose energy (25 % amplitude in 10 periods at 90°, h = 1/240) | §2 v | multibody joints (damping zeroed) for articulated props; smaller h; `warmstart_joints = true` (untested) |
| 7 | Multibody default damping 0.1; known multibody bugs (Dimforge 2025) | §2 v; blog | zero damping explicitly; validation tests #7/#8; keep the impulse-joint fallback |
| 8 | Soft-contact compliance: 2.2 cm sag in a 10-stack at defaults; 120 Hz unstable at 4 substeps | §2 iv | profile table in §0; validation #9 |
| 9 | Concave dynamic bodies: VHACD inflates volume by +44 %; 0.4–0.6 s per 8k-triangle mesh; dynamic trimesh discouraged | §2 viii | mass from the oracle; cache decompositions by mesh hash; static concave → trimesh with ORIENTED\|FIX_INTERNAL_EDGES |
| 10 | Restitution and impacts are the least accurate (±5 % on e²) | §2 iii; GAUGE | flag impact-dominated answers as lower confidence; use ensembles |
| 11 | Size: +1.4 MB WASM (Oz), about 0.5 MB gzipped | §1A | separate `forma-world` WASM artifact or feature; core stays 0.8 MB |
| 12 | WASM speed 2–4.4× slower | §2 vii | run ensembles native or server-side; smaller n in the browser |
| 13 | Licence | Apache-2.0 → GPL-3.0-or-later is compatible one-way [R] | keep NOTICE files; record them in THIRD_PARTY |
| 14 | Rapier bus factor (one primary maintainer) | [R] | keep the IR engine-neutral; Jolt (`oxijolt`) and Box3D are fallbacks |

**Confidence.**
- High for the measured numbers: reproducible, bit-identical across runs, threads, debug/release and WASM.
- High that Rapier is fit for purpose with the stated settings.
- Medium on long-term API stability.
- Medium on robustness of dynamic concave props beyond the cases tested (bowl only; chairs, stairs and cups were not individually tested).
