# `forma-dyn`, slice 2: timing against the C API, a variational integrator, contact (S5)

This is track `dyn` of `DYNAMICS.md`, continuing `dyn_slice1.md`.

The slice covers:
- MuJoCo timing through its C API (stage B);
- a Lie-group variational integrator (stage C);
- the contact solve S5 (stage D): contact, friction cones, joint limits and friction loss as
  rows of one convex program, MuJoCo's soft model as an exact special case, warm starts, an
  accuracy mode, a reference narrowphase behind `ContactSource`, and the R18 §3 contact gates.

MuJoCo 4.1.0 is used only as the oracle. The tables are in `bench/world/dyncore/RESULTS.md`.
The machine was shared throughout: the load average sat at 13–25 on 4 cores. Every timing
records its load, and absolute numbers are about twice those on a quiet machine. The ratios
against MuJoCo are measured in the same minute.

## 1. Stage B: MuJoCo through its C API

`bench/world/dyncore/mjc_timing.c` links `libmujoco.so.4.1.0` and times the same stages as
`dyncore timing` (best of 7, state copy subtracted). Contact-free, at load 24–25:

| Model (nv) | MuJoCo `mj_step` | ours, step | MuJoCo `mj_forward` | ours, forward | MuJoCo `mj_inverse` | ours, inverse |
|---|---|---|---|---|---|---|
| humanoid (27) | 9.61 / 9.61 | 9.04 | 7.40 / 7.85 | 6.71 | 7.64 / 7.50 | 2.93 |
| G1 (35) | 18.35 / 16.98 | 14.91 | 13.64 / 13.63 | 10.55 | 13.60 / 13.70 | 4.51 |
| Go2 (18) | 5.38 / 6.31 | 5.12 | 4.58 / 5.22 | 4.00 | 4.82 / 4.39 | 1.84 |
| Cassie (32) | 13.12 / 13.60 | 11.35 | 10.72 / 11.41 | 8.80 | 11.55 / 11.63 | 3.99 |

MuJoCo was timed twice around our run. **Superseded:** these MuJoCo figures include its
sensor stage, and `mj_inverse` also runs CRB, `factorM`, passive forces, sensors and the
constraint stage, which our inverse dynamics does not. The independent verification showed
the comparison is not same-work; §5 gives the same-work numbers that replace this table and
the one below.

Constrained, Cassie (4 loops and a weld, 12 equality rows):

| | MuJoCo, soft | ours, soft (MuJoCo semantics) | ours, hard (SHAKE + projections) |
|---|---|---|---|
| step, Euler | 18.9–19.3 | 13.9–14.0 | 44–56 |
| forward | 19.5–21.0 | 14.7–16.4 | 12.7–17.6 |

The hard step (position-level loops at 1e-12 m) is 2.3–2.9× MuJoCo's soft step, so the
constrained speed gate (≈ 9 µs class, ≤ 15 µs) stays failed for hard mode. These figures
were taken under load 24–25 with MuJoCo's sensors on; §5 restates them same-work.

## 2. Stage C: variational integrator and the Euler energy explanation

`Integrator::Variational` is a trapezoidal discrete Lagrangian on the joints' groups (R, SO(3),
R³ × SO(3)) in position–momentum form, with RATTLE-type equality constraints. Suite test 5
(momentum under internal torques, 3 s at 1 ms) now passes:
- |Δp|/|p| = 3.2e-14 and |ΔL|/|L| = 8.0e-14 (gate 1e-12 / 1e-9);
- the global order is 2.01;
- a free four-bar keeps its energy to 1.9e-6 with the loop closed to 5e-16, without
  projection.

Energy over 10⁶ steps (`dyncore s3energy`, h = 1 ms):

| Run | Variational | RK4 | Euler |
|---|---|---|---|
| heavy top, max \|ΔE\|/E₀ | 1.5e-6 (bounded) | 7.8e-8 (drifts, ×10 per decade) | diverges (6e16) |
| driven-then-free four-bar | 5.1e-4 (bounded) | 7.9e-4 (drifts) | −2.56 E₀ |

Why Euler's four-bar loses energy: semi-implicit Euler gains energy on its own, and the loop
projections remove more. Over the first 10 s free, the energy rate split as follows:

| h | from the Euler update (J/s) | from the projections (J/s) |
|---|---|---|
| 1 ms | +0.203 | −0.464 |
| 0.5 ms | +0.204 | −0.457 |
| 0.25 ms | +0.168 | −0.372 |

The loss is the projection's: it is the price of holding the loop at 1e-12 m with a
first-order method, which is why the variational integrator exists.

Step-size control for first-order hard steps: a SHAKE correction above 5 % of the step's own
motion is rejected and replaced by two half steps. This removed the Cassie Euler divergence
(at step 40,370 of 10⁵): 658 steps were subdivided, and the loop residual stayed at 1.0e-12 m.
RK4 has the same control on its plain projection, and an optional one on its velocity
projection, off by default (`Options::substep_vel_tol`; why in `DYNAMICS.md` §3.1.3).

## 3. Stage D: the contact solve

### 3.1 Formulation

All rows go into one regularised convex program, solved by primal Newton with an exact line
search, MuJoCo's termination tests and a warm start:
- equality rows, dof friction loss, joint and tendon limits;
- contacts with `condim` 1/3/4/6, pyramidal or elliptic cones.

R and `aref` follow MuJoCo's soft model (`diagApprox`, `makeImpedance`,
`referenceConstraint`). `tolerance = 0` is the accuracy mode: Newton until the cost stops
decreasing. Its line search is MuJoCo's bracketed search: Newton steps from both ends of the
bracket, then an Illinois secant, then bisection.

Contacts come through `ContactSource`. `contact::reference` is a minimal
plane/sphere/capsule/box narrowphase (no sphere–box or capsule–box) for tests and timing; the
general collision layer is a separate crate.

Two contact profiles (`model::ContactProfile`) set the defaults MJCF leaves open:

| | `forma()`, the engine default | `mujoco_defaults()`, for parity |
|---|---|---|
| contact rows | velocity level (`ContactDamping::Step`) | MuJoCo's soft model |
| cone | elliptic | pyramidal |
| `impratio` | 100 | 1 |
| `solref` / `solimp` | (0.005, 1) / (0.99, 0.999, 0.001, 0.5, 2) | (0.02, 1) / (0.9, 0.95, 0.001, 0.5, 2) |
| `margin` | 0.01 m (speculative band) | 0 |

Velocity-level rows work as follows:
- `aref = −J v/h` on every row;
- in the speculative band the normal row targets `−dist/h²`, and under penetration it adds
  the spring `−K·d·dist`;
- normal and friction are decoupled: a unilateral normal row, plus friction groups bounded by
  `friction · f_n`, with `f_n` a fixed point over convex solves (Anderson-accelerated).

The energy story and the passivity argument are in `DYNAMICS.md` §3.1.2.

### 3.2 Parity with MuJoCo (`dyncore s5`, MuJoCo profile)

The oracle (`oracle.py contacts`) records MuJoCo's states, contacts and accelerations. It runs
at tolerance 0: at its default tolerance MuJoCo stops on the cost-improvement test, which
resolves `qacc` only to about √ε where the elliptic cone is flat (3e-7 relative at the
sphere's step 250).

Eight runs: box and sphere drops, humanoid falling and standing (squat), each with both cones.

| Gate | Result |
|---|---|
| teacher-forced `qacc` (MuJoCo's contacts), gate 1e-9 relative | worst 4.95e-13 — 8/8 PASS |
| free run against 10 × MuJoCo's own calibration divergence + 1e-10, at 0.5/1/2/3 s | 8/8 PASS (e.g. humanoid fall at 3 s: 8.4e-14 against a calibration of 3.6e-3) |
| reference narrowphase against MuJoCo's contacts | same counts at every step, max \|Δdist\| 7.9e-16 m |

### 3.3 Contact gates (`tests/contact.rs`), both profiles

Forma is gated; MuJoCo's defaults are reported. Each cell gives the elliptic / pyramidal
value; a single value means both cones agree.

| Gate (R18 §3) | Forma (gated) | MuJoCo's defaults (reported) |
|---|---|---|
| resting box: Σf_n/mg − 1 ≤ 1e-6, legs ≤ 1 %, penetration = prediction ≤ 1e-6 | −9.9e-10; 9.9e-10; 6.6e-10 PASS | 2.0e-9; 2.0e-9; 1.1e-10 (meets) |
| incline slide, μ 0.3 / 0.1, \|a − a₀\| ≤ 1e-3 | ≤ 2.5e-10 PASS | ≤ 5.8e-5 (meets) |
| stick at 1.01 tan θ, creep ≤ 0.1 mm/s | 1.2e-7 m/s PASS | 1.2e-3 / 3.4e-2 m/s (exceeds) |
| slide at 0.99 tan θ | 0.0671 vs 0.0671 PASS | 0.0785 / 0.0922 (meets) |
| slide to rest vs discrete v₀²/(2μg) − v₀h/2, ≤ 1e-3; at rest ≤ 0.1 mm/s | 3.7e-7; 1.2e-13 PASS | 2.7e-4 / 1.2e-3 (pyramidal exceeds) |
| rolling sphere, a = 5/7 g sin θ ≤ 0.1 %; slip ≤ 0.1 mm/s | −6.7e-6; 9.7e-8 m/s PASS | −1.0e-3; 8.8e-4 / 1.8e-3 m/s (exceeds) |
| bowling ball, t_roll and v_roll ≤ 0.5 % | 8.9e-6, −7.1e-6 PASS | 2.2e-3 / 1.2e-3 (meets) |
| spin (condim 4) and rolling (condim 6) deceleration ≤ 1 % | 6.6e-9, 5.4e-6 PASS | −3.4e-3 / −3.9e-3; −6.2e-3 / −4.8e-2 (pyramidal rolling exceeds) |
| head-on impact: \|Δp\| ≤ 1e-12, final v within 1 % of common | 1.0e-15; −0.19 % / +0.096 % PASS | 1.1e-15; −69 % / +34 % at ζ = 1 (exceeds); ≤ 1 % from ζ = 20 |
| no energy from contact: (E − E_touchdown)/\|E₀\| ≤ 1e-12 | −4.2e-5 PASS | +9.5e-7 / +2.2e-6 (exceeds) |
| friction work per step ≤ 1e-12 of its rounding scale (40 random scenes) | 7.3e-17 / 1.1e-16 PASS | 0.32 / 0.083 (exceeds) |
| penetration ≤ the compliance bound (3 drop heights) | ratio 0.002 PASS | ratio 0.34–0.36 (meets) |
| ten-box stack, 60 s: drift ≤ 1 mm, sag = prediction ≤ 1e-3, \|qvel\| ≤ 0.1 mm/s | 0; −8.5e-10; 6e-12 PASS | 0 / 1.3e-12; −1.2e-13; ≤ 5.4e-10 (meets) |
| grasp, 1.01× holding μ: creep ≤ 0.1 mm/s; 0.99×: a = g − 2μP/m ≤ 1e-3 | 1.4e-7 m/s; 0.098100 vs 0.098100 PASS | 1.4e-3 / 3.2e-3 m/s (exceeds); 0.450 / 0.486 vs 0.098 (exceeds) |
| Painlevé rod μ = 0.5/2/5: finite, E ≤ E₀ | finite, max ΔE/E₀ ≤ −1.2e-3, ≤ 7 iterations PASS | finite, ≤ −9.8e-3 (meets) |

All 14 tests pass in release and in debug. Every other test of the crate (constraints, suite,
geoms, URDF, variational) is unchanged and passes.

### 3.4 Time per step against the MuJoCo C API

Timings come from `dyncore s5timing MODEL STATES [forma]` and `mjc_timing stiming`. Both
tools replay the same 200 recorded MuJoCo states (0.2 s after keyframe 0) with MuJoCo's
contacts, so a step here is `mj_step` minus `mj_collision`. "Forma" runs our contact model on
the same states and contacts, warm-started from our own previous solution. Each number is the
minimum of five interleaved rounds (best of 7 within a round).

MuJoCo's sensors are off (`mjDSBL_SENSOR`) in `mjc_timing stiming`. Load 22.6–31.2 on 4
cores (2026-12-06).

| Model | MuJoCo `mj_step` − `mj_collision` | ours, MuJoCo profile | ratio | MuJoCo solver (`mj_fwdConstraint`) | ours, solver | ratio | ours, Forma profile (step / solver) |
|---|---|---|---|---|---|---|---|
| humanoid | 28.1 | 39.9 | 1.42 | 5.01 | 11.7 | 2.33 | 102.8 / 29.3 (7.8 iterations, 3.5 solves) |
| G1 | 36.6 | 49.3 | 1.35 | 5.70 | 13.4 | 2.35 | 57.4 / 12.4 |
| Go2 | 57.9 | 88.6 | 1.53 | 17.9 | 34.6 | 1.93 | 267.5 / 63.7 (20.5 iterations, 7.6 solves) |

The ≤ 2× MuJoCo target is met under the MuJoCo profile (1.35–1.53×) and missed under Forma
on humanoid (3.7×) and Go2 (4.6×). The 20 µs humanoid target is **not met**: 39.9 µs, and
MuJoCo itself takes 28.1 µs at this load. Iteration counts match MuJoCo's under its profile
(humanoid 1.53 vs 1.54, G1 1.00 vs 1.00, Go2 5.50 vs 5.38), so the gap is per-iteration
cost (§3.5).

### 3.5 Where the solver time goes (humanoid, MuJoCo profile, instruction counts)

`valgrind --tool=callgrind` on `dyncore s5timing` (humanoid, MuJoCo profile, 1,000 replayed
steps; instruction counts, so independent of the machine's load). Of the step, 89 % is the
contact solve (`solver::solve`); within it:

| Part | share of the solve | what MuJoCo does instead |
|---|---|---|
| Hessian `JᵀDJ + M` formed densely each Newton iteration | 35 % | sparse rows; the Hessian is factored once and then updated by rank-one Cholesky up/downdates as rows change zone |
| row assembly (dense `nefc × nv` Jacobian, memsets) | 24 % | sparse Jacobian rows (a humanoid foot contact row touches 15 of its 27 dofs: the free joint, the abdomen and one leg) |
| dense Cholesky of the `nv × nv` Hessian | 14 % | see the first row |
| line search (cost evaluations) | 11 % | per-row quadratic coefficients computed once per search, so each evaluation is O(nefc) |

The iteration counts match MuJoCo's (1.53 vs 1.54 per step), so the gap is per-iteration
cost, and the rows above are where it is.

## 4. After the independent verification

The verification branch (`docs/world/evidence/dyn/VERIFY.md`, `bench/world/dyncore/verify/`,
`tests/verify_*.rs`) is merged unchanged; its tests are gates. What it found and what changed
is tabulated in `DYNAMICS.md` §3.1.3. In short:
- loader: five silent mis-parses fixed (joint `actuatorfrcrange`, massless moving bodies,
  keyframe quaternions, massless-body frame, element orientation over a class's); the S0
  harness now also compares `opt`, keyframes, equality data and per-joint constraint
  parameters: 1,341 checks, 0 failures;
- mechanisms: the shaky linkage meets 1e-10 (3.74e-11 m); inconsistent constraints are
  reported (`Data::con`, `forward::step_checked`); RK4 has step control; new gates against
  statics (8.0e-15 N, pass), loop energy over 100 s (pass) and free-floating loop momentum
  over 100 s (`tests/constraint_physics.rs`): the last **fails under RK4** (×6,100 the
  unpinned tree's drift), caused by one step at the linkage's dead centre; the variational
  integrator passes (×1.8 / ×2.6);
- the MuJoCo-soft weld now matches MuJoCo (it was 26 % off in q̈);
- `test_arm` S1(c) still fails (13.8× MuJoCo on the verifier's seed) and the S2 one-ulp line
  fails on chaotic runs (chaos-limited); both are reported, not relaxed.

## 5. Same-work timing against the C API

The verifier's method (`bench/world/dyncore/verify/vtiming.c`): MuJoCo through its C API
with sensors disabled, and inverse dynamics compared with the same work
(`mj_kinematics + mj_comPos + mj_comVel + mj_rne`), not with `mj_inverse`. Minimum of five
interleaved rounds (`vtiming` and `dyncore timing`/`ctiming`), each best of 7–9; load
22.6–31.2 (2026-12-06). µs, ours / MuJoCo (ratio):

| | humanoid | G1 | Cassie | gate |
|---|---|---|---|---|
| inverse dynamics, same work | 2.92 / 2.82 (1.04) | 4.75 / 6.20 (0.77) | 2.64 / 5.86 (0.45) | ≤ 1/3: **fail** |
| forward, contact-free | 7.28 / 7.47 (0.97) | 11.23 / 11.70 (0.96) | 8.06 / 10.34 (0.78) | — |
| step, contact-free | 9.24 / 9.83 (0.94) | 16.09 / 16.21 (0.99) | 11.10 / 9.98 (1.11) | — |
| constrained forward (Cassie, 12 equality rows, Euler), hard / MuJoCo | | | 18.4 / 13.5 (1.36) | < 1.0: **fail** |
| constrained step, hard (SHAKE + projections) / `mj_step` | | | 47.9 / 16.6 (2.88) | < 1.0: **fail** |
| constrained step, MuJoCo-soft semantics / `mj_step` | | | 24.1 / 16.6 (1.45) | — |
| constrained step, hard RK4 | | | 97.1 | — |

The load is high and uneven: MuJoCo's constrained forward ranged 13.5–18.3 over the five
rounds. The verifier, at load 0.1–0.8, measured same-work inverse dynamics at 0.70–0.82 and
constrained forward at 1.09–1.16; the verdicts are the same.

**What closing the gates takes.**
- *Inverse dynamics ≤ 1/3 of MuJoCo* (about 3× faster than now): most of the time is kinematics
  + `com_pos` (min 2.0 / 2.7 / 2.5 µs on humanoid / G1 / Cassie; RNEA given kinematics is
  0.50 / 0.73 / 0.84). It needs spatial algebra on SIMD lanes (6-vectors and
  6×6 transforms as 4-wide f64 operations, structure-of-arrays body data), one fused
  forward pass for kinematics, com and RNEA instead of four, and no recomputation of
  `cdof` between them.
- *Constrained forward < 1.0*: the constraint stage forms `J M⁻¹ Jᵀ` with the tree factor
  each call. It needs the sparse `Z = L⁻ᵀJᵀ` patterns cached per constraint set and the KKT
  factor reused when the active set does not change.
- *Constrained step < 1.0*: the hard step costs a SHAKE Newton loop (kinematics, rows and a
  factor per iteration, ≤ 7) plus two projections. It needs the step's `J M⁻¹ Jᵀ` factor
  reused across the SHAKE iterations (a simplified Newton, as in RATTLE implementations) and
  the projections warm-started from it; the step-size control (658 of 10⁵ Euler steps on
  Cassie, 33,702 under RK4) adds the rest.
- *Contact step ≤ 20 µs on humanoid*: the rows of §3.5: a sparse Hessian with rank-one
  Cholesky updates, sparse row assembly, and per-row quadratic line-search coefficients.

None of this is built in this round: correctness items 1–3 and 5 came first, as ordered.

## 6. Known gaps

- `test_arm` S1(c) still fails: 5.38× the gate on our seed, 13.8× MuJoCo's round-trip error on the verifier's (backward-stable; forward
  error follows κ). iiwa14 Euler/RK4 have no warning-free MuJoCo reference at any amplitude.
- The hard constrained step on Cassie is slower than `mj_step` (44–56 µs against 19 µs).
- The reference narrowphase pairs neither sphere–box nor capsule–box, and has no meshes. G1
  and Go2 are therefore timed only with replayed MuJoCo contacts.
- Explicit `<pair>` contacts keep MuJoCo's pair defaults under both profiles.
- The Forma profile costs Newton iterations on robots (§3.4; `DYNAMICS.md` §3.1.2).
