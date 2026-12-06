# Dynamics: our own physics core (v1)

The owner's bar: physics that is "ultra grade" — for robots, drones, mechanisms, characters and
general worlds. Research `research/R18_physics_core.md` and three of our own tracks reached the
same conclusion from different sides, so the decision is made:

> **We build our own articulated-dynamics and contact core in Rust (f64, deterministic,
> CPU-first). The current library keeps collision detection, and loose-prop piles until our
> island path is measured against it.**

## 1. Why [measured]

- **Mechanisms**: the library's multibodies are trees; loops need impulse joints; its coupling
  is linear and velocity-level, so gear phase drifts; no cams or belts (R17).
- **Cloth and rope** on the library: correct on closed forms but 150× slower than the marker at
  20k vertices, three settle tests fail, 1.5–3 % stretch under load against < 0.3 % for cotton
  (`soft.md`).
- **Robots**: its developer still lists a more accurate robotics solver as future work (R18).
- **We already own the hard verified half**: inverse dynamics, mass matrix, centre of mass and
  angular momentum agree with MuJoCo to 1e-14 (`idyn`).
- **A stale marker corrected**: MuJoCo 4.1 on this machine does a humanoid step in 17.2 µs
  (58k steps/s, measured under load), four times the figure PLAN S1 carried. Collision plus the
  constraint solve are about 75 % of that step — the tree algorithms are not where time goes.

## 2. Architecture

- **Coordinates**: generalised (reduced) coordinates for everything articulated; a free body is
  a six-degree-of-freedom root. Featherstone algorithms (kinematics, composite-rigid-body,
  articulated-body, recursive Newton–Euler) with a sparse factorisation of the mass matrix.
- **Constraints, one layer**: holonomic equalities at **position level** — loop closures,
  welds, and couplings as g(q) = 0 (gears, racks, screws, belts, cams from their lift tables) —
  solved with the published loop-closure algorithms (constrained articulated-body / LCABA, or a
  KKT solve) and projected after each step; plus limits and contacts.
- **Contact**: a convex compliant solver in the style of Drake's SAP, parameterised so that
  MuJoCo's contact model is an exact special case — every step can be checked against MuJoCo
  directly — with elliptic friction cones, warm starts, islands and sleeping. An accuracy mode
  (proximal ADMM on the exact Coulomb cone) for stacks, grasps and tests where convex
  relaxations glide; restitution and torsional/rolling friction there.
- **Integrators**: semi-implicit Euler by default, implicit-fast for stiff actuators, RK4 for
  verification, variational midpoint optional; error-controlled stepping last.
- **Actuators and sensors** with MuJoCo semantics (motor/position/velocity, gain–bias with a
  first-order filter, armature, friction loss, damping, soft limits, tendons; IMU, force-torque,
  touch, encoders with noise, bias, latency), per-episode randomisation hooks.
- **Batching**: structure-of-arrays environments across SIMD lanes and a thread pool, with
  bit-identical results at any thread count.
- **Derivatives**: analytic derivatives of the tree algorithms; finite differences on
  deterministic copies elsewhere; implicit contact derivatives later.
- **Domains on top**: drones (rotor thrust and torque, motor lag, rotor drag, ground effect,
  Dryden wind; blade-element option), wheeled vehicles (brush/Fiala and Pacejka tyres,
  relaxation length, joint-based suspension).
- **Deformables**: our own position-based/projective cloth and rope solver with long-range
  tethers behind the spec and tests the `soft` track already delivered; two-way coupling with
  articulated bodies after the rigid contact path is proven.
- **Collision detection** stays with the current library's geometry crate behind our own
  contact-frame adapter.

GPU: batched simulation on the GPU (Metal first, then RTX, through the same portable layer the
renderer uses; f32 there, checked against the f64 CPU reference) is a planned stage after S6,
and the cloth/rope solver is written GPU-first (`PLAN.md` §14).

Not built now: incremental-potential contact, pressure-field contact, per-model
code generation, learned actuator networks, fixed-wing aerodynamics beyond strip theory.

## 3. Stages, each gated by a test against MuJoCo or a closed form

| Stage | Build | Gate |
|---|---|---|
| S0 | model from MJCF/URDF; joint types; loader for public robot models | mass and inertia round-trip to 1e-12 |
| S1 | kinematics, mass matrix, sparse factor, forward and inverse dynamics, bias forces | ≤ 1e-12 against MuJoCo on 1,000 random states × 6 public models |
| S2 | contact-free integrators; actuators | trajectories equal MuJoCo ≤ 1e-10 over 1 s; suite tests 1–9, 30 |
| S3 | holonomic constraints: loops, welds, **gears/cams/belts as g(q) = 0**; projection | suite tests 26–29; loop residual ≤ 1e-10 m over 10⁵ steps; **gear phase ≤ 1e-9 rad after 10⁴ revolutions** (no engine publishes this number) |
| S4 | collision adapter: contact frames as MuJoCo makes them | contact sets equal MuJoCo on 10⁴ random poses |
| S5 | convex contact solve, cones, warm start, islands, sleeping | accelerations equal MuJoCo to solver tolerance; suite tests 10–18, 21, 24; **speed gate** |
| S6 | batching and determinism | bitwise 1 vs 4 threads; throughput per core ≥ MuJoCo |
| S7 | accuracy mode, restitution, torsional/rolling friction | suite tests 14–16, 19, 22, 23 better than MuJoCo; glide ≤ 0.1 mm |
| S8 | derivatives | dual-number check ≤ 1e-10 |
| S9 | drones and tyres | suite tests 32–34; replay of a public flight dataset at blade-element accuracy; cross-check with a vehicle simulator |
| S10 | error-controlled integration | work–precision curve against fixed step |
| S11 | batched GPU stepping on Metal and Vulkan/DX12 | agreement with the CPU reference within stated f32 tolerances; throughput measured on an M-series Max and an RTX card |

The 34-test suite with closed forms and tolerances is R18 §3; it becomes World-Bench tier T33.

### 3.1 Slice 1 measured (2026-12-05) and two gates corrected

> This table records slice 1 as measured then. Several rows are superseded; the current
> status of every gate, after slice 2 and the independent verification, is §3.1.3.

Full tables: `bench/world/dyncore/RESULTS.md`. The lead re-ran S1 with its own seed on three
robots (agreement 1e-13 to 1e-16) and the gear run with its own ratio, speed and load (hard
constraint 1.6e-10 rad over 1,962 revolutions; MuJoCo's equality 3.8e-2 rad on the same run).

| Gate | Measured | Verdict |
|---|---|---|
| S0 round trip | worst 1.1e-14 over 12 models | pass |
| S1 mass matrix, bias force | ≤ 2.7e-15 | pass |
| S1 acceleration, round trip | 1.0e-12 to 1.5e-10 on ill-conditioned models (Cassie, κ(M) ≈ 9e6) | failed the gate as written — see below |
| S2 trajectories | pass on 5 models; chaotic runs sit at MuJoCo's own one-ulp floor | partial — see below |
| Suite 1–4, 6–9, 30 | as gated | pass |
| Suite 5 (momentum under internal torque, RK4) | 1.88e-11 against 1e-12 | **fail** (truncation; fourth-order convergence shown) |
| S3 linkage tests 26–29 | residual 1.0e-12 | pass |
| Gear phase after 10⁴ revolutions | **5.5e-10 rad** (velocity-level 4.4e-9; MuJoCo equality 0.10) | pass |
| Loop residual over 10⁵ steps | 1.0e-12 in 3 of 4 runs; Cassie with Euler at full control diverges at step 40,370 | **fail** (1 of 4) |
| Constrained forward dynamics | Cassie 166 µs against a ≈ 9 µs class | **fail** |
| Time per step, humanoid / G1 | 8.8 / 13.5 µs (MuJoCo through Python: 10.3 / 16.3) | ahead, to be re-measured against MuJoCo's C API |

Two gates were mis-specified and are corrected here — not to turn a failure green, but because
the old wording could not be met by any floating-point solver, MuJoCo included:

- **S1 solves** (acceleration, forward∘inverse round trip): a fixed 1e-12 ignores conditioning.
  Per state the gate is now error ≤ max(1e-12, 8·κ₂(M)·ε) **and** ≤ 2 × MuJoCo's own error
  against an exact-arithmetic-refined solve of the same system. Mass matrix and bias force stay
  at 1e-12. Both the old and the new verdict are printed.
- **S2 trajectories**: (i) restarted from the reference state every step, one-step error within
  the S1 bound; (ii) free-running, error at 1 s ≤ max(1e-10, 3 × the divergence of MuJoCo from
  itself after a one-ulp perturbation). A run on which the reference itself blows up has no
  reference and is reported as such.

Not corrected: suite 5 keeps 1e-12 and needs a momentum-conserving integrator; the loop-drift
and constrained-speed gates stand and are the first work of slice 2 (sparse constrained solve;
RATTLE-type consistency; a Lie-group variational integrator), followed by contact (S5). The
general collision layer (S4) is built in parallel in its own crate.

#### 3.1.1 Lead decisions of 2026-12-05 (later the same day): S1 and S2 gates revised again

Measured in slice 2 under the corrected gates of §3.1, the per-state "≤ 2 × MuJoCo's own
error" clause of the S1 gate proved ill-posed and was withdrawn by the lead, and a calibrated
free-run line was added to S2. Gates are
per state (S1: 1,000 random states per model) or per run (S2: 1 s, seeded controls); all
numbers are from `dyncore s1`/`s2` against MuJoCo 4.1.0 oracle files, and the tables keep
every number, including those of withdrawn clauses.

**S1, solve gates.** M, bias force and inverse dynamics keep 1e-12 against MuJoCo.
1. *(a) forward error*: qacc from CRBA + LᵀDL and from ABA against MuJoCo's (M, f) solved
   exactly (rational-residual refinement) ≤ max(1e-12, 8·κ₂(M)·ε), per state. It replaces
   the slice-1 1e-12, which ignored conditioning: at κ₂(M) ≈ 9e6 (Cassie) the slice-1
   numbers were 1.01e-12 for qacc and 1.47e-10 for ABA∘RNEA, and MuJoCo's own
   forward(inverse(q̈)) round trip is at 1.59e-10.
2. *Withdrawn (lead: ill-posed)*: "error ≤ 2 × MuJoCo's own error against the exact solve,
   per state". It is a ratio to an error that is 0 or 1e-20 whenever the oracle shares
   MuJoCo's arithmetic: our LᵀDL applied to MuJoCo's M reproduces MuJoCo's result bit for
   bit, and the oracle's exact solve is of MuJoCo's M, so our error carries our M's rounding
   (×κ) and MuJoCo's does not. The measurements are kept in the table: the worst per-state
   ratio for qacc and how many states exceed it, and for the ABA∘RNEA round trip the
   distribution of ours/MuJoCo per state.
3. *(b) backward error*, Higham, *Accuracy and Stability of Numerical Algorithms*,
   ch. 7 and 10: η = ‖M·x − f‖∞ / (‖M‖∞‖x‖∞ + ‖f‖∞) of our solve on our own (M, f),
   residual in double-double, ≤ 8·nv·ε, for LᵀDL and for ABA (with the CRBA M of the same
   state). The constant was fixed before the measurement.
4. *(c) aggregate*: the maximum over the states of our ABA∘RNEA identity error ≤ 2 × the
   same maximum for MuJoCo's forward(inverse(q̈)), per model.

| Model | max κ₂(M) | (a) worst err/bound, LᵀDL / ABA | (b) η LᵀDL / ABA | (c) ours max / (2 × MuJoCo max) | withdrawn: worst qacc ratio to 2 × MuJoCo (states over) | withdrawn: round trip ours/MuJoCo median / p90 / max |
|---|---|---|---|---|---|---|
| humanoid | 4.61e3 | 8.957e-3 / 7.667e-3 | 3.728e-17 / 6.025e-17 | 5.602e-1 (3.73e-13 vs 3.33e-13) PASS | 1.229e1 (462/1000 over) | 1.05 / 2.23 / 7.23 |
| g1 | 3.44e3 | 3.218e-3 / 3.304e-3 | 3.906e-17 / 3.362e-17 | 2.046e-1 (2.03e-13 vs 4.96e-13) PASS | 1.711e1 (601/1000 over) | 0.27 / 0.52 / 1.75 |
| go2 | 1.25e3 | 5.607e-4 / 8.405e-4 | 7.833e-18 / 1.243e-17 | 8.649e-2 (6.34e-14 vs 3.66e-13) PASS | 1.200e1 (452/1000 over) | 0.14 / 0.33 / 0.92 |
| panda | 4.49e1 | 5.095e-3 / 4.345e-3 | 2.102e-16 / 2.795e-16 | 2.180e-1 (3.59e-14 vs 8.23e-14) PASS | 1.400e1 (581/1000 over) | 0.51 / 1.27 / 3.58 |
| anymal | 6.48e3 | 3.690e-3 / 2.091e-3 | 3.493e-18 / 1.079e-17 | 1.251e-1 (2.33e-13 vs 9.33e-13) PASS | 2.600e2 (992/1000 over) | 0.09 / 0.25 / 1.26 |
| cassie | 9.14e6 | 6.301e-5 / 6.304e-5 | 1.677e-19 / 4.278e-19 | 4.625e-1 (1.47e-10 vs 1.59e-10) PASS | 2.278e4 (1000/1000 over) | 1.04 / 3.05 / 18.53 |
| test_arm | 1.26e3 | 1.919e-2 / 1.913e-2 | 3.361e-17 / 5.678e-17 | 5.383e0 (1.11e-12 vs 1.03e-13) FAIL | inf (970/1000 over) | 12.39 / 59.80 / 1280.00 |
| h1 | 5.14e2 | 2.673e-3 / 3.704e-3 | 1.678e-17 / 2.643e-17 | 9.876e-2 (4.69e-14 vs 2.38e-13) PASS | 8.000e0 (506/1000 over) | 0.24 / 0.56 / 1.88 |
| spot | 9.44e3 | 4.907e-4 / 5.889e-4 | 3.624e-18 / 7.394e-18 | 4.959e-3 (1.15e-13 vs 1.16e-11) PASS | 7.200e1 (525/1000 over) | 0.01 / 0.03 / 0.18 |
| iiwa14 | 6.62e3 | 1.968e-2 / 1.971e-2 | 3.767e-17 / 8.125e-17 | 5.844e-4 (2.08e-12 vs 1.78e-9) PASS | 1.720e5 (691/1000 over) | 0.00 / 0.01 / 2.41 |
| ur5e | 4.15e1 | 4.222e-3 / 4.885e-3 | 1.541e-16 / 2.725e-16 | 2.397e-1 (6.18e-14 vs 1.29e-13) PASS | inf (343/1000 over) | 0.27 / 0.89 / 3.54 |
| shadow | 5.64e1 | 1.009e-2 / 1.319e-2 | 4.545e-17 / 2.413e-16 | 1.731e-1 (2.47e-13 vs 7.14e-13) PASS | 3.250e1 (786/1000 over) | 0.36 / 0.63 / 1.29 |

(a) and (b) pass on every model. (c) fails on `test_arm`: 1.11e-12 against MuJoCo's
1.03e-13. That model is backward-stable: RNEA∘ABA backward error 9.8e-16, η ≤ 5.7e-17. Its
forward error follows κ, and MuJoCo's round trip on it is ten times smaller. The
independent verification, with its own seed (4242), measured 1.34e-12 against MuJoCo's
4.84e-14: **13.8× MuJoCo's maximum, 6.9× the gate**. This is an open item and is reported as
failing.

**S2, trajectories.**
1. *Teacher forced*: every step restarts from MuJoCo's state. The one-step relative error
   of the velocity increment must be ≤ max(1e-12, 8·κ₂(M)·ε), with M at the step's start.
2. *Free running against MuJoCo's one-ulp self-divergence*: error at 1 s ≤ max(1e-10,
   3 × MuJoCo's divergence from itself after a one-ulp change of qvel₀). This gate stays as
   written. It fails on four runs: our per-step difference from MuJoCo is κε-sized
   (teacher-forced Δv up to 8.6e-12 on Cassie), not one ulp, so it seeds a larger
   perturbation than the reference does.
3. *Free running, calibrated (added by the lead)*: the same error ≤ 3 × the divergence of
   MuJoCo from itself when its initial state is perturbed once by that model's worst
   teacher-forced one-step difference (δq, δv). The perturbation is applied along 16 seeded
   directions (qpos along the joint manifold) and the gate uses the median divergence
   (`oracle.py calib`). It tests that there is no error beyond chaotic amplification of an
   already-gated one-step error.
4. *No reference*: a run on which MuJoCo raises warnings is neither passed nor failed.
   Each such run is repeated with the control amplitude halved until MuJoCo is
   warning-free:
   * g1 implicitfast is warning-free at amplitude 0.5, where every line passes: free run
     0.35 / 0.08 of the one-ulp gate, 0.037 of the calibrated gate.
   * iiwa14 Euler and RK4 raise MuJoCo's bad-qacc warning at t = 4 ms at every amplitude
     tried (Euler down to 2⁻⁴⁴, RK4 down to 2⁻⁶). The instability is the position servos'
     damping (kv = 200) on the light distal links with explicit integration at the model's
     time step, not the controls. iiwa14 has valid references under its default integrator
     and implicitfast.

The table gives, per run, the qpos error over the run (slice-1 gate, superseded), then the
error at 1 s as a ratio to each gate in qpos / qvel, then the teacher-forced worst ratio.

| Model | Run | slice-1 qpos max abs | free run / one-ulp gate | free run / calibrated gate | teacher-forced worst ratio |
|---|---|---|---|---|---|
| humanoid | traj | 1.220e-12 | 1.020e-2 / 2.787e-3 PASS | 2.187e-2 / 2.258e-2 PASS | 3.177e-3 PASS |
| humanoid | traj_Euler | 1.484e-12 | 1.484e-2 / 1.010e-3 PASS | 4.519e-3 / 5.612e-3 PASS | 2.771e-3 PASS |
| humanoid | traj_RK4 | 3.789e-12 | 3.789e-2 / 9.052e-3 PASS | 5.157e-2 / 5.132e-2 PASS | 3.580e-3 PASS |
| humanoid | traj_implicitfast | 1.484e-12 | 1.484e-2 / 1.010e-3 PASS | 4.519e-3 / 5.612e-3 PASS | 2.771e-3 PASS |
| g1 | traj | 4.171e-5 | 6.882e-1 / 6.231e-1 PASS | 1.799e-2 / 1.449e-2 PASS | 4.709e-3 PASS |
| g1 | traj_Euler | 4.203e-8 | 1.043e0 / 1.192e0 FAIL | 2.120e-2 / 1.810e-2 PASS | 7.466e-3 PASS |
| g1 | traj_RK4 | 3.070e-9 | 3.908e-1 / 3.803e-1 PASS | 2.098e-2 / 2.047e-2 PASS | 2.413e-3 PASS |
| g1 | traj_implicitfast | no reference (MuJoCo warning) | | | | |
| go2 | traj | 3.997e-15 | 3.997e-5 / 3.054e-6 PASS | 1.681e-1 / 2.013e-1 PASS | 1.438e-2 PASS |
| go2 | traj_Euler | 2.442e-15 | 1.998e-5 / 4.665e-6 PASS | 8.219e-2 / 2.388e-1 PASS | 9.247e-3 PASS |
| go2 | traj_RK4 | 2.665e-15 | 1.776e-5 / 5.828e-6 PASS | 7.786e-2 / 2.500e-1 PASS | 1.340e-2 PASS |
| go2 | traj_implicitfast | 2.442e-15 | 1.998e-5 / 4.665e-6 PASS | 8.219e-2 / 2.388e-1 PASS | 9.247e-3 PASS |
| panda | traj | 2.526e-15 | 1.332e-5 / 6.849e-6 PASS | 1.739e-1 / 2.174e-1 PASS | 7.621e-3 PASS |
| panda | traj_Euler | 9.320e-3 | 3.855e-1 / 6.013e-1 PASS | 2.905e-1 / 2.637e-1 PASS | 8.904e-3 PASS |
| panda | traj_RK4 | 6.890e-4 | 1.068e-1 / 1.111e-1 PASS | 3.406e-1 / 3.240e-1 PASS | 2.048e-2 PASS |
| panda | traj_implicitfast | 2.887e-15 | 2.887e-5 / 6.865e-6 PASS | 3.152e-1 / 3.889e-1 PASS | 8.912e-3 PASS |
| anymal | traj | 1.437e-11 | 1.437e-1 / 1.857e-2 PASS | 5.707e-2 / 5.654e-2 PASS | 2.233e-3 PASS |
| anymal | traj_Euler | 4.761e-12 | 3.011e-2 / 5.795e-3 PASS | 2.933e-1 / 2.907e-1 PASS | 1.780e-3 PASS |
| anymal | traj_RK4 | 5.709e-13 | 4.308e-3 / 5.249e-4 PASS | 5.059e-2 / 4.380e-2 PASS | 1.777e-3 PASS |
| anymal | traj_implicitfast | 4.761e-12 | 3.011e-2 / 5.795e-3 PASS | 2.933e-1 / 2.907e-1 PASS | 1.780e-3 PASS |
| cassie | traj | 6.632e-7 | 1.816e0 / 1.828e0 FAIL | 6.070e-3 / 6.102e-3 PASS | 1.584e-4 PASS |
| cassie | traj_Euler | 6.532e-8 | 6.762e-1 / 6.758e-1 PASS | 5.687e-4 / 5.677e-4 PASS | 8.002e-5 PASS |
| cassie | traj_RK4 | 5.708e-9 | 1.057e-1 / 4.248e-2 PASS | 7.599e-5 / 3.107e-5 PASS | 5.846e-5 PASS |
| cassie | traj_implicitfast | 6.532e-8 | 6.762e-1 / 6.758e-1 PASS | 5.687e-4 / 5.677e-4 PASS | 8.002e-5 PASS |
| test_arm | traj | 1.443e-15 | 1.443e-5 / 8.428e-6 PASS | 1.667e-1 / 4.097e-1 PASS | 2.510e-1 PASS |
| test_arm | traj_Euler | 1.110e-15 | 1.110e-5 / 3.844e-6 PASS | 2.083e-1 / 1.027e-1 PASS | 2.172e-1 PASS |
| test_arm | traj_RK4 | 2.220e-15 | 2.220e-5 / 6.906e-6 PASS | 3.509e-1 / 5.013e-1 PASS | 1.200e-1 PASS |
| test_arm | traj_implicitfast | 1.110e-15 | 1.110e-5 / 3.844e-6 PASS | 2.083e-1 / 1.027e-1 PASS | 2.172e-1 PASS |
| h1 | traj | 4.305e-4 | 2.721e-1 / 2.720e-1 PASS | 2.128e-2 / 2.128e-2 PASS | 9.246e-3 PASS |
| h1 | traj_Euler | 7.014e-4 | 1.423e0 / 1.423e0 FAIL | 1.875e-1 / 1.874e-1 PASS | 1.362e-2 PASS |
| h1 | traj_RK4 | 1.585e-7 | 8.941e-2 / 9.310e-2 PASS | 7.555e-3 / 7.883e-3 PASS | 7.416e-3 PASS |
| h1 | traj_implicitfast | 7.014e-4 | 1.423e0 / 1.423e0 FAIL | 1.875e-1 / 1.874e-1 PASS | 1.362e-2 PASS |
| spot | traj | 3.976e-13 | 2.554e-4 / 1.284e-5 PASS | 4.422e-3 / 4.224e-2 PASS | 1.072e-3 PASS |
| spot | traj_Euler | 2.009e0 | 4.464e-1 / 4.237e-1 PASS | 4.229e-1 / 3.815e-1 PASS | 1.666e-3 PASS |
| spot | traj_RK4 | 3.723e0 | 3.523e-1 / 3.190e-1 PASS | 3.275e-1 / 3.109e-1 PASS | 4.563e-2 PASS |
| spot | traj_implicitfast | 5.029e-14 | 8.604e-5 / 1.793e-6 PASS | 1.485e-3 / 7.165e-3 PASS | 7.597e-4 PASS |
| iiwa14 | traj | 6.661e-16 | 2.220e-6 / 6.609e-7 PASS | 3.333e-1 / 3.333e-1 PASS | 1.123e-3 PASS |
| iiwa14 | traj_Euler | no reference (MuJoCo warning) | | | | |
| iiwa14 | traj_RK4 | no reference (MuJoCo warning) | | | | |
| iiwa14 | traj_implicitfast | 3.331e-16 | 2.220e-6 / 8.939e-7 PASS | 3.333e-1 / 6.667e-1 PASS | 9.569e-4 PASS |
| ur5e | traj | 9.770e-15 | 3.109e-5 / 4.455e-6 PASS | 1.505e-1 / 1.393e-1 PASS | 6.851e-3 PASS |
| ur5e | traj_Euler | 5.660e-2 | 1.975e-1 / 2.352e-1 PASS | 8.068e-2 / 1.961e-1 PASS | 6.872e-3 PASS |
| ur5e | traj_RK4 | 3.442e-15 | 6.661e-6 / 1.071e-5 PASS | 8.333e-2 / 2.133e-1 PASS | 6.825e-3 PASS |
| ur5e | traj_implicitfast | 2.887e-15 | 3.331e-6 / 2.493e-6 PASS | 8.333e-2 / 5.376e-2 PASS | 6.750e-3 PASS |
| shadow | traj | 6.661e-16 | 4.441e-6 / 1.326e-6 PASS | 3.333e-1 / 2.500e-1 PASS | 6.416e-3 PASS |
| shadow | traj_Euler | 6.661e-16 | 4.441e-6 / 4.323e-7 PASS | 2.222e-1 / 1.667e-1 PASS | 9.182e-3 PASS |
| shadow | traj_RK4 | 4.441e-16 | 4.441e-6 / 1.288e-6 PASS | 3.333e-1 / 3.333e-1 PASS | 7.305e-3 PASS |
| shadow | traj_implicitfast | 6.661e-16 | 4.441e-6 / 4.323e-7 PASS | 2.222e-1 / 1.667e-1 PASS | 9.182e-3 PASS |

**Gate rulings on record** (lead and coordinator, 2026-12-05 and 2026-12-06). Every gate
below is held as written; misses are reported with their numbers.
1. S1: the per-state "≤ 2 × MuJoCo's error" clause is withdrawn as ill-posed; (a), (b) and
   (c) above are the gates. (c) fails on `test_arm` and is reported, not relaxed (§3.1.3).
2. S2: the one-ulp line stays. The independent verification showed its misses are
   chaos-limited: on the runs that are not chaotic (Go2, Shadow, `test_arm` on all four
   integrators; iiwa14 and UR5e native and implicitfast) the free run agrees with MuJoCo to
   ≤ 5e-15 over the whole second, and on the failing runs our difference grows at MuJoCo's own
   self-divergence rate with no secular part. The calibrated line is a **consistency check,
   not an accuracy bound**: its perturbation is our own teacher-forced error, so it cannot
   fail on chaotic amplification.
3. Suite test 5 keeps 1e-12. R18 names no integrator; it is met by the variational
   integrator (§3.1.3). In slice 1 the RK4 version was `#[ignore]`d while the docs called the
   suite red; it was not red. The RK4 order check (`t05b`) runs unignored.
4. Contact (stage D): `contact_never_creates_energy` stays as written. The Forma profile is
   gated, `mujoco_defaults()` is reported, and the pyramidal cone at μ = 1.01 tan θ is
   reported. Touchdown subdivision (b) is not built; speculative activation (c) and the
   energy-consistent default (d) are, with a property test of the passivity argument.
5. Speed: the humanoid contact step target of 20 µs stands (≤ 2 × MuJoCo as the floor).
   Against MuJoCo's C API with the same work (`vtiming.c` method, MuJoCo's sensors off):
   inverse dynamics ≤ 1/3 of MuJoCo's, constrained forward and constrained step < 1.0×.
6. The verification tests (`verify_*.rs`) and harness are gates and are not edited.
   Inconsistent constraints must be reported (residual and offending constraints), not
   solved silently by least squares; MuJoCo-soft welds must match MuJoCo or the claim goes.

#### 3.1.2 Contact (S5): two profiles, friction that cannot add energy, and what it costs

Full tables: `docs/world/dyn_slice2.md` and `bench/world/dyncore/RESULTS.md`.

**Profiles.** Unspecified MJCF contact parameters come from a `ContactProfile`
(`mjcf::load_*_with`). The engine default, `ContactProfile::forma()`, is the set under which
every contact gate passes. `ContactProfile::mujoco_defaults()` reproduces MuJoCo for parity.
`tests/contact.rs` runs every gate under both profiles and both cones: Forma is gated, MuJoCo
is reported with a "meets / exceeds gate" mark. No test sets `impratio` or `solref`. The
closed forms read the active parameters.

| | `forma()` (default) | `mujoco_defaults()` |
|---|---|---|
| contact rows | velocity level (`ContactDamping::Step`) | MuJoCo soft model (`Solref`) |
| cone | elliptic | pyramidal |
| `impratio` | 100 | 1 |
| `solref` / `solimp` | (0.005, 1) / (0.99, 0.999, 0.001, 0.5, 2) | (0.02, 1) / (0.9, 0.95, 0.001, 0.5, 2) |
| `margin` | 0.01 m (speculative band) | 0 |

Explicit `<pair>` elements keep MuJoCo's pair defaults. The reference narrowphase does not
consume them.

**Why the box gained energy under MuJoCo's model.** `contact_never_creates_energy` failed
under MuJoCo's soft model; the box gained up to 4.7e-4 J. The gate stays as written.

- *Hypothesis: the spring energy released at activation (penetration before the row
  acts).* This was disproved. In every episode that gained energy, the unpaid spring energy
  was 1e-11 to 1e-8 J, against an excess of 1e-5 to 4.7e-4 J (`dyncore s5energy`).
- *Control: the frictionless box.* With up to 9e-3 J of unpaid activation energy it gains
  exactly nothing.
- *Cause: friction.* MuJoCo's friction rows use `aref = −B·v` with `B ≈ 105 /s` at the
  default `solref`. The slip velocity therefore relaxes over about 10 ms, while the sticking
  force follows the load at once. When the load reverses inside that lag, `f·v > 0`.
  - Per gaining episode, the friction work was +6e-5 to +6.3e-4 J.
  - The normal work was negative or small.
- *Causal check.* Setting only the friction rows to `B = 1/h` gave zero excess at h = 2, 1
  and 0.5 ms.

**Passivity argument (velocity-level rows).** Take `aref = −J v/h` on every friction row.
The end-of-step velocity is `J v⁺ = J v + h J a = h·y`, with `y = J a − aref`. The friction
work over the step is therefore `h·fᵀ(J v⁺) = h²·fᵀy`.

The row force is `f = −∇φ(y)`, where φ is convex with its minimum at `y = 0`:
- under MuJoCo's cone cost, φ is a squared distance to a convex set;
- under the Huber cost below, φ is a Huber function.

By convexity, `fᵀy = −∇φ(y)ᵀy ≤ φ(0) − φ(y) ≤ 0`. For the squared distance this is Moreau's
`fᵀy = −‖y − Π y‖²`. So friction never adds energy, at any iterate the solver stops at,
whatever its tolerance. `friction_never_does_positive_work` tests this on random scenes:
- 40 scenes, with boxes or spheres and capsules, `condim` 1/3/4/6, h of 0.5, 1 or 2 ms;
- the worst per-step friction work is 7.3e-17 (elliptic) and 1.1e-16 (pyramidal) of its
  rounding scale;
- MuJoCo's model reaches 0.32 of that scale (elliptic) and 0.083 (pyramidal).

The box energy gate passes under Forma: the worst `(E − E_touchdown)/|E₀|` is −4.2e-5 for
both cones. Under MuJoCo's defaults it exceeds the gate: +9.5e-7 (elliptic) and +2.2e-6
(pyramidal).

**Friction decoupled from the normal.** A velocity-level friction target inside MuJoCo's
coupled elliptic cone forces `jar_n = μ|jar_t|`. This is the Anitescu relaxation. It launched
a 1 kg bowling ball 1.9 cm into the air; the first-step normal force was 488 N.

Each contact therefore has:
- a unilateral normal row;
- friction groups (tangents, spin, rolls; singletons under the pyramidal cone), each a radial
  Huber cost bounded by `friction·F`.

`F` is the contact's normal force, taken as a fixed point over convex solves:
1. the first solve uses the previous step's normal force, matched by `ContactKey`;
2. later bounds come from Anderson acceleration (memory 4) of `F ← f_n`;
3. the loop stops when `max|Δ| ≤ 1e-9·max f_n`, or after 20 solves.

With the zones fixed the map is affine. Plain iteration converged at 0.1 to 0.5 per solve on
the humanoid (7.2 solves on average, often hitting the cap of 20); Anderson brings it to 3.5.

**(c) speculative activation, (d) energy-consistent default: built. (b) touchdown subdivision:
not built.** (b) targets the activation-energy hypothesis, which the measurements rule out.
(c) is the `margin` band: inside it the normal target is `−dist/h²`, so the gap may close
within the step but not be crossed. (d) is the Forma profile above.

**What the stiffer defaults cost** (numbers in `dyn_slice2.md`):

- *Conditioning.* The regularisers relative to the rows' `A` are:

  | Rows | Forma | MuJoCo's defaults |
  |---|---|---|
  | normal, `(1−d)/d` | 0.0101 | 0.111 |
  | friction, `(1−d)/(d·impratio)` | 1.0e-4 | 0.111 |

  The friction cost is then nearly Coulomb's kink: zone boundaries lie within about 1e-4 of
  the slip scale.
  - Newton steps reach only the first kink along the line.
  - On the humanoid's recorded states (same contacts) Forma needs 7.8 Newton iterations per
    step (max 34) and 61 line-search evaluations, against MuJoCo's 1.53 and 3.8.
  - It also needs 3.5 convex solves per step (max 11).
  - In the simple scenes it is ≤ 4 iterations and ≤ 2 solves (stack of 10), and ≤ 7
    iterations (Painlevé rod).
- *Step size.*
  - `refsafe` keeps the 5 ms spring only for `h ≤ 2.5 ms`. Above that the time constant
    becomes `2h`, and the penetration grows as `h²`.
  - The speculative band catches closing speeds up to `margin/h`: 10 m/s at 1 ms, 5 m/s at
    2 ms. A faster body penetrates in one step and is pushed out by the spring.
- *Restitution.* A penetration spring at velocity level leaves a small pop-out velocity,
  `≈ h·K·d·|x|`. Raising `solimp` from MuJoCo's 0.9 to 0.99 cut the head-on impact's
  residual from 2.0 % to 0.19 % of the common velocity at h = 1 ms (0.74 % at 2 ms).
- *Not mushy.* Stiffer friction does not cost stick or rolling quality:

  | Measure | Forma | MuJoCo's defaults |
  |---|---|---|
  | incline creep at μ = 1.01 tan θ | 1.2e-7 m/s | 1.2e-3 m/s (elliptic), 3.4e-2 m/s (pyramidal) |
  | rolling slip | 9.7e-8 m/s | 8.8e-4 m/s, 1.8e-3 m/s |
  | ten-box stack over 60 s: drift | 0 | 0 / 1.3e-12 m |
  | ten-box stack over 60 s: \|qvel\| | 6e-12 | ≤ 5.4e-10 |
  | ten-box stack over 60 s: sag | 6.24e-5 m | 6.10e-3 m |
  | two-sided grasp at 1.01× the holding μ: creep | 1.4e-7 m/s | 1.4e-3 / 3.2e-3 m/s |
  | two-sided grasp at 0.99×: slides at `g − 2μP/m` | to 1e-6 | — |

  For the stack, both profiles match the compliance prediction to 1e-9.
- *Time.* Per-step timings for both profiles are in `dyn_slice2.md`.

#### 3.1.3 Status after slice 2 and the independent verification (2026-12-06)

This replaces the verdict column of §3.1. The verification (`docs/world/evidence/dyn/VERIFY.md`,
harness `bench/world/dyncore/verify/`) is merged; its tests are gates and are unedited.

| Gate | Slice 1 said | Now | Verdict |
|---|---|---|---|
| S0 round trip | 1.1e-14, 12 models | extended to `opt`, keyframes, equality data, joint `actuatorfrcrange`/margin/solref/solimp: 1,341 checks, 0 fail, 12 models + the verifier's MJCF set (≤ 1e-12; keyframes 1e-15) | pass |
| Loader: silent mis-parses found by the verification | — | joint `actuatorfrcrange` now parsed and applied (URDF `effort` too); massless moving bodies rejected as MuJoCo rejects them; keyframe quaternions normalised; massless-body frame as MuJoCo; an element's orientation overrides its class's. Unsupported inputs (mesh inertia, mocap, `replicate`, site welds, tendon force ranges, …) fail loudly | fixed |
| S1 (a), (b) | — | pass on all 12 | pass |
| S1 (c) aggregate | — | `test_arm`: 1.11e-12 vs MuJoCo 1.03e-13 (our seed), 1.34e-12 vs 4.84e-14 (verifier's seed, 13.8×) | **fail, reported** |
| S2 one-ulp line | — | fails on 4 chaotic runs; non-chaotic runs ≤ 5e-15 over 1 s | fail (chaos-limited, §3.1.1) |
| Suite 5 | "fail" — but the test was `#[ignore]`d, so the suite was not red | variational integrator: 3.2e-14 / 8.0e-14; suite 11/11 | pass |
| Gear phase, 10⁴ revolutions | 5.5e-10 rad | 5.53e-10 rad | pass |
| Loop residual, 10⁵ steps | Cassie Euler ×1 diverged | 1.0e-12 m on all four runs (step control subdivides 658 of 10⁵ Euler steps) | pass |
| Shaky linkage (redundant crank +0.2 %, double root) | — | 3.74e-11 m (gate 1e-10; was 9.4e-10 / 2.2e-8) | pass |
| Inconsistent constraints | silent least squares | `Data::con` carries `proj_converged`, `inconsistent`, `unsatisfied` (constraint ids), `rank`, iterations and residuals; `forward::step_checked` returns an error naming residual and constraints | fixed |
| Constraint force vs closed-form statics (new) | — | parallelogram pin force 8.0e-15 N (gate 1e-12 of 20 N) | pass |
| Loop energy over 100 s (new) | — | RK4 4.6e-12 of E; Euler / implicitfast bounded 9.9e-4, drift 2.6e-6 | pass |
| Free-floating loop momentum over 100 s, ≤ 3 × the unpinned tree (new) | — | variational ×1.8 / ×2.6 (p / L); **RK4 ×6,100 / ×3,800** (2.6e-8 / 1.8e-6 against 4.2e-12 / 4.6e-10) | **fail (RK4), reported**; cause below |
| MuJoCo-soft weld | q̈ 26 % off | MuJoCo's residual, Jacobian and J̇v terms; primal solve (the dual is singular at R = 1e-15): `verify_soft_weld_matches_mujoco` passes, weld trajectory vs MuJoCo 1.4e-15 | fixed |
| Soft loops (Cassie) vs MuJoCo, 2000 steps | 3.4e-5 | 2.7e-5 / 2.1e-5 (Euler / RK4); ≤ 2.2e-13 for the first 1000 steps, then MuJoCo's own one-ulp divergence (1.8e-5 / 2.8e-6) | fail as written, chaos-limited |
| Contact gates (S5) | — | Forma: all pass; `mujoco_defaults()`: reported (`dyn_slice2.md` §3.3); `contact_never_creates_energy` −4.16e-5 (Forma), +9.5e-7 / +2.2e-6 (MuJoCo, exceeds) | pass |
| Timing, same work (C API, MuJoCo sensors off; `dyn_slice2.md` §5) | Python binding, sensors on | inverse dynamics 1.04 / 0.77 / 0.45 of MuJoCo (humanoid / G1 / Cassie); Cassie constrained forward 1.36×, hard step 2.88×; humanoid contact step 39.9 µs (MuJoCo 28.1) | **fail** (≤ 1/3; < 1.0; < 1.0; 20 µs) |

**RK4 momentum on closed loops: cause found, not fixed.** The free-floating parallelogram
loses momentum at 6,100× the unpinned tree's rate under RK4. 99.9 % of the drift comes from
one step: the one where the linkage passes its dead centre (cranks collinear, θ = π/2) and
the pin force peaks at 3.3e3 N against ≈ 50 N elsewhere. The RK4 stages sample that peak
too coarsely. Positions come out accurate (the position correction stays below the 5 %
step-control limit); the velocity does not: the velocity projection's correction is 3e-4 of
‖q̇‖_M there, against ≤ 1e-9 on ordinary steps. It is not ordinary truncation: halving h
from 1 ms to 0.5 ms cut the drift 2,000×, from 2 ms to 1 ms only 2×.

Two remedies were measured and neither is adopted:
- *Step control on the velocity correction* (`Options::substep_vel_tol`, built, off by
  default). At 1e-6 the momentum gate passes (×1.7 / ×1.7), but the verification's
  redundant-parallelogram trajectory gate (RK4, 10 s through the dead centre, ≤ 1e-8 rad)
  goes from 9.4e-9 to 6.0e-7. No tolerance passes both (1e-5 to 3e-5: momentum ×5–10;
  1e-4: ×200).
- *A pivoted full-step acceleration solve* where the proximal solve stalls at the
  near-singular `J M⁻¹ Jᵀ`: the solution switches to the anti-parallelogram branch.

The underlying limit is the acceleration solve near a dead centre, and it also shows in the
verification gate itself: with uniform steps and no subdivision the redundant
parallelogram's error is 9.4e-9 rad at h = 1 ms, 4.2e-7 at 0.5 ms, 6.8e-5 at 0.25 ms and
6.6e-6 at 0.1 ms. That gate passes at 1 ms, the step it is run at, but not robustly. What
would fix both is resolving the dead-centre passage at position level (a branch-preserving
projection of the stage states, or an event step to the singular configuration); not built.

## 4. Markers (this machine unless stated; sources in R18)

| Capability | Best | Our target |
|---|---|---|
| Humanoid step, one thread | MuJoCo 4.1: 17.2 µs | ≤ 34 µs first; a draw (≤ 20 µs) is the honest top target |
| G1 / Go2 / Panda step | 46.9 / 22.4 / 8.4 µs | within 1.5× |
| Inverse dynamics, 27–35 degrees of freedom | ≤ 0.8–1.1 µs | ≤ 1 µs |
| Dynamics with loops | 9.1 µs (a biped with loops, published) | ≤ 15 µs |
| Batched throughput per core | MuJoCo, threads only | ≥ MuJoCo with 4-lane batching |
| Pendulum period error | 1.3e-9 | ≤ 1e-9 |
| Gear / loop phase drift | unpublished by anyone | ≤ 1e-9 rad after 10⁴ revolutions |
| Real cube tosses (550, public) | 13.5 % of cube width (Drake); MuJoCo 25.1 % | ≤ Drake — a draw |
| Penetration at 1 ms step, robot drop | 6.4 mm; MuJoCo 3.1 cm | ≤ 5 mm |
| Drone force model | 0.80 N blade-element; 0.20 N with a learned term | blade-element level without learning |
| Determinism | bitwise across threads and WebAssembly | same, plus across CPU architectures |
| GPU batched | 1–3 M steps/s | not competing now; export instead |

Where the honest target is a draw, we say draw. The places we can be first are position-level
mechanisms with zero drift, continuous clearance checking, determinism across architectures, and
contact accuracy modes — not single-instance speed.

## 5. Tracks

| Track | Stages | Depends on |
|---|---|---|
| `dyn` | S0–S3 first slice (tree dynamics to MuJoCo parity, actuators, mechanisms with zero drift) | `idyn` (read), MuJoCo as oracle |
| `dyn-contact` | S4–S7 | `dyn` |
| `dyn-batch` | S6, S8 | `dyn-contact` |
| `soft2` | own cloth/rope solver behind the existing spec and tests | `soft` (merged) |
| `aero`, `wheels` | S9 | `dyn-contact` |
| integration | world, `act`, `mech` dynamics mode, `wbto`, `exec` move onto the core; the library retreats to collision detection | each stage's gate |

## 6. Limits, said plainly

- Nothing here exists yet beyond inverse dynamics. A full core is the largest single piece of
  work in the project; the staged gates are there so each step is either at parity with the
  reference or visibly not.
- Matching MuJoCo's single-thread speed is realistic to within 1–1.5×; beating it needs
  per-model code generation, which is deliberately later.
- No GPU on the build machine: GPU paths are developed against a software adapter and accepted
  on the owner's hardware.
