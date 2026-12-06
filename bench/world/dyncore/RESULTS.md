# forma-dyn slices 1 and 2: measured results

> **Status 2026-12-06.** Slice 2 and an independent verification (`docs/world/evidence/dyn/VERIFY.md`)
> changed several results below; those rows are updated in place and marked *(slice 2)*.
> The gate-by-gate status is `docs/world/DYNAMICS.md` §3.1.3, the contact stage and its
> timings are `docs/world/dyn_slice2.md`. Timings in the slice-1 tables were taken against
> MuJoCo's Python binding with sensors on; the same-work comparison against the C API is in
> "Same-work timing against the C API" below and supersedes them.

These are the measured gate numbers for S0–S3 of `docs/world/DYNAMICS.md`. Design and
discussion are in `docs/world/dyn_slice1.md`. Every number below was produced by the commands
in "Reproduce" on this machine, a 4-core VM shared with five other workers; the load average
is given next to every timing. Values are relative ∞-norms unless a unit is given.

The oracle is MuJoCo 4.1.0 from a Python venv. It is used only as a reference, never as a
dependency.

## Models

The models were fetched by `fetch_models.sh`, with menagerie pinned at `526cc497` and MuJoCo
at tag 4.1.0; the sha256 of every XML is checked.

| Role | Model | nv | Why |
|---|---|---|---|
| gate | MuJoCo `humanoid.xml` | 27 | — |
| gate | Unitree G1 | 35 | — |
| gate | Unitree Go2 | 18 | — |
| gate | Franka Panda | 9 | — |
| gate | ANYmal C | 18 | — |
| gate | Agility Cassie | 32 | ball joints and four loop closures (`connect`), heel springs |
| held out | Unitree H1 | 25 | — |
| held out | Boston Dynamics Spot | 18 | — |
| held out | KUKA iiwa14 | 7 | — |
| held out | UR5e | 6 | — |
| held out | Shadow hand (right) | 24 | — |
| URDF | `models/test_arm.urdf` | 4 | hand-written: fixed-link fusion, `rpy`, full inertia, limits |

The held-out models were added after the code was final. Their numbers below are untouched:
no tolerance, model or code was adjusted for them.

## S0: model round trip, gate 1e-12

Each model is compared, array by array, with MuJoCo's compiled model and with `qpos0`
kinematics. The quantities are total mass, per-body mass, inertia, centre of mass, body
frames, joint axes (body frame and world), armature, damping, ranges and actuator
parameters.

| Model | worst quantity | worst value | result |
|---|---|---|---|
| humanoid | per-body inertia | 8.1e-15 | PASS |
| G1 | per-body inertia | 6.5e-16 | PASS |
| Go2 | per-body inertia | 6.5e-16 | PASS |
| Panda | per-body inertia | 1.1e-14 | PASS |
| ANYmal C | per-body inertia | 4.6e-16 | PASS |
| Cassie | per-body inertia | 9.7e-15 | PASS |
| H1 | per-body inertia | 6.4e-16 | PASS |
| Spot | — | 4.2e-16 | PASS |
| iiwa14 | — | 0 | PASS |
| UR5e | — | 0 | PASS |
| Shadow | — | 5.9e-16 | PASS |
| test arm (URDF) | per-body inertia | 4.4e-15 | PASS |

Total mass, per-body mass, centre of mass and joint axes are ≤ 4.4e-16 on every model. The
URDF arm's oracle is MuJoCo's own URDF import of the same file.

## S1: 1,000 seeded random states per model, gate 1e-12

The table reports M, bias, the unconstrained acceleration and the ABA∘RNEA identity. The
last column is MuJoCo's own `mj_forward(mj_inverse(q̈))` round trip in the same norm.

| Model | M | bias | qacc (CRBA+LᵀDL) | qacc (ABA) | ID vs `mj_inverse` | ABA∘RNEA | MuJoCo round trip | result |
|---|---|---|---|---|---|---|---|---|
| humanoid | 3.9e-16 | 8.7e-16 | 5.6e-14 | 4.9e-14 | 6.8e-16 | 4.1e-13 | 3.3e-13 | PASS |
| G1 | 1.7e-16 | 5.2e-16 | 1.9e-14 | 2.0e-14 | 7.8e-16 | 2.0e-13 | 5.0e-13 | PASS |
| Go2 | 1.4e-16 | 5.7e-16 | 1.4e-15 | 2.0e-15 | 6.4e-16 | 6.3e-14 | 3.7e-13 | PASS |
| Panda | 2.7e-15 | 2.1e-15 | 5.5e-15 | 5.5e-15 | 2.4e-15 | 3.6e-14 | 8.2e-14 | PASS |
| ANYmal C | 1.4e-16 | 5.2e-16 | 2.9e-14 | 1.7e-14 | 6.7e-16 | 2.3e-13 | 9.3e-13 | PASS |
| Cassie | 1.0e-16 | 3.7e-16 | **1.014e-12** | **1.014e-12** | 3.0e-16 | **1.47e-10** | 1.59e-10 | **FAIL** |
| H1 | 1.6e-16 | 5.6e-16 | 3.2e-15 | 4.7e-15 | 6.3e-16 | 4.7e-14 | 2.4e-13 | PASS |
| Spot | 3.5e-17 | 4.6e-16 | 6.8e-15 | 7.7e-15 | 6.6e-16 | 1.1e-13 | 1.2e-11 | PASS |
| iiwa14 | 2.0e-15 | 1.8e-15 | 1.6e-13 | 1.6e-13 | 2.4e-15 | **2.08e-12** | 1.8e-9 | **FAIL** |
| UR5e | 2.0e-15 | 3.0e-15 | 3.9e-15 | 4.9e-15 | 3.7e-15 | 6.2e-14 | 1.3e-13 | PASS |
| Shadow | 1.0e-15 | 1.1e-15 | 9.9e-15 | 1.3e-14 | 6.8e-15 | 2.5e-13 | 7.1e-13 | PASS |
| test arm | 1.6e-15 | 7.4e-15 | 4.0e-14 | 4.0e-14 | 1.4e-14 | **1.11e-12** | 1.0e-13 | **FAIL** |

The failures are numerical conditioning:
- The backward error `RNEA(ABA(τ)) − τ` is ≤ 1.4e-15 on every model.
- Cassie: `cond(M) ≈ 9e6`. Against an exact (rational-residual-refined) solve with MuJoCo's
  M, MuJoCo's qacc is 1.8e-15 and ours is 1.0e-12. We attribute this to ulp-level
  differences between the two M matrices, amplified by `cond(M)`; this is not isolated.
- iiwa14 and the test arm miss the ABA∘RNEA identity by 2× and 1.1×.

## S2: contact-free trajectories, 1 s, seeded controls, gate 1e-10 (qpos)

"MuJoCo floor" is MuJoCo against itself after a one-ulp perturbation of `qvel0`. A model
whose floor is above 1e-10 is chaotic under this control: no implementation, MuJoCo
included, can meet 1e-10 there.

Results by model and integrator (native is the model's own integrator); each cell is
ours / floor:

| Model | native | Euler | implicitfast | RK4 |
|---|---|---|---|---|
| humanoid | 9.4e-13 / 4.5e-13 | 5.8e-12 / 1.2e-12 | 5.8e-12 / 1.2e-12 | 8.2e-12 / 4.4e-12 |
| G1 | **4.2e-5** / 2.0e-5 | **4.2e-8** / 9.8e-9 | invalid¹ | **3.1e-9** / 2.6e-9 |
| Go2 | 4.0e-15 / 2.7e-15 | 2.4e-15 / 1.8e-15 | 2.4e-15 / 1.8e-15 | 2.7e-15 / 1.9e-15 |
| Panda | 2.5e-15 / 4e-19 | **9.3e-3** / 5.1e-3 | 2.9e-15 / 2.4e-15 | **6.9e-4** / 1.9e-3 |
| ANYmal C | 1.4e-11 / 1.0e-12 | 4.8e-12 / 1.8e-12 | 4.8e-12 / 1.8e-12 | 5.7e-13 / 2.2e-13 |
| Cassie | **6.6e-7** / 1.2e-7 | **6.5e-8** / 3.2e-8 | **6.5e-8** / 3.2e-8 | **5.7e-9** / 1.8e-8 |
| H1 | **4.3e-4** / 5.3e-4 | **7.0e-4** / 1.6e-4 | **7.0e-4** / 1.6e-4 | **1.6e-7** / 5.9e-7 |
| Spot | 4.0e-13 / 4.2e-13 | **2.0** / 1.6 | 5.0e-14 / 3.7e-14 | **3.7** / 3.0 |
| iiwa14 | 6.7e-16 / 0 | invalid¹ | 3.3e-16 / 7e-18 | invalid¹ |
| UR5e | 9.8e-15 / 4e-19 | **5.7e-2** / 4.3e-2 | 2.9e-15 / 2.4e-15 | 3.4e-15 / 3.4e-15 |
| Shadow | 6.7e-16 / 4.4e-16 | 6.7e-16 / 5.0e-16 | 6.7e-16 / 5.0e-16 | 4.4e-16 / 4.4e-16 |
| test arm | 1.4e-15 / 4.4e-16 | 1.1e-15 / 4.4e-16 | 1.1e-15 / 4.4e-16 | 2.2e-15 / 8.9e-16 |

**Bold** entries exceed 1e-10. Every bold entry sits within a small factor of MuJoCo's own
floor, so they are reported as fails at the reference's sensitivity limit.

¹ An invalid reference means MuJoCo warned and reset the state during the run (it blows up
under the seeded control). Ours diverges as well. These runs are not comparable.

Where both use damping-only implicit terms, Euler and implicitfast agree to the last digit;
MuJoCo's Euler is implicit in damping (`eulerdamp`).

### Suite tests 1–9, 30 (R18 §3), release and debug

| Test | Measured | Gate | Result |
|---|---|---|---|
| t01 free fall | 7.8e-15 | 1e-12 | PASS |
| t02 projectile | 2.5e-14 | 1e-9 | PASS |
| t03 large-angle pendulum | period (RK4) 4.9e-13; energy (Euler) 2.1e-7 | 1e-9; 1e-5 | PASS |
| t04 chain energy | RK4 2.1e-11 (Euler 1.2e-3, informational) | 1e-8 | PASS |
| t05 free-floating momentum *(slice 2)* | variational integrator, internal torques, 3 s at 1 ms: \|Δp\|/\|p\| 3.2e-14, \|ΔL\|/\|L\| 8.0e-14 | 1e-12 / 1e-9 | PASS |
| t05 slice 1 (RK4, kept as `t05b`, order check) | torque-free \|Δp\|/\|p\| 6.3e-15, \|ΔL\|/\|L\| 2.3e-14. With internal torques, RK4: h = 1 ms 2.1e-8 / 5.4e-8; **h = 0.1 ms 1.88e-11** / 6.5e-11; h = 25 µs 5.4e-14 / 2.3e-13 | 1e-12 / 1e-9 at h = 0.1 ms | **FAIL** (linear) |
| t06 torque-free top | 1.2e-12 | 1e-8 | PASS |
| t07 intermediate-axis flip | ‖L‖ 2.5e-14; flip period 1.1e-12 | 1e-9; 1e-4 | PASS |
| t08 heavy top | 1.2e-8 | 1e-4 | PASS |
| t09 oscillators | 4.8e-11 / 5.9e-10 | 1e-6 | PASS |
| t30 ABA∘RNEA round trip | 2.8e-13 (RNEA∘ABA 8.5e-16) | 1e-12 | PASS |

The slice-1 t05 error is the RK4 truncation error of a non-linear invariant: it converges at
4th order with the step. The gate was kept as written. **Correction:** in slice 1 the test
carried `#[ignore]`, so `cargo test` was not red as this file and `dyn_slice1.md` said. Since
slice 2, t05 runs the variational integrator and passes; the RK4 order check runs as `t05b`;
nothing is ignored.

## S3: holonomic constraints

### Tests 26–29 and the constraint layer (`tests/constraints.rs`), release and debug

| Test | Measured | Gate | Result |
|---|---|---|---|
| t26 four-bar under load, 985.9 revolutions; closed form | residual 1.0e-12 m | 1e-10 | PASS |
| t26 slider-crank under load; closed form | residual 1.0e-12 m | 1e-10 | PASS |
| t27 gear, rack and belt; accelerations against the closed form | ≤ 4.7e-16; 100-rev phase 6.4e-12 rad | — | PASS |
| t28 cam with follower (C² table) | lift 1.8e-13 | — | PASS |
| t29 Hooke joint, output against `atan(tan θ / cos β)` | 5.0e-13; velocity 4.3e-14 | — | PASS |
| joint limits | overshoot 0 | 0 | PASS |
| determinism hash *(slice 2)* | `0xce0d7e584b4017ed`, debug = release (slice 1: `0xe6583ca3fb33548a`) | equal | PASS |

### Gear phase after 10⁴ revolutions, gate 1e-9 rad

Set-up:
- gear pair `k = −2.5`, h = 1 ms, 10⁶ steps; gear 1 turns 10001.3 revolutions;
- drive `3.927·(1 + sin t / 2)` N·m against damping 0.01;
- the MuJoCo run is a joint equality at its default `solref 0.02 1`;
- command: `dyncore s3gear`. Load during the run was 26.

| Formulation | max \|phase\| (rad) | final (rad) |
|---|---|---|
| **ours, hard: position projection** | **5.53e-10 (PASS)** | −2.9e-10 |
| velocity-level baseline (velocity projection only) | 4.41e-9 | 3.7e-9 |
| acceleration level only (no projection) | 1.49e-6 | 1.49e-6 |
| MuJoCo joint equality (soft) | 1.00e-1 | 9.3e-2 |
| ours, MuJoCo-soft semantics | 1.00e-1 | 9.3e-2 |

Our soft mode against MuJoCo agrees to Δphase 9.1e-13 at the log points, relative Δq₁ 1.8e-16 (slice 2: 7.3e-12, 8.3e-16, after the soft equality rows moved to the primal solve).

### Loop residual over 10⁵ steps, gate 1e-10 m

Set-up:
- Cassie with the pelvis welded at its keyframe pose; four `connect` loops plus joint limits;
- h = 0.5 ms, 10⁵ steps (50 s), seeded random controls at amplitude ×1 and ×0.3;
- command: `dyncore s3loop`. Load during the run was 26.

| Control, integrator | ours, hard | velocity-level baseline | acceleration only |
|---|---|---|---|
| ×1, Euler | slice 1: **diverged at step 40,370 (20.2 s): FAIL**; *slice 2*: **1.0e-12 m (PASS)**, step control subdivides 658 of 10⁵ steps | 0.76 m | 4.6e11 m (blows up) |
| ×1, RK4 | 1.0e-12 m (PASS) | 1.49e-3 m | 1.09 m |
| ×0.3, Euler | 1.0e-12 m (PASS) | 0.19 m | 2.7e9 m |
| ×0.3, RK4 | 1.0e-12 m (PASS) | 1.48e-3 m | 0.90 m |

Slice 1 only (fixed in slice 2 by step-size control, `dyn_slice2.md` §2): the ×1 Euler divergence was reproducible in kind but not in the step: an earlier run with a
slightly different solver ordering diverged at step 47,410.
- Mechanism: random full-amplitude torque on a hanging robot pumps the heel spring to about
  400 rad/s.
- First-order SHAKE's Newton then loses its starting point, and the divergence guard stops
  it before convergence.
- Before projection the residual is ≤ 1.48e-3 m, and the projection takes ≤ 5 Newton
  iterations.

### Soft equality against MuJoCo at matched `solref` (Cassie, `trajeq`, 2000 steps)

Contact, limits and friction loss are off in both.

| Integrator | ours-soft vs MuJoCo, qpos | first step > 1e-10 | first quarter | MuJoCo's own 1-ulp floor | equality residual, ours vs MuJoCo |
|---|---|---|---|---|---|
| Euler *(slice 2)* | 2.7e-5 (slice 1: 3.4e-5) | 1003 | 1.3e-13 | 1.8e-5 | 2.60e-2 m in both; Δ 9.0e-8 |
| RK4 *(slice 2)* | 2.1e-5 (slice 1: 1.9e-5) | 1009 | 2.2e-13 | 2.8e-6 | 1.68e-2 m (MuJoCo) |

The two runs are identical to about 1e-13 for ~1000 steps, then separate at the chaotic
floor. Hard mode on the same controls holds the residual at 1.0e-12 m (Euler) and 9.7e-13 m
(RK4). Its trajectory intentionally differs from soft mode's by about 20 rad, because soft
equality lets the loop open by 2.6 cm.

### Driven-then-free closed loops: energy

Each loop is driven for 1 s, then left free for 100 s. The command is `dyncore s3linkages`.

| Mechanism, integrator | hard: residual | hard: E drift, free phase | velocity baseline: residual / E drift |
|---|---|---|---|
| four-bar Euler h = 1 ms | 1.0e-12 m | decays to rest | 0.45 m / −0.98 |
| four-bar Euler h = 0.5 ms | 1.0e-12 m | decays to rest | 0.45 m / −0.97 |
| four-bar implicitfast | 1.0e-12 m | decays to rest | 0.45 m / −0.98 |
| four-bar RK4 | 1.3e-13 m | −7.9e-5 (range −8.1e-5 … +7.7e-7) | 4.8e-6 m / −3.4e-6 |
| slider-crank Euler h = 1 ms | 1.0e-12 m | decays to rest | 0.33 m / −0.98 |
| slider-crank Euler h = 0.5 ms | 1.0e-12 m | decays to rest | 0.33 m / −1.0 |
| slider-crank implicitfast | 1.0e-12 m | decays to rest | 0.33 m / −1.0 |
| slider-crank RK4 | 2.4e-13 m | −2.0e-2 | 3.9e-5 m / −1.9e-2 |

The energy drift is relative to the energy at the end of the drive, which includes the
potential energy. The harness prints that ratio, so "decays to rest" lines appear there as
values below −1. With the first-order integrators, hard mode never gains energy (maximum
0.0) and loses the kinetic energy to the step's numerical damping. The velocity-level
baseline gains up to 87× before losing it.

The slider-crank's RK4 loss (−2e-2) is the same for hard and velocity-level, so it comes
from the model, not from the constraint method. This attribution is not isolated.

### Constrained timing, target ≈ 9 µs (≤ 15 µs)

> *(slice 2)* Superseded by the same-work comparison below; kept as the slice-1 record.

Best of 7 × 4000 (Cassie) or 7 × 20,000 (four-bar), single thread.

| Case | µs | load |
|---|---|---|
| Cassie welded, constraints off | 13.8 | 26 |
| Cassie, hard (Euler, 4 loops + weld + limits) | **165.6 (FAIL)** | 26 |
| Cassie, MuJoCo-soft semantics | 37.1 | 26 |
| four-bar, Euler / implicitfast / RK4 | 3.4 / 3.9 / 3.6 | 15 |
| four-bar, Euler / implicitfast / RK4 | 4.1 / 4.2 / 6.7 | 26 |

## Same-work timing against the C API *(slice 2)*

The verifier's method: MuJoCo 4.1.0 through its C API (`verify/vtiming.c`) with sensors
disabled; inverse dynamics against `mj_kinematics + mj_comPos + mj_comVel + mj_rne`, not
`mj_inverse`. Minimum of five interleaved rounds, each best of 7–9; load 22.6–31.2.
µs, ours / MuJoCo (ratio):

| | humanoid | G1 | Cassie | gate |
|---|---|---|---|---|
| inverse dynamics, same work | 2.92 / 2.82 (1.04) | 4.75 / 6.20 (0.77) | 2.64 / 5.86 (0.45) | ≤ 1/3: FAIL |
| forward, contact-free | 7.28 / 7.47 (0.97) | 11.23 / 11.70 (0.96) | 8.06 / 10.34 (0.78) | — |
| step, contact-free | 9.24 / 9.83 (0.94) | 16.09 / 16.21 (0.99) | 11.10 / 9.98 (1.11) | — |
| constrained forward, hard (Cassie, Euler) | | | 18.4 / 13.5 (1.36) | < 1.0: FAIL |
| constrained step, hard | | | 47.9 / 16.6 (2.88) | < 1.0: FAIL |
| constrained step, MuJoCo-soft semantics | | | 24.1 / 16.6 (1.45) | — |

Contact steps (replayed MuJoCo contacts, `mj_step − mj_collision`, sensors off) are in
`docs/world/dyn_slice2.md` §3.4: humanoid 39.9 / 28.1, G1 49.3 / 36.6, Go2 88.6 / 57.9
under the MuJoCo profile. What closing each gate takes is in `dyn_slice2.md` §5.

## Timing table, unconstrained (µs)

> *(slice 2)* The table below is the slice-1 record against the Python binding with
> MuJoCo's sensors on; its `mj_inverse` column is not same-work. Superseded by the table above.

Ours against MuJoCo 4.1.0, the best of 2 runs × 7 × 20,000 calls. Each cell is ours / MuJoCo;
ABA is ours only. MuJoCo is called from Python, which adds about 0.3–0.5 µs per call. Load
was 15–19.

| Model | kinematics+com | CRBA | LᵀDL factor | com_vel | RNEA (given kin.) | inverse dynamics | ABA (given kin.) | forward | step |
|---|---|---|---|---|---|---|---|---|---|
| humanoid | 1.45 / 2.62 | 0.92 / 0.85 | 1.56 / 0.91 | 0.17 / 0.56 | **0.30** / 1.43 | 2.70 / 7.25 | 4.50 | 5.07 / 9.12 | 8.79 / 10.34 |
| G1 | 2.68 / 4.38 | 1.82 / 1.65 | 2.65 / 1.05 | 0.35 / 0.84 | **0.76** / 1.48 | 3.88 / 13.38 | 7.36 | 8.95 / 14.76 | 13.49 / 16.28 |
| Go2 | 1.01 / 2.87 | 0.46 / 0.79 | 0.36 / 0.37 | 0.10 / 0.47 | 0.23 / 1.11 | 1.85 / 6.61 | 3.29 | 3.73 / 5.84 | 4.53 / 8.12 |
| Panda | 0.76 / 3.09 | 0.17 / 0.27 | 0.12 / 0.25 | 0.06 / 0.20 | 0.18 / 1.21 | 1.18 / 5.84 | 1.59 | 2.19 / 5.04 | 2.95 / 4.88 |
| ANYmal C | 1.01 / 2.45 | 0.36 / 0.62 | 0.55 / 0.35 | 0.10 / 0.26 | 0.23 / 1.09 | 1.73 / 6.40 | 2.79 | 3.65 / 7.37 | 4.44 / 8.91 |
| Cassie | 2.31 / 4.13 | 1.54 / 1.44 | 2.25 / 1.09 | 0.18 / 0.78 | **0.61** / 1.76 | 3.66 / 12.86 | 5.40 | 8.45 / 12.66 | 11.71 / 13.06 |

The inverse-dynamics target of ≤ 1 µs at 27–35 dof can be read two ways:
- **RNEA given kinematics**, the quantity R18 §2 measured for MuJoCo (0.81 / 1.08 µs): ours
  is 0.30–0.76 µs. PASS.
- **Full inverse dynamics from `(q, q̇, q̈)`**: ours is 2.7–3.9 µs. FAIL on that reading. It is
  still about 3× faster than `mj_inverse` here, though `mj_inverse` does more work: sensors
  and the constraint stage.

Our `LᵀDL` factor is up to 2.5× slower than MuJoCo's on the larger trees.

## Quality gates (final tree)

- `cargo fmt --check`: clean.
- `cargo clippy -p forma-dyn --all-targets`: 0 warnings.
- *(slice 2)* `cargo test -p forma-dyn`, debug and release: lib 2/2, constraint_physics 3/4 (the RK4 free-floating loop momentum gate fails as reported in `DYNAMICS.md` §3.1.3), constraints 7/7, contact 14/14, geoms 4/4, suite 11/11, urdf 2/2, variational 4/4, verify_alloc 1/1, verify_conservation 4/4, verify_loader 6/6, verify_mechanisms 7/7; nothing ignored.
- slice 1 said "suite 9/10, t05 fails"; t05 was in fact `#[ignore]`d (see above).

## Reproduce

```sh
S=$SCRATCH; R=<repo>; PY="$VENV/bin/python -I $R/bench/world/dyncore/oracle.py"
bash $R/bench/world/dyncore/fetch_models.sh $S          # menagerie + MuJoCo humanoid, sha256-checked
cargo build --release -p forma-dyn --examples            # always rebuild: `cargo test` does not refresh examples
B=$R/target/release/examples/dyncore
cd $S                                                    # MuJoCo writes MUJOCO_LOG.TXT into the cwd
$PY model  menagerie/unitree_g1/g1.xml oracle/g1.model.dyno      && $B s0 menagerie/unitree_g1/g1.xml oracle/g1.model.dyno
$PY states menagerie/unitree_g1/g1.xml 1000 1 oracle/g1.states.dyno && $B s1 menagerie/unitree_g1/g1.xml oracle/g1.states.dyno
$PY traj   menagerie/unitree_g1/g1.xml 1.0 3 oracle/g1.traj_RK4.dyno RK4   # native: seed 2, no integrator && $B s2 menagerie/unitree_g1/g1.xml oracle/g1.traj_RK4.dyno
$B timing menagerie/unitree_g1/g1.xml g1; $PY timing menagerie/unitree_g1/g1.xml
$PY gear oracle/gear.dyno 2.5 62.83185307179586 10000 0.001 0.02 1 Euler 3.927 0.01
$B s3gear oracle/gear.dyno 2.5 62.83185307179586 3.927 0.01
$PY trajeq menagerie/agility_cassie/cassie.xml 1.0 4 oracle/cassie.trajeq.dyno      # RK4: append RK4
$B s3soft menagerie/agility_cassie/cassie.xml oracle/cassie.trajeq.dyno
$B s3loop menagerie/agility_cassie/cassie.xml 100000
$B s3linkages
cargo test --release -p forma-dyn; cargo test -p forma-dyn
```

The same commands cover every model: humanoid is `mujoco/model/humanoid/humanoid.xml`, and
the URDF arm is `bench/world/dyncore/models/test_arm.urdf`, which the oracle loads through
MuJoCo's URDF importer.
