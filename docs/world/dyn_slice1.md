# `forma-dyn`, slice 1 (S0–S3)

Track `dyn` of `DYNAMICS.md`. This slice delivers the tree dynamics, matched to MuJoCo; actuators;
and position-level holonomic constraints (loops, welds, couplings, limits). It does not do
collision or contact, and it is not wired into `forma-world`. Every measured number is in
`bench/world/dyncore/RESULTS.md`; this file summarises them and records the decisions behind
them.

Crate: `crates/forma-dyn`.
- Pure Rust, f64, `#![forbid(unsafe_code)]`. The only dependency is `libm`, a pure-Rust
  implementation of the transcendental functions, chosen so results are identical on every
  platform.
- Deterministic: stepping allocates nothing.
- Every workspace array is sized once by `Data::new`.

## 1. Conventions

The conventions follow MuJoCo's, so every array can be compared against `mjData` index by
index.

- **Quaternions** are `[w, x, y, z]`, unit and Hamilton product. A body's `xquat` maps body
  axes to world axes.
- **Coordinates**: `qpos` (size `nq`) and `qvel` (size `nv`). Each joint type lays them out as
  follows.

  | Joint | `qpos` | `qvel` |
  |---|---|---|
  | free | `[x y z  qw qx qy qz]` (7) | `[v_world(3); ω_local(3)]` (6) |
  | ball | `[qw qx qy qz]` (4) | `ω_local` (3) |
  | hinge | 1 | 1 |
  | slide | 1 | 1 |

  A free joint's linear velocity is in world axes. Its angular velocity is in the body frame.
  `integrate_pos` integrates quaternions with the exponential map.
- **Spatial algebra** uses MuJoCo's *com-based* convention, not Featherstone's per-body
  frames. Every motion vector is `[ω; v]`, expressed in world axes at the subtree centre of
  mass of the tree root (`subtree_com[root]`):
  - `cdof`: the motion subspace of each degree of freedom;
  - `cvel`: body velocities;
  - `cinert`: inertias, 10 numbers `[Ixx Iyy Izz Ixy Ixz Iyz; m·c(3); m]` about that point.

  Force vectors are `[τ; f]` at the same point. The cross operators are `cross_motion` and
  `cross_force` in `spatial.rs`.
- **Mass matrix**: sparse rows in tree order (`Model::m_rowadr`, the `dof_parent` chain), stored
  as `Data::qm`. It is factorised in place as `M = LᵀDL` (`Data::qld`, with `D⁻¹` in
  `qld_diaginv`), exactly as MuJoCo's `mj_factorM` does. This is Featherstone's sparse "LTDL"
  (2008, §6.3).
- **Forces**:

  | Field | Meaning |
  |---|---|
  | `qfrc_bias` | `c(q, q̇)`: Coriolis, centrifugal and gravity |
  | `qfrc_passive` | springs and damping |
  | `qfrc_actuator` | actuator forces |
  | `qfrc_applied` | user forces |
  | `xfrc_applied` | user Cartesian wrenches `[f; τ]` at a body's centre of mass, world axes |
  | `qfrc_constraint` | constraint forces `Jᵀλ` |
- **Units**: SI throughout. Angles are radians internally. The MJCF loader honours
  `compiler angle="degree"`.

## 2. Loaders

### MJCF (`mjcf::load_file`, `mjcf::load_str`)

Elements the loader does not support fail with `DynError::Unsupported`, naming the file, the
line and the element. Elements that are parsed but not simulated in this slice are listed in
`Model::ignored`. The exact list is the module doc of `src/mjcf.rs`; it is summarised below.

- **Supported**:
  - `<include>`;
  - `<compiler>`: angle, eulerseq, autolimits, inertiafromgeom, inertiagrouprange,
    boundmass/boundinertia, settotalmass;
  - `<option>`: timestep, gravity, the three integrators, `<flag>` disables;
  - nested `<default>` classes with `childclass`;
  - `<body>` and `<frame>`, with every orientation form (quat, axisangle, euler, xyaxes,
    zaxis);
  - `<inertial>` with `diaginertia` or `fullinertia`;
  - `<joint>`: free, ball, slide or hinge, several per body; `<freejoint>`;
  - `<geom>`: primitive shapes supply inertia when a body has none; geoms are kept as opaque
    handles;
  - `<site>`;
  - `<tendon><fixed>`;
  - `<actuator>`: `general` (gain fixed/affine, bias none/affine, dyn
    none/integrator/filter/filterexact), `motor`, `position` (kp, kv, dampratio, timeconst,
    inheritrange), `velocity`, `intvelocity`, `damper`, on joints or fixed tendons;
  - `<equality>`: `connect`, `weld`, `joint` (polynomial);
  - `<keyframe>`.
- **Parsed but ignored**, so they appear in `Model::ignored`:
  - `<contact>`, `<sensor>`, `<visual>`, `<statistic>`, `<size>`, `<asset>`;
  - the contact-solver options `cone` and `impratio`;
  - dof `frictionloss`: recorded, not simulated.
- **Fails loudly**:
  - mesh-derived inertia;
  - spatial tendons, muscles, adhesion;
  - PID, DC-motor and orientation actuators;
  - site, body and slider-crank transmissions; ball-joint transmissions;
  - mocap bodies;
  - `replicate`, `composite`, `flexcomp`, `attach`, plugins;
  - fluid forces (`density`, `viscosity`, `wind` ≠ 0); tendon equalities;
  - any unknown attribute on a supported element;
  - non-default values of dynamics attributes this slice does not implement: polynomial
    springs or dampers, actuator armature or damping, actuator gravity compensation,
    `alignfree`, shell inertia.

  Cylinders are supported for inertia; their collision behaviour is for S4.
- **Not exercised by any gate model**: the `fromto` forms of every primitive (only capsules
  are exercised), and ellipsoid inertia.

### URDF (`urdf::load_file`, `urdf::load_str`, `urdf::to_mjcf`)

URDF is translated to MJCF using the conventions of MuJoCo's own URDF importer, then compiled
by the MJCF path, so both formats share one compiler.
- **Root**: the root link is fixed to the world.
- **Fixed joints**: their links are fused into the parent (mass, centre of mass and full
  inertia merged). A link fused into the world disappears.
- **Orientation**: `rpy` is applied as `Rz·Ry·Rx`. Inertia is rotated into the body frame and
  written as `fullinertia`.
- **Joints**: revolute, continuous, prismatic and floating. `damping` and `friction` map to
  `damping` and `frictionloss`. Limits come from `<limit>`.
- **Fails loudly**: planar joints, `<mimic>`, a moving link without `<inertial>`, multiple
  roots, cycles, and unknown elements.
- **Ignored**: `<visual>`, `<collision>`, `<material>`, `<transmission>`, `<gazebo>`.
- **Unverified**: child order when several fixed links are fused into one body. MuJoCo's
  importer and ours may number the remaining bodies differently. Masses and inertias are
  unaffected; body indices may not match.

## 3. Algorithms and sources

| Stage | Function | Algorithm | Source |
|---|---|---|---|
| position | `smooth::kinematics`, `com_pos` | forward kinematics, com-based `cinert`/`cdof` | Featherstone, *Rigid Body Dynamics Algorithms* (2008) ch. 4; MuJoCo `engine_core_smooth.c` |
| mass | `smooth::crb` | composite rigid body | Featherstone §6.2 |
| factor | `smooth::factor_ldl`, `solve_ldl` | sparse `LᵀDL` in tree order, no fill-in | Featherstone §6.3 |
| velocity | `smooth::com_vel` | `cvel`, `cdof_dot` | MuJoCo `mj_comVel` |
| bias, inverse | `smooth::rne`, `smooth::inverse` | recursive Newton–Euler | Featherstone §5.3 |
| forward | `forward::forward` (CRBA + `LᵀDL`) and `aba::aba` | composite rigid body, and articulated-body as an independent check | Featherstone §7.3 |
| passive | `smooth::passive` | springs to `qpos_spring`, damping; armature added to `M` | MuJoCo `mj_passive` |
| actuators | `forward::fwd_actuation` | gain/bias/dyn with MuJoCo's semantics | MuJoCo `mj_fwdActuation` |
| integrators | `forward::euler`, `implicit_fast`, `rk4` | semi-implicit Euler, implicit in damping (`eulerdamp`); velocity-implicit in damping and actuator `∂f/∂q̇`, with MuJoCo's gyroscopic term; RK4 with MuJoCo's stage layout | MuJoCo `engine_forward.c` |
| constraints | `constraint::fwd_constraint`, `post_step` | see below | below |

**Constraints** (`ConstraintMode::Hard`, the default):

1. **Acceleration-level KKT solve inside the dynamics.** The tree factor solves
   `Y = M⁻¹Jᵀ`. Then `A = J Y`, `A λ = −J̇q̇ − J q̈₀`, `q̈ = q̈₀ + Y λ`, and the constraint
   force reported is `qfrc_constraint = Jᵀλ`.
   - This is the range-space or Schur-complement form of the KKT system: Featherstone 2008
     §8.1–8.3.
   - Redundant rows (for example a planar loop closed by a 3-D point constraint) are solved by
     proximal iterations `(A+μI)λₖ₊₁ = b + μλₖ`, with `μ = 1e-9·max diag A`, stopped on the
     residual: Carpentier, Budhiraja and Mansard, "Proximal and sparse resolution of
     constrained dynamic equations", RSS 2021.
   - Joint and tendon limits are unilateral rows, solved by an active set. It starts from
     the rows that the unconstrained motion would violate, then adds or drops one row per
     pass.
2. **Position projection after every step.** Newton iterations on `g(q) = 0` in the mass
   metric, `Δq = −M⁻¹Jᵀ(JM⁻¹Jᵀ)⁻¹g`, run to `projection_tol = 1e-12`. Sources: Ascher, Chin,
   Petzold and Reich, *Mech. Struct. Mach.* 1995; Hairer, Lubich and Wanner, *Geometric
   Numerical Integration*, §IV.4; Cline and Pai, ICRA 2003.
3. **Velocity projection.** `q̇ ← q̇ − M⁻¹Jᵀ(JM⁻¹Jᵀ)⁻¹Jq̇` at the projected position. A limit
   row is included only where the joint sits on its bound and moves outward, which makes the
   stop inelastic.
4. **First-order integrators (Euler, implicitfast).** Before step 2, a SHAKE-type correction
   moves the step along the start-of-step constraint-force direction. It solves
   `g(q_{n+1} + M⁻¹J(q_n)ᵀμ) = g(q_n)` by Newton with the non-symmetric `J(q_k)M⁻¹J(q_n)ᵀ`,
   using an LU with partial pivoting plus proximal iterations. The velocity receives
   `Δq/h`. Source: Hairer, Lubich and Wanner §VII.1 (SHAKE/RATTLE).
   - Without this correction, the projection of step 2 removes position drift but not the
     energy the explicit step put into the loop. With it, closed loops do not gain energy.
   - The target `g(q_n)`, rather than 0, leaves an initial violation to the plain projection,
     so it does not turn into velocity.
5. **Speculative limit rows** (first-order integrators). A limit row is built at velocity
   level, `b = −(dist/h + Jv)/h − J a₀`, for every joint the solved step would carry across its
   bound, and the solve repeats (at most 4 passes). Without them, a joint driven hard into
   its stop penetrates by up to 0.065 rad per step on Cassie and is pulled back by the
   projection without a matching velocity change.

No Baumgarte feedback is used anywhere. Drift is bounded by the projection tolerance
(1e-12), not by time.

**Couplings.** `Coupling` is a scalar law `g = (q_a − q_a⁰) − f(q_b − q_b⁰)`, with `f`
analytic in value, slope and curvature:
- `Gear(ratio)`, `Rack(radius)`, `Screw(lead)`, `Belt(r1, r2)`, `Linear(k, c)`;
- `Polynomial` (MuJoCo's joint equality);
- `Cam(CamTable)`: a periodic C² cubic spline through the lift table;
- `Geneva(n)`: the exact piecewise drive law, with dwell.

Loop closures are `Constraint::connect` (3 rows), `hinge` (5 rows) and `weld` (6 rows).

**`ConstraintMode::MujocoSoft`** reproduces MuJoCo's soft equality model:
- impedance from `solref`/`solimp`, regulariser from `invweight0`, `refsafe` clamp;
- no projection; limits are not enforced.

It exists only so the two can be compared at matched `solref`. Hard mode differs from it
intentionally: soft equality leaves a steady residual of centimetres on Cassie (2.6e-2 m,
matching MuJoCo's own to 1e-7) and 0.1 rad of gear phase. Hard mode holds both at 1e-12.

## 4. Gates

Machine: 4 shared cores with five other workers. Load average 13–27 throughout, recorded next
to every timing. The S0–S2 comparisons use 1,000 seeded random states per model; the
trajectories use seeded controls with collision disabled in the reference.
- **Gate models (6)**: MuJoCo `humanoid.xml`, Unitree G1, Unitree Go2, Franka Panda, ANYmal C
  and Agility Cassie (ball joints and four loops).
- **Held-out models (5)**, never used for tuning: Unitree H1, Boston Dynamics Spot, KUKA
  iiwa14, UR5e and the Shadow hand.
- **URDF**: a hand-written 4-dof arm, `test_arm.urdf`.

### S0: mass, inertia, centre of mass and axes ≤ 1e-12

PASS on all 12 models. The worst value is per-body inertia, 1.1e-14 relative (Panda). Total and
per-body mass, centre of mass, joint axes and frame orientations are ≤ 4.4e-16.

### S1: M, bias, qacc ≤ 1e-12 (relative ∞-norm); ABA∘RNEA ≤ 1e-12

| Model | M | bias | qacc | ABA∘RNEA | MuJoCo's own round trip | Result |
|---|---|---|---|---|---|---|
| humanoid | 3.9e-16 | 8.7e-16 | 5.6e-14 | 4.1e-13 | 3.3e-13 | PASS |
| G1 | 1.7e-16 | 5.2e-16 | 1.9e-14 | 2.0e-13 | 5.0e-13 | PASS |
| Go2 | 1.4e-16 | 5.7e-16 | 1.4e-15 | 6.3e-14 | 3.7e-13 | PASS |
| Panda | 2.7e-15 | 2.1e-15 | 5.5e-15 | 3.6e-14 | 8.2e-14 | PASS |
| ANYmal C | 1.4e-16 | 5.2e-16 | 2.9e-14 | 2.3e-13 | 9.3e-13 | PASS |
| Cassie | 1.0e-16 | 3.7e-16 | **1.01e-12** | **1.47e-10** | 1.59e-10 | FAIL |
| *held-out* H1 | 1.6e-16 | 5.6e-16 | 3.2e-15 | 4.7e-14 | 2.4e-13 | PASS |
| *held-out* Spot | 3.5e-17 | 4.6e-16 | 6.8e-15 | 1.1e-13 | 1.2e-11 | PASS |
| *held-out* iiwa14 | 2.0e-15 | 1.8e-15 | 1.6e-13 | **2.1e-12** | 1.8e-9 | FAIL |
| *held-out* UR5e | 2.0e-15 | 3.0e-15 | 3.9e-15 | 6.2e-14 | 1.3e-13 | PASS |
| *held-out* Shadow | 1.0e-15 | 1.1e-15 | 9.9e-15 | 2.5e-13 | 7.1e-13 | PASS |
| URDF test arm | 1.6e-15 | 7.4e-15 | 4.0e-14 | **1.1e-12** | 1.0e-13 | FAIL |

The failures are conditioning, not formula errors:
- M and bias agree to ≤ 2.7e-15 everywhere.
- Cassie's `cond(M) ≈ 9e6` (light heel springs on heavy legs), so an ulp-level difference in
  M becomes ~1e-12 in `M⁻¹`. MuJoCo's own ABA∘RNEA round trip on the same states is 1.6e-10,
  worse than ours.
- Against an exact (rational-residual-refined) solve with MuJoCo's M, MuJoCo's qacc is
  1.8e-15 and ours is 1.0e-12, including when our `LᵀDL` is fed MuJoCo's force vector. That
  points at the ulp differences between our M and MuJoCo's, amplified by `cond(M)`, rather
  than at the force terms. Whether our factorisation itself loses more than MuJoCo's on such
  matrices was not isolated, because the test feeds our own M.
- iiwa14 is similar: ours 2.1e-12, MuJoCo's own 1.8e-9.
- The test arm misses by 10 %.

A relative gate of `≤ 1e-12·cond(M)` would be the honest criterion. The gate is reported
as-is, not changed.

### S2: trajectories ≤ 1e-10 over 1 s; suite tests 1–9 and 30

MuJoCo's own sensitivity floor is measured by perturbing `qvel0` by one ulp in MuJoCo itself
and recording the 1 s divergence.
- **PASS** (all integrators: native, Euler, implicitfast, RK4): humanoid, Go2, ANYmal C, the
  test arm, Shadow. Errors are 1e-15 to 1.4e-11.
- **PASS for some integrators**:
  - Panda: native and implicitfast;
  - Spot: native and implicitfast;
  - UR5e: native, implicitfast and RK4;
  - iiwa14: native and implicitfast.
- **FAIL, chaotic**: each failing run is at about MuJoCo's own floor, so MuJoCo cannot
  reproduce itself to 1e-10 either.

  | Model / integrator | ours | MuJoCo 1-ulp floor |
  |---|---|---|
  | G1 native / Euler / RK4 | 4.2e-5 / 4.2e-8 / 3.1e-9 | 2.0e-5 / 9.8e-9 / 2.6e-9 |
  | Cassie native / Euler / RK4 | 6.6e-7 / 6.5e-8 / 5.7e-9 | 1.2e-7 / 3.2e-8 / 1.8e-8 |
  | H1 native / Euler / RK4 | 4.3e-4 / 7.0e-4 / 1.6e-7 | 5.3e-4 / 1.6e-4 / 5.9e-7 |
  | Panda Euler / RK4 | 9.3e-3 / 6.9e-4 | 5.1e-3 / 1.9e-3 |
  | Spot Euler / RK4 | 2.0 / 3.7 | 1.6 / 3.0 |
  | UR5e Euler | 5.7e-2 | 4.3e-2 |
- **Invalid references**: G1 implicitfast and iiwa14 Euler/RK4. MuJoCo itself warns and
  resets (the state blows up under the seeded control). Ours diverges too.

| Suite test (R18 §3) | Measured | Gate | |
|---|---|---|---|
| 1 free fall | 7.8e-15 | 1e-12 | PASS |
| 2 projectile | 2.5e-14 | 1e-9 | PASS |
| 3 large-angle pendulum | period (RK4) 4.9e-13; energy (Euler) 2.1e-7 | 1e-9; 1e-5 | PASS |
| 4 chain energy | RK4 2.1e-11 (Euler 1.2e-3, reported) | 1e-8 | PASS |
| 5 free-floating momentum, \|Δp\|/\|p\| and \|ΔL\|/\|L\| | torque-free 6.3e-15 / 2.3e-14; with internal torques, RK4 h = 0.1 ms: **1.9e-11** / 6.5e-11 | 1e-12 / 1e-9 | **FAIL** |
| 6 torque-free top | 1.2e-12 | 1e-8 | PASS |
| 7 intermediate axis | ‖L‖ 2.5e-14, flip period 1.1e-12 | 1e-9; 1e-4 | PASS |
| 8 heavy top | 1.2e-8 | 1e-4 | PASS |
| 9 oscillators | 4.8e-11 / 5.9e-10 | 1e-6 | PASS |
| 30 round trip | 2.8e-13 | 1e-12 | PASS |

Test 5 with internal torques is a truncation error, not a conservation bug.
- The linear-momentum error falls at 4th order with the step: 2.1e-8 at 1 ms, 1.9e-11 at
  0.1 ms (the gated step), 5.4e-14 at 25 µs.
- RK4 conserves linear momentum only to its truncation error, because internal torques
  enter through the configuration-dependent `M⁻¹`.
- It would pass with a momentum-conserving (variational) integrator or `h ≤ 25 µs`. The test
  keeps the R18 gate.
- **Correction (2026-12-06, after the independent verification):** the sentence here said
  `cargo test -p forma-dyn` "is red on this one test". It was not: the test carried
  `#[ignore = "measured …"]`, so the suite reported it as ignored. Slice 2 runs t05 with the
  variational integrator (3.2e-14, pass) and keeps the RK4 order check as `t05b`; nothing is
  ignored.

### S3: holonomic constraints

| Gate | Measured | |
|---|---|---|
| tests 26–29 (four-bar / slider-crank under load against closed form; gear, rack, belt; cam follower; Hooke joint) | residual 1.0e-12; accelerations vs closed form ≤ 4.7e-16; 100-rev phase 6.4e-12; lift 1.8e-13; Hooke 5.0e-13 / 4.3e-14 | PASS |
| loop residual ≤ 1e-10 m over 10⁵ steps (Cassie, pelvis welded, 4 loops) | RK4 ×1, Euler ×0.3, RK4 ×0.3: 1.0e-12; **Euler ×1: diverges at step 4.0e4–4.7e4** | **FAIL (1 of 4)** |
| gear phase ≤ 1e-9 rad after 10⁴ rev (h = 1 ms, 10⁶ steps, loaded and damped) | ours **5.5e-10**; velocity-level 4.4e-9; acceleration only 1.5e-6; MuJoCo equality 1.0e-1 | PASS |
| soft equality vs MuJoCo at matched `solref` | gear: Δphase 9.1e-13; Cassie: identical for ~1000 steps (first quarter 1.6e-13), then chaotic: 3.4e-5 vs MuJoCo's own floor 1.8e-5 | gear PASS, Cassie at floor |
| driven-then-free closed loop energy (1 s drive, 100 s free) | RK4: four-bar −7.9e-5, slider-crank −2.0e-2 (velocity-level baseline −3.4e-6 / −1.9e-2); Euler and implicitfast: the free motion decays to rest | reported |
| constrained step timing vs ≈ 9 µs (≤ 15 µs target) | Cassie, pelvis welded: hard Euler 166 µs; soft 37 µs; constraints off 13.8 µs (load 26) | **FAIL** |

The Cassie Euler ×1 divergence:
- The welded robot hangs in the air, and full-amplitude random control pumps the heel spring
  to about 400 rad/s.
- At h = 0.5 ms, `ωh ≈ 0.2`. The step is stable for the linearised system, so linear
  stiffness is not the cause: the constrained `ω_max` is 271 rad/s.
- The failure is nonlinear: SHAKE's Newton loses its starting point, and the guard stops it
  before convergence.
- RK4 at the same control amplitude and Euler at 0.3× stay at 1e-12 for all 10⁵ steps.
- What would close it:
  - a step-size controller or substepping on the SHAKE residual;
  - or a symplectic RATTLE step for this case.

The velocity-level baseline drifts by 0.76 m on the same run.

### Determinism

`tests/constraints.rs::determinism_hash` runs two sets of constrained runs:
- the driven four-bar under Euler, RK4 and implicitfast;
- a Hooke joint under RK4.

Each run is 2000 steps. It hashes the state bytes (FNV-1a) and compares against a recorded
constant, `0xe658_3ca3_fb33_548a`. The same test runs under both `cargo test` and
`cargo test --release`, so it checks debug against release as well as run against run.
- Nothing in the crate is multi-threaded.
- Transcendental functions come from `libm`, not the platform's maths library.
- No fused multiply-add is introduced by hand.

Bitwise equality across CPU architectures is plausible but not verified.

## 5. Timing

All timings are µs, release, one thread, best of 2 runs × 7 × 20,000 calls. MuJoCo 4.1.0 is
called from Python, which adds about 0.3–0.5 µs per call, so its short kernels are inflated.
Load averages were 15–19 during these runs (`RESULTS.md` has every kernel).

| Model (nv) | inverse dynamics, ours / MuJoCo `mj_inverse` | RNEA given kinematics | `LᵀDL` factor | forward | step |
|---|---|---|---|---|---|
| humanoid (27) | 2.70 / 7.25 | 0.30 / 1.43 | 1.56 / 0.91 | 5.07 / 9.12 | 8.79 / 10.34 |
| G1 (35) | 3.88 / 13.38 | 0.76 / 1.48 | 2.65 / 1.05 | 8.95 / 14.76 | 13.49 / 16.28 |
| Go2 (18) | 1.85 / 6.61 | 0.23 / 1.11 | 0.36 / 0.37 | 3.73 / 5.84 | 4.53 / 8.12 |
| Panda (9) | 1.18 / 5.84 | 0.18 / 1.21 | 0.12 / 0.25 | 2.19 / 5.04 | 2.95 / 4.88 |
| ANYmal C (18) | 1.73 / 6.40 | 0.23 / 1.09 | 0.55 / 0.35 | 3.65 / 7.37 | 4.44 / 8.91 |
| Cassie (32) | 3.66 / 12.86 | 0.61 / 1.76 | 2.25 / 1.09 | 8.45 / 12.66 | 11.71 / 13.06 |

**Inverse dynamics.** The target is ≤ 1 µs at 27–35 dof. The figure behind it (R18 §2:
MuJoCo `mj_rne` 0.81 µs on the humanoid, 1.08 µs on G1) is RNEA *given kinematics*. Both
readings are reported:
- **RNEA given kinematics**: ours is 0.30 µs (humanoid, 27 dof), 0.61 µs (Cassie, 32) and
  0.76 µs (G1, 35). This meets the target.
- **Full inverse dynamics from `(q, q̇, q̈)`**: ours is 2.7–3.9 µs, against MuJoCo's
  `mj_inverse` at 7.3–13.4 µs on the same load. This does not meet a 1 µs reading of the
  target. The extra time is kinematics plus `com_pos` (1.5–2.7 µs), which builds MuJoCo's
  com-based `cinert` and `cdof`.
- What would close the full reading: a local-frame RNEA path that skips the com-based
  set-up, plus fixed-size SIMD for the 6×6 operations. Code generation is the route
  Pinocchio reports, giving ÷3 to ÷8.

**Factor.** Our `LᵀDL` is up to 2.5× slower than MuJoCo's on the larger trees (G1, Cassie, humanoid). It indexes through `m_rowadr`, where
MuJoCo uses a precomputed sparse layout. This is fixable.

**Constrained.** A four-bar step takes 3.4–3.9 µs (Euler, implicitfast, RK4) at load 15, and
4.1 / 4.2 / 6.7 µs at load 26. Cassie, hard Euler, takes 166 µs at load 26 (176 µs at load
25 in an earlier run). The time goes to:
- forward ≈ 35–42 µs, inflated by load;
- `fwd_constraint` ≈ 28 µs;
- SHAKE plus projections ≈ 45–50 µs;
- the active-set passes.

These are dense `nr × nr` solves with `nr ≈ 34` rebuilt every Newton iteration. What would
close it:
- the published approach (≈ 9 µs): constrained ABA or a sparse KKT with the loop rows'
  sparsity;
- reusing `Y` between projection iterations;
- skipping the SHAKE correction when `|g(q_{n+1}) − g(q_n)|` is already below tolerance.

## 6. Interfaces for the next slices

- **S4–S5 collision and contact (`dyn-contact`).**
  - The constraint layer already has the right shape for contact:
    - rows are `Row { src: RowSrc, pos, jdotv, unilateral, scale }`;
    - `ConWork` holds `J`, `Y = M⁻¹Jᵀ`, `A`, `b` and `λ`;
    - `fwd_constraint` is the single place where constraint forces enter `qacc`.
  - A contact adapter should:
    - produce contact frames as MuJoCo makes them, from the geometry crate behind
      `Model::geoms`, whose geoms are opaque handles with `body`, `gtype`, `size`, `pos`,
      `quat`, `contype`, `conaffinity` and `mesh`;
    - append friction-cone rows under a new `RowSrc::Contact` variant;
    - hand the combined system to a convex solver (SAP-style) in place of `solve_rows`.
  - The position projection must then skip contact rows, which are velocity-level.
  - `Disable::contact` and the ignored `<contact>` entries are already recorded for it.
- **S6 batching.**
  - `Model` is immutable and `Send + Sync`. `Data` owns every buffer, so N environments are
    N `Data` values: threads come for free.
  - SIMD lanes need a structure-of-arrays `DataN` that mirrors `Data`. The kernels are
    written over slices and fixed-size arrays without allocation, so they can be made
    generic over a lane type.
  - The determinism hash test is the template for the 1-vs-4-thread bitwise check.
- **S8 derivatives.**
  - Every kernel is a plain `fn(&Model, &mut Data)` with no hidden state, so finite
    differences on cloned `Data` work today.
  - Analytic RNEA/ABA derivatives (Carpentier and Mansard, RSS 2018) slot in beside
    `smooth::rne`.
  - The hard-constraint step is piecewise smooth: the active set changes. Derivatives must
    hold the active set fixed and report it.
- **Moving `forma-world` onto this crate.** This slice does not wire it. `wbto` and
  `assembly` are not on this branch.
  1. `idyn` (`crates/forma-world/src/idyn`) has its own floating-base model and RNEA. It
     should export MJCF through its existing `mjcf::export`, load it with
     `forma_dyn::mjcf::load_str`, and call `smooth::inverse`. Its referee in
     `bench/world/dynamics/` then becomes a cross-check of two of our own paths plus MuJoCo.
  2. `wbto` (whole-body trajectory optimisation) should use `smooth::inverse` for torques
     and finite differences on `Data` until S8.
  3. Mates and couplings from `docs/world/ASSEMBLIES.md` (mechanisms) map one-to-one:

     | ASSEMBLIES.md | `forma-dyn` |
     |---|---|
     | revolute mate that closes a loop | `Constraint::hinge` |
     | spherical mate | `Constraint::connect` |
     | rigid mate | `Constraint::weld` |
     | tree mates | joints |
     | `gear`, `rack`, `screw`, `belt`, `linear`, `cam`, `geneva` | `Coupling::*`, via `Constraint::coupling` |

     The assembly solve itself is `post_step`'s position projection, without dynamics.
  4. `sim`, on Rapier, keeps collision and contact until S5 passes. Then the articulated
     paths move, and Rapier retreats to collision detection as `DYNAMICS.md` §5 says.

  Recommended order: idyn → assembly kinematics (projection only) → mechanism dynamics → wbto →
  S4/S5 → sim.

## 7. Known gaps

- S1:
  - Cassie qacc 1.01e-12 and ABA∘RNEA 1.5e-10;
  - iiwa14 ABA∘RNEA 2.1e-12;
  - the test arm 1.1e-12.

  All are conditioning (see §4).
- S2: chaotic models exceed 1e-10 at MuJoCo's own sensitivity floor.
- Suite test 5 (torqued) fails with RK4 at 1 ms: a 4th-order truncation error. (The test was `#[ignore]`d in this slice; see the correction under §4, S2. Fixed in slice 2.)
- S3:
  - Cassie hard Euler at full control amplitude diverges after ~20–24 s;
  - Euler and implicitfast closed loops lose their kinetic energy after the drive stops; the
    four-bar comes to rest within 100 s at both h and h/2. This is attributed to the
    first-order SHAKE correction plus the velocity projection, which acts like numerical
    damping; the attribution is not isolated by a separate experiment. RK4 or a RATTLE
    variant is needed for energy studies.
- Timing:
  - full inverse dynamics from `(q, q̇, q̈)` 2.7–3.9 µs against ≤ 1 µs (RNEA given
    kinematics, the quantity R18 measured, is 0.30–0.76 µs);
  - constrained Cassie 166 µs against ≈ 9 µs.
- Tendon limits do not get speculative rows; only joint limits do. Frictionloss is recorded
  but not simulated. There is no contact.
- URDF: fused-body child order is unverified against MuJoCo's importer. `<mimic>` fails
  loudly; it should become a `Coupling::Linear`.
