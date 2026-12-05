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
