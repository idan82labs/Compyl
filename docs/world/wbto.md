# Whole-body trajectory projection (`forma_world::wbto`)

`wbto::project(world, character, reference_clip, schedule, options) -> Projected` takes any
kinematic clip (planner output, retargeted motion capture, anything) and the contact schedule
it is supposed to follow, and returns the nearest motion that satisfies full rigid-body
dynamics of the character's articulated model (`idyn`):

* the six unactuated base rows balance at every internal sample (base residual ≤ `tol_base`,
  1e-3 BW and 1e-3 BW·h);
* every held contact point stays on its surface (gap ≤ 0.5 mm) without sliding (≤ 0.02 mm per
  internal sample);
* contact forces are unilateral and inside friction cones of `0.8 μ`, inscribed in the lint's
  8-sided pyramid (`μ_eff = 0.8 μ cos(π/8)`);
* every anatomical torque component is within `torque_frac` (0.8) of its limit
  (`idyn::limits`, same components as M10);
* free contact points do not penetrate the scene;
* the lint's joint angles (M9 angle model) stay within their range of motion, or within the
  reference's own angle where the reference already exceeds it (no new or worse violations).

In flight no point is held, so there is no force: the centre of mass is ballistic and the
angular momentum is conserved by construction (both follow from the base rows).

Gravity, friction and the body come from the `World` and the `Character` (any rig `idyn` can
model; Moon gravity, tilted floors, stairs, both test rigs are in the scenario set). Results
are deterministic for given inputs and options (the thread count is an option; the per-thread
assembly order is fixed by it).

## Formulation

Inverse-dynamics transcription on the lint's own internal track, after the fixed-contact-
schedule whole-body optimisations surveyed in `research/R11_motion_sota.md` §1c/§4 (Dantec et
al. 2022/2024 whole-body DDP with a given contact sequence and wrench regularisation; Falisse et
al. 2019 squared-effort plus joint-acceleration costs; Al Borno 2013 key-pose
parametrisation).

* **Variables.** The clip's key frames at the output rate (base position, base rotation and the
  relative rotation of every model body: `Keys`, 3 + 3·nb tangent dofs per key, right-
  multiplicative rotation updates) and one 3-D force per held point per internal sample.
  Torques are *not* variables: `τ = RNEA(q, v, a, f)` exactly.
* **States.** `k = ceil(120/fps)` samples per frame; Catmull–Rom base translation and the
  slerp-pyramid (Barry–Goldman) rotation interpolation of `lint::kin`, with its quadratic /
  geodesic end extrapolation; velocities and accelerations by the lint's central differences
  (`deriv1`, `deriv2`, local angular velocity from quaternion central differences). Verified
  bit-for-bit against `idyn::analyze` on the written clip (q 7e-16, v 6e-14, a 2e-11 of 596;
  `tests/wbto_traj.rs`), so the state-sampling residual of brief item (c) is zero by
  construction: what is optimised is exactly what `idyn::analyze`, the lint and the MuJoCo
  referee read back from the 24 fps keys.
* **Held set.** A point is held at a sample when it is in contact at both bounding frames (a
  subset of the lint's active set, so every force we use is one `analyze` also allows).
* **Cost** (per second of motion): `Σ(τ/τ_scale)²` (limits, or `300·m·h·share`), joint and base
  angular accelerations (1e-4) and base linear acceleration (1e-3), posture (100 rad⁻²), base
  translation (1e4 m⁻²) and rotation (400 rad⁻²), hands/head/contact points (1e3 m⁻²), a force
  regulariser (1e-2 BW⁻²) that rises over the last 60 ms of a span (smooth load transfer).
* **Constraints.** Augmented Lagrangian in least-squares form (shifted penalties
  `√ρ·max(0, g + λ/ρ)` for inequalities), normalised: forces by BW, moments by BW·h, gaps in
  mm, slip in 0.1 mm, torques by their limits, angles in degrees.
* **Solver.** Levenberg–Marquardt on the stacked residuals. Each sample's rows depend on its
  forces and on ≤ 6 neighbouring keys; the forces are eliminated per sample (Schur complement,
  dense Cholesky of 3·held rows) and the reduced key system is block-banded and solved by banded
  Cholesky — the whole clip in one solve, warm-started from the reference, no windows. Joint
  step and force step are backtracked together (the force block is damped at evaluation time).
  Multipliers are updated after every inner round; a penalty grows ×10 when its violation did
  not drop by 4×. If the solve does not converge, the least-violating iterate is returned with
  `Finding`s.
* **Derivatives.** `∂τ/∂q` and `∂τ/∂v` by forward differences of RNEA, `∂τ/∂a = M(q)` exact,
  `∂τ/∂f = −Jᵀ` analytic, point Jacobians analytic. Interpolation and differencing Jacobians are
  differenced on the same functions evaluated with an `atan2` logarithm (the `acos` of
  `to_scaled_axis` is only accurate to ~1e-8 rad, which corrupted early versions). The
  assembled gradient matches central differences of the cost to ≤ 3e-5 relative on every
  variable block (`gauss_newton_gradient_matches_finite_differences`).

## Outputs

`Projected { clip, internal, character, model, q, v, a, torques, contact_forces, report }`:
the clip at the reference rate with the schedule's spans (what to hand to the lint and to
Blender), the same motion at the internal rate, the per-sample states, generalised forces
(base residual rows and joint torques) and contact forces with provenance-carrying
`ContactForce`s. `report` holds convergence, iterations, wall time, the final violations
(base, gap, slip, cone, torque, penetration, ROM), the largest torque ratio and `Finding`s:

| code | meaning |
|---|---|
| `WBTO_CONVERGED` (pass) | all constraints within tolerance |
| `WBTO_BASE` | contacts cannot supply the motion: residual x % BW remains |
| `WBTO_TORQUE` | "left knee needs 2.3× its torque limit (…× the allowed 80 %)" |
| `WBTO_FRICTION`, `WBTO_CONTACT`, `WBTO_PENETRATION`, `WBTO_ROM` | the named constraint |
| `WBTO_STALLED` | the solver stopped making progress |

`wbto::metrics::projected_dynamics` turns a projection into an `idyn::ClipDynamics` with *its*
forces (provenance `…WBTO_FORCES`) for `idyn::labels` and the MuJoCo referee.

## Surface hook

`wbto::project_plan(world, character, &plan, &options) -> (Projected, lint Report)`: projects a
`motion::Plan` with its own schedule (including the planner's derived contact points) and lints
the written clip with M10 on. `tests/wbto_pipeline.rs` runs plan → project → lint on a short
walk and checks that the written clip, re-analysed from scratch, has the projection's states
and torques (max difference 6e-10 N·m).

What the planner should hand over: the clip, its contact spans on clip frames (including
derived points such as the ischial contact) and nothing else; spans should overlap by at least
one frame at every support transfer (a gap between spans is a flight phase for the
projection). The planner does not need to be dynamically consistent; it does need to be
*close*, because the projection is local (see limits).

## Measured

All numbers below: `world/wbto` after merging `world/main-dev` 6a69625 (lint v2
(`LINT_VERSION = 2`), idyn as of 6a69625), commit cb3a48e+ (M11 rows on), default `Options`
(`max_outer` 20, 2 threads planner / 1 thread mocap), release build, on 4 shared cores with
the 1-minute load average shown. Logs: scratch `work/wbto/logs/final_{planner,mocap}.log`.

Columns: converged · LM iterations / outer rounds · wall time per second of motion (load) ·
largest torque ratio `|τ|/limit` before → after (own forces; `analyze`'s min-norm split in
brackets) · base residual force / BW before → after (own; `analyze`) · joint change mean /
max (deg) and end-effector change mean / max (cm) against the reference · lint P/W/F before
→ after (the reference and the result both linted with the schedule's spans declared, M10 on).

### Planner clips (`tests/wbto_scenarios.rs`)

| clip | conv | it/outer | s per s (load) | torque ratio | base res. / BW | joint ° | eff. cm | lint P/W/F |
|---|---|---|---|---|---|---|---|---|
| stand_still man | yes | 6/1 | 1.3 (8.0) | 0.10 → 0.06 (0.06) | 0 → 7e-4 (2e-7) | 0.0/0.9 | 0.0/0.6 | 14/0/0 → 14/0/0 |
| flat_walk man | no | 90/20 | 31 (8.0) | 1.92 → 0.81 (1.22) | 0.137 → 4.3e-3 (3.0e-3) | 10.4/133 | 3.2/34 | 9/16/23 → 10/24/15 |
| turn_90 man | no (cone 0.4 %BW) | 40/20 | 24 (7.4) | 0.30 → 0.35 (0.35) | 0 → 5e-4 (4e-4) | 0.2/3.9 | 0.1/1.3 | 14/3/0 → 13/4/0 |
| lunar_walk man | no (cone 0.1 %BW) | 55/20 | 31 (7.8) | 0.32 → 0.32 (0.32) | 0.688 → 4.5e-4 (4e-5) | 0.4/21 | 0.3/6.6 | 8/10/11 → 10/10/6 |
| tilted_walk man | no | 109/20 | 28 (14.8) | 1.82 → 0.80 (1.21) | 0.051 → 4.0e-3 (7e-4) | 7.0/176 | 2.1/24 | 9/17/24 → 9/32/24 |
| stairs_up man | no | 86/20 | 32 (11.6) | 1.85 → 0.80 (1.01) | 1.161 → 1.6e-3 (1.7e-3) | 5.3/118 | 1.5/32 | 6/9/32 → 9/13/20 |
| sit_stand man | yes | 66/12 | 27 (18.3) | 1.73 → 0.80 (0.80) | 0.881 → 4.4e-4 (4e-5) | 0.6/30 | 0.4/12 | 6/15/16 → 9/8/10 |
| jump_down man | no | 60/20 | 27 (21.8) | 1.15 → 1.08 (1.51) | 1.067 → 0.11 (0.20) | 15.8/174 | 6.9/94 | 6/10/19 → 7/35/50 |
| stand_still rig_b | yes | 13/3 | 5.2 (18.1) | 0.13 → 0.09 (0.09) | 0 → 1e-6 (2e-7) | 0.0/1.1 | 0.0/1.0 | 14/0/0 → 14/0/0 |
| flat_walk rig_b | no | 110/20 | 33 (17.6) | 1.77 → 0.80 (0.99) | 0.140 → 4.2e-3 (3.6e-3) | 4.0/64 | 1.4/15 | 9/17/24 → 10/24/18 |
| turn_90 rig_b | no (cone) | 45/20 | 15 (14.3) | 0.36 → 0.43 (0.43) | 0.013 → 2.3e-4 (1.5e-4) | 0.3/5.5 | 0.2/2.2 | 13/3/0 → 13/3/0 |
| lunar_walk rig_b | yes | 78/13 | 19 (12.1) | 0.38 → 0.35 (0.35) | 0.378 → 5.7e-4 (4e-4) | 2.6/56 | 0.8/11 | 8/5/18 → 10/6/8 |
| tilted_walk rig_b | no | 85/20 | 19 (12.5) | 1.75 → 0.80 (0.95) | 0.083 → 1.2e-3 (9e-4) | 5.6/59 | 1.9/16 | 9/14/22 → 10/26/17 |
| stairs_up rig_b | no | 117/20 | 22 (10.2) | 1.77 → 0.80 (0.99) | 1.094 → 2.4e-3 (1.0e-3) | 5.0/55 | 1.9/31 | 7/6/32 → 9/13/18 |
| sit_stand rig_b | yes | 105/20 | 28 (11.0) | 1.53 → 0.80 (0.80) | 0.783 → 5.1e-4 (4.8e-4) | 0.9/65 | 0.4/15 | 6/14/15 → 11/8/9 |
| jump_down rig_b | no | 50/20 | 15 (13.3) | 1.32 → 1.12 (1.89) | 1.333 → 0.14 (0.20) | 18.5/179 | 7.6/108 | 6/8/23 → 6/40/73 |

Remaining lint FAILs after projection, walks/stairs: mostly `M11_JUMP` on the feet at
lift-off, which the planner's own clips carry at 2–5 m/s (reference residual, kept as the
bound; reduced to 1.5–1.9 m/s), `M5_ZMP` (centroidal judge, 7–20 cm), `M9_JOINT` (ankle
dorsiflexion already beyond the range in the reference).

### Motion capture (`tests/wbto_mocap.rs`, CMU, retargeted to the mannequin, 24 fps)

| clip | conv | it/outer | s per s (load) | torque ratio | base res. / BW | joint ° | eff. cm | lint P/W/F |
|---|---|---|---|---|---|---|---|---|
| walk 07_01 (2.5 s) | no | 77/20 | 48 (8.0) | 2.00 → 0.82 (1.05) | 1.21 → 0.013 (0.014) | 11.2/132 | 5.7/49 | 1/19/31 → 8/34/19 |
| walk 16_15 (3.0 s) | no | 120/20 | 73 (8.3) | 1.43 → 0.81 (0.93) | 0.27 → 9.9e-3 (3.2e-3) | 12.0/179 | 4.0/25 | 2/16/21 → 9/18/5 |
| walk 35_01 (2.8 s) | no | 70/20 | 40 (13.7) | 1.18 → 0.97 (1.74) | 1.53 → 0.073 (0.13) | 21.6/160 | 13.5/90 | 1/19/20 → 6/56/65 |
| turn 16_17 (4.0 s) | no | 90/20 | 53 (10.5) | 1.83 → 0.80 (0.80) | 2.26 → 2.2e-3 (4.6e-3) | 7.3/96 | 3.1/20 | 1/16/43 → 8/12/21 |
| jump 16_05 (2.25 s) | no | 70/20 | 36 (9.2) | 1.97 → 0.87 (1.25) | 3.96 → 0.078 (0.16) | 16.9/168 | 7.7/105 | 1/14/21 → 6/37/34 |
| stand 140_07 (3.0 s) | yes | 30/5 | 15 (9.8) | 0.46 → 0.34 (0.34) | 0.015 → 3e-5 (3e-7) | 1.2/23 | 1.3/4.3 | 8/6/3 → 13/2/1 |

The mocap lint counts use lint v2 with the auto-labelled spans declared, i.e. its planned
path (the 6 Hz imported-motion low-pass of v2 applies only to clips without spans).

### MuJoCo referee (`referee_wbto.py`, μ = 0.6)

Torques reproduced from the exported MJCF and our contact forces to ≤ 1.4e-14 of the largest
joint torque on all 22 clips. MuJoCo's base residual equals ours (e.g. flat_walk man 3.5e-3
BW, stand 140_07 3e-5). Base residual ≤ 1 % BW: every planner clip but the two jump_down
clips (11 %, 14 %) (sit_stand 4.4e-4 / 4.8e-4 BW after the export fix below); on mocap stand, turn and walk
16_15 (0.99 %), not walks 07_01 (1.3 %) and 35_01 (7.3 %) or the jump (7.8 %). Cone excess
against the full μ: ≤ 0.5 % BW where converged or nearly so.
`tests/wbto_mujoco.rs` gates a stand and a 0.6 m step: torque error 7e-15 / 2e-15, residual
1e-6 / 3.9e-4 BW, cone excess 1.7e-4 / 7.3e-4 BW.

### Execution (`exec_wbto_batch.py`, 10 Hz gains, criterion pelvis height within 0.25 m)

exec_spike's controller (feed-forward + PD with floating-base effective-inertia gains,
1.92 kHz, implicitfast, no root assistance) on the same clip unprojected (`<stem>_ref`, the
reference with `analyze`'s labels) and projected (the projection's own labels), then the two
fixes separately on both: `simff` (feed-forward from MuJoCo's own inverse dynamics with its
contact model at the reference state) and `idtrack` (feedback through the full floating-base
joint inertia `[(M(q)⁻¹)_jj]⁻¹` at the current state). Survivors / clips, mean time to
failure (s), per longest-flight band. Planner: 16 clips, mocap: 6. Nothing was tuned on these
clips (gains, criterion and sub-stepping are exec_spike's).

| band | clips | unprojected | projected | projected + simff | projected + idtrack | unprojected + idtrack |
|---|---|---|---|---|---|---|
| planner < 0.2 s | 14 | 2/14, 2.00 | 2/14, 2.11 | 2/14, 1.65 | 2/14, 2.32 | 2/14, 2.12 |
| planner ≥ 0.4 s (jump_down) | 2 | 0/2, 1.46 | 0/2, 1.03 | 0/2, 0.57 | 0/2, 1.64 | 0/2, 1.84 |
| mocap < 0.2 s | 4 | 0/4, 0.83 | 0/4, 1.27 | 0/4, 0.85 | 0/4, 1.50 | 0/4, 1.02 |
| mocap 0.2–0.4 s | 1 | 0/1, 0.53 | 0/1, 0.85 | 0/1, 0.78 | 0/1, 0.86 | 0/1, 0.94 |
| mocap ≥ 0.4 s | 1 | 0/1, 1.07 | 0/1, 1.00 | 0/1, 0.92 | 0/1, 1.18 | 0/1, 1.07 |

The survivors are the two 1 s stands. Projection lengthens the time to failure on the
contact-only clips (planner +6 %, mocap +53 %) and the ID tracker adds a little more, but
nothing walks to the end: with stiff soft contacts and a 10 Hz tracker, the mismatch between
the planned contact timing and what the simulator's feet do dominates (first events are
foot and ankle tracking errors of 15–30° at 0.5–2 s). `simff` makes things worse on most
clips: MuJoCo's soft-contact inverse at the reference state asks for contact forces the
current state does not produce. Rejected tracker forms (measured, all diverge within
10–130 ms): computed torque with `mj_inverse` contacts at the current state, with the
simulator's current constraint forces, or with the reference's forces and `M_jj`.



## Verification

* `tests/wbto_traj.rs`: keys reproduce the lint's track and `analyze`'s states exactly; the
  assembled gradient matches finite differences.
* `tests/wbto_mujoco.rs` + `bench/world/dynamics/referee_wbto.py`: MuJoCo (`mj_inverse`, our
  contact forces via `mj_applyFT`) reproduces the projected torques and measures its own base
  residual and the cone/unilateral excess, independently of the engine's code.
* `tests/wbto_pipeline.rs`: plan → project → lint.
* `tests/wbto_scenarios.rs`, `tests/wbto_mocap.rs` (ignored, diagnostic): the tables above.
* `bench/world/dynamics/exec_wbto.py`, `exec_wbto_batch.py`: execution in MuJoCo.

## Limits

* **Convergence.** 5 of 16 planner clips and 1 of 6 mocap clips meet every tolerance within
  20 outer rounds. The others end at their least-violating iterate, reported as
  `WBTO_*` findings: turn_90 and lunar_walk man are within 0.1–0.4 % BW of the *shrunk*
  cone (inside the real one); walks and stairs keep a base residual of 0.12–0.43 % BW (below
  the referee's 1 % gate, above our 0.1 %), together with cone and torque slack of the same
  order. Before the M11 rows were added, flat_walk man converged in 54 iterations — but
  its written clip failed lint v2 M11 78 times (one-key pops of 10–24° on feet, toes and
  arms; hand steps of several m/s). With the rows it does not converge and fails 15 lint
  checks instead of 23 (the reference's). The trade was taken deliberately; the solver
  (fixed-ρ growth ×10, LM on a non-smooth shifted penalty) is the next thing to improve.
* **Flight and jumps.** Ballistic phases are exact by construction, but jump_down (both rigs)
  and mocap jump 16_05 / walk 35_01 end at 7–14 % BW residual: the reference's take-off and
  landing need contact forces far outside the cones over the given spans, and the
  projection is local (it starts from the reference and moves keys by tens of degrees, not
  a different take-off). It needs either a planner that hands over a dynamically plausible
  take-off (impulse, timing) or a global stage (centroidal / SRB first, as in R11 §4).
* **Large joint changes on helpers.** Neck, toes and hands (helper masses of grams with
  armature) absorb up to 130–180° of change at a few keys, because their posture cost is
  the only thing holding them while the constraint penalties grow. The mean joint change
  (0.2–12°) is the honest number; the maxima are those helpers.
* **Two judges disagree with ours, by construction.** `analyze` splits contact forces by
  min-norm NNLS, so its M10 reads 0.95–1.22 where our own forces keep every torque at 0.80;
  lint M5/M6/M7 are centroidal checks with their own contact model. Both are secondary to
  the MuJoCo referee, which reproduces our torques to 1e-14.
* **M11 on the planner's feet.** The planner's clips carry 2–5 m/s foot velocity steps at
  lift-off (lint v2 `M11_JUMP`, not exempt there). The projection never makes them worse
  and reduces them to ~1.5–1.9 m/s, but does not invent a new lift-off.
* **Cost.** 15–73 s of compute per second of motion at load 8–22 on 4 shared cores
  (1–5 s/s for stands). The Jacobians are finite differences of RNEA and of the
  interpolation; analytic RNEA derivatives and fewer outer rounds are the obvious gains.
* **Execution.** Projection alone does not make clips executable by exec_spike's tracker;
  see above.
* **Export of derived points.** Projections whose schedule adds points (the planner's
  ischial contact) now return a model that carries them, so the MJCF has a site for every
  point that holds force (before, the seat force had no site and MuJoCo's sit_stand
  residual read 0.95–0.99 BW; now 4.4e-4 / 4.8e-4 BW, equal to ours; execution numbers
  unchanged).
* **MuJoCo warning.** On every exported mannequin model MuJoCo warns "inertia matrix too
  close to singular … DOF 58/59" at t = 0: that is RightToes, a 70 mg helper (inertia
  3e-8 kg·m², armature 2e-4). The referee's torques are unaffected (agreement 1e-14).

