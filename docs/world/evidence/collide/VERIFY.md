# forma-collide: independent verification (red team) of head 2ff12a2

Harness: `bench/world/collide/verify/` (standalone crate, own referees, nothing shared with the
track's harness); reproduce with `run_verify.sh VENV SCRATCH`. Oracle MuJoCo 4.1.0. Defects are
filed as **9 failing tests** (`cargo test --release` in that directory; all fail at 2ff12a2).

## Report

| # | Claim | Reproduced | Independent | Verdict |
|---|---|---|---|---|
| 1 | pair sets | 11 models, 200/200 | 300/300 own scenes (24,527 pairs) | **holds** if the caller passes `filterparent`; from the model alone 63/104 scenes differ; `contact`/`constraint` disable flags ignored |
| 2 | closed forms | ≤1.3e-15; miss 3.3e-12 | 40-digit referee, 13 types × 1000, 6 regimes: ≤1e-12×size | **holds** for analytic colliders; the miss is **conditioning** |
| 3 | bit-identical | yes (12 types, not 13) | 12 × 1000 near feature switches: 0 differences | **holds** |
| 4 | certificate ≤2e-9; MuJoCo off 0.39 m | 0.389 m | referee agrees with ours on 8,000 track poses | MuJoCo-off **holds only at default `ccd_iterations=35`** (1000 iterations: ≤9.9e-7 m, same speed). Certificate **does not hold**: 10⁵ fuzz, truth outside dist±err on 5.3 %, by >1e-6×size on 0.96 % (up to 305 m) |
| 5 | manifolds | — | static CoP study, 900 resting poses | **level mesh-on-mesh gets 1 point** (MuJoCo 4) in 5/18; ellipsoid upright on box: **no contact**; other pairs = MuJoCo. No step consumes contacts: dynamics untested |
| 6 | robots | 7 pass | A1, OP3, xArm7 | **holds** (pairs, analytic); convex counts differ |
| 7 | mixing | 1,996 | 2,000 extreme models | **holds** (0 differences) |
| 8 | rays/distance/TOI | — | 3,000 rays ≤3.4e-14 | rays **hold**; distance inherits #4; **TOI tunnels** (1000 m/s bullet grazing ≤1e-3 rad) |
| 9 | speed; zero alloc | ratios reproduce | idle: 0.92–1.89 robots, 2.05/2.31 large | timing **fair**; zero-alloc **does not hold** for moving bodies |
| 10 | determinism, honesty | 19 tests, clippy 0 | identical bytes debug/release | **holds**; loaders loud, but OBJ vertices without faces silently dropped (MuJoCo keeps them) |

**Ellipsoid ground truth.** MuJoCo is wrong only at its defaults: EPA stops at 35 iterations
(all 191 misses penetrating). With `ccd_iterations=1000` it meets its 1e-6 tolerance on every
curved type. The track's numbers are right; the unstated cause makes it read as an algorithmic gap.

**Timing** is fair (same poses, kinematics excluded on both sides, warm, best-of-N, release
builds, timer callback negligible); accuracy targets differ, cost does not.

**Worst defect.** In aligned/symmetric penetration GJK exits "not inside" with |v|≈1e-13, EPA is
skipped and "touching" is certified (sphere inside a cylinder: +1.9e-14 ± 1.9e-14, exact −311 m).

**Honesty.** No `unsafe`, nothing skipped. Gates made easier: box/capsule–box closed forms graded
through the convex solver, not the colliders used; zero-alloc tested on one static pose
(minimum of 20 windows); deep penetration tested only in generic poses; pair gate fed MuJoCo's
flags; wrench equivalence "not claimed" rather than FAIL.

**Merge with conditions:** filters, analytic colliders, mixing, rays and determinism are at
MuJoCo parity. First fix the GJK→EPA hand-off, level mesh–mesh manifolds, TOI's iteration cap,
OBJ vertices, model flags and the sweep allocation; adopt the lead branch's
`forma_dyn::contact::ContactSource`; restate the certificate, MuJoCo and allocation claims.
Gate: the 9 failing tests pass.

## Evidence

Gates reworded, in detail (before → after): convex distance within the reference's tolerance →
"fails on the reference's side" (true at MuJoCo defaults only) · manifold equivalent or same
wrench space → "not claimed" · box–box/capsule–box closed forms → through `convex::query` (the
pass uses the transcribed colliders; their box–box deepest point is off the exact SAT depth by up
to 1.1e-2×size on 14 % of deep poses, inherited from MuJoCo, bit-identical to it) · no allocation
after warm-up → one static pose, minimum over windows · candidate pairs → MuJoCo's disable flags
passed in by the harness.


Machine: 4-core VM, ~1.25× slower than the track's; timings at load average ≤ 1.4.

**Claim 4, track poses, max error against the referee (m)**

| pair (1000 poses) | ours | MuJoCo default | 1000 iterations | tol 1e-12, 1000 it |
|---|---|---|---|---|
| ellipsoid–ellipsoid | 0 (certified ≤2.3e-12) | 0.389 | 9.6e-7 | 2.1e-8 |
| sphere–ellipsoid | 0 | 5.9e-2 | 9.4e-7 | 5.3e-9 |
| capsule–ellipsoid | 0 | 3.6e-2 | 9.5e-7 | 2.5e-9 |
| ellipsoid–cylinder | 0 | 3.0e-3 | 9.9e-7 | 5.2e-10 |
| ellipsoid–box | 0 | 3.1e-4 | 9.8e-7 | 4.1e-11 |
| capsule–cylinder | 0 | 3.4e-4 | 9.7e-7 | 9.8e-8 |
| cylinder–cylinder | 0 | 4.9e-4 | 9.8e-7 | 2.2e-9 |
| cylinder–box | 0 | 7.8e-6 | 9.5e-7 | 1.1e-10 |

(`mj_geomDistance`; MuJoCo's multiccd manifold depths on cylinder pairs stay up to 0.40 m off
at every setting.)

**Certificate fuzz (10⁵ pairs, sizes 1e-4–1e3 m, 15 % at 1e4 m, 30 % aligned):** gross
violations by type: sphere–cylinder 552, sphere–box 57, sphere–ellipsoid 54, capsule–cylinder
53, ellipsoid–cylinder 53, capsule–ellipsoid 46, capsule–box 44, others ≤26; none for pure
polytope/mesh pairs. Referee validated against the 40-digit closed forms on 60/60 sampled
violations and on all 1,000 sphere–ellipsoid poses.

**Claim 5 (CoP error vs a Winkler patch; level poses):** mesh–mesh p95 112 mm ours / 5.8 mm
MuJoCo, true CoP outside our support polygon 5/18 (MuJoCo 0); box–box, mesh–box, mesh–plane,
cylinder–box: equal to MuJoCo (≤11 mm p95).

**Timing (µs, best of 3 × best-of-7):** humanoid 7.02/7.65, G1 142.7/99.7, Go2 21.1/14.8,
ANYmal 37.4/19.8, Panda 13.2/9.4, H1 8.8/9.0, Spot 23.5/18.0, 10³ 4,470/2,185, 10⁴
56,154/24,339 (ours/MuJoCo).

**Untested:** dynamic standing (no contact consumer exists); mocap bodies and `sleep` (forma-dyn
rejects them loudly); MSH/STL against MuJoCo's own readers beyond malformed-input rejection.
