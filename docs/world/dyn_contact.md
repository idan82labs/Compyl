# forma-dyn: contact solve, round 3 (friction cone, box–box, allocation, speed)

This is the response to the verifier's round 2 (`docs/world/evidence/dyn/VERIFY.md`, branch
`claude/world-verify-dyn` at `e6c64d5`). It covers only the contact side. The constraint side
(`verify_fresh_overconstrained_linkages`, `verify_dead_centre_acceleration_continuous`)
belongs to another track.

## 1. Friction cone of the engine's profile

**Before.** Under `ContactProfile::forma()` (velocity-level rows, `ContactDamping::Step`), with
`cone = Pyramidal`, each friction row was bounded separately (`|f_k| ≤ μ_k F`). That set is the
square circumscribing Coulomb's disk, so it held up to √2·μmg at 45° (+41 %).

**Now.**
- **Default (`Cone::Elliptic`, unchanged).** The tangent pair, and for `condim` 6 the roll
  pair, is a disk `|f_t| ≤ μ F`: Coulomb-exact. The spin is a single row.
- **`Cone::Pyramidal`: an explicitly named approximation.** Each pair has the *inscribed* square
  `|f_a|/μ_a + |f_b|/μ_b ≤ F`. That is MuJoCo's pyramidal friction set.
  - It is never above Coulomb.
  - It is exact along the contact frame's tangents.
  - At 45° between them it allows `μF/√2`, which is **29.3 % below Coulomb** (direction
    dependent; 0 % on the axes).

  It is implemented as a coupled two-row group (`solver::PyramidPair`). The cost is two
  Huber terms in `t± = (μ_a y_a ± μ_b y_b)/√2`, each linear beyond `κ|t| = F/√2`. It is convex
  with its minimum at `y = 0`, so friction still never does positive work. The efc rows stay
  the contact-frame rows, so `contact_force` returns frame components unchanged.

| Gate (verifier's scenes) | Before | Now |
|---|---|---|
| `verify_forma_pyramidal_coulomb_off_axis` (slides at 1.05 μmg, 45°) | sticks to 1.41 μmg (FAIL) | slides at 1.05, displacement 0.211 m in 0.5 s (**pass**) |
| 45° push, pyramidal, 0.9 / 1.05 μmg: a vs inscribed-pyramid prediction (k − 1/√2)·μg | — | 0.948 / 1.685 vs 0.946 / 1.682 |
| Incline \|Δa\|, Forma, both cones | ≤ 6.69e-10 | ≤ 6.69e-10 (identical digits, elliptic and pyramidal) |
| Staggered 5-box stack, 20 s, drift / max \|q̇\| | 6.41e-8 m / 3.2e-9 | 6.41e-8 m / 3.2e-9 |
| Resting sphere, Forma: penetration / speed | 2.497e-6 m / 2.8e-15 | identical |
| Energy: 40 sphere scenes, hard impacts | ≤ 5.5e-15, ≤ 1.3e-15 | identical |
| Energy: 24 tumbling bodies, Forma elliptic | −4.9e-6 | −4.9e-6 (identical) |
| Energy: 24 tumbling bodies, Forma pyramidal | −1.9e-6 | **+3.0e-4 (scene 13; see below)** |
| Builder's `friction_never_does_positive_work`, pyramidal | pass | pass (3.0e-17 of rounding scale) |

**Tumbling scene 13 under the pyramidal cone.** Two capsules spinning at 20 rad/s, `condim` 3,
semi-implicit Euler at h = 1 ms. With the new friction set the trajectory changes: the capsules
stay in light sliding contact for about 100 steps (dist ≈ +5e-5 m, in the speculative band,
f_n ≈ 1.6 N). Split per step over that window:
- Contact free step from the same state: energy +4.4e-3 J. This is the integrator's explicit
  gyroscopic term on the spinning capsules.
- Contact step minus contact-free step: −1.0e-3 J (contact work h·fᵀJv⁺ = −1.0e-3 J).
- Net per step: +3.4e-3 J ≈ +7.9e-5·|E0|. That is what the verifier's `E_mod` reports.

The verifier's metric adds back the integrator's free-flight change only for bodies that
carry no contact force. While a body is in contact, the integrator's gyroscopic gain is booked
to the contact. **The contact does no positive work here; the failing number is the integrator's
gain on bodies in contact.**
- Evidence: the scratch harness that splits each step into a contact-free step and the
  contact's difference (`bench/world/dyncore/contact/charness`, `charness esplit scenes/tumble13.xml scenes/tumble13.qvel pyr`; over the 213 steps where `E_mod` rises: Σ contact-free-step change +8.27e-2 J, Σ contact difference −9.42e-3 J).
- Suggested metric for the verifier: book to the contact only `E(step) − E(contact-free step
  from the same state)`.
- I did not tune the pyramid to avoid the scene.

**Split for scene 13, all four profile/cone combinations** (`charness esplit
scenes/tumble13.xml scenes/tumble13.qvel {pyr|ell} {forma|mujoco}`; per-step output in
`bench/world/dyncore/contact/results/esplit_tumble13_*.txt`). For every step where the
verifier's `E_mod` rises, two parts are summed over those steps:
- the contact-free step from the same state;
- the contact step minus that free step.

| Profile, cone | Verifier's metric | Steps with an `E_mod` rise | Σ contact-free-step change | Σ contact difference | Largest single contact difference | Largest contact work h·fᵀJv⁺ |
|---|---|---|---|---|---|---|
| Forma, **elliptic (default)** | **−4.9e-6 (passes)** | 171 | +7.84e-2 J | −2.11e-2 J | +1.83e-4 J | +1.98e-5 J |
| Forma, pyramidal (named approximation) | **+3.0e-4 (fails)** | 213 | +8.27e-2 J | −9.42e-3 J | +1.71e-4 J | +1.49e-5 J |
| MuJoCo-matching, pyramidal | −5.4e-2 | 449 | −1.31e-2 J | +6.72e-1 J | +1.89e-2 J | +1.97e-2 J |
| MuJoCo-matching, elliptic | −5.3e-2 | 400 | −1.57e-3 J | +6.96e-1 J | +1.95e-2 J | +2.01e-2 J |

- **The elliptic default passes this scene; only the named pyramid approximation fails it.**
- In both Forma rows, the energy that rises over these steps comes from the contact-free step
  (the integrator's explicit gyroscopic term on the spinning capsules). The contact removes
  energy over the same steps.
- Single steps with a positive contact difference (up to 1.8e-4 J) do occur under both cones.
  They are steps in which a penetration spring returns energy it stored earlier, which the
  verifier's metric allows; the touchdown-referenced metric stays ≤ 0 for the elliptic cone.
- Under MuJoCo's profile the contact difference is positive: MuJoCo's soft model is not passive.
  The verifier already reports that profile only.

**Determinism hash.** `verify_contact_determinism_threads` records the release bytes for each
profile.
- The Forma-pyramidal hash changes from `6e210fef57b4aad7` to `29dd32fa37393f5f`, because the
  friction set changed.
- 4 threads still agree, and debug = release (checked in §7).
- The other three profiles are unchanged by this item.

## 2. Box–box contacts against MuJoCo

**Changes to the reference narrowphase** (`src/contact/reference.rs`; it stays a thin
reference, and the production collider is the collide track's):
1. **dist = 0.** The narrowphase used to drop every point with `dist ≥ margin` before it
   reached the contact list. MuJoCo keeps every point its pair routine returns, up to
   `margin + gap`, and marks those at or beyond `margin` as `exclude`. They are now kept and
   marked the same way.
2. **Margins and gaps follow MuJoCo 4.1** (changelog: "semantics of the contact margin and gap
   redesigned"; `getMargin`/`getGap` in `engine_collision_driver.c`), as the collide track's
   collider already does:
   - the pair's margin is the *sum* of the geoms' margins (it was the max), and likewise the gap;
   - detection is at `margin + gap`;
   - `includemargin = margin` (it was `max margin − max gap`).

   No parity scene and no Menagerie model checked here sets a margin, so the old rule was
   never exercised. **Under the Forma profile this widens the speculative band of a pair of
   default geoms from 1 cm to 2 cm** (0.01 m per geom, summed), exactly as the production
   collider already has it. The profile's doc (`model.rs`, not this track's file) still says
   "1 cm"; that is for the lead.
3. **Box–box is MuJoCo 4.1.0's `mjraw_BoxBox`, statement for statement**:
   - separating axes over the 6 faces and 9 edge pairs, with MuJoCo's tie rules (edge bias
     1e-6, and a face substituted for a near-parallel edge within 5 %);
   - then one edge–edge point, or the incident face clipped against the reference face's side
     planes (Sutherland–Hodgman), with every clipped vertex within the margin a point (up to 8).

   This is MuJoCo's "fifth point": on the c06 stack at step 150 the upper box's face is
   clipped at the lower box's flush edge into a pentagon. The previous routine took only the
   incident face's four corners, clamped to the reference face.

**Results.**

| Check | Before | Now |
|---|---|---|
| `tests/contact_sets.rs`: 200 random two-box + floor states (flush, tilted, rotated stacks; arbitrary poses; random margins/gaps), MuJoCo 4.1.0's full list, point for point | — | 1061 contacts (151 excluded), same order, geoms, flags; worst \|Δ\| of dist/pos/normal **2.0e-15** |
| c06 three-box stack, teacher-forced q̈ (relative), elliptic / pyramidal (verifier's `vor.py ctraj` + `vharness ctraj`) | 2.4 | **1.4e-10 / 7.8e-11**; contact-count mismatches 0 / 750 steps |
| c06 free run, max \|Δq\| over 1.5 s | 5.4e-4 m | **7.1e-14 / 4.9e-14 m** |
| c01–c05 and the humanoid (keyframes 1, 2), both cones | ≤ 2.8e-12 q̈, ≤ 7e-14 m | unchanged class: ≤ 2.8e-12, 0 count mismatches |
| `verify_box_box_contact_sets_match_mujoco`, step 150 | 12 vs 13 | **13 vs 13** |
| same test, initial pose | 4 vs 12 | **4 vs 12: still fails (see below)** |

**Why the initial-pose assertion still fails.** At the initial pose MuJoCo 4.1.0 itself returns
12 contacts. 8 of them are at dist = 0.0 with `exclude = 1`: the floor–box pair and the upper
pair. The middle pair is at dist = −1.4e-17. MuJoCo builds `nefc = 16` rows (4 contacts ×
4 pyramid rows).

The test compares MuJoCo's `ncon` (all 12) with our count of *non-excluded* contacts. Ours now
returns the same 12, with the same 8 marked excluded, so our non-excluded count is 4. Passing
the assertion as written would require marking dist = 0 contacts active, which MuJoCo does not
do.

Proposed fix for the verifier: compare `out.len()` with `ncon`, or our non-excluded count with
MuJoCo's non-excluded count, which is 4. Evidence: MuJoCo dump in
`bench/world/dyncore/contact/data/c06_initial_mujoco.txt`.

**Resting check of the wider band** (lead's request). Forma profile, 10 s at h = 2 ms, from
exact touching (`charness rest`; before = `296a845` with the max-margin rule and the old
box–box, `results/rest_before_296a845.txt`; after = now, `results/rest_after.txt`):

| Scene, cone | Height error before / after | Max \|q̇\| over 1–10 s before / after | Force at positive dist |
|---|---|---|---|
| box on plane, elliptic | −6.2432e-7 / −6.2432e-7 m | 7.4e-14 / 7.4e-14 | none / none |
| box on box, elliptic | −3.7584e-6 / −3.7584e-6 m | 9.0e-12 / 2.3e-12 | none / none |
| box on plane, pyramidal | −6.2432e-7 / −6.2432e-7 m | 7.4e-14 / 7.4e-14 | none / none |
| box on box, pyramidal | −3.7584e-6 / −3.7584e-6 m | 1.8e-11 / 2.3e-12 | none / none |

The wider band (2 cm) changes neither the resting heights nor creates jitter, and no contact in
the band carries force while the bodies rest.

**Edit outside this track's files (approved by the lead):** `src/model.rs`, comments only. The
profile's doc now states the per-geom margin and the summed 2 cm band of two default geoms.

**Stacking under the Forma profile.** The staggered stack's drift is 6.80e-8 m (before:
6.41e-8), and max |q̇| is 3.4e-9 (before: 3.2e-9); the gate is 1e-3 m / 1e-4. The change comes from the new
box–box manifold together with the wider band; I did not separate the two.

## 3. No allocation per contact step

**Sources removed:**
- `assemble`'s per-call row buffer (`vec![0.0; nv]`) now reuses `Efc::row_buf`. This was the
  verifier's `solver.rs:505`: 1 allocation per step in both profiles.
- The friction fixed point's per-iteration `Vec`s now live in `Efc` scratch. These were
  `normals`, `f`, `g`, `r`, the Anderson history and its differences (`solver.rs:346–385`):
  6 more per step in the Forma profile. The history is a flat ring of `ANDERSON_MEMORY + 1`
  rows, and the differences are formed on the fly.
- The reference narrowphase's per-call point buffer now lives in `ReferenceContacts`.

**Result.** `verify_contact_step_allocations` passes. On the verifier's scene, for each of the
four profiles, 1,000 steps after warm-up allocate 0 times:
- the full step, with up to 11 contacts and a changing contact set;
- the narrowphase alone;
- the forward solve with replayed contacts.

Contact-free stepping stays at 0 (`verify_step_allocations`).

**Rounding.** The Anderson normal equations are now summed sequentially; the previous code used
four partial sums. This changes the Forma profiles' bytes at the last bit and therefore their
determinism hashes; see §5.

## 4. Speed of the contact step

### Workload and conditions
- The builder's `s5timing` workload, run by `charness stime`: the same 200 consecutive
  humanoid states and MuJoCo's own contacts, replayed. MuJoCo's default solver settings, the
  model's cone (and the other cone by override), sensors off.
- Against `mj_step − mj_collision` from `mjc_timing stiming` (MuJoCo 4.1.0 C API).
- Best of 9 runs; 3 rounds interleaved with MuJoCo and with the committed baseline (`f797620`,
  built in a separate worktree).
- 4 vCPU, nothing else running, load 0.95–0.98. Raw output:
  `bench/world/dyncore/contact/results/timing_humanoid_r3.txt`.

### Profile before (callgrind, instructions per solve)

| Part | MuJoCo-matching profile | Forma profile, pyramidal |
|---|---|---|
| Dense Hessian build + Cholesky | 88k (Cholesky 35k) | ~49 % of the step (`add_block` 25 %, including 4 % re-sorting column patterns every iteration; Cholesky 16 %) |
| Line search | 30k (3.75 evaluations/step) | 25 % (62 evaluations/step, 7.4 per Newton iteration) |
| Assembly (point Jacobians, dense rows, patterns) | 60k | — |
| Evaluations | 33k | — |
| Newton iterations per step | 1.53 (MuJoCo 1.54) | 8.35 |
| Fixed-point solves per step | — | 3.9 |

The Forma profile is dominated by the friction fixed point (3.9 convex solves per step). Every
re-solve started a new Hessian from scratch, and the line search crossed many kinks.

### Changes, with sources
1. **Factorisation cache across iterations and across the friction fixed point's re-solves.**
   - Each row has a curvature zone: none, `d·JᵀJ`, or a pyramid-pair component.
   - If no zone changed since the last factor, the factor is reused. J and D are the same
     across re-solves, and the pyramid's curvature does not depend on the bound F.
   - If a few rows changed (≤ max(nv/4, 2), ≤ 2·nv updates per factor), the factor gets
     rank-one updates or downdates: `v = √d·Jᵢ`. This is the classic LINPACK `dchud`/`dchdd`
     recurrence, which MuJoCo also uses in `mju_cholUpdate`.
   - Otherwise H is rebuilt. Rows whose block depends on the residual or on F (the elliptic
     cone, a sliding friction disk) always force a rebuild.
   - A downdate that would lose positive definiteness (relative pivot < 1e-8) also falls back to
     a rebuild.
2. **Exact line search for piecewise-quadratic rows.** These are equality, friction loss,
   limits, frictionless/pyramidal/normal contact rows, Forma's single friction rows and the
   pyramid pairs. Along the line, the slope `φ'(α)` is continuous, piecewise linear and
   non-decreasing: each row contributes a clamp, a one-sided ramp or a line. Its root is found
   exactly by sweeping the rows' breakpoints in order; the next breakpoint is selected by a
   scan, since the root usually lies within the first few. Elliptic cones and friction disks
   keep MuJoCo's bracketed Newton/secant search.
3. **Per-contact union patterns are built once in `assemble`.** `add_block` no longer sorts and
   deduplicates them on every Newton iteration.
4. **Tried and reverted, no gain at nv = 27:**
   - a tree-order sparse `H` in `M`'s layout (no fill for single-chain contacts; 123 of 200
     states qualify). The scattered writes cost more than the factorisation saved;
   - a right-looking Cholesky: 66M against 43M instructions, from per-row axpy overhead.

### Timing (µs per step)

| | MuJoCo 4.1.0 | Before (`f797620`) | Now | Now / MuJoCo |
|---|---|---|---|---|
| MuJoCo-matching profile, pyramidal (the model's cone) | 12.8–13.7 | 17.6–18.1 | 18.0–18.6 | **1.36–1.43** (target ≤ 1.0: **not met**) |
| MuJoCo-matching profile, elliptic | 12.8–13.4 | — | 17.9–18.9 | 1.36–1.43 |
| Forma profile, pyramidal | (same MuJoCo step) | 64.9–69.0 | **39.7–40.3** | **3.0–3.1** (target ≤ 1.5: **not met**) |
| Forma profile, elliptic (the engine default) | (same) | — | 61.9–63.0 | 4.8 (not met) |

Counts per state now:
- MuJoCo-matching profile: 1.54 Newton iterations, 1.54 line-search evaluations, 1.03
  factorisations, 1.4 rank-one updates.
- Forma pyramidal: 8.3 iterations, 8.3 evaluations, 1.0 factorisation, 3.1 reuses, 10.4
  rank-one updates.

### Exactness kept
- MuJoCo parity, accuracy mode (verifier's `ctraj`):
  - c01–c05 and the humanoid, both cones: q̈ ≤ 2.8e-12 relative, free run ≤ 5.6e-14 m;
  - c06: q̈ 1.4e-10, free run 7.1e-14 m;
  - 0 contact-count mismatches.
- Forma resting penetration 2.497e-6 m.
- Energy scenes as in §1.
- Coulomb incline \|Δa\| ≤ 6.7e-10.
- All 14 of the builder's contact tests pass.

### Why the targets are not met, and what would close them
- **MuJoCo-matching profile.** The iteration count is already MuJoCo's, and the cache leaves
  about one factorisation per step. The remaining gap is constant factors of the
  dense-row representation:
  - assembly: about 18 % of the step's instructions (dense nv-wide point Jacobians and rows,
    pattern scans);
  - Hessian accumulation: about 23 %.

  What would close it: contact rows kept in compressed per-contact form (frame-space blocks
  `Fᵀ C F`, which makes a pyramidal contact's 4 rows a 3×3 block), and vectorised dense
  kernels (MuJoCo's `mju_sqrMatTD`). I estimate 15–25 %; that is not measured.
- **Forma profile.** The friction fixed point costs 3.9 convex solves per step, and every
  solve is a full Newton solve.
  - Pyramidal: the per-solve cost is now near the MuJoCo-matching profile's (about 10 µs).
    The count of solves and iterations is what remains.
  - Elliptic: the disk's Hessian depends on F and on the residual, so the factor is rebuilt on
    every iteration (10 per step). Its line search is not piecewise quadratic (48 evaluations
    per step).
  - What would close it: one semismooth Newton on the coupled problem (normal forces and
    friction bounds together). The current fixed point re-solves the whole program for each
    bound update. Also, an exact line search for the disk: breakpoints at `|w(α)| = F`, plus a
    safeguarded Newton inside each segment.
  - Not attempted here: the energy argument of the profile (friction passive per convex
    solve) would have to be re-established for the coupled solve.

## 5. Contact parity on a second robot

**Coverage of the reference narrowphase on the fetched Menagerie scenes** (`charness cover`:
2 s from the default pose under MuJoCo's profile, first unsupported pair):

| Model | Collision geoms | Status |
|---|---|---|
| ANYmal C | 11 box, 29 cylinder, 4 sphere | **runs** (after adding plane–cylinder) |
| Unitree H1 | 20 capsule, 6 cylinder, 5 sphere, 1 box | missing capsule–cylinder |
| UR5e | 8 capsule, 1 cylinder | missing capsule–cylinder |
| Unitree Go2 | 13 cylinder, 5 box, 5 sphere | missing cylinder–box |
| Cassie | 18 capsule, 1 ellipsoid | missing plane–ellipsoid |
| Spot, Panda, G1 | meshes | missing plane–mesh |
| KUKA iiwa 14 | 46 spheres | runs, but never touches the floor |

What is missing, exactly. In MuJoCo 4.1 these pairs go through its general convex path
(`mjc_Convex`/`mjc_PlaneConvex`: GJK/EPA plus multi-point polygon manifolds):
- capsule–cylinder, cylinder–box, cylinder–cylinder;
- plane–ellipsoid;
- every mesh pair.

There is no short analytic routine to port. They belong to the collide track's collider, not
to this reference. Also still missing: the analytic `mjc_SphereBox` and `mjc_CapsuleBox`, and
the two-point capsule–capsule.

**Added: plane–cylinder, MuJoCo 4.1.0's `mjc_PlaneCylinder`.** It is analytic, up to 4 points.
`tests/contact_sets.rs` checks 120 cylinder states (upright, lying, tilted, arbitrary; random
margins and gaps) against MuJoCo's lists: 133 contacts, worst |Δ| **2.8e-17**.

**ANYmal C against MuJoCo**, 2 s, accuracy mode, default pose, zero controls (it settles onto
its feet). Verifier's `vor.py ctraj` and `vharness ctraj`:

| Cone | Teacher-forced q̈ (relative) | Free run, max \|Δq\| | Contact-count mismatches |
|---|---|---|---|
| pyramidal | 9.8e-12 | 1.0e-15 m | 0 / 1000 steps |
| elliptic | 7.9e-10 (step 80) | 4.1e-11 m (0.41 of the verifier's 10·floor + 1e-10) | 0 / 1000 steps |

In this run the contacts are only the four sphere feet on the plane (4000 contact-steps); no
cylinder touched the floor. The plane–cylinder routine is therefore verified by the
point-for-point test, not by this trajectory.

## 6. Stress table

`charness stress` (reference narrowphase, full step including it) against MuJoCo 4.1.0's full
`mj_step` on the identical scenes (`stress_mujoco.py`, Python loop, best of 3). Raw output:
`results/stress.txt`. The machine had load 0.7–0.9; while the box pile ran, nothing else was
running.

Energy is `E = kinetic + potential`. Reported are the largest single-step rise and the largest
rise above the running minimum, both relative to |E0|. These are reported, not gated: the
explicit integrator and the soft limit rows also move E.

**100-box pile.** 100 free boxes (nv = 600), staggered and rotated, dropped onto the floor;
1 s at h = 2 ms; up to 499 contacts.

| Profile | Step mean / worst | Contacts mean (max) | Newton it. / solves per step | E_end/E0 | Max step rise | Max rise above running min |
|---|---|---|---|---|---|---|
| Forma elliptic (default) | **885 ms** / 2.78 s | 356 (499) | 120 / 12.8 | 0.416 | **0** | **0** |
| Forma pyramidal | 41.8 ms / 246 ms | 364 (496) | 91.6 / 11.7 | 0.421 | **0** | **0** |
| MuJoCo-matching pyramidal | 11.4 ms / 26.1 ms | 374 (493) | 2.90 / 1 | 0.429 | 7.9e-4 | 9.2e-3 |
| MuJoCo-matching elliptic | 23.8 ms / 105 ms | 374 (493) | 2.82 / 1 | 0.429 | 7.9e-4 | 9.2e-3 |
| *MuJoCo 4.1.0, pyramidal / elliptic* | *0.245 / 0.229 ms* | *374 (493)* | *1.42 / —* | *0.429* | *7.6e-4* | *9.6e-3* |

**Humanoid fall.** Default pose, zero controls; 3 s at h = 5 ms.

| Profile | Step mean / worst | Contacts mean (max) | Newton it. / solves | E_end/E0 | Max step rise | Max rise above running min | Same, joint limits disabled |
|---|---|---|---|---|---|---|---|
| Forma elliptic | 60.8 / 306 µs | 12.4 (20) | 5.63 / 3.28 | 0.567 | 1.5e-4 | 9.6e-4 | **0 / 0** |
| Forma pyramidal | 48.7 / 166 µs | 12.2 (20) | 7.80 / 3.87 | 0.496 | 1.2e-4 | 6.1e-4 | **0 / 0** |
| MuJoCo-matching pyramidal | 25.9 / 221 µs | 7.9 (12) | 1.78 / 1 | 0.620 | 3.5e-4 | 2.1e-3 | 9.3e-5 / 9.3e-5 |
| MuJoCo-matching elliptic | 26.6 / 73 µs | 7.5 (13) | 1.83 / 1 | 0.620 | 2.6e-4 | 1.7e-3 | 0 / 0 |
| *MuJoCo 4.1.0, pyramidal / elliptic* | *18.1 / 17.7 µs* | *10.7 (14)* | *1.23 / —* | *0.761* | *1.2e-4 / 2.2e-5* | *2.0e-4 / 2.9e-5* | |

**Findings.**
1. **The Forma contact model never raised the energy in either stress run** once the joint-limit
   rows are taken out.
   - With limits on, the humanoid's rises come from the limit rows. These use MuJoCo's soft
     (`solref`) model in every profile, because the contact profile changes only contact rows.
   - Giving limits the velocity-level treatment is a decision for the lead. The limit rows are
     in `assemble`, but changing them would change joint-limit behaviour, not contact.
2. **The dense solve does not scale.**
   - At nv = 600 the MuJoCo-matching profile is **47× slower than MuJoCo** (11.4 ms against
     0.245 ms).
   - The Hessian and its Cholesky are dense nv × nv, about 3.6e7 multiply-adds per
     factorisation, and every row is nv wide.
   - MuJoCo switches to sparse Jacobians and a sparse Hessian at this size.
   - **A sparse (tree-order, island-wise) Hessian is the first thing to build next.** It is
     what the brief's "sparsity in tree order" item points at. At nv = 27 it did not pay (§4),
     but at nv = 600 it is the whole cost.
3. **The Forma fixed point degrades badly on large piles.**
   - It takes 11.7–12.8 convex solves per step on average (the cap is 20,
     `FIXED_POINT_SOLVES`; I did not count how often the cap is reached), with 92–120 Newton
     iterations.
   - In the elliptic case, the friction disks also force a refactorisation on every iteration
     (§4), hence 885 ms.
   - This is the coupled-solve item of §4.
4. **The humanoid fall is not a parity run.** Our MuJoCo-matching profile sees fewer contacts
   (7.9 against 10.7): the reference capsule–capsule pair gives one point where MuJoCo gives
   two. The trajectories diverge.

## 7. Determinism

`charness dethash` runs the verifier's determinism workload (its scene and hash) for all four
profiles, in a debug and a release build, each on the calling thread and as 1, 2, 4 and 8
concurrent runs on separate threads. For every profile: **debug = release, and every thread
count gives identical bytes** (`results/dethash.txt`).

| Profile | Recorded in `verify_contact_determinism_threads` | Now (debug = release) | Changed by |
|---|---|---|---|
| Forma elliptic | 54debfe7f4560165 | 2b318c0af9d49c2f | box–box manifold and summed margins (§2); sequential Anderson sums (§3) |
| Forma pyramidal | 6e210fef57b4aad7 | c46bbbced1454cea | the inscribed pyramid (§1); §2; §3; the Hessian cache and exact line search (§4) |
| MuJoCo elliptic | 6118ae2231f9a80f | 2d5eb25f54751586 | §2 (box–box contacts in the scene); §4 where rank-one updates apply |
| MuJoCo pyramidal | 169eaf687dadae5e | 1791d95c99fe434d | §2; §4 |

Every change is intended. The verifier's test asserts the recorded values, so it fails until
they are re-recorded.

## 8. The Forma friction solve: convex formulations considered, semismooth Newton adopted

The lead asked for a single Newton-type solve of the coupled normal/friction problem in place
of the nested fixed point (3.9 convex solves per step), after reading the convex formulations.

### What the convex formulations trade

**SAP.** A. Castro, F. Permenter, X. Han, "An unconstrained convex formulation of compliant
contact", IEEE T-RO 2022, arXiv:2110.10107 (v2, HTML), read for §III–V.
- **Problem.** One unconstrained convex problem in v, `½‖v − v*‖²_A + ½‖P_F(y(v))‖²_R`
  (Eq. 24). The friction cone enters through an R-weighted projection (Eq. 23, 27).
- **Gliding.** §V-A says the convex approximation lets "the slip velocity v_t unphysically
  couple into the normal impulses". The effective gap is `φ − (δt + τ_d)·μ‖v_t‖`. "The gliding
  effect unfortunately does not go away as δt → 0" unless τ_d ~ δt.
- **Stiction slip.** Friction is regularised with `R_t = σ·w`: stiction slip
  `v_s ≈ μσg·δt` (Eq. 31). Taking μ = 1, g = 9.81 and the paper's default σ = 1e-3, that is
  about 1e-5 m/s at δt = 1 ms and 1e-4 m/s at 10 ms.
- **Penetration.** About 2.5e-7 m at 1 ms (§V-B).
- **Solver.** The Newton method converges globally, at least linearly (§IV), with an exact line
  search (rtsafe on dℓ/dα), the authors' preferred option.
- **Not verified from the text read:** a follow-up that removes gliding (e.g. a lagged-normal
  variant).

**Todorov's convex model (MuJoCo).** Not read: the paper's text was not retrieved. SAP §I-A
says it "uses regularization to introduce numerical compliance", which "can lead to a
noticeable non-zero slip velocity even during stiction". The verifier has shown MuJoCo's soft
model is not passive (round 2, §2d).

**Measured on our gates.** The same velocity-level rows and R as the Forma profile, but
MuJoCo's coupled elliptic cone. This is the convex formulation class of SAP and MuJoCo, built
in a scratch copy of the solver (`CVX`); 1 s per incline case, h = 1 ms:

| Gate | Forma (decoupled normal, bound `F = f_n`) | Convex coupled cone |
|---|---|---|
| Incline creep, tan θ = 0.97μ (μ 0.2 / 0.6 / 1.2) | 5.2e-8 / 1.7e-7 / 3.2e-7 m/s | identical |
| Resting sphere penetration | 2.497e-6 m | identical |
| Box sliding on the incline (1.03μ): max lift above rest | −4e-7 m (stays in contact) | **+1.2e-5 / +9.0e-5 / +2.7e-4 m** |
| Box launched at 2 m/s, μ 0.5, flat floor: max lift while sliding | −6.2e-7 m | **+3.3e-2 m** (glides 3.3 cm above the floor) |
| Stopping distance vs v²/2μg (0.4078 m) | 0.4058 m | 0.4057 m |

With our R, creep and penetration are the same in both: they come from the regularisation and
the spring, not from the coupling. The convex coupling adds the gliding artifact SAP describes,
and it is large at velocity level: 3.3 cm. A convex formulation therefore cannot keep the
Forma model's exactness (no gliding, Coulomb-true), so following the lead's fallback I used a
Newton method on the exact problem.

### The method

The exact problem: find `a` such that
1. `a` minimises the convex `ℓ(a; F)`, the current per-solve cost with the friction bounds
   `F` fixed;
2. `F = f_n(a)`, where `f_n = −D_n·min(y_n, 0)` is the normal force, which does not depend on
   `F`.

Equivalently, `a` is a root of the piecewise smooth
`G(a) = ∇ₐℓ(a; f_n(a)) = M(a − a₀) − Jᵀ f(y(a), f_n(a))`.

1. **First solve as before.** Newton with the exact line search on `ℓ(·; F₀)`, where `F₀` is
   the previous step's normal forces. This phase is robust far from the solution.
2. **Semismooth Newton on G** (`solver::semismooth`).
   - Generalised Jacobian: `H + Σ_c U_c V_cᵀ`. `H` is the fixed-bound Hessian.
   - For each contact whose friction slides and whose normal is active:
     `U_c = D_n J_Rᵀ ∂f_R/∂F` and `V_c = J_nᵀ`. A sliding force is proportional to F: for a
     disk `∂f/∂F = −fr⊙ŵ`; for a pyramid component `−sign(t)/√2`.
   - The direction comes from the cached Cholesky factor of `H` plus Woodbury on the k × k
     system (`coupled_direction`).
   - Armijo backtracking on the merit `½|G|²`, from α = 1, at most 3 halvings. Where G is
     differentiable the exact Newton direction descends it: `d/dα ½|G|² = −|G|²`.
   - It stops when |G| ≤ tolerance (scaled as Newton's gradient test), with the bounds equal
     to the normal forces.
3. **Fallback.** If the merit does not decrease, or in the accuracy mode (tolerance 0), the
   convex solve at the current bounds is converged (`newton(resume)`), and the nested
   Anderson fixed point finishes from there.
4. **The line search of the first solve is exact for disks too** (`sweep_with_disks`). Along a
   line, a disk's slope is linear while it sticks and `(F/κ)(w·w_p)/|w|` while it slides. The
   transitions are roots of `|w(α)| = F`. The slope is swept over breakpoints to the bracketing
   segment, then safeguarded Newton is applied inside it.

### Energy argument (re-established)

**What is monotone.**
- Each convex solve decreases `ℓ(·; F)` monotonically: exact line search on a convex function.
- The semismooth phase decreases `½|G|²` monotonically: Armijo.
- Neither is the energy. The energy property is a property of the point returned, not of the
  path.

**The point returned.**
- In every exit path it satisfies `G(a) ≈ 0` to the solver tolerance with `F = f_n(a)`:
  - the semismooth exit, |G| ≤ tolerance with the bounds set from the normals;
  - or the nested fixed point's exit, a converged convex solve with `|F − f_n| ≤ rel·max f_n`.
- So it is (to tolerance) the minimiser of the convex `ℓ(·; F*)` with `F* = f_n(a)`. That is
  the same point the previous nested scheme returned.

**Why friction does no positive work there** (unchanged from `ContactDamping::Step`; see
`model.rs`):
- With `aref = −J v/h`, the friction residual is `y = J v⁺/h`.
- Each friction group's cost `φ_F` (disk, pyramid pair, Huber) is convex with its minimum at
  `y = 0`, and the force is `f = −∇φ_F(y)`.
- Hence `fᵀy ≤ φ_F(0) − φ_F(y) ≤ 0`, and the friction work over the step is `h²fᵀy ≤ 0`.
- This holds for any fixed `F ≥ 0`, and the returned point has a fixed `F*`.
- The normal row is unilateral, with the same passivity as before.

**What the line searches guarantee.**
- The exact line search finds the exact minimiser of the convex cost along the line. Breakpoint
  sweep for piecewise-quadratic rows; sweep plus safeguarded Newton when disks are present.
- Armijo guarantees merit decrease, or else the fallback.

**Determinism.** All choices are deterministic: fixed iteration caps, ties broken by row index,
and no data-dependent thread use.

### Results

**Gates.** Every Forma gate is unchanged (`results/forma_gates_semismooth.txt`):
- incline |Δa| ≤ 1.85e-10 and creep 5.2e-8 / 1.7e-7 / 3.2e-7 m/s, as before;
- resting penetration 2.497e-6 m;
- 5-box staggered stack: drift 6.80e-8 m, max |q̇| 3.4e-9;
- energy: sphere scenes ≤ 5.2e-15, hard impacts ≤ 1.3e-15, tumbling bodies (elliptic)
  −4.9e-6;
- the builder's 14 contact tests pass.

**Determinism.** New hashes: Forma elliptic `716aaea49c2cb9ca`, Forma pyramidal
`0f6546f41e5701b5`; the MuJoCo profiles are unchanged. Debug = release, and 1/2/4/8 threads
agree.

**Timing.** Humanoid, replayed contacts, 3 rounds interleaved with MuJoCo, load 1.5–1.7
(`results/timing_humanoid_r4.txt`):

| | MuJoCo | §4 (nested, cache, exact line search) | Now | Now / MuJoCo |
|---|---|---|---|---|
| Forma elliptic (default) | 12.4–13.6 | 61.9–63.0 | **50.1–50.8** | 3.7–4.1 (target 1.5: **not met**) |
| Forma pyramidal | | 39.7–40.3 | 39.4–40.1 | 2.9–3.2 |
| MuJoCo-matching pyramidal | | 18.0–18.6 | 18.6–19.2 | 1.4–1.5 |

Counts per state:
- Forma elliptic: 6.6 Newton iterations in total; 1.53 solves (the semismooth phase reaches
  the fixed point alone in 180 of 200 states); 7.2 line-search evaluations (was 44); 7.3
  factorisations.
- Forma pyramidal: 6.9 iterations; the semismooth phase is enough in 178 of 200 states.

**Why the target is still far.**
1. **The first solve already needs about 4 Newton iterations.** MuJoCo needs 1.5 from the
   same warm start. The Forma rows are stiff (impedance 0.99–0.999, impratio 100), so Newton's
   quadratic model holds only in small regions.
2. **The friction disks' Hessian blocks depend on F/|w|**, so H is refactored on most
   iterations (7.3 per step).
   - Tried: swapping the disk's rank-one block in the factor (downdate the old vector, update
     the new). It cut factorisations to 4.8 per step but not time; the instruction counts were
     equal, at about 9.7k per strided rank-one update. Reverted.
3. **The semismooth phase stalls at kinks of the stiff normal rows** in 10 % of states, which
   then fall back.

**What would close it** (not done):
- a smoothing of the normal rows' kink, or a non-monotone/watchdog globalisation, so the
  semismooth phase can start from the warm start instead of after a full first solve;
- a row-major-friendly factor layout for the rank-one updates;
- the MuJoCo-profile constant factors of §4, which the Forma profile shares.

## For the verifier

1. `verify_contact_determinism_threads`: the recorded hashes belong to the old contact model.
   Current values: Forma elliptic `716aaea49c2cb9ca`, Forma pyramidal `0f6546f41e5701b5`,
   MuJoCo elliptic `2d5eb25f54751586`, MuJoCo pyramidal `1791d95c99fe434d` (§7, §8); debug =
   release and 1/2/4/8 threads agree. To be re-recorded.
2. `verify_contact_energy_tumbling_bodies`, scene 13, Forma *pyramidal* only (+3.0e-4; the
   elliptic default passes at −4.9e-6). The split in §1 books the rise to the integrator's
   contact-free step. Proposed metric: book `E(step) − E(contact-free step from the same state)`
   to contact.
3. `verify_box_box_contact_sets_match_mujoco`, initial pose: MuJoCo's `ncon` (12, of which 8
   have `exclude = 1`) is compared with our *non-excluded* count (4). Our list is the same 12
   with the same 8 excluded (`results`/`data/c06_initial_mujoco.txt`). Proposed: compare
   `out.len()` with `ncon`, or non-excluded with non-excluded (4 = 4).
4. Margins and gaps now follow MuJoCo 4.1 (summed per pair, detection at margin + gap,
   `includemargin = margin`); the Forma band of two default geoms is 2 cm. Resting check in §2.
