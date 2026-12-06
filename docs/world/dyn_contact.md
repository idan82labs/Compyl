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

**Determinism hash.** `verify_contact_determinism_threads` records the release bytes for each
profile.
- The Forma-pyramidal hash changes from `6e210fef57b4aad7` to `29dd32fa37393f5f`, because the
  friction set changed.
- 4 threads still agree, and debug = release (checked in §5).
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
