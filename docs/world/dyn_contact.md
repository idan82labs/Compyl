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
