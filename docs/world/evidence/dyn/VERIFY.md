# forma-dyn: independent verification

Newest round first: round 3 (contact side), round 2 (contact, fixes, re-timing), round 1.

The verifier did not build forma-dyn. This report checks the builder's claims about the
code on branch `claude/world-verify-dyn`, which was branched from `26e2a32`. That commit
contains the interim squash `4fb5537` of `world/dyncore` (edb1597).

Every claim was checked in three steps:
1. reproduce the builder's number with the builder's harness (`oracle.py` + `dyncore`), using my own seeds;
2. test it independently with material I wrote;
3. give a verdict.

**Oracle.** MuJoCo 4.1.0 from PyPI, in a scratch venv. Menagerie is pinned at `526cc497`,
and the builder's `fetch_models.sh` sha256 checks pass. Third-party files are not committed.

**Machine.** 4 vCPU (AVX-512, FMA). Load average was 0.1–0.8 during the timings; nothing
else was running.

**My material**, all under `bench/world/dyncore/verify/`:
- `vor.py`: my own MuJoCo/mpmath reference generator. It shares no code with `oracle.py`.
- `vharness/`: a standalone comparison harness that depends on forma-dyn by path and has its own workspace.
- `vtiming.c`: a C-API timing program, linked against `libmujoco.so.4.1.0`.
- `mjcf/`: 34 adversarial MJCF files.
- `results/`: the raw outputs.
- Tests in `crates/forma-dyn/tests/verify_{loader,mechanisms,conservation,alloc}.rs`. Tests
  that fail demonstrate defects. The engine was not modified.

## Round 3: contact side at `1b044ec` (builder branch `claude/world-dyn-contact`)

The verify branch merges `1b044ec`, a fast-forward that already contains round 2 with this
harness untouched.

Material, conditions and outputs:
- **Fresh material**:
  - box-pair models `mjcf/e01–e04` with 4 pose generators (`vor.py cset`, `vharness cset`);
  - scenes `c07` (box toss) and `c08` (cylinders);
  - a knocked-over ANYmal C state (wrapper scene in the scratch checkout, not committed);
  - new tests in `verify_contact.rs`;
  - `cachecheck/`, built against this code and against the pre-cache commit `f797620`.
- **Machine**: 4 vCPU, a freshly started container. Load during timings: 0.8–0.9 (humanoid)
  and 1.4–2.0 (pile, with my other jobs running; stated per row).
- **Outputs**: `results/r3/`.

### Summary

| # | Item | Verdict | Numbers |
|---|---|---|---|
| 1 | Elliptic default is Coulomb-true in every direction; nothing silently selects the pyramid | **HOLDS** | See 1 |
| 1b | Forma pyramid is ≤ Coulomb (inscribed) | **HOLDS** (named approximation) | Slides at 1.02 μmg in every direction, so it never holds more than Coulomb. It also slides at 0.98 μmg off-axis, and its sliding direction departs from F by up to 0.5 rad (anisotropic, as MuJoCo's pyramid is). My round-2 off-axis test passes (slides at 1.05) |
| 2 | Box–box equals MuJoCo, including dist = 0, edge–edge, coplanar faces, extreme aspect ratios | **HOLDS** | See 2 |
| 3 | 0 allocations per step, all four profiles | **HOLDS** | Full step, narrowphase alone and forward with replayed contacts: 0 per 1,000 steps each. Contact-free: 0. `verify_alloc` is stable with 4 test threads (5/5 runs) and fmt-clean |
| 4 | Speed (targets NOT met, as the builder says) | **Reproduced** | See 4 |
| 5 | ANYmal C parity; plane–cylinder | **HOLDS** | See 5 |
| 6 | Determinism | **HOLDS** | Debug = release for all four profiles; 4 threads identical; values equal the builder's (`2b318c0a…`, `c46bbbce…`, `2d5eb25f…`, `1791d95c…`); recorded hashes re-recorded (dispute ii). Humanoid contact, 1000 steps, both profiles: debug = release, 4 threads equal |

**1. Default cone.** The test is `verify_default_cone_coulomb_isotropic`. The model is loaded
with `mjcf::load_str`, which gives no profile, and the test asserts `Cone::Elliptic`. The box
is pushed at 4 yaws × 12 directions:

| Push | Measured |
|---|---|
| 0.98 μmg | sticks, slip ≤ 5.8e-7 m |
| 1.02 μmg | \|a − a₀\| ≤ 2.0e-4 m/s²; end velocity within 1.7e-9 rad of F |

The pyramid is selected only by the profile or by an explicit `<option cone="pyramidal">`; the
defaults of `Options`, the Forma profile and the URDF loader are elliptic.

**2. Box–box contact sets.** 960 poses, 5,632 MuJoCo contacts, over 4 size sets × 4
categories:

| Size sets | Categories |
|---|---|
| normal; 0.5 × 0.005 × 0.2 plate with a 0.002 × 0.3 × 0.3 slab; 1 m box with a 5 mm box; margins 0.01 + gaps 0.003 | flush stacks at dist = 0, side-by-side coplanar faces at 0 / ±1e-6 / −1e-4, crossed edges just penetrating, random overlaps |

- 0 count, order or exclude-flag mismatches;
- worst \|Δdist\| 4.4e-16, \|Δpos\| 4.4e-16, \|Δnormal\| 2.2e-16.

Trajectories, accuracy mode, both cones:

| Scene | Teacher-forced q̈ | Free run | Count mismatches |
|---|---|---|---|
| c06 three-box stack | 1.4e-10 / 7.8e-11 | 7.1e-14 m | 0 |
| c07 four tossed, spinning boxes (fresh) | 4.7e-13 | 7.9e-14 m | 0 |

**4. Speed.**

| Workload | Ours | MuJoCo | Ratio (ours / MuJoCo) | Builder |
|---|---|---|---|---|
| Humanoid, MuJoCo profile pyramidal (replayed states; MuJoCo `mj_step − mj_collision`; load 0.8–0.9, 3 rounds) | 25.1–26.1 µs | 18.0–18.2 µs | **1.38–1.45** | 1.4 |
| Humanoid, MuJoCo profile elliptic | 26.1–26.9 µs | 17.7–18.5 µs | 1.41–1.52 | — |
| Humanoid, Forma pyramidal | 57.4–58.2 µs | — | **3.15–3.23** | 3.0 |
| Humanoid, Forma elliptic | 83.4–91.2 µs | — | **4.5–5.2** | 4.8 |
| 100-box pile (nv 600), load 1.4–2.0: Forma elliptic | **1173 ms** | 0.34–0.36 ms (MuJoCo alone, full `mj_step`, Python loop, load 1.1) | ≈ 3,400 | 885 ms |
| Pile, Forma pyramidal | 49.6 ms | — | — | 41.8 ms |
| Pile, MuJoCo profile pyramidal / elliptic | 13.8 / 29.8 ms | — | **≈ 38 / 88** | 11.4 / 23.8 ms |

- Energy on the pile: the Forma profiles never rise (0); the MuJoCo profile tracks MuJoCo's
  own rise (9.2e-3 against 9.6e-3).
- These targets are not met, and the builder says so.

**5. ANYmal C and plane–cylinder.**
- **ANYmal C**, `scene.xml`, from `qpos0`: the builder's figures reproduce exactly. Teacher-forced
  q̈ is 7.94e-10 (elliptic) and 9.80e-12 (pyramidal); the free run is 4.1e-11 / 1.0e-15 m;
  0 count mismatches. Only the feet touch here.
- **Fresh: ANYmal C knocked over**, with a base roll velocity of 7 rad/s. MuJoCo makes 1519
  plane–cylinder, 211 plane–sphere and 197 plane–box contact-steps.
  - Pyramidal: q̈ 6.1e-13, free run 4.2e-13 m, 0 mismatches.
  - Elliptic: its trajectory reaches a leg-on-leg cylinder–cylinder pair, which the reference
    narrowphase rejects (`Unsupported`; documented as missing).
- **`c08`**: three cylinders tumbling, one condim 4 and one condim 6, 6,300 contact-steps.
  q̈ ≤ 9.0e-13, free run ≤ 8.6e-15 m, 0 mismatches, both cones.

### The three disputed tests (decided on the evidence)

1. **`verify_box_box_contact_sets_match_mujoco`, initial pose: the builder is right.**
   - MuJoCo 4.1.0 itself returns 12 contacts there, 8 of them at dist = 0.0 with
     `exclude = 1`, and `nefc` = 16.
   - My round-2 assertion compared MuJoCo's total (12) with our *active* count.
   - The test now compares (total, active) like for like: (12, 4) against (12, 4), and at step
     150 (13, 13) against (13, 13). It passes.
   - My round-2 description ("drops contacts at exactly dist = 0") was imprecise. MuJoCo keeps
     those contacts but excludes them. The real round-2 difference was the missing fifth
     box–box point.
2. **Determinism hashes: re-recorded after independent confirmation** (row 6). The round-2
   values are kept in the comments.
3. **`verify_contact_energy_tumbling_bodies`: the builder is right.**
   - Split per step from the same state, the contact-free step itself gains energy while
     spinning bodies are in contact: up to 2.0e-2 J in one step, in every profile. This is
     semi-implicit Euler's explicit gyroscopic term (MuJoCo's Euler does the same; round 1,
     §5).
   - The round-2 metric booked that gain to the contact. The test now books to the contact
     only `E(step) − E(contact-free step from the same state)`, summed since the last state
     without contact force.
   - Under that metric the Forma profile never creates energy: elliptic −4.2e-6, pyramidal
     −6.0e-6 (the round-2 metric read +3.0e-4 for pyramidal).
   - The MuJoCo profile is reported: elliptic +4.5e-5, pyramidal +5.2e-3. This metric carries
     a second-order cross term, so for MuJoCo's soft spring it is not a clean creation
     measure; the exact-correction metric gave +1.58e-5, equal to MuJoCo's own.
   - **Separate finding:** the integrator's gain on spinning bodies (Euler, explicit
     gyroscopic term) is real and the same as MuJoCo's. Use the variational integrator or
     implicitfast-with-gyroscopic where it matters.

### What is new

- **Hessian factor cache with rank-one updates: no accuracy loss.**
  - The cache is reset at every assembly. It lives within one solve, with at most 2·nv updates
    per factor and a rebuild on a pivot below 1e-8.
  - On 200 humanoid-fall states, q̈ at the default tolerance against the optimum (tolerance 0)
    is identical between this code (5,746 rank-one updates) and the pre-cache commit
    `f797620`, built in a worktree: Forma pyramidal median 2.4e-11, max 4.8e-8. The MuJoCo
    profile is slightly better with the cache (max 2.1e-13 against 3.4e-13).
  - On 50 pile states (50,879 rank-one updates) the median is better (4.8e-11 against
    2.4e-10).
- **Fixed-point cap of 20: hit, and invisible.**
  - On the humanoid it is never hit (0 of 200 states).
  - On the 100-box pile, Forma pyramidal, it is hit on 2 of 50 states (old code: 1 of 50).
  - On those states q̈ at the default tolerance is up to **1.8e-2 (relative) from the
    optimum** (old code: 3.4e-3).
  - The capped exit is silent: there is no flag and no residual. The only trace is
    `efc.stats.solves == 20`.
- **Joint limits in the Forma profile.**
  - The humanoid-fall rise reproduces: with limits, step rise 1.5e-4 and rise above the
    running minimum 9.6e-4 of \|E₀\|; with limits disabled, 0 / 0.
  - My own pendulum-into-limit case (`verify_forma_joint_limit_passive_and_consistent`) is
    passive. Each bottom-crossing speed stays up to 12 % below a no-limit control. The result
    is bit-identical with and without an unrelated contact elsewhere.
  - The reason: in hard mode a limit enters the convex solve only when the step *starts*
    beyond it (`dist < margin`, margin 0). Otherwise the post-step projection stops the joint
    inelastically.
  - So the humanoid's rise comes from limit rows that start a step already violated, while in
    contact. I did not isolate that path further.

### Overall verdict, contact side

**Mergeable as the engine's contact solve for correctness.** It covers:
- Coulomb-true default friction;
- MuJoCo parity to ≤ 1e-12 on plane, sphere, capsule, box, cylinder and humanoid/ANYmal
  scenes;
- box–box contact sets point for point;
- no energy creation under the engine's profile;
- no allocation per step;
- determinism.

It is **not ready as a production default for large or fast scenes**. Blockers, in order:
1. **Scaling of the dense solve**: 38× MuJoCo at nv = 600 under the MuJoCo profile, and about
   3,400× under the Forma elliptic default. This needs the sparse, island-wise Hessian; the
   builder agrees.
2. **The Forma profile's friction fixed point**: 3–5× MuJoCo on the humanoid, 12–13 convex
   solves per step on piles. And a **silent cap**: expose a status and the bound residual,
   and gate the capped accuracy (1.8e-2 seen).
3. **Narrowphase coverage**: cylinder–cylinder, capsule–box, capsule–cylinder, ellipsoid and
   meshes (the collide track's collider). Until then, only the humanoid and ANYmal C run end
   to end.
4. **Limit rows that start a step violated while in contact** raise energy on the humanoid
   (9.6e-4 of \|E₀\|). A velocity-level limit model in the Forma profile is the lead's
   decision.

The constraint-side failures (`verify_fresh_overconstrained_linkages`,
`verify_dead_centre_acceleration_continuous`) are unchanged and belong to the next round.

---

## Round 2: re-verification at `b08c876`

The verify branch merges the integration head `b08c876` (the builder's `3cb7eb2`), which
contains the builder's fixes, the contact solve (S5) and this harness unchanged. The verifier's
round-1 test files are byte-identical in it.

Conditions for this round:
- **Seeds and models**: seeds are fresh (2027, 77, new LCG seeds in the tests). There are 7
  Menagerie models not used before (UR10e, WX250s, Go1, OMY-3M, Adam Lite, ToddlerBot 2xm,
  Dynamixel 2R), plus the three that failed in round 1 (ALOHA, ANYmal B, Barkour vb).
- **New material**:
  - contact scenes `mjcf/c01–c06`;
  - loader cases `mjcf/d01–d05`;
  - a weld case `mjcf/b08`;
  - `vor.py ctraj` and `vharness ctraj|chash`;
  - `loopdiag/`;
  - `tests/verify_contact.rs`, plus new tests in `verify_mechanisms.rs` and `verify_alloc.rs`.
- **Outputs**: `results/r2/`.
- **Machine**: idle, load 0.4–1.0. The container was replaced between rounds, and this host
  is about 1.5× slower in absolute terms, so each ratio below is measured within the same
  minute.

### R2 summary

| Item | Verdict | Numbers |
|---|---|---|
| 1a Loader fixes beyond the original inputs | **HOLD** | 10 models × 300 states (seed 2027): every quantity ≤ gate, κ up to 3e6. Equality residuals equal MuJoCo exactly (WX250s, ToddlerBot 2xm with 13 equalities, ALOHA). 5 fresh adversarial files match. The 6 round-1 loader tests pass |
| 1b Over-constrained linkages | **DOES NOT HOLD** in a fresh case | Round-1 case: 3.7e-11 m (passes). Fresh 4-crank shaky linkage: residual ≤ 4.9e-11 m (gate met), but **energy grows ×10 in 3 s** (−4.9 J → +42.9 J under RK4, +33.2 J under Euler) while the linkage stays locked (\|q\| < 1e-3 rad). `step_checked` flags 2998/3000 steps; `step` is silent. Consistent redundancy: 0 false reports. An inconsistent pin is reported (rank 4 of 12) |
| 1c Soft weld vs MuJoCo | **HOLDS** | Round-1 case 9.6e-17. Fresh `b08` (welds between moving bodies, `relpose`, `anchor`, `solref`/`solimp`): Euler 1.85e-13 (MuJoCo's one-ulp floor is 1.84e-13), RK4 3.6e-15 |
| 2a Penetration and resting | **HOLDS** | Sphere at rest, MuJoCo profile: penetration = MuJoCo's to the last digit (−3.6718184246e-4 m). Forma: 2.5e-6 m, speed 2.8e-15 |
| 2b Friction cone | **HOLDS WITH LIMITS** | Incline by tilted gravity (μ 0.2/0.6/1.2, tan θ = 1.03μ / 0.97μ), Forma: \|Δa\| ≤ 6.7e-10, creep ≤ 3.2e-7 m/s. 45° push, Forma elliptic: sticks at 0.9 μmg, slides at 1.05 with a within 4.9e-4. **Forma pyramidal** holds up to 1.41 μmg at 45°: the friction set is the square \|fᵢ\| ≤ μf_n, **41 % above Coulomb** (failing test) |
| 2c Stacking | **HOLDS** (Forma) | Staggered 5-box stack, 1 kg/10 kg alternating, 20 s: drift 6.4e-8 m, speed 3.2e-9. MuJoCo profile: 1.6–3.6 cm, 0.9–2.4 mm/s (reported) |
| 2d Energy at impact | **HOLDS** (Forma). MuJoCo profile creates energy, as MuJoCo does | See below |
| 2e Agreement with MuJoCo trajectories | **HOLDS** except box–box | See below |
| 2f Determinism | **HOLDS** | 4 threads equal; debug = release (hashes recorded in the test) for 4 profiles; humanoid contact, 1500 steps, both profiles |
| 2g No allocation per step | **DOES NOT HOLD with contacts** | Forward with replayed contacts: 1 allocation per step (MuJoCo profile; `solver.rs:505`, a row buffer per assembly), 7 per step (Forma; the friction fixed point's `Vec`s, `solver.rs:346–385`). The reference narrowphase adds 1 per call. Contact-free stepping: still 0 (failing test `verify_contact_step_allocations`) |
| 3 Timing, same work | Below | ID 0.73–0.92; constrained forward 1.08–1.10; hard step 2.76–2.89; humanoid contact step 1.38–1.43 |
| 4 Free-floating loop momentum | **Gap confirmed and localised** | ×6132.5 (p), ×3842.5 (L). Cause: a branch switch of the constraint solve within ≈ 3e-5 rad of the dead centre. Not the projection's mass weighting |

### 2d. Energy at impact

`tests/verify_contact.rs`. The metric matters here, so it is stated exactly.
- `E_mod` adds back the integrator's exact free-flight change for every body that carried no
  contact force in the step. For semi-implicit Euler with M constant (free bodies, COM at the
  origin), that change is −½m\|Δv\|² + ½ΔωᵀIΔω.
- Gate: `E_mod` never exceeds its value at the last contact-free state.

I checked two candidate metrics against this one and found both wrong:
- adding ½ΔvᵀMΔv for every body over-credits by v⁺·Δv on any rebound;
- treating zero-force contacts inside the 1 cm speculative band as "in contact" leaves their
  gyroscopic gain uncorrected.

Both produced false positives for the Forma profile.

| Scenes | Forma (gated) | MuJoCo profile (reported) |
|---|---|---|
| 40 random sphere scenes (1–5 spheres, sphere–sphere and sphere–plane, spins to 40 rad/s, h 0.5–4 ms, Euler and implicitfast) | ≤ 5.5e-15 | ≤ 5.5e-15 |
| 20 m/s drop at h = 2 ms (crosses 4× the speculative band in one step) | 0 (penetration 2.2 mm) | 0 (penetration 12.3 cm) |
| 200 rad/s spin, oblique landing | 1.3e-15 | 1.3e-15 |
| 100 kg sphere onto a 10 g sphere resting on the floor | −6.5e-11 (penetration 2.1 cm) | 0 (6.3 cm) |
| 24 tumbling boxes and capsules, including capsule–capsule collisions (friction or frictionless, condim 1/3/4/6, spins to 25 rad/s, h 0.5–2 ms) | ≤ −1.9e-6: **never creates** | elliptic **+1.58e-5**, pyramidal −1.2e-6 |

- The builder's own figures reproduce: Forma −4.16e-5; MuJoCo profile +9.54e-7 / +2.24e-6.
- The harder MuJoCo-profile case (+1.58e-5, 16× the builder's) is a frictionless tumbling
  box. **MuJoCo 4.1.0 itself gives +1.577e-5 on the same scene with the same metric.** The
  parity profile reproduces MuJoCo's own non-passive soft normal model; this is not an engine
  defect.

### 2e. Agreement with MuJoCo trajectories

MuJoCo profile, MuJoCo's accuracy setting (tolerance 0) on both sides, the engine's reference
narrowphase against MuJoCo's collision. `results/r2/contact_parity_mujoco.txt`.

| Scene (both cones) | Teacher-forced q̈ (relative) | Free run, max \|Δq\| |
|---|---|---|
| c01 sphere, spin and roll (condim 6) | ≤ 1.3e-12 | ≤ 7.2e-15 (1.5 s) |
| c02 tumbling capsule (condim 4) | ≤ 5.0e-13 | ≤ 7.0e-15 |
| c03 two spheres colliding, then landing | ≤ 1.2e-12 | ≤ 5.2e-15 |
| c04 tilted box drop | ≤ 1.5e-13 | ≤ 3.1e-15 |
| c05 articulated 2-link arm hitting the floor | ≤ 2.8e-12 | ≤ 1.3e-14 |
| humanoid from keyframes 1 and 2 (fresh initial states) | ≤ 1.9e-12 | ≤ 7.0e-14 (1 s) |
| **c06 three-box stack** | **2.4 (contact sets differ)** | **5.4e-4 m** |

The box stack fails for two reasons:
- the reference narrowphase drops contacts at exactly dist = 0, which MuJoCo keeps (initial
  pose: 4 contacts vs 12);
- MuJoCo's box–box routine adds a fifth, edge point on one pair at step 150 (12 vs 13).

Failing test `verify_box_box_contact_sets_match_mujoco`.

Coverage of real robots is also limited. Go1, A1, Berkeley humanoid and Barkour stop with
`Unsupported` (capsule–box, cylinder–box and mesh pairs; documented). Only the humanoid runs
end to end.

### 3. Timing (same work, idle machine)

`results/r2/timing_*.txt`. µs, ours / MuJoCo C API with sensors disabled; best of 7–9;
2 rounds interleaved.

| | Measured | Ratio | Builder (load 22–31) |
|---|---|---|---|
| Inverse dynamics, same work: humanoid / G1 / Cassie | 2.29–2.56 / 2.61–2.79; 3.31–3.60 / 4.56–4.71; 2.95–2.99 / 3.84–3.93 | **0.88–0.92 / 0.73–0.76 / 0.75–0.78** | 1.04 / 0.77 / 0.45 |
| Cassie constrained forward (12 equality rows), hard / `mj_forward` | 12.3–12.4 / 11.3–11.4 | **1.08–1.10** | 1.36 |
| Cassie hard step (Euler) / `mj_step` | 34.3–35.9 / 12.4 | **2.76–2.89** | 2.88 |
| Cassie soft step / `mj_step` | 17.2–17.5 / 12.4 | 1.38–1.41 | 1.45 |
| Humanoid contact step, replayed MuJoCo states and contacts / `mj_step − mj_collision` | 25.5–26.2 / 18.2–18.5 | **1.38–1.43** | 39.9 / 28.1 = 1.42 |
| Humanoid contact step, own narrowphase / full `mj_step` | 28.7–30.0 / 23.1–23.4 | 1.23–1.30 | — |
| Humanoid contact step, Forma profile | 69.8 (7.8 Newton iterations, 3.5 solves) | 3.8 | 102.8 µs, 3.7 |

The hard step, the contact step and the G1 inverse dynamics reproduce. On this idle machine,
humanoid and Cassie inverse dynamics and Cassie constrained forward are closer to MuJoCo than
the builder measured. The builder's 1.04 (humanoid) and 0.45 (Cassie) are not reproduced; its
measurements were taken under load 22–31. Every gate stated as ≤ 1/3 or < 1.0 still fails.

### 4. Free-floating loop momentum (`constraint_physics::free_floating_loop_momentum_over_100_s`)

The number is confirmed: 100 s under RK4, pinned vs unpinned tree,

| | pinned | tree | ratio |
|---|---|---|---|
| \|Δp\|/\|p\| | 2.597e-8 | 4.235e-12 | **×6132.5** |
| \|ΔL\|/\|L\| | 1.776e-6 | 4.623e-10 | **×3842.5** |

The variational integrator passes.

Localisation (`loopdiag/`, `results/r2/loop_momentum_localisation.txt`):
1. **Not the projection.** Splitting each step, the post-step projections contribute
   1.8e-11 to the summed \|Δp\|/\|p\| over 1e5 steps, against 3.0e-8 from the RK4 update
   (ΔL: 1.2e-9 against 1.2e-6). Suspect (a), a position projection that is not
   mass-weighted, is ruled out.
2. **Concentrated at the dead centre.** 98.6 % of the RK4 contribution comes from ≤ 10
   steps, all within 0.05 rad of the dead centre (cranks along the line of pivots).
3. **The mechanism.**
   - **One step:** at step 6786 the crank is 2.4e-5 rad from the dead centre, and q̈ jumps
     ×9 for that single state.
   - **Sweep:** sweeping the crank angle at consistent velocities (ω, −ω, ω), the solve
     **switches branch within ≈ 3e-5 rad of the dead centre**.
   - **Free base:** crank accelerations go from (−0.053, +0.053, −0.053) to (−1.76, −1.24,
     +0.04) rad/s².
   - **Fixed base:** from 0 to (−0.93, −2.80, +1.31). The constraint force halves.

   The pin rows become near-dependent, and a fixed rank or regularisation decision treats them
   as deficient inside that band. That is suspect (b) in kind, but the threshold is a
   configuration band, not step-dependent. RK4 stages landing in the band carry a spurious
   acceleration into the step. The effect shrinks fast with h (at h = 0.5 ms: 5.1e-10).

Failing test: `verify_dead_centre_acceleration_continuous` (departure 0.93 ω²).

### R2 failing tests (all intended; the engine is unchanged)

| Test | Shows |
|---|---|
| `verify_mechanisms::verify_fresh_overconstrained_linkages` | energy injection on a shaky locked linkage |
| `verify_mechanisms::verify_dead_centre_acceleration_continuous` | cause of the loop momentum gap |
| `verify_contact::verify_forma_pyramidal_coulomb_off_axis` | square friction set, +41 % at 45° |
| `verify_contact::verify_box_box_contact_sets_match_mujoco` | box–box contact sets differ from MuJoCo's |
| `verify_alloc::verify_contact_step_allocations` | allocation per contact step |

The builder's `free_floating_loop_momentum_over_100_s` is `#[ignore]`d with its measured
number in the reason, as marked by the lead. Every other test passes in release:
`results/r2/verify_tests_release.txt`.

### R2 recommendation

Accept:
- the loader fixes;
- the soft weld;
- contact parity with MuJoCo on plane, sphere and capsule scenes and on the humanoid;
- the Forma profile's resting, incline, stacking and energy behaviour (no creation found in
  64 scenes plus three hard impacts);
- determinism.

Conditions:
1. Hard projection must not let velocity accumulate in the first-order null space of a
   locked linkage. A velocity projection with a second-order check, or an energy-bounded
   projection, would do; or plain `step` must report what `step_checked` reports.
2. The dead-centre branch switch: make the near-singular solve continuous (for example a
   consistent regularisation, or keeping the previous active branch).
3. Either give the Forma pyramidal cone Coulomb's limit on the diagonals, or document it as
   an over-approximation of friction.
4. Make the reference narrowphase match MuJoCo for box–box contacts (dist = 0 inclusion and
   edge points), or state that box stacks are not comparable with MuJoCo.
5. Remove the per-step allocations in the contact solve.
6. Restate the timing table on an idle machine. The inverse-dynamics and constrained-forward
   ratios move with load.

---

# Round 1 (at `26e2a32`)

## Summary

| # | Claim | Verdict |
|---|---|---|
| 1 | Model loading = MuJoCo to 1e-12; loud on the unsupported | **HOLDS WITH LIMITS**: 5 silent mis-parses and 1 false rejection |
| 2 | M, bias, forward ≤ 1e-12; ABA∘RNEA | **HOLDS WITH LIMITS**: M and bias hold; solves are κ-limited, as the revised gate says |
| 3 | Contact-free trajectories ≤ 1e-10 over 1 s | **DOES NOT HOLD as written.** The miss is chaos-limited, not a modelling difference |
| 4 | Mechanisms at position level | **HOLDS WITH LIMITS**: residual gates are met by construction; the shaky linkage fails; soft weld ≠ MuJoCo |
| 5 | Conservation | **HOLDS** |
| 6 | Contact solve | **NOT PRESENT on this branch**: unverifiable |
| 7 | Timing vs MuJoCo C API | **DOES NOT HOLD as stated**: the inverse-dynamics comparison is not same-work |
| 8 | Determinism | **HOLDS** (same machine; cross-architecture unverified) |
| 9 | Honesty audit | Gate changes are all documented. Docs are stale, and the slice-1 test was ignored, not red |

---

## 1. Model loading

**(1) Reproduced.** I ran `oracle.py model` and `dyncore s0` on all 12 models of `RESULTS.md`.
- Every row passes, and every worst value equals the builder's table to the digit: humanoid
  8.073e-15, Panda 1.111e-14, Cassie 9.663e-15, URDF arm 4.438e-15, and so on.
- Output: `results/builder_s0_reproduced.txt`.

**(2) Independent.** `vor.py dyn` + `vharness dyn` compare the compiled model and the
dynamics at 300 random states per model (constraints disabled, seed 9):
- model quantities: sizes, `opt`, masses, full inertia, `ipos`, body frames, joint axes,
  anchors, ranges, armature, damping, `qpos0`, `qpos_spring`, **keyframe 0**, actuator gear;
- per state: M, bias, passive force, actuator force, `act_dot`, q̈ (LᵀDL and ABA), inverse
  dynamics, `xpos`, `xquat`, `xipos`.

Builder's 12 models plus 15 other Menagerie models: kinova gen3, xArm7, LEAP hand, A1, OP3,
Apollo, Booster T1, TALOS (κ 1.4e7), ALOHA, ToddlerBot 2xc (13 equality constraints with loops),
Fourier N1, Berkeley humanoid, Z1, Sawyer, Barkour vb.
- **25 of 27 match**: M ≤ 2.1e-15, bias ≤ 4.4e-14, inverse ≤ 3.5e-14, q̈ within
  max(1e-12, 8κε) (worst 5.2e-2 of the bound).
- **ALOHA: silent mis-parse.** The joint attribute `actuatorfrcrange` is accepted and
  ignored. Actuator force is off by 148× relative, and q̈ by 16.7×.
- **Barkour vb: silent mis-parse.** A body with no inertia sources gets `ipos = 0`, where
  MuJoCo uses `ipos = body pos` (0.3176 m). Here it affects only wrenches applied to that body.
- Fail loudly and correctly: Allegro, Robotiq 2F-85 and Stretch (mesh inertia), Skydio X2 and
  Crazyflie (fluid), fruit fly (adhesion), MS-Human-700 (muscle), SoftFoot (spatial tendon),
  Shadow DEX-EE (`refquat`).
- **Rejected but valid: ANYmal B.** A geom inherits `euler` from its default class and sets
  `quat` itself. MuJoCo lets the element override the default; the loader errors with "more
  than one orientation specifier".

Adversarial MJCF (`mjcf/`; output `results/adversarial_mjcf.txt`). These match MuJoCo:
- nested defaults and `childclass` on bodies and frames;
- nested `<frame>` with every orientation form; `eulerseq` `zyx`, `XYZ`, `ZXZ`;
  `angle="degree"` on body, joint `ref`/`springref`/`range` and inertial `euler`;
- `fromto` on capsule, cylinder, box and ellipsoid;
- `inertiafromgeom="true"` overriding `<inertial>`; `boundmass`, `boundinertia`, `settotalmass`;
- `<include>` (defaults and a body); non-unit joint axes; free joints inside a rotated frame;
- fixed tendons with filterexact/affine actuators; intvelocity, damper, position
  (`inheritrange`, `timeconst`); integrator dyn with act/ctrl/force limits;
- connect via `site1`/`site2` (equality residual 3e-16 vs MuJoCo);
- joint `polycoef` (7e-14); inactive equality; the `main` class.

These fail loudly, which is correct: mesh-derived inertia, `mocap`, `replicate`,
`springdamper`, weld `torquescale ≠ 1`, site-based weld.

**Defects**, as failing tests in `tests/verify_loader.rs`, each with MuJoCo's value:

| Defect | Effect |
|---|---|
| joint `actuatorfrcrange` ignored | `qfrc_actuator` 2.0 vs MuJoCo 0.5 |
| massless moving body accepted (MuJoCo rejects) | q̈ = 1e15 per newton (floored pivot); also reached through `inertiagrouprange` (a06d) |
| keyframe quaternions not normalised | humanoid key: \|q\| − 1 = 1.7e-7; my a01: 2.3e-2 |
| massless-body `ipos` (MuJoCo: body `pos`) | with `boundmass`: q̈ off 23 % (test); a06: M off 38 % |
| element orientation overriding a default orientation rejected | valid MJCF (Menagerie ANYmal B) fails |
| unlimited ball joint range converted from degrees (MuJoCo keeps it) | stored value only; no dynamic effect |

The builder's S0 harness does not compare keyframes, equality data or `opt`. That is why
the keyframe defect passed the gate.

**(3) Verdict: HOLDS WITH LIMITS.** The 1e-12 round trip holds on the supported subset of
real robots. The claim "fails loudly on what it does not support" does not hold: there are
5 silent mis-parses and 1 false rejection.

## 2. Algorithms

**(1) Reproduced** (`oracle.py states … 1000 4242`, my seed; `results/builder_s1_seed4242.txt`):
- M ≤ 3.2e-16, bias ≤ 7.4e-16, inverse dynamics ≤ 9.5e-15 on all 12 models;
- (a) and (b) pass on all 12;
- (c) fails on `test_arm`: ours 1.34e-12 against MuJoCo's 4.84e-14, 13.8× over (the builder
  measured 5.4×).

Fixed 1e-12 ABA∘RNEA:

| Model | ours | MuJoCo's own round trip | at 1e-12 |
|---|---|---|---|
| Cassie | 1.44e-10 | 1.44e-10 | fails |
| iiwa14 | 2.46e-12 | 1.9e-9 | fails |
| test_arm | 1.34e-12 | — | fails |
| the other 9 | ≤ 4.7e-13 | — | pass |

**(2) Independent.**
- *Harder states* (§1 harness): velocities N(0, σ) with σ up to 30 rad/s, joints at their
  limits, 30 % of ball rotations near π. M, bias and inverse dynamics stay ≤ 4.4e-14 on 27
  models.
- *Fixed 1e-12 on the unconstrained solve*: q̈ exceeds it on
  - Cassie: 1.1e-12;
  - test_arm: 1.6e-12;
  - a15, a free ball-joint chain with mass ratio 2e5: 5.2e-12.

  All are within 8κε.
- *Closed form, not MuJoCo*: `vor.py chain` builds a planar 2–6 link pendulum chain and
  computes the Lagrangian M, bias and q̈ in 50-digit mpmath. Mass ratios go up to 1e12
  (`1e-6,1e6,…`), 60 states each (`results/chain_mpmath.txt`).
  - ours: M ≤ 1.1e-15, bias ≤ 7.7e-15, q̈ ≤ 2.0e-14;
  - MuJoCo: the same to the digit (q̈ on c4x: ours 3.7e-15, MuJoCo 1.9e-15).
- *Where the q̈ gap to MuJoCo comes from* (Cassie, from the builder's own diagnostic lines):
  - our LᵀDL on MuJoCo's (M, f): 1.27e-15 against the exact solve;
  - our LᵀDL on our M: 9.8e-13.

  The solve is fine. M differs by ulps, which κ = 9e6 amplifies.

**(3) Verdict: HOLDS WITH LIMITS.** M, bias and inverse dynamics hold at 1e-12, with margin,
everywhere. Forward and ABA∘RNEA at a fixed 1e-12 do not hold on ill-conditioned models. They
hold under the revised max(1e-12, 8κε) gate, which is conditioning-correct. Gate (c) still fails
on test_arm.

## 3. Integrators and actuators

**(1) Reproduced** with my seed 31: 48 runs, 45 with a valid reference (`results/builder_s2_seed31.txt`).

| Gate | Result |
|---|---|
| Slice-1 1e-10 qpos over 1 s | 16 of 45 runs fail |
| One-ulp line, 3 × MuJoCo's own one-ulp divergence (85/90 q/v checks pass) | 3 runs fail: Cassie RK4 11.3×, Spot RK4 4.3×, Panda Euler 3.5× (qvel) |
| Calibrated line | 90 of 90 pass |
| Teacher-forced (one step from MuJoCo's state, ≤ 8κε) | 45 of 45 pass; the worst Δv is 2.5e-12 (Cassie) |

The builder reported ratios of 1.04–1.82 for the one-ulp line; the exact ratios depend on the seed.

**(2) Independent**, chaos or a real difference?
- `vharness traj` free-runs ours on MuJoCo's recorded controls. `vor.py growth` runs MuJoCo
  against itself after (i) a perturbation the size of the teacher-forced delta and (ii) one
  ulp. All three are sampled every 100 steps.
- On all three failing runs, ours-vs-MuJoCo grows at exactly MuJoCo's self-divergence rate:
  - it stays 2.5–10× above the one-ulp curve;
  - it stays 10–70× below the curve seeded by the teacher-forced delta;
  - it has no secular component.
- Cassie RK4 at steps 100 / 1000 / 2000, max \|Δq\|:

  | Pair | step 100 | step 1000 | step 2000 |
  |---|---|---|---|
  | ours vs MuJoCo | 2.4e-15 | 3.5e-12 | 2.6e-8 |
  | MuJoCo + teacher-forced delta | 1.8e-13 | 2.5e-10 | 1.9e-6 |
  | MuJoCo + 1 ulp | 1.0e-15 | 8.7e-13 | 5.8e-9 |

- Where the run is not chaotic, the free run agrees to roundoff over the whole second:
  - Go2, Shadow and test_arm: ≤ 4.9e-15 on all 4 integrators;
  - iiwa14 and UR5e under native and implicitfast: ≤ 4.0e-15;
  - UR5e RK4: 4.3e-14.

  A systematic per-step difference would accumulate there; none does. The exceptions are
  UR5e Euler (8.9e-3), which has a 1-ulp floor of the same order, and iiwa14 Euler and RK4,
  where MuJoCo itself warns, so there is no reference.
- MuJoCo's Euler and implicitfast give the same energy drift as ours, to 3 digits (see §5).

**(3) Verdict: DOES NOT HOLD** as "≤ 1e-10 over 1 s". The miss is **chaos-limited**. Each
step differs from MuJoCo by κε-sized rounding, which comes from M differing by ulps, and
chaotic models amplify it at MuJoCo's own Lyapunov rate. It is not a formulation difference.
Two consequences:
- No implementation whose M is not bitwise MuJoCo's can meet the one-ulp line.
- The calibrated line is a consistency check, not an accuracy bound: its perturbation is our
  own teacher-forced error.

## 4. Mechanisms at position level

**(1) Reproduced** (`results/builder_s3_gear_loop.txt`):
- `s3gear`: hard 5.530e-10 rad over 10,001 revolutions. Velocity-level 4.41e-9, MuJoCo's
  equality 0.100. Soft mode against MuJoCo 9.1e-13. These are identical to `RESULTS.md`.
- `s3loop`, Cassie at ×1 control with Euler: 1.001e-12 m with 638 steps subdivided, so the
  slice-1 failure is fixed.
- `tests/constraints.rs` passes 7/7 in release and debug.

**(2) Independent** (`tests/verify_mechanisms.rs`, my own MJCF and closed forms):

| Mechanism | Measured |
|---|---|
| Planetary set (sun, ring, planet on carrier), statics τ_r = (r_r/r_s)τ_s | q̈ 1.9e-12; Jᵀλ + Q = 3.1e-15 |
| Planetary, driven 1e5 steps | Willis relation 5.9e-16 relative; coupling residual 1.09–1.24e-10 rad at \|q\| = 5.2e4 rad (one ulp is 1.2e-11) |
| Planetary, torque-free, 100 s | L_z drift 0.0; energy 1.1e-15 (Euler, implicitfast, RK4) |
| Watt II six-bar against my law-of-cosines solution | loop residual 1.0e-12 m; joint angles 2.9–3.1e-12 rad over 85 revolutions; virtual-work statics 5.2e-9 (limited by the difference quotient) |
| Geneva n = 4, free-running | wheel against the closed-form law 1.8e-13 rad (RK4), 1.1e-12 (Euler); energy 5.1e-8 |
| Parallelogram with a redundant third crank | q̈ against θ̈ = −K sin θ 2.2e-14, 1.5e-14 with an exactly duplicated row; 10 s trajectory against the scalar ODE 9.4e-9 rad |
| Slider-crank, l = 2r and l = r(1+1e-4) | residual 1e-12; stays on its branch |
| Slider-crank, l = r (change point) | silently switches to the folded branch (physically admissible); residual 1e-12; no NaN |
| **Shaky parallelogram** (third crank +0.2 %: first-order mobile, second-order locked) | **residual 9.4e-10 m** with Euler and implicitfast (SHAKE not converged on 8 steps); **2.2e-8 m with RK4**, which has no step control; the "locked" linkage creeps 0.8 mrad. **FAILS the 1e-10 m gate** (failing test) |
| Inconsistent constraints (one pin twice, anchors 1 mm apart) | silent least squares: residual 5.0e-4 m, no error, no flag, state finite |

The planetary run reaches \|q\| = 5.2e4 rad, where one ulp is 1.2e-11 rad, so an absolute
1e-10 rad coupling residual cannot be met there. It does meet the 1e-9 rad gear gate.

MuJoCo-soft mode, checked with the builder's own `trajeq` + `s3soft` on my models:
- connect via sites: 1.8e-15;
- joint polynomial: 1.1e-14;
- **weld: 3.9e-2 from step 0.** MuJoCo's rotational residual is the vector part of the error
  quaternion in body axes; the engine uses twice the vector part in world axes. At one state,
  q̈_z differs by 26 % (failing test `verify_soft_weld_matches_mujoco`). The builder verified
  soft mode only on connect (Cassie) and joint (gear).

**(3) Verdict: HOLDS WITH LIMITS.**
- The residual gates (1e-10 m, 1e-9 rad) are met largely *by construction*: a Newton
  projection to `projection_tol = 1e-12` follows every step. They measure whether the
  projection converged, not the dynamics.
- The physics checks pass: closed-form kinematics, statics and Willis, momentum, energy.
- Not met:
  - the gate on a shaky over-constrained linkage (RK4 by 220×);
  - inconsistent constraints get no diagnostic;
  - soft weld ≠ MuJoCo.

## 5. Conservation

**(1) Reproduced** (`results/builder_tests_release.txt`). Suite 11/11 in release and debug.

| Test | Builder | Reproduced |
|---|---|---|
| t05 variational, torque-free | 3.2e-14 | \|Δp\| 3.0e-14, \|ΔL\| 5.9e-14 |
| t05 variational, internal torques | — | 1.0e-13, 3.4e-13 |
| t06 torque-free top | — | 1.2e-12 |
| t07 intermediate-axis flip period | — | 1.1e-12 |
| t08 heavy top | — | 1.2e-8 |

**(2) Independent** (`tests/verify_conservation.rs`):

| Test | Measured |
|---|---|
| Free three-body chain (free, ball, two hinges), internal torques and dampers, variational | \|Δp\|/\|p\| 6.4e-13; \|ΔL\|/\|L\| 2.8e-12 (gates 1e-12 / 1e-9). RK4 4e-5, Euler 9e-2 |
| Tumbling asymmetric body near its intermediate axis, 100 s | RK4: L 1.7e-13, E 2.1e-14; variational: L 3.3e-12, E 1.1e-7; Euler and implicitfast: L 1.2e-2, E 2.5e-2 |
| Heavy top, my parameters (θ = 0.7, ω₃ = 120), steady precession against the closed-form root | RK4: rate 7.9e-10 relative, nutation 9.0e-11 rad; variational: 8.1e-7 (second order) |
| Variational, 4-link chaotic pendulum, 200 s | energy error bounded, with no secular mean drift; scales as h² (3.8e-3 / 7.9e-4 / 2.6e-4 at h = 1 / 0.5 / 0.25 ms) |
| Euler, same pendulum | +110 % in 200 s; MuJoCo's Euler on the same model gives +109.4 %, so this is parity |

**(3) Verdict: HOLDS.**

## 6. Contact solve

The branch has `forma_dyn::contact` only: the `Contact`, `ContactKey` and `ContactSource`
types, 73 lines. Absent from this branch and from every pushed branch:
- a contact solver;
- `RowSrc::Contact`;
- the test `contact_never_creates_energy`.

`claude/world-collide` holds collision detection only.

**Verdict: NOT PRESENT, unverifiable.** The following cannot be accepted until the code is
on a branch:
- parity with MuJoCo ≤ 5e-13;
- the energy claim of the default profile;
- the failing energy test.

## 7. Timing

**(1) and (2).** The builder's `dyncore timing`/`ctiming` and `mjc_timing.c` were interleaved
with my `vtiming.c`.
- Release build, one thread, best of 7–9 repetitions; load 0.1–0.8.
- Each run repeated 2–3 times. The spread was ≤ 5 %.
- Output: `results/timing_*.txt`.

In µs, ours / MuJoCo C API:

| | humanoid | G1 | Cassie |
|---|---|---|---|
| ID: ours (kin + comPos + comVel + RNEA) / `mj_inverse` | 1.49 / 3.68 (0.40) | 2.24 / 6.82 (0.33) | 1.97 / 5.81 (0.34) |
| ID, **same work** (`mj_kinematics + mj_comPos + mj_comVel + mj_rne`) | 1.49 / 1.81 (**0.82**) | 2.24 / 3.21 (**0.70**) | 1.97 / 2.62 (**0.75**) |
| forward (constraints off), MuJoCo with sensors / without | 3.62 / 3.81 / 3.78 | 5.06 / 6.95 / 5.94 | 4.57 / 5.63 / 4.69 |
| step (constraints off), MuJoCo with sensors / without | 4.71 / 4.75 / 4.81 | 7.22 / 9.13 / 8.33 | 5.74 / 6.93 / 5.84 |
| Cassie constrained forward (12 equality rows, Euler): ours hard / soft; MuJoCo with / without sensors | | | 8.2–8.7 / 8.5–8.6; 11.0–11.3 / **7.47–7.50** |
| Cassie constrained step: ours hard Euler / RK4 / soft; `mj_step` with / without sensors | | | **23.5** / 40.3 / 9.6; 9.6–10.1 / 8.55 |

Fairness:
- `mj_inverse` also runs CRB, `factorM`, transmission, passive forces, sensors and the
  constraint stage. Ours does none of these. Against the same work, the inverse-dynamics
  advantage is 1.2–1.4×, not the 2.5–3× the builder's ratio implies.
- G1 and Cassie have sensors, which MuJoCo's timed calls include. With them disabled:
  - constrained forward: ours is **1.09–1.16× slower** than MuJoCo;
  - hard step: 2.7× slower than `mj_step`;
  - contact-free step: roughly parity (humanoid 0.98, G1 0.87, Cassie 0.98).
- The brief's figures cannot be compared with this branch:
  - Cassie constrained forward 12.7–17.6 vs 19.5–21.1 was measured under load ~25;
  - humanoid step 41–43 vs 29–30 is a with-contact number, and there is no contact here.

**(3) Verdict: DOES NOT HOLD as stated.**
- The ratios against `mj_inverse` reproduce (0.33–0.40), but they compare unequal work.
- Same-work inverse dynamics is faster than MuJoCo by 1.2–1.4×.
- Constrained forward is slightly slower than MuJoCo; the hard step is 2.7× slower.

## 8. Determinism

**(1)** `determinism_hash` passes in release and debug.

**(2)** `vharness hash` computes an FNV-1a hash of the state after N steps with LCG controls.
It gives identical hashes for:
- run vs run, debug vs release, and `-C target-cpu=native` (AVX-512 and FMA available);
- humanoid RK4 (2000 steps), humanoid variational, Cassie hard Euler with step subdivision,
  Cassie RK4, G1 implicitfast, and a free ball chain.

No FMA contraction occurs.

**(3) Verdict: HOLDS** on one machine. Bitwise equality across architectures is unverified.

## 9. Honesty audit

Clean:
- `#![forbid(unsafe_code)]`;
- no special case keyed to model names;
- no `#[ignore]` on this branch;
- tolerances are not per model.

Per-step allocation, measured with a counting global allocator: **0 allocations in 7,000
steps**, covering every integrator, hard constraints and limits (`verify_alloc.rs`).

Gates made easier. All are documented in DYNAMICS.md §3.1–3.1.1 with the old numbers kept:
1. S1 forward 1e-12 → max(1e-12, 8κε). For Cassie the bound is 1.6e-8, four orders looser.
   Defensible.
2. S1 "≤ 2 × MuJoCo's error per state" withdrawn after it failed 1000 of 1000 states on Cassie.
3. S2 1e-10 → 3 × MuJoCo's one-ulp divergence. A "calibrated" line was then added whose
   perturbation is our own worst one-step error. As a gate it can no longer fail on chaotic
   amplification.
4. Suite t05: RK4 at h = 0.1 ms → the new variational integrator at h = 1 ms. Legitimate:
   R18 names no integrator.
5. Inverse dynamics "≤ 1 µs" re-read as "RNEA given kinematics".

Inaccuracies found:
- In slice 1, t05 carried `#[ignore = "measured …"]` while `dyn_slice1.md` and `RESULTS.md`
  said `cargo test` "is red on this one test" / "suite 9/10". It was not red.
- `RESULTS.md` and DYNAMICS.md §3.1 still describe slice 1. The code now gives:
  - suite 11/11, not 9/10 with t05 failing;
  - the Cassie Euler loop passes (1.0e-12 m), not fails;
  - hard step 23.5 µs, not 165.6 µs;
  - hash `0xce0d7e584b4017ed`, not `0xe6583ca3fb33548a`.

  The timing tables are against the Python binding. The interim numbers (2.93 / 7.5 µs,
  24.3 µs, 3.2e-14) appear only in the commit message.
- `mjcf.rs` lists cylinders under "fails loudly"; cylinders load and are correct.
- The builder's S0 harness skips keyframes, equality data and options.

Numbers that do reproduce exactly:
- the S0 table;
- gear 5.530e-10;
- suite figures (t01 7.757e-15, t03 4.853e-13, t07 1.136e-12, t08 1.231e-8);
- the Cassie loop 1.001e-12.

## Recommendation

**Accept** the following as verified, with the limits above:
- tree dynamics (S1) and model compilation on the supported MJCF subset;
- position-level mechanisms for regular linkages;
- the variational integrator;
- determinism.

**Do not accept** the following until the conditions are met:
1. **Loader**:
   - implement or reject joint `actuatorfrcrange`;
   - reject massless moving bodies;
   - normalise keyframe quaternions;
   - copy MuJoCo's `ipos` for bodies without inertia sources;
   - accept element orientation overriding a default class.

   The `verify_loader.rs` tests must pass. Extend the S0 harness to keyframes, equality
   data and options.
2. **Constraints**:
   - expose a per-step status (projection or SHAKE not converged; residual after projection;
     rank deficiency or inconsistency) instead of silent least squares;
   - add step control, or a failure report, for RK4 on shaky linkages;
   - fix the soft weld residual, or restrict the MuJoCo-soft claim to connect and joint.
3. **S2**: state the result as "teacher-forced within 8κε; free-run divergence equal to
   MuJoCo's own chaotic amplification", not "≤ 1e-10 over 1 s".
4. **Timing**: publish same-work comparisons, with sensors disabled or matched in MuJoCo,
   and measure on an idle machine.
5. **Contact (S5)**: no claim stands until the solver is on a branch for verification.
6. Bring `RESULTS.md` and DYNAMICS.md §3.1 up to date with the code.

## Commands

```sh
S=<scratch>; V=$S/venv/bin/python; R=<repo>; VR=$R/bench/world/dyncore/verify
bash $R/bench/world/dyncore/fetch_models.sh $S                     # + git -C $S/menagerie sparse-checkout add <robots>
cargo build --release -p forma-dyn --examples
(cd $VR/vharness && cargo build --release)                          # standalone workspace
cd $S
$V -I $VR/vor.py dyn  <xml> 300 9 ref.dyn && $VR/vharness/target/release/vharness dyn <xml> ref.dyn
$V -I $VR/vor.py eqres <xml> 300 6 ref.eq && vharness eqres <xml> ref.eq
$V -I $VR/vor.py chain c6x.xml c6x.ref 60 3 1e-6,1e6,1e-3,1e3,1,1e-6 && vharness chain c6x.xml c6x.ref
vharness traj <xml> oracle/<m>.traj_RK4.dyno 100                    # ours vs MuJoCo curve
$V -I $VR/vor.py growth <xml> oracle/<m>.traj_RK4.dyno <dq> <dv> 100   # MuJoCo self-divergence curve
vharness hash <xml> 2000 RK4                                         # also the debug build
cc -O2 -I$MJ/include $VR/vtiming.c $MJ/libmujoco.so.4.1.0 -Wl,-rpath,$MJ -o vtiming && ./vtiming <xml> [c]
cargo test --release -p forma-dyn --test verify_loader --test verify_mechanisms \
  --test verify_conservation --test verify_alloc -- --nocapture
```

Builder harness, with my seeds: `oracle.py states <xml> 1000 4242`, `oracle.py traj <xml> 1.0 31
… [INTEGRATOR]`, `oracle.py calib`, `dyncore s0|s1|s2|s3gear|s3loop|s3soft|timing|ctiming`.

Failing verification tests, all intended:
- `verify_loader`: 6 of 6;
- `verify_mechanisms::verify_parallelogram_locked_and_inconsistent`: the shaky-linkage
  residual.

Every other `verify_*` test passes.

### Round-2 commands

```sh
$V -I $VR/vor.py ctraj $VR/mjcf/c01_sphere_spin_roll.xml 1.5 elliptic c01.ref && vharness ctraj $VR/mjcf/c01_sphere_spin_roll.xml c01.ref
$V -I $VR/vor.py ctraj mujoco/model/humanoid/humanoid.xml 1.0 pyramidal hum.ref 2 && vharness ctraj mujoco/model/humanoid/humanoid.xml hum.ref
vharness chash mujoco/model/humanoid/humanoid.xml 1500 forma 4        # also with the debug build
$V -I $VR/vor.py dyn menagerie/toddlerbot_2xm/toddlerbot_2xm.xml 300 2027 t.dyn && vharness dyn menagerie/toddlerbot_2xm/toddlerbot_2xm.xml t.dyn
(cd $VR/loopdiag && cargo build --release) && $VR/loopdiag/target/release/loopdiag 1e-3 full 100000 && $VR/loopdiag/target/release/loopdiag sweep
mjc_timing stiming mujoco/model/humanoid/humanoid.xml s.dyno && dyncore s5timing mujoco/model/humanoid/humanoid.xml s.dyno [forma]
vtiming <xml> [c]; dyncore timing <xml>; dyncore ctiming menagerie/agility_cassie/cassie.xml
cargo test --release -p forma-dyn --test verify_contact --test verify_mechanisms --test verify_alloc -- --nocapture
```
