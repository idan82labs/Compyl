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

## Re-verification of head 2d15764 (builder's fixes and slice-2 additions)

Merged the builder's head into this branch first; harness unchanged except new families and
tests. All 9 original failing tests now pass. Then fresh seeds and new input families
(exact concentric, size ratios 1e3–1e6, thin shapes 1e-3, exact quarter-turn alignment, 1e5 m
from the origin), so the result does not rest on cases the builder has seen.

| Item | New adversarial evidence | Verdict |
|---|---|---|
| Certificate | 2 × 50,000 fresh pairs (seed 21 old families, seed 22 new families): **0 violations** (was 5.3 %). Width p50 1e-12 m, p90 1e-10 / 9e-9 m, p99 4e-5 / 1.2e-2 m, max 1.1e3 / **5.9e5 m**; > 1 mm: 0.5 % / 1.5 %; interval straddles a 1 mm margin while the truth decides: 0.40 % / 0.54 % (at 0 margin 2.1 % / 2.2 %) | honest, but in the tail it is honest by being wide: the point estimate still says ≈ 0 m on ~0.9 % of penetrating pairs (207/21,449; 204/24,062) |
| Collision pass on those poses | 36 poses (seed 24, MuJoCo's own poses): **17 get no contact where MuJoCo reports 1–4** (depth 0.27 mm to 80 m: box–cylinder 6.8 mm, mesh–cylinder 0.28 mm, capsule–cylinder 0.97 m, ellipsoid–box 81 m) | **does not hold** — new failing test `collision_pass_misses_contacts_fresh_seed` (data `tests/data/missed_contacts.txt`) |
| Time of impact | rotating plate turning into a 100–2000 m/s ball (new family), grazing to 1e-5 rad: first contact never passed | **holds** (the bound is sound: fixed separating plane) |
| Level manifolds | fresh seed: level mesh–mesh p95 17 mm (MuJoCo 31), outside support 1/23 | **holds** |
| Tilted manifolds, static equilibrium (LP, μ = 1) | bodies that truly rest but whose contact set cannot hold them: ours 16 / 19 / 23 / 14 / 11 / 31 vs MuJoCo 13 / 17 / 18 / 11 / 11 / 31 (box–box, mesh–box, mesh–mesh, mesh–plane, cylinder–box, capsule–box; ~70–100 true rests each); false holds 0 for both | gap real but small relative to MuJoCo's own; not material for level feet, a little more rocking on tilted contacts |
| Model flags | 600/600 random scenes from the model alone; `contact`/`constraint` disabled → 0 contacts | **holds** |
| Allocations | replays of 100 moving poses: 0 on 5 scenes; 0–2 on unseen poses (capacity growth) | **holds** |
| OBJ vertices | unreferenced vertex kept, contact found | **holds** |
| Closed forms / bit-identity | 13 types × 1000 fresh poses, 40 digits: analytic ≤ 1e-12×size; box–box deep exact now. **Box–box is no longer bit-identical to MuJoCo by default** (91/1000 poses differ in count); with `box_face_override` 0 differences on 12 × 1000 fresh poses | holds, if the claim names the switch |
| Speed | old vs new head, same machine, interleaved: G1 108 / 109, Spot 16.3 / 16.3, Go2 14.7 / **17.1**, ANYmal 27.0 / **31.8**, 10³ 3,180 / **3,778** µs. Against MuJoCo (new): humanoid 0.93, H1 0.99, Spot 1.28, Panda 1.37, G1 1.42, Go2 1.61, ANYmal 2.29, 10³ 2.5, 10⁴ 2.5 | fixes cost 17–19 % on convex-heavy scenes; the docs' ANYmal 1.44 / Go2 1.40 do not reproduce |
| Robots | 7 robots, track harness at the new head: pairs equal, analytic identical; counts closer to MuJoCo (G1 4,021 / 4,368) | **holds** |
| `ContactSource` | harness builds against `forma_dyn::contact` | **holds** |
| Batch (C–E) | 37 environments × 41 geoms, threads 1/2/3/4/7/16: identical bytes | **holds** |
| SDF | 300 poses each vs closed forms: sphere–sphere 8.9e-16, sphere–torus 3.3e-16, box–sphere 1.0e-13 | **holds** |
| Triangle mesh | non-convex L-prism, 20,000 points: signed distance exact, 0 sign errors | **holds** |
| Decomposition | L-prism (two boxes): axis-aligned → fails loudly ("degenerate piece") at every setting; rotated → certificate honest (measured excess 3.8e-2 ≤ bound 4.0e-2, 0 uncovered of 50,000) but not converged: 33–256 hulls, bound 4–8 cm | certificate holds; quality poor outside the torus gate |
| Height fields; CCD at 89.99° / 2,000 m/s; BVH mesh–mesh | not reached | untested |

**Updated recommendation: merge with conditions.** Filters, flags, analytic colliders, mixing,
rays, TOI, allocations, determinism, batch, SDF and triangle-mesh distance hold under new inputs.
Blocking: the collision pass must not drop a contact whose certified interval reaches below the
margin (the new failing test passes). Also: restate the speed table at this head, and scope the
box–box bit-identity claim to `box_face_override`.

## Round 3: head e4d23be

Builder's head merged (fast-forward; harness untouched). All 10 earlier failing tests pass.
Fresh fuzz seeds 31 (new families: exact concentric, ratios 1e3–1e6, thin shapes, quarter-turn
alignment, 1e5 m offsets, plus two mesh families not used before: dense near-curved hulls of
60–300 points and 3–32-gon prisms) and 32 (original families), 25,000 pairs each, every pose
also run through MuJoCo 4.1 and the collision pass; disagreements adjudicated by the certified
referee on MuJoCo's own poses. New robots: Unitree Go1, Kinova Gen3 (ANYmal B and Allegro hand
are rejected loudly by the loader).

**Blocker closed: yes** — no contact that MuJoCo or the truth requires is dropped. **But the fix
introduced three new blocking defects** (phantom contacts, over-deep contacts, a call that does not
return); new failing tests below.

| Item | Evidence | Verdict |
|---|---|---|
| Missed contacts | seed 32: 572 pairs where MuJoCo has a contact and ours none — referee: 0 truly penetrating (487 certainly separated: MuJoCo's 1e-6 tolerance; 85 touching within 1e-10). Seed 31: every miss also missed by MuJoCo's own transcribed colliders (capsule–box 33/70, box–box 6, sphere–capsule 1). 60 penetrating pairs that MuJoCo misses are found by ours | **holds** |
| Certificate | 50,000 pairs: 0 violations; point estimate never on the wrong side of 0 (0 of 23,112 penetrating) | **holds** |
| Undecided share (interval straddles the margin) | seed 32: 1.45 % at 0, 2e-4 at 0.1 mm, **4e-5 at 1 mm**; seed 31: 1.4 % at 0, 4.4e-4 at 0.1 mm, **3.6e-4 at 1 mm** | ≤ 1e-4 at 1 mm **only on the original families** |
| Phantom contacts (truth certainly separated, ours active, MuJoCo none) | seed 32: 25 (worst: 1.5 cm box vs a large mesh, 72 µm apart, reported **13.8 mm** deep); seed 31: 8 (worst: cylinder–box **1.45 m apart, reported 2.37 m deep**; ellipsoid–mesh 1.5 mm) | **does not hold** — test `undecided_pairs_get_phantom_deep_contacts` |
| Over-deep contacts (ours > 1 mm deeper than truth, MuJoCo within 1 mm) | seed 32: 11 (cylinder–cylinder 0.07 m reported 11.1 m; touching pair 3.4e-7 m reported 0.30 m); seed 31: 12 (cylinder–cylinder **3.8 mm reported 186 m**); both manifold modes. A further 78 over-deep cases are MuJoCo's own (multiccd manifolds), reproduced | **does not hold** — test `contacts_far_deeper_than_truth` |
| Termination | one pose (24-point hull 87 × 89 × 1,438 m, 1.3 mm box 44 m away, margin 1 mm): `narrow_shapes` runs for minutes; the convex query on it does at any margin | **does not hold** — test `collision_pass_stalls_on_one_pose` |
| Robots (new) | Go1: pairs equal, analytic identical, 2,236 / 2,236 contacts, convex ≤ 7.9e-7 m vs `mj_geomDistance`; Gen3: pairs equal, analytic identical, convex ≤ 3.4e-9 m (counts 965 / 1,419: manifolds) | **holds** |
| Bit-identity | default (`Auto`) differs by design (plane–box/capsule/cylinder 64–69 % of poses, box–box 32 %); `reference()` + `box_face_override`: 0 differences on 12 × 1,000 fresh poses | holds in that configuration only |
| Decomposition (own shapes U, T, cross, stair, bracket with holes, thin-walled box; axis-aligned and rotated) | aligned: union contains the solid on all six; rotated T: **430 / 30,000 interior samples outside every hull, up to 18 cm deep**, while reporting converged with bound 1.9e-8 m; rotated U 2 (4.2 cm), bracket 1; the crate's own inside test agrees with ours on all samples. Hollow box 27–32 hulls, bound 7 cm, not converged | **does not hold** — `tests/decomp_shapes.rs` |
| Speed (reference manifolds, min of 5, load ≈ 1–2) | humanoid 0.96, H1 0.99, G1 1.33, Spot 1.31, Panda 1.42, Go2 1.58, ANYmal 2.28, 10³ 2.40, 10⁴ 2.23 | **reproduces** (within 0.08) — but this is not the default mode |
| `Auto` cost and default-mode speed | auto / reference: G1 2.02, Spot 2.97, Panda 2.07, others 1.04–1.18; default mode against MuJoCo: G1 2.69, Spot 3.90, Panda 2.95 | cost claim reproduces; the restated table describes the non-default mode |
| `Auto` wrench / equilibrium | `Auto`'s boundary points are emitted at distance exactly 0 and therefore `exclude = true` at the default margin (4 of 6 points of a tilted box): no force reaches them. Static-equilibrium LP (active points only), bodies that truly rest but cannot be held: auto 12 / 14 / 23 / 9 / 9 / 17, reference 12 / 15 / 23 / 13 / 9 / 17, MuJoCo 11 / 15 / 16 / 11 / 9 / 17 (box–box, mesh–box, mesh–mesh, mesh–plane, cylinder–box, capsule–box) | wrench gain not delivered under the contract — test `auto_patch_points_are_inactive_at_default_margin`; coherence not re-tested |

**Recommendation: do not merge yet.** The missed-contact blocker is closed, and filters, flags,
analytic colliders, rays, TOI, allocation and determinism stand. But the rule that closed it
("undecided → contact at the deep end") and the convex manifolds now inject phantom and grossly
over-deep contacts (metres on centimetre shapes) that would kick bodies, and one collision call
does not return. Merge when `undecided_pairs_get_phantom_deep_contacts`,
`contacts_far_deeper_than_truth` and `collision_pass_stalls_on_one_pose` pass; the decomposition
and `Auto` findings can follow as conditions.

## Round 3b: heads 450c86c and 7e61948 (`Auto` activation rule, mesh–mesh closed form)

Merged 7e61948 (includes 450c86c). Fresh poses (claim-5 generator, seed 888, 150 per class,
MuJoCo's own poses), static-equilibrium LP at μ = 1 (truth: the centre of mass projects inside the
Winkler patch), and 10 s resting runs under the dynamics core's contact solver
(`forma_dyn::forward::step_with` from the lead's branch c1ddb2b, with this branch's
forma-collide; `dyn/dyn_rest.rs`).

| Class | true rests | MuJoCo false tip / false hold | `Auto` | `Reference` | CoP p95 MuJoCo / `Auto` |
|---|---|---|---|---|---|
| box–box | 65 / 142 | 11 / 0 | **0 / 0** | 11 / 0 | 43.7 / **18.8** mm |
| mesh–box | 71 / 147 | 9 / 1 | **0 / 1** | 13 / 1 | 42.0 / **22.1** mm |
| mesh–mesh | 61 / 144 | 13 / 0 | **0 / 0** | 21 / 0 | 41.1 / **25.3** mm |
| mesh–plane | 75 / 150 | 16 / 0 | **0 / 0** | 19 / 0 | 43.1 / **19.5** mm |
| cylinder–box | 96 / 149 | 8 / 0 | 8 / 0 | 8 / 0 | 22.2 / 22.2 mm (no closed form) |
| capsule–box | 100 / 144 | 34 / 0 | 34 / 0 | 34 / 0 | 35.9 / 35.9 mm (no closed form) |

The one false hold (mesh–box) is shared by MuJoCo and both our modes: a centre of mass within
the 0.5 mm resolution of the reference patch's edge. The test
`auto_patch_points_are_inactive_at_default_margin` now passes (boundary points are active).

Resting 10 s (Δt 2 ms, contacts through the convex solve): box on box, box on plane, mesh foot on
plane, mesh foot on box; released level, 0.5 mm above, and tilted 1°; `Auto` and `Reference`.
All 24 runs come to rest: max |v| after 2 s ≤ 1.6e-12 m/s, max |ω| ≤ 8.1e-11 rad/s, drift over
8 s ≤ 2.8e-15 m, largest rise of mechanical energy ≤ 1.4e-14 J (roundoff). `Auto` is never worse
than `Reference` here. Not tested: sliding, impacts, stacks.

**Verdict on the lead's ruling** ("`Auto` the default only for pair types with a closed form
where it is no worse than the reference"): **supported** for box–box, box–mesh, mesh–mesh and
mesh–plane (equilibrium strictly better than both `Reference` and MuJoCo, CoP error about
halved, no added energy or jitter at rest). Cylinder– and capsule–box have no closed form and
are unchanged. Plane–capsule/cylinder were not in this study.

Still failing at 7e61948 (unchanged by these commits): `undecided_pairs_get_phantom_deep_contacts`,
`contacts_far_deeper_than_truth`, `collision_pass_stalls_on_one_pose`, and
`decomp_shapes` (rotated T / U / bracket). The round-3 recommendation stands: **do not merge
until the first three pass.**
