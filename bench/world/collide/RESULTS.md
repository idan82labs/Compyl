# forma-collide: measured results

Gate numbers for stage S4 of `docs/world/DYNAMICS.md` (design: `docs/world/collide.md`). Every
number below was produced by `run_gates.sh` (and, for the mixing table, `oracle.py mixing` +
`collide mixing`) on this machine, a 4-core VM shared with other workers (load average 1.1–2.3
during the timings). Distances are in metres, normals and frames are ∞-norms of component
differences.

The oracle is MuJoCo **4.1.0** (`pip install mujoco==4.1.0`, the version the dynamics core was
verified against), run from a venv and a scratch directory outside the repository; it is never
a dependency. Models come from `bench/world/dyncore/fetch_models.sh` (menagerie `526cc497`,
MuJoCo tag 4.1.0, sha256-checked). Independent referees: closed forms written in the harness
(`examples/collide/closed.rs`), Eberly's point–ellipsoid distance, and a 30-digit mpmath
support-function referee (`oracle.py referee`).

## Reproduce

```bash
python3 -m venv $VENV && $VENV/bin/pip install mujoco==4.1.0 numpy scipy mpmath
bench/world/collide/run_gates.sh $VENV $SCRATCH        # everything below
```

## D2. Candidate pairs equal MuJoCo's

Oracle: every margin set to 1e3 m (compiled body margins 2e3 m) and every shape scaled ×1e3, so
that no geometric filter can hide a pair and every pair overlaps deeply; the set of geom pairs
MuJoCo then reports (and whether each came from an explicit `<pair>`, marked by a sentinel
solref) is compared with `Collider::candidate_pairs_all()`.

| Model | pairs (reference = ours) | result |
|---|---|---|
| humanoid | 159 | PASS |
| Unitree G1 | 579 | PASS |
| Unitree Go2 | 210 | PASS |
| ANYmal C | 592 | PASS |
| Franka Panda | 183 | PASS |
| Unitree H1 | 428 | PASS |
| Shadow hand | 552 | PASS |
| Cassie | 49 | PASS |
| Spot | 62 | PASS |
| KUKA iiwa14 | 396 | PASS |
| UR5e | 21 | PASS |
| 200 random scenes (trees with welds and joints, random contype/conaffinity, explicit pairs, excludes, margins, gaps; 48 with `filterparent` disabled) | 9,866 in total | **200/200 PASS** |

## D4. Narrowphase

### Closed forms, independent of any engine (10⁴ random poses per type, gate 1e-12)

| Pair | distance | normal | result |
|---|---|---|---|
| plane–sphere | 0 | 0 | PASS |
| plane–capsule | 0 | 0 | PASS |
| plane–box | 8.9e-16 | 0 | PASS |
| sphere–sphere | 0 | 0 | PASS |
| sphere–capsule | 4.4e-16 | 4.3e-15 | PASS |
| sphere–box | 0 | 0 | PASS |
| capsule–capsule | 4.4e-16 | 5.7e-13 | PASS |
| box–box: penetrating through the box–box collider the pass uses (default: exact axis) vs the 15 axes; separated through the distance query vs feature enumeration | 1.1e-15 | 3.1e-13 | PASS |
| (box–box collider with MuJoCo's face preference, `box_face_override`) | 1.0e-2 | 1.4e-1 | FAIL (292 normal misses): MuJoCo's heuristic |
| capsule–box, separated, through the capsule–box collider (8,868 poses) | 3.1e-15 | **3.7e-12** | **FAIL, 1 pose** (harness f64 closed form, below) |

(Until slice 2 these two rows were graded through the convex solver, not the colliders the
pass uses; the independent verification pointed that out.)

The miss: core (segment–box) distance 1.04e-3 m, closest features vertex/edge, so the normal is a
difference of nearly equal points; both computations carry ≈ 2e-16 / d. With seed 3 box–box shows
the same kind of miss once (1.1e-12 at 2e-4 m). Closing it needs an extended-precision referee and
normal (double-double); when GJK ends on a Minkowski face the cross-product normal is already used.

### Against MuJoCo, 1,000 random poses per pair type (sizes with ratios up to 1e3 in 20 % of draws)

Analytic and box colliders (transcribed from MuJoCo 4.1): count, position, full frame and
distance, gate 1e-9.

| Pair | contacts | count mismatches | position | frame | distance |
|---|---|---|---|---|---|
| plane–sphere | 946 | 0 | 0 | 0 | 0 |
| plane–capsule | 1,371 | 0 | 0 | 0 | 0 |
| plane–ellipsoid | 810 | 0 | 7.1e-14 | 0 | 2.8e-14 |
| plane–cylinder | 2,442 | 0 | 0 | 0 | 0 |
| plane–box | 2,781 | 0 | 0 | 0 | 0 |
| sphere–sphere | 938 | 0 | 0 | 0 | 0 |
| sphere–capsule | 659 | 0 | 0 | 0 | 0 |
| sphere–cylinder | 748 | 0 | 0 | 0 | 0 |
| sphere–box | 680 | 0 | 0 | 0 | 0 |
| capsule–capsule | 498 | 0 | 0 | 0 | 0 |
| capsule–box | 906 | 0 | 0 | 0 | 0 |
| box–box (manifolds up to 8 points) | 1,554 | 0 | 0 | 0 | 0 |

All PASS; the manifold pairs (box–box, plane–box/capsule/cylinder, capsule–box) reproduce
MuJoCo's points exactly, so the polygons are identical. Scope: the gate runs with `box_face_override = true` and reference
manifolds (`opts_from_flags`); with the defaults box–box is not bit-identical (the independent
verification: 91 of 1,000 fresh poses differ in count; the default takes the exact
least-penetration axis, and the default manifolds are the closed-form patches, S2-B2).

Convex pairs (MuJoCo's `nativeccd`, `ccd_tolerance` 1e-6). "Width" is our two-sided
certificate: the support separation along our own normal (a lower bound on the true signed
distance) against our GJK/EPA upper bound. "Less accurate" counts poses whose certified error
exceeds max(1e-9, the reference's certified error). The solver column compares with MuJoCo's own
signed distance `mj_geomDistance` (recorded per pose in a second run with the same seed).

| Pair | poses with contact | width (max) | less accurate | |ours − mj_geomDistance| max | of which reference > 1e-6 outside our interval | referee (100 poses): |ours − referee|, |ref − referee| |
|---|---|---|---|---|---|---|
| sphere–ellipsoid | 713 | 7.2e-11 | 0 | 5.9e-2 | 151 | 9.5e-13, 5.5e-3 |
| sphere–mesh | 516 | 1.3e-12 | 0 | 7.1e-7 | 0 | 5.8e-9, 3.1e-7 |
| capsule–ellipsoid | 524 | 3.5e-10 | 0 | 3.6e-2 | 74 | 6.4e-6 ‡, 3.6e-2 |
| capsule–cylinder | 554 | 2.0e-9 | 0 | 3.4e-4 | 42 | 1.2e-5 ‡, 1.1e-2 |
| capsule–mesh | 380 | 9.9e-13 | 0 | 9.4e-7 | 0 | 1.7e-5 ‡, 2.3e-3 |
| ellipsoid–ellipsoid | 589 | 7.1e-11 | 0 | 3.9e-1 | 191 | 9.7e-13, 3.2e-3 |
| ellipsoid–cylinder | 575 | 2.9e-10 | 0 | 3.0e-3 | 82 | 3.6e-5 ‡, 2.0e-4 |
| ellipsoid–box | 580 | 2.5e-11 | 0 | 3.1e-4 | 20 | 3.3e-7 ‡, 9.6e-5 |
| ellipsoid–mesh | 394 | 1.4e-11 | 0 | 7.6e-4 | 16 | 1.2e-6 ‡, 5.4e-5 |
| cylinder–cylinder | 617 | 1.6e-9 | 0 | 4.9e-4 | 43 | 1.6e-3 ‡, 1.6e-3 |
| cylinder–box | 570 | 5.9e-12 | 0 | 7.8e-6 | 1 | 4.3e-5 ‡, 4.0e-1 |
| cylinder–mesh | 407 | 6.5e-11 | 0 | 9.7e-7 | 0 | 4.4e-4 ‡, 1.2e-3 |
| box–mesh | 408 | 3.2e-14 | 0 | 3.6e-15 | 0 | 4.5e-3 ‡, 4.5e-3 |
| mesh–mesh | 305 | 1.4e-14 | 0 | 1.4e-14 | 0 | 5.2e-3 ‡, 4.8e-3 |

‡ In every case ours is *above* the referee and within our certificate (min(ours + certificate −
referee) ≥ −7e-15 over all types): the referee's pattern search stalled below the maximum
(support functions of polytopes and cylinder rims have ridges). Where it converges — the smooth
cases sphere–ellipsoid and ellipsoid–ellipsoid, checked also against Eberly's exact distance (ours
1.1e-12, the reference 5.9e-2) — it agrees with ours to 1e-12.

**Gate "convex distance within the reference's tolerance (1e-6)"**: fails *on the reference's
side* — on 0–191 poses per type MuJoCo's own solver answer is more than 1e-6 m outside our
certified interval. **Gate "never less accurate than the reference"**: PASS on all 14 types
(0 poses). Manifolds of convex pairs: contact/no-contact agreement on all poses; point counts
differ on a few poses (plane–mesh 1,878 vs 1,877; capsule–mesh 448 vs 446; box–mesh 567 vs 572;
mesh–mesh 460 vs 464) where the two engines pick different features near the 5.1° alignment
thresholds (see `docs/world/collide.md` §5).

### Robots on a plane and against four boxes (qpos0, keyframes, 200 seeded random configurations)

Geom poses and mesh vertices are MuJoCo's (so both engines collide identical geometry); the
"own path" repeats every configuration through forma-dyn kinematics and our own mesh files.

| Robot | configs | contacts ref / ours | pairs in one set only | analytic mismatches (count, pos, frame, dist) | parameters | convex pairs: ours vs `mj_geomDistance` | own path |
|---|---|---|---|---|---|---|---|
| humanoid | 205 | 984 / 984 | 0 | 0, 0, 0, 0 | 0 | — | poses 1.0e-15, sets equal |
| G1 | 202 | 4,368 / 4,021 (rerun at `4983fac`, reference manifolds; 3,447 at the first report) | 0 | 0, 0, 0, 0 | 0 | 4.9e-5 (1 miss; reference outside our ±6.6e-15 certificate) | 1.1e-15, sets equal |
| Go2 | 202 | 1,588 / 1,588 | 0 | 0, 0, 0, 0 | 0 | 2.1e-6 (1 miss; reference outside ±5e-13) | 7.8e-16, sets equal |
| ANYmal C | 201 | 2,149 / 2,149 | 0 | 0, 0, 0, 0 | 0 | 9.8e-7 | 1.0e-15, sets equal |
| Panda | 202 | 1,377 / 1,367 | 0 | 0, 0, 0, 0 | 0 | 5.6e-17 | 1.6e-15, sets equal |
| H1 (held out) | 201 | 873 / 873 | 0 | 0, 0, 0, 0 | 0 | 2.4e-7 | 1.2e-15, sets equal |
| Spot (held out) | 202 | 1,120 / 1,012 | 0 | 0, 0, 0, 0 | 0 | 7.3e-7 | 5.6e-16, sets equal |
| 10³ primitives | 1 | 898 / 898 | 0 | 0, 6.9e-18, 0, 1.4e-17 | 0 | 6.9e-4 (21 misses, all reference outside our interval) | sets equal |
| 10⁴ primitives | 1 | 8,929 / 8,929 | 0 | 0, 2.2e-16, 0, 2.8e-17 | 0 | 3.2e-3 (135 misses, all reference outside our interval) | sets equal |

The contact-count differences (G1, Panda, Spot) are convex mesh manifolds: the same geom pairs
are in contact, the deepest-point and solver distances agree as stated, the manifolds differ in
point choice (contact polygons differ by up to 0.17–0.22 m Hausdorff on the worst G1/Panda/Spot
pairs; the 4-point sets are not the same, and wrench-space equivalence is **not** claimed for
these). Parameters (`dim`, `friction`, `solref`, `solreffriction`, `solimp`, `includemargin`,
`exclude`) are identical on every matched contact.

### Parameter mixing (1,996 random two-sphere contacts; 1,022 at equal priority, 508 of those with `solmix="series"`, 532 with a direct solref; all three `fricmix`)

| Quantity | max difference | result |
|---|---|---|
| condim | 0 | PASS |
| friction (5) | 0 | PASS |
| solref | 0 | PASS |
| solimp | 0 | PASS |
| includemargin = margin₁ + margin₂ | 0 | PASS |
| exclude = dist ≥ includemargin | 0 mismatches | PASS |

### Degenerate cases (unit tests, `cargo test -p forma-collide`, 19 tests)

Parallel faces (4-point face manifold, exact depth, through both the box and the convex path),
edge–edge crossed cubes (depth to 1e-9 analytic, 1e-12 convex), exactly touching (distance 0
contacts), deeply penetrating and concentric shapes (unit normals, exact depths), size ratios
1e-3 to 1e3 (sphere–box to 1e-15 relative, sphere–ellipsoid to 1e-11 relative against Eberly),
near-parallel capsules (2 contacts below 0.006°, 1 above, exact distance when parallel), plus
mesh readers (OBJ/STL binary and ASCII/MSH agree; malformed files fail), hulls (all points inside,
supports equal brute force, degenerate inputs fail), filtering rules, determinism (identical
bytes), **zero allocations per pass after warm-up** (since slice 2 over 24 moving poses whose
sweep axis changes, every pass counted; until then one static pose, minimum over windows, which
missed an allocation on axis switches), ray casts, clearance, and time of impact.

## D3/D5. Broadphase and speed

Release build, one thread, best of 7 (5 for the large scenes), mean per collision pass over the
same configurations; MuJoCo through its C API (`timing.c`), geom poses computed outside the timed
region for both. Pair counts are ours (MuJoCo exposes none; its broad/narrow split is from its
own timers).

| Scene | ours µs | MuJoCo µs (broad / narrow) | ratio | our box tests / body pairs / narrowphase calls per pass |
|---|---|---|---|---|
| humanoid + plane + 4 boxes | 4.80 | 5.41 (1.4 / 3.8) | **0.89** | 63 / 38 / 7.6 |
| G1 | 113.3 | 91.6 (3.7 / 87.7) | 1.24 | 176 / 66 / 21.0 |
| Go2 | 14.8 | 10.6 (1.3 / 9.2) | 1.39 | 68 / 23 / 6.9 |
| ANYmal C | 26.6 | 13.8 (1.4 / 12.3) | 1.92 | 62 / 19 / 8.4 |
| Panda | 8.79 | 6.87 (1.2 / 5.5) | 1.28 | 46 / 18 / 3.8 |
| H1 | 6.01 | 6.52 (1.6 / 4.7) | **0.92** | 65 / 24 / 4.6 |
| Spot | 16.3 | 13.6 (1.0 / 12.4) | 1.20 | 44 / 17 / 7.1 |
| 10³ mixed primitives | 3,125 | 1,540 (121 / 1,419) | 2.03 | 55,401 / 2,517 / 1,001 |
| 10⁴ mixed primitives | 42,118 | 18,763 (2,481 / 16,280) | 2.24 | 2,642,688 / 26,319 / 10,345 |

Earlier runs at lower load gave MuJoCo 80.3 µs (G1) and 14.5 µs (Go2) and ours 114 / 14.4 µs:
expect ±15 % between runs on this shared machine.

Target "no slower than the reference on robots": **met on the humanoid and H1, not met on G1,
Go2, ANYmal, Panda and Spot (1.2–1.9×)**. Large scenes: 2.0–2.2× slower.

Profile (per-pair-type timing in `collide timing`, callgrind on G1): our broadphase and filters
are 3–8 µs per robot pass (MuJoCo's broadphase 1–4 µs) and 11.7 ms at 10⁴ bodies (MuJoCo 2.5 ms);
the rest is narrowphase, dominated by the convex solver on curved and mesh shapes — G1: mesh–mesh
self-collision pairs 63 %; ANYmal: cylinder–box 95 %; 10⁴ scene: ellipsoid and cylinder pairs
≈ 85 % — because GJK and EPA converge linearly on curved surfaces and we converge to 1e-12 m, not
MuJoCo's 1e-6 (loosening our tolerance to 1e-6 saved 6 % on G1 and 34 % on ANYmal in a separate run; the iteration counts, not the
tolerance, dominate). Optimisations already in: GJK stops once it proves the distance exceeds the
margin; oriented-box midphase; mesh supports by hill climbing seeded from 26 extreme vertices and
warm-started; dense EPA edge table; EPA face heap. Next: accelerated GJK for curved shapes,
closed forms for cylinder pairs, a grid or BVH broadphase for 10⁴ bodies.

## D6. Beyond the reference

* Time of impact (conservative advancement): a 5 mm ball at 1,000 m/s against a 1 cm plate,
  1 ms step — discrete checks at both ends of the step miss; time of impact 5.9e-4 s, within
  1e-14 s of the closed form; a bar spinning at 3,000 rad/s through a post is caught; misses return
  none (unit test `bullet_through_plate`).
* Signed distance and closest points between geoms and bodies (`geom_distance`, `body_distance`),
  certified as in the convex table; ray casts against every shape (unit tests).
* `ContactSource`: since slice 2 the dynamics core's own trait (`forma_dyn::contact`, which also
  owns `Contact` and `ContactKey`), implemented by `Collider`; until then defined here.

## Slice 2

### S2-0. Worst reference error, reproduced with a third referee

`worst_case.py` (in this directory; pose in `cases/ellipsoid_worst.json`) maximises the
support-function separation of the two ellipsoids at 50 digits (Newton on the sphere,
certificate `|p1 - p2 + sd n|` = 4.3e-50, gradient 1.8e-53):

| | signed distance (m) |
|---|---|
| referee (50 digits) | −94.36083721061281663 |
| ours (`collide worstcase`), certified interval | −94.3608372106119759 in [−94.3608372106128286, −94.3608372106119759] |
| MuJoCo 4.1.0 `mj_geomDistance` and contact `dist`, default `ccd_iterations = 35` | −93.9715992713286 (error 0.389 m) |
| MuJoCo, `ccd_iterations = 100` | −94.3608328454136 (error 4.4e-6 m) |
| MuJoCo, `ccd_iterations = 1000` | −94.3608367191366 (error 4.9e-7 m, inside its 1e-6 tolerance) |

The 0.389 m is MuJoCo's iteration cap at its default, not a limit of its algorithm.

Normal misses of the 1e-12 gate (`normal_referee.py`, 40 digits, `cases/normal_misses.jsonl`):
capsule–box at core distance 1.04e-3 m — |ours − exact| = 5.2e-16, |harness f64 closed form −
exact| = 3.3e-12; box–box at 2.1e-4 m — 7.8e-17 vs 1.1e-12. **Verdict: both misses were the
harness's double-precision closed form, not ours.**

### S2-A. Speed against the reference's C API, accurate and fast modes

**Restated at `a807138` (idle machine: load 0.4–1.4 before, 1.0 after; 5 repeats each, min /
median µs per pass; same protocol and configurations; a one-core compile check overlapped
part of the 10⁴ runs).** The table further below is from the first report and does not
reproduce at this head (the independent verification found the same): the certificate fixes
cost ANYmal and Go2 about 20 %.

| scene | ours accurate | ours fast (1e-9) | ours, auto manifolds | MuJoCo 4.1 | accurate / MuJoCo (min) |
|---|---|---|---|---|---|
| humanoid | 4.97 / 5.49 | 4.82 / 4.89 | 5.92 / 5.95 | 5.50 / 5.53 | **0.90** |
| H1 | 6.12 / 6.17 | 6.03 / 6.05 | 6.53 / 6.71 | 6.29 / 6.45 | **0.97** |
| G1 | 97.8 / 106.0 | 111.5 / 112.8 | 225.8 / 238.0 | 78.6 / 79.6 | 1.25 |
| Spot | 16.09 / 16.73 | 16.02 / 16.60 | 47.0 / 49.3 | 12.38 / 16.21 | 1.30 |
| Panda | 9.61 / 9.78 | 9.19 / 9.55 | 20.08 / 20.50 | 6.69 / 6.90 | 1.44 |
| Go2 | 17.18 / 17.46 | 14.81 / 15.18 | 19.46 / 19.49 | 10.73 / 11.31 | 1.60 |
| ANYmal C | 32.87 / 33.85 | 27.31 / 27.70 | 36.39 / 36.45 | 13.86 / 14.14 | 2.37 |
| 10³ mixed primitives | 3,441 / 3,473 | 2,817 / 2,821 | — | 1,444 / 1,519 | 2.38 |
| 10⁴ mixed primitives | 39,616 / 40,962 | 32,432 / 32,775 | — | 17,622 / 17,678 | 2.25 |

**Parity is met on the humanoid and H1 only.** "Accurate" and "fast" use MuJoCo's manifolds
(as the gates do); "auto" is the default closed-form patch manifolds (S2-B2).


Same protocol as D5 (release, one thread, best of 7, MuJoCo through `timing.c`); accurate mode
certifies convex distances to 1e-12 m (default), fast mode (`CollideOptions::fast()`,
`ConvexOptions::fast()`) to 1e-9 m. One run, load 0.6–0.9; the Spot fast-mode figure of that
run (22.2 µs) was an outlier, two reruns gave 14.6 and 14.8 µs, reported below.

| scene | ours accurate µs | ours fast µs | MuJoCo µs | ratio accurate / fast |
|---|---|---|---|---|
| humanoid | 4.94 | 4.95 | 5.26 | **0.94 / 0.94** |
| G1 | 111.4 | 107.7 | 89.8 | 1.24 / 1.20 |
| Go2 | 14.69 | 13.12 | 10.49 | 1.40 / 1.25 |
| ANYmal C | 26.83 | 23.42 | 18.57 | 1.44 / 1.26 |
| Panda | 8.33 | 8.77 | 7.04 | 1.18 / 1.25 |
| H1 | 6.97 | 5.89 | 6.47 | 1.08 / **0.91** |
| Spot | 14.30 | 14.6 | 13.53 | 1.06 / 1.08 |
| 10³ mixed primitives | 3,232 | 2,525 | 1,514 | 2.13 / 1.67 |
| 10⁴ mixed primitives | 42,028 | 32,440 | 17,023 | 2.47 / 1.91 |

**Parity is not met** except on the humanoid (both modes) and H1 (fast mode). What changed in
slice 2 (commit `119a4c2`): EPA with face adjacency (horizon by BFS over neighbours instead of
an edge table), mesh supports seeded from a 6×8×8 cube map of directions, reusable clip
buffers, the fast mode. Instruction counts (callgrind, per pass, ours incl. pose update vs
MuJoCo incl. kinematics): G1 578 k vs 536 k, ANYmal 260 k vs 155 k; EPA ≈ 39 k instructions
per call, our gather (filters + SAP + midphase) ≈ 56 k per ANYmal pass.

#### The four techniques, each measured on its own (sources re-fetched)

Load during these runs: 3.5–4.2 on 4 cores (a verifier fuzz run held 3 cores); instruction
counts (callgrind) are given where load matters.

| technique | source | where measured | result |
|---|---|---|---|
| Uniform grid (spatial hashing), cell = 2 × mean box extent; boxes over 64 cells tested against all | Teschner, Heidelberger, Müller, Pomeranets, Gross, "Optimized Spatial Hashing for Collision Detection of Deformable Objects", VMV 2003, pp. 47–54 | 10⁴ / 10³ mixed primitives, `COLLIDE_GRID_MIN` | 10⁴: box tests 2,642,688 → 131,496; broadphase + filters 10.7 → 6.3 ms; pass 41.0 → 36.7 ms (best of 7, 3 runs each). 10³: sweep faster (404 vs 473 µs). **Kept from 4,096 boxes** (commit `44eb0bc`). |
| Nesterov-accelerated GJK (Alg. 7, normalized directions of Alg. 8, duality-gap switch) | Montaut, Le Lidec, Petrik, Sivic, Carpentier, "Collision Detection Accelerated: An Optimization Perspective", RSS XVIII 2022, arXiv:2205.09663 (reports 1.5–2× fewer iterations in close proximity, worse when distant) | `collide convexstats` on the 1,000-pose pair sets | not a gain: ellipsoid–cylinder 51.6 → 54.8 iterations (penetrating), 8.87 → 11.12 µs; capsule–cylinder 30.7 → 36.5, 4.68 → 4.98 µs (1e-12); same sign at 1e-9. Penetrating pairs are EPA-bound. **Option, off** (`a96eae9`). |
| Per-pair simplex / separating-axis caching across steps | Cameron, "Enhancing GJK: computing minimum and penetration distances between convex polyhedra", ICRA 1997, pp. 3112–3117 | not implemented | the bound on its gain, measured: separated pairs already converge in 2.3–2.9 GJK iterations (convexstats, all six curved pair sets); penetrating pairs are EPA (22–52 iterations at 1e-12), whose certified lower bound needs the polytope rebuilt each step. The timing sets are independent random configurations, where a cache cannot hit. |
| Cylinder closed forms | — | cylinder–box in ANYmal / Go2 (95 % of their narrow phase) | no certified closed form for cylinder–box penetration: the depth is a minimum over the cylinder's rim × box edge/vertex patches of the Minkowski difference (a 2-D problem on the vertex–rim patch), so EPA stays. What is closed-form now is the cylinder's *contact patch* on a plane (S2-B2). Ours: cylinder–box 3.5–4.3 µs per call (ANYmal: 15.4 µs per pass over 4.4 calls). MuJoCo's whole narrow phase on ANYmal is 11.9 µs per pass over 8.4 calls (its per-type split is not measured). |

Also measured: EPA bookkeeping dominates penetrating convex queries (callgrind on 1,000
ellipsoid–cylinder poses: EPA 84 % of instructions, support functions 9 %). Storing each
vertex's rounding pad once cut instructions 333.9 M → 307.5 M (−8 %, `084eff8`); replacing
the lazy heap by a scan over live faces made it 432 M (reverted). At the reference's own
tolerance (`COLLIDE_TOL=1e-6`) we are still 1.24–1.55× MuJoCo (ANYmal 20.5 vs 13.2 µs, Go2
12.4 vs 10.0, G1 96.2 vs 68.1): the gap is per-iteration EPA cost and the gather (ANYmal
broadphase + filters 5.7 µs vs MuJoCo's broadphase 1.4 µs), not the tolerance alone.

### S2-B. Wrench equivalence of manifolds

`collide wrench FILE` (`examples/collide/wrench.rs`). Dense reference: the contact patch is
the projection of the intersection of the two solids onto the contact plane (normal and point
of the first contact); it is sampled on a 64×64 grid refined three times to the bounding box of
the samples found (plus the contact point and one cell), and every manifold point whose normal
line meets both solids with overlapping intervals (or does 1e-6 patch diameters inwards) is
added. Under rigid contact, non-negative normal forces at the manifold points produce exactly
the centres of pressure in the convex hull of the points, so per pose we report, relative to
the patch diameter: **random-pressure coverage** — the farthest centre of pressure of 200
random positive pressure fields `depth·max(0, 1 + g·x)` (|g| ≤ 8/diameter) from the manifold
hull (a moment the patch carries and the manifold cannot); **soundness** — the farthest
manifold point from the patch (a moment the manifold allows and the patch cannot).
**Gate: both ≤ 0.05 of the patch diameter.** Columns: poses beyond the gate (worst coverage,
worst soundness); cost per pose including shape set-up, µs; mean points.

Shallow resting contacts (`oracle.py pairs T1 T2 300 21 FILE 0.005`: body 2 moved until
MuJoCo's signed distance is −0.005 × the smaller bounding radius):

| pair | poses | MuJoCo beyond (cov, sound) | reference mode beyond | **patch mode** beyond (cov, sound) | cost ref / patch µs | points ref / patch |
|---|---|---|---|---|---|---|
| plane–box | 300 | 297 (0.559, 0.000) | 297 | **1** (0.126, 0.000) | 0.20 / 27.7 | 1.0 / 17.0 |
| plane–cylinder | 300 | 290 (0.406, 0.000) | 290 | **0** (0.000, 0.000) | 0.18 / 24.8 | 1.0 / 17.0 |
| plane–capsule | 300 | 299 (0.382, 0.000) | 299 | **0** (0.000, 0.000) | 0.14 / 30.0 | 1.0 / 17.0 |
| plane–ellipsoid | 300 | 300 (0.239, 0.000) | 300 | **0** (0.000, 0.000) | 0.18 / 32.3 | 1.0 / 17.0 |
| plane–mesh | 300 | 294 (0.622, 0.000) | 294 | **0** (0.000, 0.000) | 0.35 / 67.0 | 1.0 / 17.0 |
| sphere–box | 300 | 300 (0.478, 0.000) | 300 | **0** (0.013, 0.000) | 0.18 / 46.1 | 1.0 / 17.0 |
| capsule–capsule | 300 | 300 (0.504, 0.000) | 300 | **0** (0.000, 0.000) | 0.21 / 52.2 | 1.0 / 17.0 |
| capsule–box | 300 | 298 (0.452, 0.000) | 298 | **0** (0.000, 0.000) | 0.61 / 47.9 | 1.1 / 17.1 |
| box–box | 300 | 295 (0.566, 0.000) | 295 | **0** (0.042, 0.000) | 0.33 / 44.5 | 1.0 / 17.0 |
| cylinder–box | 299 | 295 (0.498, 0.000) | 295 | **0** (0.000, 0.000) | 3.92 / 45.5 | 1.1 / 17.0 |
| cylinder–cylinder | 300 | 296 (0.424, 0.000) | 296 | **0** (0.000, 0.000) | 5.26 / 51.4 | 1.0 / 17.0 |
| ellipsoid–box | 300 | 299 (0.485, 0.000) | 299 | **0** (0.048, 0.000) | 5.15 / 55.2 | 1.0 / 17.0 |
| box–mesh | 298 | 277 (0.591, 0.008) | 278 | **1** (0.113, 0.000) | 2.66 / 84.6 | 1.2 / 17.2 |
| mesh–mesh | 298 | 281 (0.611, 0.096) | 282 | **3** (0.613, 0.087) | 3.52 / 124.4 | 1.4 / 17.3 |

Deep random poses (the D4 pose sets, 1,000 per type, penetrating ones): patch mode **0 poses
beyond the gate on all 14 types (8,842 poses)**; MuJoCo's manifolds (and our reference mode,
within ±3 poses) fail on 450–810 per type, with soundness up to 1.33 patch diameters
(capsule–box: points off the patch):

| pair | poses | MuJoCo beyond (cov, sound) | **patch** beyond (cov, sound) | cost ref / patch µs | points ref / patch |
|---|---|---|---|---|---|
| plane–box | 846 | 609 (0.594, 0.000) | **0** (0.034, 0.000) | 0.26 / 37.2 | 2.8 / 16.3 |
| plane–cylinder | 872 | 518 (0.513, 0.000) | **0** (0.000, 0.000) | 0.23 / 32.2 | 2.4 / 16.4 |
| plane–capsule | 816 | 769 (0.432, 0.000) | **0** (0.000, 0.000) | 0.17 / 31.5 | 1.4 / 14.4 |
| plane–ellipsoid | 810 | 810 (0.562, 0.000) | **0** (0.000, 0.000) | 0.16 / 35.0 | 0.8 / 13.8 |
| plane–mesh | 737 | 693 (0.577, 0.000) | **0** (0.000, 0.000) | 0.54 / 74.1 | 1.9 / 13.7 |
| box–box | 585 | 450 (0.603, 0.069) | **0** (0.014, 0.000) | 0.30 / 40.4 | 1.6 / 10.9 |
| capsule–box | 518 | 513 (0.594, 1.333) | **0** (0.000, 0.000) | 0.67 / 34.6 | 0.9 / 9.2 |
| sphere–box | 680 | 680 (0.600, 0.000) | **0** (0.000, 0.000) | 0.16 / 43.0 | 0.7 / 11.6 |
| cylinder–box | 570 | 567 (0.603, 0.013) | **0** (0.000, 0.000) | 3.08 / 36.3 | 0.6 / 9.7 |
| box–mesh | 408 | 403 (0.668, 0.138) | **0** (0.012, 0.000) | 1.67 / 42.8 | 0.6 / 7.1 |
| mesh–mesh | 305 | 302 (0.659, 0.169) | **0** (0.008, 0.000) | 2.23 / 51.3 | 0.5 / 5.3 |
| cylinder–cylinder | 617 | 617 (0.688, 0.060) | **0** (0.000, 0.000) | 4.81 / 39.1 | 0.7 / 10.5 |
| capsule–capsule | 498 | 498 (0.565, 0.000) | **0** (0.000, 0.000) | 0.20 / 33.8 | 0.5 / 8.5 |
| ellipsoid–box | 580 | 580 (0.716, 0.424) | **0** (0.000, 0.000) | 4.45 / 43.2 | 0.6 / 9.9 |

(Mean points include the separated poses of each set, which have no or one contact.)

The 5 shallow failures of patch mode: 4 are sliver patches (aspect > 20) whose corner falls
between rays (coverage 0.11–0.13); 1 mesh–mesh pose falls back to the reference manifold
because no interior point of the patch was found (coverage 0.61) — that pose's reference point
itself lies 0.087 patch diameters off the patch.

### S2-B. Temporal coherence (`collide coherence 10000`, `examples/collide/coherence.rs`)

Three boxes (half sizes 0.2×0.15×0.05, 0.12×0.1×0.04, 0.08×0.06×0.03) on a plane, 1e-4 m
penetration per interface, posed kinematically for 10⁴ steps of 1 ms with per-step noise
(translation σ 1e-6 m, rotation σ 1e-5 rad). Sliding: bottom box at 1 m/s, middle box ±3 cm at
0.5 Hz on it, top box one full yaw turn. Flicker: Hausdorff jump of the point set (lower body's
frame) above `10·b + 1e-9 m`, `b` the largest material-point displacement of the relative pose.

| scenario | interface | reference: flicker / count changes / max jump ÷ limit | patch: flicker / count changes / max jump ÷ limit |
|---|---|---|---|
| resting | plane–box0 | 0 / 0 / 0.099 | **0** / 0 / 0.109 |
| resting | box0–box1 | 0 / 0 / 0.092 | **0** / 0 / 0.176 |
| resting | box1–box2 | 0 / 0 / 0.093 | **0** / 0 / 0.116 |
| sliding | plane–box0 | 0 / 0 / 0.100 | **0** / 0 / 0.100 |
| sliding | box0–box1 | 0 / 0 / 0.100 | **0** / 0 / 0.106 |
| sliding | box1–box2 | 0 / 26 / 0.041 | **0** / 26 / 0.347 |

The 26 count changes are the reference box–box manifold gaining/losing a clipped vertex while
the top box yaws; patch mode keeps those reference points (they are polytope corners of the
patch), so it inherits the count changes, without a position jump.

### S2-B2. Closed-form patch manifolds, the default (`ManifoldMode::Auto`, `src/exact.rs`)

Box and convex mesh on a plane: vertices below the plane plus edge crossings (exact). Capsule
and cylinder on a plane: the patch's support points along 16 world-fixed in-plane directions,
in closed form (exact points on the patch boundary; the reference contacts are kept). Box–box
and box–mesh: vertices of the intersection polytope (clipping, GJK for corners, triangle BVH
and silhouette filter on meshes), their 2-D hull with the exact local overlap. Every other
pair keeps MuJoCo's manifold. Commit `4983fac`.

Wrench gate (same referee and gate as S2-B; `collide wrench`), auto mode, poses beyond the
gate, worst (point-load coverage, random-pressure coverage, soundness):

| pair | shallow poses | auto beyond (worst) | deep poses | auto beyond (worst) | MuJoCo beyond shallow / deep |
|---|---|---|---|---|---|
| plane–box | 300 | **0** (0.000, 0.000, 0.000) | 846 | **0** (0.000, 0.000, 0.000) | 297 / 607 |
| plane–cylinder | 300 | **0** (0.041, 0.010, 0.000) | 872 | **0** (0.037, 0.002, 0.000) | 290 / 519 |
| plane–capsule | 300 | **0** (0.024, 0.000, 0.000) | 816 | **0** (0.031, 0.000, 0.000) | 299 / 765 |
| plane–mesh | 300 | **0** (0.000, 0.000, 0.000) | 737 | **0** (0.044, 0.000, 0.000) | 294 / 694 |
| box–box | 300 | **0** (0.000, 0.000, 0.000) | 585 | **0** (0.000, 0.000, 0.000) | 295 / 454 |
| box–mesh | 298 | **0** (0.000, 0.000, 0.000) | 408 | **0** (0.000, 0.000, 0.000) | 277 / 402 |

Coherence gate (S2-B protocol, 10⁴ steps): auto mode 0 flicker steps on all six interfaces
(resting and sliding; plane–box 8 points, box–box 4), max jump / limit ≤ 0.100.

**Cost gate (≤ 2× the reference manifold): met for plane–box; plane–mesh and box–mesh within
a factor 1.25–2.7 depending on the run; missed for box–box, plane–capsule, plane–cylinder.**
Narrow phase per pose, shapes built beforehand, 20 repetitions, minimum of 5 timings, µs
(shallow set / deep set; load ≈ 3.7, so repeated runs of the same reference vary, e.g.
plane–mesh deep 0.150–0.414 µs):

| pair | reference | auto | auto / reference |
|---|---|---|---|
| plane–box (commit after `4983fac`: written straight to the output) | 0.030 / 0.039 | 0.029 / 0.038 | **0.94 / 0.97** |
| plane–cylinder | 0.014 / 0.025 | 0.311 / 0.366 | 23.0 / 14.6 |
| plane–capsule | 0.013 / 0.014 | 0.150 / 0.139 | 11.8 / 9.9 |
| plane–mesh | 0.077 / 0.150 | 0.096 / 0.408 | **1.25** / 2.72 (1.68 in the run of `4983fac`) |
| box–box | 0.166 / 0.120 | 0.725 / 0.863 | 4.36 / 7.21 |
| box–mesh | 1.968 / 1.417 | 4.479 / 3.029 | 2.28 / 2.14 |

The primitive references cost 11–40 ns (one or two contacts written); a capsule or cylinder
patch writes 16 boundary points, each a closed form with a square root. Whole collision passes, reference / auto manifolds, µs (robots on a plane and four
boxes, the D4 random configurations; load ≈ 3.7): humanoid 4.63 / 5.59, H1 5.71 / 6.23, Go2
14.97 / 16.93, ANYmal 26.63 / 30.37, Panda 8.23 / 18.27, G1 88.77 / 188.61, Spot 14.76 / 44.40.
The mesh robots' extra cost is box–mesh pairs in configurations that bury links deep in the
floor boxes (hundreds of intersection vertices per pair).

### S2-C. Beyond the reference: CCD, height fields, SDFs, triangle meshes, decomposition

None of these has a MuJoCo 4.1 counterpart reachable through the dynamics core (its loader
rejects `hfield` and `sdf`; MuJoCo collides meshes through their hulls), so the gates are
closed forms and independent algorithms.

**Continuous collision** (`collide ccd 10000`, `examples/collide/ccd.rs`): 10,000 bullets
(spheres 0.5–5 mm, capsules, 0.5 mm-thick plates, flat convex meshes) at 300 m/s, up to 80°
off the normal, spinning up to 2,000 rad/s, against a 1 mm sheet, one 1 ms step (0.3 m of
travel; both step ends are clear of the sheet), aims over ±0.55 m so some pass beside it.
Truth: signed distance sampled every 2 µm of travel. **8,423 crossings, 0 missed**, 0 impacts
later than the first sampled penetration, 0 impacts without a sampled penetration; time of
impact 54 µs per bullet (conservative advancement; spin makes it iterate).

**Height fields** (`collide hfield 4000`; `src/hfield.rs`): planar fields (flat and tilted,
21×31 cells) against 3,000 smooth shapes and 1,000 boxes within 5 cm or ≤ 1 % deep: deepest /
closest distance vs the exact plane distance, max 7.5e-13 m (smooth), 4.5e-17 m (boxes); random
16×16 field, 655 separated spheres vs the exact triangulated-surface distance (BVH mesh, below)
minus radius: max 8.3e-17 m; 1.5 µs per query. Before the top-face rule, 10 of 1,000 boxes
were off by up to 1.9e-4 m (minimal translation through an internal prism wall).

**Signed-distance fields** (`collide sdf 2000`; `src/sdf.rs`): sphere field vs spheres
(2.2e-16 m) and boxes (2.9e-15 m), torus field vs spheres (2.8e-16 m) and capsules
(3.0e-13 m, segment referee); 297 µs per query (15 starts of conditional gradient +
projected gradient; not optimised).

**Triangle meshes with a BVH** (`collide trimesh 10000`; `src/trimesh.rs`), on a 4,096-triangle
torus: point distance bit-equal to all-triangle closed form on 10,000 points (2.0 µs vs 31.5 µs;
48.9 triangles tested), 5.6e-17 m from the convex solver on every triangle; winding-number
inside/outside 0 errors on 1,938 points ≥ 1 cm from the surface (winding number), and the
pseudo-normal test agrees with the winding number on all 10,000 points; sphere–mesh distance 1.1e-16 m
from point distance − radius (17.6 µs); mesh–mesh (4,096 × 1,024 triangles, 30 poses): equal to
all pairs to 1e-12 m, 3.0 ms vs 939 ms (9,390 of 4.2 M pairs tested).

**Convex decomposition with a certified bound** (`collide decompose`; `src/decompose.rs`) of
the same torus; the union of hulls must contain the solid (20,000 inside points) and the
certified excess bound must not be below 50,000 sampled points of the union:

| tolerance | hulls | certified bound | sampled excess | solid points outside the union | time |
|---|---|---|---|---|---|
| 20 mm | 20 | 11.2 mm | 8.0 mm | 0 | 0.6 s |
| 10 mm | 32 | 9.1 mm | 7.5 mm | 0 | 1.5 s |
| 5 mm | 116 | 4.4 mm | 3.1 mm | 0 | 55.3 s |

The algorithm's inside test is the angle-weighted pseudo-normal of the closest feature
(O(log n)); the gate's is the winding number (independent; the two agree on all 10,000 points
of the triangle-mesh gate, near-surface ones included).

### S2-D. Batched environments (`collide batch`, `src/batch.rs`)

G1 scene of D5 (plane and four boxes; that harness's scene), environment `e` in recorded
configuration `e mod 202`, geom poses environment-major; one collider per thread; 4-core VM:

| environments | 1 thread: µs per pass (per environment) | 4 threads: µs per pass (per environment) | contacts | bit-identical to one collider |
|---|---|---|---|---|
| 1 | 8.1 (8.08) | 8.0 (7.96) | 1 | yes |
| 64 | 5,892 (92.1) | 1,959 (30.6) | 1,123 | yes (both) |
| 4,096 | 383,210 (93.6) | 97,030 (23.7) | 69,349 | yes (both) |

42,214 environment-passes per second on 4 threads (3.95× one thread). Determinism across
thread counts is also a unit test (1, 2, 3, 8 threads). Not done: a component-major (SoA)
layout and SIMD across environments; scoped threads are spawned per call (one worker runs on
the calling thread without allocating).

## Independent verification (red team) and the fixes

The verification of head 2ff12a2 (`docs/world/evidence/collide/VERIFY.md`, harness
`bench/world/collide/verify/`, merged unchanged) filed 9 failing tests and a certificate fuzz.
All 9 tests pass now (`cd bench/world/collide/verify && cargo test --release`). Fixes, each its
own commit, with before → after:

| # | defect | fix | before → after |
|---|---|---|---|
| 1 | certificate wrong on deep/aligned overlaps (GJK lower bound started at 0; EPA skipped or "touching ± tol") | lower bound starts at −∞ with the rounding of a tiny `v`; EPA answers only when its polytope encloses the origin (expanding outside faces first), faces certified, supports padded; queries in a frame centred on shape 1; non-convex bipyramid not flipped; closed-form sphere queries (not ellipsoids) | verifier fuzz (seeds 11, 12; 50,000 pairs each): seed 11 at 2ff12a2 2,638 violations / 451 gross → 0 / 0, seed 12 → 0 / 0; own adversarial fuzz (`collide certfuzz`) 10⁶ pairs: 0 violations |
| 2 | time of impact tunnels (grazing 1000 m/s bullet → None at the cap) | advance on the normal-projected approach speed; never "no impact" at the cap | test fails → passes; CCD gate 0 misses, 54 → 15.5 µs per bullet |
| 3 | level mesh-on-mesh gets 1 point; ellipsoid upright on a box gets none | aligned-face fallback for polytopes; (the ellipsoid case was #1) | level mesh–mesh CoP p95 112 mm → 1.40 mm (MuJoCo 5.75 mm), CoP outside support 5/18 → 0/18 |
| 4 | flags not read from the model; contact/constraint disable ignored | `Model::opt` flags; disabled → no candidates | covered by `filtering_rules`; harness checks model flags = MuJoCo's |
| 5 | allocation when the sweep axis switches | in-place, non-allocating rebuild | 36 → 0 allocations in 72 moving passes |
| 6 | OBJ vertices without faces dropped | kept, as MuJoCo does | test fails → passes |
| 7 | gates made easier | closed forms through the colliders used; box–box exact axis by default (MuJoCo's face preference as an option); symmetric deep-penetration test | box–box deepest point 1.0e-2 → 1.1e-15 m |
| 8 | claims | restated below and in `docs/world/collide.md` | — |
| 9 | interface | `forma_dyn::contact::{Contact, ContactKey, ContactSource}` re-exported, `From<CollideError> for DynError` | — |

Certificates are honest but not always narrow: on the verifier's fuzz the widest interval is
1.2e3 m (capsule–cylinder, deep regime; shapes up to 1e4 m), from deep poses where EPA cannot
start from GJK's simplex and the query reports GJK's interval `[lower, |v|]`. Adversarial
fuzz (2 × 10⁵ pairs): certificates wider than 1e-6 × size — sphere families 0, aligned box–box
44 of 40,000, capsule–box 0.

Still failing, reported: `deep_penetration_in_symmetric_poses`, case "capsule coaxial in a
cylinder": the interval contains the truth but is 5.1e-5 m wide (the minimal translation is a
circle of directions and EPA's lower bound converges slowly); the test asserts 1e-9 m and fails.

The verifier's static centre-of-pressure study on the current head (`py/claim5.py`, 150 poses
per class, ours / MuJoCo, CoP error p95): box–box 52.4 / 49.8 mm (max 102.7 / 79.0), mesh–box
39.6 / 39.6, mesh–mesh 44.6 / 37.5 (max 100.2 / 49.3), mesh–plane 47.9 / 44.5 (max 88.5 / 53.5),
cylinder–box 21.4 / 21.4, capsule–box 30.6 / 30.6; level poses equal or better than MuJoCo. On
tilted poses the reference-mode manifolds (one or two points, as MuJoCo's) do **not** meet "CoP
error ≤ MuJoCo's" on box–box, mesh–mesh and mesh–plane (p95 and max); patch mode, which passes
the wrench gate, is the remedy and is not yet cheap enough to be the default.

Rerun with the closed-form default (`6a19201`, `collide-verify narrow` now uses `Auto`; same
poses, ours / MuJoCo, CoP error p95 (max)): box–box 46.7 / 49.8 mm (65.6 / 79.0) — **now ≤
MuJoCo**; mesh–plane 43.9 / 44.5 (53.5 / 53.5) — **now ≤ MuJoCo**; mesh–box 48.9 / 39.6
(69.2 / 53.5) at `6a19201`, where reference points off the patch were dropped; since the next
commit they are moved onto the patch polygon with their depth: mesh–box 39.61 / 39.59
(53.49 / 53.47), median 19.70 / 19.46 — **0.02 mm above MuJoCo at p95, i.e. not ≤**
(box–box, mesh–plane unchanged; wrench and coherence gates unchanged: 0 / 0); mesh–mesh 44.6 / 37.5
(100.2 / 49.3), cylinder–box and capsule–box unchanged (no closed form; reference manifold);
level poses unchanged. The study weights each contact by its own penetration (a penalty-solver
proxy): the closed forms' boundary points have depth 0 there (exactly: the patch boundary), so
they carry no weight in this metric. **Correction:** they carry no load in MuJoCo either — a
contact with `dist` ≥ its margin is excluded from the constraints (the `exclude` rule of our
mixing gate), so at margin 0 a boundary point at depth 0 is inactive; the earlier claim that
MuJoCo-style soft constraints load them was wrong.

Fix (next commit): `exact::activate` gives each closed-form point shallower than half the
overlap at the manifold's centre that depth (the overlap is concave along the segment to the
centre, so this is a lower bound of the overlap halfway back; the general patch mode uses the
same rule). Same 150-pose study, ours / MuJoCo: **CoP error p95 box–box 21.9 / 49.8 mm,
mesh–box 22.1 / 39.6, mesh–plane 20.0 / 44.5** (max 29.0 / 79.0, 30.5 / 53.5, 24.9 / 53.5);
true CoP outside our support polygon 0 / 0 / 0 (MuJoCo 79 / 80 / 92). The verifier's static
equilibrium check (`claim5.py equil`, μ = 1), bodies that truly rest but whose contact set
cannot hold them, ours / MuJoCo: **box–box 1 / 20, mesh–box 0 / 14, mesh–plane 0 / 21**, 0 false
holds; unchanged where there is no closed form: cylinder–box 7 / 7, capsule–box 31 / 31.

Mesh–mesh closed form (next commits; intersection polytope by clipping, local to the overlap
of the two meshes' bounds, at most 4,000 candidate-triangle products, else the reference
manifold): wrench gate 0 / 298 shallow and 0 / 305 deep poses beyond the gate (worst
point-load coverage 0.027); CoP error p95 **22.8 / 37.5 mm** (max 31.1 / 49.3), true CoP outside
our polygon 0 (MuJoCo 86); static equilibrium false tips **0 / 16**. Narrow phase 2.7–2.8× the
reference manifold (5.1 / 1.8 µs deep, 10.4 / 3.9 µs shallow). Auto passes: G1 289 µs, Spot
54 µs (reference manifolds ≈ 98 / 16 µs). Cost: one line–shape overlap per manifold (a ray per shape; O(faces) on a
mesh): G1 / Spot / Panda auto passes 234 / 54 / 22 µs (loaded, ≈ 3).
