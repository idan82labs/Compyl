# World-Bench physics referee (T1, T2, T3)

Independent referee for the `forma-world` physics layer. The engine is never asked to grade
itself: a Rust example (`crates/forma-world/examples/bench_physics.rs`) only *generates*
scenes from `(suite, seed[, variant])`, runs the engine and writes one JSON document per
scene. Everything below (analytic values, outcome classes, ground truth, error numbers) is
computed in Python from that JSON against closed forms, MuJoCo 4.1 and trimesh.

## How to run

```sh
bench/world/physics/run_all.sh            # everything, deterministic from seeds
bench/world/physics/run_all.sh t1         # one track: t1 | t2 | t3 | findings (engine repros)
```

Each track is also one command once the engine JSON exists (`run_all.sh` builds it):

```sh
PY=/tmp/claude-0/s/929233847937/scratchpad/work/baseline/venv/bin/python
$PY bench/world/physics/t1.py RAW/t1.jsonl
$PY bench/world/physics/t2.py RAW/t2.jsonl
$PY bench/world/physics/t3.py RAW/t3a.jsonl RAW/t3b.jsonl RAW/t3c.jsonl
```

Raw engine output goes to `$RAW` (default
`/tmp/claude-0/s/929233847937/scratchpad/work/referee/raw`, not committed). Results land in
`results/{t1,t2,t3}.json`, figures in `evidence/`.

## Scene exchange

The engine contract types have no serde derives, so the Rust example hand-builds JSON:
every body's primitive shape (box half extents / sphere radius / capsule radius and core
half length, plus the primitive's centre in the body frame), pose (`p`, `q` as w,x,y,z),
kind, mass, centre of mass, inertia tensor about the COM in body axes, friction,
restitution, the collider the engine chose, mass provenance and notes; gravity; the solver
profile; initial velocities; kinematic drives; and the engine's answer (trajectory or final
poses, verdicts, margins, provenance tag, wall time). The Python side never regenerates a
scene; it rebuilds the same scene from the JSON.

Bodies: boxes go through the production path (`world::finalize_body` on a closed
`world::box_mesh`), so dynamic boxes become `Box` colliders and static boxes become the
engine's static `TriMesh` colliders. Spheres and capsules are built directly with the
contract's primitive colliders and closed-form mass properties (no mesh path exists for an
exact sphere). Profile everywhere: `accurate` (dt 1/240, 4 substeps, h = 1/960,
contacts 60 Hz / static 120 Hz); sleeping disabled in T1 except the stack test.

## MuJoCo mapping (every mapping that differs from MuJoCo defaults)

| Item | Engine | MuJoCo setting used |
|---|---|---|
| Pair friction | geometric mean `sqrt(μa μb)` | explicit `<pair>` per geom pair with `friction = sqrt(μa μb)`; all geoms `contype=conaffinity=0` so only explicit pairs collide (no default `max` combine) |
| Friction cone | Rapier `Simplified` | `cone="elliptic"`, `impratio="10"`, `condim="3"` (no torsional / rolling friction; the engine has none either for rolling) |
| Restitution | arithmetic mean, TGS restitution | **none**: MuJoCo has no restitution coefficient. T2/T3 scenes use e = 0 on the engine side and MuJoCo's default critically damped contact (`solref` 0.02 1). Restitution is compared only against the analytic law in T1 |
| Mass / inertia | from `Body::mass` | `<inertial>` with the same mass, COM and full inertia tensor from the JSON (MuJoCo never derives them) |
| Static bodies | fixed bodies, `TriMesh` colliders for boxes | `box` geoms on the world body (same geometry) |
| Step | dt 1/240, 4 substeps | `timestep = 1/960`, `integrator="implicitfast"` |
| Contact softness | 60 Hz / 120 Hz springs | MuJoCo defaults `solref="0.02 1"`, `solimp` default |

## T1 — engine vs closed form

Tolerances are R4 §3 (not loosened). Measured from the trajectory JSON (240 Hz samples
except where stated).

| Experiment | Closed form | Gate (R4) |
|---|---|---|
| Free fall 1 s (Earth, Moon) | `g t²/2`; engine bias `g t h/2` | `|err − g t h/2| < 1e-9 m` and `|err| ≤ 2.1e-2 m` |
| Projectile 10 m/s at 45°/30° (Earth), 45° (Moon) | range, apex, time of flight | each ≤ 0.5 % |
| Incline slide 30°, μ = 0.5 and 0.9 tanθ (Earth), 0.5 tanθ (Moon) | `a = g(sinθ − μ cosθ)` | ≤ 0.01 m/s² |
| Stick/slip at μ = (0.95, 0.98, 1.02, 1.05)·tanθ | slides iff μ < tanθ | correct verdict; sticking creep < 1 mm over 2 s |
| Rolling sphere 20°, μ 0.8 (Earth, Moon) | `a = 5/7 g sinθ` | ≤ 1 % |
| Restitution e = 0.5, 0.8, 1 m drop | `h(n+1)/h(n) = e²` | ±0.02 absolute on e² (first two bounces) |
| Pendulum period | `4√(I/mgL) K(sin θ0/2)` | not exposed (see below) |
| Tipping angle on a plane tilting 1°/s (box w 0.2, h 0.4, μ 1.5) | `atan(w/h) = 26.565°` | ±1° (R4 #11 edge-balance tolerance applied to the quasi-static tilt) |
| Edge-balance release at θc ± 1°, ± 2° | tips back iff tilt < θc | correct outcome |
| 10 one-metre cubes, μ 0.5, **10 s** | stays upright | drift ≤ 5 mm, sag ≤ 7 mm (R4 #9, 60 Hz contacts; R4 states 5 s, measured here at 10 s) |
| Energy: torque-free brick spun about its intermediate axis, 10 s | `E`, `|L|` constant | drift ≤ 1 % (R4 #13) |
| Momentum: head-on spheres m 1 and 2 kg, e = 1 and 0 | `p` conserved; 1D impact law | `|Δp|/|p| ≤ 1e-9`; post-impact velocities ≤ 2 % |
| Lunar gravity scaling (g = 1.62) | accelerations ∝ g | the Moon cases above pass their own gates, and `a_moon/a_earth` within 1 % of 1.62/9.80665 |

Velocities and angular velocities are finite differences of the recorded poses (central
differences at 240 Hz).

## T2 — cross-engine outcomes (thresholds fixed before any result was looked at)

60 scenes = 5 families × 12 seeds: `stack` (3–6 boxes, random offsets up to 90 % of the
lower half-extent, yaw), `topple` (two boxes released leaning on a bottom edge at 0.6–1.4
× their critical angle), `ramp` (1–3 boxes/spheres/capsules on a 10–40° ramp leading onto a
platform 0.4 m high), `tray` (3–6 random items dropped from 0.25–1.4 m above a walled tray
on a table), `shelf` (4–8 items on a shelf 1 m high, level or tilted 3–12° forward, some
overhanging the front edge). 8 s of simulated time in both engines.

**Per-body outcome** from the final pose (same Python function for both engines), first
match wins:

1. `fell` — the body's lowest point started more than 5 cm above the floor (z = 0) and ends
   less than 2 cm above it.
2. `toppled` — the body axis that started closest to world-up ends more than 45° from
   world-up (capsules: the axis elevation changed by more than 45°; spheres never topple).
3. `slid` — horizontal COM displacement > 0.10 m ("slid off" in the brief's wording).
4. `rests`.

Tray family (orientation at release is arbitrary, so "toppled" is meaningless): `rests` =
ends inside the tray (COM within the tray's inner x/y bounds and below rim + 0.25 m),
`fell` = rule 1, otherwise `slid` (landed on the table or the rim outside the tray).

**Scene-level agreement**: every dynamic body has the same class in both engines.
**Gate: ≥ 95 % scene-level agreement with MuJoCo** (57 of 60). Per-body agreement also
reported. Blender Bullet is report-only.

**Marginal scenes**: each scene also runs in 6 perturbed variants (every dynamic body:
position σ 1 mm per axis, rotation σ 0.5° about a random axis, friction × exp(0.05 N)),
generated in Rust and run in both engines. A scene is *marginal* when any engine gives a
non-unanimous class for any body across nominal + 6 variants. A disagreement in a marginal
scene is expected chaos; one in a clear-cut scene is counted as a suspected engine bug.

## T3 — oracle correctness

**(a) Mass properties**: 34 closed meshes (axis-aligned and rotated boxes, 3/5/6/8-gon
prisms, 10 convex hulls of 8–68 random points, L-shapes, star prisms, tori, a box with an
offset cavity, a box translated to 1e3 m, a 100:1 plate, a tetrahedron, a split-seam box,
an inward-wound box), random density 100–8000 kg/m³. Reference: trimesh 4.x
(`mass`, `center_mass`, `moment_inertia`) and an independent numpy signed-tetrahedron
integration. Frame: both report the inertia tensor **about the centre of mass, expressed in
the mesh's own axes** (the frame the vertices are given in). Errors: mass and volume
relative; COM `|Δc| / bbox diagonal`; inertia `‖ΔI‖_F / ‖I_ref‖_F`.
**Gate: every error ≤ 1e-6** on every mesh.

**(b) Stability oracles vs MuJoCo**: 200 placements, 4 families × 50: `pedestal` (box on a
narrow static column, COM offset around the column edge), `stack` (2–4 boxes, offsets up
to 110 % of the lower half-extent), `overhang` (box over a table edge, overhang fraction
0.3–0.7), `ramp` (box on a 5–40° incline; half are slide tests with tanθ/μ ∈ [0.7, 1.3],
half are topple tests with tanθ/(w/h) ∈ [0.7, 1.3] and high friction).

- Ground truth: MuJoCo rollout of 5 s; **unstable** iff some dynamic body's COM moved more
  than 1 cm or it rotated more than 0.1 rad (the SceneSmith thresholds the engine also
  uses).
- `stable_static` predicts unstable iff its report holds at least one `Fail` finding
  (`TOPPLES`, `SLIDES`, `FLOATING`, `UNSUPPORTED`, `PENETRATES`). `Warn`-only (`FRAGILE`,
  `NEUTRAL`, `STATIC_UNDETERMINED`) counts as stable; abstentions
  (`STATIC_UNDETERMINED`) are counted and reported separately.
- dynamic `stable()` predicts unstable iff some body's majority verdict is not `rests`
  (a `SIM_SLIDES` / `SIM_TOPPLES` / `SIM_FALLS` / `SIM_UNSETTLED` finding). `SIM_CHAOTIC`
  alone does not flip the prediction.
- Positive class = unstable. **Gate: precision ≥ 0.95 and recall ≥ 0.95 for each oracle.**
- Marginal placements: ground truth not unanimous across the nominal placement and 6
  perturbed variants (same perturbation model as T2) in MuJoCo.

**(c) Provenance**: every answer checked (mass/COM/inertia answers, every static and
dynamic finding, every trajectory). Gate: 100 % carry a tag, and no answer whose inputs
are not exact is tagged `exact`: an independent trimesh check (`is_watertight`,
`is_winding_consistent`, non-zero volume) decides whether a mesh's mass may be exact;
simulation-derived answers must be `simulated`; static findings on bodies with estimated
mass must be `estimated`.

## What is not verified

- Pendulum period / joint energy: the `World` contract has no joints (only the raw engine
  escape hatch `Engine::physics_mut`), so it is reported as **not exposed**.
- Restitution against MuJoCo (no restitution coefficient in MuJoCo).
- Concave dynamic bodies (MuJoCo convexifies meshes; the bowl is replaced by a box tray).
- Blender Bullet comparison is report-only. **Not run** in this pass (see Results).

## Results

Generated by `run_all.sh` (all numbers are in `results/*.json`; engine repro outputs in
`results/findings.json`).

| Track | Gate | Result | Verdict |
|---|---|---|---|
| T1 analytic (26 experiments) | R4 tolerances, table above | 26 / 26 within tolerance; pendulum not exposed | **PASS** (with sleeping disabled, see note) |
| T2 scene agreement vs MuJoCo | ≥ 95 % (57/60) | 54 / 60 = **90.0 %**; per-body 224/233 = 96.1 %; clear-cut scenes 48/48 | **FAIL** |
| T3a mass properties, 34 meshes | every error ≤ 1e-6 | pre-registered (vs trimesh / float tets): worst **3.6e-6** (`box_far_translated_1e3`, inertia); adjudicated vs exact rationals: worst 6.9e-16 | **FAIL as registered**; PASS adjudicated (disclosed below) |
| T3b `stable_static`, 200 placements | P, R ≥ 0.95 | P 1.000, R 0.952 (TP 99, FP 0, FN 5, TN 96); 0 abstentions | **PASS** |
| T3b dynamic `stable()`, 200 placements | P, R ≥ 0.95 | P **0.935**, R 0.971 (TP 101, FP 7, FN 3, TN 89) | **FAIL** |
| T3c provenance | 100 % tagged, no non-exact tagged exact | 1575 / 1575 tagged, 0 violations | **PASS** (2 observations) |

Clear-cut subsets (marginal cases removed, for diagnosis only; not the gate):
T3b static P 1.000 / R 0.980, dynamic P 0.960 / R 0.980 (185 placements).

### T1 numbers

Free fall: error minus the expected symplectic-Euler bias `g t h/2` = −2.3e-14 m (Earth and
Moon). Projectile: worst relative error 0.20 % (apex, Earth 30°). Incline acceleration error
≤ 9e-6 m/s²; stick/slip verdicts correct at 0.95/0.98/1.02/1.05·tanθ, sticking creep 7.4e-5 m.
Rolling sphere −0.056 % (Earth), +0.005 % (Moon). Restitution e² errors −0.003/−0.010
(e = 0.5), −0.006/−0.012 (e = 0.8). Tipping on a tilting plane 26.967° vs 26.565° (+0.40°).
Edge balance ±1°, ±2°: all four correct. 10-box stack, 10 s: drift 1.05 mm, sag 6.32 mm.
Torque-free brick 10 s: ΔE 7.1e-5, Δ|L| 4.4e-5. Collisions: momentum error 0, velocities
≤ 1.7e-13 relative. Lunar ratio errors 6e-4 (rolling) and 3e-6 (incline).
Note: T1 runs with sleeping **disabled** (except the stack). With the production default
(sleep on) the near-threshold cases are affected by finding F1 below.

### T2 disagreements (all six are in marginal scenes; no clear-cut disagreement)

| Scene | Body | Ours | MuJoCo | Numbers (ours vs MuJoCo) | Cause |
|---|---|---|---|---|---|
| stack_10 | box1, box2, box3 | rests | fell | disp 0.000/0.001/0.003 m vs 0.29/0.36/0.73 m | box1 static margin +2.5 mm: genuinely marginal |
| stack_11 | box1 | rests | fell | 0.012 m vs 0.264 m | whole-stack margin −22 mm, sub-stack +21.6 mm: collapse order chaotic |
| topple_00 | block1 | rests | toppled | tilt 16° vs 90° | **F1**: frozen by sleeping at 15.7° past critical 14.5° |
| topple_06 | block0 | rests | toppled | tilt 19° vs 90° | **F1** (disappears with sleep off) |
| tray_00 | item0, item3 | fell, slid | slid, rests | item0 disp 1.93 m vs 0.00 m | **F2**: item0 passes the rim with 1.18 mm clearance and is kicked |
| tray_05 | item2 | fell | slid | 1.03 m vs 0.19 m | chaotic multi-body drop |

Diagnostic, same scenes with sleeping disabled (`results/t2_diag_nosleep.json`, not gated):
55 / 60; topple_00 and topple_06 then agree, shelf_00 disagrees.
Evidence: `evidence/t2/disagree_*.png`, `evidence/t2/agree_grid.png`.

### T3b misclassifications

- `stable_static` false negatives: stack_024 (box2 margin 2.2 mm, FRAGILE) and stack_045
  (box1 1.7 mm, FRAGILE) are clear-cut collapses in MuJoCo *and* in the engine's own
  ensemble: positive rigid margins of about 2 mm do not survive soft contacts. stack_027,
  stack_047 and ramp_027 are marginal.
- `stable()` false positives: stack_011/016/017/043 are clear-cut stable (margins ≥ 16 mm,
  MuJoCo moves < 0.5 cm) but the ensemble says slides/topples: **finding F3**.
  pedestal_010, ramp_021 and ramp_040 are marginal.
- `stable()` false negatives: ramp_011 (μ/tanθ 0.956) and ramp_049 are clear-cut slides
  (MuJoCo 75 cm and 106 cm) the ensemble calls rests: consistent with F1 on slow slides.
  ramp_029 is marginal.

Evidence: `evidence/t3/confusion.png`, `evidence/t3/misclassified_{static,dynamic}_1.png`
(every misclassified placement with margins and ensemble counts), `evidence/t3/mass_errors.png`.

### Engine findings (not fixed; each with a minimal repro)

Build first: `cargo build --release -p forma-world --example bench_physics`.

- **F1 Sleeping freezes a non-equilibrium pose.** A 0.2 × 0.4 box released 0.05° and 0.1°
  past its critical tilt (26.565°) ends at 27.0° / 27.5° with sleep on, 90° with sleep off;
  `settle()` answers `rests`, asleep at t = 0.51 s.
  `target/release/examples/bench_physics repro-sleep --out /dev/stdout`
- **F2 Phantom grazing contact (accurate profile).** A sphere (r 0.03) falling past a
  static box edge with 0.25–2 mm horizontal clearance (no geometric contact) picks up
  0.39–0.85 m/s of horizontal speed; nothing at ≥ 3 mm; fast profile ≤ 0.054 m/s; same with
  a `Box` static collider, so not TriMesh-specific.
  `target/release/examples/bench_physics repro-graze --out /dev/stdout`
- **F3 `stable()` ensemble uses the fast profile, which collapses clear-cut stable stacks.**
  With *no perturbation*, a plain `settle` with `SimProfile::fast()` makes stack_043 box2/box3
  topple (and box3/box2 slide in stack_011/016/017); `accurate` and `stiff_stack` say
  `rests` for every body under every perturbation setting.
  `target/release/examples/bench_physics diag-ensemble --family 1 --seed 43 --out /dev/stdout`

### Observations (T3c, not gate failures)

- A mesh of two overlapping closed shells is tagged `exact` but its volume is the sum of
  both shells (double count). The limitation is documented by the engine, but the tag
  overstates certainty.
- A clearly stable scene gets an empty `Report` from both oracles: the "stable" answer
  carries no provenance tag at all (a `Report` has no provenance field).

### Disclosed changes and exclusions

- **Floor size** (before any agreement was judged): the T2/T3 floor was enlarged from
  8 m to 100 m square (half extent 4 → 50 m) after a smoke run showed bodies rolling off its edge in both
  engines. Not a threshold change.
- **T3a adjudicator added after seeing results.** The pre-registered gate failed on
  `box_far_translated_1e3` (inertia error 3.6e-6 vs trimesh). An exact rational
  (`fractions.Fraction`) integration of the same triangles shows the engine at 5.9e-17
  and trimesh's own error at 3.6e-6 (cancellation far from the origin). The pre-registered
  verdict stays FAIL in the table; the adjudicated result is reported beside it.
- Excluded: restitution vs MuJoCo (no coefficient in MuJoCo; T2/T3 use e = 0); concave
  dynamic bodies (bowl replaced by a tray of boxes); pendulum (no joints in the contract).
- Blender Bullet: not run (time); T2 is gated on MuJoCo only, as specified.
