# World-Bench T4 — independent motion verification (Track V1)

This directory is the referee. It builds the benchmark scenes, the naive baselines B0/B1 of R3 §6, and a verifier
that measures motion quality from **Blender's own evaluated data** (`scene.frame_set` → evaluated mesh vertices and
pose-bone matrices). It does not read or import anything from the engine (`crates/forma-world/src/{motion,lint,rig,sim}`);
every formula below was written from R3 §4/§6/§9 and textbook mechanics.

All Python. Requires the `bpy` 5.x module, numpy, scipy, Pillow and ffmpeg. Everything generated goes under the
scratch root defined in `common/paths.py`; only `results/*.json|md` and a curated `evidence/baseline/` are tracked.

## Entry points

| command | what it does |
|---|---|
| `python run_baselines.py [--stages rigs,scenes,baselines,verify,render,compose,calib,report,curate] [--jobs 4] [--seeds 0] [--extra-seeds 1,2]` | full pipeline: fixtures → scenes → B0/B1 (+ controls) → verify → evidence → `results/baseline_motion.{json,md}` and `results/calibration.{json,md}` |
| `python verify_blend.py --blend X.blend --truth rig.truth.json --task task.json --out DIR [--label L] [--source planned\|captured] [--x-cache FILE]` | verify any animated `.blend` (engine output included). Writes `DIR/metrics.json` and `DIR/overlay.npz`, prints a summary. Default profile `planned` |
| `python compose.py --runs DIR_A DIR_B [DIR_C] --captions B0 B1 engine --out DIR` | side-by-side of evidence dirs: stacked sheets/strobes, hstacked mp4 |
| `python render/evidence.py --blend X --task T --out DIR [--overlay DIR/overlay.npz] [--hero F1,F2]` | contact sheet (3×2, frame + time burnt in), side strobe, mp4, Cycles hero frames |
| `python rigs/build_rig.py --style mixamo\|rigify\|unreal\|generic [--variant child] --out DIR` | rig fixture `.blend` + truth JSON |
| `python scenarios/build.py --scenario S3_stairs_up --rig mixamo --seed 0 --rigs-dir DIR --out DIR` | scenario `.blend` + engine-agnostic `task.json` |
| `python baselines/run.py --scene DIR --mode B0\|B1\|B0DEF\|HOLD\|CLIP --out DIR` | apply a baseline/control, save `run.blend` |
| `python verifier/calibrate.py --rigs-dir DIR --out results/` | synthetic known-answer calibration |

The engine is verified exactly like a baseline: render its `.blend` for the same `task.json`, then run
`verify_blend.py` with the fixture's truth JSON. The truth JSON is **verifier-only** (it is how the referee knows the
soles, segment masses and roles); `task.json` is what a motion system may read.

## Fixtures (`rigs/`)

Humanoid 1.75 m / 73 kg (child: 1.20 m / 23 kg), Z-up, facing −Y, T-pose (Unreal: A-pose arms), skinned capsule body
(1354 vertices) with shoes whose sole is a separate slab (bottom at z = 0, 1.9 cm thick). Styles: (a) Mixamo names,
(b) Rigify-generated rig (mesh bound to `DEF-*`), (c) Unreal names with a `root` bone, twist bones and A-pose,
(d) meaningless names (`Bone.NNN`, random rolls), plus a child variant of (a). Proportions: de Leva (1996) segment
lengths/masses as tabulated in R3 §3.1; the child reuses adult mass fractions [estimate, flagged in the truth JSON].
Truth JSON: role → bones, sole vertex sets (heel/ball/toe per side), hand and seat vertices, per-part vertex lists,
de Leva segment masses with CoM attached to the owning deform bone, rest measurements.

## Scenarios (`scenarios/`)

The 12 scenarios of R3 §6 (S12 split into Earth and Moon): S1 flat walk 6 m; S2 corner (3 m, 3 m) then 180° turn;
S3/S4 stairs up/down (5 × 0.17 m risers, 0.28 m treads, 1.5 m landing); S5 0.25 m log; S6 chair 0.45 m seat behind
the character; S7 cup 0.5 m beyond a 0.75 m table edge; S8 jump from a 0.6 m box to 0.9 m ahead; S9 40 kg crate, μ = 0.4,
push 1 m; S10 lunar walk 10 m at g = 1.62; S11 10 kg 0.4 m box from a stand to a table 4 m away; S12 jump onto a
0.4 m box (Earth / Moon). Seed 0 = nominal; other seeds jitter distances/heights (PCG64; spreads in `specs.py`, e.g.
riser ±1.5 cm, seat ±4 cm, box height ±8 cm, crate mass ±10 kg). **Not built:** S9(b) 300 kg (it is a plan-time
refusal test for the engine, B0 cannot express it), S13.

## Baselines (`baselines/`)

**B0** — R3 §6, implemented as written; reads only `task.json`:
1. root moves linearly between waypoints at the start height (terrain ignored) at 1.35 m/s;
2. looping in-place canned walk (0.70 m step, 1.07 s stride) time-scaled so a whole number of cycles spans each
   segment — stride not adapted (S1: 7% speed mismatch);
3. action poses (sit, reach, crouch, extend, tuck, land, push, grab) placed at target transforms, smoothstep-eased
   between keys including jump apexes; 0.25 s pose cross-fade at segment boundaries;
4. no IK, no contact enforcement, no physics; 5. carried props parented to the right hand at grasp, pushed props in
   lockstep with the root; 6. gravity ignored.
Constants: sit hip 0.10 m above the seat point; reach stand-off 0.30 m; push stand-off 0.60 m at 0.6 m/s; carry
stand-off 0.45 m; place stand-off 0.40 m.

The canned clip (`clip.py`) is authored once on the reference skeleton: heel strike 0.33 m ahead of the hip, stance
60%, ball-joint roll after heel-off (toes flat), world-at-rest swing ends, pelvis sway/surge from a periodic
linear-inverted-pendulum solve, hip height = highest step-frequency sinusoid that keeps stance ankles reachable with
|z̈| ≤ 3 m/s². Key poses stand on the ground (hip height solved from the leg angles). Its own quality is measured by the
CLIP control (below) — see the limitation on M5.

**B1** — "game foot-IK" (R3 §6): B0 plus, per frame, (i) during locomotion segments the character capsule follows the
static ground under the root (ray cast, smoothed with τ = 0.08 s); (ii) per foot a downward ray from the animated ankle,
ground offset = hit height − (authored ground + capsule offset); (iii) pelvis lowered by min(0, offsets); (iv) analytic
two-bone IK to the animated ankle + offset, knee kept in its plane. Foot IK is off for airborne key intervals; props are
not traced. [Decision] R3's text says "B0 + foot IK + pelvis lowering" but predicts stairs behaviour that requires the
root to follow the terrain, so the capsule-follow of (i) is included — it is what a typical engine set-up does.

**B0DEF** — R3 §9.10 failure: B0 keys written straight onto Rigify `DEF-*` bones (constraints override them).

**Controls (not baselines):** **HOLD** — idle pose for 3 s at the start (must PASS every physical metric).
**CLIP** — the canned walk at its own natural speed for whole cycles (no mismatch): what the clip alone scores.

Retargeting (`canon.py`): role map by name patterns, Rigify detection (FK controls; IK/FK switch set to FK), or
topology for meaningless names; canonical T-pose frame with per-role alignment; keys written per bone level with
`view_layer.update()` between levels so constraint-driven parents resolve; bulk LINEAR keys. A read-back check compares
the evaluated pose with the intended one (≤ 0.01 mm / 0.06° in all B0/B1 runs).

## Verifier (`verifier/`, `verify_blend.py`)

**Judge version.** Current judge: **v2.0** (`verifier/metrics.py`, `JUDGE_VERSION`); every `metrics.json` carries
`judge_version` and `profile` (schema `forma-world-bench/metrics@2`). Judge v1 is frozen in `verifier/metrics_v1.py`
(kept for the v1 control study); v1 results are kept as `results/*_v1.*`, `controls/results/*_v1.*` and per run as
`<run>/verify_v1/`. Every v1 → v2 change, with its evidence, is listed in `CHANGELOG.md`.

**Profiles** (`--source planned|captured`). `planned` (default; what the benchmark uses) judges planned, noise-free
motion with the R3 §4 thresholds, moved only where real humans physically exceed them (`CHANGELOG.md`). `captured`
adds stated noise allowances for recorded motion (marker-derived rigid soles, fitted floors, a generic mass model);
each allowance is measured on the calibration half of the real-motion control clips and judged on the other half
(`controls/judge_v2.py`, `controls/RESULTS.md` § judge v2).

**Extraction.** For each frame: `frame_set`, evaluated body vertices (world), pose-bone world matrices for the truth
roles, segment CoMs from truth `com_local` on the owner bone, scene meshes (excluding the body, the rig, anything
skinned to it, hidden objects and `wb_marker` decals). Each scene object is split into connected components treated as
convex polytopes (scipy hull planes); non-convex components are hull-approximated and listed in `info.hull_approx_objects`.
`--x-cache FILE` stores the extraction so a judge change re-scores without Blender.

**Conventions (v2).** u = −g/|g| from `task.json` (declared gravity; mismatch with the scene's gravity is reported).
BW = M·|g|.
* *Differentiation.* Positions are low-passed before any derivative: 2nd-order Butterworth run forward and backward
  (zero lag), design cutoff 6/0.802 Hz so the two-pass −3 dB point is **6 Hz** (Winter, *Biomechanics and Motor Control
  of Human Movement*, 4th ed. 2009, §3.4). Used for segment/CoM accelerations (M5, M7u, M8), sole speeds (M1, contact)
  and the joint/effector trend of M11. Time resolution of the derived quantities: 1/(2·6 Hz) = 83 ms (2 frames at 24 fps,
  2.5 at 30 fps); the acceleration response to a velocity kink extends ±0.08–0.10 s. M4 uses no filter (see M4).
* *Foot contact* (per foot, hysteresis): ON when the lowest sole point is at or below the floor, or within
  5 mm and the slowest near-ground sole point moves ≤ 0.5 m/s (raw speed, so heel strike is not delayed); OFF when the
  lowest sole point is > H_OFF (15 mm planned / 25 mm captured) or > 5 mm while moving > 0.5 m/s. A foot that starts the
  clip inside the band and slow starts in contact. Body contact = a foot in contact or any non-sole vertex within 5 mm.
  Flight = no body contact.
* *Excluded frames.* Impact = within T_EDGE = 0.1 s of a flight edge; foot transition = within 0.1 s of a foot-contact
  onset (heel strike) or end (toe-off), per foot; clip ends = first/last 0.1 s (zero-lag filter end effects).

**Verdict rule** (fixed before any run): run verdict = FAIL if any applicable metric FAILs, else WARN if any WARNs, else
PASS. `key_verdict` = the same rule over the scenario's R3 §6 key metrics plus M13. `score_r3` = Π(1 / 0.9 / 0.5).

| ID | metric (v2) | thresholds `planned` | `captured` | source |
|---|---|---|---|---|
| M1 | foot skate, per foot-contact phase ≥ 100 ms. Planted from the first to the last frame at which the foot's pivot (slowest sole point within H_SUP of the ground, 6 Hz speed) is ≤ 0.1 m/s. Drift = sum of the net tangential displacements of the chain of *held* sole points (from each hand-over, the down point that stays down longest): a rolling or pivoting foot keeps each held point fixed, a sliding one does not. A phase that is never slow slides throughout, unless cut by the clip ends (reported, not judged). Mean pivot step (mm/frame @30 fps) | PASS D ≤ 1 cm and mean ≤ 0.5; WARN D ≤ 2 cm; FAIL > 2 cm | 5 / 6 cm, mean ≤ 2.5 | R3 §4 |
| M2 | penetration: escape depth of body vertices inside scene components; max, % vertices > 1 mm inside | PASS ≤ 5 mm; WARN ≤ 2 cm; FAIL > 2 cm or > 1% inside | foot/toe depth − 3.5 cm | R3 §4 |
| M3 | float: judged flights (M4) whose mean residual > 0.20 (captured 0.35); reported gap = min body-to-scene distance | PASS ≤ 5 mm; WARN ≤ 3 cm; FAIL > 3 cm or phase > 50 ms | same | R3 §4 |
| M4 | ballistic: on interior flight frames (first and last flight frame excluded) c̈ = curvature of a least-squares quadratic fitted to the raw CoM of interior flight frames within ±0.1 s; e = ‖c̈ − g‖/|g|. Flights with < 3 interior frames are not judged (reported) | PASS ≤ 0.05; WARN ≤ 0.20; FAIL > 0.20 | 0.20 / 0.35 | R3 §4 (Rempe) |
| M5 | ZMP margin: F = Σ mᵢ(aᵢ − g) − F_props (6 Hz); ZMP in the plane ⊥ u at the lowest support point; support = every sole point within H_SUP (2 cm planned / 2.5 cm captured) of each foot in contact + non-sole vertices within 5 mm; judged where F·u ≥ 0.25 BW, outside impact/foot-transition/clip-end frames; value = worst margin sustained over 83 ms | PASS ≥ 1 cm; WARN ≥ −2 cm; FAIL < −2 cm | PASS ≥ −3 cm, WARN ≥ −6 cm | R3 §4/§5.2. [Approximation] point-mass segments |
| M7u | unilaterality: contact frame (not impact) with F·u ≤ 0 | any → FAIL | same | R3 §4 M7 (clause) |
| M8 | peak GRF: F·u / BW over contact frames; landing window = 0.4 s after a flight ≥ 0.1 s; run = ≥ 2 flights with pelvis speed > 1 m/s | walk/stand ≤ 1.6, run ≤ 3.0, landing ≤ 4.5, else WARN; > 6 FAIL | same | R3 §4; run 3.0 BW: running vertical GRF peaks 2–3 BW (Cavanagh & Lafortune 1980; Nilsson & Thorstensson 1989) |
| M11 | pops: per joint, rotation within one frame not explained by the joint's own 6 Hz motion, ‖ω − ω₆‖/fps; joint speed ‖ω₆‖; pelvis/hand velocity change within one frame not explained by its 6 Hz acceleration. Excluded: impact, foot-transition (shin/foot/toe), clip-end frames | > 12° unexplained, > 25 rad/s, or > 0.35 m/s step → FAIL | toe and hand channels not judged | R3 §4 |
| M13 | task (as v1); N/A when the goal is post-hoc (`goal.post_hoc`, e.g. control clips) | as v1 | same | R3 §4 |
| M14 | gait vs gravity (as v1) | as v1 | same | R3 §4 / §1.2.2 |
| M15 | props (as v1) | as v1 | same | R3 §4 |

Not implemented (reported as such, never as PASS): M6 friction/CWC, M7 full residual, M9 joint limits, M10 torques,
M12 self-collision, M16 capture point.

**Outputs.** `metrics.json` (`forma-world-bench/metrics@2`): judge_version, profile, verdict, key verdict, score, rule
text, per-metric `{id, verdict, value, unit, limit, worst_frames, message, details}`, info (limits and estimator
settings, props, hull approximations, gravity check), timing. `overlay.npz`: sole points + planted/sliding state,
penetration mask, CoM, ZMP margin, per-frame series.

## Calibration (`results/calibration.md`)

Twenty synthetic known-answer cases run through the full Blender → extract → metrics path (free fall on Earth/Moon,
eased jump, planted/sliding feet, sunk/raised body, static stance and accelerating stance ZMP, vertical oscillation GRF,
a one-frame pop vs a smooth raise, resting/teleporting/floating cup, hand gap, Froude). All within stated tolerances;
largest absolute errors: M1 mean 0.0003 mm/frame, M2 0.005 percentage points inside, ZMP 3·10⁻⁵ m, M4 0.0002 BW, M8 9·10⁻⁵ BW, Fr 0.0003; drift, depth, gap and hand-gap cases are exact to 1 mm rounding.

## Evidence (`render/`, `compose.py`)

Workbench renders of every frame (scene camera, 640×360 for rig a), overlays projected by hand from the camera
matrices: green dots = planted contact, red = sliding contact, red vertices = penetration > 5 mm. Contact sheet 3×2 with
frame and time burnt in; orthographic side strobe (body rendered on a transparent layer, alpha ramp); mp4 (libx264);
Cycles 16 spp hero frames for S3/S6/S8. `compose.py` stacks sheets/strobes and hstacks videos B0 | B1 | engine.
Curated copies (rig a: side-by-side sheet, strobe, mp4, heroes; other rigs: side-by-side sheet and strobe) are in
`evidence/baseline/`, everything else is regenerated by `run_baselines.py`.

## Known limitations

* Judge v2 limits (validation in `controls/RESULTS.md` § judge v2, `controls/results/negative_v2.md`):
  flights with < 3 interior frames are not judged by M3/M4 (a 1–2-frame hover is indistinguishable from a hop; S4 B1
  lost such a 1–1.8 cm float verdict); floats inside the contact band (< H_OFF = 15 mm) are invisible to M3; M8 on
  6 Hz kinematics cannot see impact peaks (a 3–4× time-compressed landing reads 5–7 BW, not its true peak); M1 does
  not use load, so an unloaded foot dragged while touching counts as skate; one-frame rotations are caught from ~15°
  (rotation channel; 12° limit, 0.79 response at 30 fps) — a hand/foot moved by the pop is caught earlier through the
  0.35 m/s velocity-step channel.
* The canned clip is synthetic. With zero mismatch (CLIP control) it plants its feet but its ZMP leaves the support
  polygon by > 2 cm on ~40% of steady walking frames (v1), so M5 on walking scenarios does not separate B0 from B1.
* B0's abrupt starts/stops (constant-speed root, rule 1) and the 0.25 s cross-fades dominate several maxima (M1, M2,
  M5, M11) on every walking scenario; `results/baseline_motion.md` §4 separates steady-state numbers.
* Scene geometry is a union of convex pieces; outside distances are face-plane lower bounds (exact in face regions).
* ZMP uses point masses; multi-level contacts use the lowest contact plane and the hull of all contacts.
* M2 counts feet inside geometry as contact for M1, so a buried foot also "skates" (S3 B0 M1 = 1.8 m).
