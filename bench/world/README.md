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
| `python verify_blend.py --blend X.blend --truth rig.truth.json --task task.json --out DIR [--label L]` | verify any animated `.blend` (engine output included). Writes `DIR/metrics.json` and `DIR/overlay.npz`, prints a summary |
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

**Extraction.** For each frame: `frame_set`, evaluated body vertices (world), pose-bone world matrices for the truth
roles, segment CoMs from truth `com_local` on the owner bone, scene meshes (excluding the body, the rig, anything
skinned to it, hidden objects and `wb_marker` decals). Each scene object is split into connected components treated as
convex polytopes (scipy hull planes); non-convex components are hull-approximated and listed in `info.hull_approx_objects`.

**Conventions.** u = −g/|g| from `task.json` (declared gravity; mismatch with the scene's gravity is reported).
BW = M·|g|. Contact: body point within 5 mm of a surface (signed gap ≤ 5 mm, inside counts). Flight: no body vertex in
contact. Impact frames = ±1 frame around flight boundaries (excluded from M5, M7u, M11). Derivatives: central
differences of the exact keyed data, no smoothing [verifier choice; R3 suggests Savitzky–Golay for noisy imports].

**Verdict rule** (fixed before any run): run verdict = FAIL if any applicable metric FAILs, else WARN if any WARNs, else
PASS. `key_verdict` = the same rule over the scenario's R3 §6 key metrics plus M13. `score_r3` = Π(1 / 0.9 / 0.5).

| ID | metric | formula | thresholds | source |
|---|---|---|---|---|
| M1 | foot skate | sole points; ground-contact phase = run of h ≤ 5 mm lasting ≥ 100 ms; per phase drift D = ‖Π⊥(p_end − p_start)‖; mean per-frame tangential step (mm/frame @30 fps) | PASS D ≤ 1 cm and mean ≤ 0.5; WARN D ≤ 2 cm; FAIL > 2 cm | R3 §4. **Deviation:** R3 labels contact as h ≤ 5 mm AND v ≤ 0.1 m/s, which by construction cannot see a foot sliding faster than 0.1 m/s (calibration C3b reads 0). Phases use height only; speed only colours planted (green) / sliding (red). The R3-strict mean is also reported |
| M2 | penetration | depth = escape distance of body vertices inside scene components; max, mean, % vertices > 1 mm inside | PASS ≤ 5 mm; WARN ≤ 2 cm; FAIL > 2 cm or > 1% inside | R3 §4. Depth saturates at the distance to the nearest face (half the smallest box dimension) |
| M3 | float | whole-body flight phases whose CoM is not ballistic (mean residual > 20% BW); reported gap = min body-to-scene distance (face-plane lower bound) | PASS ≤ 5 mm; WARN ≤ 3 cm; FAIL > 3 cm or any such phase > 50 ms | R3 §4 (whole-body part only; per-contact float needs declared contacts, which imported motion lacks) |
| M4 | ballistic | e = ‖c̈ − g‖/|g| on interior flight frames | PASS ≤ 5%; WARN ≤ 20%; FAIL > 20% | R3 §4 (Rempe) |
| M5 | ZMP margin | F = Σ mᵢ(aᵢ − g) − F_props; moment about the lowest contact point; ZMP solved in the plane ⊥ u; margin = signed distance to the hull of contact vertices | PASS ≥ 1 cm; WARN ≥ −2 cm; FAIL < −5 cm, or < −2 cm for ≥ max(2 frames, 50 ms) | R3 §4/§5.2. [Approximation] point-mass segments (rotational inertia neglected) |
| M7u | unilaterality | contact frame with F·u ≤ 0 (ground must pull) | any → FAIL | R3 §4 M7 (unilaterality clause only; full residual M7 needs the CWC solve) |
| M8 | peak GRF | F·u / BW over contact frames; landing window = 0.4 s after a flight ≥ 0.1 s | walk/stand ≤ 1.6, landing ≤ 4.5, else WARN; > 6 FAIL | R3 §4 |
| M11 | pops | per-joint relative angular velocity; spike if > max(6 × rolling median (±0.5 s), 8 rad/s) or > 25 rad/s; pelvis/hand velocity jump > 15 m/s² (0.5 m/s per frame @30 fps) | any → FAIL | R3 §4; 8 rad/s floor [verifier choice] so a still joint's tiny median does not turn noise into spikes |
| M13 | task | walk/jump: pelvis to goal (tolerance from task), both feet within ±2 cm of the declared support and not embedded, waypoints ≤ 0.3 m, heading error ≤ tolerance; sit: ≥ 1 s window with seat vertices within ±3 cm of the seat, standing at the end; touch: hand-to-object gap; push: displacement error; carry: box at place point, resting on the target | hands PASS ≤ 2 cm / FAIL > 5 cm; pelvis–seat ≤ 3 cm; positions ≤ tol / ≤ 2 tol | R3 §4 |
| M14 | gait vs gravity | Fr = v̄²/(g·L) over locomotion frames (pelvis speed > 0.3 m/s, 0.5 s smoothing); walk = no flight; Kram Fr_tr(g) | walk with Fr > 1 FAIL; > Fr_tr WARN; body height ∉ [0.5, 2.5] m FAIL | R3 §4 / §1.2.2 |
| M15 | props | (a) moves without body contact; (b) at rest unsupported ≥ 3 frames; (c) moving unsupported with hands > 1 cm away; (d) prop–scene penetration > 5 mm | (a)–(c) FAIL; (d) WARN | R3 §4 |

Not implemented (reported as such, never as PASS): M6 friction/CWC, M7 full residual, M9 joint limits, M10 torques,
M12 self-collision, M16 capture point.

**Outputs.** `metrics.json` (`forma-world-bench/metrics@1`): verdict, key verdict, score, rule text, per-metric
`{id, verdict, value, unit, limit, worst_frames, message, details}`, info (props, hull approximations, gravity check),
timing. `overlay.npz`: sole points + planted/sliding state, penetration mask, CoM, ZMP margin, per-frame series.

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

* The canned clip is synthetic. With zero mismatch (CLIP control) it plants its feet but its ZMP leaves the support
  polygon by > 2 cm on ~40% of steady walking frames, so M5 on walking scenarios does not separate B0 from B1.
* B0's abrupt starts/stops (constant-speed root, rule 1) and the 0.25 s cross-fades dominate several maxima (M1, M2,
  M5, M11) on every walking scenario; `results/baseline_motion.md` §4 separates steady-state numbers.
* Scene geometry is a union of convex pieces; outside distances are face-plane lower bounds (exact in face regions).
* ZMP uses point masses; multi-level contacts use the lowest contact plane and the hull of all contacts.
* M2 counts feet inside geometry as contact for M1, so a buried foot also "skates" (S3 B0 M1 = 1.8 m).
