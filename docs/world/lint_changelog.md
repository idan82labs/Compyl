# Motion lint changelog

`LINT_VERSION` (in `crates/forma-world/src/lint/mod.rs`) is printed in `format_report`'s
header (`MOTION LINT v2 …`) and in `report_json` (`"lint_version"`). Every change that can
move a verdict on the same input bumps it and gets an entry here: metric, what was wrong,
evidence, old → new.

Evidence comes from the positive controls (20 CMU clips, `tests/lint_controls.rs`, at 24 and
120 fps through the imported profile, 6-point sole layout) and the negative controls
(`tests/lint_controls_negative.rs`: injected defects on the checked-in fixtures and on the
analytic mannequin). Shares are PASS / applicable clips; advisory findings are not counted.

## v2

Positive-control PASS share, v1 → v2 (24 fps | 120 fps):

| metric | v1 @24 | v2 @24 | v1 @120 | v2 @120 | status on imported |
|---|---|---|---|---|---|
| M1 skate | 1/20 | 17/20 | 0/20 | 15/20 | not yet (85 % / 75 %); see below |
| M2 penetration | 0/20 | 19/20 | 0/20 | 19/20 | sound (allowance) |
| M3 float | 11/20 | 20/20 | 9/20 | 20/20 | sound (allowance) |
| M4 ballistic | 0/16 | 3/3 | 0/17 | 4/4 | sound for flights ≥ 0.2 s; shorter unjudged |
| M5 ZMP | 0/19 | advisory | 0/20 | advisory | not validated |
| M6 friction | 1/19 | 14/19 | 1/20 | 19/19 | sound at 120 fps only |
| M7 residual | 1/19 | 19/20 | 0/20 | 19/20 | force rows sound; moment advisory |
| M8 GRF | 6/19 | 19/20 | 6/20 | 19/20 | sound |
| M9 joints | 1/20 | advisory | 0/20 | advisory | not validated (rest-relative) |
| M11 pops | 6/20 | 17/20 | 1/20 | 12/20 | not on raw capture (flags its glitches) |
| M14 scale | 20/20 | 20/20 | 20/20 | 20/20 | sound |

### Shared estimators

- **Differentiation (kin, imported).** Was: 9-point Savitzky–Golay on the upsampled track
  (bandwidth unstated, ~15–20 Hz at 120 Hz). Now: zero-lag 4th-order Butterworth
  (2nd-order section run forward and backward, design cutoff `fc/0.802`, odd-reflection
  padding of `2·fs/fc` samples; Winter 2009, *Biomechanics and Motor Control of Human
  Movement* 4th ed., §3.4.4) at 6 Hz on segment COMs and angular velocities before
  differentiation, 12 Hz on contact-point tracks (labelling only). Provenance reason
  `+LOWPASS` (was `+SG_SMOOTHED`); kin tag `lp6hz`.
- **Contacts: two layers.** Was: one per-point rule (h ≤ 5 mm and v ≤ 0.1 m/s) for both
  skating and support; rolling and pushing feet read as airborne (v1 M4 72–292 %BW, M7
  median 24 %BW). Now: per-point planted spans (unchanged rule) feed M1/M3/M11; a per-limb
  load-bearing layer feeds M4–M8: a limb is loaded when a point is within the support band
  and slower than the pivot speed (hysteresis on both), and its support is every point in
  the band. Imported profile: band 2 cm (exit 3 cm), pivot 1.0 m/s (exit 1.5 m/s) — stance
  and its heel-strike / toe-off edges stay under 1 m/s on the controls while swing passes
  through the band at 2–5.3 m/s (minimum toe clearance near peak foot speed ≈ 4.5 m/s,
  Winter 1992, Phys. Ther. 72(1)). Planned profile: the v1 values.
- **Support geometry (imported).** A loaded foot supports anywhere on its sole: the support
  polygon is all of that limb's points projected onto the surface. Heel and toe rockers last
  50–100 ms, below the 6 Hz bandwidth. Works for any sole layout (kite, 2 heel + 2 toe,
  6-point). Planned motion keeps the points actually in contact. Forces and the ZMP plane use
  surface-projected contact points (v1 used raw points, so a 2 cm band broke coplanarity).
- **Imported clips (new API).** `lint::import::clip_from_armature_poses` solves each joint's
  local transform from evaluated armature poses, so bones folded between role bones move
  (v1 `rig::from_bone_keys` froze them at rest). `lint::analyse` / `label_contacts` expose the
  track, labels and dynamics for diagnostics. `ask lint(character[, frames=(a,b)])` runs the
  imported profile on a session's animation.

- **Articulated dynamics follows (integration).** `idyn::analyze` and M10 build their track,
  contact labels and support through the lint's own context, so on imported motion they now
  use the same 6 Hz zero-lag low-pass (was Savitzky–Golay 9/3) and the same whole-sole
  support projected onto the surface (`idyn::analysis::Env::limbs`). Planned motion is
  unchanged (MuJoCo agreement tests identical). M10 numbers on imported clips are not yet
  re-validated against the positive controls.
- **Survey table caveat.** A clip with no planted span (the two runs at 24 fps) has no
  `M1_DRIFT` / `M3_FLOAT` value; it counts as PASS for M1 on `M1_SKATE_MEAN` and `M1_SLIDE`
  alone.

### Per metric

- **M1 skate.** Mean skate was summed per-sample path length (grows with the sampling rate
  on jitter: the same clips read 0.6–2.2 mm/frame at 24 fps, 2.7–6.8 at 120); now mean
  tangential speed of held points / 30. Thresholds unchanged (planned). Imported allowance:
  +2 cm on drift bounds (pass 3 cm, fail > 4 cm), +2 mm/frame on mean skate: planted-span
  drift on the controls p50 1.6 cm, p90 3.3 cm (foot roll inside the 5 mm band, soft tissue
  and shoe against a rigid sole). New `M1_SLIDE` (imported only): planted spans need
  v ≤ 0.1 m/s, so a foot skating under load was never "planted" and v1/early v2 could not
  see it (the slide negative control passed at 12 cm). Now the slowest in-band point of each
  loaded limb (its pivot) is integrated as a vector over the loaded run (0.04 s trimmed at
  each end); the largest net displacement within 0.5 s is graded at the planted-drift
  WARN bound doubled (pass ≤ 4 cm, fail > 8 cm): rolling between discrete sole points reads
  up to 3.4 cm on the controls. Remaining: 69_20 (pivot turn, 3.3–3.4 cm), 118_10 (3.8 cm),
  16_05 @120 (3.3 cm), 16_35 @120 (mean skate 2.66 mm) — WARN; 140_06 FAIL `M1_SLIDE`
  21 cm: a shuffle step at 0.9 m/s with the sole 8 mm off the floor reads as load-bearing
  (the load layer cannot tell a low shuffle from a skate).
- **M2 penetration.** Estimator unchanged. Imported allowance +2.7 cm on both bounds (floor
  fit plus rigid capsule feet against a compressed heel pad and shoe; per-clip deepest foot
  capsule p50 2.2 cm, p90 3.1 cm, n = 20 × 2). Remaining: 69_20 (3.6–4.3 cm, WARN).
- **M3 float.** Estimator unchanged. Imported allowance +2 cm (the support band).
- **M4 ballistic.** Imported: v1 judged filtered sample accelerations inside flights; the
  low-pass spreads take-off and landing impulses over ±80 ms. Now a least-squares parabola
  through the unfiltered COM of the airborne keys (one ~30 ms key trimmed at each end) gives
  the flight's acceleration; spin is the slope of a line fit to the angular momentum.
  Flights shorter than 0.2 s after trimming (every recorded run stride) are `M4_UNJUDGED`:
  curvature noise ≈ 2·√(180/N)·σ/T² exceeds 5 %BW below that. Imported allowance: pass
  10 %BW (fits on recorded jumps read 2.8–7.0 %BW, n = 4 × 2 rates); planned unchanged
  (5 %BW). Planned estimator unchanged.
- **M5 ZMP.** Imported: advisory (WARN at most, message prefix "advisory on imported
  motion"). The required ZMP left the whole-foot hull by 5–90 cm (median clip ≈ 12 cm) for
  up to 0.14 s on the controls, 8/20 clips still > 2 cm outside after 0.25 s smoothing; it
  rests on the angular-momentum rate of template segment parameters. Planned unchanged.
- **M6 friction.** Was: friction search on the full 6-D wrench, so a ZMP estimate outside
  the hull read as μ at the search cap (35/39 v1 clip-rates at μ = 3 while |F_t|/F_n ≤ 0.44).
  Now: force rows only (moment feasibility is M5/M7's); on one flat surface it is exactly
  |F_t|/F_n. Imported: not judged below 10 %BW normal load (touch-down / take-off edges; slip
  studies read required friction above a load threshold, e.g. Redfern et al. 2001,
  Ergonomics 44(13)). Measured required μ p99 0.17 (stand) – 0.44 (run), consistent with
  walking RCOF 0.17–0.30 in that literature. Remaining @24: 08_01 (0.92), 91_39 (1.04),
  07_12 / 118_10 / 16_35 (0.66–0.70, WARN): single-frame COM acceleration spikes in the
  24 fps decimation (e.g. 08_01 f42: +3.8 → −5.2 → +0.5 m/s² vertical in consecutive
  frames); the same clips pass at 120 fps. M6 is therefore declared sound at 120 fps only.
- **M7 residual.** Imported: `M7_FORCE` uses the force rows alone at the surfaces' own
  friction (what no contact force can supply); `M7_MOMENT` advisory (same estimator as M5).
  Planned unchanged. Remaining: 35_17 (run) — `M7_UNILATERAL` 19 %BW at frames 3–4, the
  clip's first landing.
- **M8 GRF.** Imported clips carry no phase annotations: a stance within 0.5 s of a flight
  is a run/jump stance (bound `grf_run` 3.5 BW; running peaks 2–3 BW, Cavanagh & Lafortune
  1980, J. Biomech. 13(5)). Remaining: 07_12 (1.61–1.64 BW against the 1.6 walk bound, WARN).
- **M9 joints.** Imported: advisory. Angles are read against the rig's rest pose; CMU rest
  ankles sit 20–35° off the shank-perpendicular (stands read 31–38° "dorsiflexion"), legs
  abducted ~20°. A geometric neutral per joint is future work.
- **M11 pops.** Was: per-frame angular speed against 6× its rolling median, floor 2 rad/s,
  fail above 25 rad/s; root/effector velocity change per frame. Below human toe-off
  (3.3–3.7 rad/s) and rate-dependent (v1: 14/20 failing at 24 fps, 19/20 at 120). Now: the
  leave-one-out cubic prediction residual on a 30 fps-equivalent stencil
  (`x̂ = (−x₋₂ + 4x₋₁ + 4x₊₁ − x₊₂)/6`, stride `round(fps/30)`): a one-key glitch θ reads
  θ, a velocity step Δv reads Δv, smooth motion reads `A(wΔt)⁴/6`. Thresholds: pop 10°
  (new metric unit, deg; `Thresholds::pop_angle_deg` replaces `pop_ratio` / `pop_ang_vel` /
  `pop_floor`), velocity step 0.5 m/s (planned, unchanged). Imported: within one stride of
  a limb's load change (a state lasting more than one stride) its contact joints and
  effector are exempt and its proximal chain (thigh, shank) is judged at 15°
  (`pop_load_change_deg`: per clip × joint × rate maxima inside those windows, n = 160,
  p95 10.4° / 8.4° at 24 / 120 fps, max 14.0° apart from 16_17's capture glitch);
  terminal segments (hands, toes) advisory (one or two markers); step allowance 2.0 m/s
  (largest step away from load changes per clip: root ≤ 1.04, hand ≤ 1.7, foot ≤ 1.47 m/s at
  120 fps). The planned span-start impact exemption no longer applies to imported motion
  (auto-labelled spans start at every step and blinded every channel there). Remaining
  failures are one-key glitches in the raw capture, which M11 is meant to flag (e.g.
  07_01 @120 lfoot increments 0.8, 0.8, 1.2, **10.9, 12.4**, 1.1° per frame at f11–13):
  @24 07_01 (lfoot 17° f5), 16_01 (left hand marker step 5.8 m/s f39), 91_39 (lfoot 11°
  f34, landing); @120 additionally 07_01 (ltibia 11–13°), 08_01 (feet 11–13°, 2.3–3.4 m/s
  at f207–215), 08_04 (rfoot 13°), 35_01 (lfoot 34° f87), 16_17 (whole-body glitch f461–469,
  arm jitter f31–47), 16_35 (right arm f29–38), 91_39 (landing f158–216). M11 is a valid
  detector but not "sound" on raw capture: clips need cleaning before they can pass it.
- **M14 scale.** Unchanged.
- **Report.** `LINT_VERSION = 2` in the text header and `report_json`.

### Positive controls: remaining non-PASS per clip (v2)

| clip | 24 fps | 120 fps |
|---|---|---|
| 07_01 walk | M11 lfoot 17° | M11 lfoot/ltibia 11–21° |
| 07_12 walk | M6 0.66 W, M8 1.61 W | M8 1.65 W |
| 08_01 walk | M6 0.92 F | M11 feet 11–13°, 2.3–3.4 m/s |
| 08_04 walk | — | M11 rfoot 13° |
| 16_05 jump | — | M1 3.3 cm W |
| 16_01 jump | M11 left hand 5.8 m/s | M11 left hand 7.2 m/s |
| 16_17 turn | — | M11 glitch f465, arm jitter |
| 16_35 run | M6 0.70 W | M1 mean skate W, M11 right arm |
| 35_01 walk | — | M11 lfoot 34° |
| 35_17 run | M7_UNILATERAL 19 %BW (first landing) | M7_UNILATERAL 6 %BW |
| 69_20 turn | M1 3.3 cm W, M2 3.6 cm W | M1 3.4 cm W, M2 4.3 cm W |
| 91_39 jump | M6 1.04 F, M11 lfoot 11° | M11 landing 12–32° |
| 118_10 jump | M1 3.8 cm W, M6 0.67 W | M1 3.8 cm W |
| 140_06 stand | M1_SLIDE 21 cm (shuffle) | M1_SLIDE 21 cm |

Every other clip × family is PASS: 113_21 ("Standing Still") and 140_07 pass every
non-advisory family at both rates (113_21 still WARNs the advisory M5, ZMP 4.5–5.0 cm
outside the feet, and M9, rest-relative ankle and neck angles). Sound on imported motion at ≥ 90 % at both rates: M2,
M3, M4 (flights ≥ 0.2 s), M7 (force rows), M8, M14; M6 at 120 fps.

### Negative controls (v2, `tests/lint_controls_negative.rs`)

Smallest defect caught (FAIL, or WARN for advisory families) on every applicable clip;
cross-talk = other families whose verdict worsened (count over the sweep).

| defect | recorded (5 fixtures, imported) | mannequin (planned) | cross-talk |
|---|---|---|---|
| foot slide over 0.5 s | M1 FAIL 12 cm (WARN from 3–4 cm) | M1 2 cm (WARN 1 cm) | planned: M5 |
| raised (float) | M3 3 cm | M3 0.5 cm | recorded: M4 FAIL (flight fit) |
| lowered (penetration) | M2 6 cm (WARN 3 cm) | M2 0.5 cm | recorded: M1 W, M6/M7 F |
| Moon gravity declared | M4 FAIL | M4 FAIL | M3, M6, M7, M8 |
| eased flight (sine hump) | M3 body float FAIL; M4 WARN 17 %BW | M4 FAIL | recorded: M6 |
| eased keys through apex | M3 body float FAIL; M4 unjudged | M4 FAIL | M2 W, M7 F |
| sole shifted under body | M5 advisory WARN 6 cm | — | M1 W, M2, M7 W |
| COM leaned beyond toes | — | M5 FAIL 3 cm (WARN 0.5 cm) | none |
| friction below need | M6 at 2 % short | M6 at 2 % short (forward leap) | M7 at ≥ 20 % |
| one-key knee glitch | M11 20° (5° away from load changes) | M11 2° | M6/M7 at large θ |
| root velocity step | M11 3 m/s | M11 0.5 m/s | M1, M3, M4, M6, M7 |
| landing time-compressed | M7/M3 from 1.5×, M8 FAIL 3× (WARN 2×) | — | M3, M7 |

Specificity: a lean leaving the COM 2 cm inside the toes passes M5; the five fixtures pass
every sound family (16_01 M11 hand marker and 16_35 M6 at 24 fps excepted, as listed).
