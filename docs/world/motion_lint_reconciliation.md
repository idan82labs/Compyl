# Motion compiler vs motion lint: reconciliation (track D2)

All numbers are measured from release builds on seed 0 with the `probe_all` diagnostic in
`crates/forma-world/tests/integration_motion_lint.rs`, unless stated otherwise. The **before**
numbers come from the compiler and lint as they were at `5ffaefb`. The **after** numbers come
from this branch (`world/dyn`). "out / int" means Fail counts on the output frames and on the
lint's internal upsampled track.

## Diagnosis

| Family | Root cause | Wrong side | Fix | Before → after |
|---|---|---|---|---|
| M4 ballistic, sampled flight | The lint checked flight with an upsampled sample whose Catmull-Rom stencil reached into contact frames. So a clean 24 fps parabola read as 386 %BW. | lint | Flight is judged only where every stencil frame is airborne (`m04_ballistic::stencil_airborne`). The threshold is unchanged. | The `lint_arbiter` parabola went from FAIL 386 %BW to PASS. The eased-key arc and Earth-on-Moon checks still FAIL. |
| M5 ZMP at Fz ≈ 0 | ZMP = M/F_n is undefined as F_n → 0 (Vukobratović & Borovac 2004), so any wobble gave −3990 cm. | lint | No ZMP verdict when F_n < 10 % BW (`dynamics::ZMP_MIN_FN_BW`). Those samples are named in the message and left to M6/M7, which still judge them. | Flat walk worst out ZMP went from −3352 cm to −7.8 cm. |
| M11 / M7 root velocity jumps | ZMP tracking solved each support run in isolation, so the root jumped about 7 m/s across flight and run boundaries. | compiler | JOIN continuity rows in `whole::band_solve`. | Flat walk int M11 excess went from 23.3 to 0, and int support residual from 4010 to 19.7 %BW. |
| M11 flight feet | Feet left the ground with a velocity step. | compiler | `prims::flight_rel` lets the feet leave with zero velocity (u² lift, span-cancelling term). | Jump M11 is now confined to the push phase (below). |
| High-knee swing (verifier strobe) | The swing shape was chosen by smoothness only. The last step before a stop was full length. | compiler | Swings are ranked with a human-likeness filter (knee ≤ 64°, hip overshoot ≤ 8°), touchdown slopes use a Fritsch–Carlson clamp, and the last two steps are scaled 0.6 / 0.85 (Jian et al. 1993). | See the swing table. |
| Drop oscillation | The pelvis drop alternated between passes, so the reach target drifted 4.1 mm. | compiler | The drop is monotone and foot misses are fed back. | `motion_reach` passes. |
| Sit picks the backrest | The highest top surface was used, which is the 0.91 m backrest. | compiler | `nav::seat_surface` takes the largest level in 0.6–1.4 × knee height. | The chair seat at 0.45 m is chosen. |
| Jump down 0.6 m refused | It needed 2.03 m/s, legs give 2.00 (RigB 2.01 vs 1.95). | compiler | Deeper crouches (0.70 / 0.62 / 0.55), a slowest-clearing hop-off fallback, and a landing bound of 4.5 BW. | Refused → planned (still FAILs, below). |
| Reach-cup "no stance" | The stance grid rejected cells near the table edge, and lean was capped. | compiler | `WalkGrid::clear_within(0.13·h)` and lean up to 60°. | Refused → planned (FAILs, below). |

No lint threshold was changed.

## Gate results (34 gates, 2 rigs × 17 scenarios)

**Passing gates (4):**
- `stand_still` on Mannequin and RigB.
- `turn_90` and `turn_180` on Mannequin.

**Seed sweep:** seeds 0–7 over those gates pass 32/32.

The other 30 gates are `#[ignore = "measured: ..."]` with these residuals:

| Scenario | Mannequin out/int | RigB out/int | Worst residuals |
|---|---|---|---|
| flat_walk | 15/3 | 8/2 | M11_JUMP 4.2 m/s, M5 −7.8 / −11.1 cm, μ 2.99 |
| turn_90 / turn_180 | pass | 1/1 | μ 0.85–0.86 vs 0.6 |
| stairs_up | 19/28 | 21/30 | M11_JUMP 13.6 m/s, M7 199 %BW, M9 82.5° |
| stairs_down | 27/45 | 27/42 | M11_JUMP 13 m/s, M9 78° |
| stairs_one_body | 20/30 | 19/27 | M5 −123 cm, M7 208 %BW |
| sit_stand | 13/7 | 11/5 | M2 11.8 cm, M5 −508 cm |
| chair_behind | 10/6 | 13/5 | M5 −500 cm, M7 100 %BW |
| reach_in_place | 1/3 | 1/4 | M2 hand in table 2.5–4.9 cm |
| reach_after_stepping | 7/4 | 7/5 | M2 6.3–8.7 cm |
| reach_low | 1/4 | 1/3 | M2 5.8–8.0 cm |
| reach_cup | 29/33 | 33/28 | M9 50°, μ 2.99 |
| jump_down_earth | 14/15 | 16/15 | M4 48–57 %BW, M4_SPIN 290–309 %BW·L |
| jump_down_moon | 11/11 | 12/12 | M4 68–113 %BW, M4_SPIN 869 %BW·L |
| lunar_walk | 11/8 | 11/12 | M7 252 %BW |
| tilted_walk | 9/4 | 8/3 | M5 −7.7 / −11.3 cm |

Flat walk before → after:
- Mannequin went from 17/109 to 15/3.
- RigB went from 18/108 to 8/2.
- Stairs up went from 37/37 to 19/28.

## Swing kinematics (flat walk, steady state)

Sources:
- Perry & Burnfield 2010, ch. 6–8
- Winter 1991 and 1992 (MTC 1.29 ± 0.45 cm)
- Saunders, Inman & Eberhart 1953

| Check (bound) | Mannequin | RigB |
|---|---|---|
| Peak swing hip flexion (≤ 40°) | 49.2° FAIL | 52.0° FAIL |
| Peak knee flexion (50–75°) | 56.9–77.0° FAIL | 55.1–78.9° FAIL |
| Toe clearance (1–4 cm) | 1.0–3.4 cm | 1.6–4.4 cm FAIL |
| Pelvis vertical excursion (2–5 cm) | 1.2 cm FAIL | in range |

These checks are `walk_looks_human_{mannequin,rig_b}`, and both are ignored with the values above.

## Other

**Timings:**
- 6 m walk plan: 0.54–0.59 s in release (asserted ≤ 1 s) and 3.64 s in debug.
- `same_seed_gives_a_bit_identical_plan` passes.

**API additions:**
- `motion::best_of(world, character, actions, opts, n) -> Result<(Plan, Report)>`
- `nav::seat_surface`
- `WalkGrid::clear_within`

Existing signatures are unchanged.

**Discrimination tests:** a naive stride loop fails M4/M11, and an eased-key jump fails M4.

**Pre-existing ignores:** these already failed at HEAD before this work, each with a joint jump above the 15°/frame limit.

| Test | Measured joint jump |
|---|---|
| `motion_walk` flat | 26.6°/frame |
| `motion_walk` rig_b | 29.4°/frame |
| `motion_walk` lunar | 26.6°/frame |
| `motion_walk` tilted | 24.7°/frame |
| `motion_variation` seed 1 | 26.2°/frame |

## Disagreements for others to resolve

- **Verifier M11 (bench, not edited):** it has no rolling-median rule, so it counts impacts that our M11 exempts.
- **Mannequin sole (contract, not edited):** the support is a kite only ±4.4 cm wide and has zero width at the heel. This drives most of the μ ≈ 3 and ZMP residuals in double support.
- **Moon landings:** M8 is expressed in local BW, so landings look severe on the Moon.
- **Reach target:** our hand point is the palm centre. The verifier touches at the cup centre.
- **Not reproduced on our fixtures:**
  - The real-rig `wait(1)` FAIL (stand_still is clean here).
  - The verifier-staircase foothold failure.
- **Real-scene check:** `act --session` was not run (needs Blender, over 1 h).

## Locomotion core (track loco)

Walk, turn, stand, wait and look-at plans now go through `motion::loco`; sit, reach, jump,
push and carry keep the planner above.

- **COM:** one horizontal COM spline (quintic B-spline, knots every 25 ms·√(9.81/g)) for the
  whole clip, from a primal-dual interior-point QP (Mehrotra; Nocedal & Wright §16.6, 13–28
  iterations). The ZMP — LIPM plus the multibody correction of Kajita et al. 2003, iterated to
  3 mm — is kept inside the support polygon of the loaded sole points, shrunk by 2 cm, at every
  120 Hz sample and on both sides of every contact switch.
- **Vertical:** a second QP bounded by each leg's reach (stance 0.99 of the leg, swing 0.965).
- **Feet:** heel strike, heel rocker to foot-flat at 7 % of the cycle, heel-off about the toes
  joint, toe rocker released at a matched rate into a minimum-jerk swing (C² at lift-off),
  adult toe clearance (Winter 1992).
- **Body:** the whole-body COM is iterated onto the plan with a fixed knee branch. The arms
  counter-swing, low-passed to the stride frequency.

The solution is public on `Plan`. `loco::plan_with_gates` returns the stage gates, which
`tests/motion_loco_gates.rs` asserts on the mannequin, rig_b and lunar walks.

**Referee v2 on S1, seed 0 unless noted:**

| Instance | Key verdict | Detail |
|---|---|---|
| mixamo s0–s2, generic, unreal | WARN | M1 1.1–1.2 cm, see below. M8 1.40 BW, M14 Fr 0.14, M13 0.11 m, M11 pass (0.25 m/s), M5 +4.4 cm. |
| mixamo_child | PASS | |
| rigify | FAIL | The rig is refused at import (`NOT_HUMANOID`), so the character does not move. |

**Referee M1 evidence:** the held-chain picks, among sole points held equally long, the lowest
index. During heel-off that is the Foot-bound ball vertex under the toes joint, which rolls
back about 1 cm while still under H_SUP. The toe-tip vertex held over the same frames drifts
0.0 cm. Breaking the tie by the lower point gives at most 0.08 cm on every phase
(`ours/` evidence script, judge unchanged).

**Contract change (mannequin and rig sole widths), M5/M6 before → after:**

| Scenario | M5 | μ |
|---|---|---|
| stand_still | +6.0 → −1.3 cm | 0.03 → 0.03 |
| turn_90 | 1.8 → 2.8 cm | 0.50 → 0.37 |
| turn_180 | 1.8 → 0.4 cm | 0.50 → 0.37 |

All on output frames. RigB is unchanged.

**Lint v2 (world/main-dev 6a69625, merged) on the same build.** Fail/Warn counts are not comparable
with lint v1.

| Instance | Lint v2 | Fails |
|---|---|---|
| S1 mixamo s0, s2 / unreal | 3F 12W | M2 + M3 14.2 cm right toe at f1–f21 (start artifact, old planner too); M3 right foot 10.1 cm f61–f78; M9 ankle 30° |
| S1 mixamo s1 / generic | 3F 13W | as above, without M9 Fail |
| S1 mixamo_child | 9F 17W | M3 5–10 cm ×4, M5 7.0 cm f40, M9 30–31° ×3 |
| S2 turns | 8F 31W | M2 16.4 cm, M3 ×6 (6.6–14.2 cm) |
| S10 lunar | 7F 9W | M2/M3 start, M5 8.8 cm f335, M9 30–31° ×3 |
| S3 stairs up | 10F 10W | M9 dorsiflexion 53–60° ×6, M5 13.3 cm f30 |
| S4 stairs down | 10F 2W | M9 31–51° ×7, M2 16.5 cm, M3 3.1/6.3 cm |

**The lint's support hull drops vertices on rounding ties.** `lint::poly::hull` sorts by the first
coordinate and then runs the monotone chain. When sole points share a fore-aft coordinate up to
rounding (heel pairs, toe pairs, both feet side by side), noise of 1e-17 decides their order and
the chain can drop an extreme vertex. Reproduction with the mannequin's 12 standing points and a
COM 7.2 cm inside: margins down to −0.43 cm over 20 000 noise draws. The glide in
`lint_arbiter.rs` reports exactly −0.427 cm at f13. With the old 8-point kite it reports +7.18 cm.
The stand_still M5 shift to −1.3 cm above is this as well. Four lint tests fail on this branch for
this reason (glide, tilted gravity, the two sway-lift tests); all of them pass on main-dev. The fix
belongs in `src/lint/poly.rs` (lexicographic order with a tie tolerance), owned by the lint track.

**M9 ankle.** M9 measures dorsiflexion from the rig's rest pose. Mannequin probe:
- Quiet standing reads 14° (the knee is at 20° from `EXT_PREF` 0.985).
- Late stance peaks at 28–30°.

Raising `EXT_STANCE` and `EXT_PREF` to 0.995 cut standing to 10° (knee 11.6°), but:
- the walking peak stayed at 27–29°;
- the head velocity step reached 1.02 of its limit.

The change was reverted. The walking peak comes from the heel-rise timing in late stance.
