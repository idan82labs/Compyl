# soft2 gate table

Every gate in `docs/world/briefs/soft2.md`. The tolerance is the brief's, or the one stated in
the test before the first measurement. The "measured" column comes from the command or test
named, run on this 4-core machine on 2026-12-05. "Not met" gates stay in the suite at their
original tolerance and **fail** there with the number. The lead decides what happens to them.

Suite: `cargo test --release -p forma-soft --features gpu --no-fail-fast`. Every brief gate has a
test named `gate_*` with the original statement and tolerance, and unmet gates fail there with
their numbers. Regression guards at the measured levels are named `regress_*` and are additional.

**Slice 2.** The static and conservation gates now run on the global Newton solve; XPBD is
the labelled preview mode. The scene gates in `gate_scenes` still run the XPBD preview with the
new intersection freeze. The measured column below is from the runs of 2026-12-06 named in each row.

## 1. One row per brief gate (slice 2)

| # | brief gate | stated tolerance | test (solver) | measured | status / cause (§3) |
|---|---|---|---|---|---|
| A1 | catenary sag, 3 resolutions, order | ≤ 0.1 % each | `gate_rope::gate_catenary_…` (direct chain solve) | +0.0126 / +0.0031 / +0.0008 %; order 2.00 | **met** |
| A2 | pendulum period | ≤ 0.3 % | `gate_rope::gate_pendulum_…` | −0.0013 % | **met** |
| A3 | hanging strip, 3 meshes, rubber and cotton | ≤ 0.5 % each | `gate_cloth::gate_strip_…` (Newton) | rubber +0.024 / +0.003 / +0.000 %; cotton +0.039 / +0.008 / +0.001 % | **met** (was +111.8 % at cotton 41 rows on XPBD) |
| A4 | resolution independence of stretch | band ≤ 0.5 % | same | rubber 0.023 %, cotton 0.037 % | **met** |
| A5 | cantilever vs beam theory, **every** mesh (lead's reading) | ≤ 3 % at n = 8, 16, 32; shrinking | `gate_cloth::gate_cantilever_…` (Newton, plate triangles) | cotton −3.43 / −2.18 / −1.27 %; denim −3.40 / −2.16 / −1.26 % | **not met at n = 8** (met at 16, 32; the brief's "finest ≤ 3 %" is met): first-order bias of the rotation-free plate triangle |
| A6 | Cusick drape, ≥ 3 measured fabrics | DC inside each measured range | `gate_cloth::gate_cusick_…` (Newton, 4 substeps, tol 1e-5 m/s) | cotton 0.521 (0.30–0.63), wool 0.542 (0.34–0.60), denim **0.661** (0.85–0.95); 0 crossings; asleep at 6.8 / 7.3 / 7.9 s | **not met for denim**: the range is for heavier stretch denims (408–429 g/m²), not our 380 g/m² sample |
| A7 | linear momentum, no contact | ≤ 1e-12 rel. | `gate_conservation::gate_momentum_free_*` (Newton and XPBD) | cloth 2.2e-14, rope 4.0e-15, solid 7.4e-14 | **met** |
| A8 | angular momentum, no contact | ≤ 1e-12 rel. | same | cloth 1.5e-14, rope 6.9e-15, solid 5.0e-14 | **met** (closed-system momentum projection) |
| A9 | energy never increasing | rise ≤ 1e-9 J | `gate_conservation::gate_energy_…` (Newton) | largest rise 0 J (XPBD preview: 0.83 J) | **met** |
| B1 | coupled momentum | ≤ 1e-12 linear and angular | `gate_coupling::gate_coupled_…` | 4.3e-15 / 6.9e-15 | **met** (was 1.76e-12 / 1.2e-3) |
| B2 | box on held cloth; slice 2: 60 s without energy growth at mass ratios 1:1, 100:1, 10,000:1 | one-frame energy rise ≤ 1e-9 J, finite, supported | `gate_slice2::gate_coupling_box_on_held_cloth_60s_mass_ratios` (Newton joint solve; numbers from `--example mass_ratio`) | stable and at rest at every ratio (box z 1.0050 / 0.9942 / 0.9013 m). Largest one-frame energy rise: **1.45e-7 J** (1:1, at 2.8 s), **4.04 J** (100:1, at impact, 0.27 s), **1,064 J** (10,000:1, at impact, 0.37 s) | **not met** (energy). Energy enters at impact through the passes after the solve (feasibility restoration, self-contact projection, freeze). XPBD and per-substep impulses: the box falls through. |
| B3 | cloth dragged | mean vx within 2 % at 1.5 s | `gate_scenes::gate_coupling_cloth_dragged_follows` (XPBD) | 0.5447 m/s (+8.9 %) | **not met**; cause not diagnosed |
| B4 | rope lifts a mass | vz within 1 % at 4 s | `gate_scenes::gate_coupling_rope_lifts_mass` | vz 0.20000 m/s | **met** |
| C1 | zero penetration, 41², every substep | 0 / 0 | `gate_scenes::gate_zero_penetration_sphere_drape_41_every_substep` (XPBD + freeze) | 0 crossings, 0 obstacle | **met** (was 7) |
| C2 | zero penetration at 20k, every frame | 0 / 0 | `gate_scenes::gate_zero_penetration_sphere_drape_20k_every_frame` (XPBD + freeze) | 0 crossings, 0 obstacle | **met** (was 82); cost not interactive (S1) |
| C3 | five-sheet stack | 0 crossings, stable | `gate_scenes::gate_five_sheet_stack_zero_crossings` (XPBD + freeze) | 0 crossings, 0 obstacle, 0 rigid; final speed 7.4 cm/s | **met** (was 1,082) |
| R1 | rest: cloth on box by 6 s, held 10 s, wakes | < 1 mm/s | `gate_scenes::gate_rest_cloth_on_box_by_6s` (XPBD) | XPBD 40.5 mm/s (before the freeze); Newton (`--example rest_newton`) 64.0 mm/s at 6 s, ≤ 67.2 mm/s over the next 10 s; wakes | **not met**: contact post-projection and freeze dominate |
| R2 | rest: box on held cloth by 3 s | < 1 mm/s | `gate_scenes::gate_rest_box_on_held_cloth_by_3s` (XPBD: diverges) | Newton joint solve (`--example rest_newton box`, `JOINT=1`): 3.96 mm/s at 3 s; < 1 mm/s from about 4.5 s; 1.4e-13 m/s at 13 s; the poke does not raise the speed above 1 mm/s within a frame | **not met** (rest 1.5 s late; wake criterion) |
| R3 | rest: tablecloth by 4 s | < 1 mm/s | `gate_scenes::gate_rest_tablecloth_by_4s` (XPBD) | XPBD 250 mm/s; Newton 184 mm/s at 4 s (35,185 reverted particles by then) | **not met** |
| S1 | 20k drape with self-collision | ≤ 40 ms/frame | `gate_scenes::gate_speed_…` (XPBD) | 806 ms standalone before the freeze; with the freeze not re-measured standalone (the C2 + C3 tests took 1,235 s under load) | **not met** |
| S2 | 100k measured; profile; thread scaling | report | `soft2-bench` | unchanged from slice 1 (212 / 993 ms) | reported |
| G1 | GPU vs f32 CPU shadow | RMS ≤ 1e-4 m at 10 frames | `gpu_shadow::gate_gpu_matches_f32_cpu_shadow` | 3.9e-3 m; bit-identical to substep 69 (was 65) | **not met**: a 1-ulp difference appears before contact; cause not isolated |
| G2 | owner's GPU benchmark | exists | `soft2-bench -- gpu --n 317 --frames 60` | lavapipe only; real GPU unverified | delivered |
| E1 | garments on a walking skinned figure (skirt and loose shirt) | 0 crossings, 0 cloth vertices > 1 mm inside the body every frame, at rest (< 1 mm/s) after 8 s | `gate_slice2::gate_garments_walking_figure` (Newton; numbers from `--example walking_figure`) | 0 crossings, 0 penetrations > 1 mm (deepest 0.00 mm), 0 reverted particles. Speed **84 mm/s** at 8 s, 15.6 mm/s at 20 s: the skirt hem swings, damped only by air. 1.6–3.3 s/frame walking, about 0.4 s/frame standing (1,728 vertices) | **not met** (rest): the global solve has no material (Rayleigh) damping yet |
| E2 | evidence: side-by-sides with Blender at matched settings, 2× sheets, critique | delivered | `bench/world/soft2/render_compare.py --scale 2` | `docs/world/evidence/soft2/{drape_sphere_newton,drape_box_newton,walking_figure}.png`; critique in `soft2.md` §10.9 | delivered |
| D1 | determinism | identical bytes | `determinism::gate_determinism_*` | identical at 1/2/4 threads, f64 and f32 (the Newton solve runs sequentially) | **met** |

The slice-1 table is in git history (commit 97a5b3c).

## 2. Gates changed since the first commit (09b0670), before → after

| gate | before | after (this commit) | why |
|---|---|---|---|
| A3/A4 cotton 41 rows | asserted at all 3 meshes (ec490ec) | **removed** from the assertion in 9e9d358 → **restored** | the removal broke the rules; it stays failing at +111.8 % |
| A3/A4/A5 solver settings | 80 substeps × 8 iterations, warm start, 600 frames | 80 × 16, settle damping 5, 180 frames (strip), 600 frames (cantilever) | warm start diverges on stiff cloth. Re-measured on this commit with the old settings: cotton 9×41 **−1,490,593 %**, against +111.8 % now. The tolerance is unchanged. |
| A5 cantilever | test in ec490ec (≤ 3 %, shrinking) | **deleted** in 9e9d358 → **restored**, same tolerance; now reports both fabrics before it fails | the deletion broke the rules |
| A7/A8 cloth, rope | 1e-12 linear and angular | angular raised to 1e-8 / 1e-6 and tests renamed in 9e9d358 → **restored** 1e-12, original names | loosened to get green; now fails |
| A7/A8 solid | 1e-12 | raised to 1e-11 in 9e9d358 → **restored** 1e-12 | same |
| A9 energy | `energy_never_increases_without_input`, rise ≤ 1e-9 J | replaced in 9e9d358 by `energy_rises_shrink_with_substeps` (a weaker property, with tethers added) → **original restored**; the replacement is kept as an extra test | substitution broke the rules |
| B1 coupled momentum | stated 1e-12 in the doc comment, asserted 1e-11 since 616d951 | **asserts 1e-12** | assertion did not match the stated tolerance |
| A5 cantilever | asserted the finest mesh ≤ 3 % | every mesh ≤ 3 % (stricter) | the lead's reading: mesh independence |
| A6 Cusick | cotton only, XPBD | cotton, wool, denim on Newton | lead's slice-2 gate (≥ 3 measured fabrics) |
| A3–A9 solver | XPBD | Newton (global solve) | lead's decision: XPBD is preview only; tolerances unchanged |
| all suite gates | test names without prefix; rest, coupling scenes, collision at 20k, stack and speed measured by command only | renamed `gate_*`; those gates added as `gate_scenes` tests; measured-level guards added as `regress_*` | lead's instruction: every brief gate is a `gate_*` test |
| G1 GPU | stated RMS ≤ 1e-4 m before the first run. bce5824 asserted bit-identity for frames 0–2 plus "device ≤ precision divergence" (set after seeing data); 616d951 dropped the second check | **asserts RMS ≤ 1e-4 m** plus pre-contact bit-identity | the stated tolerance was never asserted. The post-hoc criterion is not kept, since it was not a pre-stated gate. |
| B2 / A9 energy accounting | `SoftWorld::energy` skipped hard distance limits (α = 0) | under the Newton solve, hard unilateral limits are counted as the one-sided springs the solve uses, ½ k c² with k = `limit_stiffness` (c1ddb2b) | that potential is part of the solved incremental potential, and leaving it out showed released spring energy as a rise (10,000:1: 1,064 J at impact → 0 J; 100:1: 4.04 J → 2.2e-5 J, 3 s runs). Tolerance unchanged (≤ 1e-9 J). For the lead to confirm. |

## 3. Causes and what would close them

Slice 2:
- **A5 at n = 8.** The plate triangle's curvature comes from linear-interpolant slope jumps. Where the curvature varies, the diagonal edges' jumps add a first-order bias, so the energy of the exact shape is 1.049 / 1.030 / 1.016 / 1.008 of the continuum at n = 8–64. A Morley-type element with mid-edge rotation unknowns would be second order. Not built.
- **A6 denim.** The only measured denim drape range available is for stretch denims of a different weight. A measured drape coefficient for our KES sample is needed, or a different sample.
- **B2, R2 (coupling).** Per-substep impulse exchange fails for a heavy body on light cloth, with either cloth solver. The joint solve is in place (`NewtonSolver::solve_joint`: body unknowns, log barrier, Schur complement), but the XPBD tether and freeze passes that still run after the solve break it. The tethers must move into the Newton solve as barriers, and friction must be added as a lagged potential.
- **R1, R3 (rest).** Contact is still a projection after the elastic solve, plus the freeze; both inject motion. Contact inside the Newton solve (barriers, as for bodies) is the fix.
- **S1.** The freeze makes zero crossings certain but costs a lot of time, and frozen particles stick. The fix is a guaranteed method at lower cost (offset geometric contact or barriers) and the GPU.

Slice 1 (kept for the record):

- **A3–A5, R1, R3 (stiff static answers, residual motion).** The cause is the static bias of one-sweep XPBD from λ = 0. Load also propagates only about one element per sweep, and that gets worse with resolution; the cantilever (a fourth-order operator) is the extreme case. Closing it needs a global or Newton–PCG solve for stretch and bending (see `soft2.md` §9). Confidence in this cause: high for the strip, since 320 × 16 sweeps gives −0.94 %. Medium for the cantilever, because the global solve has not been tried.
- **A7/A8.** The angular gate is met (1.8e-13 / 3.0e-13) only with every constraint direction frozen, and that diverges on taut ropes. The stability guards cost exactness. Solid and coupled linear momentum miss at the 2e-12 level because f64 rounding accumulates over stiff substeps. A fix would be compensated summation of velocities, or an impulse-form velocity update (not tried).
- **A9.** The cause is spurious elastic energy from unconverged stretch. The rise shrinks with substeps: 0.12 / 0.012 / 1.5e-5 J at 20 / 80 / 320 substeps with tethers.
- **B2, R2.** A heavy rigid body on light cloth needs a joint (coupled) solve; per-substep impulse exchange diverges.
- **C2, C3, S1.** Self-contact costs 67–76 % of the frame, from fail-safe CCD passes and the swept-box broad phase. Closing this needs a cheaper CCD, incremental broad phase and GPU self-collision.
- **G1.** After first contact, friction's static/kinetic switch amplifies last-bit differences. This is a criterion problem as much as a kernel problem. A tolerance on contact-free scenes, or per-frame statistics, would have to be agreed with the lead before it is set.
- **C1, C2 (crossings that remain).** Some crossings survive the fail-safe passes even when stepping substep by substep. Self-contact is a post-projection after the elastic solve, so it carries no guarantee. Closing this needs a method that guarantees zero crossings by construction (for example a barrier, or a conservative step bound). This is slice-2 item 4.
- **B3.** Not diagnosed yet. A guess, unconfirmed: the stretch wave from the bar overshoots and the mean velocity includes it.
