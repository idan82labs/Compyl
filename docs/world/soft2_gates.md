# soft2 gate table

Every gate in `docs/world/briefs/soft2.md`. The tolerance is the brief's, or the one stated in
the test before the first measurement. The "measured" column comes from the command or test
named, run on this 4-core machine on 2026-12-05. "Not met" gates stay in the suite at their
original tolerance and **fail** there with the number. The lead decides what happens to them.

Suite: `cargo test --release -p forma-soft --features gpu --no-fail-fast`. Every brief gate has
a test named `gate_*` with the original statement and tolerance. Regression guards at the
measured levels are additional and named `regress_*`. On this commit **17 `gate_*` tests fail**
(the unmet gates below); every other test passes (22), and none is ignored.

## 1. One row per brief gate

| # | brief gate | stated tolerance | test | measured | status / cause (§3) |
|---|---|---|---|---|---|
| A1 | catenary sag, 3 resolutions, convergence order | ≤ 0.1 % each | `gate_rope::gate_catenary_sag_within_0p1_percent_at_three_resolutions` | +0.0126 / +0.0031 / +0.0008 % (64/128/256 links); order 2.00 | **met** |
| A2 | pendulum period, rope-suspended mass | ≤ 0.3 % | `gate_rope::gate_pendulum_period_within_0p3_percent` | −0.0013 % | **met** |
| A3 | hanging-strip static stretch vs analytic, 3 meshes, rubber and cotton | ≤ 0.5 % each | `gate_cloth::gate_strip_static_stretch_matches_closed_form` | rubber +0.024 / +0.003 / +0.001 %; cotton +0.085 / +0.003 / **+111.8 %** | **not met** (cotton 9×41): static bias |
| A4 | resolution independence of stretch | band ≤ 0.5 % | same test | rubber 0.023 %; cotton **111.8 %** | **not met**: static bias |
| A5 | cantilever vs beam theory (δ/L ≈ 4 %) | finest mesh ≤ 3 %, error shrinking | `gate_cloth::gate_cantilever_matches_beam_theory_in_small_deflection` | cotton +1,635 / +2,090 / +2,191 %, denim +1,545 / +2,073 / +2,181 % (n = 8/16/32) | **not met**: static bias (fourth-order operator) |
| A6 | Cusick drape coefficient, cotton | DC in 0.30–0.63 | `gate_cloth::gate_cusick_drape_coefficient_of_cotton_in_measured_range` | 0.386; 0 self-intersections | **met** |
| A7 | linear momentum, f64, no contact | ≤ 1e-12 relative | `gate_conservation::gate_momentum_free_{cloth,rope,solid}` | 4.21e-13 / 4.89e-13 / **2.03e-12** | **not met** (solid): rounding |
| A8 | angular momentum, f64, no contact | ≤ 1e-12 relative | same three tests | **5.88e-10 / 8.01e-8 / 8.17e-12** | **not met**: direction guards; rounding |
| A9 | energy never increasing without input | one-frame rise ≤ 1e-9 J | `gate_conservation::gate_energy_never_increases_without_input` | **0.828 J** | **not met**: unconverged stretch |
| B1 | coupled momentum (stated tolerance) | linear ≤ 1e-12 relative | `gate_coupling::gate_coupled_linear_momentum_through_impact` | **1.76e-12** (angular 1.23e-3, reported only) | **not met**: rounding |
| B2 | box resting on a held cloth. Stated here: box stays above 0.5 m, 0 rigid penetrations, speed < 10 m/s over 10 s | as stated | `gate_scenes::gate_coupling_box_on_held_cloth_supported` | box falls to **z = −326.7 m**; 24 rigid penetrations; 80 m/s | **not met**: needs a joint solve |
| B3 | cloth dragged by a moving body. Stated here: mean vx at 1.5 s within 2 % of the bar's 0.5 m/s; 0 penetrations | as stated | `gate_scenes::gate_coupling_cloth_dragged_follows` | **0.5447 m/s (+8.9 %)**; 0 penetrations | **not met**: cause not yet diagnosed |
| B4 | rope lifting a mass. Stated here: off the ground at 4 s, vz within 1 % of 0.2 m/s | as stated | `gate_scenes::gate_coupling_rope_lifts_mass` | z 0.850 m, vz 0.20000 m/s | **met** |
| C1 | zero penetration, 41² sphere drape, checked after every substep | 0 crossings, 0 obstacle penetrations | `gate_scenes::gate_zero_penetration_sphere_drape_41_every_substep` | **7** crossings, 0 obstacle | **not met**. The earlier report's "0" came from an older commit; stepping substep by substep on this one gives 7. |
| C2 | zero penetration at 20k, every frame | 0 / 0 | `gate_scenes::gate_zero_penetration_sphere_drape_20k_every_frame` | **82** crossings, 0 obstacle | **not met** |
| C3 | five-sheet stack | 0 crossings, stable | `gate_scenes::gate_five_sheet_stack_zero_crossings` | **1,082** crossings; 0 obstacle and 0 rigid penetrations; final speed 5.8 cm/s | **not met** |
| R1 | rest: cloth on box at rest by 6 s, held 10 s, wakes when touched | < 1 mm/s | `gate_scenes::gate_rest_cloth_on_box_by_6s` | **40.5 mm/s** at 6 s; ≤ 48 mm/s over the next 10 s; wakes | **not met** |
| R2 | rest: box on held cloth by 3 s | < 1 mm/s | `gate_scenes::gate_rest_box_on_held_cloth_by_3s` | **11.5 m/s** (diverging) | **not met** |
| R3 | rest: tablecloth by 4 s | < 1 mm/s | `gate_scenes::gate_rest_tablecloth_by_4s` | **250 mm/s** at 4 s; ≤ 292 mm/s over the next 10 s; wakes | **not met** |
| S1 | 20k drape with self-collision | ≤ 40 ms/frame | `gate_scenes::gate_speed_20k_drape_with_self_collision_40ms` | **1,953 ms** in the suite (other tests running at the same time); 806 ms standalone at 4 threads | **not met** (20×) |
| S2 | 100k measured; per-stage profile; thread scaling | report | `soft2-bench drape_sphere --n 317` (`bench/world/soft2/results/speed_100k.txt`, `speed_cpu.txt`) | 212 ms without self-collision, 993 ms with (first 3 frames); self-collision 67 %, broad phase 18 %; 1→2→4 threads 1.76×, 2.67× | reported (not a pass/fail gate) |
| G1 | GPU vs f32 CPU shadow, software adapter | RMS ≤ 1e-4 m after 10 frames | `gpu_shadow::gate_gpu_matches_f32_cpu_shadow` | **3.62e-3 m** (bit-identical frames 0–2) | **not met**: divergence after contact |
| G2 | owner's one-command GPU benchmark | exists | `cargo run --release -p forma-soft --features gpu --bin soft2-bench -- gpu --n 317 --frames 60` | lavapipe 149 ms (20k), 465 ms (100k); real GPU unverified | delivered |
| D1 | determinism | identical bytes | `determinism::gate_determinism_bitwise_identical_*` | identical at 1/2/4 threads, f64 and f32 | **met** |

`bench/world/soft2/results/rest_v2.txt` gives 1.7 mm/s for the cloth on the box. That run went
longer (until rest, or the stated time plus 6 s). The gate tests measure at the stated time,
which is what the brief states.

Regression guards (`regress_*`, not gates):
- momentum at the measured levels (cloth 1e-12 / 1e-9, rope 1e-12 / 1e-7, solid 1e-11 / 1e-11);
- energy rises shrinking with substeps;
- bending energy on a cylinder;
- a spinning solid staying finite.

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
| all suite gates | test names without prefix; rest, coupling scenes, collision at 20k, stack and speed measured by command only | renamed `gate_*`; those gates added as `gate_scenes` tests; measured-level guards added as `regress_*` | lead's instruction: every brief gate is a `gate_*` test |
| G1 GPU | stated RMS ≤ 1e-4 m before the first run. bce5824 asserted bit-identity for frames 0–2 plus "device ≤ precision divergence" (set after seeing data); 616d951 dropped the second check | **asserts RMS ≤ 1e-4 m** plus pre-contact bit-identity | the stated tolerance was never asserted. The post-hoc criterion is not kept, since it was not a pre-stated gate. |

## 3. Causes and what would close them

- **A3–A5, R1, R3 (stiff static answers, residual motion).** The cause is the static bias of one-sweep XPBD from λ = 0. Load also propagates only about one element per sweep, and that gets worse with resolution; the cantilever (a fourth-order operator) is the extreme case. Closing it needs a global or Newton–PCG solve for stretch and bending (see `soft2.md` §9). Confidence in this cause: high for the strip, since 320 × 16 sweeps gives −0.94 %. Medium for the cantilever, because the global solve has not been tried.
- **A7/A8.** The angular gate is met (1.8e-13 / 3.0e-13) only with every constraint direction frozen, and that diverges on taut ropes. The stability guards cost exactness. Solid and coupled linear momentum miss at the 2e-12 level because f64 rounding accumulates over stiff substeps. A fix would be compensated summation of velocities, or an impulse-form velocity update (not tried).
- **A9.** The cause is spurious elastic energy from unconverged stretch. The rise shrinks with substeps: 0.12 / 0.012 / 1.5e-5 J at 20 / 80 / 320 substeps with tethers.
- **B2, R2.** A heavy rigid body on light cloth needs a joint (coupled) solve; per-substep impulse exchange diverges.
- **C2, C3, S1.** Self-contact costs 67–76 % of the frame, from fail-safe CCD passes and the swept-box broad phase. Closing this needs a cheaper CCD, incremental broad phase and GPU self-collision.
- **G1.** After first contact, friction's static/kinetic switch amplifies last-bit differences. This is a criterion problem as much as a kernel problem. A tolerance on contact-free scenes, or per-frame statistics, would have to be agreed with the lead before it is set.
- **C1, C2 (crossings that remain).** Some crossings survive the fail-safe passes even when stepping substep by substep. Self-contact is a post-projection after the elastic solve, so it carries no guarantee. Closing this needs a method that guarantees zero crossings by construction (for example a barrier, or a conservative step bound). This is slice-2 item 4.
- **B3.** Not diagnosed yet. A guess, unconfirmed: the stretch wave from the bar overshoots and the mean velocity includes it.
