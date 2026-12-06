# soft2 gate table

Every gate in `docs/world/briefs/soft2.md`. The tolerance is the brief's, or the one stated in
the test before the first measurement. The "measured" column comes from the command or test
named, run on this 4-core machine on 2026-12-05. "Not met" gates stay in the suite at their
original tolerance and **fail** there with the number. The lead decides what happens to them.

Suite: `cargo test --release -p forma-soft --features gpu --no-fail-fast`. On this commit,
**8 tests fail by design** (the unmet gates below) and every other test passes.

## 1. Gates in the test suite

| # | brief gate | stated tolerance | test (file::name) | measured | status |
|---|---|---|---|---|---|
| A1 | catenary sag, 3 resolutions, convergence order | ≤ 0.1 % each | `gate_rope::catenary_sag_within_0p1_percent_at_three_resolutions` (≤ 1e-3) | +0.0126 / +0.0031 / +0.0008 % at 64/128/256 links; order 2.00 | **met** |
| A2 | pendulum period, rope-suspended mass | ≤ 0.3 % | `gate_rope::rope_pendulum_period_within_0p3_percent` (≤ 3e-3) | −0.0013 % | **met** |
| A3 | hanging strip static stretch vs analytic | ≤ 0.5 % at each of 3 meshes, rubber sheet and cotton | `gate_cloth::hanging_strip_static_stretch_matches_closed_form` | rubber +0.024 / +0.003 / +0.001 %; cotton +0.085 / +0.003 / **+111.8 %** (3×11 / 5×21 / 9×41) | **not met** (cotton 41 rows); test fails |
| A4 | resolution independence of stretch | 3 meshes within a 0.5 % band | same test | rubber 0.023 %; cotton **111.8 %** | **not met** (cotton); test fails |
| A5 | cantilever vs beam theory, valid range (δ/L ≈ 4 %) | finest of 3 meshes ≤ 3 %, error shrinking | `gate_cloth::cantilever_matches_beam_theory_in_small_deflection` | cotton +1,635 / +2,090 / +2,191 %; denim +1,545 / +2,073 / +2,181 % (n = 8/16/32); error grows with n | **not met**; test fails |
| A6 | Cusick drape coefficient, cotton | DC in 0.30–0.63 (range from the engine's material table: Žunič Lojen 2007; AJER review) | `gate_cloth::cusick_drape_coefficient_of_cotton_in_measured_range` | 0.386; 0 self-intersections | **met** |
| A7 | linear momentum, f64, no contact | ≤ 1e-12 relative | `gate_conservation::momentum_of_free_{cloth,rope,solid}` | cloth 4.21e-13, rope 4.89e-13, solid **2.03e-12** | met (cloth, rope); **not met** (solid) |
| A8 | angular momentum, f64, no contact | ≤ 1e-12 relative | same three tests | cloth **5.88e-10**, rope **8.01e-8**, solid **8.17e-12** | **not met**; all three tests fail |
| A9 | energy never increasing without input | largest one-frame rise ≤ 1e-9 J (hanging cotton, 20 substeps, 90 frames) | `gate_conservation::energy_never_increases_without_input` | **0.828 J** | **not met**; test fails |
| B1 | coupled-system momentum (stated tolerance) | linear ≤ 1e-12 relative (ball into free cloth, zero g) | `gate_coupling::coupled_linear_momentum_through_impact` | **1.76e-12** (angular 1.23e-3, reported only) | **not met**; test fails |
| G1 | GPU kernel vs f32 CPU shadow, software adapter | RMS ≤ 1e-4 m after 10 frames (sphere drape 41²) | `gpu_shadow::gpu_matches_f32_cpu_shadow` (feature `gpu`) | **3.62e-3 m** (f32 vs f64 on CPU: 6.76e-3 m); bit-identical frames 0–2 | **not met**; test fails |
| D1 | determinism (rules) | identical bytes | `determinism::bitwise_identical_across_threads_*` | identical at 1/2/4 threads, f64 and f32 | **met** |

The suite also holds these tests, which are not brief gates: `derivation::quadratic_bending_matches_plate_energy_on_a_cylinder`, `energy_rises_shrink_with_substeps` (an extra measurement, not a substitute for A9), `solid_spin_stays_finite_and_bounded`, and 10 unit tests.

## 2. Gates measured by command (not in the test suite)

| # | brief gate | stated | command | measured | status |
|---|---|---|---|---|---|
| C1 | zero penetration | 0 crossings, 0 obstacle penetrations | `cargo run --release -p forma-soft --example debug_self` (41² sphere drape, every substep, 60 frames) | 0 / 0 | **met** at 1.7k vertices |
| C2 | zero penetration at 20k | same | `soft2-bench drape_sphere --n 141 --frames 60` (`results/speed_cpu.txt`) | **81** crossings, 0 obstacle penetrations | **not met** |
| C3 | five-sheet stack | 0 crossings, stable | `run_baselines.sh` (`results/baselines.txt`, 31² sheets, 4 s) | **1,082** crossings (Blender 10,003); 2,285 ms/frame | **not met** |
| B2 | box resting on a held cloth | coupled, stable | `cargo run --release -p forma-soft --example rest` | caught by tethers, **diverges after ≈ 9 s** | **not met** |
| B3 | cloth dragged by a moving body | follows | `soft2-bench cloth_dragged` | follows at 0.500 m/s, 0 penetrations | **met** |
| B4 | rope lifting a mass | lifts | `soft2-bench rope_lifts_mass` | lifts 1 kg at 0.2000 m/s | **met** |
| R1 | rest: cloth on box | < 1 mm/s by 6 s, held 10 s | `--example rest` (`results/rest_v2.txt`) | 1.73 mm/s after the loop; ≤ 5.05 mm/s over the next 10 s; a poke did not wake it | **not met** |
| R2 | rest: box on held cloth | < 1 mm/s by 3 s, held 10 s | same | diverges (68.6 m/s) | **not met** |
| R3 | rest: tablecloth | < 1 mm/s by 4 s, held 10 s | same | 6.1–7.8 cm/s; never asleep; wakes when poked | **not met** |
| R4 | wakes when touched | wakes | same | tablecloth and box-on-cloth: yes; cloth on box: **no** | **not met** (1 of 3) |
| S1 | 20k drape with self-collision | ≤ 40 ms/frame | `soft2-bench drape_sphere --n 141 --frames 60 --threads 4` | **806** ms (2 threads 1,223; 1 thread 2,154) | **not met** (20×) |
| S2 | 100k measured | measure | `soft2-bench drape_sphere --n 317 --frames 3` (`results/speed_100k.txt`) | 212 ms without self-collision, 993 ms with it (first 3 frames, before contact) | measured |
| S3 | per-stage profile, thread scaling | report | `results/speed_cpu.txt` | self 67 %, broad 18 %, bending 6.5 %; 1→2→4 threads 1.76×, 2.67× | reported |
| S4 | GPU one-command benchmark | exists | `cargo run --release -p forma-soft --features gpu --bin soft2-bench -- gpu --n 317 --frames 60` | lavapipe 149 ms (20k), 465 ms (100k); real GPU **unverified** | delivered |

## 3. Gates changed since the first commit (09b0670), before → after

| gate | before | after (this commit) | why |
|---|---|---|---|
| A3/A4 cotton 41 rows | asserted at all 3 meshes (ec490ec) | **removed** from the assertion in 9e9d358 → **restored** | the removal broke the rules; it stays failing at +111.8 % |
| A3/A4/A5 solver settings | 80 substeps × 8 iterations, warm start, 600 frames | 80 × 16, settle damping 5, 180 frames (strip), 600 frames (cantilever) | warm start diverges on stiff cloth. Re-measured on this commit with the old settings: cotton 9×41 **−1,490,593 %**, against +111.8 % now. The tolerance is unchanged. |
| A5 cantilever | test in ec490ec (≤ 3 %, shrinking) | **deleted** in 9e9d358 → **restored**, same tolerance; now reports both fabrics before it fails | the deletion broke the rules |
| A7/A8 cloth, rope | 1e-12 linear and angular | angular raised to 1e-8 / 1e-6 and tests renamed in 9e9d358 → **restored** 1e-12, original names | loosened to get green; now fails |
| A7/A8 solid | 1e-12 | raised to 1e-11 in 9e9d358 → **restored** 1e-12 | same |
| A9 energy | `energy_never_increases_without_input`, rise ≤ 1e-9 J | replaced in 9e9d358 by `energy_rises_shrink_with_substeps` (a weaker property, with tethers added) → **original restored**; the replacement is kept as an extra test | substitution broke the rules |
| B1 coupled momentum | stated 1e-12 in the doc comment, asserted 1e-11 since 616d951 | **asserts 1e-12** | assertion did not match the stated tolerance |
| G1 GPU | stated RMS ≤ 1e-4 m before the first run. bce5824 asserted bit-identity for frames 0–2 plus "device ≤ precision divergence" (set after seeing data); 616d951 dropped the second check | **asserts RMS ≤ 1e-4 m** plus pre-contact bit-identity | the stated tolerance was never asserted. The post-hoc criterion is not kept, since it was not a pre-stated gate. |

## 4. Causes and what would close them

- **A3–A5, R1, R3 (stiff static answers, residual motion).** The cause is the static bias of one-sweep XPBD from λ = 0. Load also propagates only about one element per sweep, and that gets worse with resolution; the cantilever (a fourth-order operator) is the extreme case. Closing it needs a global or Newton–PCG solve for stretch and bending (see `soft2.md` §9). Confidence in this cause: high for the strip, since 320 × 16 sweeps gives −0.94 %. Medium for the cantilever, because the global solve has not been tried.
- **A7/A8.** The angular gate is met (1.8e-13 / 3.0e-13) only with every constraint direction frozen, and that diverges on taut ropes. The stability guards cost exactness. Solid and coupled linear momentum miss at the 2e-12 level because f64 rounding accumulates over stiff substeps. A fix would be compensated summation of velocities, or an impulse-form velocity update (not tried).
- **A9.** The cause is spurious elastic energy from unconverged stretch. The rise shrinks with substeps: 0.12 / 0.012 / 1.5e-5 J at 20 / 80 / 320 substeps with tethers.
- **B2, R2.** A heavy rigid body on light cloth needs a joint (coupled) solve; per-substep impulse exchange diverges.
- **C2, C3, S1.** Self-contact costs 67–76 % of the frame, from fail-safe CCD passes and the swept-box broad phase. Closing this needs a cheaper CCD, incremental broad phase and GPU self-collision.
- **G1.** After first contact, friction's static/kinetic switch amplifies last-bit differences. This is a criterion problem as much as a kernel problem. A tolerance on contact-free scenes, or per-frame statistics, would have to be agreed with the lead before it is set.
