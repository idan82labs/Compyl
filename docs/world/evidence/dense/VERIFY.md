# Verification of the dense track (head 4ee3d37, base 21ea9fc)

## Final report

1. **Two-level = flat.** 9/9 built-in scenes bit-identical (reproduced). My random scenes (mirror, shear, nested scales, degenerate triangles, overlaps, 10⁶ instances): identity instances exact; transformed ones differ on 0.01–0.2 % of rays (f32 rounding), direct-light images 72–75 dB (< 80). **Bug:** exact duplicates return the *higher* instance id, against the documented tie order (failing test). Holds for identity instances.
2. **Bounces.** 63.7/65.6/74.1 dB reproduced. The ±1-ulp control equals a seed change on `skewed` (25.6 vs 22.0 dB): the replacement gate accepts ≥ 22.6 dB with 100 % of pixels off and drops the id criterion — **not legitimate**. My convergence test (3×8 runs × 256 spp, Welch z vs a flat/flat null; detects ≥ 0.013–0.15 % global bias): indistinguishable, RMS ∝ 1/√N, furnace equal — **holds**. But 1 km from the origin two-level leaks 2.4–5× more light than flat into a closed room.
3. **Offset.** Fixes millimetre scale, but loses 17 % of contact-shadow pixels at 1 km, 100 % at 10 km, 4–31 % with the camera 180 m–1.8 km away (base 0–2 %): it scales with the camera origin and the largest coordinate. Three failing tests. **Does not hold.** Existing suites (Cycles parity 5/5) pass identically at base and head; `perf` T-I3 fails at both.
4. **Speed-up** +27.6/12.6/15.0 % reproduced (same rays, images, splits). **Cause:** flat `Geo::trace` is `#[inline(always)]` into the integrator; out of line, flat gains 15–22 % and the single-mesh gap is −3/+2 %; Cornell keeps +17 % (other tree). TLAS 3.78/35.2 ms, 3.6 M tris/s, 108 B/tri, 187–192 B/instance hold.
5. **LOD.** 0.14/−0.02 dB reproduced, but the metric is noise-relative: 0.48/0.36 dB at 256 spp, ≈ 1.7 dB projected at 1024 spp. "0 toggles" is by construction. Warehouse switch frames: 2.4× the error change of quiet frames. Hausdorff under-estimated 19–36 % on 4/24 levels. **By construction only.**
6. **Cycles.** Not sabotaged (same resolution, counts, bounces, threads; no clamp, denoiser, adaptive sampling). Unfair: TTFP includes `import bpy` (0.43 s; machine 4.5× → 1.6–2.7×); Cycles frames include ≈ 140 ms of EXR write + reload (machine 1.47× → **0.73–0.80×**, ours slower); "equal noise" ignores bias while the warehouse's converged images differ 12 % RMS (pre-existing, also our flat path): 5.1× → 1.2× against Cycles' converged image. Street not re-run.
7. **10⁹ triangles:** 84.1 MB (kernel `ru_maxrss`), rendered. Holds.
8. **GPU:** numbers identical; T-G3 fails identically at base; the proposed fix passes. Holds.
9. **Determinism:** identical bytes across 1–4 CPU threads, and on lavapipe across runs and `LP_NUM_THREADS`. Holds.
10. **Honesty:** relaxed gate; scale test passes by construction (asserts 40 dB); LOD normal criterion tuned on the gate scene (disclosed); 8-bounce GPU number omitted; silent SKIP-passes. No `#[ignore]`, `unsafe`, special cases.

**Merge with conditions:** fix the offset (no camera term, per-component) or keep the base offset until the three tests pass; fix the tie-break; replace the control gate with a convergence test; restate T36 (no import/IO; machine animation a miss; warehouse noise row unresolved); move the flat traversal out of line before quoting speed-ups; apply the T-G3 fix.

# Evidence

Independent red-team check, 2026-12-05/06. Machine: 4 vCPU, 15 GiB, no GPU; GPU = lavapipe
(llvmpipe, LLVM 20.1.2) only; Blender 5.3.0 (`pip install bpy`) in a venv outside the repository.
Scripts: `bench/world/dense/verify/` (`verify` and `offset` binaries, `tests/regressions.rs`,
`scripts/*.py`). Release builds; load averages are printed in every log line (timings were taken
with nothing else running unless stated). Nothing in the track's code or tests was edited; three
experiments were made on a scratch copy and are described below (inlining, ray offset, the
proposed `buffers.rs` fix).

## Summary

| # | Claim | Reproduced | Independent | Verdict |
|---|---|---|---|---|
| 1 | two-level = flat (9/9 bit-identical) | 9/9 bit-identical | identity instances exact on my random scenes (0/300k rays differ, images bit-identical) when triangles are not degenerate; **transformed** instances: 0.01–0.10 % of rays disagree, direct-light images 72.5–75.2 dB (< 80 dB strict); 10⁶ instances: 0 hit/miss flips in 300k rays, 64.9 dB; **exact overlaps: tie-break bug** (failing test) | holds for identity instances; transformed instances agree only to f32 rounding; documented tie order **does not hold** |
| 2 | bounces: 63.7 / 65.6 / 74.1 dB; "no worse than ±1 ulp control" | 63.7 / 65.6 / 74.1 dB | convergence test: two-level vs flat indistinguishable from flat vs flat on all three scenes; furnace equal; **light leaks 2.4–5× flat at 1 km**; **contact shadows lost far from the origin** (failing tests) | convergence holds; the control gate is **not legitimate** (vacuous on `skewed`); offset bias **does not hold** |
| 3 | offset change safe on the flat path | existing suites pass identically at base and head (§10) | better than base at mm scale; **worse at ≥ 1 km and with a distant camera** (17–100 % of shadow pixels lost) | **does not hold** |
| 4 | two-level +12–25 % rays/s | +27.6 / +12.6 / +15.0 % | **cause: `#[inline(always)]` flat traversal inlined into the integrator**; out of line, flat gains 15–22 % and the single-mesh gap is −3 % / +2 % | speed-up is an artefact; ≤ 10 % loss gate holds |
| 4b | TLAS 3.15 / 31.5 ms; 108 B/tri; build 3.6–3.9 M/s | 3.78 / 35.2 ms (loadavg 2.4); 108.4 B/tri; 3.55–3.59 M/s | 1e6 instances: TLAS 664 ms, 187 B/instance | holds (B/tri is a size count, not a measurement) |
| 5 | LOD ≤ 1 dB; 0 toggles vs 160 | 0.14 / −0.02 dB (16 spp) | 0.48 / 0.36 dB at 256 spp, ≈ 1.7 dB projected at 1024 spp (machine); Hausdorff under-estimated by 19–36 % on 4/24 levels; switch frames 2.4× the error change of quiet frames (warehouse) | ≤ 1 dB **by construction of a noise-relative metric**; 0 toggles by construction |
| 6 | T36 vs Cycles | rows reproduced within ±20 % | Cycles times include `import bpy` and per-frame EXR read-back (machine animation 0.73–0.80×, ours slower); warehouse converged images differ 12 % RMS | **partly unfair** (§6) |
| 7 | 1.04e9 tris at 85 MB | 84.5 MB (own VmHWM) | 84.1 MB (kernel `ru_maxrss`), rendered, TTFP 191 ms | holds |
| 8 | GPU two-level = flat kernel; T-G3 diagnosis and fix | all numbers identical | T-G3 fails identically at base; with the proposed fix 113.9 dB, 8/8 | holds |
| 9 | determinism | — | CPU: identical bytes for 1/2/3/4 threads (6 scenes incl. warehouse + LOD); GPU lavapipe: identical across runs and `LP_NUM_THREADS` 1/4 | holds |

## 1. Two-level against flat (`verify trees|million|ties|depth`)

* Built-in scenes: `dense_two_level` reproduced: 9/9 bit-identical (colour, depth, id).
* Random scenes, 400 instances, 5 meshes (bolt, smooth sphere, box, open sheet, and optionally a
  mesh of degenerate triangles), transform classes: moderate, nested (parent uniform scale
  1e-3…1e3 × compensating child), anisotropic (condition ≤ 1e3), tiny (1e-3…1e-2), each with
  mirroring (det < 0) and shear at 35 %, 8 % exact duplicates. Rays aimed at triangle interiors,
  compared ray by ray against the flat BVH of `flatten()`:

| | identity (`TwoLevelUnique`) | transformed (`prepare`) | loader path (`TwoLevel`) |
|---|---|---|---|
| clean meshes, 3 seeds | 0 / 300k rays differ; images bit-identical | 29–204 / 200k rays (0.01–0.1 %); 0-bounce 72.5 / 73.8 / 75.2 dB; 4-bounce 71.1 / 40.6 / 60.6 dB | 7–66 / 100k |
| + degenerate mesh | 15–30 / 100k (images still bit-identical) | ≈ 0.9 % of rays (up to 2.2 % on tiny instances) | similar |

  The identity differences come from Möller–Trumbore false hits on near-degenerate triangles
  (`det` threshold absolute, 1e-12): a huge sliver reported a hit at t = 2.44 outside its own
  bounding box (entry 5.92); which BVH visits it decides the result — a pre-existing numeric
  weakness of `tri_hit`, not of the two-level code. No class (mirror, shear, nested, tiny) is
  singled out; tiny instances have the highest rate (≤ 0.2 %), as expected from f32 rounding.
* **Tie-break bug.** `accel/tlas.rs` documents "equal t → lower (instance id, primitive id)".
  For two exact copies of an instance the two-level path reports the **higher** id on 158/158
  and 166/166 mismatching rays (flat: always the lower): the copy visited first wins because the
  BLAS root/child boxes are culled against `best.t` and a cap lying on its box face rounds to an
  entry slightly beyond `t`. Failing test `duplicate_instances_follow_the_documented_tie_break`
  (3,087 of 20,000 rays). Effect: id/material of coincident surfaces (z-fighting, contact faces —
  2.7 % of id pixels differ between two-level and flat on the warehouse without bolts).
* 10⁶ instances of a tetrahedron: two-level prepare 809 ms (TLAS 664 ms), 187.4 B/instance;
  flat (4M tris) 7.3 s, peak 1,295 MB; 300k rays: 0 hit/miss flips, 8 object flips; images
  64.9 dB (0 bounces), 59.6 dB (3 bounces).

## 2. Bounces and the control gate (`verify converge|seed-control|furnace|leaks`)

* **The control.** At the test's own size, flat vs flat with **another seed**: bolts 22.2 dB,
  skewed 22.0 dB, character 34.3 dB. The ±1 ulp control gives 63.6 / **25.6** / 61.4 dB, so on
  `skewed` the control is as different as an independent seed (99.3 % of pixels) and the relaxed
  gate accepts any image ≥ 22.6 dB with up to 100 % of pixels off. The relaxed branch also drops
  the id-pixel criterion. Before → after: "PSNR ≥ 80 dB, ≤ 0.1 % px, ≤ 0.1 % id px" → "that, or
  PSNR ≥ min(ctrl, 80) − 3 dB and px ≤ 2·ctrl". Verdict: **not a legitimate gate** (a diagnostic
  at best); the residual itself is legitimate rounding, shown by the test below.
* **Convergence test** (96×64, 8 bounces, 3 groups × 8 runs × 256 spp: flat F1, flat F2, two-level
  T, all seeds distinct). Per pixel·channel Welch z between groups; null = F2 vs F1. Results
  (mean z / mean z² / |z|>4): bolts null −0.012 / 1.132 / 0.10 %, T−F1 −0.016 / 1.158 / 0.10 %;
  skewed null +0.001 / 1.157 / 0.16 %, T−F1 −0.008 / 1.140 / 0.15 %; character null +0.022 /
  1.185 / 0.17 %, T−F1 +0.012 / 1.158 / 0.16 %. RMS of group means over 256…2048 spp: ratio
  (T−F)/(F2−F1) 0.99–1.04 (bolts), 0.95–1.01 (skewed), 0.77–1.49 (character, fireflies); log-log
  slopes −0.48 / −0.47 (bolts, skewed; −0.5 expected). Power (5σ): a global relative bias ≥ 0.013 %
  (bolts), 0.15 % (skewed), 0.014 % (character), or ≥ 0.4 / 10.7 / 0.7 % confined to 1 % of the
  pixels. **Verdict: two-level converges to the flat image; no bias detected.**
* White furnace, 40 instanced/scaled/mirrored/sheared balls and bolts, 64 bounces, 256 spp:
  flat / two-level object mean 0.99652 / 0.99650 (origin), 0.99655 / 0.99654 (×1e-3), 0.99653 /
  0.99657 (×1e3), 0.99879 / 0.99908 (10 km). Built-in furnace 0.99930. Equal.
* Leaks: closed room from 6 instances of one quad, lit only from outside. Origin: 0–1 lit
  pixels for both. **1 km from the origin: two-level 181 vs flat 77 lit pixels of 16,000 (exact
  seams), 117 vs 22 with panels overlapping 1 % (no crack exists)**; mean leaked radiance 2.5e-4
  vs 5.9e-5. Two-level is 2.4–5× leakier there.
* Offset (see §3): failing tests `contact_shadow_is_independent_of_world_position`,
  `…_of_camera_distance`, `rendered_shadows_survive_at_10_km`. The builder's scale test scales the
  camera with the scene, which a relative offset passes **by construction**; it asserts ≥ 40 dB
  while reporting ≥ 159 dB.

## 3. The ray-offset change (base vs head, `offset` binary + `verify offset-compare`)

Same physical scene (floor, boxes 2–30 cm, sun, direct light), reference = base at the origin.
Shadow pixels lost (lit pixels darkened):

| variant | base (0.1 mm, T_MIN 1e-4) | head (2⁻¹⁵·max\|p\|,\|o\|, T_MIN 0) |
|---|---|---|
| origin / grazing sun | 0 / 0 % | 0 / 0 % (77 dB) |
| 1 km from origin (grazing) | 0 % (0 %) | **17.3 % (26.1 %)** |
| 10 km / 30 km | 2.1 % / 0.1 % | **100 % / 100 %** |
| mm scale, camera close | 53.6 % | 0 % |
| camera 180 m away (unit scene / mm scene) | 0 % / 59.1 % | **4.0 %** / 4.0 % |
| camera 1.8 km away (unit / mm) | 0 % / 59.1 % | **30.8 %** / 30.8 % |
| km scale | 0 % | 0 % |
| whole scene tilted 21°: origin / 1 km / 10 km | 0 / 0.1 / 1.0 % — **acne speckle at 10 km** (30.1 dB) | 0 / **17.9** / **100 %** (26.5 dB) |

`verify_offset_sheet.png` (rows: origin, 1 km, 10 km, 30 km, mm close, mm ×100, mm ×1000,
unit ×100, unit ×1000, km scale, tilted origin / 1 km / 10 km, grazing origin / 1 km / 10 km;
columns: reference, base, head). Cause: the offset is 2⁻¹⁵ × the largest coordinate of the hit
point **and of the previous ray's origin** (the camera for primary hits), applied along the normal
even when the coordinate along the normal is exact (floor at z = 0): 0.3 m at 10 km, 5.6 cm for a
camera 1.8 km away. Dropping the origin term would remove the camera dependence; a per-component
offset of the hit point (Wächter & Binder, Ray Tracing Gems ch. 6) would also remove the
dependence on the other coordinates. The base offset shows acne only on the tilted floor at 10 km
(an axis-aligned floor at z = 0 has exact z): head trades that acne for lost shadows from 1 km on.
Existing test suites before/after: §10.

## 4. Speed (`verify speed|speed-cause|trace-bench`, `dense_perf`)

* Reproduced (320×180, 16 spp, 4 bounces, 4 threads, loadavg 0.4–0.7): Cornell 11.51 → 14.68
  Mrays/s (+27.6 %), character 13.84 → 15.59 (+12.6 %), 980k-tri sphere 8.73 → 10.04 (+15.0 %).
  Ray counts identical (2,548,310 / 3,655,948 / 1,527,584), images bit-identical, same splits
  (node multisets equal), `MAX_LEAF` 4 in both, same any-hit early exit.
* On one merged mesh (identical splits), a bare single-thread loop over 1–2M rays: flat
  4.99 / 4.21 / 1.95 Mrays/s vs two-level 4.41 / 3.43 / 1.77 (Cornell / character / sphere) — the
  two-level traversal is **not** faster; node numbering (sequential vs parallel build) moves
  results ±10 % either way.
* Experiment (scratch copy, flat loop moved into an `#[inline(never)]` function, nothing else):
  flat 13.22 / 16.95 / 10.58 Mrays/s; two-level 15.41 / 16.44 / 10.81 → **+16.6 % / −3.0 % /
  +2.2 %**. Cause: `Geo::trace` is `#[inline(always)]` and is inlined into `radiance` at every
  trace/occlusion site; the two-level path calls an out-of-line function. Cornell's remaining
  +17 % is a genuinely different tree (12 per-mesh BLASes). The flat reference — and every
  flat row of T36 — is ~15–22 % slower than it needs to be.
* `dense_perf` (loadavg 2.2–2.5): TLAS rebuild 3.78 ms (10k), 35.15 ms (100k); build 3.55 /
  3.59 M tris/s parallel, 1.01 / 0.93 sequential; 108.4 B per unique triangle (computed from
  vector sizes); 192 B/instance; cloth refit 3.27 ms vs prepare 26.6 ms, guard fires.
  Refit-vs-rebuild rule: rebuild when SAH > 1.6× the last build (checked in code).

## 5. LOD (`verify lod-hausdorff|lod-move|lod-converged`)

* T36 rows reproduced: machine 0.138 dB, warehouse −0.019 dB at 16 spp vs a 64-spp reference.
  The metric is relative to Monte-Carlo noise. Converged: systematic LOD MSE 7.1e-5 (machine,
  PSNR of the LOD error alone 41.5 dB) and 5.0e-6 (warehouse, 53.0 dB); the "loss" is 0.48 / 0.36 dB
  at 256 spp and grows with spp (≈ 1.7 dB at 1024 spp for the machine). The ≤ 1 dB budget holds
  only at low sample counts.
* Hausdorff, exact point–triangle distance (vertices, edge midpoints, 20k samples per side) on
  gear, bolt, smooth sphere, warehouse bolt: 20/24 levels equal to the reported value; 4 larger:
  gear L3 ×1.35, L4 ×1.22, warehouse bolt L4 ×1.19, L5 ×1.36. Selection can exceed the 1-px bound
  by that factor. Closed gear stays closed (0 open edges at every level).
* Camera dolly 0.6× → 2× → 0.6× (240×135, LOD vs full, same seed per frame): machine — frames
  with level switches change the LOD error by the same amount as quiet frames (|ΔE| mean
  0.0129 vs 0.0130), no popping; silhouette 0.03–0.10 %. Warehouse — switch frames 0.0036 vs
  quiet 0.0015 (2.4×), and hysteresis delays refinement when approaching (silhouette 0.13–0.20 %
  vs 0.04–0.07 % at the same distance going out). No cracks seen (`verify_lod_move_*.png`:
  full | LOD | level). The "0 toggles" test jitters the camera ±1.7 % inside a 25 % band: 0 by
  construction.

## 6. T36 against Cycles (`run_repro.sh`, `cycles_fair.py`, `compare_t36.py`, masks)

Same resolution (480×270), counts (machine 1,337 / 952,332; warehouse 103,021 /
1,041,734,162 from Blender's depsgraph), 4 bounces, no clamping, caustics on, denoise off both,
adaptive off, box filter, 4 threads both. Light tree on (Cycles default). Cycles BVH:
`debug_bvh_type = DYNAMIC_BVH` with persistent data on for every measurement (effect not
measured). Math-node Fresnel material costs nothing measurable (Principled: same ms/spp).
Warehouse static geometry matches (rack/bin coverage masks 0.19 / 0.23 % disagreement).
Found:
* **TTFP includes `import bpy`** (0.41–0.46 s). Without it: machine 1.6–2.7× (claimed 4.5×),
  warehouse ≈ 4.7× (7.2×).
* **Animation frame includes an EXR write + reload + Python pixel read-back** on Cycles only:
  measured in blocks within one process (`cycles_anim_split.py`, both orders), 244–252 ms per
  machine frame that way vs 101–111 ms rendering without a file; warehouse 748 vs 637 ms.
  Quiet re-run: ours 137.8 ms (machine), 132.7 ms (warehouse). Machine animation **0.73–0.80×
  (ours slower)**, claimed 1.47×; warehouse 4.8×, claimed 6.0×.
* **Time to equal noise uses each renderer's own seed-to-seed variance** and ignores bias.
  Machine: converged images agree (mean ratio 1.0004, systematic RMS ≈ 0) → 0.59× confirmed.
  Warehouse: converged images (1024 spp each) **differ by 12 % RMS** (structured: left racks up
  to +8 % in ours, right −3 %), present with direct light only (+5.6 %), with or without bolts,
  in our flat path too, independent of the ray offset — a pre-existing renderer difference, not
  resolved which side is right. Against Cycles' converged image ours needs 18.7 spp (not 3.9) to
  match Cycles' 16-spp error: 1.2×, not 5.1×.
* Street: not re-run (time).
Verdict: settings are not sabotaged, but TTFP and animation favour ours by measuring Python/IO on
the Cycles side only, and the warehouse noise row compares different images.

## 7–9

* 1.04e9 triangles: peak 84.1 MB (`ru_maxrss` of the process, `scripts/peakmem.py`), rendered,
  first pixel 191 ms. Holds.
* GPU: all `dense_gpu` numbers reproduced exactly; T-G3 fails at base and head with the same
  error; the proposed `buffers.rs` diff makes it pass (113.9 dB, 8/8). The doc quotes 2-bounce
  instanced numbers only; at 8 bounces `skewed` is 58.1 dB (flat kernel 54.3).
* Determinism: CPU bit-identical for 1/2/3/4 threads (cornell flat, bolts, skewed, random tree,
  character recovered; warehouse two-level and LOD at 1 vs 4 threads). GPU (lavapipe): identical
  across 3 runs and `LP_NUM_THREADS` 1 vs 4 (bolts, skewed, cornell). CPU ≠ GPU bytes (by design).

## 10. Honesty and existing tests

* Gate rewordings: §2 (strict → control, id criterion dropped: **not legitimate**); scale test
  asserts 40 dB (by construction, §2); LOD popping test changed from ±3 cm/"≤ n toggles" to
  ±0.3 m/"0 toggles" inside the band (by construction, legitimate as a hysteresis unit test);
  the 2° LOD normal criterion was added after the machine scene failed (7.81 dB) — disclosed,
  but tuned on the gate scene; "+12–25 % with unknown cause" presented as meeting a ≤ 10 %
  loss gate (§4).
* Silent passes: GPU tests print SKIP and pass without an adapter; `dense_perf` passes without
  `FORMA_DENSE_PERF=1`; T-I2 of the Cycles suite passes without `FORMA_RENDER_NIGHTLY=1`.
* No `#[ignore]`, no `unsafe`, no benchmark-scene special cases in renderer code.
* Existing suites, base 21ea9fc vs head (release, CPU unless stated):
  * `core` 12/12 and `naga` 2/2 at both.
  * Cycles parity (`tests/cycles.rs`, `FORMA_BLENDER_PY` set, `FORMA_RENDER_NIGHTLY=1` so T-I2
    ran): **5/5 at both** (3,294 s base, 3,538 s head, both suites concurrently, loadavg ≈ 8);
    every number equal to ≤ 0.1 dB / 0.0001 SSIM (light kinds 44.5 / 39.9 / 26.8 / 39.4 / 40.1 /
    49.3 dB; T-I1 lum 1.0005 / 1.0001; T-I2 45.9 / 55.1–55.2 dB; T-U5 ≤ 0.0002 px). The offset
    change does not show in these scenes (all near the origin, camera within a few metres).
  * `gpu` on lavapipe: 7/8 at both, T-G3 failing at both (fixed by the proposed diff).
  * `perf`: **T-I3 character fails at both** (RMSE slope −0.703, limit −0.5 ± 0.05; identical
    numbers) — pre-existing, not mentioned in `dense.md`.
  * Track tests at head: `dense_two_level` 7/7, `dense_lod` 4/4 (its `bolts` case keeps every
    instance at level 0, so its 0.00 dB loss tests nothing), `dense_perf` 4/4 with
    `FORMA_DENSE_PERF=1`, `dense_gpu` 5/5 and `dense_naga` 2/2 on lavapipe.
  * Verification tests (`bench/world/dense/verify/tests/regressions.rs`): 4 failing at head —
    `duplicate_instances_follow_the_documented_tie_break`,
    `contact_shadow_is_independent_of_world_position`,
    `contact_shadow_is_independent_of_camera_distance`, `rendered_shadows_survive_at_10_km`.

# Re-verification (builder head 3047423, merged into this branch)

2026-12-06, same machine (4 vCPU, lavapipe, Blender 5.3.0, Mitsuba 3.9.1 `scalar_rgb` from
PyPI in the venv outside the repository). Fresh inputs: new scenes in `verify adv`,
`adv-coincident`, `adv_flat` (also built at 21ea9fc), `oracle64`, `cpu-gpu`, new seeds for
`trees`/`ties`, a random-tree convergence scene, and a third referee for the warehouse
(`scripts/referee_direct.py`). Two new failing tests in `tests/regressions.rs`; the original
four pass.

| # | Builder's claim | My result | Verdict |
|---|---|---|---|
| 1 | offsets from per-component error bounds, no camera term; 3 contact-shadow tests pass | the 4 original tests and the whole offset sheet pass (no loss from camera distance or 1–30 km beyond base's 2 %; mm scale fixed). **New:** the offset grows with triangle size and sliver shape, near the origin: tilted 2 km ground (two triangles) loses **22 %** of the shadows of 2–30 mm parts (20 km: 59 %; base 0.4 % / 2.4 % + 10 % acne); sliver fans apex 1e-3 / 1e-5 rad lose **6 % / 99.9 %** (base 0 % / 1 %). Cause: `mt_bound` bounds `|s|` by `|e1| + |e2|` (whole triangle) and divides by the area. Failing tests `small_shadows_on_a_large_ground_triangle`, `small_shadows_on_sliver_triangles`. Instanced ground ×200 at 10 km: two-level 28.9 % lost vs flat 16.7 % (f32 limit, both). Leaks at 1 km: two-level 94 ≤ flat 122 px (flat was 77 at 4ee3d37) | **partly holds** — regression on large/thin triangles |
| 1b | T-G1 cornell 80.8 dB | reproduced; not stable: same tolerance over 3 sizes × seeds 1–3 × 0/1/16 bounces gives 80.8–124 dB (seed 2: 104.5, seed 3: 118.9; direct light 113–124); differing pixels 0.002–0.016 % as before — a few divergent bright paths, not a systematic error; margin at the gated seed 0.8 dB | holds, fragile |
| 2 | tie-break 3087/20000 → 0 | 0 mismatches on fresh seeds; exact duplicates of a mesh 1 km from its local origin hit by 1–11 mm rays: 20,000/20,000 first copy (flat and two-level); nearly coincident sheets (δ 1e-2…1e-6 m, origin and 1 km): upper sheet always, two-level = flat ids | holds |
| 3 | control gate removed, convergence test adopted; strict 80 dB missed at 8 bounces as f32 instance rounding | random-tree scene: RMS ratio 0.97–1.05, slopes −0.53/−0.55 (null −0.54), mean z +0.020/+0.030 (2.7σ/4σ nominal, ≤ 0.05 % relative) — marginal, no material bias. "f32 rounding" is **only partly right**: an f64-flattened oracle differs from the f32 oracle by 82–88 dB at 8 bounces (154 dB direct on `skewed`); two-level differs from **both** by 63.6 dB on `skewed` (105 dB direct), on `bolts` 81.2/78.8 dB. The extra difference is the two-level path's own arithmetic (larger instance-error spawn offsets, re-transformed hit/light records), not the scene's rounding. f64 transforms would not close it (two-level is no closer to the f64 oracle); 80 dB needs world-space re-intersection with the oracle's vertex arithmetic and the same spawn bound — keep the convergence test as the gate | convergence holds; explanation incomplete |
| 4 | flat out of line, speed-up withdrawn | flat 13.6 / 17.3 / 10.3 Mrays/s, two-level +8.0 / −9.1 / +0.1 %, rays and images identical | holds |
| 5 | T36 restated render-only | consistent with my numbers (machine animation 0.73–0.80×, TTFP without import) | holds; warehouse row see below |
| 6 | Hausdorff bound conservative; LOD loss on the machine missed | my exact distance ≤ the reported bound on 24/24 levels (ratio 0.96–1.00) | holds |
| 7 | T-G3 fixed, silent skips removed | `gpu` 8/8 (T-G3 151.8 dB), `dense_gpu` 5/5 on lavapipe; only the declared no-adapter SKIP remains. Ray query vs CPU on `skewed` at 4 bounces fell 81.8 → 63.5 dB (not gated) | holds |

## Who is right on the warehouse

Referee: Mitsuba 3 builds the export itself (103,021 instances as shapegroups), casts the
same pixel-centre camera rays, tests visibility with its own robust spawn, and the BSDF is
forma-render's documented formula re-implemented in numpy. Lighting reduced so the referee is
exact: (a) delta sun only (angle 0, no sky), (b) constant sky only (512 cosine samples per
pixel). No bounces in either renderer (1024 spp). Class means on interior pixels
(3×3 neighbourhood on one mesh), `verify_warehouse_referee.png` (referee | ours | Cycles; red/blue =
brighter/darker than the referee):

| class | sun: ours/ref | sun: Cycles/ref | sky: ours/ref | sky: Cycles/ref |
|---|---|---|---|---|
| floor | 0.9994 | 0.9994 | 0.9997 | 0.9996 |
| crates | 0.998 | 0.998 | 1.000 | 1.001 |
| racks | **1.017** | 0.958 | **1.001** | 0.865 |
| bins | **1.003** | 0.925 | **1.002** | 0.922 |

On the pixels where Cycles is > 10 % dark (39 % of lit bin pixels, median 0.71×) ours/ref is
1.000. **Ours is right; Cycles under-lights racks and bins.** Why, on the Cycles side: with
every material a white Lambert, Cycles equals the referee when objects cast no shadows
(1.000 / 1.001 / 1.000 floor / racks / bins) and is 4.5 % / 7.5 % dark with shadows on — extra
occlusion. Not caused by coincident or touching faces (lifting every bin 1 mm and separating
the bin walls from the bin floor changes nothing: 0.922), not by the bolts (removed: Cycles
still 0.915 / 0.933), not by shading normals (Cycles' shading N·L equals its true-normal N·L
and the referee's cos θ to 4 digits), not by the sun direction. The occluding mechanism inside
Cycles is not identified. Bolts: too few interior pixels and smooth normals the referee does
not model exactly — untested. Consequence: the warehouse "equal error against Cycles'
converged image" row (1.26×) measures against a wrong reference and should be dropped or
re-based on a corrected reference.

**Updated recommendation: merge with conditions** — (1) make the spawn bound local to the
spawn point (`|p − v0|` instead of `|e1| + |e2|`, and no division by a sliver's area without a
cap) until `small_shadows_on_a_large_ground_triangle` and `…_on_sliver_triangles` pass;
(2) drop the warehouse "equal error vs Cycles' converged image" row (Cycles is the biased side)
or re-base it; (3) restate the 8-bounce miss as "two-level arithmetic differs from the flat
oracle beyond the oracle's own rounding" and keep the convergence test as the gate; (4) gate
T-G1 on several seeds (80.8 dB is one seed). Everything else re-verified holds.

# Round 3 (builder head cfcd123, merged into this branch)

Fresh inputs: new scenes in `verify/src/bin/r3.rs` (`verify r3|r3-occluder|r3-origin|r3-wide|r3-acne|r3-travel|r3-bolts|r3-t36-acne`), new tie seeds (71, 72), a supersampled referee (`scripts/referee_ss.py`, 6×6 sub-pixel rays per pixel with sun, 4×4 with sky; classes counted where ≥ 50 % of the footprint is one mesh), T36 re-run in this session. Failing tests: `verify/tests/regressions.rs` (9 tests, 6 pass, 3 fail).

| # | builder's claim | my result | verdict |
|---|---|---|---|
| 1 | offsets fixed (per-ray `t_err`, spawn from the hit point's own rounding) | round-2 failures fixed; **three new defects**, below | partly holds |
| 2a | 4-wide traversal bit-identical to binary | 0 of 900,000 rays differ in any bit (closest hit and any-hit; random tree with degenerate triangles, clean tree, 2,000 bolts) | holds |
| 2b | floating origin bit-identical at 1 / 10 km | no popping; bit-identical only through the f64 entry; `Renderer::update` never rebases | holds as "no popping", not as stated |
| 3 | T36 restated | reproduced within noise except machine equal-error/TTFP; fair headline below | holds, with the headline below |
| 4 | warehouse: overlap was the scene's bug; fixed layout bins 1.0016/1.0017, racks 1.047 both | confirmed on both fixtures; racks 1.047 is the referee's pixel-centre footprint (supersampled 0.999 / 0.998) | holds |
| 5 | open defect: smooth instanced metal bolts ours 0.37, Cycles 0.62 of referee | **refuted — my referee's artifact**; supersampled, ours 0.98–1.05 and Cycles 1.04–1.24 (sun) | no defect in ours; no test |
| 6 | T-G1 five seeds; ray query gated at direct light; 4-bounce bolts and 8-bounce oracle parity missed; LOD 3.55 dB missed; `tests/gpu.rs` fails on kernel errors | reproduced on lavapipe (numbers below), one stated figure not reproduced | holds as stated misses |

## 1. Offsets

Holds (fresh scenes): 2 km tilted ground with 2–30 mm parts 0.0 % of contact-shadow pixels lost (20 km: 1.1 %, same as flat); sliver fans apex 1e-3 / 1e-5 rad 0.0 / 0.5 %; the six earlier regressions pass; light-tight box at the origin: 0 inside pixels lit (flat 3–4); grazing sun 0.2° at 1 km 0.4 % lost; duplicate-instance ties on seeds 71/72: 0 mismatches.

New defects (each a failing test):

- **Rotated instances shadow themselves** (`rotated_instanced_ground_has_no_acne`). A 100 m ground mesh placed by a rotation-only instance transform, camera 5.5 m away, sun 30°, direct light: 18 % / 41 % / 52 % of ground pixels darkened at 0.05 / 0.3 / 1 rad; flat path 0 %, unrotated instance 0 %. Scale-independent (2 m ground seen from 10 cm: 37 %; ×1e5: 59 %). `verify_r3_rotated_instance_acne.png`: 2 m ground (grain near the camera) | 100 km ground (triangle pattern) | flat. Probable cause (medium confidence): `Tlas::world_hit_point` (tlas.rs ~499) leaves the rotation's rounding of the hit point, and of the shadow ray's origin taken back into instance space, to the local `t_err`, which does not cover it once the plane is rotated. T36 impact: machine and street two-level vs flat differ on 0.000 % / 0.008 % of lit pixels (direct light); the warehouse cannot be flattened in 15 GiB, but its referee agreement (racks/bins/crates within 0.1 %, supersampled) shows no visible effect there. Any scene with a large, tilted instanced surface (ramp, roof, terrain tile) is exposed.
- **`t_err` rejects real occluders at short range** (`large_occluder_is_hit_at_short_range`). `t_err` grows with `|o − v0|`, the distance to the triangle's first vertex, so a ray that does not start on a large triangle misses it when closer than 79 µm / 0.79 mm / 7.9 mm (wall half-size 100 m / 1 km / 10 km), at every incidence. Test: 50/50 rays from 0.2 mm in front of a 2 km wall miss it. A thin part lying on a big floor or against a big wall leaks light through the wall within that band.
- **Tilted sliver ground invisible** (`sliver_ground_stays_visible`). Fan of 20,000 slivers 100 m long (apex 1e-6 rad), tilted 0.3 rad: 0 of 5,760 camera pixels hit it (two-triangle ground: 5,760; untilted fan: visible).

Other, not gated: through `instances::prepare` (no rebase — the path `dense-bench` uses) contact shadows of 2–30 mm parts on a ×200 instanced ground lose 8.8 % at 1 km and 52.9 % at 10 km, vs 3.3 % / 3.5 % through `prepare_at_camera` (flat at camera 3.9 % / 8.1 %); light leaks into a closed box at 1 km in world coordinates: two-level 130 px vs flat 83 (1 % panel overlap 88 vs 54); grazing sun 0.2° at 10 km 6.2 % lost.

## 2. Wide traversal and floating origin

Wide vs binary: bit-identical, as claimed (table). Floating origin, moving camera (a 2.4 m dolly across the 9,999 → 10,001 m rebase steps, 25 frames): frame-to-frame change at a rebase equals the same dolly at the origin within 3 % (e.g. 0.1038 vs 0.1041) — **no popping**. Bolts moved 1 / 10 / 30 km rendered around the camera vs the origin image: 70.1 / 48.9 / 31.3 dB, not bit-identical — the instance transforms are f32 in world coordinates, so the input itself is not the same scene; bit-identity holds only through `prepare_at_camera_f64` / `set_transforms_f64`, which should be how the claim is worded. `Renderer::update` never rebases: following a camera to 30 km its origin stays [0, 0, 0] (10 km: 6.0 % of contact-shadow pixels lost vs 5.1 % after a fresh `prepare`) — an animation that travels far must re-prepare.

## 3. T36 (this session, 480×270, 16 spp, 4 bounces, render-only)

| scene | ms/spp ours vs Cycles (builder) | mine | animation frame (builder) | mine | TTFP (builder) | mine | equal error (builder) | mine |
|---|---|---|---|---|---|---|---|---|
| machine | 0.98–1.05× | 1.05× | 1.28× | 1.20× | 2.9× | 6.2×* | 1.08× / 1.05× | 1.42× / 1.44× |
| warehouse | 1.40–1.93× | 2.11× | 6.1× | 6.10× | 6.9× | 8.0× | 6.98× own / 3.68× Cycles' | 7.26× / 3.95× |
| street | 0.96–1.07× | 1.18× | 4.9× | 5.13× | 3.0× | 3.6× | 0.98× / 0.97× | 1.03× / 1.03× |

\* my Cycles machine run had a cold start (first render 517 ms); not re-timed, so the builder's 2.9× stands as the better number. Equal error: "own" = each renderer against its own converged image; second number = both against Cycles' converged image. Warehouse systematic RMS ours vs Cycles 9.4 %, dominated by the bolts (66 % of the squared difference), where the referee says Cycles is the biased side (item 5) — so the 7× is defensible and 4× is the conservative floor.

**Fair headline:** per sample, parity with Cycles CPU on the machine and the street (0.96–1.18×) and 1.4–2.1× ahead on the warehouse; at equal error, parity on machine and street (0.97–1.4×) and 4–7× on the warehouse; animation frames 1.2–1.3× (machine) and 5–6× (warehouse, street); first pixel 3–8×. The large factors come from instancing-heavy scenes and from per-frame updates, not from faster tracing in general.

## 4. Warehouse — who is right, both fixtures

Delta sun, no sky, no bounces, 1024 spp both; referee as in round 2. Fixed layout (`warehouse`), pixel-centre: bins ours 1.0021 / Cycles 1.0020, racks 1.048 / 1.047 — **confirms the builder's numbers**. Supersampled 6×6: racks 0.999 / 0.998, bins 1.001 / 1.001, crates 1.000 / 1.000 — the 1.047 is the pixel-centre referee on thin rack members, not either renderer. Sky only (supersampled 4×4, 64 cosine samples): bins ours 1.006, Cycles 1.022. Old layout (`warehouse_overlap`), re-run at cfcd123, supersampled 6×6: racks ours **1.0005**, Cycles **0.651**; bins 1.0002 / 0.912; floor 1.0000 / 0.9999; crates 1.0002 / 1.0002 — **confirms** the overlap as the cause of Cycles' darkness (round 2's pixel-centre numbers: racks 1.017 / 0.958). The coincident-shelf explanation is consistent with both: Cycles is dark only where the racks overlapped, and matches once they do not.

## 5. Bolts — the open defect is mine, and Cycles is the bright side

The "ours 0.37 of the referee" figure came from my pixel-centre `referee_direct.py` on sub-pixel bolts (a bolt's interior pixels are few and its smooth normals vary within a pixel). With the footprint matched (`referee_ss.py`):

| warehouse bolts (4 meshes) | ours / referee | Cycles / referee |
|---|---|---|
| sun, 6×6 | 0.994 / 1.014 / 0.981 / 1.052 | 1.243 / 1.043 / 1.204 / 1.070 |
| sky, 4×4 | 0.974 / 1.014 / 0.907 / 0.970 | 2.383 / 1.198 / 2.790 / 1.459 |

Isolated bolt scene (`verify r3-bolts`, warehouse bolt and placement, sun only): two-level = flat = identity-instance (102.3 / 105.9 / 92.2 dB); smooth metal ours 1.016 (supersampled 1.020), Cycles 1.243 (1.210); flat-shaded metal 0.958 / 0.959; smooth dielectric 1.004 / 1.007. Ours reproduces its documented shading model on instanced smooth metal; Cycles is over-bright on smooth glossy metal (its shading-normal adjustment), most under the sky. No failing test: there is no defect in ours to pin. dense.md §9.1's "not resolved" paragraph should be replaced by this.

## 6. GPU

lavapipe (llvmpipe 256-bit Vulkan), `--features gpu,hw-rt`: `dense_gpu` 5/5 and `gpu` 8/8 pass, none skipped. T-G1 two-level Cornell seeds 1–5: 108.3 / 102.2 / 116.9 / 116.7 / 114.1 dB (claim 102–117: reproduced); light kinds × seeds 3–5: 93.7–141.2 dB. Ray query vs software kernel, direct light: bolts 92.3 dB, skewed identical (gate met); 4 bounces: bolts **76.3 dB (missed, as stated)**, skewed 127.9 dB. Ray query vs CPU at 4 bounces: bolts 72.8 dB (as stated), **skewed 63.6 dB — dense.md states 79.4 dB ("was 63.5"); not reproduced here** (not gated). T-G3 151.8 dB. CPU `dense_two_level` 11/11: 8-bounce oracle parity skewed 65.9 dB, character shared-BLAS 74.1 dB (missed, as stated); convergence test passes (gate of record). LOD 3.55 dB: stated miss, not re-measured this round. `tests/gpu.rs` and `dense_gpu.rs` now fail when the adapter exists and the error names a shader, validation or pipeline; the filter is a substring match, so a panic inside kernel creation whose text lacks those words would still print SKIP (untested; low risk).

## Round 3 verdict

Items 2a, 3, 4, 6 hold as stated (with the T36 headline above and the f64 wording of 2b); item 5 is withdrawn (my referee's artifact); item 1 has three new defects, one of them serious.

**mergeable: no** — rotated instances shadow themselves (18–52 % of a rotated instanced ground's pixels; flat 0 %; `rotated_instanced_ground_has_no_acne`). Once that test passes: **yes**, with these stated gaps — `t_err` misses large occluders within ≈ 8e-7 × the triangle's half-size (0.8 mm at 1 km; `large_occluder_is_hit_at_short_range`); tilted slivers of apex ~1e-6 rad invisible (`sliver_ground_stays_visible`); `instances::prepare` and `Renderer::update` do not rebase (far-from-origin scenes must use `prepare_at_camera`/re-prepare); floating-origin bit-identity only for f64 transforms; 8-bounce oracle parity (65.9–74.1 dB) with convergence as gate; LOD loss 3.55 dB; ray-query 4-bounce bolts 76.3 dB; skewed ray-query-vs-CPU figure in dense.md to be corrected (63.6 dB here); the warehouse bolt paragraph of dense.md §9.1 to be replaced (no defect in ours; Cycles over-bright on smooth metal).
