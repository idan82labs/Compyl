# Dense scenes: instancing, two-level acceleration, level of detail (slice 1)

Track `dense`, 2026-12-05; revised 2026-12-06 after verification (`docs/world/evidence/dense/VERIFY.md`). Machine: 4 vCPU (rayon 4 threads), 15 GiB RAM, no GPU; GPU kernels ran
on lavapipe (Mesa 26.0.8, LLVM 20, software Vulkan) only. Every number below comes from a
command named next to it; load averages are recorded per run. Nothing ran on Metal or RTX.

## 1. What was built

| Piece | Where | One line |
|---|---|---|
| Instanced scene model | `src/scene/instances.rs` | `InstancedScene` = unique `MeshData` (content-hashed, `dedup_meshes`) + `Instance { mesh, transform (any invertible affine), object_id, binding, visible }`; `flatten()` is the flat oracle |
| Loader path from the engine | `InstancedScene::from_frame`, `prepare_frame`, `update_frame` | world-space copies in a `FrameScene` are recovered as instances: same topology/material key → affine fit on four anchor vertices → verified on every vertex (and normal) → least-squares refit about the centroid; rigid motion on later frames moves transforms only |
| Two-level CPU acceleration | `src/accel/tlas.rs`, `src/accel/build.rs` | one BVH per unique mesh (parallel binned SAH, same split decisions as the flat builder), a TLAS over instance bounds rebuilt per frame, rays moved into instance space |
| Animation API | `instances::set_transforms`, `set_camera`, `deform_mesh` | rigid/affine motion = TLAS rebuild only; deforming meshes refit with an SAH guard |
| Level of detail | `src/lod/{mod,simplify,tess}.rs` | deterministic QEM chains with measured Hausdorff and normal error, per-instance selection by projected pixel error with hysteresis, exact switch, tessellation interface |
| GPU kernels | `shaders/tlas_{common,sw,rq}.wgsl`, `src/accel/kernels.rs`, `src/gpu/{pipeline,hwrt}.rs` | the same two-level traversal in WGSL (software), and the hardware ray-query path with one driver BLAS per mesh + an instance TLAS |
| Robust ray offsets | `src/accel/trace.rs` (`plane_point`, `mt_bound`, `offset_by`, `T_MIN = 0`), `tlas.rs` (`instance_error`), the same in `pt_common.wgsl` / `tlas_common.wgsl` | spawned rays leave from the hit point moved by a derived per-component rounding-error bound (§4); no term depends on the camera |
| T36 benchmark | `bench/world/dense/` | three seeded scenes, an export shared with Cycles, our runner, the Cycles (`bpy`) runner, the report |

`Renderer::prepare(&FrameScene)` now picks two-level automatically (`AccelMode::Auto`) when
instancing at least halves the stored triangles or the frame has ≥ 256 meshes; every built-in
scene stays flat under that rule, so existing results are unchanged by default.

## 2. Layouts and byte counts (measured)

| Record | Bytes | Fields |
|---|---|---|
| BVH node (flat, BLAS and TLAS) | 32 | `bmin`, `left_first`, `bmax`, `count` (unchanged) |
| BLAS triangle | 64 | `TriRec` in local space: `v0`, `e1`, `e2`; `mat` = local material slot; `flags` = local primitive id ∣ smooth; `n[3]` = vertex indices (smooth) |
| BLAS vertex normal | 16 | local `f32` normal (12) + its oct encoding computed once on the CPU (4) |
| BLAS leaf order | 4 | original triangle per slot (refit) |
| `InstRec` (hot, TLAS leaf order) | 64 | `local_from_world` 3×4, BLAS id, instance id, flags |
| `InstCold` (by id) | 16 | object id, material binding, light map |
| forward transform (by id) | 48 | `world_from_local` (hit reconstruction, light records) |

Measured (`cargo test --release --test dense_perf`, loadavg ≈ 1):

* **108.4 B per unique triangle** (1.01 nodes per triangle × 32 + 64 + 4 + 8 for normals).
  Target was the 26–70 B range Embree's compact/fast layouts reach: **missed**. The layout is
  the "fast" one (precomputed edges, one record per triangle). What closes it: indexed
  triangles over shared vertices (≈ 12 + 6 B), dropping the leaf order (rebuildable from
  `flags`, 4 B), quantised child boxes or wider nodes (≈ 0.3 nodes per triangle).
* **192 B per instance** (64 + 16 + 48 + ≈ 64 of TLAS nodes; SAH makes mostly 1-instance
  leaves). ASSEMBLIES §5's budget is ≤ 100 B: **missed**. Closing it: derive the forward
  transform from the inverse at a hit (−48 B), fold the object id into `InstRec`'s pad and keep
  cold records only for instances with bindings or light maps (−16 B), 2–4 instances per TLAS
  leaf (−30 B).

## 3. Gates

### 3.1 Two-level against the flat BVH (`tests/dense_two_level.rs`)

* **Identity instances: bit-identical.** Every built-in scene with one BLAS per mesh gives the
  flat image bit for bit (colour, depth, object id; 9/9 scenes, 240×160, 64 spp, 8 bounces), and
  so does the shared-BLAS path wherever all recovered transforms are the identity (7/9). This
  needs the documented tie-break to hold on both paths: equal `t` → lower (instance id, local
  primitive id). It did not (the verifier's `duplicate_instances_follow_the_documented_tie_break`
  failed on 3,087 of 20,000 rays): box tests culled against `best.t`, so a node whose entry
  distance rounded a few ulps past an exact tie was skipped. Boxes are now tested against
  `best.t·(1 + 1e-5)` on both paths (CPU and WGSL); 0 of 20,000 fail.
* **Transformed instances, strict tolerance (PSNR ≥ 80 dB, ≤ 0.1 % px > 1e-3, ≤ 0.1 % id px).**
  Direct lighting: met on the three instanced scenes (bolts 86.1, skewed 105.3, scales 163.4 dB).
  With 8 bounces: met on bolts (81.2 dB), scales (153.1), Cornell shared (126.8); **missed** on
  `skewed` (**63.6 dB**, 0.24 % px) and `character` shared (**74.0 dB**, 2.5 % px). Cause: rays
  meet a transformed copy in instance space, a different `f32` rounding from the flattened
  world-space triangle on a few rays per thousand, and those paths diverge. The transformed path
  cannot reproduce flat's arithmetic without giving up instancing (it would need world-space
  triangles), so this is reported as a miss; the earlier "no worse than a ±1-ulp control" gate
  accepted ≥ 22.6 dB with 100 % of pixels off on `skewed` and is removed.
* **Statistical gate** (`two_level_converges_to_flat`, the verifier's test, release builds): 3
  groups × 8 independent runs × 256 spp (flat F1, flat F2, two-level T), 96×64, 8 bounces; per
  pixel·channel Welch z with F2−F1 as the null; thresholds fixed beforehand (|mean z| < 5/√n,
  |Δ mean z²| < 5σ, RMS log-log slope ≤ −0.4, RMS ratio to the null ≤ 1.25 at 2,048 spp).
  bolts: mean z −0.015 / −0.007 (limit 0.040), Δ mean z² 0.028 (limit 0.094), slope −0.491
  (null −0.474), ratio 1.003; skewed: −0.010 / −0.004 (0.037), 0.019 (0.102), −0.482 (−0.488),
  1.002; scales: −0.002 / +0.016 (0.042), 0.043 (0.106), −0.527 (−0.527), 1.021. **Met**:
  two-level converges to the flat image. White furnace with 40 rotated, scaled, mirrored and
  sheared instances (`instanced_furnace_conserves_energy`): object means flat / two-level
  0.99593 / 0.99596 (origin), 0.99586 / 0.99594 (×1e-3), 0.99599 / 0.99599 (×1e3), 0.99639 /
  0.99660 (10 km), all within 5σ (≈ 7e-3).
* **Hit for hit**: 20,000 random rays through sheared, non-uniformly scaled instances: 0
  disagreements in object or material.
* **Scale and position** (`scale_invariance_1e_minus3_to_1e3`): a closed room lit through a roof
  slot, a bolt on the floor. Scaled with its camera by 1e-3 … 1e3 (and anisotropic 2.5/0.4/1):
  PSNR against scale 1 ≥ 149 dB — but any scale-relative offset passes that by construction, so
  the scene is also **moved** 1 km and 10 km from the origin without scaling: energy within
  1 % of the origin image (asserted; two-level +0.08 % / +0.53 %, flat +0.02 % / −0.03 %). The
  pixel criterion fixed beforehand (PSNR ≥ 40 dB against the origin image) is met at 1 km
  (40.3 / 43.7 dB) and **missed at 10 km by both paths** (29.6 / 30.9 dB): an `f32` coordinate
  is 1 mm there, ray origins and instance positions round to it and same-seed paths diverge.
  Closing it needs camera-relative (floating-origin) coordinates prepared in `f64` (§7).
* **Ray offsets far from the origin** (verifier's regressions, now in the gate): contact
  shadows at 1 km and 10 km from the origin and with the camera 1.8 km away, and rendered
  shadows at 10 km: **pass** (they failed with the 2⁻¹⁵·max(|p|, |o|) offset). Light leaking into
  a closed room at 1 km (`verify leaks 512`, 16,000 inside pixels, exact seams / panels
  overlapping 1 %): two-level 771 px, mean 2.27e-4 / 359 px, 6.6e-5 (was 1,444 / 3.54e-4 and
  937 / 2.41e-4); flat 891 / 3.08e-4 and 460 / 8.0e-5 (was 642 / 2.39e-4 and 226 / 5.5e-5);
  origin: 0 lit pixels for both. Two-level no longer leaks more than flat; flat leaks 1.3–1.5×
  more than with the 3 cm relative offset: a point on one wall can round across the adjacent
  wall's plane (tangential error of ulp(1 km) = 6e-5 m) and no offset along the hit's own normal
  covers that. Floating-origin coordinates close it too.
* **Rays/s, single-mesh scenes** (`dense_perf`, median of 5 interleaved renders, 320×180, 16
  spp, 4 bounces, 4 threads, loadavg 1.6–2.1). The earlier "+12–25 % faster than flat" was the
  flat traversal being `#[inline(always)]` into the integrator (found by the verifier); it is
  now out of line (flat gains: Cornell 9.75 → 11.23 Mrays/s, character 12.06 → 13.46, 980k mesh
  + floor 4.83 → 6.06, mesh alone 5.30 → 6.33). Two-level against flat now: Cornell 12.25 vs
  11.23 (two-level 9 % faster: per-mesh BLASes, i.e. better trees on that scene), character
  12.58 vs 13.46 (**6.5 % loss**), 980k + floor 6.20 vs 6.06 (2 % faster), mesh alone 5.99 vs
  6.33 (**5.3 % loss**). Gate (≤ 10 % loss): met.

### 3.2 Animation without rebuilding geometry

* **TLAS rebuild** (`dense_perf`, median of 20, 4 threads, loadavg 1.6–1.8, 2026-12-06):
  **10k instances 4.19 ms** (gate 5 ms), **100k instances 40.1 ms** (gate 50 ms). Both met
  (3.15 / 31.5 ms at loadavg 1.0 the day before). Bounds by Arvo's
  centre/extent transform, one binning pass for all axes, subtrees above 1,024 instances on
  rayon tasks, inverses in parallel.
* **Rigid motion through the frame contract**: `Renderer::update` on a frame whose parts moved
  recovers transforms and rebuilds the TLAS only (mode `"tlas"`, 0.10–0.15 ms for 41
  instances); every camera ray of the updated scene hits the same object at the same `t`
  (1e-4) as a flat BVH of that frame (0 / 19,200 rays differ, 5 frames).
* **500-part mechanism over 100 frames**: T36 `machine` (936 moving parts): acceleration
  updates are **0.50 %** of frame time (0.68 ms of 136 ms at 1 spp). Gate (< 2 %): met.
* **Deforming meshes** (80k-triangle cloth, `dense_perf`): refit + record repack **2.92 ms**
  per frame against **23.7 ms** for a fresh preparation; worst refit SAH 1.15× the build under a
  gentle wave; the guard (rebuild when the refit tree's SAH exceeds **1.6×** the last build, the
  flat path's limit) fired when the sheet was crumpled. GPU: no refit exists in wgpu on any
  backend (R20), so a deformed BLAS is re-uploaded (software kernel) or rebuilt by the driver
  (hardware path) — measured only on lavapipe, not reported as a speed.

### 3.3 Memory and scale

* **Build throughput** (`dense_perf`, one bumpy sphere, loadavg 1.0–1.4): binned SAH sequential
  0.77–0.85 M tris/s, **parallel 2.65–3.10 M tris/s on 4 threads** (1.96 M and 10.2 M
  triangles), full BLAS (records, normals) 2.00–2.23 M tris/s (3.6–3.9 parallel the day before
  at loadavg ≈ 1: this machine's timings vary by ~20 %). Gate ≥ 5 M tris/s: **missed**. Why: 16-bin SAH on three
  axes with an in-place partition; the root and the first levels partition sequentially
  (binning is parallel), so 4 threads give 3.6×. What closes it: Morton-code presplitting of the
  top levels (LBVH-style, ≥ 30 M tris/s published on 4 cores) with SAH below, and SIMD binning.
* **10⁷ unique** (street, 10,471,394): load 366 ms, build 1.78 s, peak RSS 1,355 MB, first pixel
  2.46 s. **10⁹ instanced** (warehouse, 1,041,734,162 from 41,846 unique): build 57 ms, peak RSS
  85 MB, first pixel 171 ms. Both well inside 15 GiB.

### 3.4 Level of detail (`tests/dense_lod.rs`, T36 `--lod-eval`)

* Chains are deterministic (bit-identical twice), closed solids stay closed (gear, nut: 0 → 0
  open edges at every level), open meshes gain no open edges. Errors are measured: two-sided
  Hausdorff distance and area-weighted mean shading-normal deviation against level 0. Example
  (gear, 1,792 tris): 896 tris 1.22e-3 (0.045 % of the diagonal) / 0.1°, 448 tris 3.24e-2 / 3.0°,
  224 / 9.3°, 112 / 16.3°.
* **Hausdorff is now a conservative bound.** The sampled maximum (vertices and centroids)
  under-estimated it by 19–36 % on 4 of 24 levels (verifier), so selection could exceed the 1-px
  budget by that factor. Now (`lod::simplify::hausdorff_bound`) every triangle gets the smaller
  of a Lipschitz bound (distance at a sample + the farthest corner from it) and a convexity bound
  (the distance to one target triangle is convex, so its maximum over a triangle is at a
  corner), refined 4-way while the bound exceeds the best sample by > 2 %. Against the verifier's
  exact-distance estimate (`verify lod-hausdorff`, 20k samples per side): ours ≥ it on 24/24
  levels, within 0–4 % (ratio 0.96–1.00).
* **Image error against converged references.** The brief's gate (PSNR against a 1,024-spp
  reference loses ≤ 1 dB versus full detail at the same spp) is relative to Monte-Carlo noise
  and tightens as spp grows. Measured both ways (`lod_psnr_loss_within_one_db`, 320×180, 4
  bounces): **machine** 952k → 821k instanced triangles, loss 0.55 dB at 64 spp (gate met) but
  **2.01 dB at 1,024 spp (missed)**: the noise-free LOD error is MSE 8.9e-5, which would cost
  ≈ 5.3 dB at 4,096 spp. **Warehouse** (replaces the bolts case, which did not coarsen) 1.04e9 →
  2.04e8, loss 0.05 dB at 64 spp and **0.36 dB at 1,024 spp (met)**, projected 1.3 dB at 4,096.
  The 1-px / 2° budget therefore holds only at low sample counts on the glossy machine; a
  converged-image budget needs a shading-aware error (normal deviation weighted by the BSDF
  lobe width) or a smaller pixel bound there.
* A purely geometric bound was not enough on the glossy machine (7.81 dB); the 2° mean normal
  criterion (unless the instance spans ≤ 4 px) was added after that scene failed — tuned on the
  gate scene, disclosed. It keeps most glossy instances fine, so LOD saves little there.
* **No popping, measured on camera paths.** Monotone dolly-out (39 frames): every level
  non-decreasing (101 switches). Hand-held dolly 2× → 0.6× → 2× over 160 frames with ±1.5 % shake
  per axis per frame (the earlier ±1.7 % jitter inside the 25 % band was 0 toggles by
  construction): hysteresis 0.25 gives **0** A→B→A toggles within 3 frames among 91 level
  changes; without hysteresis **466** among 938. Switch frames (`verify lod-move`, dolly 0.6× →
  2× → 0.6×, LOD vs full at the same seed): machine |ΔE| 0.0130 with switches vs 0.0131
  without — no change; **warehouse 0.0035 vs 0.0013 (2.7×)**: a switch is visible as a small
  step. Closing it: cross-fade levels over a few frames (stochastic per-pixel level choice) or
  geomorphing. Flicker over T36 animations: §5.
* Exact geometry: `lod::disable` / `pixel_error = 0` puts every instance at level 0.
* Tessellation on demand: the frame contract carries triangles only and `forma-world` exposes
  no cheap parametric surfaces, so it is specified (`src/lod/tess.rs`: `Tessellate` trait,
  tolerance contract, caching key, `tolerance_for(pixel_error, dist, pixel_angle, s_max)`) and
  left open.

### 3.5 GPU (`tests/dense_gpu.rs`, `tests/dense_naga.rs`)

What ran where: **lavapipe only** (software Vulkan, `VK_ICD_FILENAMES=/opt/lavapipe/lvp_icd.json`),
which exposes `EXPERIMENTAL_RAY_QUERY`, so both the software kernel and the hardware-path code
executed — the "hardware" BLAS/TLAS were built and traversed by lavapipe in software. Nothing
ran on Metal or RTX; no GPU speed is claimed.

* Software two-level kernel against the CPU two-level path, the existing T-G1 tests prepared
  two-level: Cornell 320×180×256 80.8 dB, sun 111.2, point 100.6, spot 100.7 (0.096 % px, gate
  0.1 %), area 102.2, ellipse 93.8, world 130.0, character 113.1 — the flat kernel's T-G1 numbers
  exactly. Instanced scenes against the CPU: 2 bounces 97.7 (bolts) / 113.8 (skewed) / 144.2 dB
  (scales); **8 bounces** two-level 105.6 / 85.4 / 144.2 dB, flat kernel 94.2 / 89.4 / 142.7 dB.
  With the error-bounded offsets (§4) these moved: Cornell 108.2 → 80.8 dB (6 → 7 pixels off;
  the gate is 80 dB, so the margin is thin), spot 92.7 → 100.7 dB.
* Storage-binding limit: BLAS triangles are packed into up to 8 bindings (one BLAS never
  split); with a 3 MB cap a 5 MB scene renders in 3 chunks at 87.2 dB against the CPU; past the
  limits the renderer falls back to the CPU with the reason ("triangles exceed 8 storage
  bindings of 3.0 MB"). Nodes and normals are not chunked (one binding each; fallback if over).
* Animation: after `set_transforms` the GPU image equals a fresh upload of the same frame bit
  for bit (3 frames).
* Hardware ray query (one driver BLAS per mesh, a TLAS of instances with transforms and the
  slot as custom data). Rays are forced non-opaque and every candidate the driver reports is
  decided by the software kernel's Möller–Trumbore in instance space (`mt_hit`): the offset
  bound covers that arithmetic, not the driver's watertight test, which re-hit the spawning
  surface (bolts at direct light fell to 46.2 dB with 61 % of pixels off before this). Against
  the CPU two-level path: direct light 96.4 (bolts) / 152.1 dB (skewed); 4 bounces 72.8 / 63.5 dB
  (reported, not gated). The flat ray-query kernel does the same: T-G3 151.8 dB.
* `naga`: both two-level kernels parse, validate and translate to SPIR-V 1.4, MSL 2.4, HLSL
  SM 6.5, and (software) GLSL ES 3.10. The existing `tests/naga.rs` stays green.
* T-G3 (flat ray-query kernel against software) failed on every adapter with ray queries: its
  auto layout drops the unused `nodes` binding 0 that `gpu/buffers.rs` still bound. Fixed as the
  verifier proposed (bind 0 only for the software kernel): 113.9 dB, then 151.8 dB with the
  candidate test above.

## 4. Design notes

* **Tie-breaks**: equal `t` → lower `(instance id, local primitive id)`, the flat scene's
  global primitive order when instances are numbered in input order — why identity instances
  reproduce the flat image bit for bit. Box tests use `best.t·(1 + 1e-5)` on both paths so an
  exactly tied surface on a box face is still visited; acceptance still needs `t < best` or an
  exact tie with a lower key.
* **Spawned-ray origins** (PBR 3rd ed. §3.9; `trace.rs`, mirrored in `pt_common.wgsl`). The hit
  point is `o + t·d` projected onto the hit record's plane (`plane_point`), which keeps the ray's
  tangential precision and removes the error of `t` and `|o|` along the normal. Per-component
  bound on its plane distance: the computed normal's tilt `γ2·|w|·|N|/|n|` (`w = p − v0`,
  `N = |e1| ⊗ |e2|`), the correction's own rounding `γ9·|n·k|` (second order: γ9 times the
  plane distance of `o + t·d`, 1e-11 m at 1 km), and `γ1·|p|`. Plus Möller–Trumbore's own error
  (`mt_bound`): its `t·det = e2·(s × e1)` is off by at most `γ6·Σ|e2|·(|s| ⊗ |e1|)` with
  `|s| ≤ |e1| + |e2|` for a ray leaving the triangle, over `|e1 × e2|` — the triangle's shape only.
  The origin moves `2·|ng|·err` along the geometric normal and each moved component is rounded
  away from the surface (`next_up`/`next_down`); `T_MIN = 0`. The factor 2 absorbs second-order
  terms. Transformed instances: the local record's `mt_bound` carried to world by `|L|`
  (sufficient along the normal: `|Lᵀn_w| = 1/|L⁻ᵀn_l|`), plus `instance_error` — the rebuilt
  world record against the local plane (`γ3·(|L||x_l| + |T|)`) and the inverse transform of the
  origin, which uses a rebased inverse `L⁻¹·(x − T)` (Sterbenz-exact subtraction near the
  instance; this, not the hit point, removed the two-level leak excess). No term depends on the
  camera or the previous ray origin. What it does not cover: a point's tangential rounding
  across an *adjacent* surface's plane (corners far from the origin, §3.1).
* **Hit reconstruction**: the integrator receives a world-space `TriRec` per hit (`Geo::hit_tri`);
  vertices and edges by the forward transform, smooth normals by the inverse transpose from
  `f32` local normals (quantised once, as the flat path quantises once), material through the
  binding, object id and emissive index through the instance. Emissive instances get
  world-space light records in the flat path's order, so light selection is unchanged.
* **Transform recovery** (`from_frame`): an `f32` world coordinate is only known to ½ ulp, so a
  shared copy can reproduce each instance to ≈ 1 ulp of its world position (4.8e-7 m at 6 m);
  centring shared meshes and least squares over all vertices reach that floor (1.68e-6 →
  4.77e-7 m measured). Meshes that are not affine images (deforming) keep their own BLAS and
  refit.
* **Secondary rays and LOD**: one level per instance per frame for every ray; nothing is
  coarsened for being outside the frustum. Secondary-ray error is not separately bounded.

## 5. T36: ours (flat, two-level, two-level + LOD) against Cycles CPU

Run: `bench/world/dense/run.sh` then `report.py` (README there), 2026-12-05, 480×270, 16 spp,
4 bounces, 100-frame animations at 1 spp, one process per run, loadavg 0.6–3.8 at start (the
batch itself; nothing else ran). Blender 5.3.0 (`pip install bpy`), Cycles CPU, 4 threads,
instancing on (Geometry Nodes for repeated static meshes, shared mesh data for moving parts,
persistent data). Raw rows: `docs/world/evidence/dense/summary.json`.

Scene equivalence: instance and triangle counts from Blender's evaluated depsgraph equal ours
on all three (1,337 / 952,332; 103,021 / 1,041,734,162; 378 / 10,592,174). Moving-part
silhouette (ours object-id mask vs Cycles' 16-spp alpha with everything else held out):
0.13 %, 0.010 %, 0.022 % of pixels disagree (IoU 0.998, 0.998, 0.996). Mean luminance ours /
Cycles: 0.999, 1.007, 1.009; in the warehouse bins (lower-right quarter) ours is 3.3 % darker
at 16 spp with Cycles showing heavier fireflies on the metal bolts — not resolved (bias or
heavy-tailed noise; a converged comparison was not run).

| scene | renderer | load ms | build ms | peak RSS MB | TTFP ms | ms/spp | noise@16 | time to Cycles' noise ms | anim frame ms (mean) | accel share |
|---|---|---|---|---|---|---|---|---|---|---|
| machine | ours flat | 6.4 | 896.9 | 406 | 1079.6 | 133.8 | 0.3086 | 3294 | 328.9 | 0.3813 |
| machine | ours two | 7.2 | 2.5 | 40 | 148.2 | 101.3 | 0.3086 | 1817 | 135.8 | 0.0050 |
| machine | ours lod | 5.9 | 16.3 | 60 | 145.8 | 91.3 | 0.3106 | 1672 | 127.5 | 0.0058 |
| machine | Cycles CPU | 119.1 | 67.6 (sync+BVH) | 383 | 667.2 | 62.7 | 0.2917 | 1072 | 199.7 | — |
| warehouse | ours flat | skipped: flat BVH of 1041734162 triangles needs ≈240 GB (230 B/triangle measured peak), 15.8 GB available | | | | | | | | |
| warehouse | ours two | 15.6 | 56.8 | 85 | 170.5 | 67.8 | 0.0675 | 308 | 117.1 | 0.2965 |
| warehouse | ours lod | 14.9 | 269.6 | 147 | 424.5 | 61.4 | 0.0675 | 497 | 121.8 | 0.3239 |
| warehouse | Cycles CPU | 374.0 | 418.7 (sync+BVH) | 579 | 1232.2 | 71.4 | 0.1402 | 1561 | 698.3 | — |
| street | ours flat | 413.5 | 10282.4 | 3526 | 11101.7 | 343.2 | 0.2127 | 15416 | 1414.8 | 0.7222 |
| street | ours two | 366.4 | 1780.3 | 1355 | 2460.2 | 258.9 | 0.2128 | 5656 | 310.7 | 0.0008 |
| street | ours lod | 371.1 | 25455.1 | 3290 | 27896.5 | 269.8 | 0.2128 | 29495 | 312.6 | 0.0011 |
| street | Cycles CPU | 6396.9 | 1344.8 (sync+BVH) | 2766 | 8297.3 | 181.9 | 0.2200 | 4255 | 1429.9 | — |

Pictures: `{machine,warehouse,street}_ours_vs_cycles.png` (ours two-level | Cycles, 16 spp each)
and `{scene}_lod_levels.png` (level per pixel: green 0 → yellow 1 → orange 2 → red 3 → magenta 4+).

Against the targets (faster than Cycles CPU on every row, ≥ 3× on animation frames and time
to first pixel):

| | machine | warehouse | street |
|---|---|---|---|
| TTFP | **4.5×** (148 vs 667 ms) | **7.2×** (171 vs 1,232) | **3.4×** (2,460 vs 8,297) |
| animation frame | **1.47× — miss** (136 vs 200 ms) | **6.0×** (117 vs 698) | **4.6×** (311 vs 1,430) |
| load | 16× | 24× | 17× |
| build | 27× (2.5 vs 68 ms) | 7.4× | **0.76× — miss** (1,780 vs 1,345 ms) |
| peak RSS | 9.6× less (40 vs 383 MB) | 6.8× less (85 vs 579) | 2.0× less (1,355 vs 2,766) |
| time to Cycles' noise | **0.59× — miss** (1,817 vs 1,072 ms) | 5.1× (308 vs 1,561) | **0.75× — miss** (5,656 vs 4,255) |

Causes of the misses, measured: **per-sample cost** — Cycles (Embree, wide SIMD BVH) takes
62.7 ms/spp on the machine and 181.9 on the street against our 101.3 and 258.9 (scalar BVH2
traversal); noise per sample is equal there (0.309 vs 0.292; 0.213 vs 0.220), so time to equal
noise follows ms/spp. The machine's animation frame at 1 spp is one sample plus overhead, so
the same cost caps it at 1.47× (our acceleration update is 0.68 ms of 136 ms). In the
warehouse our noise at 16 spp is half Cycles' (0.068 vs 0.140, the metal fireflies above), which
is what makes that row a win — not traversal speed (67.8 vs 71.4 ms/spp). **Build** on the
street: 10.5 M unique triangles at our 3.6 M tris/s parallel binned SAH (§3.3) against Embree.
What would close them: a wide (4/8) BVH with SIMD traversal and ray streams (R12 roadmap #6:
1.3–2× published), a Morton presplit for the build.

Other rows:

* **Flat cannot hold the warehouse**: 1.04 × 10⁹ triangles at the measured 230 B/triangle peak
  of the flat path ≈ 240 GB; skipped with that reason. Two-level holds it in 85 MB peak RSS
  (BLAS 8.9 MB, instance tables 16.5 MB).
* **Acceleration share of frame time** (100 frames): machine (936 moving parts, gate < 2 %)
  **0.50 %** two-level vs 38 % flat (refit of 952k world-space triangles + re-pack per frame);
  street 0.08 % vs 72 %; warehouse 30 % (35 ms TLAS rebuild of 103k instances per frame at
  1 spp, 68 ms/spp; within the 50 ms gate for 100k, but large against a 1-spp frame).
* **LOD** (`--lod-eval`, default 1 px / 2°): warehouse 1.04 × 10⁹ → 3.17 × 10⁸ rendered
  triangles (69,873 bolts at their coarsest level), PSNR loss **−0.02 dB** (within noise), 0
  silhouette pixels;
  machine 952k → 821k, loss **0.14 dB**; street 10.59 M → 10.50 M, loss **0.00 dB**. Gate
  (≤ 1 dB per scene): met on all three. Flicker over the 100 animated frames: level switches
  0 / 0 / 19 (street: cars), ratio of the LOD sequence's frame-to-frame change to the
  full-detail sequence's mean 0.994–1.003, max 1.006–1.021 (no popping spike). Cost: chain
  building 14 ms (machine), 209 ms (warehouse), **25.5 s (street, 10.5 M unique triangles)** —
  the street gains nothing from LOD (normal criterion, all buildings near) and its TTFP grows to
  27.9 s; LOD should be off for unique-geometry scenes or its chains built lazily (next slice).

## 6. Limits

* Per-sample speed against Cycles CPU (Embree) and the restated T36 rows: §5.
* Bytes per triangle (108 B) and per instance (192 B) are above the targets (§2).
* Build 2.7–3.9 M tris/s on 4 threads, below 5 M (§3.3).
* Transformed instances do not meet the strict image tolerance with bounces (skewed 63.6 dB,
  character shared 74.0 dB); they pass the convergence test (§3.1).
* Far from the origin: 10 km gives 1 mm `f32` coordinates (PSNR 29.6 / 30.9 dB against the
  origin image, both paths) and corners can leak (§3.1); floating-origin coordinates are needed.
* LOD: the 1-px / 2° budget misses against converged references on the glossy machine (2.01 dB
  at 1,024 spp); warehouse switch frames change the error 2.7× more than quiet frames; chains are
  built eagerly for every mesh (25.5 s on the street for no saving). The simplifier is half-edge
  collapse (vertices never move); chains are per mesh, not a cluster DAG.
* GPU: lavapipe only; the hardware path ran in software and now decides every candidate in the
  shader (non-opaque rays), which costs any-hit invocations on real hardware (not measured);
  chunking covers triangles, not nodes or normals.
* `forma-world` is unchanged: instances are recovered from world-space copies (O(vertices) per
  frame for the fit). A direct hook is proposed in §8.

## 7. Next slice

Floating-origin rendering (per frame, subtract an `f64` origin near the camera from instance
translations before packing `f32`); out-of-core streaming of BLASes (resident set by screen-space need, LRU, chunked uploads);
displacement and micro-geometry (tessellate on demand through `Tessellate`, cluster LOD);
hair/curves (ribbon/round curves BLAS on CPU, Metal curves through a native side path);
motion blur (two transforms per instance, time-interpolated TLAS, motion BVH for deformers);
hardware refit on Metal through `objc2-metal` via `as_hal` (wgpu has no refit on any backend);
compact BLAS layout and wider nodes for the byte targets; Morton presplit for the build rate.

## 8. Edits outside the files this track owns (minimal, for the merge)

| File | Edit | Why |
|---|---|---|
| `src/scene/mod.rs` | `pub mod instances;`; `Prepared.inst: Option<Box<InstState>>`; `triangle_count()` counts instanced triangles; `instancing()`; `geo()` passes the two-level structure; `prepare` → `instances::prepare_frame(.., Auto)` and the old body renamed `prepare_flat`; `update` delegates to `instances::update_frame` for two-level scenes | the hook that makes repeated parts arrive as instances |
| `src/renderer.rs` | `cpu_render` builds its `SceneView` from `prep.geo()` | two-level scenes on the CPU |
| `src/integrator/path.rs` | `s.geo.hit_tri(&hit)` (2 sites), `s.geo.light_tri(lt.tri)`; `let (pos, perr) = s.geo.hit_point(&hit, tr, o, d)`; `offset_by(pos, ng, perr)` instead of `pos + ng * RAY_EPS` | world-space hit records for instances; error-bounded offsets |
| `shaders/pt_common.wgsl` | `Hit.inst`; `hit_tri(hit)` (2 sites), `light_tri(lt.tri)`; `gamma`, `next_up`/`next_down`, `HitPoint`, `plane_point`, `mt_bound`, `mt_hit` (shared Möller–Trumbore), `offset_by`, `cull`; `hit_point(hit, tr, o, d)` and `offset_by` at the spawn; `T_MIN = 0` | the same, on the GPU |
| `shaders/bvh_sw.wgsl` | `Hit(…, NO_HIT)` constructors; `tri_hit` calls `mt_hit`; box tests `cull(best.t)`; trivial `hit_tri` / `light_tri` / `hit_point` | flat kernel: same tie-break and hit point as the CPU |
| `shaders/bvh_rq.wgsl` | non-opaque ray query whose candidates `mt_hit` decides (same tie-break); trivial `hit_tri` / `light_tri` / `hit_point` | self-hits rejected by the arithmetic the offset bound covers |
| `src/gpu/buffers.rs` | binding 0 (`nodes`) only for the software kernel | T-G3: the ray-query kernel's auto layout has no binding 0 (verifier's fix) |
| `src/gpu/mod.rs` | `GpuContext.tl` field + init | cache of the two-level kernel and buffers |
| `src/diag.rs` | `triangles: prep.triangle_count()` | diagnostics count instanced triangles |
| `src/lib.rs` | `pub mod lod;` | new module |
| `tests/core.rs` | `Hit { …, inst: NONE }` in two literals | the struct gained a field |

Proposed engine hook (`forma-world/src/film_build/**`, being edited by the other builder; not
applied): rigid entries already hold `local` vertices and a pose per frame. Sharing one
`Arc` of local vertices among rigid objects with equal mesh content (keyed by
`layout.topology_key` + a content hash) and exposing `FrameBuilder::rigid_parts(frame) ->
Vec<(object_id, Arc<local positions>, Pose)>` would let the renderer skip the per-frame fit
(O(vertices)) and take transforms directly — about 30 lines in `film_build/mod.rs`.
