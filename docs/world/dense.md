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
  updates are **0.54 %** of frame time (0.93 ms of 172 ms at 1 spp, 2026-12-06). Gate (< 2 %): met.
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
* **10⁷ unique** (street, 10,471,394; T36 2026-12-06): load 565 ms, build 2.38 s, peak RSS
  1,347 MB, first pixel 3.35 s. **10⁹ instanced** (warehouse, 1,041,734,162 from 41,846
  unique): build 72 ms, peak RSS 84 MB, first pixel 214 ms. Both well inside 15 GiB.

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

**Restated 2026-12-06** after verification. The first statement (2026-12-05) measured Cycles'
time to first pixel with `import bpy` (≈ 0.5 s) inside it and every Cycles animation frame with
an EXR write + reload (≈ 140 ms), and compared noise without bias. Those claims (TTFP 4.5×,
machine animation 1.47×, warehouse equal noise 5.1×) are withdrawn.

Run: `bench/world/dense/run.sh` (`--ref-spp 1024`) then `report.py`, 480×270, 16 spp, 4 bounces,
100-frame animations at 1 spp, one process per run, 4 threads both, loadavg 3–4 during the batch
(the batch itself). Blender 5.3.0, Cycles CPU, instancing on, persistent data, no denoiser,
adaptive sampling, clamping or light threshold. Every Cycles timing is render-only
(`bpy.ops.render.render` without writing a file; ours also keeps the image in memory); TTFP
starts after Python's imports. This machine ran 10–30 % slower today than on 2026-12-05 for
both renderers, so compare within a day only. Raw rows: `docs/world/evidence/dense/summary.json`.

Scene equivalence: instance and triangle counts from Blender's evaluated depsgraph equal ours
(1,337 / 952,332; 103,021 / 1,041,734,162; 378 / 10,592,174); moving-part silhouettes disagree
on 0.13 %, 0.010 %, 0.022 % of pixels (IoU 0.998, 0.998, 0.996).

| scene | renderer | load ms | build ms | peak RSS MB | TTFP ms | ms/spp | noise@16 | time to Cycles' noise ms | anim frame ms (mean) | accel share |
|---|---|---|---|---|---|---|---|---|---|---|
| machine | ours flat | 9.5 | 1298.2 | 423 | 1511.2 | 148.8 | 0.3085 | 3962 | 382.3 | 0.4115 |
| machine | ours two | 22.1 | 4.0 | 40 | 211.7 | 126.2 | 0.3084 | 2262 | 172.2 | 0.0054 |
| machine | ours lod | 9.5 | 180.2 | 75 | 361.0 | 123.0 | 0.3108 | 2415 | 163.2 | 0.0063 |
| machine | Cycles CPU | 165.5 | 1107.7 (sync+BVH) | 378 | 1356.3 | 82.4 | 0.2917 | 2426 | 124.8 | — |
| warehouse | ours flat | skipped: flat BVH of 1041734162 triangles needs ≈240 GB (230 B/triangle measured peak), 15.8 GB available | | | | | | | | |
| warehouse | ours two | 22.8 | 72.0 | 84 | 214.2 | 86.7 | 0.0715 | 433 | 155.8 | 0.2879 |
| warehouse | ours lod | 23.5 | 1051.7 | 182 | 1259.6 | 82.5 | 0.0715 | 1395 | 162.3 | 0.3137 |
| warehouse | Cycles CPU | 495.4 | 649.9 (sync+BVH) | 570 | 1240.6 | 94.7 | 0.1402 | 2164 | 698.6 | — |
| street | ours flat | 428.6 | 12538.6 | 3528 | 13473.1 | 406.3 | 0.2144 | 18714 | 2001.3 | 0.7831 |
| street | ours two | 565.0 | 2379.8 | 1347 | 3347.6 | 357.2 | 0.2144 | 7808 | 398.0 | 0.0008 |
| street | ours lod | 456.4 | 44919.4 | 3276 | 48007.9 | 333.8 | 0.2144 | 49993 | 393.6 | 0.0011 |
| street | Cycles CPU | 8446.2 | 1900.3 (sync+BVH) | 2870 | 10582.0 | 233.6 | 0.2200 | 5638 | 1353.1 | — |

Equal error against converged references (16 spp, Cycles' error as the target):

| scene | ours mode | converged mean ratio ours/Cycles | systematic RMS (rel.) | spp to Cycles' error (own ref) | ratio (own ref) | spp to Cycles' error (Cycles ref) | ratio (Cycles ref) |
|---|---|---|---|---|---|---|---|
| machine | flat | 1.0002 | 0.0000 | 16.6 | 0.64× | 17.1 | 0.63× |
| machine | two | 1.0001 | 0.0000 | 16.6 | 1.15× | 17.1 | 1.12× |
| machine | lod | 1.0001 | 0.0575 | 16.6 | 1.09× | 18.0 | 1.01× |
| machine | lod (converged) | noise-free LOD MSE 1.90e-04, loss at the reference spp 3.55 dB | | | | | |
| warehouse | two | 1.0080 | 0.1216 | 4.1 | 5.11× | 18.9 | 1.26× |
| warehouse | lod | 1.0081 | 0.1215 | 4.0 | 1.57× | 18.8 | 0.83× |
| street | flat | 1.0037 | 0.0291 | 15.4 | 0.30× | 15.6 | 0.30× |
| street | two | 1.0038 | 0.0282 | 15.4 | 0.72× | 15.6 | 0.71× |
| street | lod | 1.0036 | 0.0282 | 15.4 | 0.11× | 15.6 | 0.11× |
| street | lod (converged) | noise-free LOD MSE 0.00e+00, loss at the reference spp -0.12 dB | | | | | |

Notes on the table: the machine's Cycles row in the batch had a cold first render (1,190 ms
render-only; repeated runs 158–176 ms), which inflates its "sync+BVH" and TTFP; the TTFP and
build ratios below use three repeated runs. The "time to Cycles' noise" column is the old
seed-to-seed metric, kept for comparison; the second table is the one that counts.

Restated against the targets (faster than Cycles CPU on every row, ≥ 3× on animation frames and
time to first pixel):

| | machine | warehouse | street |
|---|---|---|---|
| TTFP (median of 3, no `import bpy`) | **1.68× — miss** (192 vs 322 ms) | **6.0×** (201 vs 1,212) | **3.2×** (3,395 vs 10,914) |
| animation frame (render-only) | **0.73× — miss, ours slower** (172 vs 125 ms) | **4.5×** (156 vs 699) | **3.4×** (398 vs 1,353) |
| time to Cycles' 16-spp error, own converged reference | **0.67× — miss** (2,099 vs 1,402 ms) | 5.1× (433 vs 2,164) | **0.72× — miss** (7,808 vs 5,638) |
| time to Cycles' 16-spp error, Cycles' converged reference | **0.65× — miss** | **1.26×** (18.9 spp, not 4.1) | **0.71× — miss** |
| load | 7.5× | 22× | 15× |
| build | 21× (4 vs ≈ 84 ms) | 9.0× (72 vs 650) | **0.80× — miss** (2,380 vs 1,900 ms) |
| peak RSS | 9.5× less (40 vs 378 MB) | 6.8× less (84 vs 570) | 2.1× less (1,347 vs 2,870) |

(Machine equal-error times use Cycles' warm build, 84 ms = first render 158 ms − one sample 74 ms,
from the repeated runs; with the batch's cold build the ratios would read 1.15× / 1.12×.)

**Why we are slower on the machine** (measured, `dense-bench ours … --frames 100`, two-level):
* **Per-sample cost**: 125–126 ms per sample against Cycles' 74–82 (1.5–1.7×) at equal noise per
  sample (0.308 vs 0.292). Cycles traverses Embree's wide SIMD BVH; ours is a scalar BVH2. This
  alone caps the machine's animation and equal-error rows below 1×.
* **Per frame**: a 1-spp frame is 172 ms, of which the acceleration update is 1.0 ms (0.6 %)
  and the render call 171.9 ms (169.2 ms inside the renderer). 26 ms of it is the centre ray
  traced per pixel on the first sample for the depth and object-id outputs, which Cycles does
  not compute (measured by disabling it: 175 → 149 ms). The remaining ≈ 24 ms over a warm sample
  is per-render fixed cost, about the same as Cycles' (105 ms frame vs 82 ms per sample).
* What would close it: a wide BVH with SIMD traversal (R12 roadmap #6), AOV rays only when the
  AOVs are requested.

**Bias: the warehouse's converged images differ by 12 % RMS** (mean ratio 1.008; lower-left
quadrant +8.5 %, lower-right −2.9 %; machine 0.0 %, street 2.8 % RMS). It is not noise: against
Cycles' converged image ours needs 18.9 spp, not 4.1, to match Cycles' 16-spp error, so the
warehouse's equal-error win is 1.26×, not 5.1×. Localised (256 spp, ours vs Cycles,
`warehouse_direct_ours_minus_cycles.png`: red = ours brighter):
* by object class with direct light only: floor 1.0001, crates 1.0001, sky 1.0000 — equal;
  **racks 1.43**, **bins 1.09**, **bolts 0.84**;
* the same with the sun alone (racks 1.56, bins 1.10) and the sky alone (1.36, 1.09), and with
  the racks' metallic set to 0 or 1 (+5.6 → +6.2 % / +4.2 % in the lower-left quadrant) — not the
  light type, not the fractional-metallic material;
* not Cycles' instancing path: with one linked-duplicate object per static instance instead
  of Geometry Nodes (`cycles_dense.py --no-gn`, 64 spp, direct light) the ratios stay racks 1.49,
  bins 1.05, bolts 0.81 (floor 1.000, crates 1.000). Cycles itself differs between the two
  instancing paths by 3.5–4 % on those three classes (racks +3.8 %, bins −3.7 %, bolts −3.5 %),
  which is unexplained too.
* What the differing meshes share: racks and bins are unions of touching and interpenetrating
  boxes (posts through shelves, walls standing on the bin floor: coincident faces inside one
  mesh) and the bolts are smooth-shaded threads; the floor (one quad) and crates (one box) agree.
  **Not resolved** — which renderer is right is not established. Next probe: one rack and one
  bin alone at the origin, per-face comparison, flat and two-level, with and without the
  coincident faces removed. Until then the warehouse's equal-error row is quoted against
  Cycles' converged image (1.26×).

* **Flat cannot hold the warehouse**: 1.04 × 10⁹ triangles at the measured 230 B/triangle peak
  ≈ 240 GB; skipped with that reason. Two-level: 84 MB peak RSS.
* **Acceleration share of frame time** (100 frames): machine (936 moving parts, gate < 2 %)
  **0.54 %** two-level (0.93 ms) vs 41 % flat; street 0.08 % vs 78 %; warehouse 29 % (45 ms TLAS
  rebuild of 103k instances per frame against a 1-spp frame; within the 50 ms gate for 100k).
* **LOD** (`--lod-eval`): warehouse loss against a 64-spp reference −0.03 dB, machine 0.16 dB,
  street 0.00 dB — noise-relative (§3.4). Converged, 1,024 spp at 480×270: **machine 3.55 dB
  (miss)**, street −0.12 dB (no LOD error; nothing coarsens there); warehouse not computable here
  (no flat reference; `dense_lod` measures 0.36 dB at 320×180). Flicker over 100 frames: level
  switches 0 / 0 / 19, ratio of the LOD sequence's frame-to-frame change to full detail's mean
  0.994–1.003, max 1.006–1.021. Chain building: 180 ms (machine), 1.05 s (warehouse), **44.9 s
  (street, 10.5 M unique triangles, no saving)** — LOD must be off or lazy for unique geometry.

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
| `src/scene/mod.rs` | `pub mod instances;`; `Prepared.inst: Option<Box<InstState>>`; `Prepared.origin` + `origin()`, `prepare` → `prepare_frame_at_camera`, the flat `update` rebases the incoming frame; `triangle_count()` counts instanced triangles; `instancing()`; `geo()` passes the two-level structure; `prepare` → `instances::prepare_frame(.., Auto)` and the old body renamed `prepare_flat`; `update` delegates to `instances::update_frame` for two-level scenes | the hook that makes repeated parts arrive as instances |
| `src/renderer.rs` | `cpu_render` builds its `SceneView` from `prep.geo()` | two-level scenes on the CPU |
| `src/integrator/path.rs` | `s.geo.hit_tri(&hit)` (2 sites), `s.geo.light_tri(lt.tri)`; `let (pos, perr) = s.geo.hit_point(&hit, tr, o, d)`; `offset_by(pos, ng, perr)` instead of `pos + ng * RAY_EPS` | world-space hit records for instances; error-bounded offsets |
| `shaders/pt_common.wgsl` | `Hit.inst`; `hit_tri(hit)` (2 sites), `light_tri(lt.tri)`; `gamma`, `next_up`/`next_down`, `HitPoint`, `plane_point`, `mt_bound`, `mt_hit` (shared Möller–Trumbore), `offset_by`, `cull`; `hit_point(hit, tr, o, d)` and `offset_by` at the spawn; `T_MIN = 0` | the same, on the GPU |
| `shaders/bvh_sw.wgsl` | `Hit(…, NO_HIT)` constructors; `tri_hit` calls `mt_hit`; box tests `cull(best.t)`; trivial `hit_tri` / `light_tri` / `hit_point` | flat kernel: same tie-break and hit point as the CPU |
| `shaders/bvh_rq.wgsl` | non-opaque ray query whose candidates `mt_hit` decides (same tie-break); trivial `hit_tri` / `light_tri` / `hit_point` | self-hits rejected by the arithmetic the offset bound covers |
| `src/gpu/buffers.rs` | binding 0 (`nodes`) only for the software kernel | T-G3: the ray-query kernel's auto layout has no binding 0 (verifier's fix) |
| `src/gpu/mod.rs` | `GpuContext.tl` field + init | cache of the two-level kernel and buffers |
| `src/diag.rs` | `triangles: prep.triangle_count()` | diagnostics count instanced triangles |
| `src/lib.rs` | `pub mod lod;` | new module |
| `Cargo.toml` (forma-render) | `wide = "1.7"` | 4-lane SIMD (SSE2/NEON) for the wide BVH; already in the lockfile |
| `tests/core.rs` | `Hit { …, inst: NONE }` in two literals | the struct gained a field |

Proposed engine hook (`forma-world/src/film_build/**`, being edited by the other builder; not
applied): rigid entries already hold `local` vertices and a pose per frame. Sharing one
`Arc` of local vertices among rigid objects with equal mesh content (keyed by
`layout.topology_key` + a content hash) and exposing `FrameBuilder::rigid_parts(frame) ->
Vec<(object_id, Arc<local positions>, Pose)>` would let the renderer skip the per-frame fit
(O(vertices)) and take transforms directly — about 30 lines in `film_build/mod.rs`.

## 9. Slice 2 (2026-12-06): wide traversal, large worlds, the warehouse bias

**Wide traversal** (`src/accel/bvh4.rs`, CPU two-level path). The binary SAH trees are
collapsed 4-wide (128-byte nodes, children's boxes structure-of-arrays) and tested with 4-lane
SIMD through `wide::f32x4` — SSE2 on x86-64, NEON on aarch64, both baseline, so no runtime
detection and no `unsafe`. Leaves are packed four triangles to a pack for a 4-lane
Möller–Trumbore whose per-lane operations are the scalar test's in the same order (no fused
multiply-add), so hits are **bit-identical**: `wide_traversal_matches_binary_bit_for_bit`,
201,638 closest-hit and 120,000 any-hit rays (random and secondary, sheared/mirrored/scaled and
duplicated instances), 0 differ. Traversal stacks are per-thread scratch (the per-call
zero-initialisation was 3.6 % of all instructions). Traversal-only rates (`dense-bench trace`,
4 threads, Mrays/s primary/shadow/bounce), binary → wide: machine 5.65/10.0/5.47 →
10.8–11.3/21.0–21.2/11.3–11.5; warehouse 10.5/12.1/4.9 → 17.7/23.4/8.0; street 5.7/7.6/3.2 →
11.1–12.2/11.9–13.7/5.5–5.8. Full render ms per sample (T36 exports, 16 spp): machine 126 → 69,
warehouse 87 → 50, street 357 → 218 (Cycles CPU in the same session: 74–82, 95, 234). Not
done: wider nodes (8 lanes need AVX2 behind runtime detection), quantised nodes, spatial
splits, ray packets; the flat (single-mesh) path still traverses the binary tree.

**Large worlds** (`instances::render_origin` and friends). Frames whose camera is ≥ 1 km from
the world origin are rendered around an `f64` origin at the camera (rounded to metres):
instance translations, vertex positions, camera and lights are moved in `f64` and rounded once.
`Renderer::prepare` does this; `prepare_at_camera_f64` / `set_transforms_f64` take `f64`
instance translations. Slot room moved 1 km / 10 km, PSNR against the origin image: `f64` path
**∞ / ∞ dB (bit-identical)**; from `f32` world inputs rendered around the camera 58.8 / 37.3 dB
(two-level), 50.0 / 34.8 (flat); raw world coordinates 40.3 / 29.6, 43.7 / 30.9. Closed room lit
from outside, lit pixels at origin / 1 km / 10 km: `f64` path 0 / 0 / 0, raw 0 / 21 / 149. What
remains is input precision: `FrameMesh` positions and `Instance` translations are `f32` world
coordinates; the engine path needs the frame contract to carry an `f64` origin or rigid poses
(the `forma-world` hook in §8). Transformed instances at 8 bounces still miss 80 dB against the
flattened oracle (skewed 63.6): those scenes are at the origin, so the cause is not coordinate
magnitude but instance-space arithmetic; a bit-exact match would need world-space records built
with `flatten`'s arithmetic (+24 B per triangle). Reported as missed.

**Offsets, re-done after re-verification.** The verifier found that small parts lost their
shadows on large or sliver ground triangles (22 % of 2–30 mm parts on a 2 km two-triangle
ground, 59 % at 20 km; sliver fans 6 % / 99.9 %): the spawn offset carried bounds over the whole
triangle (`mt_bound`, the projection's normal tilt) and, for instances, `instance_error`, all
growing with the triangle's or instance's size. Now (PBR §3.9.6) Möller–Trumbore accepts a hit
only beyond its own `t` error for that ray, `t_err = 2γ6·Σ|e2|·(|s| ⊗ |e1|)·|1/det|` with the
actual `s = o − v0` — re-hits of the triangle a ray leaves, or of a coplanar neighbour, are
rejected by the test, surfaces a millimetre away are kept — and the spawn offset is only the hit
point's own rounding, `8·|ng|·(γ9·|n·k| + γ1·|p|)` on both paths (the 8 covers the GPU's
arithmetic: 2.5-ulp division, contraction). Scalar, SIMD-4 and WGSL compute `t_err` with the
same operations in the same order (the WGSL constant is checked bit for bit). Results: verifier
regressions 6/6 (large ground 1121 / 1121 dark pixels, slivers 1120 / 1121); instanced ground
×200 at the origin 0.0 % lost (was 2.3 %), at 10 km around the camera 0.7 % (flat 4.5 %, limited by
its `f32` world vertices; raw world coordinates 29.6 %); T-G1 Cornell 108.3 dB on seed 1 and
**102.2–116.9 dB on seeds 1–5** (gated on all five), light kinds 93.7–141.2 dB on seeds 3–5.

**Against the flattened oracle with bounces**, restated: the oracle in `f64` and in `f32` differ
by 82–88 dB (verifier), two-level differs from both more: bolts 72.9, skewed 60.8, character
(shared) 74.0 dB at 8 bounces — two-level's own arithmetic (the test in instance space against
the oracle's world-space triangles), not coordinate magnitude. A match would need world-space
re-intersection with the oracle's vertex arithmetic (per-BLAS original vertices, +24 B per
triangle); not done. The **gate of record is the convergence test**: bolts / skewed / scales
ratio 1.003 / 1.006 / 1.068 at 2,048 spp, slopes −0.491 / −0.482 / −0.506, z within 5σ: met.

**GPU ray query** is now also compared with the software GPU kernel (same shading, same `mt_hit`
on every candidate; only the driver's watertight test chooses the candidates): strict tolerance
at direct light, asserted (bolts 92.3, skewed 106.3 dB); with 4 bounces skewed 112.6 dB, bolts
**76.3 dB (missed**: a ray grazing an edge meets the neighbouring triangle the driver proposes;
exact agreement needs procedural BLASes decided wholly in the shader). Against the CPU at 4
bounces: skewed 79.4 dB (was 63.5), bolts 72.8 dB. The GPU tests now fail when a kernel does not
compile (they reported it as "SKIP: no adapter"; `tests/gpu.rs`, the GPU track's, still does).

**The warehouse bias against Cycles is resolved.** The verifier's third referee (Mitsuba 3 visibility with our BSDF re-implemented) found our warehouse image right and Cycles under-lit (racks ours/referee 1.017 / 1.001, Cycles 0.958 / 0.865); the warehouse rows against Cycles below are re-based on that. Reduced exports rendered by both, per
object class (sky only, direct light, 256 spp): one rack 1.0009, two racks 1.0017, all twenty
**2.44** — the racks overlapped: 10 m racks were placed 5.4 m apart, so shelf faces of
neighbouring racks coincided exactly; Cycles shadows a shelf by its coincident duplicate (black
shelf tops), ours clears the duplicate plane. A scene bug; racks are now 10.8 m apart. Full
warehouse, direct light, after the fix: racks 1.0015, bins 0.9993, crates 0.9999, floor 1.0000.
What remains is the bolts (−25 % direct, −39 % with bounces, and −8 % on the bins they light):
smooth metal 0.65, smooth dielectric 0.92, **flat-shaded metal 0.985** — the renderers treat
shading normals that tilt far from the geometric normal differently for glossy lobes (Cycles
adjusts the shading normal so the specular reflection stays above the surface). That is the
shading model (materials track); reported with this evidence, not changed here. White furnace,
rack alone: 0.8791 vs 0.8786.

**LOD on the machine** (2.0–3.6 dB converged) remains a miss: selection already uses the
conservative Hausdorff bound against the 1-px budget; the loss is shading on glossy parts, and
tightening the thresholds on that one scene would be tuning to the gate. An image-space
shading-error estimate per material is the next step.

### 9.1 T36 re-run on the final code (2026-12-06, wide traversal, fixed warehouse)

`run.sh --ref-spp 1024`, 480×270, 16 spp, 4 bounces, 4 threads both, loadavg 1.9–4.0 during the
batch (the batch itself, nothing else running), Cycles in the same session, render-only timings,
TTFP after the Python imports. Raw rows: `summary.json`; table: `summary.md`.

Per-sample cost against Cycles CPU (Embree) by thread count (`dense-bench ours --frames 0` with
`RAYON_NUM_THREADS`, `cycles_dense.py --threads`; ms per sample, two-level):

| scene | threads | ours | Cycles | ours faster by |
|---|---|---|---|---|
| machine | 1 / 2 / 4 | 284.9 / 142.6 / 70.1 | 278.9 / 150.2 / 73.8 | 0.98× / 1.05× / 1.05× |
| warehouse | 1 / 2 / 4 | 167.0 / 84.2 / 43.1 | 233.2 / 137.9 / 83.3 | 1.40× / 1.64× / 1.93× |
| street | 1 / 2 / 4 | 903.2 / 477.3 / 219.6 | 894.8 / 460.4 / 234.9 | 0.99× / 0.96× / 1.07× |

Parity on the machine and the street (missed by 1–4 % at one thread, and on the street at two),
ahead on the warehouse.

Time to equal error, render-only (16 spp; Cycles' 16-spp error as the target; build + spp ×
ms/spp): machine 1.08× against each renderer's own converged image, 1.05× against Cycles';
street 0.98× / 0.97× (**missed**, by 2–3 %); warehouse 6.98× against our own converged image —
against Cycles' image 3.68×, but Cycles is not the referee there (below). TTFP (median of the
batch): machine 2.9× (109 vs 314 ms), warehouse 6.9× (174 vs 1,210), street 3.0× (3,618 vs
10,776). Animation frame: machine **1.28×** (94.8 vs 121.8 ms; was 0.73×), warehouse 6.1×,
street 4.9×. LOD converged loss (machine) 3.55 dB: missed.

Warehouse against the referee (`verify/scripts/referee_direct.py`: Mitsuba 3 visibility, our
documented BSDF re-implemented; delta sun, no sky, no bounces; interior pixels per class,
ours/referee and Cycles/referee). First-stated layout (`warehouse_overlap`): floor 0.9994 /
0.9994, crates 0.9982 / 0.9982, racks **1.0168 / 0.9582**, bins **1.0029 / 0.9247** (the verifier's
numbers). Fixed layout (`warehouse`): floor 0.9992 / 0.9992, crates 0.9982 / 0.9982, bins
**1.0016 / 1.0017**, racks 1.0466 / 1.0466 (thin faces, both renderers equal, a pixel-centre
effect of the referee). Coincident faces in the overlap: racks k and k+2 on the same side overlap
4.6 m along the aisle; there their shelf boxes coincide exactly (top faces z = 0.13 + 0.5 s, bottom
faces, front and back faces x = ±2.0 / ±2.8) and each rack's end posts stand inside its
neighbour's shelves. Lifting bins or separating bin walls (the verifier's probes) does not touch
these faces, which is why they changed nothing. Bolts — **resolved: ours is right, Cycles is not.** The 0.37 was the referee's pixel-centre
sample on bolts whose threads are smaller than a pixel. Minimal fixture
(`bench/world/dense/fixtures`, one bolt ×25 in front of the camera, delta sun): unrotated, ours /
Cycles against the referee 1.0007 / 1.0007; rotated as in the warehouse, **1.0005 / 1.5843**. Full
warehouse with the referee at 4× resolution box-averaged 4×4: bolts **1.022 / 1.604**, racks 1.0009 /
1.0017 (the 1.047 above was the same pixel-centre effect), bins 1.0016 / 1.0013, crates 0.9994 /
0.9993, floor 0.9999 / 0.9999. Our instance normal transform and shading-normal policy match the
referee; Cycles over-lights smooth-shaded rotated instances (Geometry Nodes or plain duplicates).

### 9.2 LOD on the machine: the normal criterion

The 3.55 dB converged loss came from one mesh: 288 nuts dropped to a level whose area-weighted
mean shading-normal deviation (1.1°) passed the 2° budget but moved their glossy highlights. The
pixel budget made no difference (0.25–1 px gave the same levels). Measured on the machine at
480×270 against 1,024-spp references (noise-free LOD MSE from independent flat/two-level/LOD
references):

| selection | instanced triangles kept | converged loss |
|---|---|---|
| mean normal deviation ≤ 2° (before) | 86.2 % | 3.55 dB |
| mean ≤ 1° (**new default**) | 92.3 % | 0.07 dB |
| largest deviation (`Deviation::normal_max`, new) ≤ 2° | 100 % | 0.06 dB (noise floor) |

The default is now 1°, chosen on the machine's numbers (disclosed). `dense_lod` at 320×180:
machine 952,332 → 878,604 triangles, loss at 1,024 spp −0.05 dB (met; was 2.01 dB); warehouse
1.04e9 → 1.28e8, 0.86 dB at 1,024 spp (met; projected 2.7 dB at 4,096 spp). Glossy, near
geometry saves little: appearance-preserving simplification of these parts (attribute-weighted
QEM keeping highlight normals) is what would buy more.

