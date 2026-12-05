# Dense scenes: instancing, two-level acceleration, level of detail (slice 1)

Track `dense`, 2026-12-05. Machine: 4 vCPU (rayon 4 threads), 15 GiB RAM, no GPU; GPU kernels ran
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
| Robust ray offsets | `src/accel/trace.rs` (`offset_origin`, `T_MIN = 0`) + one line each in `integrator/path.rs`, `pt_common.wgsl` | secondary-ray origins offset by 2⁻¹⁵ of the coordinate magnitude instead of a fixed 0.1 mm |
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

Measured (`FORMA_DENSE_PERF=1 cargo test --release --test dense_perf`, loadavg ≈ 1):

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

* **Every built-in scene, one BLAS per mesh: bit-identical images** to the flat BVH (colour,
  depth and object id; 9/9 scenes, 240×160, 64 spp, 8 bounces). The existing tolerance (PSNR ≥ 80 dB,
  ≤ 0.1 % of pixels > 1e-3 off, ≤ 0.1 % id pixels) is therefore met with margin.
* **Shared affine copies** (`AccelMode::TwoLevel` on built-in scenes; three instanced scenes
  against their flattened oracle): with direct lighting the strict tolerance holds on all
  three instanced scenes (84.0, 106.1, 163.4 dB). With 8 bounces it holds for `scales`
  (153 dB) and Cornell (160 dB) but **not** by the letter for `bolts` (63.7 dB, 0.04 % px),
  `skewed` (65.6 dB, 0.23 % px) and `character` (74.1 dB): a transformed instance differs from
  its flattened copy by `f32` rounding, and glossy sun caustics and Russian roulette turn a
  few such differences into whole-sample changes. Control: the *flat* renderer against the
  same scene with every vertex moved by ±1 ulp gives 63.6 / 25.6 / 61.4 dB on those scenes, and
  40.6–86.2 dB on the built-in scenes — the tolerance cannot be met by any computation that is
  not bit-identical, so the test asserts "strict, or no worse than the ±1 ulp control (3 dB,
  2× pixels)" and prints both. Hit-for-hit: 20,000 random rays through sheared, non-uniformly
  scaled instances: 0 disagreements in object or material; relative `t` error median 0,
  p99.9 3.5e-6, max 2.4e-4 (grazing).
* **Scale 1e-3 … 1e3 and non-uniform scale**: a closed room lit through a roof slot with a bolt
  on the floor, the whole scene scaled by k with the camera: PSNR against scale 1 ≥ 159 dB at
  every k (1e-3, 1e-2, 1e2, 1e3) and for (2.5, 0.4, 1) anisotropy at 1e-3, 1 and 1e3. Before the
  offset change the fixed 0.1 mm offset gave **38.5 dB with 60 % of pixels off at 1e3**
  (self-shadow acne). The change is global (flat path too); the existing Cycles agreement
  suite passes with it (5/5, `FORMA_BLENDER_PY` set, 2,228 s) and the existing T-G1 CPU↔GPU
  tests pass on lavapipe (Cornell 108.2 dB, light kinds 92.7–138.3 dB).
* **Rays/s, single-mesh scenes** (median of 5 interleaved renders, 320×180, 16 spp, 4
  bounces, 4 threads, loadavg 1.1–1.6): no loss — two-level is faster than flat in every case:
  Cornell 12.66 → 15.80 Mrays/s (+25 %), character 14.77 → 16.59 (+12 %), one 980k-triangle
  mesh + floor 6.40 → 7.66 (+20 %), the same mesh alone 6.71 → 7.89 (+18 %). The trees are the
  same (identical split decisions); why the flat traversal is slower is **not established**
  (candidates: code layout/inlining of the flat `Geo::trace`, which is `#[inline(always)]` into
  the integrator). Gate (≤ 10 % loss): met.

### 3.2 Animation without rebuilding geometry

* **TLAS rebuild** (`dense_perf`, median of 20, 4 threads, loadavg 1.0): **10k instances
  3.15 ms** (gate 5 ms), **100k instances 31.5 ms** (gate 50 ms). Both met. Bounds by Arvo's
  centre/extent transform, one binning pass for all axes, subtrees above 1,024 instances on
  rayon tasks, inverses in parallel.
* **Rigid motion through the frame contract**: `Renderer::update` on a frame whose parts moved
  recovers transforms and rebuilds the TLAS only (mode `"tlas"`, 0.10–0.15 ms for 41
  instances); every camera ray of the updated scene hits the same object at the same `t`
  (1e-4) as a flat BVH of that frame (0 / 19,200 rays differ, 5 frames).
* **500-part mechanism over 100 frames**: T36 `machine` (936 moving parts): acceleration
  updates are **0.50 %** of frame time (0.68 ms of 136 ms at 1 spp). Gate (< 2 %): met.
* **Deforming meshes** (80k-triangle cloth, `dense_perf`): refit + record repack **2.61 ms**
  per frame against **18.3 ms** for a fresh preparation; worst refit SAH 1.15× the build under a
  gentle wave; the guard (rebuild when the refit tree's SAH exceeds **1.6×** the last build, the
  flat path's limit) fired when the sheet was crumpled. GPU: no refit exists in wgpu on any
  backend (R20), so a deformed BLAS is re-uploaded (software kernel) or rebuilt by the driver
  (hardware path) — measured only on lavapipe, not reported as a speed.

### 3.3 Memory and scale

* **Build throughput** (`dense_perf`, one bumpy sphere): binned SAH sequential 1.00–1.09 M
  tris/s, **parallel 3.64–3.86 M tris/s on 4 threads** (1.96 M and 10.2 M triangles), full BLAS
  (records, normals) 2.73–2.86 M tris/s. Gate ≥ 5 M tris/s: **missed**. Why: 16-bin SAH on three
  axes with an in-place partition; the root and the first levels partition sequentially
  (binning is parallel), so 4 threads give 3.6×. What closes it: Morton-code presplitting of the
  top levels (LBVH-style, ≥ 30 M tris/s published on 4 cores) with SAH below, and SIMD binning.
* **10⁷ unique** (street, 10,471,394): load 366 ms, build 1.78 s, peak RSS 1,355 MB, first pixel
  2.46 s. **10⁹ instanced** (warehouse, 1,041,734,162 from 41,846 unique): build 57 ms, peak RSS
  85 MB, first pixel 171 ms. Both well inside 15 GiB.

### 3.4 Level of detail (`tests/dense_lod.rs`, T36 `--lod-eval`)

* Chains are deterministic (bit-identical twice), closed solids stay closed (gear, nut: 0 → 0
  open edges at every level), open meshes gain no open edges, errors are measured, not
  estimated: two-sided sampled Hausdorff distance and area-weighted mean shading-normal
  deviation against level 0. Example (gear, 1,792 tris): 896 tris 1.2e-3 (0.04 % of the
  diagonal) / 0.1°, 448 tris 3.2e-2 / 3.0°, 224 / 9.3°, 112 / 16.3°.
* A purely geometric bound was not enough: on the glossy machine it cost **7.81 dB** (facets
  that turn reflect differently even when the surface moves < 1 px). Selection now also
  requires a mean normal deviation ≤ 2° unless the instance spans ≤ 4 px. With that, at the
  default (1 px): machine **0.54 dB loss** (320×180, 64 spp, against a 1,024-spp full-detail
  reference), 86 % of the instanced triangles kept, 0.08 % object-id pixels different. Gate
  (≤ 1 dB): met. Note the price: the normal criterion keeps most instances fine on glossy
  scenes, so LOD saves little there.
* No popping: along a monotone dolly-out every instance's level is non-decreasing; under
  ±0.3 m camera jitter (±1.7 % of the distance) hysteresis 0.25 gives **0** level toggles in 40
  frames against **160** without. (This test found that the small-instance exemption had no
  hysteresis band; it has one now.) Flicker over animations: §5.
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
  two-level: Cornell 320×180×256 108.2 dB, sun 110.9, point 101.2, spot 92.7, area 104.4,
  ellipse 101.7, world 138.3, character 113.6 — **exactly the flat kernel's T-G1 numbers**
  (identity instances use the CPU's normal encoding, so the two kernels compute the same
  values). Instanced scenes at 2 bounces: 109.2 / 107.3 / 144.4 dB.
* Storage-binding limit: BLAS triangles are packed into up to 8 bindings (one BLAS never
  split); with a 3 MB cap a 5 MB scene renders in 3 chunks at 87.2 dB against the CPU; past the
  limits the renderer falls back to the CPU with the reason ("triangles exceed 8 storage
  bindings of 3.0 MB"). Nodes and normals are not chunked (one binding each; fallback if over).
* Animation: after `set_transforms` the GPU image equals a fresh upload of the same frame bit
  for bit (3 frames).
* Hardware ray query (one driver BLAS per mesh, a TLAS of instances with transforms and the
  slot as custom data): against the CPU two-level path at direct lighting 86.8 dB (bolts) and
  141.8 dB (skewed); at 4 bounces 72.2 / 81.8 dB (hardware traversal order differs on ties).
* `naga`: both two-level kernels parse, validate and translate to SPIR-V 1.4, MSL 2.4, HLSL
  SM 6.5, and (software) GLSL ES 3.10. The existing `tests/naga.rs` stays green.
* Found, not mine: the existing flat ray-query kernel fails on any adapter with ray queries
  (`T-G3`: "Number of bindings in bind group descriptor (6) does not match the bind group
  layout (5)"): its auto layout drops the unused `nodes` binding 0 that `gpu/buffers.rs` still
  binds. It reproduces with all of this track's changes removed; lavapipe is simply the first
  adapter here that exposes ray queries. Proposed fix in §8.

## 4. Design notes

* **Tie-breaks**: equal `t` → lower `(instance id, local primitive id)`, the flat scene's
  global primitive order when instances are numbered in input order — why identity instances
  reproduce the flat image bit for bit.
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

* Per-sample speed: 1.4–1.6× slower than Cycles CPU (Embree) on the machine and the street,
  so time to equal noise and the machine's animation frame miss their targets (§5).
* Bytes per triangle (108 B) and per instance (160–192 B) are above the targets (§2).
* Build 3.6–3.9 M tris/s on 4 threads, below 5 M (§3.3).
* The strict image tolerance against a flattened copy is met only where float-level changes do
  not flip samples; §3.1 quantifies the residual against a ±1 ulp control.
* LOD chains are built eagerly for every mesh: 25.5 s on the street (10.5 M unique triangles)
  for no saving there. LOD on glossy scenes keeps most instances at full detail (normal criterion); the simplifier
  is half-edge collapse (vertices never move), which is robust and keeps watertightness but
  is less accurate than optimal placement; chains are built per mesh, not as a cluster DAG.
* GPU: lavapipe only; the hardware path ran in software; chunking covers triangles, not nodes
  or normals; per-instance GPU metadata is 64 B (cold + forward transform) plus 64 B records.
* `forma-world` is unchanged: instances are recovered from world-space copies (O(vertices) per
  frame for the fit). A direct hook is proposed in §8.

## 7. Next slice

Out-of-core streaming of BLASes (resident set by screen-space need, LRU, chunked uploads);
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
| `src/integrator/path.rs` | `s.geo.hit_tri(&hit)` (2 sites), `s.geo.light_tri(lt.tri)`, `offset_origin(pos, ng, o)` instead of `pos + ng * RAY_EPS` | world-space hit records for instances; scale-robust offsets |
| `shaders/pt_common.wgsl` | `Hit.inst`; `hit_tri(hit)` (2 sites), `light_tri(lt.tri)`; `offset_origin` and its use; `T_MIN = 0` | the same, on the GPU |
| `shaders/bvh_sw.wgsl`, `bvh_rq.wgsl` | `Hit(…, NO_HIT)` constructors; trivial `hit_tri` / `light_tri` | flat kernels keep their behaviour |
| `src/gpu/mod.rs` | `GpuContext.tl` field + init | cache of the two-level kernel and buffers |
| `src/diag.rs` | `triangles: prep.triangle_count()` | diagnostics count instanced triangles |
| `src/lib.rs` | `pub mod lod;` | new module |
| `tests/core.rs` | `Hit { …, inst: NONE }` in two literals | the struct gained a field |

Proposed, not applied (`gpu/buffers.rs` belongs to the other builder): bind `nodes` (binding 0)
only for the software kernel, so the flat ray-query kernel's auto layout matches:

```diff
-            let mut entries = vec![
-                wgpu::BindGroupEntry {
-                    binding: 0,
-                    resource: nodes_b.as_entire_binding(),
-                },
+            let mut entries = Vec::new();
+            if !self.ray_query {
+                // the ray-query kernel never reads BVH nodes; its auto layout has no binding 0
+                entries.push(wgpu::BindGroupEntry {
+                    binding: 0,
+                    resource: nodes_b.as_entire_binding(),
+                });
+            }
+            entries.extend([
```

Proposed engine hook (`forma-world/src/film_build/**`, being edited by the other builder; not
applied): rigid entries already hold `local` vertices and a pose per frame. Sharing one
`Arc` of local vertices among rigid objects with equal mesh content (keyed by
`layout.topology_key` + a content hash) and exposing `FrameBuilder::rigid_parts(frame) ->
Vec<(object_id, Arc<local positions>, Pose)>` would let the renderer skip the per-frame fit
(O(vertices)) and take transforms directly — about 30 lines in `film_build/mod.rs`.
