# forma-render

Path tracer for Forma World frames (`forma_world::film::FrameScene`). **Ray-traced lighting
does not need an RTX card.** One integrator is written twice, over the same flat buffers,
random-number generator and random-draw order:

| Backend | Feature | Runs on | Role |
|---|---|---|---|
| `cpu` | `cpu` (default) | any machine (rayon) | fallback and test oracle |
| `gpu` | `gpu` | any wgpu adapter with compute shaders: Vulkan, Metal, DX12, GL ES 3.1 | software BVH traversal in a WGSL compute shader |
| `gpu-ray-query` | `hw-rt` (implies `gpu`) | adapters exposing `EXPERIMENTAL_RAY_QUERY` | the same shader with traversal swapped for hardware ray queries (accelerator only) |

Optional: `oidn` (Intel Open Image Denoise, linked from a system or Blender-shipped
`libOpenImageDenoise` via `OIDN_DIR`), `exr` (EXR output).

`forma-world` does not depend on this crate.

## API

```rust
use forma_render::{Backend, Denoise, Renderer, RenderSettings, Tier};

let r = Renderer::new(Backend::Auto)?;          // ray query → GPU compute → CPU; never panics
println!("{:?}", r.info());                      // backend, adapter, fallback_reason, …
let mut prep = r.prepare(&scene)?;               // pack + BVH build
let out = r.render(&prep, &RenderSettings::tier(Tier::Preview))?;
out.save_all("frame")?;                          // frame.png/.pfm + _albedo/_normal/_depth/_id
println!("{}", out.diagnostics.to_json());       // one JSON line per render
r.update(&mut prep, &next_frame)?;               // refit if every topology_key is unchanged, else rebuild
```

* `Backend::{Auto, Cpu, Gpu, GpuRayQuery}`. `Auto` tries hardware ray query, then GPU
  compute, then CPU, and records why each step was skipped in `info().fallback_reason`.
  `Gpu` / `GpuRayQuery` return `RenderError::Unavailable` when no suitable adapter exists.
  A scene too large for the adapter's storage-binding limit falls back to the CPU at render
  time with the reason in the diagnostics.
* `RenderOutput`: linear `color` (plus `color_noisy` when denoised), `albedo`, `normal`,
  camera-space `depth` (0 = no hit), `object_id` (= `FrameMesh::object_id`, 0 = no hit),
  `diagnostics`. Writers: linear PFM (`save_pfm`), EXR (`save_exr`, feature `exr`), sRGB
  "Standard" PNG with exposure (`save_png`), PNG visualisations of ID, depth and normal.
* Diagnostics JSON: backend, requested backend, adapter, type, driver, API,
  `fallback_reason`, ray-query availability/use, triangle and light counts, BVH mode and
  build/refit ms, spp, rays, Mrays/s, render and wall time, denoiser and its time, peak RSS,
  1-minute load average, notes (approximations made while packing).

### Tier presets (`RenderSettings::tier`)

| Tier | spp | max bounces | denoise (`Auto`) | Use |
|---|---|---|---|---|
| `Proof` | 4 | 3 | OIDN if compiled in, else à-trous | agent checks, thumbnails |
| `Preview` | 32 | 8 | OIDN if compiled in, else à-trous | interactive look-dev |
| `Final` | 1024 | 16 | OIDN if compiled in, else none | final frames |

`spp` is an upper bound when `time_budget` is set. `max_bounces` follows Cycles "Max
Bounces" (0 = direct light only). `exposure` (stops) is applied by the PNG writer only.

### What `film.rs` features are honoured

* Lights: sun (angular diameter, irradiance in W/m²), point and spot (radius, power in W,
  cone, blend), rectangular and elliptical area lights (power in W, one-sided along local
  −Z). Units follow Cycles 5.3 and were checked against Cycles renders (table below).
  Point/spot lights are true spheres (Cycles `use_soft_falloff = False`). As in Blender's
  defaults, lights are not visible to camera rays but are visible to reflections.
* Uniform world radiance; emissive materials (sampled with a power-proportional CDF);
  per-vertex shading normals; the Principled subset (base colour, metallic, roughness,
  emission) as `Mix(metallic, Mix(Fresnel(1.5), Diffuse, GGX white), GGX base) + Emission`.
* Perspective and orthographic cameras with sensor fit, shift and clipping, following
  `FilmCamera::ray` exactly on CPU and GPU (tested against `FilmCamera::project` and
  Blender's `world_to_camera_view`).
* All lights get next-event estimation with multiple importance sampling (power heuristic).

## Command line

```
forma-render info                    # the "doctor": adapters, backends, capabilities (JSON)
forma-render demo <scene> [--backend auto|cpu|gpu|gpu-ray-query] [--size WxH] [--tier …]
                         [--spp N] [--bounces N] [--seed N] [--time S] [--denoise …] [--passes]
forma-render bench [--scene character] [--frames N]   # render + refit throughput (JSON lines)
forma-render export <scene> <dir>    # scene for tools/cycles_ref.py
forma-render compare <a.pfm> <b.pfm> # mean-luminance ratio, PSNR, SSIM
```

Scenes: `cornell`, `character`, `sun`, `point`, `spot`, `area`, `ellipse`, `world`, `furnace`.

### Running `forma-render info` on a GPU machine

```
cargo run --release -p forma-render --features gpu,hw-rt -- info
cargo run --release -p forma-render --features gpu,hw-rt -- demo character --backend auto
```

`info` lists every adapter wgpu finds (name, type, API, driver, compute support, ray query,
storage-binding limit) and what `Auto`, `Gpu` and `GpuRayQuery` would pick, with reasons.
Environment:

* `FORMA_RENDER_GPU_BACKENDS` (or `WGPU_BACKEND`): `vulkan`, `metal`, `dx12`, `gl`, a
  comma list, `all` (default) or `none`.
* `FORMA_RENDER_ALLOW_SOFTWARE_GPU=1`: let `Auto` use a software adapter (llvmpipe,
  lavapipe, WARP). Off by default, because the CPU backend is faster than an emulated GPU.
  `--backend gpu` always allows it.
* `FORMA_RENDER_GPU_MAX_BINDING_MB`: cap the storage-binding size (testing the fallback).

## Tests

`cargo test -p forma-render [--features gpu,hw-rt]`. Slow tests print `SKIP` in debug
builds; run them with `--release` (or `FORMA_RENDER_HEAVY=1`). Tests needing Blender print
`SKIP` unless `FORMA_BLENDER_PY` names a Python with `bpy`; Cycles references are cached by
content hash under `FORMA_RENDER_CACHE`. T-I2 (4096 spp at 640×360) also needs
`FORMA_RENDER_NIGHTLY=1`. GPU tests use any adapter, including software ones, and print
`SKIP` without one.

### Results (measured on the development machine: 4 shared vCPUs, load average 5–20, no GPU)

Thresholds are R8 §8, unchanged. Times are wall seconds under that load: compare ratios, not seconds.

| Test | Threshold | Measured | |
|---|---|---|---|
| T-U1 BVH invariants | exact | Cornell 16k + character 239k tris: every tri in one leaf, children inside parents; refit of unchanged geometry bit-identical; posed refit tight on all 242,531 nodes | pass |
| T-U2 traversal vs brute force | 0 mismatches beyond 1e-4 | Cornell 10k rays, character 4k rays (brute force replaces obvhs): 0 mismatches, max rel t err 0 | pass |
| T-U3 VNDF pdf / energy / furnace | ±1 % / ≤ 1 / mean within 1 % | worst \|∫pdf−1\| 0.0003; max albedo 1.0000; sample-vs-eval 0.14 %; furnace 0.9992 (1024 spp) | pass |
| T-U4 RNG CPU == WGSL | bit-exact | 1,048,576 inputs, 0 mismatches (llvmpipe GL) | pass |
| T-U5 camera vs Blender `world_to_camera_view` | ≤ 0.5 px RMS | 0.0002 px (perspective), 0.0001 px (orthographic), 0.0002 px (portrait + shift) | pass |
| T-I1 mean luminance, ours 256 vs Cycles 4096, 640×360 | ratio ∈ [0.98, 1.02] | Cornell 1.0005, character 1.0001 | pass |
| T-I2 structure, ours 4096 vs Cycles 4096 | Cornell ≥ 44 dB / 0.97; character ≥ 50 dB / 0.995; 256 spp within 1.5 dB of Cycles | Cornell 45.9 dB / 0.980; character 55.2 dB / 0.998; at 256 spp −0.7 dB / −0.0 dB | pass |
| T-I3 noise ∝ 1/√spp (160×90) | slope −0.5 ± 0.05 | Cornell −0.485 pass; **character −0.703 FAIL** (heavy-tailed sun caustics through the gold sphere, which Cycles shows too; −0.35 at 320×180, −0.42 averaged over 8 seeds) | **miss** |
| T-I4 determinism 1 vs 4 threads | bit-exact | bit-identical | pass |
| T-I5 refit render == rebuild render (5 frames) | bit-exact | 0 of 9,216 pixels differ; GPU after refit == GPU fresh upload | pass |
| T-G1 CPU == GPU (llvmpipe), Cornell 320×180 256 spp | ≥ 80 dB, ≤ 0.1 % px > 1e-3 | 106.7 dB, 0.016 %; every light kind 91.9–113.6 dB | pass |
| T-G3 ray query == software | ≥ 60 dB at depth 1 | not run: no ray-query adapter | SKIP |
| T-G4 naga: SPIR-V, MSL, HLSL SM6.5 (+ GLSL ES 3.10 sw) | no errors | both kernels translate | pass |
| T-G5 no GPU API → CPU with reason | no panic | `Auto` → cpu with reason; `Gpu`/`GpuRayQuery` → `Unavailable` | pass |
| T-G6 2M triangles vs binding limit | split or fall back, no panic | 2,000,002 tris: fits llvmpipe's 128 MB limit and renders on GPU; with a 64 MB cap falls back to CPU with the reason | pass |
| T-D1 denoisers at 16 spp vs Cycles 4096 | OIDN ≥ +6 dB, à-trous ≥ +2 dB, SSIM ≥ noisy | OIDN +16.0 / +7.3 dB; à-trous +10.0 / +2.7 dB (Cornell / character); SSIM up in all four | pass |
| T-P3 peak RSS, character 1280×720 CPU | ≤ 256 MB | 185.7 MB | pass |

Light units against Cycles 5.3 (320×180, 8 bounces, ours 1024 spp vs Cycles 4096 spp; threshold
mean-luminance ratio ∈ [0.98, 1.02]; PSNR/SSIM after exposure match):

| Light | Ratio | PSNR | SSIM |
|---|---|---|---|
| sun (0.2 rad) | 0.9999 | 44.5 dB | 0.969 |
| point (r 0.15) | 1.0001 | 39.9 dB | 0.935 |
| spot (r 0.05, 50°, blend 0.25) | 0.9986 | 26.8 dB | 0.528 |
| rectangle area | 1.0002 | 39.4 dB | 0.948 |
| ellipse area (orthographic camera) | 1.0005 | 40.1 dB | 0.944 |
| uniform world | 0.9999 | 49.3 dB | 0.990 |

The spot scene's low PSNR is caustic noise from the gold sphere, not a mismatch: Cycles at
1024 spp scores 27.2 dB / 0.538 against its own 4096-spp image.

CPU throughput vs the R8 spike (single thread, same scenes, interleaved runs, load 7.5–7.9):
Cornell 3.14–3.35 vs 3.09–3.27 Mrays/s (parity); character 3.77–4.04 vs 3.98–4.53 Mrays/s
(about −11 %, from per-vertex normals and the Fresnel-weighted material). BVH: 239k-triangle
refit 6.1 ms/frame vs 187 ms rebuild (load 11).

Evidence images (ours vs Cycles at equal samples and equal time, difference image, metrics
printed; CPU-vs-GPU difference): `docs/world/evidence/render/`.

## NOT VERIFIED WITHOUT A GPU

The development machine has no GPU and no Vulkan ICD. The following are therefore **not
verified**:

* **GPU speed.** The only adapter was llvmpipe (Mesa's CPU rasteriser) through wgpu's GL
  backend. It proves that the WGSL kernel computes the same image as the CPU (T-G1), not how
  fast a GPU is. No GPU timing in this crate is a measurement on real hardware.
* **Hardware ray-query execution** (`gpu-ray-query`, T-G3). The ray-query kernel passes
  naga validation and translation to SPIR-V, MSL and HLSL SM 6.5, and the BLAS/TLAS code
  compiles, but neither has run.
* **Real Vulkan / Metal / DX12 shader compilation.** naga's translation is tested (T-G4);
  the drivers' compilers are not.
* **OIDN on GPU.** OIDN runs on the CPU device only.
* Statistical CPU↔GPU agreement on real GPUs (T-G2), including FMA/transcendental
  divergence after several bounces.
* Behaviour under GPU timeouts (TDR): each sample is one dispatch over the whole image,
  which may be too long for very large frames on slow GPUs.

## Layout

```
src/lib.rs            public API re-exports, RenderError
src/renderer.rs       Backend, RendererConfig, Tier, RenderSettings, RenderOutput, Renderer
src/scene/            FrameScene → packed buffers (pack.rs = the CPU↔GPU layout), camera
src/accel/            binned-SAH BVH2 (32-byte nodes, refit), CPU traversal
src/shading/          BSDF (Fresnel-weighted Lambert + GGX VNDF) and lights
src/integrator/       path tracer (path.rs) and the rayon driver (cpu.rs)
src/gpu/              adapter selection, device, buffer upload, dispatch, readback, BLAS/TLAS
src/kernels.rs        the WGSL sources as compiled by the GPU backend
src/denoise/          à-trous (CPU) and OIDN
src/output/           PFM, PNG (sRGB Standard, ID/depth/normal views), EXR
src/diag.rs           diagnostics JSON
src/metrics.rs        mean-luminance ratio, PSNR, SSIM (as R8 §5.1)
src/scenes.rs         built-in test scenes
src/export.rs         scene export for tools/cycles_ref.py
shaders/              pt_common.wgsl + bvh_sw.wgsl | bvh_rq.wgsl
tools/cycles_ref.py   rebuilds an export in Blender and renders it with Cycles (test oracle)
tools/evidence.py     the side-by-side images in docs/world/evidence/render/
```
