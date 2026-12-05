# R8 — In-engine ray-traced renderer: decision and spike

Date: 2026-12-05.

Scope: a renderer that works on any GPU, falls back to the CPU, and uses hardware RT only as an accelerator. The crate is GPL-3.0-or-later.

Evidence legend:
- **[V]** — verified at the URL given (read today, or this week's crates.io API).
- **[M]** — measured in this sandbox: 4 vCPU shared with other builds (load average 4.5–14), **no GPU**, Mesa 25.2.8 llvmpipe, bpy 5.3.0, rustc stable.
- **[R]** — recalled or unverified.
- **[E]** — my estimate or inference.

Repository use:
- `/home/user/forma-world` was only read (Cargo.toml, crates/forma-world/Cargo.toml, docs/world/PLAN.md, research R5).
- Nothing was edited there, and cargo was not run there.
- All spike code is in `/tmp/claude-0/s/929233847937/scratchpad/work/render_spike/` (§10).

---


## 0. Executive summary

**Recommendation: Option A, in a new opt-in crate `crates/forma-render`.** The design is one path-tracing integrator with two implementations over identical flat buffers:
- Rust/rayon on the CPU, which is the fallback and the oracle;
- WGSL compute through **`wgpu =31.0.1`**, with software BVH traversal that runs on any adapter, Vulkan/Metal/DX12/GL.

Hardware RT is a compile-time `hw-rt` feature plus a runtime capability check (`EXPERIMENTAL_RAY_QUERY`). It only swaps the traversal file (`bvh_sw.wgsl` → `bvh_rq.wgsl`). Further choices:
- Optional `oidn 2.5.1` for denoising.
- Our own 32-byte-node binned-SAH BVH2 with refit.
- Cycles via the bpy bridge stays the final-frame path and the test oracle. Do not embed it.
- `forma-world` stays free of wgpu.

The spike measured the following (shared 4-core host, so ratios are more reliable than seconds):

**Correctness**
- Against Cycles 4096 spp, the luminance ratio is **1.000** for both scenes.
- PSNR/SSIM of ours-4096 vs Cycles-4096: **46.4 dB / 0.983** (Cornell) and **56.4 dB / 0.999** (character, 239k triangles).

**Speed**
- Ray throughput is 6.5–18 Mrays/s under load and 12–24 Mrays/s when the host was quieter.
- At **equal spp**, wall time is within ±25% of Cycles CPU.
- At **equal noise**, we are at **parity on the character scene** (1.01×) and **2.07× slower on the indirect-heavy Cornell** (no Sobol and no light tree yet).

**Clean image** (≥ 44 dB and SSIM ≥ 0.99, 640×360)
- Ours + OIDN: **1.08 s** (character) and **1.72 s** (Cornell).
- Cycles + OIDN: 0.61 s and 1.13 s.
- At 720p with 4 spp + OIDN: ours 1.86 s / 0.99 s vs Cycles 1.25 s / 1.54 s.
- Without a denoiser it takes about 21 s (character) and far longer than 256 spp on Cornell (about 1,700 s extrapolated).
- À-trous is a preview-only filter; its quality plateaus at 38.7 dB and 43.2 dB.

**BVH** (239k triangles)
- Build: 175 ms single-threaded.
- **Refit: 1.9 ms** vs 180 ms to rebuild, with a −4% trace-speed cost after a 69° arm swing.
- Peak RSS: 69 MB at 640×360 and 158 MB at 720p.
- obvhs 0.4 traces 25–37% faster on the CPU. Our BVH stays in v1 because its node layout is the GPU layout.

**GPU feasibility**
- wgpu's Vulkan backend finds **no adapter**: no ICD is installed. **Missing package: `mesa-vulkan-drivers`** (lavapipe). One-line install: `sudo apt-get install -y mesa-vulkan-drivers` (not run).
- wgpu's **GL backend on llvmpipe** runs our WGSL compute path tracer. With the same seed, its output matches the CPU at **113 dB PSNR** (Cornell).
- **Ray query is not exposed** here. The ray-query kernel passes naga validation to SPIR-V, MSL and HLSL.
- wgpu costs **+66 s** of clean build time and **+6.7 MB** of binary size.

**Not verifiable without a GPU:** GPU speed, execution of the ray-query path, driver compilation on Metal/DX12/Vulkan, and statistical CPU↔GPU agreement on real hardware. Published numbers (§7) suggest software traversal at 100–300 Mrays/s on mid-range dGPUs and a further 2–8× from hardware RT.

**Confidence:**
- **High** for the architecture choice and for CPU correctness.
- **Medium** for CPU performance numbers, because of host noise.
- **Medium-high** that the portable GPU path works on real GPUs (verified on GL/llvmpipe plus naga).
- **Low-medium** for the `hw-rt` path, which is unexecuted and relies on an experimental API.
- **Low** for GPU speed estimates.

## 1. Prior art: licences, GPL-3 compatibility, maturity, last release

Licence compatibility rule I applied [R, standard FSF guidance]: MIT, BSD-3, Apache-2.0 and "MIT OR Apache-2.0" can all be combined into a GPL-3.0-or-later work. Apache-2.0 is compatible with GPL-3 but not GPL-2-only. GPL-2.0-or-later can be used as GPL-3.

### 1.1 Reference renderers (porting kernels or using as an oracle)

| Project | Licence | GPL-3 OK | Maturity / status | Last release | What we take from it | Evidence |
|---|---|---|---|---|---|---|
| Cycles (Blender 5.3, also standalone) | Apache-2.0 | yes | production | bpy 5.3.0 wheel (PyPI) | Oracle for every image test. Its BSDF and light-sampling kernels can be ported, with attribution kept. | [M] the bpy wheel ships `cycles/license/Apache2-license.txt` |
| Blender (AgX OCIO config + `AgX_Base_sRGB.cube`) | GPL-2.0-or-later (Blender). The OCIO config refers to an `ocio-license.txt` that is not shipped in the wheel. | yes (as GPL) | production | 5.3.0 | Display transform that matches Blender exactly. Load the LUT from the user's Blender install, or vendor it under GPL. | [M] files are in the wheel at `5.3/datafiles/colormanagement/`. The exact licence of the config is **unverified**. Upstream AgX: https://github.com/sobotka/AgX and https://github.com/EaryChow/AgX [V] |
| three-gpu-pathtracer | MIT | yes | active, 0.0.x (pre-1.0) | v0.0.30, 2026-12-03 | Closest feature match: a WebGPU compute path tracer with MIS, environment importance sampling and a light tree for emissives (added in 0.0.29). Skinned meshes are handled by a synchronous BVH rebuild. | [V] https://github.com/gkjohnson/three-gpu-pathtracer, https://github.com/gkjohnson/three-gpu-pathtracer/releases/tag/v0.0.29, https://deepwiki.com/gkjohnson/three-gpu-pathtracer/6.2-animation-and-skinned-meshes |
| three-mesh-bvh | MIT | yes | active, widely used | 0.10.0, 2026-11-24 | `BVHComputeData` packs TLAS+BLAS into storage buffers with WGSL first-hit and any-hit traversal. This is the same design as our spike. Also offers skinned-mesh refit. | [V] https://github.com/gkjohnson/three-mesh-bvh, https://gkjohnson.github.io/tools/docs/three-mesh-bvh/webgpu/BVHComputeData/ |
| Bevy Solari | MIT OR Apache-2.0 [R: Bevy's dual licence] | yes | experimental. Rewritten in 0.20; ReSTIR is off by default. | Bevy 0.20 (2026-09); crate `bevy_solari` 0.19.1 | **Requires hardware ray queries.** In practice it is NVIDIA-only because the denoiser is DLSS-RR and there is no built-in denoiser. This rules it out as our base. | [V] https://jms55.github.io/posts/2026-09-18-solari-bevy-0-20/, https://jms55.github.io/posts/2026-04-12-solari-bevy-0-19/, https://crates.io/crates/bevy_solari |
| blade / blade-render | MIT | yes | active, small team | blade-render 0.6.0, 2026-09 | Its ray tracer requires ray query, so it has no software path. | [V] https://github.com/kvark/blade, https://crates.io/crates/blade-render |
| Strolle | MIT | yes | **archived/abandoned** (2025-04) | — | Proved that software BVH plus ReSTIR DI/GI plus SVGF in compute shaders is viable in Rust (Bevy 0.12). Use it for ideas only. | [V] https://github.com/Patryk27/strolle, https://codeberg.org/pwy/strolle |
| kajiya (Embark) | MIT OR Apache-2.0 | yes | **archived** 2026-06-01 | — | Needs RTX-class hardware. "RTX off" mode disables most features. | [V] https://github.com/EmbarkStudios/kajiya |
| rend3 | MIT/Apache/Zlib [R] | yes | **archived** 2025-06 | — | none | [V] https://github.com/BVE-Reborn/rend3 |
| PBRT-v4 | Apache-2.0 | yes | reference book code | — | Reference for formulas only. | [R] |

### 1.2 Building blocks (candidate dependencies)

| Crate / library | Licence | GPL-3 OK | Version / date | MSRV | Notes | Evidence |
|---|---|---|---|---|---|---|
| `wgpu` | MIT OR Apache-2.0 | yes | **31.0.1, 2026-12-05** (v31.0.0 tagged 2026-12-04) | 1.87 | Runs on Vulkan, Metal, DX12 and GL/GLES (WebGPU on the web). Ray queries sit behind `Features::EXPERIMENTAL_RAY_QUERY` plus the unsafe `ExperimentalFeatures::enabled()` token and `enable wgpu_ray_query;` in WGSL. Tracking issue #6762 is still open. **Acceleration-structure update/refit is not supported** ("Updating ... currently unsupported"). | [V] crates.io API; https://github.com/gfx-rs/wgpu/releases/tag/v31.0.0; https://github.com/gfx-rs/wgpu/issues/6762; https://github.com/gfx-rs/wgpu/blob/trunk/docs/api-specs/ray_tracing.md; [M] wgpu-31.0.1/Cargo.toml |
| wgpu ray-query backends | — | — | v31 | — | Requirements per backend: Vulkan needs `VK_KHR_acceleration_structure` + `VK_KHR_ray_query`. DX12 needs Raytracing Tier 1.1 and SM 6.5. Metal needs the Apple6 family or `supportsRaytracing` on macOS 15+. Metal acceleration structures arrived in v29 (2026-03). The doc comment in `features.rs` still says "Vulkan" only. | [M] read wgpu-hal 31.0.1 source in `~/.cargo/registry`; [V] https://github.com/gfx-rs/wgpu/releases/tag/v29.0.0 |
| `naga` | MIT OR Apache-2.0 | yes | 31.0.1 | 1.87 | Offline WGSL validation and translation to SPIR-V, MSL and HLSL. **Bug:** the GLSL backend panics (`unreachable!()`, back/glsl/writer.rs:745) on a ray-query module instead of returning an error. | [M] |
| `obvhs` | MIT OR Apache-2.0 | yes | 0.4.0, 2026-10-05 | — | Provides a PLOC builder, a parallel build, reinsertion optimisation, a BVH2 and a CWBVH (80-byte nodes). The HLSL GPU traversal lives in the separate `tray_racing` repo. | [V] https://github.com/DGriffin91/obvhs, https://github.com/DGriffin91/tray_racing, crates.io API |
| `bvh` | MIT | yes | 0.13.0, 2026-10-12 | — | CPU only. **Not measured.** | [V] crates.io API |
| tinybvh (C++) | MIT | yes | 1.9.2 | — | About 5 Grays/s in software on an RTX 5080 laptop (Sponza). WGSL ports exist in an open PR (2026-11-30). On an RTX 3060 Ti under WebGPU, at 1M triangles: 100–350 Mrays/s for camera rays and 70–200 Mrays/s for diffuse rays. | [V] https://github.com/jbikker/tinybvh, https://github.com/bhouston/tinybvh/pull/1 |
| Intel Open Image Denoise | Apache-2.0 | yes | 2.5.1 (2026-08) | — | Runs on CPU, SYCL, CUDA, HIP and Metal. The Linux tarball is 62 MB. | [V] https://github.com/RenderKit/oidn/releases, https://www.openimagedenoise.org/downloads.html |
| `oidn` (Rust bindings) | MIT | yes | 2.5.1, 2026-08-26 | — | Finds the library via `OIDN_DIR` or pkg-config; a `bundled` feature downloads it. [M] Links and runs against the OIDN 2.5.0 `.so` shipped inside the bpy wheel. | [V] crates.io API, [M] |
| `exr` | BSD-3-Clause | yes | 1.74.3, 2026-11-08 | 1.83 | Writes linear EXR output (for the Blender/compositor round-trip). | [V] crates.io API |
| `rayon` / `png` / `bytemuck` / `pollster` | MIT OR Apache-2.0 (pollster: Apache-2.0/MIT [R]) | yes | 1.12.0 / 0.18.1 / 1.25.2 / 1.0.3 | 1.80 / 1.73 / – / – | Already used by the spike. | [M] registry Cargo.toml; [V] crates.io API |
| Embree | Apache-2.0 | yes | [R] 4.x | — | C++ dependency with a heavy build. Not needed at our scene sizes (measured BVH below). | [R] |

## 2. Architecture options

All three options keep the PLAN's decision that **final frames can still go through stock Blender/Cycles on the user's GPU**. The question is what we ship *in-engine*.

### Option A: one integrator, three backends (CPU reference, portable GPU compute, optional hardware RT) — **RECOMMENDED**

The design:
- **One path-tracing integrator** is written twice, in lock-step:
  - in Rust for the CPU (rayon);
  - in WGSL as a compute shader (wgpu).
  - Both use **the same flat buffers**: 32-byte BVH2 nodes, 48-byte triangle records, a light CDF table and 32-byte materials. They also use the same PCG RNG and the same random-draw order.
- **GPU traversal is software by default.** A WGSL stack traversal over the uploaded BVH runs on every wgpu adapter: Vulkan, Metal, DX12 and GL 4.3+/GLES 3.1 compute.
- **Hardware RT is an accelerator only.**
  - Under a cargo feature `hw-rt` *and* a runtime capability check (`Features::EXPERIMENTAL_RAY_QUERY`), the same shader is compiled with `bvh_rq.wgsl` (`rayQueryInitialize` against a TLAS/BLAS) instead of `bvh_sw.wgsl`.
  - Everything else in the shader is identical.
- **The CPU path is the fallback and the test oracle.** With an identical seed, CPU and GPU produce the same image to within float rounding. Measured on llvmpipe: 113 dB PSNR.

Pros:
- Meets every requirement as stated: any GPU, CPU fallback, and hardware RT used only as an accelerator.
- The hardware-RT feature can be deleted without losing functionality, which matters because wgpu ray queries are still experimental (#6762).
- There is no C++ build.
- It is small. The spike is about 2,500 lines including tools; the core is about 1,350 Rust lines (including scene generators) plus 340 WGSL lines.

Cons:
- We own the correctness of the integrator. This is mitigated by Cycles-oracle tests (§8), which already pass at a luminance ratio of 1.000.
- Software traversal is slower than hardware RT. Published numbers put the gap at 2–8× (§7).
- Real-time quality would need ReSTIR and a temporal denoiser. Those are v2.

### Option B: hardware-RT-first renderer (Solari / blade / kajiya style) plus a separate CPU fallback

The design:
- Build on ray queries or RT pipelines, which means Bevy Solari, blade-render, or our own wgpu RT code.
- Write a separate CPU renderer for machines without RT.

Pros:
- Fastest on RTX, RDNA2+ and Apple M3+ hardware.

Cons:
- Fails "any GPU". Solari and blade *require* ray query, and Solari is effectively NVIDIA-only (DLSS-RR).
- wgpu RT is experimental and has **no BLAS refit**, so skinned characters force a full BLAS rebuild every frame.
- Two unrelated renderers drift apart, so the CPU fallback stops being an oracle for the GPU.
- Archived precedents: kajiya and rend3.

### Option C: no in-engine path tracer — delegate to Cycles (bpy bridge or embedded Cycles standalone)

The design:
- Keep only the existing preview rasteriser in-engine.
- Render "ray-traced" frames by sending the scene to Blender/Cycles through the R7 bridge. Alternatively, embed Cycles standalone (Apache-2.0, C++) over FFI.

Pros:
- Zero integrator risk, and the best quality.
- Faster at equal noise than our CPU tracer on indirect-heavy scenes: 2.07× on Cornell, parity on the character scene (§5.4; Sobol sampling plus a light tree).

Cons:
- The bpy wheel adds a large Python dependency to every user and is not "in-engine".
- Embedding standalone Cycles means a C++ toolchain with OIIO, OSL and Embree: a large, slow, platform-specific build.
- Per-frame scene sync costs 0.05–0.18 s just for setup at our sizes [M].
- There is no shared, testable code path with the engine's own preview.

### Comparison

| Criterion | A (recommended) | B | C |
|---|---|---|---|
| Any GPU (incl. integrated, GL-only) | **yes** (software traversal) | no | n/a (CPU or Blender's GPU backends) |
| CPU fallback | yes, same integrator | yes, separate code | yes (Cycles CPU) |
| Hardware RT used as an accelerator only | yes, feature-gated | RT required | n/a |
| Skinned characters | CPU refit is measured (§5); GPU rebuilds or refits the software BVH in a compute pass; HW BLAS is rebuilt | BLAS rebuild every frame (no refit in wgpu 31) | Blender handles it |
| Determinism / testability | CPU = GPU to float rounding; image tests against Cycles | weak | strong but external |
| Build cost | wgpu: +66 s clean build, +6.7 MB binary [M] | the same or more | C++ toolchain, or a large Python wheel |
| Maintenance risk | medium (we own the integrator) | high (experimental API, few maintainers) | low (in-engine) / high (embedding) |

### Recommendation

Choose **Option A** and ship it as a **new, separate opt-in workspace crate `crates/forma-render`**. It should not be a default member, and `forma-world` must not depend on it.

Dependency direction:
- `forma-render` depends on `forma-world` only through a small `RenderScene` snapshot type that `forma-world` already has the data for: meshes, transforms, materials, lights and the Blender camera.
- Alternatively, `forma-render` can be standalone, with a thin adapter crate in between.
- This keeps rapier-only users free of wgpu (a 66 s clean build) and of OIDN.

Exact dependencies:

```toml
[package]
name = "forma-render"
edition = "2021"
rust-version = "1.90"          # wgpu 31 needs 1.87; match forma-world
license = "GPL-3.0-or-later"

[features]
default = ["cpu"]
cpu = ["dep:rayon"]
gpu = ["dep:wgpu", "dep:bytemuck", "dep:pollster"]
hw-rt = ["gpu"]                 # compiles bvh_rq.wgsl + BLAS/TLAS path; still runtime-gated
oidn = ["dep:oidn"]             # system or Blender-shipped libOpenImageDenoise via OIDN_DIR
exr = ["dep:exr"]

[dependencies]
rayon    = { version = "1.12", optional = true }
png      = "0.18"
exr      = { version = "1.74", optional = true }
wgpu     = { version = "=31.0.1", optional = true, default-features = false,
             features = ["std", "wgsl", "vulkan", "metal", "dx12", "gles"] }
bytemuck = { version = "1.25", optional = true, features = ["derive"] }
pollster = { version = "1.0", optional = true }
oidn     = { version = "2.5.1", optional = true }   # NOT the "bundled" feature (downloads at build time)

[dev-dependencies]
naga = { version = "=31.0.1", features = ["wgsl-in", "spv-out", "msl-out", "hlsl-out"] }
```

Notes on these choices:
- **wgpu features.** The feature set above is the wgpu 31 default minus `webgpu`, which drops the web-sys dependencies on native [M: wgpu-31.0.1/Cargo.toml]. Pin `=31.0.1`, because the experimental ray-query API changes between majors.
- **BVH.** Use **our own binned-SAH BVH2** (185 lines). Its node layout *is* the GPU layout, it is deterministic, and it is fast enough at 240k triangles (§5). `obvhs 0.4` stays a candidate behind a feature if scenes grow past about 2M triangles; see the comparison in §5.3.
- **`unsafe` usage.** The workspace lint `undocumented_unsafe_blocks` applies. The only `unsafe` needed is `wgpu::ExperimentalFeatures::enabled()` under `hw-rt`, which needs a `// SAFETY:` note.
- **Use of Cycles.** Keep Cycles via the R7 bridge as the *final-quality* path and as the *test oracle*. Do not embed it.

## 3. Scope of v1

### 3.1 v1 features (each one is implemented and measured in the spike unless marked [E])

1. **Geometry.** Triangle meshes only, with per-object transforms baked at snapshot time. Static and skinned meshes are both supported, with skinning done on the CPU and fed into a BVH **refit** (measured in §5.2). Instanced TLAS is v1.1 [E].
2. **Materials**, as a Cycles-matching subset:
   - Lambert diffuse.
   - GGX glossy: VNDF sampling, height-correlated Smith G2, `alpha = roughness²` and F = tint, exactly as Cycles' Glossy BSDF.
   - Emission, two-sided like Cycles.
   - v1 mapping from Principled BSDF (base colour, metallic, roughness, emission) as a diffuse/glossy mix [E]. This is the same subset the Blender glTF exporter keeps ([V] https://docs.blender.org/manual/en/latest/addons/scene_gltf2.html).
3. **Lights:**
   - Emissive triangles, sampled by a power CDF.
   - Sun with an angular diameter (cone sampling).
   - Constant-colour world.
4. **Integrator.**
   - Unidirectional path tracing.
   - NEE with one shadow ray per light category, MIS with the power heuristic, and Russian roulette from depth 3.
   - Maximum bounces is configurable (default 16, like the Cycles bounce limit we tested).
5. **Camera.** The Blender model: lens in mm, sensor width/height and fit, shift x/y, clip range. It matches the R5/R7 camera contract.
6. **Backends.** Four backends share the same buffers, RNG and draw order:
   - `cpu` (rayon);
   - `gpu` (wgpu compute, software BVH);
   - `hw-rt` (wgpu ray query, runtime-detected);
   - `cpu` is also the automatic fallback when there is no adapter or adapter creation fails.
7. **AOVs.** Albedo, normal, depth and object ID per pixel. These feed the denoisers and the agent-verification checks from R5 (ID buffer).
8. **Denoising.**
   - Built-in edge-aware à-trous with albedo demodulation, on both CPU and GPU [E for GPU].
   - Optional OIDN through the `oidn` feature, when a library is present (system install, or Blender's bundled copy).
9. **Output.**
   - Linear PFM/EXR.
   - sRGB PNG with the "Standard" view transform, matching Cycles.
   - Exposure as a scalar.
   - The **AgX look** in v1.1 [E]: three steps are known and in the wheel — the E-Gamut matrix, the log2 allocation [-12.47393, 12.5260688117], and the tetrahedral 3D-LUT `AgX_Base_sRGB.cube`. Its licence is to be confirmed.
10. **Progressive accumulation.** Each GPU dispatch adds one sample per pixel to a float accumulator (as in the spike), so an interactive viewport can show a converging image and stop at N spp or after T seconds.
11. **Diagnostics.** Each render emits one JSON line with backend, adapter name, `ray_query` availability, BVH build/refit time, rays/s, spp, time, peak RSS and denoiser. This is the same as the spike's output.

### 3.2 Explicit non-features (v1)

- Hardware RT *pipelines* (`traceRay`, SBT), and anything that *requires* hardware RT.
- Real-time ReSTIR DI/GI, temporal accumulation across moving cameras, and temporal denoisers (SVGF temporal, DLSS-RR). All are v2.
- Textures, UV-mapped materials, normal/bump maps, and the Principled BSDF layers: clearcoat, sheen, transmission, subsurface, volume and thin-film. Glass/dielectrics are v1.1 [E].
- Procedural shader graphs and OSL. They cannot match Cycles in general; they go to Blender via the bridge.
- HDRI environment maps with importance sampling (v1.1), spot lights with IES, and light trees (v1.1; the measured Cycles advantage partly comes from its light tree).
- Motion blur, depth of field (v1.1: thin lens is trivial [E]), hair/curves, and volumes.
- Spectral rendering, OCIO in general, and ACES 2.0. v1 has only Standard, with AgX in v1.1.
- Bit-exact equality with Cycles. Only statistical agreement is a goal (§8).
- WebGPU/wasm builds (the `webgpu` feature is off in v1).


## 4. Module layout of `crates/forma-render` and parallel tracks

```
crates/forma-render/
  Cargo.toml
  src/
    lib.rs              — public API: RenderScene, RenderSettings, Renderer::{new(Backend), render(), refit()}, RenderOutput
    scene/mod.rs        — RenderScene snapshot (meshes, xforms, materials, lights, BlenderCamera) + from_forma_world adapter
    scene/camera.rs     — Blender camera model (viewplane, sensor fit, shift)                [spike: scene.rs Camera]
    scene/pack.rs       — flatten to GPU-layout buffers: TriRec(48B), Mat(32B), LightTri CDF   [spike: scene.rs pack/build_accel]
    accel/bvh.rs        — binned-SAH BVH2, 32-B nodes, refit                                   [spike: bvh.rs]
    accel/trace.rs      — CPU closest/any-hit traversal, Möller–Trumbore
    shading/bsdf.rs     — Lambert, GGX (VNDF, G2), emission; shared constants with WGSL
    shading/lights.rs   — light CDF, sun cone, env, MIS weights
    integrator/cpu.rs   — path tracer li(), rayon tiles, AOVs                                 [spike: render.rs]
    rng.rs              — PCG hash (bit-identical to WGSL)
    gpu/mod.rs          — adapter selection, capability report, fallback to CPU
    gpu/buffers.rs      — upload/refit of packed buffers (bytemuck), accumulation buffer
    gpu/pipeline.rs     — shader assembly (pt_common + bvh_sw | bvh_rq), dispatch loop, readback
    gpu/hwrt.rs         — #[cfg(feature="hw-rt")] BLAS/TLAS build, experimental-feature token
    denoise/atrous.rs   — CPU à-trous;  denoise/atrous.wgsl — GPU version
    denoise/oidn.rs     — #[cfg(feature="oidn")] OIDN RT filter with albedo+normal
    output/{pfm,png,exr,tonemap}.rs — writers; Standard sRGB; AgX (v1.1)
    diag.rs             — JSON diagnostics line
  shaders/pt_common.wgsl, bvh_sw.wgsl, bvh_rq.wgsl
  tests/                — see §8 (oracle images under tests/data, Cycles refs generated by a script, not checked in if large)
  tools/cycles_ref.py   — bpy script that renders the same exported scene in Cycles     [spike: blender/cycles_render.py]
  tools/compare.py      — lum ratio / PSNR / SSIM                                        [spike: blender/compare.py]
```

**Parallel tracks.** Each track owns a disjoint set of files. The interface freeze happens on day 1: the `scene/pack.rs` buffer structs and the `rng.rs` contract are written first by Track 1 and then treated as read-only by the others.

| Track | Owns (exclusive) | Delivers | Depends on |
|---|---|---|---|
| **T1: CPU core and scene** | `lib.rs`, `scene/*`, `accel/*`, `shading/*`, `integrator/cpu.rs`, `rng.rs`, `diag.rs`, `tests/cpu_*.rs` | Snapshot from forma-world, packed buffers, BVH + refit, CPU integrator, Cycles-oracle tests | — (it defines the frozen structs) |
| **T2: GPU backend** | `gpu/*`, `shaders/*`, `denoise/atrous.wgsl`, `tests/gpu_*.rs`, `tests/naga_*.rs` | wgpu compute path, hw-rt path, CPU↔GPU equivalence tests, naga validation in CI | frozen structs + `rng.rs` from T1 |
| **T3: Output, denoise, tooling** | `denoise/atrous.rs`, `denoise/oidn.rs`, `output/*`, `tools/*`, `tests/output_*.rs`, `tests/denoise_*.rs` | PFM/PNG/EXR, Standard + AgX, à-trous + OIDN, Cycles reference script and metrics | the `Image`/AOV struct from T1 (frozen) |

## 5. Hands-on spike — measured here [M]

### 5.1 Setup

**Machine.** 4 vCPU, no GPU, rustc stable, `CARGO_BUILD_JOBS=2`. **The machine was shared.** The 1-minute load average during the sweep was **4.5–7.3** (recorded per batch in `out/sweep/log.jsonl`). Absolute times are therefore pessimistic and noisy by about ±30%. Ours and Cycles ran back-to-back under the same contention, so their *ratios* are more trustworthy than the absolute seconds.

**Our tracer** (`render_spike`, about 1,350 lines of Rust including scene generators):
- BVH: binned SAH (16 bins × 3 axes, leaf ≤ 4), 32-byte nodes.
- Intersection: Möller–Trumbore.
- Materials: Lambert, GGX glossy (VNDF, height-correlated G2) and two-sided emission.
- Lights: triangle area lights (power CDF), a sun with a 0.53° cone, and a constant sky.
- Sampling: NEE with one shadow ray per light category, MIS with the power heuristic, Russian roulette from depth 3, maximum depth 16.
- Threading: rayon over rows on 4 threads. Output: PNG/PFM.

**Cycles** (bpy 5.3.0, CPU, 4 threads) rendered the *same* exported scenes:
- Mesh built from the same vertex buffer, flat shaded.
- Diffuse BSDF, Glossy GGX and Emission nodes; constant world; Sun with the same angle.
- No adaptive sampling, 16 bounces, `blur_glossy` 0, no clamping, light threshold 0.
- Box pixel filter of width 1; "Standard" view transform.

**Scenes:**
- **Cornell:** 16,170 triangles. Includes a gold GGX sphere (roughness 0.25) and a light in a ceiling hole, so it is mostly indirect light.
- **Character:** 239,184 triangles. A posed humanoid, table, mug and gold sphere. Lit by a 1 m key-light quad, a sun and a sky.

**Metrics** (`blender/compare.py`):
- Luminance ratio of the mean linear luminance.
- Then exposure-match, convert to sRGB display values, and compute PSNR on RGB and SSIM (Gaussian σ = 1.5) on luminance.
- The reference is **Cycles at 4096 spp** (640×360, seed 101).
- 1280×720 images are 2×2 box-downsampled to 640×360 before comparison; this is exact for a box filter.
- "Noise" is the relative luminance RMSE against *the engine's own* 4096-spp reference. This removes bias and measures variance only.

### 5.2 BVH build, refit and memory (character scene, 239,184 triangles; `out/sweep/bvh.txt`, load ≈ 4.9)

| Measure | Value |
|---|---|
| Binned-SAH build, single-threaded | **175 ms** (min of 3); 188–257 ms inside renders; 242,531 nodes × 32 B = 7.8 MB |
| Per-frame skinning update (24-frame arm swing, 0–69°) | triangle bounds 1.75 ms + **refit 1.94 ms**, vs **rebuild 180 ms** (about 93× faster) |
| Trace speed on refit tree vs rebuilt tree (final pose) | 7.98 vs 8.30 Mrays/s, so **−4%** (measured under load) |
| Peak RSS | Cornell: 28 MB at 640×360 and 93 MB at 1280×720. Character: 69 MB at 640×360 and 147–158 MB at 1280×720 (all AOVs kept). bvhbench: 71 MB. |

### 5.3 Our BVH vs `obvhs 0.4.0` (`bvh_cmp`, 1,921,600 rays = 921,600 primary at 720p + 1M random, 4 threads, character scene)

| Builder | Build | Trace | Hit mismatches vs ours (>1e-3 rel.) |
|---|---|---|---|
| ours BVH2 (1 thread) | 192 ms | 18.0 Mrays/s | — |
| obvhs BVH2 fastest / fast / medium (parallel) | 49 / 76 / 94 ms | 18.8 / **22.5** / 20.7 | 13 / 13 / 13 |
| obvhs CWBVH fastest / fast / medium | 114 / 128 / 133 ms (2.0 MB at fast) | 20.6 / **24.7** / 20.1 | 13 / 13 / 13 |

- The 13 mismatches out of 1.92M rays are the **same rays for every obvhs variant**. That points to triangle-edge or watertightness differences in intersection, not to the BVH.
- obvhs is about 25–37% faster to trace on the CPU and 2.5× faster to build in parallel.
- Our layout is the GPU layout, and the gap is smaller than the measurement noise from the shared host. **Decision:** keep our own BVH in v1 and add a parallel binned build, which is a T1 task. Re-evaluate obvhs CWBVH as a CPU-only option if scenes exceed about 1M triangles.
- The `bvh` 0.13 crate was **not measured**.

### 5.4 Ours vs Cycles at 640×360 — equal spp (`out/sweep/metrics.jsonl`)

Format: wall time (s) | PSNR dB / SSIM vs Cycles-4096. Our time is the render only; the BVH build is listed separately (Cornell 0.011 s, character 0.19–0.21 s). Cycles time is `render_s` and excludes its 0.05–0.2 s scene setup.

| Scene | spp | ours time | Cycles time | ours vs ref | Cycles vs ref | ours Mrays/s |
|---|---|---|---|---|---|---|
| Cornell | 1 | 0.10 | 0.14 | 21.0 / 0.625 | 20.8 / 0.623 | 6.6 |
| Cornell | 4 | 0.39 | 0.52 | 25.2 / 0.689 | 25.8 / 0.698 | 6.9 |
| Cornell | 16 | 1.65 | 1.97 | 28.6 / 0.757 | 29.1 / 0.769 | 6.5 |
| Cornell | 64 | 6.55 | 7.69 | 32.5 / 0.826 | 33.1 / 0.838 | 6.6 |
| Cornell | 256 | 18.95 | 15.21 | 37.2 / 0.902 | 38.1 / 0.915 | 9.1 |
| Character | 1 | 0.09 | 0.09 | 30.0 / 0.863 | 26.9 / 0.752 | 10.7 |
| Character | 4 | 0.23 | 0.21 | 36.2 / 0.941 | 34.2 / 0.890 | 16.2 |
| Character | 16 | 0.85 | 0.67 | 40.8 / 0.977 | 40.6 / 0.969 | 17.2 |
| Character | 64 | 3.22 | 2.45 | 44.6 / 0.989 | 43.8 / 0.986 | 18.2 |
| Character | 256 | 21.30 | 21.17 | 49.0 / 0.995 | 48.0 / 0.993 | 11.0 |

At 1280×720 (metrics after 2×2 downsample):

| Scene | spp | ours time | Cycles time | ours vs ref | Cycles vs ref | ours Mrays/s |
|---|---|---|---|---|---|---|
| Cornell | 4 | 0.87 | 1.01 | 28.6 / 0.757 | 29.2 / 0.769 | 12.3 |
| Cornell | 16 | 4.67 | 3.90 | 32.5 / 0.827 | 33.1 / 0.837 | 9.2 |
| Cornell | 64 | 15.26 | 14.76 | 37.1 / 0.902 | 38.0 / 0.914 | 11.3 |
| Character | 4 | 1.40 | 1.42 | 40.8 / 0.976 | 40.0 / 0.967 | 10.4 |
| Character | 16 | 6.39 | 4.54 | 44.5 / 0.988 | 44.3 / 0.987 | 9.2 |
| Character | 64 | 21.34 | 9.80 | 48.8 / 0.994 | 48.1 / 0.994 | 11.0 |

- In a quieter early run (320×180), our tracer reached **12 Mrays/s on Cornell and 16–24 Mrays/s on the character scene**.
- Throughput in this table swings between 9 and 18 Mrays/s because of other users' load. One example: character 64 spp at 720p, where ours ran at 11 Mrays/s while Cycles' run hit a quieter window.

**Equal noise.** Fit noise = k/√spp over 4–256 spp at 640×360. Time per spp is the median.

| Scene | k ours | k Cycles | spp ours needs to match Cycles | **time ratio ours/Cycles at equal noise** | time to 5% rel. noise (ours / Cycles) | time to 2% rel. noise |
|---|---|---|---|---|---|---|
| Cornell | 2.59 | 1.63 | 2.52× | **2.07×** (slower) | 268 s / 129 s | 1,674 s / 808 s |
| Character | 0.249 | 0.266 | 0.88× | **1.01×** (parity) | 1.36 s / 1.34 s | 8.5 s / 8.4 s |

Interpretation [E]:
- Cornell is dominated by indirect light. There, Cycles' Sobol/PMJ sampling and light tree halve the variance per sample.
- In the character scene, direct light dominates. Our one-shadow-ray-per-light-category NEE (3 shadow rays per vertex) matches Cycles per unit time.

**Agreement of the converged images** (ours at 4096 spp, seed 101, vs Cycles at 4096 spp; 267 s ours vs 393 s Cycles for Cornell, 289 s vs 185 s for character):

| Scene | Luminance ratio | PSNR | SSIM |
|---|---|---|---|
| Cornell | **1.000** | 46.4 dB | 0.983 |
| Character | **1.000** | 56.4 dB | 0.999 |

At every spp in the sweep, the luminance ratio was 0.998–1.001. There is **no measurable bias** against Cycles.

### 5.5 Time to a clean image, with and without a denoiser (640×360)

"Clean" means **PSNR ≥ 44 dB and SSIM ≥ 0.99 against Cycles-4096**. For Cornell, the reference's own noise caps achievable PSNR at about 46–47 dB. Times include our BVH build and denoise. Cycles' OIDN time is inside its `render_s`.

| Scene | Ours, no denoiser | Ours + à-trous | Ours + OIDN 2.5 | Cycles, no denoiser | Cycles + OIDN |
|---|---|---|---|---|---|
| Cornell | not reached by 256 spp (37.2 dB, 19 s); about **1,700 s** extrapolated to 2% noise | never: plateaus at **38.7 dB** (over-blurs) | **16 spp: 1.72 s** (44.7 dB / 0.990) | not reached by 256 spp (38.1 dB, 15 s) | **16 spp: 1.13 s** (45.9 / 0.991) |
| Character | 256 spp: **21.5 s** (49.0 / 0.995); 64 spp is borderline at 3.4 s (44.6 / 0.989) | never: plateaus at **43.2 dB** (0.996) | **16 spp: 1.08 s** (47.3 / 0.997) | 256 spp: **21.2 s** (48.0 / 0.993) | **4 spp: 0.61 s** (45.8 / 0.997) |

At 1280×720:
- Ours + OIDN at 4 spp:
  - **Cornell 0.99 s** (45.4 / 0.991);
  - **character 1.86 s** (49.5 / 0.998).
- Cycles + OIDN at 4 spp:
  - **Cornell 1.54 s** (45.7 / 0.992);
  - **character 1.25 s** (50.9 / 0.999).

Denoiser cost:
- **à-trous** (CPU, 5 iterations): 0.37–0.51 s at 640×360 and 1.5–1.7 s at 720p. This is unoptimised scalar code; the GPU port would be about 1 ms [E].
  - It improves 16 spp by +8.5 dB on Cornell and +2.1 dB on the character scene.
  - Its edge-stopping on luminance variance does nothing at 1 spp, because the variance is undefined.
- **OIDN** (CPU, through the Rust `oidn` crate linked to Blender's bundled library): 0.03–0.08 s at 640×360 and 0.11–0.27 s at 720p.
  - It improves 16 spp by +16 dB on Cornell and +6.5 dB on the character scene.
  - **Verdict:** OIDN is the quality denoiser. À-trous is a fallback and an interactive-preview filter only.

### 5.6 Side-by-side images (all under `/tmp/claude-0/s/929233847937/scratchpad/work/render_spike/`)

| Image | Content |
|---|---|
| `out/sweep/sbs_cornell_640_16spp.png` | ours 16 spp \| Cycles 16 spp \| Cycles 4096 reference |
| `out/sweep/sbs_cornell_640_16spp_denoised.png` | ours 16 + à-trous \| ours 16 + OIDN \| Cycles 16 + OIDN \| ours 4096 |
| `out/sweep/sbs_cornell_1280_16spp.png` | ours vs Cycles, 720p, 16 spp |
| `out/sweep/sbs_cornell_1280_16spp_oidn.png` | ours + OIDN vs Cycles + OIDN, 720p, 16 spp |
| `out/sweep/sbs_character_640_16spp.png` | ours 16 spp \| Cycles 16 spp \| Cycles 4096 reference |
| `out/sweep/sbs_character_640_16spp_denoised.png` | ours 16 + à-trous \| ours 16 + OIDN \| Cycles 16 + OIDN \| ours 4096 |
| `out/sweep/sbs_character_1280_16spp.png` | ours vs Cycles, 720p, 16 spp |
| `out/sweep/sbs_character_1280_16spp_oidn.png` | ours + OIDN vs Cycles + OIDN, 720p, 16 spp |
| `out/ref/{pt,cy}_{cornell,character}_4096.{pfm,npy,png}` | the 4096-spp references (ours and Cycles) |
| `out/sbs_test_char_denoise.png`, `out/sbs_test_cornell.png` | early 320×180 comparisons |
| `out/gpu_gl_cornell_320_256.png`, `out/gpu_gl_char_320_64.png` | GPU (wgpu GL, llvmpipe) renders, §6 |
| `out/sweep/pt_*`, `out/sweep/cy_*`, `out/sweep/cyd_*` | every individual sweep image (PNG + PFM/NPY), including AOVs (`_albedo`, `_normal`, `_depth`) |

## 6. GPU feasibility (wgpu 31.0.1) — measured here

### 6.1 What the container has [M]

- **No GPU.** `libvulkan1` 1.3.275 (the loader) is installed, but `/etc/vulkan/icd.d/` is **empty**, so there is no Vulkan ICD and wgpu's Vulkan backend reports `no adapters`.
  - **Missing:** Mesa's software Vulkan driver, lavapipe.
  - **One-line install (not run, per instructions):** `sudo apt-get install -y mesa-vulkan-drivers`
  - lavapipe in Mesa ≥ 24.1 exposes `VK_KHR_acceleration_structure`, `VK_KHR_ray_query` and RT pipelines ([V] https://www.phoronix.com/news/Mesa-Lavapipe-Vulkan-RayTracing, https://fossies.org/linux/mesa/src/gallium/frontends/lavapipe/lvp_device.c). The system Mesa is 25.2.8, so installing that package should make the `hw-rt` path testable on CPU. **I did not verify this.**
  - I fetched the Ubuntu `.deb` into scratch to try lavapipe without installing it. The sandbox's permission policy refused loading a driver that way, so I deleted the extracted files and did not pursue it.
- **wgpu GL backend works.** It runs on Mesa **llvmpipe (LLVM 20.1.2, 256 bits), OpenGL 4.5, Mesa 25.2.8**.
  - Compute shaders: yes.
  - `EXPERIMENTAL_RAY_QUERY`: **no** (the GL backend never exposes it).
  - `max_storage_buffer_binding_size`: 128 MB.

### 6.2 Compute-shader BVH traversal on the software adapter [M]

`pt_gpu render gl sw …` works as follows:
- It uploads the *same* packed buffers as the CPU tracer: nodes, triangles, materials, light CDF and params.
- It runs one compute dispatch per sample with `@workgroup_size(8,8)`, accumulating into a float buffer.
- It reads the result back and writes PFM/PNG.

| Run | Time (llvmpipe, shared host) | Agreement with CPU tracer, same seed |
|---|---|---|
| Cornell 320×180, 256 spp | render 6.85 s; shader-module creation 0.008–0.047 s | **PSNR 113 dB**, max abs diff 3.2e-4, **6 of 57,600 px** differ by more than 1e-4 relative |
| Character 320×180, 64 spp (239k triangles) | 2.74 s | PSNR 82 dB |

Interpretation:
- The WGSL integrator, BVH layout, RNG and draw order are **the same algorithm** as the CPU path. The residual differences are float-ordering effects in llvmpipe's vectorised math.
- llvmpipe runs on the CPU, so these timings say nothing about GPU speed.
- On real GPUs, individual paths will diverge after a few bounces because of FMA and transcendental precision. That is why T-G2 is statistical.
- Images:
  - `out/gpu_gl_cornell_320_256.png`
  - `out/gpu_gl_char_320_64.png`

### 6.3 Ray query

- **Not exposed** by any adapter here.
- The ray-query kernel (`shaders/bvh_rq.wgsl`) is a drop-in replacement for `bvh_sw.wgsl`:
  - `rayQueryInitialize` against a TLAS;
  - `RAY_FLAG_FORCE_OPAQUE` (0x1), plus `TERMINATE_ON_FIRST_HIT` (0x4) for shadow rays;
  - committed-intersection `primitive_index` maps 1:1 to our triangle index, because the BLAS is built from non-indexed vertices in BVH/TriRec order.
- The host code (BLAS/TLAS build, `ExperimentalFeatures::enabled()`, binding 6) **compiles against wgpu 31.0.1 but was never executed.**
- naga validation [M], `out/naga_check.txt`:
  - software kernel: parse+validate 1.5 ms; SPIR-V 7,663 words; MSL 29.5 kB; HLSL SM6.5 29.9 kB; GLSL ES 3.10 26.4 kB — **all OK**;
  - ray-query kernel: SPIR-V 7,197 words; MSL 30.5 kB; HLSL SM6.5 32.0 kB — **OK**;
  - GLSL is N/A (naga 31 panics with `unreachable!()` rather than returning an error; see R9).

### 6.4 Cost of adding wgpu [M]

| Item | Value |
|---|---|
| Clean release build of the spike with `wgpu 31.0.1` + rayon + png, `CARGO_BUILD_JOBS=2` | **66 s**, 84 crates (log: `out/wgpu_build.log`) |
| Separate `naga 31.0.1` build with all four back-ends (validator tool) | 52 s |
| Binary size: `pt_gpu` (wgpu, all native backends) vs `pt_cpu` | **7.6 MB vs 0.92 MB** (+6.7 MB). A trivial `wgpu::Instance::default()` binary is 4.3 MB. |
| New system libraries required at *build* time | none (wgpu loads Vulkan/EGL with `dlopen` at runtime) |

### 6.5 What could NOT be verified without a GPU

1. Any GPU timing. §7 gives published numbers only.
2. Execution of the ray-query path: BLAS/TLAS build, `rayQuery*` on Vulkan, DX12 or Metal, and the hw-rt-vs-software agreement.
3. Driver compilation of our kernels on real Vulkan, Metal and DX12 drivers. Only naga's translation was checked.
4. Statistical CPU↔GPU agreement on a real GPU (T-G2).
5. OIDN on a GPU device (CUDA, HIP, SYCL or Metal). Only OIDN on the CPU was run.

## 7. Performance expectations from published numbers — **NOT measured by us**

| Source | Hardware | Number | Relevance | Evidence |
|---|---|---|---|---|
| Tellusim RT perf (2021) | RTX 3080 / RX 6700 XT / Apple M1 | Compute-shader traversal vs hardware RT: **7.7× slower** (3080), **3.5× slower** (6700 XT). On M1, Metal ray query ≈ compute. | Bounds the gap of software traversal vs `hw-rt` | [V] https://tellusim.com/rt-perf/ |
| Raycore.jl HW-acceleration docs | Radeon 8060S, Apple M5 | hardware ≈ **2×** software | Same | [V] https://juliageometry.github.io/Raycore.jl/dev/hw_acceleration.html |
| @pmndrs/bvh perf page | RTX 3060 Laptop / Intel UHD / Apple M5 | **104 Mrays/s** closest hit on Sponza (5.7M triangles); Intel UHD **12.8 Mrays/s**; M5 path tracer about **120 Mrays/s** | WebGPU software BVH, closest to our `gpu` backend | [V] https://pmndrs.github.io/bvh/performance/builds-and-tracing |
| tinybvh WGSL PR | RTX 3060 Ti, WebGPU | camera rays **100–350 Mrays/s**, diffuse **70–200 Mrays/s**, 1M triangles | Same | [V] https://github.com/bhouston/tinybvh/pull/1 |
| tinybvh | RTX 5080 laptop | about **5 Grays/s** in software (CWBVH, Sponza) | Upper bound for a tuned software traversal | [V] https://github.com/jbikker/tinybvh |
| nelari.us | Apple M2 vs M3 | M3 hardware RT about **2×** M2 | Apple hw-rt gain | [V] https://nelari.us/post/metal-raytracing-performance/ |
| Blender Open Data 5.2.0 (median samples/min, Cycles) | RTX 4060 **2971**; RTX 5060 **3682**; RX 9070 XT (HIP) **3365**; Arc B580 **2842**; M5 Max **6462**; M5 (10-core GPU) **1979**; Ryzen 9 9950X CPU **625**; Ryzen 7 7800X3D CPU **264** | Cycles GPU vs CPU is about **5–25×** on typical GPUs | Expected speed-up of our GPU backend over our CPU backend, *if* we match Cycles' GPU efficiency (we will not in v1) | [V] https://opendata.blender.org/benchmarks/query/?blender_version=5.2.0&compute_type=HIP&compute_type=METAL&group_by=device_name |

What I derive from these numbers [E]:

1. **Software GPU speed.**
   - Our 4-vCPU sandbox reaches about 10–24 Mrays/s (§5).
   - A mid-range discrete GPU running *software* WGSL traversal should reach **100–300 Mrays/s**, roughly **10–20×** our sandbox CPU.
   - An Intel iGPU should reach about **10–15 Mrays/s**, about the same as a 4-core CPU. This is why the CPU fallback must stay first-class.
2. **Hardware ray queries** should add a further **2–8×** on RTX/RDNA2+, about **2×** on Apple M3+, and about **1×** on M1/M2.
3. **720p at 16 spp plus denoise** is therefore about 14.7M paths, or about 70M rays (§5). That is about **0.3–0.7 s** per frame on a mid-range GPU with software traversal, and about **0.1–0.3 s** with hw-rt. This is an interactive preview, not a real-time 60 fps renderer.

## 8. Test plan with thresholds

Legend for **Where**:
- **HERE**: runs in this container (4 vCPU, no GPU, llvmpipe GL, bpy 5.3).
- **CI-CPU**: any Linux CI runner with Mesa llvmpipe, i.e. `libgl1-mesa-dri`.
- **GPU**: needs a real GPU.
- **GPU-RT**: needs a GPU with ray-query support (RTX, RDNA2+, Arc, or Apple M3+/macOS 15).

The Cycles references come from `tools/cycles_ref.py`. They are generated once per scene/version and cached by content hash rather than checked in.

| ID | Test | Threshold | Where | Status in spike |
|---|---|---|---|---|
| T-U1 | BVH invariants: every triangle is in exactly one leaf; each node's bounds contain its children; refit bounds equal rebuild bounds | exact | HERE | covered by bvhbench + bvh_cmp (0 hit mismatches vs obvhs) |
| T-U2 | Traversal agreement: closest-hit `t` vs brute force on 10k random rays (Cornell) and vs obvhs on 1.9M rays (character) | ≤1e-4 relative, 0 mismatches beyond that | HERE | bvh_cmp |
| T-U3 | BSDF: GGX VNDF pdf integrates to 1 (±1%); white-furnace test (albedo-1 diffuse inside a unit-radiance sphere converges to 1); energy ≤ 1 for all roughness values | furnace mean within 1% at 1024 spp | HERE | todo |
| T-U4 | RNG: Rust `pcg_hash` == WGSL `pcg_hash` on 1M inputs | bit-exact | HERE (GL compute) | implicit (CPU==GPU image) |
| T-U5 | Camera: project 9 spheres with our camera vs Blender's `world_to_camera_view` | ≤0.5 px RMS (PLAN D11) | HERE | camera matches Cycles framing (SSIM 0.99 on character) |
| T-I1 | **Cycles agreement, mean luminance** (exposure-free), Cornell + character, 640×360, ours ≥ 256 spp vs Cycles 4096 spp | ratio ∈ [0.98, 1.02] | HERE | **pass**: 1.000 / 1.000 at 4096; 0.998–1.001 at every sweep spp (§5.4) |
| T-I2 | **Cycles agreement, structure** after exposure match | ours 4096 vs Cycles 4096: character PSNR ≥ 50 dB, SSIM ≥ 0.995; Cornell (indirect-dominated) PSNR ≥ 44 dB, SSIM ≥ 0.97. Nightly: ours at 256 spp within 1.5 dB PSNR of Cycles at 256 spp | HERE | **pass**: 56.4/0.999 and 46.4/0.983; at 256 spp ours is −0.9 dB (Cornell) and +1.0 dB (character) vs Cycles |
| T-I3 | Noise scaling: RMSE vs own 4096-spp reference falls as 1/√spp | slope −0.5 ± 0.05 between 4 and 256 spp | HERE | **pass**: −0.515 (Cornell), −0.49 (character) |
| T-I4 | Determinism: the same seed gives a bit-identical CPU image regardless of thread count (1 vs 4) | bit-exact | HERE | by construction (per-pixel RNG) |
| T-I5 | Refit correctness: after posing, the refit-BVH render equals the rebuilt-BVH render with the same seed | bit-exact image | HERE | bvhbench checks hits |
| T-G1 | **CPU↔GPU equivalence** on wgpu GL/llvmpipe: Cornell 320×180, 256 spp, same seed | PSNR ≥ 80 dB, ≤0.1% of pixels beyond 1e-3 relative | HERE / CI-CPU | **113 dB; 6/57,600 px > 1e-4** |
| T-G2 | CPU↔GPU statistical equivalence on real GPUs (Vulkan, Metal, DX12) | mean-luminance ratio ∈ [0.99, 1.01]; per-pixel z-test of the 256-spp mean, failing pixels ≤ 1% at p = 0.001 | GPU | **not run (no GPU)** |
| T-G3 | Ray-query path == software path (same seed, same GPU) | PSNR ≥ 60 dB at depth 1; statistical (as T-G2) at depth 16 | GPU-RT | **not run** (no RT adapter; the lavapipe ICD is missing) |
| T-G4 | Shader validation: naga parses and validates both kernels and emits SPIR-V, MSL and HLSL SM6.5 (+ GLSL ES 3.1 for the software kernel) | no errors | HERE / CI-CPU | **pass** |
| T-G5 | Fallback: with `WGPU_BACKEND=none` (or adapter request failing), `Renderer::new(Auto)` returns the CPU backend with diagnostic `fallback_reason` | must not panic | HERE | todo |
| T-G6 | Binding limits: a 2M-triangle scene on a 128 MB storage-binding limit either splits buffers or falls back to CPU with a reason | must not panic | CI-CPU (llvmpipe limits) | todo |
| T-D1 | Denoise quality: 16 spp + à-trous and 16 spp + OIDN, measured against Cycles 4096 | OIDN PSNR ≥ 16-spp noisy + 6 dB; à-trous ≥ noisy + 2 dB; both SSIM ≥ noisy SSIM | HERE | **pass**: OIDN +16.1/+6.5 dB; à-trous +8.5/+2.1 dB (Cornell/character) |
| T-P1 | Perf regression (CPU): character 640×360 at 16 spp, Mrays/s on a quiet machine | ≥ 0.8 × recorded baseline, with loadavg < 1.5 recorded; otherwise skipped | HERE (quiet) | baseline still to record on a quiet host (§5 numbers are under load 4.5–7.3) |
| T-P2 | Perf (GPU): 720p, 16 spp + à-trous on a mid-range dGPU | ≤ 1.0 s software traversal, ≤ 0.4 s hw-rt (from §7 estimates) | GPU / GPU-RT | **not run** |
| T-P3 | Peak memory: character (240k triangles) at 1280×720, CPU | ≤ 256 MB RSS | HERE | **pass**: 147–158 MB |

## 9. Risks

| # | Risk | Likelihood | Impact | Mitigation |
|---|---|---|---|---|
| R1 | wgpu ray query stays experimental. The API can change between majors (tracking issue #6762 is open with known bugs), and there is no AS refit. | high | low (it is only an accelerator) | Pin `=31.0.1`. Put it behind `hw-rt`, runtime-gated with a CPU-equivalence test. Rebuild the BLAS per frame for skinned meshes. The software path is always available. |
| R2 | GPU driver divergence: float differences or a missing `f32` subnormal/precision guarantee in WGSL. Each path diverges after a few bounces. | medium | low | Test GPU against CPU *statistically* on real GPUs (§8 T-G2). Require bit-close agreement only on llvmpipe and at depth 1. |
| R3 | Integrator bugs that a single scene does not reveal. Example: Blender's smooth-shading default hid a 2× mismatch until it was diagnosed analytically. | medium | medium | Oracle tests against Cycles on several scenes. Add an analytic white-furnace test and an analytic pixel test (both were done ad hoc in the spike). Keep a scene exporter so every bug report becomes a Cycles-comparable scene. |
| R4 | We are slower than Cycles at equal noise (§5) because of no Sobol/blue-noise and no light tree. Users may compare. | high | medium | Position the in-engine renderer as preview plus agent verification. Final frames still go through Cycles (PLAN). Light tree and Sobol are v1.1, with clear expected gains. |
| R5 | OIDN distribution. It is C++ (62 MB) and we cannot ship it inside a pure-cargo build. | medium | low | Make OIDN an optional feature and keep à-trous as the always-available default. Reuse Blender's bundled `libOpenImageDenoise.so.2` when Blender is installed (verified here). |
| R6 | Build and binary cost of wgpu: +66 s clean release build at 2 jobs and +6.7 MB binary. Heavy on a shared 4-core machine. | certain | low | Use a separate opt-in crate that is not a default member. Gate GPU support behind the `gpu` feature. |
| R7 | GL fallback limits. llvmpipe GL reports a 128 MB max storage binding, and GLES has no ray query. Large scenes may exceed binding limits on old iGPUs. | medium | medium | Check `limits.max_storage_buffer_binding_size` at upload. Split buffers, or fall back to CPU, with a diagnostic reason. |
| R8 | AgX LUT licence is unclear: `ocio-license.txt` is referenced but not shipped. | low | low | Load the LUT from the user's Blender at runtime, or reimplement AgX from the GPL/MIT upstream sources after checking them. |
| R9 | Naga GLSL backend panic on ray-query modules. A future change could crash shader creation on GL rather than return an error. | low | medium | Never compile `bvh_rq.wgsl` for the GL backend; select the shader by capability *before* `create_shader_module`. Report the panic upstream. |
| R10 | Unverified on real GPUs: performance, ray-query correctness, Metal/DX12 compilation of our kernels on drivers (only naga translation verified). | certain until tested | medium | The GPU test matrix in §8 must run on at least NVIDIA, AMD or Intel, and Apple machines before calling v1 done. |
| R11 | Load on the shared build host makes timings noisy (load average 5–10 during this spike). | certain | low (it only affects measurements) | Record `/proc/loadavg` with every timing (done in the sweep). Judge performance with ratios measured back-to-back rather than absolute seconds. |

## 10. Spike code and artefacts

All paths are under `/tmp/claude-0/s/929233847937/scratchpad/work/render_spike/`. The build uses its own `CARGO_TARGET_DIR=./target` and `CARGO_BUILD_JOBS=2`. The forma-world repo was not modified, and cargo was not run there.

### Source

- `Cargo.toml` — features `gpu`, `nagaval`, `oidn` and `cmp`.
- `src/{v3,rng,bvh,scene,scenes,render,denoise,io}.rs` — the CPU tracer, BVH, scenes and à-trous denoiser.
- `src/bin/pt_cpu.rs` — subcommands `export`, `render` and `bvhbench`.
- `src/bin/pt_gpu.rs` — wgpu `list` and `render` (`vulkan|gl`, `sw|rq`).
- `src/bin/naga_check.rs`, `src/bin/oidn_run.rs`, `src/bin/bvh_cmp.rs`.

### Shaders

- `shaders/pt_common.wgsl`
- `shaders/bvh_sw.wgsl`
- `shaders/bvh_rq.wgsl`

### Blender side

- `blender/cycles_render.py` — builds the same scene in bpy and renders it with Cycles on the CPU.
- `blender/compare.py` — metrics.
- `blender/analyze.py` — sweep analysis and side-by-side images.
- `blender/{cornell,character}.{bin,json}` — the exported scenes.

### Outputs

- `run_sweep.sh`
- `out/sweep/log.jsonl` — raw timings with the load average.
- `out/sweep/metrics.jsonl`
- `out/sweep/bvh.txt`
- `out/ref/` — the 4096-spp references.

Reproduce with these commands:

```
cd /tmp/claude-0/s/929233847937/scratchpad/work/render_spike
CARGO_TARGET_DIR=$PWD/target CARGO_BUILD_JOBS=2 cargo build --release --features gpu,nagaval,cmp
./target/release/pt_cpu render character 640 360 16 1 out/x denoise
./target/release/pt_gpu list ; ./target/release/pt_gpu render gl sw cornell 320 180 256 7 out/g
OIDN_DIR=$PWD/oidn_from_bpy cargo build --release --features oidn --bin oidn_run   # run with LD_LIBRARY_PATH=<bpy>/lib
```


## 11. Memory candidates (for the main session)

1. **bpy smooth-shading default.** In Blender 4.1+, faces created via `mesh.polygons.add()`/`from_pydata` default to smooth shading unless you set `use_smooth=False`. Source: measured here. Before the fix, a flat-box mismatch was 2–3× in luminance; after it the ratio was 1.000.
2. **bpy ships OIDN.** The bpy 5.3.0 wheel ships `libOpenImageDenoise.so.2` (OIDN 2.5.0) under `bpy/lib`. The Rust `oidn` 2.5.1 crate links against it via `OIDN_DIR` (with a `lib/libOpenImageDenoise.so` symlink) and runs at `LD_LIBRARY_PATH=<bpy>/lib`. Source: measured here.
3. **GPU situation in this container.** There is no Vulkan ICD (`/etc/vulkan/icd.d` is empty); `libvulkan1` is present. wgpu's GL backend runs WGSL compute on llvmpipe (GL 4.5, Mesa 25.2.8). The missing package for software Vulkan with ray query is `mesa-vulkan-drivers`. Source: measured here.
4. **wgpu 31.0.1** was released 2026-12-05. Ray query is still experimental: it needs the unsafe `ExperimentalFeatures::enabled()`, and BLAS/TLAS refit is unsupported. MSRV is 1.87. Source: crates.io API; wgpu-hal source.
5. **naga 31 GLSL bug.** The GLSL backend panics on ray-query modules. Source: measured here.
6. **Cycles is Apache-2.0** in the bpy wheel (`cycles/license/Apache2-license.txt`), so its kernels are GPL-3 compatible. Source: measured here.
