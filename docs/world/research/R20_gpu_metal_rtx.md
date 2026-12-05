# R20 — GPU acceleration: Apple Metal first, NVIDIA RTX second, from one codebase

Date: 2026-12-05. Scope: `forma-render` GPU path (wgpu 31.0.1, WGSL, software BVH, optional ray query), the planned GPU cloth/rope solver and batched physics, the Blender/Cycles bridge on macOS, and learned generators on Apple silicon.

Tags: **[P]** published fact (URL and date given). **[M]** what I read myself today: wgpu/naga 31.0.1 source in `~/.cargo/registry`, crates.io/PyPI/Blender Open Data APIs queried on 2026-12-05. **[I]** my inference. **[R]** recollection that I did not re-check. Community GitHub repos are marked "community": they are unreviewed, single-machine results.

---

## 0. Ten findings that change the plan

1. **wgpu 31 already exposes hardware ray queries on Apple silicon.** `wgpu-hal-31.0.1/src/metal/adapter.rs` sets `EXPERIMENTAL_RAY_QUERY` when the OS is macOS ≥ 15 and the GPU is Apple6+ (or `supportsRaytracing` + `supportsRaytracingFromRender`) [M]. Metal acceleration structures arrived in v29.0.0 (2026-03-18, PR #8071) [P CHANGELOG]. So the existing `hw-rt` feature should run on the owner's M5 Max without new code. Nobody on our side has executed it.
2. **Under wgpu, Metal shaders compile with fast math on.** `compile_msl_library` sets the language version, `preserveInvariance` and logging, but never sets `mathMode`/`fastMathEnabled` [M]. Apple documents the default as `true`, which permits optimisations that "may violate IEEE 754" [P https://developer.apple.com/documentation/metal/mtlcompileoptions/fastmathenabled]. Expect NaN/Inf checks to be elided and arithmetic to be reassociated. This is the most likely cause of CPU↔GPU disagreement on the Mac.
3. **On Metal, a single storage binding is capped at 4 GiB.** wgpu clamps `max_storage_buffer_binding_size` to `u32::MAX` because naga's bounds checks use `uint` [M]. The Metal `maxBufferLength` is 80.64 GiB on a 128 GB M4/M5 Max (community measurement [P https://ithelp.ithome.com.tw/articles/10403674, 2026-08-18]), but we cannot use that much in one binding.
4. **Cycles on M5 Max is about half an RTX 5090 with OptiX.** Blender Open Data 5.2.0 medians: M5 Max 40-core (Metal) **8,151** (n = 102); RTX 5090 (OptiX) **16,127** (n = 241); RTX 4090 (OptiX) **11,553**; M4 Max 40-core **5,867** [M API query, 2026-12-05].
5. **On a laptop, chassis matters as much as chip.** In the 16-inch MacBook Pro the M5 Max GPU is stable under sustained load. In the 14-inch it loses 7.4 % (High Power) to 25 % (Automatic) [P Notebookcheck, 2026-03-16].
6. **Dimforge dropped both WGSL and Slang for rust-gpu.** Their new crates are `khal` 0.4.1 (2026-11-12) and `nexus3d` 0.7.0 (2026-10-11), MIT OR Apache-2.0, with Metal, WebGPU and CUDA backends [M crates.io; P READMEs]. On an RTX 5080 their CUDA backend is only about 10 % faster than WebGPU [P Q3 report, 2026-10-25].
7. **The main simulators have no Apple GPU path; small Metal-native engines do.** MuJoCo Warp, Newton and NVIDIA Warp run CPU-only on macOS. jax-metal was last released 2024-10-08 [M PyPI]. Community Metal-native engines report 0.3–1.9 M env-steps/s on M4-class chips (§5).
8. **MetalFX now has a ray-tracing denoiser, and Rust can call it.** `MTLFXTemporalDenoisedScaler` is a combined denoiser and upscaler aimed at ~1 spp path tracing [P WWDC26 session 359]. It is bound in `objc2-metal-fx` 0.3.2 [M docs.rs].
9. **OIDN must be ≥ 2.5.0 on M5 Pro/Max.** 2.5.0 "Fixed corrupted output on Apple M5 Pro/Max GPUs using Metal" [P OIDN CHANGELOG].
10. **GitHub's hosted macOS runners cannot test Metal ray tracing.** They expose an "Apple Paravirtual device" that reports only `Mac2`/`Common3`, not Apple6–10 [P pytorch#202529, 2026-10-29]. wgpu's ray-query gate therefore stays off there [I from the source in finding 1].

---

## 1. wgpu on Metal and on RTX (late 2026)

**Versions.** wgpu **31.0.1** (2026-12-05) is the current stable release, and naga is 31.0.1 too. The previous release was 30.0.2 (2026-11-12). Pre-releases exist only for other crates [M crates.io API]. Changes in v31 that matter to us [P CHANGELOG v31.0.0, 2026-12-04]:

- Experimental **ray-tracing pipelines**: `create_ray_tracing_pipeline` and `trace_rays`. These are Vulkan-only in hal [M: `EXPERIMENTAL_RAY_TRACING_PIPELINES` appears only under `vulkan/`].
- **SER** (`wgpu_ray_tracing_invocation_reorder`): SPIR-V/Vulkan only, and `reorderThread` "may be a no-op".
- WGSL needs `enable wgpu_f64;` to use f64.
- `TlasInstance::new` gains `intersection_index` and `flags`.
- AABB (procedural) BLAS geometry (v30).
- A combined Metal limit, `max_buffers_and_acceleration_structures_per_shader_stage` = **29** (v30).
- MSL cooperative-matrix multiply-add (v30).
- Bindless storage buffers on Metal (v30).

**Ray tracing per backend [M source, 31.0.1]:**

| | Vulkan | DX12 | Metal |
|---|---|---|---|
| Ray query | `VK_KHR_acceleration_structure` + `VK_KHR_ray_query` | Tier 1.1 + SM 6.5 | macOS 15+, Apple6+ (M1 and later) |
| RT pipelines | yes (experimental) | no | no |
| SER | yes (extension) | no | no |
| AS update/refit | **no**: "only rebuild is implemented" (wgpu-core logs a warning on `PreferUpdate`) | same | same |
| Limits | — | — | BLAS 2²⁸ primitives, TLAS 2²⁴ instances |

Tracking issue #6762 is still open. The Metal acceleration-structure items were marked done on 2026-02-18 [P https://github.com/gfx-rs/wgpu/issues/6762].

Through wgpu you cannot get these Metal features: curves, motion-blur acceleration structures, intersection-function tables, per-primitive data, refit [I: the hal source has none of them].

**Workarounds where wgpu falls short:**

- **(a) Native Metal through `objc2-metal` 0.3.2.** It is the binding wgpu-hal itself uses, and it includes the `MTL4*` and acceleration-structure APIs [M]. `metal-rs` 0.33 declares itself deprecated in favour of objc2 [P README]. wgpu's `as_hal` and `create_buffer_from_hal` let one device share buffers with hand-written Metal code. This is the right escape hatch for refit, curves and MetalFX [I].
- **(b) MoltenVK.** Ray tracing exists only in PR #2771 (open, WIP, opt-in via `MVK_CONFIG_ENABLE_EXPERIMENTAL_RAY_TRACING=1`). The shipped release, 1.4.2 (2026-07-24), has none [P https://github.com/KhronosGroup/MoltenVK/pull/2771].
- **(c) A custom wgpu-hal extension.** Not worth it while (a) exists [I].

**Limits that bite on Metal [M wgpu-hal 31.0.1]:**

- Storage binding ≤ 4 GiB (u32 clamp).
- **29** buffers per stage (31 minus 2 reserved).
- `max_compute_workgroups_per_dimension` = **65,535**. A 1-D dispatch therefore stops at 65,535 × 256 threads; use 2-D grids.
- Threadgroup memory 32 KiB.
- 1,024 threads per group.
- 2-D textures up to 32,768 on Apple10, 16,384 below that.
- **No f64.** `SHADER_F64` is set only by the Vulkan hal; neither Metal nor DX12 sets it [M].
- **Timestamps:** `TIMESTAMP_QUERY` is supported only at stage boundaries. Apple GPUs do not take timestamps inside passes, so use `timestamp_writes` on the pass descriptor [P CHANGELOG, Metal timestamp note; M].
- **Shader translation:** naga WGSL → MSL runs on every pipeline creation. v31 fixed several MSL bugs, including invalid `textureSampleGrad` for 3-D textures, i64 division guards and a crash on storage-texture arguments [P CHANGELOG].
- **Precision:** fast math is on (finding 2). WGSL itself allows fusion and reassociation "if at least as accurate" (§8).

**Speed of WGSL compute against native code.** Published evidence is thin:

- Nexus: CUDA is about 10 % faster than WebGPU on an RTX 5080, Linux [P Dimforge Q3, 2026-10-25].
- wgpu against hand-written Vulkan: from 1.65× slower (M3) to 20 % faster (A100) [S R12, wgpu discussion #6688].
- wgpu shader runtime checks cost 8–12 % of a ray-query pass on Metal and 3–10 % on Vulkan [S/P R12].
- Matrix-heavy kernels: on an M2 Max, CubeCL's MSL path (SIMD-group matrices) runs a 2048² matmul in 3.6–3.8 ms against 13.5–14.3 ms for its WGSL path, about **3.7×** [P community, https://rustineverything.app/docs/burn/06-cubecl/wgpu-metal].

So: plain WGSL is within about 10–40 % of native for traversal- and physics-style code. Matrix-unit (tensor/SIMD-group) code loses 3–4× unless cooperative-matrix features are used [I]. wgpu 31 exposes `EXPERIMENTAL_COOPERATIVE_MATRIX` on Metal Apple7+/Mac2 [M].

**Unified memory.** wgpu allocates Metal buffers as `StorageModePrivate` unless they are `MAP_READ`/`MAP_WRITE` [M `metal/device.rs`]. Our readback path is therefore a GPU blit into a shared buffer, then a map. On UMA that is a memcpy at memory bandwidth, not a PCIe transfer [I]. There are two zero-copy options:

- (i) `Features::MAPPABLE_PRIMARY_BUFFERS`, which Metal supports [M]: a STORAGE|MAP_READ buffer becomes `Shared`.
- (ii) Import an `MTLBuffer` created with `newBufferWithBytesNoCopy` through `create_buffer_from_hal`.

Mapping stays asynchronous (`map_async` + poll), and a buffer cannot be mapped while the GPU uses it. v31 also makes views block unmapping [P CHANGELOG]. wgpu reports Apple GPUs as `IntegratedGpu` (`has_unified_memory`) [M], which our ranking already accepts.

---

## 2. Apple silicon GPU facts (M5 generation; older chips marked)

| | M5 Max | M4 Max | M3 Max | Source |
|---|---|---|---|---|
| GPU cores | 32 or 40 | 32 / 40 | 30 / 40 | [P Apple newsroom, 2026-03] |
| Memory bandwidth | 460 GB/s (32-core) / **614 GB/s** (40-core) | 410 / 546 [R] | 300 / 400 [R] | [P Apple specs] |
| Max unified memory | 128 GB | 128 GB | 128 GB | [P] |
| GPU working set (128 GB, default) | **107.52 GiB** (`recommendedMaxWorkingSetSize`) | same | same | [P ds4 issue #890, M5 Max; CWK lesson, 2026-09-15] |
| Largest single `MTLBuffer` (128 GB) | 80.6 GiB (M3/M4/M5 Max table) | 80.64 GiB | — | [P same] |
| Ray tracing hardware | yes, "up to 30 % more than M4 Max" (the intro says 35 %) | yes (since M3) | yes | [P Apple] |
| Neural Accelerator in each GPU core | yes, ">4× peak GPU AI compute vs M4 Max" | no | no | [P Apple] |
| Cycles Open Data 5.2.0 (Metal) | **8,151** (n = 102); 32-core 6,497 | 5,867 | 4,555 | [M API] |

- **Cycles, M5 Max against NVIDIA (5.2.0)** [M]: 0.51× RTX 5090 OptiX (16,127), 0.71× RTX 4090 (11,553), 1.0× RTX 5090 Laptop (8,161). M5 Max is 1.39× M4 Max and 1.79× M3 Max. Across 5.0 → 5.2 the M5 Max went 7,136 → 8,151, so newer Blender versions are tuning for it [M].
- **Measured ray rates.**
  - About **3.5 Grays/s** primary (coherent) rays on an M5 Max: 2.1 M triangles, 8.3 M rays in 2.33 ms. The BLAS build took 43.7 ms. Run through the experimental MoltenVK ray-query path [P community, forum.derivative.ca, 2026-10-26].
  - Base M5 (10-core), 48 k triangles, 49 k rays: hardware 0.47 ms against software BVH 1.0 ms (**2.1×**) [P Raycore.jl docs, 2026-12-04]. The frame is tiny, so this is overhead-bound.
  - M3 hardware RT is about 2× M2 [S R8, nelari.us].
- **MetalRT feature set** [P WWDC21–23 sessions, https://developer.apple.com/videos/play/wwdc2023/10128]:
  - instancing, including multi-level instancing on newer families [R];
  - primitive and instance motion blur (2021);
  - curves (Bezier, Catmull-Rom, B-spline, linear; 2023);
  - per-primitive data;
  - custom intersection functions and function tables.
  - Intersection-function buffers exist on the Metal 4 path [P MoltenVK PR #2771 text]. I did not read the Metal 4 reference directly.
- **Metal 4 / MetalFX.**
  - Spatial and temporal upscalers.
  - Frame interpolation (WWDC25).
  - **Denoised upscaler** (WWDC25/26): inputs are diffuse albedo, depth, dejittered motion vectors, a transparency overlay, a denoise-strength mask and a reactive mask. It is shown driving real-time path tracing at about 1 spp. TensorOps use the M5 Neural Accelerators [P WWDC26 session 359].
  - From Rust: `objc2-metal-fx` 0.3.2 binds `MTLFXTemporalDenoisedScaler` and `MTLFXFrameInterpolator` [M docs.rs]. It needs `MTLTexture`s, which wgpu-hal can hand over [I].
  - The denoiser is temporal and tuned for real time. It suits our preview tier, not unbiased final frames; OIDN stays for those [I].
- **Thermals** [P Notebookcheck]:
  - 16-inch M5 Max: GPU sustained-stable. Combined CPU+GPU stress peaks at 114 W and settles at **70 W**. The battery drains 12 %/h at full load even on the 140 W adapter.
  - 14-inch: the GPU spikes to 72 W, then settles at 55 → 44 W. The Steel Nomad stress test holds 92.6 % (High Power) / 75 % (Automatic).
  - Steel Nomad: 16-inch 4,392 against RTX 5090 Laptop 4,959.
  - Odd data point: Blender 3.3 Classroom on Metal took 23.3 s on the M5 Max against 17.8 s on the M4 Max, probably an old-Blender tuning artefact [I].

---

## 3. Reaching NVIDIA hardware

**How much hardware RT buys inside one renderer.** Cycles OptiX against Cycles CUDA on the same GPU (Open Data medians) [M API]:

- RTX 4090: 11,291 against 7,989 in 4.0.0 (**1.41×**); 11,285 against 7,464 in 4.1.0 (1.51×).
- RTX 3090: 5,522 against 3,725 (1.48×).
- The CUDA samples are small (n = 1–5).

So most of OptiX's lead is RT cores and SER, not CUDA as a language [I].

**Vulkan RT against OptiX.** No consistent gap in the vendor API's favour:

- ChameleonRT, the same path tracer on each API, Sponza: Vulkan 1.66 ms, DXR 2.73 ms, OptiX 8.04 ms per frame [P NVIDIA forum, 2023-07-20].
- A Julia renderer on Vulkan HW RT beat pbrt-v4 OptiX on all five scenes, 1.2–3.0× on an RTX 4000 Ada [P community, SimonDanisch/RayDemo].
- An inline ray query in compute beat RT pipelines on a simple Cornell box; SER helped only once there was enough per-hit work (NEE) [P blog, 2026-06-25].

**What OptiX gives that Vulkan RT does not:**

- the OptiX AI denoiser (OIDN on CUDA is the portable substitute);
- built-in curve primitives, including linear swept spheres;
- motion-blur acceleration structures;
- cluster/opacity-micromap extensions earlier than Vulkan;
- mature SER;
- OSL on GPU in Cycles (OptiX-only [P Blender 5.3 manual]).

Vulkan already has SER, and wgpu 31 exposes it on Vulkan [P].

**Is a direct CUDA backend worth it?**

- **(a) Rendering: no.** Wgpu Vulkan/DX12 ray query reaches the same RT cores. The remaining gaps are SER (present in wgpu Vulkan) and refit (missing everywhere in wgpu) [I, high confidence].
- **(b) Batched physics: not at first.** Nexus measured CUDA at only +10 % over WebGPU [P]. Revisit if profiling shows we need warp intrinsics that wgpu subgroups lack [I].
- **(c) Learned models: yes, but through PyTorch/CUDA in a sidecar, not our own kernels.** The generators are CUDA-first (§7) [I].

**Rust CUDA options:**

- `cudarc` 0.19.10 (2026-09-24): host-side driver/NVRTC bindings, actively released, used by candle [M crates.io; R for candle].
- `cust` 0.3.2: last release 2022; Rust-CUDA lives on git only [M].
- NVIDIA **CUDA Rust**, announced 2026-09-08:
  - `cuda-oxide`, a rustc backend to PTX: v0.5.0 (2026-12-01), "early alpha", not on crates.io;
  - `cutile-rs`, a tile model, further along.
  [P https://developer.nvidia.com/blog/introducing-cuda-rust-two-tracks-for-writing-gpu-kernels/; P release notes].
- CubeCL 0.11.4 (0.12-pre): its CUDA runtime is LLVM → PTX, and it is the production backend of Burn [P README].

---

## 4. One codebase, several GPUs: how to author kernels

| Option | Targets (status) | f64 | Autodiff | CPU run of the same code | Fit for us |
|---|---|---|---|---|---|
| **WGSL via naga** (current) | SPIR-V, MSL, HLSL, GLSL: production in wgpu | Vulkan only (`enable wgpu_f64`) | no | no (a separate Rust port) | Renderer: keep. Physics: workable but verbose, no modules or generics [P Dimforge 2025 review] |
| **Slang** | D3D12 and Vulkan supported; **Metal experimental**; **WGSL experimental, "work in progress"**; CUDA supported (compute); OptiX experimental [P Slang README] | yes where the target has it | yes, forward and backward | experimental CPU target | No: our two priority targets are experimental, and it brings a C++ compiler. Dimforge abandoned it [P] |
| **rust-gpu** (`spirv-std` 0.11.0, 2026-10-13) | SPIR-V → wgpu (Vulkan native; Metal/DX12 via naga `spv-in`); CUDA via khal + rust-cuda / cuda-oxide | target-dependent | no | **yes**: the same `no_std` crate compiles for the host | Strongest candidate for physics/cloth. Needs `cargo-gpu` and a pinned nightly for the shader crate only. Dimforge's choice [P] |
| **CubeCL** 0.11.4 | CUDA, HIP, **native Metal (MSL)**, Vulkan (SPIR-V), WGSL, CPU (LLVM) [P README] | CUDA/CPU yes [R]; Metal no | no | yes (CPU runtime) | Good for tensor work via Burn. JIT plus a restricted Rust subset; Dimforge hit "very difficult-to-navigate limitations" [P] |
| **Burn** 0.22.1 | on CubeCL | — | yes (tensor) | yes | Only for learned components |

**Dimforge's GPU physics, current state [P READMEs, blogs, 2026-01-09 and 2026-10-25]:**

- wgmath/wgrapier/wgsparkl (WGSL, crates 0.2.x, last released 2024-11) → Slang (`slang-hal` 0.4.0, 2026-03-04, "too much work to maintain") → **rust-gpu** with `khal` (WebGPU, CUDA, CPU from one source) and `nexus` ("rapier on the GPU"; rigid bodies with Soft-TGS, plus MPM).
- Licence MIT OR Apache-2.0.
- Throughput: about **505 k rigid bodies in real time, ~14 ms/frame, RTX 5080**.
- Determinism: same machine only, about −10 % cost.
- AVBD: still planned.
- No published Metal numbers.

**Recommendation for keeping CPU and GPU in agreement [I]:**

1. **One `no_std` "kernel-core" crate** holds per-element maths (constraint projection, contact Jacobians, BSDF evaluation, RNG). It is generic over a `Real` trait. The CPU reference instantiates it at **f64**. A CPU **f32 shadow** instantiates the same code, and so does the rust-gpu shader crate.
   - The f32 shadow separates *algorithm* error (f64 against f32 on the CPU) from *device* error (CPU f32 against GPU f32).
   - If the rust-gpu spike fails, keep the crate as the spec and hand-port to WGSL, with golden-vector tests per function.
2. **Integer-only code stays bit-exact** (RNG, hashing, Sobol/Owen scrambling, BVH index layout), as `forma-render` does today. Floating-point outputs get tolerance budgets, never bit-equality (§8).
3. **Layout parity is enforced in code:** `bytemuck` structs plus `naga` reflection tests that compare struct offsets.

---

## 5. GPU physics that runs on Metal

**Status of the established engines on Apple GPUs:**

| Engine | Apple GPU? | Evidence |
|---|---|---|
| MuJoCo Warp 4.1.0 | **no**: "requires an NVIDIA GPU"; CPU only for debugging | [P README] |
| NVIDIA Warp 1.20.0 | **no**: macOS wheels "support CPU execution but not Metal" | [P README] |
| Newton 1.0+ | **no**: macOS CPU only | [P README] |
| MJX (JAX) | **no in practice**: jax-metal 0.1.1 (2024-10-08) fails on `mhlo.reduce`; community M4 Max runs used the JAX CPU backend (humanoid ×128: 115 k steps/s) | [M PyPI; P robomotic/sim-benchmarks] |
| Brax | via MJX: same | [I] |
| Genesis 1.5.0 | **yes (claimed)**: the Quadrants compiler (Taichi fork) lowers to "Apple Metal"; `gs.metal` backend | [P README]; no published M-series throughput found |
| Community Metal-native engines | **yes** | see below |

**Community Metal throughput, all on M4/M3 chips (none on M5):**

- **Brazen**, 30 Nov 2026, M4 Max 32-core GPU; follows MuJoCo 4.0.1 collision and Newton solver paths:
  - peg-in-hole 1.86 M env-steps/s at 16,384 envs (4.0× MuJoCo C on 14 cores);
  - Go2 trotting 0.98 M.
  - Needs thousands of environments to beat the CPU.
  [P https://github.com/sunderlabs-ug/brazen]
- **MuJoCo-MLX-Cpp**, M4 Max 40-core: humanoid stepping 331 k steps/s at 8,192 envs [P].
- **Zeno**, Zig + Metal, M4 Pro 16-core: humanoid 0.34 M; Ant 1.44 M at 1,024 envs, 5.24 M at 16,384 [P].
- **metalwarp**, Warp fork with a Metal device, M3 Max: Unitree G1 55–60 k env-steps/s at 4,096 envs. With one environment, Metal is 7.5× *slower* than CPU (15 ms against 2 ms per step) [P].

**NVIDIA reference points:**

- MJX humanoid 950 k SPS on an A100 [P].
- MJX-Warp humanoid 3.35 M (GPU unstated) [R10].
- Isaac Lab G1 94 k on an RTX 4090 [R10].

**What a wgpu batched articulated + contact solver would reach [I].** Batched articulated dynamics with contact is latency- and bandwidth-bound: small dense solves per environment, gathers and scatters. Scale by memory bandwidth and the Cycles index:

- M5 Max 614 GB/s; RTX 4090 1,008 GB/s; RTX 5090 1,792 GB/s [R for NVIDIA bandwidths].
- Cycles index: 5090/M5 Max = 1.98×.

Brazen reaches 1–1.9 M env-steps/s for manipulation-class models on an M4 Max 32-core. M5 Max 40-core has about 1.3–1.5× the GPU [I from the Open Data ratio 8,151 / 4,873 for 40-core M5 Max against 32-core M4 Max], so a mature f32 solver could reach about **1.5–2.5 M env-steps/s** on simple manipulation and **0.3–0.6 M** on humanoids.

Our first version, in WGSL with general-purpose contact, should plan for **0.2–0.5 M** humanoid-class on the M5 Max, and **2–3×** that on an RTX 5090.

**f32 consequences and mitigations [I, standard practice]:**

- Position quantisation: about 1e-7 relative, so 0.1 µm at 1 m. Fine for robots; poor for 1e-9 rad gear-phase gates.
- Long sums drift.
- Contact complementarity residuals floor at about 1e-6.

Mitigations:

- **CPU f64 referee** on sampled environments.
- **Compensated (Kahan/Neumaier) sums** in reductions.
- **Local coordinates per environment and body**: positions relative to the environment origin. Use double-f32 ("df64") only where needed.
- **Per-step residual checks** (constraint violation, energy) with automatic re-run on the CPU.
- **Mixed precision**: assemble in f32, refine the final iteration on the CPU in f64 for "accuracy mode".
- The S3 gate (1e-10 m loops, 1e-9 rad gear phase) stays **CPU-only by design**.

**Cloth and soft-body methods that port to compute shaders:**

- **VBD** (SIGGRAPH 2024, CUDA, RTX 4090) [P https://arxiv.org/html/2403.06321v4]:
  - 230 k vertices / 700 k tetrahedra, 120 iterations: 15 ms/step. That is about 1.8 × 10⁹ vertex-iterations/s [I from the paper's table].
  - 15 k vertices, 100 iterations: 3.3 ms.
  - Vertex colouring needs 3 colours for a cloth grid and 8 for tet meshes, against 76 for element colouring (PBD style).
  - Block Jacobi iterates 20 % faster but converges worse.
  - On the 230 k scene, XPBD was about 10× slower at equal settings (0.32 against 0.031 s/frame).
- **AVBD** (SIGGRAPH 2025, RTX 4090) [P https://www.cemyuksel.com/research/papers/Augmented_VBD-SIGGRAPH25.pdf]:
  - 110 k bodies in 3.5 ms (9.8 ms with collision);
  - 510 k bodies in 10.3 ms, against XPBD 524.7 ms;
  - 35 k bodies + 72 k joints + a 10 k-vertex cloth: 16 ms.
  - Colouring is incremental and greedy, run in parallel Jacobi style, with double-buffered fallback.
  - A WebGPU port exists [P three-avbd.vercel.app]. Its per-machine numbers were not readable.
- **Projective dynamics** needs a global solve. On GPU that means Jacobi or Chebyshev iterations, which fit compute shaders [R].

**Recommendation:** use **VBD/AVBD with vertex colouring** for cloth and rope. It is Gauss-Seidel quality and has unified hard constraints (AVBD), which suits our rope-to-rigid coupling. Keep Jacobi as a fallback mode that is deterministic regardless of colouring [I].

---

## 6. Blender/Cycles on Metal

- **Hardware and OS** [P Blender 5.3 manual, 2026-12-05]: Apple silicon, macOS 13+ "to support all features". GPU ray tracing and denoising are available.
- **Limitations** [P same manual]:
  - path guiding is CPU-only on every GPU backend;
  - OSL on GPU is OptiX-only;
  - DLSS Ray Reconstruction is a viewport denoiser for CUDA/OptiX only.
- **MetalRT.** The preference `metalrt` is `'AUTO'|'ON'|'OFF'`, default `'AUTO'` [M Cycles `properties.py`]. Under AUTO it is on for M3 and newer since Blender 4.0 (PR #114296, 2023-10-31). It was later restricted to Apple GPUs M3+ (PR #120299) [P].
- **`kernel_optimization_level`** is `'OFF'|'INTERSECT'|'FULL'`, default `'FULL'`. Specialised kernels compile in the background ("tens of seconds") [M].
- **First-use Metal kernel compile:** 20 s in 4.5 and 210 s in 5.0 on an M4 Pro, cached per version [P R12, Blender issue #150119].
- **What our `devices.py` should do on macOS headless [I, from code + properties]:**
  - Set `prefs.compute_device_type = 'METAL'`, call `refresh_devices()` and `get_devices_for_type('METAL')`, then enable the GPU entry. `devices.py` already does all of this.
  - Also record the current `metalrt` and `kernel_optimization_level` in the report.
  - Set `metalrt='AUTO'` explicitly and `scene.cycles.device='GPU'`, and set `denoising_use_gpu` (4.1+).
  - Consider `kernel_optimization_level='INTERSECT'` for short agent renders, to avoid background recompiles.
  - Keep the tiny timed probe render; it also absorbs the first compile.
- **Speed:** 0.51× RTX 5090 OptiX and 0.71× RTX 4090 (§2).
- **OIDN on Apple GPU:** a Metal device since OIDN 2.2 (macOS 13+). **M5 Pro/Max output was corrupted before 2.5.0** [P OIDN CHANGELOG]. Our `oidn` feature can link Blender's bundled OIDN, so the doctor must check that version ≥ 2.5.0 before using the GPU device. I could not verify which OIDN Blender 5.2/5.3 bundles.
- **bpy as a Python module:**
  - `bpy` 5.3.0 on PyPI (2026-11-10): wheel `macosx_13_0_arm64`, **Python 3.13 only**.
  - 5.2.x LTS (latest 5.2.5, 2026-11-24): `macosx_11_0_arm64` wheels [M PyPI].

---

## 7. Learned components on Apple silicon (brief)

| R15 model | Apple path | Speed reported | Source |
|---|---|---|---|
| TRELLIS.2-4B | Community MPS ports replace flash_attn, flex_gemm, nvdiffrast, cumesh | M5 32 GB: about 2.4 min warm (512 pipeline), about 8 min (1024). Native Metal port on an M5 Pro: 21–43 s per image (512, "fast" mode). H100: 3 s / 17 s (R15) | [P community: trellis-silicon 2026-11-06; trellis2-metal] |
| Hunyuan3D-2.1 | MPS and MLX ports | M4 Pro: shape 5.7 min, texture 8.5 min at 256 px (MPS). M4 Max: Paint-2.0 MLX 63–114 s against MPS 222–302 s | [P community: hunyuan3d-2.1-mac-rocm; hunyuan3d-mlx] |
| TripoSR / SF3D / TripoSG | PyTorch MPS feasible [R]; SF3D listed as Mac-capable [P image-to-3dlab] | not measured | — |
| TripoSF VAE, AniGen, VoxHammer-class editors | sparse CUDA ops | **need CUDA** | R15 [R] |

- **Rule of thumb [I]:** on the M5 Max, expect about 5–20× an H100's time per asset through community ports. MLX beats MPS by 2–5× where a port exists.
- **Fragility:** torch 2.15 MPS refused the GitHub paravirtual GPU [P pytorch#202529], and ports pin upstream commits. Treat learned models as an **optional sidecar** (PyTorch/MLX process) with a CUDA cloud fallback, not as engine code.

---

## 8. Testing and CI without the hardware

**Hosted runners:**

- **macOS arm64** (`macos-15`/`macos-26`, 3 M1 cores, 7 GB): Metal comes up as an "Apple Paravirtual device" that supports `Mac2`/`Common3` only [P pytorch#202529; kornia#6390; argon-chat/wgpu CI]. That means compute runs, **ray query is off** (wgpu requires Apple6+), and there is no Apple10 behaviour. It also has its own bugs, such as 16-bit vertex offsets on macOS 15 VMs [P WineMetalGL notes].
- **NVIDIA:** GitHub's only GPU runner is a **Tesla T4** (Turing, has RT cores), 4 vCPU, $0.052/min on Linux. It needs a Team or Enterprise plan [P https://docs.github.com/en/billing/reference/actions-runner-pricing, checked 2026-11].
- **Software adapters:**
  - lavapipe (Mesa ≥ 24.1) exposes `VK_KHR_ray_query` [S R8]. Install `mesa-vulkan-drivers` here to exercise `hw-rt` on CPU. This is the cheapest next step.
  - WARP on Windows runners.
  - llvmpipe GL, which we already use.

**Shader validation without a Mac:**

- naga's MSL output is already generated in `tests/naga.rs`.
- Apple's **Metal Developer Tools for Windows** include `metal.exe`/`metallib.exe`, which compile MSL to `.metallib` [P https://developer.apple.com/metal/tools/; community use of v6.2]. A Windows runner can therefore compile naga's MSL with Apple's real front end.
- On the Mac: `MTL_SHADER_VALIDATION=1` and `MTL_DEBUG_LAYER=1` [R].

**Cross-vendor float differences** [P WGSL spec §15.7, https://www.w3.org/TR/WGSL/, read 2026-12-05]:

- `+ − ×` are correctly rounded.
- `/` is within **2.5 ULP**; `inverseSqrt` within 2 ULP; `sqrt` "inherited from 1/inverseSqrt".
- `exp`/`exp2` are within 3 + 2|x| ULP.
- `sin`/`cos` have an absolute error of 2⁻¹¹ on [−π, π]; `atan` is within **4,096 ULP**.
- `fma` is "inherited from x*y+z", so it is not guaranteed fused.
- Implementations "may reassociate" and "may fuse" operations, and subnormals "may be flushed".
- Metal adds fast math (finding 2).
- Rust on the CPU never contracts implicitly [R].

Two consequences [I]:

- **Bit-exact CPU↔GPU agreement is achievable only for integer code.**
- Write transcendental-free RNG and sampling: Owen/Sobol with integer hashing, and our own polynomial `atan2` where it matters.

**Option to make Metal stricter.** wgpu 31 accepts precompiled **metallib** passthrough (`ShaderModuleDescriptorPassthrough.metallib`) [M wgpu-types]. A build step on the Mac can compile naga's MSL with fast math off (`xcrun metal -fno-fast-math` [R flag name]) and load that instead. Measure the speed cost before adopting it.

**One-time on-device acceptance kit** (extends `bench/world/gpu/gpu_check.sh`) [I]:

1. Run `forma-render info` and record:
   - adapter, backend, driver, macOS version;
   - `EXPERIMENTAL_RAY_QUERY`, `MAPPABLE_PRIMARY_BUFFERS`, `SUBGROUP`, `EXPERIMENTAL_COOPERATIVE_MATRIX`;
   - limits: binding, buffer, per-stage buffers, workgroups;
   - `recommendedMaxWorkingSetSize` and `maxBufferLength` (via a tiny Swift snippet);
   - power source and Low Power Mode.
2. Run T-G1, T-G3 (hw-rt against software), T-G5 and T-G6 on the real adapter, then the NaN/Inf probe kernel for fast-math effects.
3. Timing, each with GPU timestamps on pass boundaries and wall clock:
   - Mrays/s for software and hw-rt on Cornell, a 1 M-triangle scene and a 10 M-triangle scene (10 M exercises the 4 GiB binding limit);
   - BLAS/TLAS build time;
   - first pipeline compile.
4. A 10-minute sustained render loop that logs throughput per minute (throttling) and GPU power from `powermetrics` (needs sudo; optional).
5. Blender: list Metal devices, read `metalrt`, time the first compile against a cached render, and render one Open Data scene for a normalised score.
6. OIDN: version and device; denoise a 1080p frame on CPU and on the Metal device.
7. Emit one JSON file and attach it to the next plan revision.

---

## 9. Markers

| Capability | Best published number (holder, source/date, hardware) | (a) M5 Max via Metal | (b) RTX 5090 via Vulkan/DX12 | (c) CPU (4-core build box / M5 Max CPU) |
|---|---|---|---|---|
| Cycles Open Data index | 16,127 (RTX 5090 OptiX, Open Data 5.2.0, 2026-12-05); M5 Max 8,151 | use as normaliser | use as normaliser | M5 Max CPU 605 (R12) |
| Path-tracing rays/s, software BVH (diffuse, ~1 M triangles) | ~5 Grays/s (tinybvh, RTX 5080 laptop, R12); WebGPU M5 base ~120 Mrays/s (pmndrs, R8) | **≥ 0.4 Grays/s** [I] | ≥ 1.5 Grays/s [I] | 3–4.5 Mrays/s per core (ours, R12) |
| Path-tracing rays/s, hardware | ~3.5 Grays/s primary rays on M5 Max (MoltenVK WIP, 2026-10-26); ~10 G simple rays on a 4090 [S] | **≥ 1 Grays/s incoherent** [I] | ≥ 3 Grays/s [I] | — |
| HW against SW traversal on the same GPU | 2.1× (M5, Raycore 2026-12); OptiX/CUDA 1.41–1.51× (Cycles 4.0–4.1) | ≥ 2× | ≥ 2× | — |
| Time to equal quality against Cycles, same GPU | Cycles Metal/OptiX | parity v1 | parity v1 | ±25 % of Cycles CPU (measured, R8) |
| Denoise, 1080p | OIDN 2.5.1 GPU 8.6 ms (RTX PRO 4500, R12); MetalFX denoiser (real time, no published ms) | ≤ 30 ms OIDN Metal [I] | ≤ 10 ms | 354 ms (i9-13900K, R12) |
| Batched rigid/articulated with contact | 1.86 M env-steps/s (Brazen, M4 Max 32c, 2026-11-30); MJX-Warp humanoid 3.35 M (NVIDIA) | **0.2–0.5 M humanoid-class** v1 | 0.5–1.5 M | MuJoCo 75 k humanoid on 4 threads (R18, measured) |
| Large rigid piles | 505 k bodies at 14 ms (Nexus, RTX 5080); AVBD 510 k in 10.3 ms (4090) | 100 k bodies ≤ 16 ms [I] | 300 k ≤ 16 ms [I] | — |
| Cloth (VBD-class) | ~1.8 × 10⁹ vertex-iterations/s (VBD, 4090, 2024) | **100 k vertices, 80 iterations/frame ≤ 16 ms** (≈ 0.5 × 10⁹/s) [I] | ≥ 1.5 × 10⁹/s | 20 k vertices interactive (soft.md target) |
| Image → 3D (TRELLIS.2, 512) | 3 s (H100, R15) | about 30–150 s (community ports) | about 10–20 s (4090-class est., R15) | not practical |

---

## 10. Recommendations (ranked)

1. **Measure before building: run the acceptance kit on the M5 Max first** (confidence high).
   - It costs a day, and every later item depends on its answers.
   - Results that would change the plan:
     - hw-rt fails or is slower than software → open the native Metal path early;
     - T-G1 fails only on Metal → fast math; adopt metallib passthrough;
     - < 0.2 Grays/s software → look at the megakernel against wavefront split before anything else;
     - throttling > 15 % in 10 min → budget sustained numbers, not peak;
     - Blender first-compile > 60 s → pre-warm in `doctor`.
2. **Kernel authoring** (medium-high for (a), medium for (b) and (c)).
   - (a) The renderer stays **WGSL via wgpu/naga**.
   - (b) New physics/cloth kernels start with a **one-week rust-gpu spike** against hand WGSL, on the shared `no_std` kernel-core crate, measured on Metal and lavapipe. Adopt rust-gpu if it builds on macOS without friction and its MSL is within 15 % of the WGSL version.
   - (c) **Do not adopt Slang**: Metal and WGSL are experimental targets, plus a C++ toolchain.
   - (d) Use **CubeCL/Burn only for tensor work**.
3. **Hardware RT on Metal: use wgpu 31's ray query as is** (high).
   - Add TLAS instancing next: one BLAS per unique mesh, `TlasInstance` transforms. wgpu supports this; refit does not exist, so rebuild deforming BLASes and keep static BLASes resident.
   - Add a **native `objc2-metal` side path** via `as_hal` only for things wgpu lacks and we measurably need: BLAS refit for skinned characters, curves for hair and rope, and the MetalFX denoised upscaler for the preview tier (medium).
   - **Do not** wait for MoltenVK.
4. **Direct CUDA/OptiX: not now** (high for rendering, medium for physics).
   - Revisit only if (i) RTX profiling shows wgpu Vulkan more than 1.5× behind Cycles OptiX at equal spp, or (ii) batched physics needs warp-level primitives that wgpu subgroups lack.
   - If needed: `cudarc` for host code, kernels via khal/cuda-oxide.
   - Learned models use CUDA through a PyTorch sidecar.
5. **Precision policy** (high).
   - The CPU f64 reference stays truth, and GPU runs f32.
   - Integer paths must be bit-exact.
   - Float paths need stated tolerances:
     - renderer: PSNR ≥ 80 dB and ≤ 0.1 % of pixels over 1e-3 (already in place);
     - physics: per-step constraint residual, energy drift, and divergence horizon against an f32 CPU shadow.
   - Use compensated reductions, environment-local coordinates and residual-triggered CPU re-runs.
   - Gates at 1e-9–1e-12 remain CPU-only.
6. **Order of GPU work** (medium-high):
   1. acceptance kit;
   2. renderer correctness on Metal (fast-math probe), then speed;
   3. hw-rt plus dense instancing/TLAS, with chunked bindings under 4 GiB;
   4. a Metal Blender device-report upgrade (`metalrt`, kernel level, OIDN ≥ 2.5.0);
   5. VBD/AVBD cloth and rope, GPU-first, with a Jacobi fallback;
   6. batched articulated physics (S11) after the CPU S5 contact gate;
   7. MetalFX preview denoiser;
   8. learned models as a sidecar.
7. **What not to build** (high):
   - our own CUDA renderer;
   - a Slang toolchain;
   - a MoltenVK route;
   - f64 emulation on GPU across the board;
   - a fight with MuJoCo Warp or Isaac Lab on raw NVIDIA throughput (export MJCF instead; R10);
   - Metal 4 TensorOps kernels before a learned component actually needs them.

---

## 11. What I could not verify

- Any execution of our kernels on real Metal, Vulkan or DX12, including the `hw-rt` path. Everything above about our code is static reading.
- M5 Max FP32 TFLOPS. Apple does not publish it.
- Direct M5 Max Metal ray-tracing rays/s for incoherent path tracing. Only the community MoltenVK primary-ray figure exists.
- Whether `BlasAabbGeometry` and TLAS instance flags work on wgpu's Metal backend. The changelog does not say per backend.
- The exact Metal compiler flag for disabling fast math (`-fno-fast-math` against `-fmetal-math-mode=safe`), and how much speed it costs.
- The OIDN version bundled with Blender 5.2/5.3, and whether Cycles on M5 hit the pre-2.5.0 corruption.
- Genesis/Quadrants throughput on Metal, and Nexus on Metal. Neither is published.
- The three-avbd WebGPU per-machine numbers. The page tables did not render.
- M4 Max and M3 Max bandwidth figures in the §2 table, and RTX 4090/5090 bandwidths. These are from memory.
- Metal API/shader-validation environment variable names.
- MetalRT multi-level instancing and the specifics of the Metal 4 acceleration-structure API. I did not read Apple's Metal 4 reference directly.
- Community numbers (Brazen, MuJoCo-MLX, Zeno, metalwarp, trellis ports, MoltenVK PR tests) are single-machine and self-reported.
