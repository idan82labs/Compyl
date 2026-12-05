# R12 — Rendering speed and quality: markers, numbers to beat, and how to get "much faster than Blender"

Date: 2026-12-05. This is web research only. Nothing was built or run, because the host was at load average 15.8 on 4 cores.

It builds on R8 (`/home/user/forma-world/docs/world/research/R8_renderer.md`) and the `forma-render` README, and does not repeat them. R8 numbers are cited as "R8 [M]".

**Evidence legend**
- **[V]**: primary source seen today, at the URL given.
- **[S]**: secondary source (aggregator, forum, vendor blog).
- **[?]**: unverified or recalled.
- **[E]**: my estimate or inference.
- **[M]**: measured in R8 or the README on the shared 4-vCPU host.

---

## 0. Headline

**Where we stand.** On the CPU we are at per-sample parity with Cycles. At equal noise we are anywhere from parity to 2× slower (R8 [M]). Cycles is not a naive baseline:
- On the CPU it already uses Embree, a wide-BVH SIMD traversal, by default since 2.90. Cycles' own BVH8 was within ±5 % of Embree on static scenes: https://developer.blender.org/docs/release_notes/2.90/cycles/ [V].
- It has Owen-scrambled Sobol with blue-noise dithering (the default since 4.2), a light tree (since 3.5), adaptive sampling, OIDN on CPU and GPU, path guiding (CPU only), persistent data, and an OptiX wavefront GPU path.

**Consequence.** "Much faster than Blender" cannot come from ray traversal alone; that buys at most parity plus 1.3–2×. It has to come from three places:
1. **Structural overheads** that Blender pays on every agent call: process start, Python scene building, per-frame resync, first-use kernel compilation, and EEVEE's need for a GPU context. Here 10–100× is realistic for small, frequent frames.
2. **Variance-reduction techniques that Cycles does not have**: ReSTIR DI/GI/PT, reuse of samples across animation frames, path guiding on the GPU, and radiance caching. These are worth 2–10× at equal quality in the scenes where they apply.
3. **Products Blender does not offer**: label passes (ID, depth, normal) at primary-ray cost, and a batch mode for many small frames.

---

## 1. Baseline numbers

### 1.1 Blender Open Data (Cycles; score = estimated samples/min summed over monster, junkshop and classroom)

| Device (backend) | Median score | Version / n | Evidence |
|---|---|---|---|
| RTX 5090 (OptiX) | 16,171 | 5.0–5.2, n = 485 | [S] https://geturna.com/en/blender-benchmarks |
| RTX 4090 (OptiX) | 11,534 | 5.x, n = 270 | [S] same |
| RTX 5080 (OptiX) | 9,164 (4.5: 9,138, n = 1,431) | 5.x | [S] same; https://lessworklab.com/gpu-ladder/ |
| Apple M5 Max 40-core GPU (Metal) | 8,107 | 5.x, n = 211 | [S] geturna |
| RTX 5070 Ti / 5070 | 7,705 / 5,879 | 5.x | [S] geturna |
| RTX 4060 / RTX 5060 | 3,048 / 3,681 | 5.x | [S] geturna |
| RX 9070 XT (HIP) | 3,443 (4.5: 3,279, n = 676) | 5.x | [S] geturna, lessworklab |
| Arc B580 (oneAPI) | 2,373 | 5.2 | [S] https://benchmarkextreme.com/benchmarks/blender/ |
| Threadripper 9980X 64C (CPU) | 2,029; per scene monster 900 / junkshop 639 / classroom 474 | 4.5 | [S] https://lessworklab.com/cpu-ladder/; https://ascii.jp/elem/000/004/315/4315636/3/ |
| Ryzen 9 9950X 16C (CPU) | 625 (4.5, n = 624); 672 in 5.3 | 4.5 / 5.3 | [S] lessworklab; https://zarpabuild.com/en/benchmarks |
| Core Ultra 9 285K (CPU) | 562 | 4.5 | [S] lessworklab |
| Apple M5 Max (CPU) | 605 | 4.5 (n = 5) | [S] lessworklab |
| Ryzen 7 7800X3D (CPU) | 264–318 | 4.5 / 5.3 | [S] |

Per-scene data for GPUs in Blender 4.5:
- RTX 5080: monster ≈ 4,480–4,634 and junkshop ≈ 2,416–2,460 samples/min.
- RX 9070 XT: 1,746 and 910.
- Source: [S] https://www.hwcooling.net/wp-content/uploads/2025/11/sapphire-nitro-radeon-rx-9070-xt-oc-11348-01-20g-test-recenze-review-blender-450-monster-v1.html

**Derived ratios [E]:**
- A mid GPU (RTX 4060/5060) runs Cycles about **5×** faster than a 16-core desktop CPU. An RTX 5090 runs it about **26×** faster.
- Per core, a 9950X delivers about 39 samples/min/core.
- The AMD gap is large: an RX 9070 XT (HIP) scores about 0.37× an RTX 5080 (OptiX). A Vulkan-portable renderer that is good on AMD therefore has headroom against Cycles' HIP path specifically.

Open Data cannot be fetched by scripts here: opendata.blender.org returned 403. The numbers above come through aggregators, which is why they are [S].

### 1.2 Cycles overheads that an agent actually waits for

| Overhead | Value | Evidence |
|---|---|---|
| BlenderProc process start | "1–3 seconds"; the maintainers recommend ≤ 100 images per session ("blender is a state machine… might crash") | [V] https://github.com/DLR-RM/BlenderProc/issues/637 |
| GPU device enumeration at init | 28 s on one Linux laptop (`get_devices_for_type` loop) | [V] https://github.com/DLR-RM/BlenderProc/issues/192 |
| First-use GPU kernel compile, Metal | M4 Pro: **20 s (4.5) → 210 s (5.0)**; cached after the first run per version | [V] https://projects.blender.org/blender/blender/issues/150119 |
| First-use kernel compile, OptiX with AO/Bevel nodes | "a few minutes", per Blender version | [V] https://projects.blender.org/blender/blender/issues/102162 |
| First-use kernel compile, oneAPI (early) | "for example 15 minutes" | [S] https://projects.blender.org/blender/blender/issues/120800 |
| Scene initialisation on GPU (5.2 / 5.3 splash scene, M1) | about 60 s including kernel compile | [V] https://projects.blender.org/blender/blender/issues/161921 |
| Per-frame resync in animation | Junk Shop 20 s → 7 s per frame with Persistent Data. One user: 60 s sync vs 10 s render; Persistent Data does not stop object re-sync. | [S] https://www.cgchannel.com/2021/06/discover-5-key-new-features-from-blender-2-93-lts/; https://blender.stackexchange.com/questions/299189 |
| Per-frame BVH rebuild for data generation | "mostly slowed by rebuilding a spatial tree of the scene for every frame" (BlenderProc paper) | [V] https://arxiv.org/pdf/1911.01911v1.pdf |
| Cycles scene setup in-process (bpy, small scenes) | 0.05–0.2 s | R8 [M] |
| EEVEE headless | GPU only; EGL on Linux (3.4+); headless Windows unsupported; one GPU per frame. With software EGL: 5–10 s per material compile and about 40 s for a process's first render. | [S] https://irendering.net/eevee-next-headless-dilemma-cloud-render-farm-guide/; [S] https://github.com/AleBrito124356/blender-python-toolkit |
| OIDN 2.3 high-quality mode | about 2× slower than before ("expected") | [V] https://projects.blender.org/blender/blender/issues/125317 |

**Sampling features as people really configure them** ([V] Blender 5.3 manual, https://docs.blender.org/manual/en/latest/render/cycles/render_settings/sampling.html):
- Adaptive sampling (noise threshold; "0 = automatic").
- Light tree.
- Pattern "Automatic", meaning blue noise ([V] https://developer.blender.org/docs/release_notes/4.2/cycles/).
- OIDN with albedo + normal and an Accurate prefilter.
- Path guiding: "only available when rendering on a CPU".
- DLSS Ray Reconstruction, for the viewport only.
- Per-frame waits seen in practice:
  - Infinigen: 3–5 min of GPU time per high-quality frame, about 40 s per noisy frame ([V] https://github.com/princeton-vl/infinigen/issues/211).
  - 8,192 spp takes 3.37 min/frame on an L40. 1,024 spp plus OptiX denoise takes 27 s ([V] https://arxiv.org/html/2504.16930v1).
  - A pair of 1080p Infinigen images takes 3.5 h wall time ([V] CVPR 2023 supplement).

### 1.3 Lean renderers vs Cycles at equal spp (one third-party, same-hardware table)

LuisaRender supplement, Classroom, 1080p, 1,024 spp, 8 bounces, RGB ([V] https://cg.cs.tsinghua.edu.cn/people/~kun/2022LuisaRender/Supplemental_LuisaRender_SIGA2022.pdf):

**i9-9900K (CPU):**
- Cycles: **1,226.7 s**
- Mitsuba 3 (LLVM): **346.3 s** (3.5× faster)
- LuisaRender (ISPC): 595–742 s

**RTX 3080 Ti (GPU):**
- Cycles **CUDA** (not OptiX): 77.0 s
- Mitsuba 3 (CUDA): 55.9 s
- LuisaRender (DX12 megakernel): **3.5 s**
- Falcor: 6.0 s

**M1 Max (LuisaRender, Metal):** wavefront 114.6 s vs megakernel 231.3 s.

Caveats:
- The comparison is at equal spp, not equal quality, and Cycles has better per-sample variance (light tree, Sobol).
- Cycles was run on CUDA rather than OptiX.

Still, this is the best public evidence that a lean kernel can be **2–3.5× cheaper per sample than Cycles on the CPU**, and that megakernel vs wavefront is device-dependent: a ±2× swing either way.

---

## 2. State-of-the-art numbers

| Area | Number | Evidence |
|---|---|---|
| CPU traversal, diffuse 8-bounce with shading (AVX2, 24-core Haswell, 5.7–37.5 M tris) | Embree 43–94 Mrays/s ≈ **1.8–3.9 Mrays/s/core**; WiVe +4–11 % | [V] https://web.cs.ucdavis.edu/~hamann/FuetterlingLojewskiPfreundtHamannEbertHPG2017PaperFinal06222017.pdf |
| CPU ray streams vs single ray (diffuse GI, same machine) | single-ray 72–75 Mrays/s → ORST 115–119 Mrays/s (**+35–41 %** total) | [V] https://jcgt.org/published/0004/04/05/paper.pdf |
| CPU coherent packets (primary rays) | CLPT **1.6–4.1×** faster than Embree packets | [V] same |
| Ours (single thread, 239k tris) | 3.1–4.5 Mrays/s; obvhs CWBVH +25–37 % | R8 [M] |
| GPU software traversal | tinybvh about 5 Grays/s on an RTX 5080 laptop (Sponza); WGSL 70–350 Mrays/s on an RTX 3060 Ti | [V] https://github.com/jbikker/tinybvh; R8 |
| GPU hardware RT | about 10 Grays/s for simple rays on an RTX 4090 (user report; NVIDIA publishes no gigaray figures since Turing) | [S] https://forums.developer.nvidia.com/t/what-is-the-performance-of-the-rtx-4090-measured-in-gigarays/358704 |
| Shader execution reordering (not in wgpu) | ReSTIR GI pass **3.7×** faster (Wukong); synthetic +40 % (4090) / +90 % (Arc B) | [V] https://www.khronos.org/blog/boosting-ray-tracing-performance-with-shader-execution-reordering-introducing-vk-ext-ray-tracing-invocation-reorder |
| GPU vs CPU, same renderer | pbrt-v4: 50–100× vs a 6-core CPU; 12–25× (RTX A6000 vs 32-core 3970X, Moana) | [V] https://pharr.org/matt/blog/2020/08/19/pbrt-v4-released; https://pharr.org/matt/blog/2021/07/29/moana-rendered-on-the-gpu |
| ReSTIR DI | equal error **6–60×** faster (unbiased), 35–65× (biased), vs a light BVH, many lights | [V] https://research.nvidia.com/sites/default/files/pubs/2020-07_Spatiotemporal-reservoir-resampling/ReSTIR.pdf |
| ReSTIR GI | 1 spp MSE **9.3–166×** better than PT | [V] https://onlinelibrary.wiley.com/doi/10.1111/cgf.14378 |
| ReSTIR PT (GRIS) | 24–75 % lower MAPE than PT+DI; 16 % below ReSTIR GI | [V] https://graphics.cs.utah.edu/research/projects/gris/sig22_GRIS.pdf |
| World-space ReSTIR | **2.1–14.7×** MSE vs PT at equal time, +4–8 % time | [V] https://wangningbei.github.io/2023/ReSTIR_files/paper_ReSTIRGI.pdf |
| Path guiding (SD-tree) | equal-time MSE 6.3× vs prior guiding (Torus) | [V] https://tom94.net/data/publications/mueller17practical/mueller17practical.pdf |
| Neural radiance cache | time to equal MRSE **13.6×** on average (6.1–172.7×) vs PT+ReSTIR; biased | [V] https://tom94.net/data/publications/mueller21realtime/mueller21realtime.pdf |
| OIDN 2.5.1 GPU (RTX PRO 4500 Blackwell) | 720p 3.6 ms high / 2.5 ms fast; 1080p 8.6 / 5.8 ms. vk_oidn (Vulkan port, same weights) is 1.4–1.8× faster. | [S] https://github.com/nvpro-samples/vk_oidn/blob/main/docs/validation_and_performance.md |
| OIDN CPU vs GPU | i9-13900K 1080p 354 ms vs RTX 4090 6.8 ms (52×) | [S] https://github.com/godotengine/godot-proposals/issues/7640 |
| Batch rendering, 128² | Madrona ray tracer (4090, HSSD 7 M tris): 30 K FPS; simple scenes ≥ 100 K FPS | [V] https://github.com/llGuy/madrona_benchmark; https://dl.acm.org/doi/full/10.1145/3680528.3687629 |
| Simulation plus RGB-D(+seg) | ManiSkill3 up to 30,000+ FPS (raster, 4090). Isaac Lab Cartpole-RGB-Camera, 1,024 envs: 50 K step FPS (4090); 31.6 K (5090, RTX renderer). Camera resolution not stated [?]. | [V] https://arxiv.org/html/2410.00425; https://docs.nvidia.com/isaaclab/2.3/overview/performance-benchmarks; https://isaac-sim.github.io/IsaacLab/main/source/developer-tools/benchmarking/run_benchmarks.html |
| Blender-based data generation | about 3,000 images/h on 1 GPU (BlenderProc 2019); 0.1 s per 512² segmentation image | [V] arXiv 1911.01911; [S] BlenderProc #496 |

**wgpu, late 2026** (adds to R8 §1.2 and §6):
- Ray query is still experimental, with no ray-tracing pipelines and no BLAS refit (R8).
- **Shader runtime checks cost 8–12 % of a ray-query pass on Metal and 3–10 % on Vulkan.** Ray-query initialisation tracking is the largest part. `force_loop_bounding` caused a 0.1 → 10 ms regression in one pipeline. Disabling the checks needs the unsafe trusted shader-module path.
  - Sources: [S] https://github.com/gariasf/praxis/issues/873; [V] https://github.com/gfx-rs/wgpu/issues/7698.
- wgpu compute against hand-written Vulkan ranged from 1.65× slower (M3) to 20 % faster (A100), depending on version ([S] https://github.com/gfx-rs/wgpu/discussions/6688).
- There is no shader execution reordering (SER) in wgpu.

---

## 3. Markers table

**Quality metric.** "Equal quality" means the metric against a converged reference reaches the thresholds below, where the reference is ≥ 32k spp from a third renderer (Mitsuba 3 or pbrt-v4) **and** each renderer's own converged image (both are reported; see §6):
- **FLIP** on a fixed tonemap: proof ≤ 0.10, final ≤ 0.05.
- **PSNR / SSIM**: proof ≥ 35 dB and ≥ 0.95; final ≥ 44 dB and ≥ 0.99 (R8's "clean").
- Mean-luminance ratio within ±1 % as the bias guard.

| # | Marker | Blender value | SOTA value (holder) | Proposed "much faster" target |
|---|---|---|---|---|
| M1 | Cold start to first usable labelled frame (process start → denoised 360p proof plus ID/depth on disk) | 1–3 s process start [V BlenderProc]; plus first-GPU kernel compile 20–210 s Metal and minutes for OptiX features (once per version) [V]; EEVEE on software EGL about 40 s [S] | pbrt-v4 GPU: half of a 67 s Moana run is setup [V]; a small-scene service runs in milliseconds | **≤ 0.5 s CPU cold, ≤ 1 s GPU cold (WGSL pipeline creation 8–47 ms, R8 [M]); ≥ 10× vs `blender -b`** |
| M2 | Warm proof frame, 640×360 character, proof threshold | Cycles + OIDN in-process 0.61 s (char) / 1.13 s (Cornell) on the 4-vCPU host, R8 [M]. Ours today 1.08 / 1.72 s. | — | **≤ 0.1 s CPU (8 cores); ≥ 3× vs warm bpy, ≥ 10× vs CLI Blender** |
| M3 | Time to equal quality, final (720p, 44 dB / 0.99), same CPU | Cycles CPU tuned (adaptive, light tree, OIDN). Ours is currently 1.0–2.1× **slower** (R8 [M]; 113 s vs 92 s at 1,024 spp under load). | Mitsuba 3 LLVM 3.5× cheaper per spp than Cycles CPU [V Luisa supp.] | **≥ 3× faster than tuned Cycles CPU (geometric mean over the suite)** |
| M4 | Time to equal quality, final, same GPU | Cycles OptiX/HIP/Metal | LuisaRender 11–22× vs Cycles CUDA at equal spp [V] (not OptiX, not equal quality) | **v1: parity with OptiX, ≥ 2× vs HIP and oneAPI; v2 (ReSTIR, temporal reuse): ≥ 2× vs OptiX** |
| M5 | Mrays/s per CPU core (diffuse, shading included) | Cycles uses Embree: about 2–4/core at multi-M tris [V WiVe] | ORST about 4.9/core [V]; packets 1.6–4.1× for primary rays | **≥ 8/core at ≤ 1 M tris AVX2 (2× us today)** |
| M6 | Mrays/s per GPU class (diffuse, 1 M tris) | not published by Blender | sw: 70–350 M (3060 Ti), about 5 G (5080 laptop, tinybvh); hw: about 10 G simple rays (4090) [S] | **mid GPU: ≥ 1 Grays/s sw, ≥ 3 Grays/s hw-rt** |
| M7 | Hardware index (Open Data) | 9950X 625; 4060 3,048; 5080 9,164; 9070 XT 3,443 (HIP) | 5090 16,171 | use as a normaliser: report "our time × device score" so results transfer across hardware |
| M8 | Frames/hour, labelled 720p clip (RGB + depth + normal + ID), proof quality | Blender GPU: 1–2 s/frame plus process restarts, about 3,000/h (2019) [V]; Infinigen HQ 27 s–5 min/frame | — | **CPU 8-core ≥ 3,600/h (1 fps); mid GPU ≥ 36,000/h (10 fps)** |
| M9 | spp needed for "good enough to judge" with OIDN (albedo + normal) | Cycles: 4 spp (char) / 16 spp (Cornell) at 640×360, R8 [M] | ReSTIR + NRC: 1 spp real time [V] | **4 spp everywhere; 1 spp plus ReSTIR DI for direct-lit scenes** |
| M10 | Animation frame-to-frame update cost (250k-tri skinned) | depsgraph plus resync, seconds per frame; Persistent Data 20 → 7 s (Junk Shop) [S] | refit: ours 1.9–6.1 ms (R8 [M]) | **≤ 10 ms, ≤ 5 % of a proof frame** |
| M11 | Batch throughput, many 128² frames (RGB + D + seg) | one camera per render call; about 10 fps at 512² seg (BlenderProc) [S] | Madrona 30 K FPS (HSSD, 4090) [V]; ManiSkill3 30 K+ [V] | **≥ 1,000 FPS on a mid GPU (≥ 100× Blender); not aiming at Madrona** |
| M12 | Labels only (ID / depth / normal), 720p | needs a Cycles render or EEVEE/Workbench with a GPU context | 1 primary ray per pixel | **≤ 50 ms on 8 CPU cores (0.9 M rays) [E]** |
| M13 | Peak memory, 720p character | not measured; Infinigen about 20 GB VRAM per job [S] | ours 186 MB RSS (README [M]) | **≤ 300 MB RSS, ≤ 1 GB VRAM** |
| M14 | Install footprint | Blender plus bpy: hundreds of MB [?] | ours 0.9 MB CPU / 7.6 MB with wgpu (R8 [M]); OIDN tarball 62 MB | **≤ 20 MB without OIDN, ≤ 90 MB with OIDN** |

**Why these targets are reachable:**
- **≥ 10× at proof** is mostly structural (M1 and M8). The fixed costs Blender pays per process, per frame and per kernel version dominate when a frame takes under a second.
- **≥ 3× at equal-quality final on the CPU** needs about 1.5–2× from traversal and kernel leanness (Mitsuba 3 shows 3.5× per spp vs Cycles, but we must also match Cycles' per-sample variance), times about 1.5–3× from techniques Cycles lacks (ReSTIR DI, temporal reuse, adaptive stopping tied to the metric) [E].
- **GPU parity with OptiX** is the honest v1 goal. Cycles OptiX is mature, and wgpu lacks SER and pays for runtime checks. The 2× in v2 must come from ReSTIR and frame reuse, not from rays per second.

---

## 4. Ranked roadmap (expected gain at equal quality per unit of work)

"Cycles has it" means that technique alone gives parity with Cycles, not a lead.

| Rank | Technique | Expected gain (equal quality) | Size | Risk | Does Cycles have it? |
|---|---|---|---|---|---|
| 1 | **Resident render service plus proof tier with a quality certificate.** Keep `prepare` / `update` hot; emit the estimated error in the diagnostics; stop when the target FLIP / rel-MSE is met. | 10–100× wall clock vs CLI Blender on frames under 1 s (M1, M2); 2–3× vs warm bpy [E] | S (mostly exists) | low | no cross-call service; adaptive threshold is a heuristic, not a certificate |
| 2 | **Label fast path**: ID, depth, normal and albedo from one primary ray per pixel, decoupled from path-tracing spp | 10–50× for label-only data jobs [E] | S | low | no (passes come from a full render) |
| 3 | **Owen-scrambled Sobol (Burley hash) plus blue-noise dithering**, bit-exact on CPU and GPU | closes most of the 2.07× Cornell deficit together with #4 (R8 [M]); about 1.2–2× on indirect-heavy scenes [E] | S (~300 lines) | low | **yes**, since 4.2 |
| 4 | **Light tree** for emissive meshes and many lights | about 1–2× in few-light scenes; large with many lights [V 3.5 notes, qualitative] | M | low | **yes**, since 3.5 |
| 5 | **Adaptive sampling with a per-pixel error estimate** (two half-buffers) and a denoiser-aware stopping rule | 1.5–3× on frames with large easy regions [E] | S–M | low | **yes** (noise threshold) |
| 6 | **CPU wide BVH (BVH4/8, WiVe-style AVX2/NEON) plus ray streams for shadow and diffuse rays and packets for primary rays** | traversal 1.3–2× (obvhs +25–37 % R8 [M]; ORST +35–41 %; primary 1.6–4.1×) [V] | M | low–med (must keep GPU layout parity; possibly dual layout) | **yes** (Embree) |
| 7 | **ReSTIR DI** (temporal plus spatial, unbiased MIS weights) | 6–60× for many lights [V]; about 1.5–3× for 3–10 lights [E] | M (1–2k lines) | med: correlated noise harms OIDN; determinism | **no** |
| 8 | **Cross-frame sample reuse for clips** (reprojected accumulation for static-camera regions; then temporal ReSTIR) and **OIDN on GPU** (or a vk_oidn-style WGSL port) | static-camera clip: up to k× fewer samples in static regions (k = frames reused) [E]; denoise 52× faster on GPU [S] | M–L | med: ghosting, disocclusion; must stay unbiased in the Final tier | **no** temporal reuse (only "animated seed") |
| 9 | **GPU wavefront plus hw ray query** (choose megakernel or wavefront per backend; trusted shader modules) | 10–25× over our CPU on mid GPUs, by analogy with pbrt-v4 (12–25× vs a 32-core CPU) [V]; checks cost 3–12 % [S] | L | high: experimental wgpu RT, no SER, no refit, TDR | yes (OptiX/HIP/Metal/oneAPI); **no Vulkan-generic path [?]** |
| 10 | **Path guiding** (OpenPGL via FFI on CPU; a GPU port of a hash-grid guide) | scene-dependent: 1–6× on indirect or difficult-visibility scenes [V Müller; S forum: about 1× on easy scenes] | M (CPU FFI), L (GPU) | med | CPU only |
| 11 | **ReSTIR GI → ReSTIR PT / world-space reservoirs** | 2–15× MSE equal time (world-space) [V]; 9–166× at 1 spp (GI) [V] | L | high (bias on glossy surfaces, complexity) | **no** |
| 12 | **Resolution scaling for proof** (render ½ res with full-res primary AOVs, guided upsample) | about 4× fewer paths; quality must be checked at output resolution | S–M | med | DLSS RR, viewport only, NVIDIA |
| 13 | **Batch mode** (many cameras or scenes per dispatch, Madrona-style) | about 100× per-frame throughput at 128² vs per-process rendering [E from M11] | M (GPU) | med | **no** |
| 14 | **Neural radiance cache** (Preview tier only) | 13.6× time to equal MRSE on average [V]; biased | L | high (training on GPU; not on CPU) | **no** |

**Order of execution:**
1. 1–5 first: CPU, cheap, removes our deficit.
2. Then 6–8: the first real lead over Cycles on the CPU.
3. Then 9: GPU, as soon as a real GPU is available.
4. 10–14 are opportunistic.

ReSTIR and radiance caching must be **tier-gated**. "Final" stays unbiased, or only consistent with bounded, measured bias, so that the provenance of the image stays explicit.

---

## 5. Where Blender cannot follow (durable advantages for an agent loop)

1. **Process model.**
   - Each CLI call pays startup (1–3 s [V BlenderProc]) plus device enumeration (once 28 s [V]).
   - Long sessions are discouraged: "render… in batches of a few dozen images" [V #637].
   - A warm bpy server narrows this but inherits the state-machine fragility.
2. **Per-frame scene sync.**
   - Depsgraph evaluation plus Cycles sync runs on every frame. It can exceed render time: 60 s vs 10 s in one case [S].
   - Persistent Data only partly helps (20 → 7 s) [S].
   - Our `update()` refits in milliseconds (R8 [M]).
3. **Kernel compilation on first use, per Blender version and per feature set**: 20–210 s on Metal, minutes on OptiX with AO/Bevel nodes [V]. WGSL modules are 1.5 ms to validate (R8 [M]). Driver compile time on real GPUs is unverified.
4. **Python scene construction.** Loading or creating objects through bpy dominates data generation. BlenderProc: "Blender loads the model, breaks it apart and builds a static cache… you waste a lot of time" [S #496].
5. **EEVEE needs a GPU graphics context.**
   - EGL on Linux only; headless Windows is unsupported; multi-GPU is unsupported.
   - Software EGL means seconds per material [S].
   - Our CPU path tracer needs no display and no GPU.
6. **No proof tier with guaranteed semantics.** Cycles' noise threshold is a heuristic. We can return an error estimate, a seed, a tier and a determinism flag (bit-exact across thread counts, README [M]) in every diagnostics line.
7. **GPU coverage.**
   - Cycles GPU means vendor APIs. HIP lags OptiX by about 2.7× on comparable-price cards [S Open Data].
   - Path guiding is CPU only [V manual].
   - DLSS RR is viewport-only and NVIDIA-only.
   - A Vulkan/Metal/DX12 compute path reaches GPUs that Cycles serves badly or not at all [?].
8. **Batch and label workloads.** One camera per render call. Labels require a render. Madrona-class batching is not in Blender's architecture.

**Not durable** (Cycles has these, so never claim them as wins): BVH speed, Sobol/blue noise, light tree, adaptive sampling, OIDN, OptiX hardware RT.

---

## 6. Fair measurement protocol (so that "N× faster than Blender" survives scrutiny)

1. **Hardware and environment.**
   - Same machine, idle (1-minute load < 0.5; the current 113 s vs 92 s was at load 5–20 and is **not admissible**).
   - Fixed governor; GPU clocks noted; driver and OS recorded.
   - The Open Data score of each device is reported (M7).
2. **Both renderers tuned as shipped.** Cycles 5.x configuration:
   - Release defaults for Final: adaptive sampling at the stated threshold, light tree on, pattern Automatic, OIDN albedo + normal with Accurate prefilter, High quality.
   - Path guiding on for CPU runs of indirect-heavy scenes.
   - Best GPU backend (OptiX > CUDA; HIP; Metal; oneAPI).
   - Persistent Data for animations; kernels pre-warmed for warm runs.
   - Same bounces, clamping off, same filter, same view transform. The R8 export path already matches geometry, lights and camera to within 0.0002 px.
3. **References.**
   - A third-party high-spp reference (Mitsuba 3 or pbrt-v4, ≥ 32k spp), plus each renderer's own converged image at 8–16k spp.
   - Report both, so a renderer is neither rewarded nor penalised for its own bias. Bias guard: mean luminance within ±1 %.
4. **Time to quality, not time per spp.**
   - Sweep spp or time budgets, three or more seeds each.
   - Fit metric against time and interpolate the time to reach the proof and final thresholds (FLIP, PSNR/SSIM, rel-MSE).
   - Include denoise time and output writing.
5. **Cold and warm, separately.**
   - Cold: process start until all files are on disk; first-ever GPU use reported separately as "first-run compile".
   - Warm: scene resident.
   - Animation: per-frame time over 24 frames, including the update.
6. **Statistics.**
   - At least 5 interleaved A/B repetitions; median and IQR (or min/max).
   - A claim is the **geometric mean over a published suite of at least 6 scenes**: direct-lit, indirect-heavy interior, many lights, glossy/caustic, a skinned animation of at least 200k triangles, and 1M+ triangles. Per-scene results include the scenes we lose.
7. **Publish** the scenes, the exporters (`tools/cycles_ref.py`), the raw JSON diagnostics and the images. State the claim in the form "N× at FLIP ≤ x on device Y, warm or cold".

---

## 7. Memory candidates (for the main session)

1. **Cycles CPU already uses Embree by default (since 2.90).** Cycles' own BVH8 was within about 5 % of it on static scenes. Source: Blender 2.90 release notes. CPU traversal therefore wins parity with Cycles, not a lead.
2. **Cycles has no ReSTIR and no cross-frame sample reuse.** Its path guiding is CPU-only, and DLSS RR is viewport-only (Blender 5.3 manual). These are the lead opportunities.
3. **Metal Cycles kernel compile went from 20 s (4.5) to 210 s (5.0) on an M4 Pro.** Source: Blender issue #150119. Cold-start comparisons must separate the first compile.
4. **wgpu shader runtime checks cost 3–12 % of a ray-query pass.** Source: praxis issue #873, secondary.
5. **opendata.blender.org returns 403 to automated fetch here.** Use the aggregators listed in §1.1.
