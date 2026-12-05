# R10 — Simulators and synthetic-data engines: the quantitative landscape (late 2026)

Date: 2026-12-05. Web research only. Nothing was built or benchmarked for this report. R4 (`/home/user/forma-world/docs/world/research/R4_physics_engine.md`) is the companion report. Its Rapier and MuJoCo measurements are cited as **[R4]** and are not repeated here.

**Legend.**
- **[V]**: I saw the number in a primary source (paper, official docs, README, PyPI JSON), linked inline.
- **[S]**: secondary source (search summary, press, blog) or the primary text was not fully visible.
- **[?]**: unverified or from memory.
- **[D]**: my own arithmetic on [V] numbers.
- "Vendor": the claim comes from the project's own team. "Contested": an independent party disputed it.

---

## 0. Headline

1. **The best independent cross-simulator study is GPUSimBench (arXiv 2607.13059, July 2026)** [V] https://huggingface.co/papers/2607.13059.md
   - Setup: one RTX 5070, physics only, dt = 0.01 s.
   - Speed: no engine wins everywhere. On a Franka arm with random actions, Genesis reaches 11.1 M FPS and MuJoCo Warp 3.5 M. On a 27-cube contact pile, Madrona reaches 481 k and Isaac Lab 472 k, while Genesis manages only 22 k.
   - Accuracy: against a real inclined-collision experiment, ManiSkill is closest (EMD 2.52 cm). Madrona is 211 cm off.
   - Determinism: only Genesis and MJX showed **no** run-to-run or cross-environment variability. MuJoCo Warp showed both kinds.
2. **Labelled synthetic data for world-model physics research is still made mostly with Kubric (Blender 2.93 + PyBullet).** Its last PyPI release was 0.1.1 in 2021 [V PyPI]. Late-2025 and 2026 papers still use it, for example:
   - PhyCo (CVPR 2026): 100 k videos [V] https://arxiv.org/html/2604.28169
   - interventional re-simulation (Dec 2026): 20 k videos [V] https://arxiv.org/html/2612.02444
   - NewtonBench-60K [S] https://www.alphaxiv.org/abs/2512.00425

   This stale, CPU-heavy, Blender-bound stack is the clearest opening for a new engine.
3. **Raw throughput belongs to GPU-batched engines.** These are MuJoCo Warp, Newton, Isaac Lab, Genesis, ManiSkill and Madrona. A CPU Rapier engine will be 2–3 orders of magnitude behind on batched steps/s and batched frames/s. It should not compete there; it should export to them.

---

## 1. Engine rows

### 1a. Physics and robot simulators

| Engine | Latest (date) | Licence | Accuracy evidence | Single-env CPU | Batched GPU throughput (scene / hw / dt / render?) | Determinism | Assets | Humanoid | Install / headless | Agent interface |
|---|---|---|---|---|---|---|---|---|---|---|
| **MuJoCo (C, CPU)** | 4.1.0, 2026-12-01 [V PyPI]. 4.1 claims "~1.4× faster CPU stepping" via SIMD [V changelog https://mujoco.readthedocs.io/en/latest/changelog.html] | Apache-2.0 [?] | Erez et al. 2015 comparisons. R4 analytic suite: RK4 pendulum ≤1.3e-9, free-fall identical to symplectic Euler [R4]. Soft contacts give creep and have no restitution coefficient [R4] | No published single-thread humanoid figure found. MJX doc, `testspeed` humanoid with 2×cores threads: **1.8 M SPS on a 64-core 3995WX**, 650 k on an M3 Max [V https://mujoco.readthedocs.io/en/stable/mjx.html]. That is ≈14 k SPS per thread on the 3995WX [D] | n/a (CPU). Batch rollout API since 3.17 | Batch API "bit-identical to a plain loop at any thread count" (3.17.0, 2026-10-22) [V changelog] | MJCF, URDF; USD export and import in progress [V] | Yes (humanoid.xml, Menagerie G1/H1…) | `mujoco-core` wheel **9.9 MB**, CPU only, no GPU [V PyPI] | MJCF is LLM-writable text. Many community MCP servers [S https://glama.ai/mcp/servers?query=mujoco] |
| **MJX (JAX)** | 4.1.0 [V] | Apache-2.0 | Same model semantics as MuJoCo. GPUSimBench sim-to-real EMD 3.97 cm [V] | Slower than CPU MuJoCo for one scene [S] | Humanoid **950 k SPS on A100**, batch 8192; 2.7 M on 8-chip TPU v5 [V mjx doc]. GPUSimBench Franka 1.91 M; 27-cube pile only 5.3 k [V] | GPUSimBench: no variability [V] | MJCF | Yes | JAX; JIT **1–3 min** on Playground tasks [V https://arxiv.org/html/2502.08844v1] | Python |
| **MuJoCo Warp** | 4.1.0, 2026-12-01 [V PyPI] | Apache-2.0 [V] | GPUSimBench EMD 4.23 ± 0.74 cm [V]. Nightly benchmarks on an RTX PRO 6000 Blackwell (page needs JS; values not seen) [V https://google-deepmind.github.io/mujoco_warp/nightly/] | CPU mode is for debugging only [V] | MJX-Warp humanoid **3.35 M SPS** (pure Warp), Aloha Pot 2.45 M; GPU and batch not stated [V mjx doc]. GPUSimBench Franka **3.54 M** (2^19 envs), 27-cube pile 166 k [V]. Vendor: 252× (locomotion) and 475× (manipulation) vs MJX on RTX PRO 6000 [S, vendor] | Default `NONE`. `deterministic=True` gives bitwise repeatability only on the **same GPU and same nworld** [V https://mujoco.readthedocs.io/en/latest/mjwarp/]. GPUSimBench found both run-to-run and parallel variability [V] | MJCF | Yes (G1 in nightly suite) | `pip mujoco-warp` 2.6 MB plus `warp-lang` **150 MB** wheel; NVIDIA GPU (ROCm port exists) [V] | Python |
| **Newton** | 1.8.0, 2026-11-11 [V PyPI]. 1.0 GA at GTC, Mar 2026 [S https://dataconomy.com/2026/03/17/nvidia-launches-newton-1-0-physics-engine-for-industrial-robot-training/] | Apache-2.0, Linux Foundation [V https://www.linuxfoundation.org/press/linux-foundation-announces-contribution-of-newton-by-disney-research-google-deepmind-and-nvidia-to-accelerate-open-robot-learning] | Rigid solver = MuJoCo Warp, so not independent [R4]. Also Kamino (closed loops), VBD (cloth, cables), implicit MPM [S]. No independent accuracy study found | Warp CPU only | Vendor numbers only (see MuJoCo Warp) [S] | Inherits Warp determinism | USD-native, MJCF/URDF importers | Yes | Warp, NVIDIA GPU | Python. Backend for Isaac Lab 3.0 [S] |
| **Isaac Sim / Isaac Lab** | Isaac Sim 6.2.0 (2026-10-13), Isaac Lab 3.0.0 (2026-10-19) [V PyPI] | Isaac Sim pip kernel "NVIDIA Proprietary" [V PyPI]. Isaac Lab BSD-3 [V] | GPUSimBench EMD 5.40 cm [V]. Tech report (arXiv 2511.04831) has qualitative sim-to-real only [V] | n/a | Official, headless, 1× RTX 4090 [V https://isaac-sim.github.io/IsaacLab/v2.3.2/source/overview/reinforcement-learning/performance_benchmarks.html]: Cartpole 4096 envs **1.1 M** env-step FPS; **G1 rough 4096 envs 94 k**; Shadow hand 8192 envs 200 k. **Cartpole RGB camera, 1024 envs: 50 k FPS** (resolution not stated). 16× L40: G1 1.2 M. GPUSimBench Franka 1.85 M, cubes 472 k [V] | GPUSimBench: parallel variability present, none run-to-run [V] | USD native; URDF/MJCF converters [V] | Yes (G1, H1, Digit) | **RTX GPU required, no A100/H100; min RTX 4080 16 GB, 32 GB RAM, 50 GB SSD** [V https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html]. Container ≈7–8 GB compressed (mirrors) [S]. First launch takes "a few minutes" for the shader cache [S] | Python. Official Isaac Sim MCP plus community MCP servers with 41 tools [S https://pypi.org/project/isaacsim-mcp-server/] |
| **Genesis World** | 1.5.0, 2026-11-23 [V PyPI]. "1.0" blog May 2026 [V README] | Apache-2.0 [V] | GPUSimBench EMD 4.78 cm [V]. Cube slipped out of the gripper in Tao's runs [S]. Default-armature contact bug, Jul 2026 [R4] | CPU backend exists [?] | **Contested.** Claimed 43 M FPS (Franka, RTX 4090). Stone Tao: about **0.29 M** after fixing 1 substep, idle arm, self-collision off and sleeping, and 3–10× slower than ManiSkill on cube picking [V https://stoneztao.substack.com/p/the-new-hyped-genesis-simulator-is]. The team later reported 43 M with self-collision on and **27 M with random actions** [S]. The current README makes **no** speed claim [V]. GPUSimBench (v0.3.11, old): Franka **11.1 M** (highest), cubes **22 k** (second-lowest of seven) [V] | GPUSimBench: no variability [V] | URDF, MJCF, OBJ, GLB, USD [V] | Yes | Wheel 83 MB plus the `quadrants` compiler (a Taichi fork) [V] | Python. The "generative layer" (language to scenes and data) is still unreleased: "gradually rolled out in the near future" [S] |
| **ManiSkill3 / SAPIEN** | ManiSkill 3.0.1 (2026-04-21), SAPIEN 3.0.3 (2026-03-10) [V PyPI] | SAPIEN MIT [V]. ManiSkill Apache-2.0 [?] | **Best GPUSimBench EMD 2.52 cm** [V]. SIMPLER real/sim correlation 0.9284 [V https://arxiv.org/html/2410.00425v2] | PhysX CPU backend [?] | **RGB-D + segmentation "30,000+ FPS" on a 4090**, task-dependent [S]. Cartpole at 128 envs uses 3.5 GB GPU memory vs 14.1 GB for Isaac Lab [V]. GPUSimBench Franka 149 k, cubes 73.7 k [V] | Parallel variability only [V] | URDF, MJCF partial, GLB | Limited (Unitree) [?] | sapien 51 MB plus mani-skill 102 MB [V]; Vulkan | Gym API |
| **Madrona (+ madrona_mjx)** | main branch [?] | MIT [?] | **EMD 211.6 cm** in GPUSimBench (an XPBD quirk) [V]: a renderer, not a physics reference | — | Cubes **481 k** (2^18 envs, highest) [V] | Both kinds of variability [V] | — | — | CUDA | C++/Python |
| **Brax** | 0.14.2 (2026-03-15) [V PyPI] | Apache-2.0 [V] | Now mostly a wrapper around MJX [S] | — | Playground PPO on A100: HumanoidRun **91.6 k steps/s**, G1Joystick 106 k [V Playground] | — | MJCF | Yes | JAX | Python |
| **Drake** | 1.58.0 (2026-10-15) [V PyPI] | BSD-3 [?] | Hydroelastic and SAP contact. Matched finite-difference gradients on Panda in a 2026 benchmark [S https://shubhamsingh91.github.io/sim_diff_bench/] | Accurate rather than fast. No standard figure [?] | none | CPU deterministic [?] | URDF, SDF, MJCF subset | Limited | 38.5 MB wheel, CPU [V] | Python/C++ |
| **Rapier (+ Bevy stacks)** | rapier3d-f64 0.36.1 (2026-10-10) [R4] | Apache-2.0 [R4] | R4 17-test analytic suite [R4] | **15.3–15.9 k steps/s, 50-box pile, 1/60 s × 4 substeps, 1 thread**; 33 k steps/s at 1/240 × 1 [R4] | GPU port `wgrapier3d` 0.2 is "under heavy development, missing many features" [S https://docs.rs/wgrapier3d] | **Bitwise native = WASM = thread count** with `enhanced-determinism` and libm [R4] | `rapier3d-urdf`, `rapier3d-mjcf` [R4]; `bevy_urdf` 0.4.3 (Sep 2025) [S] | Multibody only, no humanoid tooling | +1.4–2.1 MB binary [R4] | none |
| **Habitat 3.0** | habitat-sim on PyPI is stale (0.2.4.dev, 2023); conda builds [V PyPI] | MIT [?] | Navigation-grade kinematics | Single env incl. rendering: robot **245 FPS**, SMPL-X humanoid **188 FPS** [V https://arxiv.org/html/2310.13724v1] | Robot + humanoid, 16 envs on 1 GPU: **1,191 FPS** (GPU model not stated) [V] | — | URDF, GLB, HSSD | SMPL-X avatars | GPU (EGL) | Python |
| **AI2-THOR / ProcTHOR** | ai2thor 5.0.0 (2022-12) [V PyPI] | Apache-2.0 [V] | Unity PhysX, game-grade | Nav FPS, small houses: **240 per process**, 1,427 per GPU (15 processes), 8,599 per 8× Quadro RTX 8000 [V https://ar5iv.labs.arxiv.org/html/2206.06994] | — | — | Unity scenes | No | Unity binary, CloudRendering headless | Python action API |

### 1b. Synthetic-data, rendering and generative pipelines

| Pipeline | Latest | Licence | Render throughput (res / modality / hw) | Labels exported | Physics | Install / cold start | Interface |
|---|---|---|---|---|---|---|---|
| **Kubric** | 0.1.1 (2021) on PyPI; uses **Blender 2.93** [V PyPI, README https://raw.githubusercontent.com/google-research/kubric/main/README.md] | Apache-2.0 [V] | No per-frame number published. Its optical-flow dataset took **≈3 CPU-years** [S CVPR'22 supplement] | Instance seg, depth, flow, object properties. MOVi; point tracking (TAP-Vid) [V] | PyBullet | Docker `kubruntu` | Python scripts |
| **BlenderProc** | 2.8.0 (2024-10) [V PyPI]; can drive current Blender (`bpy` 5.3.0 wheel **427.5 MB**) [V] | GPL-3.0 [?] | **640×480 RGB-D in 1–4 s per image on one GPU; 50 k images overnight on 5 GPUs** [S BlenderProc4BOP README https://github.com/DLR-RM/BlenderProc/blob/main/README_BlenderProc4BOP.md]. A 2022 study found it ~10× slower than NDDS (≈1 k vs 10 k images/h) [S] | BOP/COCO, depth, normals, seg, 6D pose | PyBullet / Blender rigid | Blender download | Python |
| **Infinigen (+ Indoors, Articulated/Sim)** | infinigen 1.26.0 (2026-11-11), pins `bpy==4.2.0` [V PyPI] | BSD-3 [?] | **1080p image pair ≈3.5 h wall-clock on 2× Xeon Silver 4114 + 1 GPU; ~1 h of that is GPU render; ~24 GB RAM** [S, paper appendix quoted]. Indoors single room **8–13 min CPU** to generate [V https://infinigen.cs.princeton.edu/docs/latest/HelloRoom.html] | Depth, normals, occlusion, instance/semantic seg, flow, 3D boxes | Exports to sims. Infinigen-Articulated has **18 categories → URDF/USD/MJCF** [S https://arxiv.org/abs/2505.10755] | Heavy (Blender) | gin configs |
| **Omniverse Replicator** | inside Isaac Sim 6.2 [V] | Proprietary | No published FPS. Scales via multi-GPU and Omniverse Farm [S] | RGB, depth, seg, 2D/3D boxes, normals, motion vectors; KITTI/COCO writers [S] | PhysX/Newton | RTX GPU only | Python, USD |
| **Madrona batch renderer** | — | MIT [?] | **>100 k FPS per GPU at 128×128 on simple scenes; >10 k on HSSD scenes** (ray tracer) [V https://madrona-engine.github.io/renderer.html]. Playground: Cartpole pixels **403 k steps/s**, Franka pick-cube pixels 37 k [V] | RGB, depth | — | CUDA | — |
| **MuJoCo Warp batch renderer** | 4.1.0 | Apache-2.0 | "Millions of frames per second" with no configuration given [V README claim, unverified config]. Single-hit, Lambertian, shadows, 3DGS; optional OptiX [V] | RGB, depth, seg [?] | MuJoCo Warp | NVIDIA | Python |
| **Unreal Engine (IntPhys 2)** | — | UE EULA | 1,416 ~10 s videos rendered in ≈1 h on "multiple V100s" [V https://arxiv.org/html/2506.09849v1] | Possible/impossible labels | UE Chaos | — | — |
| **NVIDIA Cosmos** | Cosmos 3 Super (16 B) and Edge [S https://www.nvidia.com/en-us/ai/cosmos/]; Transfer 2.5 | NVIDIA Open Model Licence [?] | Curation of **20 M hours of video in 14 days (Blackwell) or 40 days (Hopper)**; "9,000 T tokens" [S, vendor] | Transfer takes seg, depth, lidar, pose and trajectory maps as **conditioning** [S] | none (learned) | Large GPUs | Text/video prompts |

### 1c. LLM- and text-driven simulation layers

| System | What the LLM writes | Scale reported | Status |
|---|---|---|---|
| RoboGen (2023) | Task proposals, assets, scenes, rewards (Genesis predecessor) | Open-ended; 25 example tasks shown [S] | Research code |
| GenSim / GenSim2 | Task code. GenSim2 adds multimodal planning | GenSim: 100+ tasks. GenSim2: **100 articulated tasks, 200 objects**; +20 % over RoboGen [S https://arxiv.org/abs/2410.03645] | Research |
| Eurekaverse (CoRL 2024) | Terrain programs (height fields) | GPT-4o, 5 rounds × 8 parallel trainings; parkour sim-to-real [S https://arxiv.org/abs/2411.01775] | Research |
| Mind's Eye | MJCF from a question | +27.9 % zero-shot [R4] | Research |
| Genesis generative layer | Language to scenes, motion, data | — | **Unreleased** [S] |
| MCP servers (Isaac Sim, MuJoCo, Genesis) | Tool calls into a live sim | 41–65 tools [S] | Community, uneven quality |

None of these define or measure **tokens or tool-turns per task**. That marker is unclaimed.

### 1d. Benchmarks of physical understanding: what they consume

| Benchmark | Data | Labels | Best result | What synthetic data it implies |
|---|---|---|---|---|
| **Physics-IQ / Verified** | **Real** 4K 30 fps footage; 198 scenarios × 3 views (Verified) [V https://raw.githubusercontent.com/google-deepmind/physics-IQ-benchmark/main/README.md] | Real continuation is the reference | Verified: **66.10** (Odyssey-3 Pro, best-of-8, 2026-10-08). Original: 64.5 % (Magi-1 + GeoPhys) [V] | Real-only evaluation, so sim data is for **training**. It covers collisions, fluids, magnetism, optics and shadows |
| **IntPhys 2** | UE renders, 1,416 videos [V] | Possible/impossible quadruplets | V-JEPA 2 **57.5 %**, Gemini 2.5 Flash 55.6 %, humans **96.4 %** [V] | Matched counterfactual pairs |
| **PhysBench** | 10,002 video-image-text items [S https://arxiv.org/abs/2501.16411] | QA over properties, relations, dynamics | GPT-4o 49.49 % [S] | Property-labelled clips |
| **WorldModelBench** | 350 image+text conditions, 7 domains [S https://arxiv.org/abs/2502.20694] | 67 k human labels | — | — (judge) |
| **VideoPhy-2** | ~4 k action prompts | Semantic adherence + physical commonsense | Best joint score on the hard subset is reported as 22 %, 32.6 % or 47.7 % depending on paper version (Wan2.1-14B) [S, conflicting] | — |
| **PhyGenBench** | 160 prompts, 27 laws [S] | — | — | — |
| **Physion / Physion++** | Simulated (ThreeDWorld [?]); 9 scenarios on mass, friction, elasticity, deformability [S] | Object-contact prediction; latent properties | — | Latent-property inference from rollouts |

---

## 2. Markers table

| # | Marker | Current best (holder, hardware) | Source |
|---|---|---|---|
| A1 | Single-env CPU step rate, humanoid | MuJoCo. No clean single-thread figure is published; **≈14 k SPS per thread** derived from 1.8 M SPS on 128 threads (3995WX). 4.1 claims +1.4× | [D] from [V] |
| A2 | Batched GPU physics, articulated arm (Franka, random actions) | **Genesis 11.1 M FPS**, then MuJoCo Warp 3.54 M (RTX 5070, dt 0.01, no render) | [V] GPUSimBench |
| A3 | Batched GPU physics, contact-rich (27-cube pile) | **Madrona 481 k** (inaccurate), **Isaac Lab 472 k** | [V] GPUSimBench |
| A4 | Batched humanoid RL env-steps | Isaac Lab G1 rough **94 k FPS** (4090), 1.2 M (16× L40). MJX-Warp humanoid 3.35 M SPS (GPU unstated) | [V] |
| A5 | Sim-to-real contact error (inclined collision) | **ManiSkill 2.52 cm EMD** | [V] |
| A6 | Analytic-test error / energy drift | MuJoCo RK4 pendulum ≤1.3e-9. **No maintained cross-engine suite** since Erez 2015 / SimBenchmark | [R4] |
| A7 | Determinism | Cross-thread bitwise: MuJoCo CPU batch API. Run-to-run on GPU: Genesis and MJX. **Cross-platform bitwise (x86 native ↔ WASM): only Rapier with enhanced-determinism** has been shown | [V], [R4] |
| B1 | Batched rendered frames/s | **Madrona >100 k FPS/GPU** (128², simple), >10 k (HSSD). ManiSkill 30 k+ RGB-D+seg (4090) | [V]/[S] |
| B2 | Photoreal labelled frames per GPU-hour | BlenderProc **≈900–3,600** RGB-D 640×480 [D from S]. Infinigen ≈0.6 1080p frames/h per box [D from S] | |
| B3 | Labelled frames per CPU-core-hour | **No published number from anyone** | — |
| B4 | Scene-generation throughput | ProcTHOR **10 k houses per hour on 4× A5000**. Infinigen Indoors 8–13 CPU-min per room | [V] |
| B5 | Cold start to first frame | Not benchmarked by anyone. Isaac Sim: minutes on first launch; MJX JIT 1–3 min | [S]/[V] |
| B6 | Install footprint / GPU need | MuJoCo 9.9 MB, CPU. Isaac Sim needs an RTX GPU with 16 GB, 32 GB RAM and ~7–8 GB of image | [V]/[S] |
| B7 | Label richness | Kubric/Infinigen/Replicator: depth, normals, seg, flow, boxes, tracks. **Physical-parameter, force, contact and counterfactual labels exist only in bespoke Kubric forks** (PhyCo, UATU) | [V] |
| B8 | User code / tokens per task | **Unmeasured anywhere** | — |

---

## 3. Where we can win, honestly

**(i) Beatable on a CPU-only box now**

1. **Labelled frames per CPU-core-hour (B3) against Kubric and BlenderProc on matched scenes.** The rivals pay for:
   - Blender start-up and scene serialization;
   - Cycles path tracing for every pass;
   - a PyBullet ↔ Blender round trip.

   An engine that emits depth, normals, instance seg, flow, contacts and forces analytically from the same scene graph needs path tracing only for RGB, so these labels are close to free. **Condition:** RGB must be quality-matched (FLIP/PSNR against a high-spp reference), not just fast.
2. **Physics-grounded labels nobody else exports natively (B7).**
   - friction, restitution, mass and stiffness per object;
   - contact events and impulses;
   - applied-force interventions and counterfactual removal (UATU-style tetrads);
   - possible/impossible pairs (IntPhys-style).

   Current papers hand-build these on Kubric. Our provenance-carrying oracle is a direct fit.
3. **Determinism (A7).** Cross-platform bitwise replay is already shown [R4]. GPU engines explicitly do not guarantee it across nworld or GPU architecture [V MJWarp docs].
4. **Cold start (B5) and install footprint (B6).** The rivals are measured in minutes and GB. A single static binary is measured in milliseconds and a few MB.
5. **Analytic accuracy with provenance (A6).** Publish the first maintained cross-engine analytic suite and win by defining it.
6. **Agent ergonomics (B8).** Tokens and turns per task. No competitor measures it.
7. **Single-env latency for small scenes.** Rapier is in the same class as MuJoCo CPU. Treat this as a draw to verify, not a claimed win: MuJoCo 4.1 just gained 1.4×.

**(ii) Beatable only with a GPU**

- **Batched rendering (B1).** To approach Madrona's 10 k–100 k FPS/GPU at 128², we would need:
  - a wgpu/Vulkan compute batch ray tracer with per-world instancing over a shared BLAS;
  - single-hit Lambertian shading plus label passes.

  Hardware RT (Vulkan RT / DXR) would be needed to approach RTX-tiled photoreal throughput.
- **Batched physics (A2–A4).** This needs a GPU solver. Rapier's `wgrapier3d` is pre-alpha [S]. Building one is a multi-year effort, and Newton/MJWarp are already 1–3 M SPS. Do not plan on it.
- **Photoreal frames per GPU-hour (B2).** This is reachable with a GPU path tracer. The yardsticks are BlenderProc (≈1–4 s/img) and Infinigen (≈1 h GPU per pair).

**(iii) Not worth contesting: interoperate instead**

- **Massively parallel RL** (MuJoCo Warp, Newton, Isaac Lab, Genesis, ManiSkill). Export **MJCF** (primary, which also gives the MuJoCo cross-check), **USD** (Newton/Isaac) and **URDF**. Let them do the 10⁶ SPS work.
- **Omniverse digital-twin and SimReady ecosystem.** Interoperate via USD.
- **Learned world-model scale** (Cosmos: 20 M hours). Instead, emit Cosmos-Transfer-ready control maps (depth, seg, edges) and LeRobot/RLDS/WebDataset shards. Be the **labelled-ground-truth source**, not the model.
- **Sim-to-real contact fidelity leadership** (A5). Rely on MuJoCo/Drake cross-checks rather than claiming it.

---

## 4. Runnable head-to-heads on a 4-core Linux CPU box (no GPU)

| # | Comparison | Protocol | Fair? |
|---|---|---|---|
| H1 | **CPU step rate vs MuJoCo 4.1** | `testspeed <model> 10000 1 0.01` (thread-0 SPS) on MuJoCo `humanoid.xml` and Menagerie models (Unitree G1, Franka Panda, ANYmal C, Shadow Hand). Load the same MJCF via `rapier3d-mjcf`. Same dt as the model's `<option timestep>`. Report SPS and contacts/step. Then a 4-thread ensemble: MuJoCo batch rollout API vs our ensemble runner | Yes if the dt matches and accuracy is reported alongside (H2). Contact models differ, so publish both |
| H2 | **Accuracy** | R4's 17 analytic tests. Erez-2015 speed–accuracy curves (self-consistency against an h = 1/64 ms reference). Energy/momentum drift on a free-floating chain. GPUSimBench's inclined-collision scene, against its real data if released [?], else against MuJoCo and Drake CPU | Yes, outcome-level per R4 |
| H3 | **Determinism** | Hash state after N steps: run-to-run, 1 vs 4 threads, debug vs release, native vs WASM (and aarch64 if available). Do the same for MuJoCo CPU | Yes |
| H4 | **Labelled frames/hour vs Kubric** | MOVi-style scene (3–10 objects on a floor, 24 frames; MOVi uses 256×256 [?]). Kubric `kubruntu` docker (Blender 2.93 + PyBullet) with Cycles CPU at fixed spp. Outputs: RGB + depth + seg + flow. We render the same scene. Report frames per core-hour **at matched FLIP/PSNR** against a 4096-spp reference | Yes. This is the flagship comparison |
| H5 | **Labelled frames/hour vs BlenderProc + Blender 5.3 (`bpy` wheel)** | BOP-style scene: 640×480, RGB-D + instance masks + 6D pose in BOP format. Cycles CPU | Yes. Note their published 1–4 s/img is on a **GPU** |
| H6 | **Cold start** | Wall-clock from process exec to (a) first physics step and (b) first labelled frame on disk. Rivals: `import mujoco` + load + step; `import bpy` + render | Yes |
| H7 | **Install footprint** | Download size and on-disk size from a clean venv or container | Yes |
| H8 | **Agent tokens/turns** | Same LLM, same task set (Mind's Eye UTOPIA's 39 tasks, or a Physion-style set). Ours: the text tool surface. Baseline: the agent writes MJCF + Python for MuJoCo | Yes if the model and budget are matched |
| — | Infinigen Indoors "Hello Room" | 8–13 CPU-min per room published | Feasible but heavy; run one seed only when the box is idle |
| ✗ | MuJoCo Warp, Newton, Isaac, Madrona, ManiSkill GPU rendering | Needs NVIDIA/RTX | **Not feasible.** Cite their published numbers. Genesis and ManiSkill CPU backends exist but are not representative |

---

## 5. What world-model training pipelines actually need

- **Formats.**
  - Short video clips (mp4) with captions, in WebDataset-style shards.
  - Robot data: LeRobot (parquet + mp4) and RLDS/Open-X [?].
  - Per-frame camera intrinsics and extrinsics.
  - Action streams for interactive models. Matrix-Game: **>2,700 h unlabelled + >1,000 h keyboard/mouse-labelled** Minecraft; v2: ~1,200 h from UE/GTA5 [S https://arxiv.org/html/2506.18701v1].
  - Control maps for Cosmos Transfer: depth, seg, lidar, pose/trajectory [S].
- **Scale.**
  - Pretraining is real video at **millions of hours** (Cosmos: 20 M h) [S]. Synthetic data is used for **post-training and probing**.
  - PhyCo: **100 k clips** of 4 s, 24 fps, 432×768. It lifted Cosmos-Predict2-2B on Physics-IQ from **27.7 to 36.3** [V https://arxiv.org/html/2604.28169].
  - UATU dataset: 20 k+ videos [V].
  - PISA: "a relatively small amount" of simulated drop videos was enough [V abstract].
- **Labels people wish they had** (all present in 2026 papers, all hand-built on Kubric):
  - continuous physical properties: friction, restitution, Neo-Hookean μ/λ, damping, applied force [V PhyCo];
  - force interventions, counterfactual object removal, synchronized multiview [V UATU];
  - per-frame 6-DoF states, collision events, material properties [V UATU];
  - pixel labels: depth, normals, flow, instance masks [V];
  - possible/impossible pairs [V IntPhys 2].
- **Gap.** The evaluation targets cover collisions, fluids, magnetism, optics and shadows (Physics-IQ) and object permanence and solidity (IntPhys 2). The best models still sit at 66/100 and ≈57 % vs 96 % for humans [V]. Rigid-body data alone covers only part of this.
- **References to beat on quality per compute:**
  - **Kubric** (de facto standard, stale);
  - **BlenderProc** (BOP);
  - **Infinigen** (photoreal ceiling, ~3.5 h per pair);
  - **Unreal Engine** (IntPhys 2: 1,416 videos in ~1 h on multiple V100s);
  - **Isaac Replicator + Cosmos Transfer** (NVIDIA's sim-to-photoreal path).

  A new engine wins if it produces **Kubric-class scenes with richer physics labels, at more frames per CPU-core-hour, bit-reproducibly, from a text request**.

---

## 6. Suggested memory items (for the main session to decide)

- Physics-IQ leaderboard top (Verified 66.10) and GPUSimBench as the independent cross-sim reference. Source: this research.
- Kubric is still the de facto physics-video generator in 2026 papers, despite Blender 2.93 / 2021 PyPI. Source: this research.
