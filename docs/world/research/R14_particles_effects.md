# R14 — Particles, fluids, smoke, cloth and other effects: state of the art, Blender's real costs, markers, and a build plan (late 2026)

Date: 2026-12-05. Web research and local reading only; nothing was built or run. Companion to PLAN §9–10, R4 (Rapier), R10 (simulators and data), R12 (render speed); their content is not repeated.

**Legend.** [V] number seen in a primary source (paper, official docs, release notes, the project's own README or post), URL inline. [S] secondary (forum, press, aggregator, tutorial) or primary text only partly visible. [?] unverified or from memory. [D] my arithmetic on [V]/[S] numbers. [E] my engineering estimate, a proposal and not a measurement. "Vendor" means the claim comes from the tool's own makers.

---

## 0. Headline

1. **Blender's effects stack is old, mostly single-machine CPU, and in transition.**
   - Mantaflow has had no planned updates since 2023; a developer said it "will be replaced eventually" (H. Goudey, https://code.blender.org/2023/06/node-tools-interface-and-baking/ [V]).
   - Blender 5.2 LTS ships an *experimental* XPBD cloth and hair system in Geometry Nodes. It has no self-collision yet (https://code.blender.org/2026/07/geometry-nodes-physics/ [V]).
   - A FLIP solver in Geometry Nodes was opened as issue #163996 in Sept 2026 and is still in progress (https://projects.blender.org/blender/blender/issues/163996 [V]).
   - "Inefficient" holds, by about one to two orders of magnitude against a GPU solver on the same box. Example: one 500k-particle, 150-frame jet took **73 min 44 s in Mantaflow (Blender 5.2, CPU) vs 2 min 10 s for a Warp GPU FLIP vs 5 min 56 s for Genesis DFSPH**, all on one RTX 3060 (https://github.com/codepawl/spume [V, vendor-run, uncontrolled]). That is 34× [D].
2. **The engine already pins a solver with soft bodies.** Rapier 0.36.0 (24 Sep 2026) added `SoftBodySet` (ropes, cloth, trimeshes, volumes), solved together with rigid bodies, contacts and joints. It also added plasticity, tearing and cutting, and an experimental FEM solver (A = M + hD + h²K) (https://github.com/dimforge/rapier/blob/master/CHANGELOG.md [V]). Cloth, rope and soft bodies are therefore mostly *integrate and validate*, not *build*.
3. **One new solver family gives the most coverage per unit of work: a sparse-grid MPM (MLS-MPM/APIC with an optional pressure projection, i.e. FLIP-on-the-same-grid).**
   - It covers liquids, sand, snow, mud, dough and jelly, with free multi-material coupling, and two-way coupling to rigid bodies through CPIC.
   - The same sparse grid then carries smoke and fire (Eulerian), volume rendering and surfacing.
   - Rapier's soft bodies cover thin things: cloth, rope, hair.
4. **A 4-core CPU is enough for previews and oracle ensembles, not for hero sims.**
   - Measured CPU MLS-MPM transfers: ≈16 M particle-substeps/s on 4 cores ([D] from Hu 2018). A 100–300k-particle pour previews in about a minute [E].
   - 1 M+ particle splashes, 256³ smoke at interactive rates and IPC-grade cloth need wgpu compute.
5. **Data consumers care about fluids.**
   - Physics-IQ has 15 of 66 scenarios in fluid dynamics and 3 in thermodynamics (combustion) (WACV'26 supplement [V]).
   - Robot benchmarks (FluidLab, PlasticineLab, SoftGym, DaXBench, ManiSkill2 soft-body) consume **per-particle state** (x, v, deformation gradient F, affine C) and material parameters. No current generator gives these with provenance from a text request.

---

## 1. Blender's effects stack and its measured costs, with comparators

| Subsystem (Blender 5.x) | Method / threading | Must bake before render? | Headless | Measured cost | Status |
|---|---|---|---|---|---|
| **Mantaflow liquid** | FLIP on a dense grid with adaptive domain; TBB/OpenMP; cores 22–65 % busy, worse with obstacles [S https://blenderartists.org/t/lets-talk-about-mantaflow/644346?page=28 , https://blenderartists.org/t/mantaflow-cpu-usage/1209651] | yes: data, then mesh, then particles are separate bakes [V manual https://docs.blender.org/manual/en/latest/physics/fluid/type/domain/cache.html] | yes (`-b` + bake ops) [?] | quick-liquid res 256, 250 frames: >8 h on i7-2700K (2018) [S]; 500k particles × 150 frames: 73.7 min on CPU, ≈17k particle-frames/s vs 577k for GPU FLIP [D from V] | no updates planned; GN replacement started [V] |
| **Mantaflow smoke/fire** | same grid, with noise up-res | yes (data, noise) | yes [?] | default cube, res 64, 250 frames ≈1 min after CFL tweaks [S forum p.47] | same |
| **Mantaflow caches** | OpenVDB (Blosc; full, half or mini precision) or .uni [V manual] | — | — | spray/foam/bubbles at res 128: ~3 GB/frame [S https://blender.stackexchange.com/questions/317303]; "Is Resumable" doubles size, noise ×2.5 [S]. FLIP Fluids add-on: 8 M particles, 1500 frames, 187.8 GB = 125 MB/frame, bake 40 s/frame on i7-7700K [D from V vendor https://blenderartists.org/t/flip-fluids-addon-a-liquid-fluid-simulation-tool-for-blender/702503?page=34] | — |
| **Legacy particles** (emitter/hair) | CPU, "not threaded" (2012) [S] | point cache | yes | 1 M spawned particles: 5.0 fps legacy vs 8.7 fps GN simulation zone [S https://blenderartists.org/t/particle-node-groups-cc0-for-simulation-nodes/1496381] | to be replaced by GN [V 2025-12-09 module meeting https://forum.blender.org/t/2025-12-09-nodes-physics-module-meeting/43637] |
| **GN simulation zones** | user-built imperative solvers; frame-sequential memory cache, can be baked | yes for random access | yes | bake RAM use far above bake size in a 2026 report [S https://blenderartists.org/t/simulation-zone-baking-memory-issue/1651264] | active |
| **Cloth (classic)** | implicit mass-spring; collision multithreaded since 2.81 [V commit 0666ece2e2f9] | point cache | yes | 12.3k verts with self-collision: **0.5 fps**, "only uses one core" (Ryzen 3700X) [S https://blender.stackexchange.com/questions/168695]. Study: 4k→16k verts gives up to 9× time; quality settings up to 6×; mostly 1–2 threads; clipping artefacts graded 3.3–5.8/10 [V https://ph.pollub.pl/index.php/jcsi/article/download/3091/3103] | maintained |
| **GN Cloth/Hair Dynamics** (5.2 LTS) | built-in XPBD Solver node; residual-error output; manual says keep substeps < 20 [V https://docs.blender.org/manual/en/latest/modeling/geometry_nodes/simulation/hair_dynamics.html] | sim zone | yes | no benchmark published | experimental; no self-collision; Jolt rigid bodies and fluid next [V] |
| **Rigid body** | Bullet; Jolt in GN in progress [V PR #145341] | point cache | yes | — | — |
| **Cycles volumes** | 5.0: null-scattering (delta tracking + telescoping transmittance + volume guiding), octree majorants; smoke rendered from NanoVDB "at some performance cost" [V https://developer.blender.org/docs/release_notes/5.0/cycles/] | — | yes | dev PR, similar look: 17.2 s → 22.2 s CPU, 4.6 → 10.9 s GPU; **GPU advantage fell from 4× to 1.7×**; octree build 0.2–0.7 s per volume per shader (M2 Ultra) [V https://projects.blender.org/blender/blender/pulls/134460]; a user cloud went from 37 s to 17.5 min, so biased marching was restored as an option [S same PR, V #146317] | — |

**Determinism in Blender:** not documented for Mantaflow or cloth [?]. Treat it as unknown.

**Comparators (late 2026)**

| Tool | Method | Measured | Agent/headless use |
|---|---|---|---|
| Houdini MPM (20.5+, OpenCL, NanoVDB sparse grid) [V https://www.sidefx.com/docs/houdini/news/20_5/mpm.html] | explicit MPM, adaptive substeps up to 10,000 | deterministic P2G became the default in 20.5.361 and is "230 % faster" on a 4090 [V changelog quoted in https://www.sidefx.com/forum/topic/99588/]; CPU vs GPU results differ [S same]; 20 M points ≈ 3 min/frame on a 3090, ~100 GB cache [S LinkedIn]; H21: surface tension, auto-sleep, re-sim at 80 M → 640 M → 1.5 B points [S https://voxelfx.fr/houdini-21-0/] | hython headless; licence |
| Houdini Pyro / FLIP | sparse Pyro (CPU), "Minimal OpenCL" | 136.6 M voxels, 1.75 s/frame on GPU (H18.5) [S SideFX gallery]; skull fire: GPU 44 s vs CPU ~5 min (3090 vs i9-10900K) [S]. Puget 2026 suite: FLIP 670k particles, Sparse Pyro 3.9 → 25.7 M active voxels, run headless [V https://www.pugetsystems.com/blog/2026/10/28/updated-houdini-benchmark-testing-methodologies/] | yes |
| EmberGen 2.0 alpha (Nov 2026) | GPU sparse smoke/fire; virtual 8192³ domain | ~1 B active voxels on 24 GB; 364.5 M active in a 1.68 B box at **3–5 fps** on an RTX 6000 (≈1.5 G voxel-steps/s [D]) [S vendor via https://digitalproduction.com/2026/12/01/embergen-2-alpha-sparse-smoke-simulation/] | **no scripting API until a Q1 2027 target** [S same] |
| LiquiGen | sparse PIC/FLIP + whitewater, real-time meshing [S https://www.cgchannel.com/2024/07/liquigen-is-now-in-public-alpha/] | no particle-rate numbers published | GUI |
| Unreal Niagara Fluids / Chaos | GPU Grid3D gas (max res 250 in Puget's test), FLIP water (beta); Chaos is "CPU-heavy" (600k cloth particles in the test) [V https://www.pugetsystems.com/pugetbench/creators/unreal-engine/] | fps not shown | editor |
| NVIDIA Flow / PhysX 5 | sparse 32×16×16 blocks, NanoVDB export [V https://nvidia-omniverse.github.io/PhysX/flow/index.html]; PBD particles need CUDA, particle cloth deprecated [V PhysX docs] | — | SDK |
| Genesis 1.5 | MPM, SPH, PBD, FEM; stable-fluid smoke solver **removed as "mostly broken"** (1.4.6) [V https://github.com/Genesis-Embodied-AI/genesis-world/releases] | v1.4.7: all solvers deterministic in deterministic mode at ~15 % cost [V same]; no published non-rigid benchmarks [S] | Python |
| Newton 1.8 | ImplicitMPM, VBD (cloth/soft/rigid), Style3D (projective-dynamics cloth), XPBD | determinism: VBD and XPBD run-to-run on the same GPU; **ImplicitMPM and Style3D not deterministic** [V https://newton-physics.github.io/newton/latest/concepts/determinism.html] | Python, NVIDIA |

---

## 2. Methods and open engines: throughput, determinism, CPU viability

| Method | Coverage | Throughput (hardware, step) | Deterministic? | Useful on 4–16 CPU cores? |
|---|---|---|---|---|
| **MLS-MPM / APIC** (Hu 2018) | liquids (weakly compressible), elastoplastic, sand (Drucker–Prager), snow (NACC), multi-material; **CPIC** gives two-way rigid coupling and cutting at ~6 % overhead [V https://yzhu.io/publication/mpmmls2018siggraph/paper.pdf] | **CPU**: 8 M particles, P2G 328 ms + G2P 163 ms on 4 threads (i7-7700K) ≈ **16 M particle-substeps/s, ~4 M per core** (transfers only) [D from V]; full scenes 1.2–5.3 M particles at 17–288 s/frame [V]. **GPU**: Taichi sand jet 3 M particles, 100 substeps in 2.2 s/frame ≈ 136 M/s [D from V https://doi.org/10.1145/3355089.3356506]; multi-GPU 1.33 M snow particles real time on 4 V100 ≈ 2.4 G/s [D from V https://arxiv.org/html/2111.00699v1]; 134 M particles < 1 min/frame on 8 GPUs [V https://doi.org/10.1145/3386569.3392442] | yes, if P2G is order-fixed or uses integer fixed-point atomics (order-independent sums); Houdini ships a deterministic P2G [V] | **yes, at preview scale** (≤ 300k particles) [E] |
| **PB-MPM** (Lewin, EA 2024) | MPM as compliant constraints; "stable at any time-step"; a dam break was stable at 30 Hz with 1 iteration where explicit needed 240 Hz [V https://dl.acm.org/doi/fullHtml/10.1145/3641233.3664323] | real time on a 32-core Threadripper with AVX2 [V]; Unity DOTS: 31,250 particles, 1 iteration, 3.43 ms on an 8-core laptop ≈ 9 M particle-iterations/s [D from V thesis https://www.fabiomangiameli.com/files/Master_Thesis_Fabio_Mangiameli.pdf]; reference implementation in WebGPU [V https://github.com/electronicarts/pbmpm] | yes (fixed-point atomics) | **yes**; the trade is artificial softness at low iteration counts [V] |
| **Implicit MPM** | stiff materials at large dt | Gao 2018 GPU: 6.9 M gelatin 6.3 s/frame, 9 M particles 21 s/frame (P6000) [V https://dl.acm.org/doi/10.1145/3272127.3275044] | — | slow |
| **FLIP/APIC (pressure projection)** | liquids, the production standard | GPU Warp FLIP: 500k particles, 150 frames in 2 min 10 s on RTX 3060 [V vendor]; Houdini FLIP 3.5–40 M particles with OpenCL [S] | CPU yes; GPU needs ordered reductions | yes, the CPU standard (Mantaflow, FLIP Fluids) |
| **SPH** (DFSPH/IISPH; SPlisHSPlasH, DualSPHysics, Salva) | liquids, multiphase; neighbour search dominates | DualSPHysics: 2.19 ms per step per M particles on one L40S ≈ **457 M particle-steps/s** [D from V https://dual.sphysics.org/8thworkshop/user/pages/03.workshop/07.programme/8DSW_multiGPU_Dominguez.pdf]; RTX 4090 = 533× a 6-core i7-8700K [V https://iberiansph2024.uvigo.es/files/Jose_Dominguez_3rdIberianSPH.pdf]; WebGPU SPH ~30k particles real time on an iGPU vs MLS-MPM 100k [V https://tympanus.net/codrops/2025/02/26/webgpu-fluid-simulations-high-performance-real-time-rendering/] | CPU yes | weak: GPU/CPU ratios of 24–533× mean CPU SPH loses to CPU MPM/FLIP at equal scale [D] |
| **XPBD (small steps)** | cloth, rope, soft, granular, PBF fluid | 150k-particle cloth, 30 substeps: 13.5 ms/frame on 2080 Ti ≈ 333 M particle-substeps/s [D from V https://mmacklin.com/smallsteps.pdf]; CPU rigid rope 3.5 ms/frame [V Müller 2020] | yes (Gauss–Seidel order fixed) | **yes** |
| **VBD / AVBD** (Chen 2024; Giles 2025) | cloth, tets, rods, rigid bodies in one primal solver | VBD: 230k verts/700k tets, 15 ms/step (4090); XPBD vs VBD on the same scene 0.32 vs 0.031 s/frame; **CPU tearing cloth 2.5k verts: 11.2 ms/step** [V https://arxiv.org/html/2403.06321v4]. AVBD: 110k blocks 3.5 ms (9.8 ms with collision detection) vs XPBD 19.5 ms; 510k blocks 10.3 vs 524.7 ms; 10k-vertex cloth + 35k jointed bodies 16 ms [V https://graphics.cs.utah.edu/research/projects/avbd/Augmented_VBD-SIGGRAPH25.pdf]; WebGPU port within ~1–1.5× of the paper on an M4 Max [S https://cdn.jsdelivr.net/npm/three-avbd@0.3.0/README.md] | yes per colour pass | yes for ≤ 20k-vertex cloth [E] |
| **IPC family** (guaranteed intersection-free) | cloth, shells, solids, rods | StiffGIPC 2.3–4.5× over GIPC (≤ 10× with affine bodies); twisted cloth + mat 70k verts, 1000 steps in 29 min (4090) [V https://arxiv.org/html/2411.06224]; barrier-free augmented-Lagrangian method up to **103×** over GIPC [V https://doi.org/10.1145/3811035]; non-distance-barrier GPU cloth "≥ 1 order" faster than fast cloth sims [V https://doi.org/10.1145/3687760] | yes on CPU | no (offline, GPU) |
| **Eulerian smoke/fire** | stable fluids + MGPCG on sparse blocks | EmberGen ≈1.5 G voxel-steps/s [D]; Houdini 136.6 M voxels at 1.75 s/frame [S] | yes on CPU | 128³ sparse yes; 256³ slow [E] |
| **DEM granular** | grains as spheres | — (not researched deeply) | yes | small counts only; MPM with Drucker–Prager is the continuum alternative |
| **Fracture** | Voronoi prefracture + breakable constraints; MPM damage (NACC/CD-MPM) | MPM concrete 93.8 M particles 3.9 min/frame on 4 GPUs [V Wang 2020] | prefracture yes | prefracture yes |

**Rust / wgpu specifically.**
- **Salva 0.11.0** (2026-11-01): DFSPH/IISPH, multiphase, elasticity, two-way coupling with Rapier [V https://github.com/dimforge/salva , crates.io].
- **wgsparkl** (WGSL MPM) added CPIC two-way coupling with Rapier in Apr 2025, including Drucker–Prager sand [V commit d857579]. It was ported to Slang as **Slosh 0.10.0** [V crates.io].
- Dimforge is now moving to rust-gpu, in **Nexus** ("rapier on the GPU"): `nexus_mpm3d` 0.7.0 has only **one-way** rigid coupling [V https://github.com/dimforge/nexus , https://dimforge.com/blog/2026/01/09/the-year-2025-in-dimforge/].
- **PhysMark** benchmarks Rapier, Nexus, Genesis, Newton and MuJoCo, including MPM elastic/sand at 512–195,112 particles [V https://github.com/dimforge/physmark]. Its results were not seen.
- WebGPU MLS-MPM demos: ~100k particles real time on an iGPU and ~300k on "decent GPUs" [V https://github.com/matsuoka-601/WebGPU-Ocean]; 1.6 M particles in a "million" branch [V https://github.com/matsuoka-601/Splash]; 400k at 75+ fps [S README https://github.com/DimitriChrysafis/3d-Volumetric-Fluid-Simulator].
- Determinism technique on WebGPU: **WGSL has only integer atomics, so P2G uses fixed-point atomicAdd** [V WebGPU-Ocean README]. Integer sums are order-independent. That gives run-to-run (and likely cross-device) determinism of the scatter at no cost [E].
- NanoVDB has a WGSL port (`pnanovdb.wgsl`); WGSL's lack of 64-bit integers makes it awkward [V https://github.com/emcfarlane/webgpu-nanovdb]. pmndrs/vdb renders NanoVDB in WGSL, MIT licence [V https://github.com/pmndrs/vdb].
- Bevy's ecosystem offers VFX particles, not physics solvers [?].

**Unified solvers.**
- Genesis: separate solvers plus couplers.
- Newton: a VBD solver "unified simulation of cloth, soft bodies, and rigid bodies" (experimental) [V].
- PhysX 5: PBD particles for fluid/granular, plus FEM deformables.
- None of these is deterministic across devices for MPM.

---

## 3. Learned physics: only where speed-up and error are both stated

| Work | Speed-up | Error | Verdict for us |
|---|---|---|---|
| MeshGraphNets (cloth, flow) [V https://arxiv.org/html/2010.03409v4] | 11–290× on GPU vs CPU solvers; 4–22× on the same CPU | rollout RMSE grows ~100× from 1-step to full trajectory (FlagSimple 1.08e-3 → 139e-3) | a prior, not ground truth |
| GNS granular (2D) [V https://dl.acm.org/doi/fullHtml/10.1145/3624062.3626082] | 165× vs parallel CPU MPM; hybrid GNS+MPM 20–24× | < 5 % particle-position error | possible ensemble pre-screen, labelled ESTIMATED |
| PAC-NeRF (differentiable MPM system ID) [V https://arxiv.org/html/2303.05512v1] | ~1.5 h per scene (3090); ~1 s per sim+render frame | torus E 1.04e6 vs 1e6; sand friction angle 36.1° vs 40°; cat E 1.6e5 vs 1e6 (6× off) | inverse problems are feasible but not reliable enough for EXACT labels |

Conclusion: learned simulators are 1–2 orders faster at a stated 5–15 % error that grows with rollout length. They contradict our provenance model unless they are labelled ESTIMATED and checked by spot re-simulation. Defer them.

---

## 4. Rendering the effects (the renderer is triangles-only today)

- **Volumes** need three things:
  1. a sparse grid;
  2. majorant bounds per block;
  3. delta/ratio tracking with emission (fire as emission scaled by temperature and a blackbody colour).

  Evidence on cost:
  - Cycles' own move to null scattering cost CPU time and halved its GPU advantage. Incoherent density reads were "2–3× slower" [V PR 134460].
  - Use ratio tracking for shadow rays. The PR shows telescoping estimation evaluated shaders ~3× more often than ratio tracking would (13.2 s vs 4.4 s) [V].
  - NanoVDB transmittance render at 1024²: 223 ms on 88 CPU threads vs 5 ms CUDA [V https://developer.nvidia.com/blog/accelerating-openvdb-on-gpus-with-nanovdb/]. The CPU path is viable for proofs.
  - Multiple scattering in dense smoke is where cost explodes, which is why Cycles users tune bias. Keep a single-scatter + emission **proof tier** and a multi-scatter **final tier**, each with its tier label [E].
  - OIDN is trained mostly on surfaces; denoising thin volumes is a known weak point [?].
- **Particles**:
  - Sand and spray: sphere primitives. Hardware ray query in wgpu does triangles; procedural AABB support is [?]. On CPU, add a sphere leaf type to the BVH [E].
  - Liquids: surfacing on the MPM grid. Use anisotropic kernels plus marching cubes (output is triangles, so the renderer needs no change), or the narrow-range screen-space filter for previews [V Splash README]. Marching cubes on the existing grid is cheap relative to the sim [E].
- **Strands**: tessellate to camera-facing ribbons or tubes first (triangles), then add a curve primitive later. Cycles uses Embree/OptiX curve primitives [?].
- **Motion blur**: particles carry v, so the renderer can sample positions at shutter time per frame. Required for film-rate splashes [E].

---

## 5. Two-way coupling and stability

- **MPM–rigid**: CPIC handles thin cutters and two-way impulses at ~6 % overhead [V Hu 2018]. wgsparkl implemented it with Rapier [V]. Nexus is still one-way [V].
- **SPH–rigid**: Salva offers two-way coupling with Rapier rigid bodies, multibodies and deformables [V].
- **Cloth on a moving character**: Rapier 0.36 soft bodies attach through clusters and deformable colliders [V changelog]. The character's skinned mesh enters as a kinematic deformable collider.
- **Stability at film rates** (24 fps = 41.7 ms/frame):
  - Explicit MPM needs many substeps (Houdini caps at 10,000 per frame for stiff materials [V]).
  - PB-MPM, VBD/AVBD and small-step XPBD are the methods stable at large dt [V].
  - Rapier's 120 Hz contacts were unstable at 4 substeps (R4). Run effects on the same substep clock as Rapier (h = 1/240–1/960) and couple at each substep [E].

---

## 6. What world-model and robotics data want

| Consumer | Effects used | State and labels exposed | Simulator |
|---|---|---|---|
| Physics-IQ (real video) | fluid dynamics 15/66 scenarios, thermodynamics 3 (combustion, melting), optics 8 [V https://openaccess.thecvf.com/content/WACV2026/supplemental/Motamed_Do_Generative_Video_WACV_2026_supplemental.pdf]; a wiki gives 42/11/6/4/3 [S, conflicting] | real continuations; sim data is for training | — |
| FluidLab (ICLR'23) | 10 tasks: pouring, latte art, ice cream, air circulation; Newtonian, non-Newtonian, smoke | per particle (x, v); gas cells (v, T); 64³ MPM grid, ~100k particles, 128³ gas grid [V https://arxiv.org/html/2303.02346v1] | MLS-MPM + Stam smoke |
| PlasticineLab | 10 tasks × 5 variants | per particle x, v, F, C; 14 ms forward, 36 ms forward+backward per step (19 substeps, 1080 Ti) [V https://arxiv.org/abs/2104.03311] | differentiable MLS-MPM |
| SoftGym | 10 tasks: pour water, cloth, rope | particle positions; ~4× real time with rendering (2080 Ti) [V https://arxiv.org/abs/2011.07215] | FleX PBD |
| DaXBench | pour water/soup, rope, cloth, T-shirt | MLS-MPM liquid/rope, mass-spring cloth [V https://arxiv.org/html/2210.13066v2] | JAX |
| ManiSkill2 soft body | Excavate, Fill, Hang, Pinch, Pour [V https://maniskill2.github.io/] | — | Warp MPM; **ManiSkill3 has none, plans Newton** [V https://github.com/mani-skill/ManiSkill/issues/1444] |
| PhyCo / UATU (R10) | Neo-Hookean μ/λ, damping, forces as labels [V via R10] | — | Kubric forks |

Labels that are valuable and rare:
- material parameters with provenance;
- per-particle F (strain) and phase;
- particle↔rigid contact impulses;
- container volumes over time;
- event times (overflow, settle, tear);
- counterfactual pairs (same seed, one parameter changed).

---

## 7. Markers table

| # | Marker | Blender value | SOTA value (holder) | Our target | Reachable on |
|---|---|---|---|---|---|
| X1 | Time to a judgeable preview, liquid splash (2 s at 24 fps) | 500k particles, 150 frames: 73.7 min (Mantaflow CPU) [V vendor-run]; res-256 quick liquid > 8 h [S] | 2 min 10 s for 500k (Warp FLIP, RTX 3060) [V vendor]; LiquiGen/EmberGen real time [S] | 250k particles ≤ 60 s on 8 cores; 1 M ≤ 30 s on a mid GPU [E] | CPU (250k) / wgpu (1 M) |
| X2 | 256³ smoke plume, 5 s | not published; res 64 × 250 frames ≈ 1 min [S] | EmberGen 364.5 M active voxels at 3–5 fps [S]; Houdini 136.6 M voxels at 1.75 s/frame [S] | sparse 128³ ≤ 60 s on 8 cores; 256³ ≤ 20 s GPU [E] | CPU (128³) / wgpu (256³) |
| X3 | MPM particle-substeps/s | — | CPU ~4 M/core (Hu 2018) [D]; 1 GPU 136 M (Taichi) [D]; DualSPHysics SPH 457 M per L40S [D] | ≥ 3 M/core f32 with deterministic P2G; ≥ 100 M on a mid GPU [E] | CPU / wgpu |
| X4 | Cloth vertices at film rate (24 fps, with self-collision) | 12.3k verts at 0.5 fps ≈ 31k vertex-steps/s [D from S]; GN XPBD has no self-collision [V] | VBD CPU 2.5k verts at 11.2 ms/step [V]; AVBD 10k cloth + 35k bodies at 16 ms GPU [V]; XPBD 150k particles at 13.5 ms GPU [V] | 20k-vertex garment on a walking character ≤ 1 s per film second on 4 cores (≈ 40 ms/frame) [E] | CPU |
| X5 | Intersection-free guarantee | none; clipping graded 3.3–5.8/10 [V] | IPC family guaranteed; StiffGIPC 2.3–4.5×, barrier-free 103× over GIPC [V] | every frame CCD-verified: report penetrating triangle pairs (target 0) and max particle depth inside rigid SDFs (≤ 0.1 dx); IPC only as an offline tier [E] | CPU verifier; IPC needs GPU |
| X6 | Determinism | undocumented [?] | Genesis deterministic mode −15 % [V]; Houdini MPM deterministic P2G but CPU ≠ GPU [V/S]; Newton MPM not deterministic [V] | bitwise across 1 vs N threads and platforms on CPU; run-to-run on GPU via fixed-point atomics [E] | CPU + wgpu |
| X7 | Cache size per frame | 100 MB–3 GB (Mantaflow) [S]; 125 MB (FLIP Fluids, 8 M particles) [D from V]; Houdini MPM 20 M points: ~100 GB for the shot, frame count not stated [S] | — | default: **no cache** (seed + checkpoint every 24 frames, re-simulate on demand); stored: ≤ 16 B/particle/frame quantized (1 M = 16 MB) [E] | CPU |
| X8 | Time to first rendered frame without a bake step | bake data → mesh → render [V manual] | EmberGen/LiquiGen live viewport [S] | simulate and render streaming in one process; first proof frame of a 1 s effect ≤ 10 s on CPU [E] | CPU |
| X9 | Volume render cost, 640×360 proof, smoke with emission | null scattering 22 s CPU / 10.9 s GPU on a dev test scene (unbiased) [V]; user cloud 17.5 min [S] | NanoVDB CUDA 5 ms transmittance at 1024² [V] | ≤ 1 s on 8 cores single-scatter proof; ≤ 0.1 s on a mid GPU [E] | CPU / wgpu |
| X10 | Labels exported | grids, meshes, positions; no stress, contact impulse or parameter provenance | FluidLab/PlasticineLab: x, v, F, C, gas v/T [V] | x, v, F, phase, material id; particle↔rigid impulses; container volume(t); event times; parameters with provenance [E] | CPU |
| X11 | Oracle answer "does it overflow / when does it settle", ensemble | not offered | Mind's-Eye-style hints (R4) | 64 low-res rollouts (≤ 30k particles) ≤ 30 s on 8 cores, Wilson CI plus resolution check at dx/2 [E] | CPU |
| X12 | Mass/volume conservation | volume loss in FLIP liquids is common lore [?] | particle methods conserve mass exactly; FLIP volume drift corrections [?] | mass exact (integer count × m); liquid volume drift ≤ 1 % over 10 s (via det F or density) [E] | CPU |
| X13 | Agent control surface | Python + GUI bakes; EmberGen API not before Q1 2027 [S] | Genesis/Newton Python APIs | one `tx` line per effect, 60–120-token `ask` answers [E] | — |

---

## 8. Ranked build plan

**Choice of solver family: both, but only one is new.**
- *Unified XPBD/VBD* (FleX-style "everything is particles + constraints") covers cloth, rope, hair and soft bodies well. Its fluids (PBF) and granular media are visibly approximate, and XPBD compliance is not a physical modulus at low iteration counts.
- *Unified MPM* covers liquids, granular media and elastoplastics with physical constitutive parameters (E, ν, friction angle, viscosity). That is what PlasticineLab, FluidLab and PAC-NeRF label. Its grid also serves smoke, surfacing and volume rendering. It handles thin cloth poorly.
- **Rapier 0.36 already provides the constraint family**: soft bodies, tearing and FEM, coupled with our rigid bodies.

So: build MPM, adopt and validate Rapier soft bodies, and share one sparse-grid substrate between MPM, smoke and rendering.

| Step | What | Size / risk | Renderer need | Contract change |
|---|---|---|---|---|
| 0 | **Effects contract**: frame contract for `particles{x, v, id, phase, mat}`, `volume{sparse grid, channels}`, `strands`; material registry with provenance; effect lints E1–E8 skeleton | S / low | none | yes, first |
| 1 | **Cloth, rope, soft props on Rapier 0.36 soft bodies**: `drape`, `hang`, `tear`; validate against analytic catenary, hanging-cloth sag, Blender XPBD and VBD numbers | S–M / med: a two-month-old API; self-collision coverage [?] | none (triangles) | soft bodies in world rules |
| 2 | **CPU sparse-grid MLS-MPM/APIC** with fixed-order or fixed-point P2G: water (weakly compressible + optional PB-MPM or pressure projection), sand (Drucker–Prager), snow/dough/jelly; one-way then CPIC two-way with Rapier | M–L (≈4–8k lines) [E] / med | marching-cubes surfacing (triangles) + spheres for grains | material parameters in world rules |
| 3 | **Effect oracle**: overflow, spill fraction, settle time, fill level, with ensembles + dx/2 and dt/2 checks | S–M / low | none | `ask` predicates |
| 4 | **Volumes in the path tracer**: own NanoVDB-layout grid (port of PNanoVDB), majorant blocks, delta/ratio tracking, emission; CPU first | M–L / med | yes | volume frame contract |
| 5 | **Smoke and fire** on the same grid (MacCormack advection, MGPCG, buoyancy, simple combustion: fuel, T, soot) | M / med | uses step 4 | `smoke`, `fire` ops |
| 6 | **wgpu compute ports** of MPM, smoke and volume tracing (fixed-point atomics) | L / high (no real GPU run yet, PLAN §9.5) | WGSL volume tracing | none |
| 7 | **Hair/strands** (Rapier rods or XPBD Cosserat), ribbons then curve primitive | M / med | strands | strand contract |
| 8 | **Destruction**: Voronoi prefracture into Rapier convex pieces + breakable joints; MPM damage later | S–M / low | none | `break` op |
| 9 | Whitewater (spray/foam/bubbles, Ihmsen-style) | S / low | spheres/points | — |
| 10 | Optional certified-contact tier (barrier-free / IPC-class cloth) | L / high | none | `certified` label |

**What a 4-core CPU can and cannot do** [E, scaled from §2].
- It can:
  - 5–20k-vertex cloth near film rate;
  - 100–300k-particle MPM/FLIP previews in about a minute;
  - sparse 128³ smoke in about a minute;
  - 64-rollout low-resolution oracle ensembles in tens of seconds;
  - single-scatter volume proofs in about a second.
- It cannot:
  - 1 M+ particle hero splashes in minutes;
  - 256³+ smoke interactively;
  - IPC-grade 100k-vertex cloth;
  - converged multiple-scattering clouds quickly.
- What moves to wgpu: P2G/G2P and grid updates, the smoke pressure solve, and volume tracing. This is the same split Dimforge uses (wgsparkl/Nexus).

---

## 9. Agent-facing design

**Requests (one `tx` line each).**
- `pour{what: water, from: kettle.spout, into: glass, volume_l: 0.3, rate_l_s: 0.1}`
- `smoke{from: chimney.top, rate: low, temp_c: 120}`
- `cloth{tablecloth, on: table, size_m: [1.8, 1.2], fabric: cotton}`
- `pile{sand, at: tray, mass_kg: 2}`
- `break{vase, by: impact}`

The engine resolves names to geometry (spout = emitter disc, glass = container with an exact interior volume from the R4 mass oracle) and chooses resolution from a quality tier (`proof | final`). It returns the chosen dx and particle count.

**Materials with provenance.** Each named material expands to parameters, each with a label:
- `water@20°C`:
  - ρ = 998 kg/m³, μ = 1.0 mPa·s, σ = 72.8 mN/m — **EXACT (handbook table)** [? not re-checked];
  - bulk modulus — **MODELLED**: reduced to set an artificial sound speed for the CFL, stated with its compressibility error.
- `sand`: friction angle 30–35° — **ESTIMATED range** [?]; sampled per seed.
- `cotton`: stretch/bend compliance — **ESTIMATED**, fitted to a drape test.

Every exported label carries `{value, unit, provenance, source}`.

**Oracle answers.** For "Does the glass overflow?":
1. **Exact** first: poured volume vs the glass's exact interior capacity.
2. Then **simulated**: ensemble spill fraction, `p(spill > 1 ml)` with a Wilson CI, plus `sensitivity`, `dx_check` (re-run at dx/2) and `dt_check`.

"How long until the sand settles?" returns the median and CI of the time at which kinetic energy falls below a threshold. Answers use R4's one-line JSON format, with `provenance: SIMULATED` and `engine: mpm@cpu/proof(dx=…)`.

**Effect verifier (lints).**
- **E1 mass**: particle mass is exact; liquid volume drift ≤ 1 %.
- **E2 penetration**: particles inside rigid SDFs; cloth triangle–triangle intersections.
- **E3 energy**: no gain beyond the work input; KE spikes.
- **E4 CFL**: max |v|·dt/dx ≤ C.
- **E5 material condition**: dt ≤ dx/c_elastic.
- **E6 NaN/escape**: particles outside the domain.
- **E7 resolution**: features thinner than 2dx flagged.
- **E8 coupling**: impulse to rigid bodies = −Δp of particles.
- **E9 render consistency**: surfaced mesh volume vs particle volume within ±3 %.

Failures come back as `tx`'s unmet-item list (PLAN §10.5).

---

## 10. What not to build, and what to delegate

**Do not build:**
- a node-graph VFX authoring tool;
- hero-scale (> 10 M particle) solvers;
- spectral oceans;
- full combustion chemistry;
- IPC as the default contact model;
- learned surrogates as ground truth;
- GPU-only paths that break the CPU/no-GPU promise (D3).

**Delegate:**
- **Out**: export particles and meshes as Alembic/USD points, volumes as NanoVDB (.nvdb, simple to write) or OpenVDB via a C++ shim, so Houdini (MPM/FLIP/Pyro), EmberGen or Blender can do hero re-sims and final looks.
- **In**: import VDB/Alembic caches as `Provenance::Imported`.
- **Reuse**: Rapier soft bodies (do not write a cloth solver), and Salva only as an SPH cross-check.
- **Watch**: Nexus/Slosh for a maintained Rust GPU MPM. Adopting them later may beat porting our own.

---

## 11. Memory candidates (for the main session; source: this research)

- Rapier 0.36.0 (already pinned) includes soft bodies (cloth, rope, volumes, tearing) and an experimental FEM solver. Check it before building cloth. Source: Rapier CHANGELOG.
- Blender 5.2 LTS cloth/hair are experimental GN XPBD with no self-collision; GN FLIP is in progress; Mantaflow is frozen. Source: code.blender.org, July 2026.
- One measured Blender-vs-GPU liquid data point: Mantaflow 73.7 min vs 2.2 min (Warp FLIP), 500k particles, 150 frames, RTX 3060. Source: codepawl/spume README (vendor-run).
