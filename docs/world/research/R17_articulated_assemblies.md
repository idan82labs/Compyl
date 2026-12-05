# R17 — Articulated assemblies: agent-created mechanisms, correct motion, density at scale

Research date: 2026-12-05. Convention: **[P]** = published or measured, with source and date. **[I]** = my inference or calculation; treat it as a hypothesis to test. Many 2026 items are arXiv preprints that have not been peer reviewed, and their model names (for example "gpt-6-astra" or "Claude Fable 5") are given exactly as the papers print them.

---

## 1. Agents and LLMs creating articulated objects: state of the art

### 1.1 Reconstruction or "articulate this mesh" (PartNet-Mobility protocol)

| System | Input → output | Joints | Best reported numbers [P] | Runs on |
|---|---|---|---|---|
| **URDFormer** (2024) | image → URDF (discretised boxes) | revolute, prismatic | All-class joint success 8.7–12.2% for URDFormer and Real2Code variants under the Articulate-Anything protocol; physical executability 24% (URDF-Anything Table 3) | GPU model |
| **Real2Code** (ICLR 2025) | multi-view RGB → OBBs → fine-tuned CodeLlama-7B → MJCF Python | rev., prism. | Joints are predicted by *choosing an OBB axis and edge* (classification, not regression). Type accuracy 0.97 on 4–5-part objects; extrapolates to 10 parts (15 with GT boxes); training sequences **<800 tokens for up to 7 parts**. Regressing coordinates was clearly worse. https://proceedings.iclr.cc/paper_files/paper/2025/file/028fcbcf85435d39a40c4d61b42c99a4-Paper-Conference.pdf | GPU (7B LLM) |
| **Articulate-Anything** (ICLR 2025) | text/image/video → Python → URDF; mesh retrieval; VLM actor-critic (Gemini Flash-1.5) | rev., prism. | **75%** joint success vs 8.7–12.2% for baselines. Thresholds: 50 mm and 0.25 rad. Mean axis error 0.141 rad, origin error 0.200 m. The critic loop adds +5.8 pts (links) and +2.4 pts (joints). Not equal-input: only it receives video. https://proceedings.iclr.cc/paper_files/paper/2025/file/2c8047bf3ed8ef6905351608d641f02f-Paper-Conference.pdf | hosted VLM + CPU PyBullet |
| **Articulate AnyMesh** (CoRL 2025) | any mesh → PartSlip++ segmentation → GPT-4o visual prompting on numbered candidate hinge points | rev., prism. | Axis error ID/OOD **6.3°/6.6°**; position error 0.076/0.083, vs Real2Code 24.0° OOD. https://arxiv.org/html/2502.02590v2 | hosted GPT-4o + GPU segmentation |
| **URDF-Anything** (NeurIPS 2025) | point cloud + text → 3D MLLM → JSON → URDF | rev., prism. | Type error 0.008, axis 0.132 rad, origin 0.164. **Physical executability 78%** (ID 86%, OOD 71%) vs Articulate-Anything 52%, Real2Code 41%, URDFormer 24%. Of failures, 21% are wrong joint parameters and 1% JSON errors; inference ≈13 s. https://proceedings.neurips.cc/paper_files/paper/2025/file/88445acb45c922bdb06952e31f8a60ec-Paper-Conference.pdf | GPU |
| **ArtLLM** (CVPR 2026) | mesh/point cloud → 3D LLM → parts and joints → Hunyuan3D geometry | rev., prism. | Type accuracy 0.908, axis error 0.127, pivot error 0.080, graph accuracy 0.774, **19 s** vs Articulate-Anything 522 s. Trained on 20,673 objects (PartNet-Mobility, PhysX3D, Infinite-Mobility). https://openaccess.thecvf.com/content/CVPR2026/papers/Wang_ArtLLM_Generating_Articulated_Assets_via_3D_LLM_CVPR_2026_paper.pdf | GPU |
| **DreamArt** (2025) | single image → video diffusion of the motion → dual-quaternion fit | rev., prism., one movable part | Image and video metrics only; no joint-error table found. https://arxiv.org/html/2507.05763 | GPU |
| **PhysX-3D / PhysXGen** (NeurIPS 2025) | image → TRELLIS-based geometry plus physics (scale, material, affordance, kinematics) | prism., rev., "hinge" (hose), combined rev+prism | PhysXNet has 26K objects; PhysXNet-XL 6M procedural. Kinematic COV 0.33, MMD 0.08. Licence: ShapeNet terms (data), S-Lab (code). https://proceedings.neurips.cc/paper_files/paper/2025/file/86beeac1799c083e4597d4aa17385a25-Paper-Conference.pdf, https://huggingface.co/datasets/Caoza/PhysX-3D | GPU |

### 1.2 Generative or procedural (no target object)

- **NAP** (2023) and **CAGE** (CVPR 2024): diffusion over articulation graphs. NAP's edges are screws in Plücker coordinates and it **assumes no kinematic loops** (https://doi.org/10.48550/arxiv.2305.16315). In the Kinematic Kitbashing comparison, CAGE's sibling-part overlap (AOR) is 1.1% and NAP's 3.5% (below).
- **SINGAPO** (ICLR 2025), **MeshArt** (CVPR 2025, +57.1% structure coverage) and **ArtFormer** (CVPR 2025) are all trained on PartNet-Mobility, tree-only, revolute and prismatic. ArtFormer defines **POR**, the mean part-pair volume IoU over 10 sampled joint states: ArtFormer 0.709×10⁻², CAGE 0.251×10⁻² (https://openaccess.thecvf.com/content/CVPR2025/papers/Su_ArtFormer_Controllable_Generation_of_Diverse_3D_Articulated_Objects_CVPR_2025_paper.pdf).
- **Infinigen-Sim / Infinigen-Articulated** (2025): Blender geometry-node joint nodes (hinge, sliding), with export to **URDF, MJCF and USD** and CoACD collision meshes. 18 categories (https://arxiv.org/abs/2505.10755). A real-door policy trained on 300+ generated doors succeeded 7/10; PartNet-trained succeeded 0/10 (https://arxiv.org/html/2505.10755v2). Runs on CPU in Blender.
- **Infinite Mobility** (2025): 22 hand-written probabilistic programs, **0.46 s per object** vs NAP 2.04 s and CAGE 1.96 s. Human raters preferred it or judged it equal to PartNet-Mobility in about 95% of comparisons; average joint count 12.32 vs 5.91. Notably it **adds a 2% gap between jointed parts** because touching parts cause simulator collisions (https://arxiv.org/html/2503.13424).
- **Kinematic Kitbashing** (SIGGRAPH 2026): retargets parts with a vector-distance-field energy integrated over the range of motion. Results: Rooted 100%, Stable 96.9%, **AOR 0.1%** (CAGE 1.1%, NAP 3.5%) (https://arxiv.org/html/2510.13048v3).

### 1.3 LLM agents that write programs for articulated objects (the closest analogue to this engine)

- **Articraft** (May 2026): the agent writes one `model.py` against an SDK with named `Part`s, revolute, prismatic, continuous and fixed joints, CadQuery and high-level generators (hinges, wheels, panels), plus agent-written `run_tests()` checks such as `expect_contact`, `expect_within` and `allow_overlap`. The harness checks for disconnected and overlapping parts. **$1.14 per attempt, mean 16.8 turns, 91.8% of 10,909 assets kept after manual rating.** In the user study, raw GPT-5.5 asked for URDF ranked second to last, while the same model with the SDK and harness ranked top (https://arxiv.org/html/2605.15187).
- **MARC** (Oct 2026): an executable kinematic graph with **sockets (local attachment frames), loop closures and joint-coordinate couplings**, a numerical follower-motion solver, and error reports localised to a body, joint or socket. It was tested on 20 hard mechanisms (scissor and parallelogram linkages, closed chains, gear trains). Results: Kimi-K3 with the harness reaches **60% overall success and 67.8% valid-motion coverage**; the same model by direct API scores **0%**. GPT-6 Astra goes from 31.6% to 100% (19 objects). Articraft on the same set reaches 0% valid-motion coverage (https://doi.org/10.48550/arxiv.2610.33060).
- **Procedura** (Aug 2026): OpenSCAD programs with a mate-driven build, union-find connectivity checks, and Isaac Sim validation. Of 18 articulated objects, 14 passed every dynamics phase; the 4 failures were 1 asset that did not load and 3 actuators that never moved (https://arxiv.org/abs/2608.26238).
- **LMBuild** (ICLR 2027 submission): 200 core tasks across 30 systems. The best kinematics score (A.3) is **42.7** and the best simulated operability **22.1**. Among the closed models' failed motion targets, **57% lack the moving component and 17% have the part but no joint**. Closed models succeed on 95.7% of part-creation calls, open models on 51.7%. Spelling out functional requirements added +12.0 to operability, while two revision rounds added only ≈2 (https://lumos-jiateng.github.io/LMBuild/, https://acceptodds.com/papers/iclr2027-27494).

### 1.4 CAD assemblies with mates

- **JoinABLe** (CVPR 2022): **79.5%** joint accuracy vs **80%** for humans on Fusion 360 Gallery pairs. Axis prediction reaches 62.2% (humans 69%). Parts without holes are much harder: humans get 58% on test and 7.7% on the uniform set (https://github.com/AutodeskAILab/JoinABLe, CVPR supplement).
- **AutoMate** (SIGGRAPH Asia 2021): mate-completion suggestions with **72.2%** accuracy (https://grail.cs.washington.edu/projects/automate/).
- **MUSE** (Oct 2026), 106 multi-component B-Rep assemblies. "Joint success" (passing all five checks) is gpt-6-astra **57.6%**, gpt-5.5 34.9%, claude-opus-4.7 23.6%, gemini-3.1-pro 22.6%, and the best open model (glm-5.1) 15.1%, even though code execution succeeds 76–99% of the time (https://arxiv.org/html/2605.28579v3).
- **Workflow-CAD** (2026), assembly track: 50 tasks, 629 components, transmissions and closed-loop linkages with 1–4 DoF. Pass@1: **0.50** (Workflow-CAD), 0.28 (CADDesigner), **0.22 human** (trained mechanical engineering graduate students, 2 h limit), 0.00 (atomic API). Cost: **2.69M tokens per assembly task** (https://workflowcad.github.io/static/pdf/Workflow-CAD_paper.pdf).
- **AssemCAD** (Jul 2026): a port- and mate-based library with deterministic mate transforms and B-Rep interface checks. 89.2% executable and 87.5% structure preserved vs GPT-5.5 at 79.2% and 66.7% (https://www.alphaxiv.org/abs/2607.05123).
- **Hephaestus-CCX** (May 2026): FEA-graded multi-part STEP files; Codex (GPT-5.5) and Claude Code (Opus-4.7) made **0 strict passes on the first attempt** (https://arxiv.org/html/2605.17448v2). **ArtifactArena** (Oct 2026): MJCF robots qualified at 91% down to 2% by model (https://arxiv.org/html/2610.06511). **AID-SR** (RSS 2026): one-shot GPT-5 MuJoCo scenes were valid "nearly 0%" of the time; with simulator feedback, 96.2% at 0.9–2.6×10⁵ tokens per design (https://roboticsproceedings.org/rss22/p194.pdf).

### 1.5 Recurring failure modes and physical validity

**[P]**
- Wrong joint type is the dominant baseline failure: 43.9–59.1% for URDFormer and Real2Code (Articulate-Anything Fig. 8).
- Wrong axis or origin is the leading cause of non-executable URDFs (URDF-Anything §A.5).
- The moving part is missing entirely in most LMBuild failures.
- Followers respond but break closure or collide: MARC's lamp pivots separate; the folding desk and excavator interfere.
- Parts that touch at rest cause collisions in simulation (Infinite Mobility).

**[P] The fraction that is physically valid through the range of motion** depends on the benchmark:
- 78% (URDF-Anything, simple cabinets)
- 14/18 (Procedura)
- 60–100% (MARC with harness) vs 0–31.6% (direct)
- ≤22.1% (LMBuild operability)
- AOR or POR overlap at sampled poses: 0.1–3.5%

**[I]** No paper reports interpenetration integrated over the *continuous* range of motion for mechanisms with gears or closed loops. Everyone samples 10 or so poses.

---

## 2. Which representation is cheapest and most reliable for a model to write?

**[P] Evidence by representation:**
- **Raw URDF or MJCF written one-shot is weak**: raw GPT-5.5 → URDF ranks second to last (Articraft); MARC direct-API 0–31.6%; one-shot MJCF nearly 0% valid (AID-SR).
- **A domain SDK with feedback, compiled to URDF/MJCF/USD, wins every time**: Articraft, MARC, Procedura, AssemCAD, Workflow-CAD, Infinigen-Sim.
- **Selection beats regression**: Real2Code's axis/edge choice beats coordinates; Articulate AnyMesh has the VLM pick numbered points.
- **Named local frames (ports, sockets, mate connectors) plus mates** is the design of Onshape, AssemCAD and MARC.
- **Tokens by representation: not found** head-to-head. LMBuild's tool calls used fewer output tokens than native CAD scripts (9.4k vs 16.4k, GPT-5.6 Sol), and open models hit the 60-min limit in 79 of 200 native-CAD episodes.
- **[I]** MJCF's `<default>` classes and nested bodies make it roughly 1.5–3× more compact than URDF for the same tree. Only MJCF couples joints (equality and tendon); URDF has only `<mimic>`.

**How CAD expresses couplings [P]:**
- **Onshape mates:** fastened, revolute, slider, planar, cylindrical, pin-slot, ball, parallel, tangent, width, each placed between two **mate connectors** (local frames). **Relations** couple mates: gear, rack-and-pinion (distance per revolution), screw (within one cylindrical mate), linear (https://cad.onshape.com/help/Content/Assembly/relations.htm, https://cad.onshape.com/help/Content/Assembly/mates.htm).
- **FreeCAD 1.x Assembly** uses OndselSolver (**LGPL-2.1**). Joints: fixed, revolute, cylindrical, slider, ball, rack-and-pinion, screw, gears, belt, angle, parallel, perpendicular (https://www.ondsel.com/handbook/Operation/freecad-contributions/, https://github.com/Ondsel-Development/OndselSolver/blob/main/LICENSE).
- **SolveSpace** is GPLv3+, which Ondsel calls incompatible with LGPL embedding (https://www.ondsel.com/blog/default-assembly-workbench-7/).
- **SolidWorks** "mechanical mates" (cam, gear, rack-pinion, screw, hinge, slot, universal) and **Fusion** joints plus "motion links": from memory, **not re-verified** in this session.

**[I] A mate solver needs** a frame-and-constraint graph; position-level residuals (coincident points, aligned axes, scalar relations g(q₁,q₂)=0); Newton or Levenberg–Marquardt with rank-revealing QR or SVD to report redundant and over- or under-constrained mates; continuation from the previous pose so a four-bar never flips assembly branch; and a Grübler–Kutzbach DoF pre-check. In a related study, LLM agents diagnosed over-constraint (56.3%) and under-constraint (35.6%) in linkages when given symbolic simulator feedback (https://arxiv.org/abs/2604.27962).

---

## 3. Simulating mechanisms correctly

### 3.1 What each engine supports [P]

- **Rapier 0.36.x** (docs.rs shows 0.36.1, 2026-10-04):
  - Joints: fixed, revolute, prismatic, spherical, rope, spring; free, cartesian, planar, cylindrical, pin-slot, rectangular and universal through `GenericJoint`.
  - PD motors (position or velocity targets) and limits (https://rapier.rs/docs/user_guides/rust/joints).
  - **Impulse joints**: constraint-based, any graph, "can be violated if the solver does not converge". **Multibody joints**: reduced coordinates, "cannot be violated", **tree only**. Loops: a spanning-tree multibody plus impulse joints closing the loop (https://rapier.rs/docs/user_guides/rust/joint_constraints).
  - v0.34 (2026-07-04): per-DoF armature, MuJoCo-style springs, **holonomic DoF coupling**, and a fix to the loop-closing coupling term. v0.36: `Multibody::add_dof_coupling` enforces **q₂ = coeff·q₁ + offset as a velocity-level equality each step**, within one multibody only (https://docs.rs/rapier3d/latest/rapier3d/dynamics/struct.Multibody.html).
  - v0.35.0-beta: `enhanced-determinism` + `parallel` are bitwise-identical for any thread count. v0.33–0.34: pure-Rust **MJCF** (including tendons and equality) and URDF loaders.
  - No gear, cam or belt primitives; nothing on drift (https://raw.githubusercontent.com/dimforge/rapier/master/CHANGELOG.md).
- **MuJoCo**:
  - Equality constraints: `connect` (a ball joint outside the tree, used for loop closure), `weld`, `joint` (joint₁ is a **quartic polynomial** of joint₂: gears, or nonlinear cams approximated by the polynomial), `tendon` (polynomial between tendon lengths), and `flex`.
  - A **fixed tendon** is a linear combination of joint positions (differentials, belts).
  - All constraints are soft (solref and solimp) (https://mujoco.readthedocs.io/en/stable/XMLreference.html).
- **Drake**:
  - `AddCouplerConstraint` (q₀ = ρq₁ + Δq), distance, ball and weld constraints.
  - Automatic loop breaking splits a link into primary and shadow links and welds them.
  - Requires SAP (discrete) or the CENIC integrator (https://drake.mit.edu/doxygen_cxx/classdrake_1_1multibody_1_1_multibody_plant.html).
- **PhysX 5 / Isaac**:
  - Articulations must be trees; a loop is closed by marking one joint "exclude from articulation", and "it is the joint that accumulates the most error".
  - **Mimic joints**: q_A + G·q_B + γ = 0 (gears, rack-pinion, differentials). Limits and contacts are processed after mimic joints, so mimic constraints yield first (https://nvidia-omniverse.github.io/PhysX/physx/latest/docs/Articulations.html, https://docs.isaacsim.omniverse.nvidia.com/latest/robot_setup_tutorials/rig_closed_loop_structures.html).
- **Chrono** (BSD-3): `ChLinkLockGear` (ratio, pressure angle, helix angle, epicyclic, phase enforcement), `ChLinkLockPulley` (belt), `ChLinkMateRackPinion`, point-on-spline, screw, Oldham, universal and more. HHT index-3 DAE solver with projection against drift, plus static and inverse-kinematics solvers. Chrono warns that phase tracking "might be affected by loss of numerical precision after few thousands of revolutions" (https://api.projectchrono.org/links.html, https://api.projectchrono.org/classchrono_1_1_ch_link_lock_pulley.html).
- **Bullet** `btMultiBodyGearConstraint`: from memory, **not re-verified**.
- **MBDyn** licence (GPL): **not verified**.
- **Accuracy and drift numbers:** no engine documentation or paper I found reports loop-closure drift in metres per revolution (**not found**).

### 3.2 Kinematic vs dynamic [I]

A gearbox, clock, engine valvetrain or robot pose for *animation and rendering* is a **kinematic** problem: solve q_followers(q_drivers) by position-level Newton on the closure and coupling equations each frame. This is deterministic, drift-free (residual about 1e-12 in f64), cheap (dozens of DoF), and directly checkable against closed forms.

Use **dynamics** (Rapier) only when forces matter: impacts, contact-driven escapements, toppling, a vehicle on terrain, robot control. Even then, couple the two:
- Drivers come from motors.
- The multibody spanning tree comes from the mate graph.
- Couplings become Rapier DoF couplings.
- Loop closures become impulse joints.
- A position-level residual monitor reports drift against the kinematic solution.

Because Rapier's couplings are velocity-level, expect slow position drift in gear phase. Measure it and project or re-phase at intervals, as Chrono's `SetEnforcePhase` does.

### 3.3 A test suite with closed forms [P, textbook kinematics]

| Case | Closed form / invariant | Assert |
|---|---|---|
| Slider-crank (r, l) | x(θ) = r cosθ + √(l² − r² sin²θ) | piston position over 1 rev; TDC/BDC = l ± r |
| Four-bar (s, l, p, q) | Grashof s+l ≤ p+q ⇒ crank-rocker; Freudenstein K₁cosφ − K₂cosψ + K₃ = cos(φ−ψ); coupler curve is a sextic; three Roberts–Chebyshev cognates trace the same curve | output angle vs input; no branch flip |
| Gear train | ω_out/ω_in = Π(−Z_driver/Z_driven); internal gear changes the sign | ratio after 10⁴ rev; phase drift |
| Planetary (Willis) | (ω_s − ω_c)/(ω_r − ω_c) = −Z_r/Z_s | each member fixed in turn |
| Rack-pinion / screw | x = rθ; x = Lθ/2π | travel per rev |
| Geneva, n slots | λ = sin(π/n); tanβ = λ sinα/(1 − λ cosα); index 2π/n per rev; dwell fraction (n+2)/2n | dwell and index angles |
| Cam (rise h over β) | harmonic s = h/2·(1 − cos πθ/β); cycloidal s = h(θ/β − sin(2πθ/β)/2π) | follower lift table |
| Hooke joint | ω₂/ω₁ = cosβ/(1 − sin²β cos²θ₁) | velocity ripple |
| Pendulum / chain | small-angle T = 2π√(L/g); energy conservation for an n-link chain with no damping | period, energy drift per 10⁴ steps |
| Belt | ω₂/ω₁ = r₁/r₂ (crossed: negative) | ratio, direction |

---

## 4. Datasets and benchmarks

| Set | Size | Licence / access | Use as held-out test |
|---|---|---|---|
| PartNet-Mobility (SAPIEN) | 2,346 objects, 46 categories, 14,068 movable parts; hinge, slider, screw; tree only | **Non-commercial research; HF gated approval** (academic email favoured; manual review otherwise) https://huggingface.co/datasets/sapien-sim/PartNetMobility, https://arxiv.org/abs/2003.08515 | the standard for "same object" (ID, AID, joint errors); everyone's training set, so contamination risk |
| GAPartNet | 1,166 objects, 8,489 parts, 27 categories | CC BY-NC 4.0, form https://github.com/PKU-EPIC/GAPartNet | part poses |
| AKB-48 | 2,037 real scanned objects, 48 categories, about 63K vertices each | paper CC BY 4.0; dataset licence **not verified** https://arxiv.org/abs/2202.08432 | real geometry |
| ArtVIP | paper: 992 assets, 2,156 prismatic and 1,809 revolute joints, USD; HF card v1.3: 476 | HF; licence field blank on the card https://huggingface.co/datasets/X-Humanoid/ArtVIP | physics-tuned, Isaac Sim 5.0 |
| PhysXNet / -XL | 26K / 6M | ShapeNet terms | physical attributes |
| Articraft-10K | 10,018 agent-built URDFs | **not verified** | agent-style programs |
| Fusion 360 Gallery Assembly | 8,251 assemblies, 154,468 parts; joint set 32,148 joints / 23,029 parts | non-commercial research https://github.com/AutodeskAILab/Fusion360GalleryDataset | mate prediction |
| AutoMate | 255,211 assemblies, 451,967 parts, 1,292,016 mates (Onshape), STEP and Parasolid, 35 GB | Dryad https://datadryad.org/dataset/doi:10.5061/dryad.2547d7wvw (Dryad default is CC0; **not verified for this item**) | mates, including Onshape types |
| MUSE (106), Workflow-CAD assembly (50 tasks, 629 components), AssemBench (120), LMBuild (200 / 2,549), MARC test set (20), MechBench-36, P3D-Bench (203) | | per project pages | **agent assembly benchmarks; Workflow-CAD's motion check (single rotary input, interference, drift) is the closest to "does it move correctly"** |
| MuJoCo Menagerie | robots in MJCF; per-model licences | **not re-verified** | robot kinematics regression |

**[I]** For "is it the same object", use PartNet-Mobility plus an AKB-48 or ArtVIP slice, scored with SINGAPO-style per-part Hungarian matching (gIoU, centroid distance, Chamfer) across sampled states, plus joint type, axis and origin error at the Articulate-Anything thresholds (50 mm, 0.25 rad). For "does it move correctly", none of these sets contains gears or closed loops. Build the analytic suite in §3.3 and mirror Workflow-CAD's protocol: drive the input, measure trajectories, interference and drift.

---

## 5. High geometric density

**[P]**
- **Instancing and two-level BVH.**
  - Moana Island in pbrt-v4: **39,270,497 instances**, 45.5 GB peak. At render start: BVH 13.5 GB, transforms 5.5 GB, vertex buffers 5.25 GB, triangles 1.2 GB. An unused 696-byte `AnimatedTransform` per instance once cost 25.4 GB (https://pharr.org/matt/blog/2021/04/02/moana-island-pbrt-fool-me-once).
  - Embree two-level builds run at **66–140 Mprim/s vs 34–43** for one flat BVH. Render speed is 1.2–2.1× lower unless re-braided (Xeon, 36 cores; https://www.embree.org/papers/2017-HPG-openmerge.pdf). A flat BVH for the 522M-triangle Trees scene exceeded 64 GB.
  - Cycles builds a two-level BVH per mesh and refits when topology is unchanged (https://developer.blender.org/docs/features/cycles/bvh/).
- **Bytes per triangle in Embree** (CLBVH paper, Boeing scene, ~330–350M triangles; https://www.embree.org/papers/2018-HPG-compressedleafbvh.pdf):

  | Embree configuration | Total memory | Bytes per triangle **[I]** | Throughput |
  |---|---|---|---|
  | Fast | 24,074 MB | ≈70 | 111 MRays/s |
  | Least memory | 12,238 MB | ≈36 | 68 MRays/s |
  | CLBVH-compact | 8,782 MB | ≈26 | 63 MRays/s |

  All on 2×28-core Xeons with an 8-bounce diffuse path tracer, i.e. about **2 MRays/s per core**.
- **Embree build rates on a 4-core Haswell** (2014): binned SAH **5–7 M tris/s**, Morton **30–34 M tris/s** (https://www.sci.utah.edu/~wald/Publications/2014/embree/embree.pdf).
- **Cycles memory.**
  - A Blender developer estimated 171M triangles ≈ 7.8 GB of geometry (≈46 B per triangle), with the BVH "more than double" that (quoted second-hand: https://blenderartists.org/t/cycles-uses-a-lot-of-vram-no/1416281).
  - Compact Embree saves 0–12% (Victor scene 6.5 vs 7.4 GB; https://archive.blender.org/developer/differential/0013/0013592/index.html).
- **Blender object counts.** Depsgraph evaluation of 30k cubes takes 1.16 s (2025-04, https://projects.blender.org/blender/blender/pulls/137303); building it for 60k objects takes 1.29 s (https://projects.blender.org/blender/blender/pulls/137737). 60k cubes sharing one mesh draw at 11–17 fps in the viewport. Production users run 200k–500k objects, but per-object modifiers multiply evaluated meshes (a 98k-object regression; https://projects.blender.org/blender/blender/issues/126391). The draw manager uploads 272 B per object (https://projects.blender.org/blender/blender/issues/113771).
- **Nanite**: a crack-free DAG of ≤128-triangle clusters; 16M-instance cap; rigid transforms plus limited WPO; **no morph targets**. Skinned Nanite has existed since UE 5.5 (`r.Nanite.AllowSkinnedMeshes`), but Epic said in Aug 2026 it still lacks morphs, cloth and grooms, with "progress by Q1'27" (https://dev.epicgames.com/documentation/pl-pl/unreal-engine/nanite-virtualized-geometry-in-unreal-engine, https://forums.unrealengine.com/t/status-of-skinned-meshes-and-metahuman-and-nanite-support/2835575).
- **meshoptimizer** (MIT): v1.0 ships `clusterlod.h`. Simplification is about 3M tris/s (regular) and 20M tris/s (sloppy), per DeepWiki — **secondary source**. The Zorah scene (1.64B triangles) builds its DAG in **2 min 35 s on 16 cores**, about 10.6M tris/s and 45 GB peak. A DAG doubles the triangle count. Meshlet index compression reaches **≈6.5 bits per triangle** (https://zeux.io/2025/09/30/billions-of-triangles-in-minutes/, https://zeux.io/2026/09/30/billions-of-triangles-redux/, https://meshoptimizer.org/v1.html).
- **Micro-geometry on the GPU.** RTX Mega Geometry and OptiX 9 cluster acceleration structures make GAS builds "10x–100x faster" for animated or tessellated clusters. These are GPU-only (https://developer.nvidia.com/blog/fast-ray-tracing-of-dynamic-scenes-using-nvidia-optix-9-and-nvidia-rtx-mega-geometry/).
- **Collision proxies.**

  | Method | Licence | Hulls per part, PartNet-Mobility | Time per mesh, single thread |
  |---|---|---|---|
  | CoACD | MIT per repo, **not re-verified** | 20.1 | 253 s |
  | V-HACD | BSD-3, **not re-verified** | 44.6 | 206 s |

  Source: https://arxiv.org/pdf/2205.02961. Later timings on a 64-core machine give V-HACD about 5 s per part and CoACD 25–65 s at a 5–10% threshold (https://dl.acm.org/doi/fullHtml/10.1145/3641519.3657479).
- **Contact cost** for hundreds of moving parts on CPU: **not found** as a published figure. Rapier 0.35 reports an 18–90× speed-up for one body carrying 2,210 colliders.

**[I] A 4-core CPU path tracer** can expect about 4–8 MRays/s incoherent with Embree-class f32 kernels (1080p, 64 spp, 4 bounces ≈ 0.5 G rays ≈ 1–2 min); binned-SAH builds at about 5–10 M tris/s; 40–70 B per unique triangle and about 64–100 B per instance. So 10⁷ unique plus 10⁹ instanced triangles fits in 16–32 GB; 10⁹ *unique* does not. Rigid mechanisms suit this well: each frame rebuilds only the top level over N part instances (about 1 ms for 10⁴ parts), with no BLAS rebuild.

---

## 6. Dense articulated figures

**[P]**
- **Auto-rigging accuracy:**
  - **UniRig** (SIGGRAPH 2025, MIT): J2J 0.0101 on Mixamo vs RigNet 0.1022; 1–5 s per model, but needs a CUDA GPU with ≥8 GB (https://arxiv.org/html/2504.12451, https://github.com/VAST-AI-Research/UniRig).
  - **Puppeteer** (NeurIPS 2025): Articulation-XL2.0 J2J 3.03 vs MagicArticulate 3.26, UniRig 3.31, RigNet 7.62 (×10⁻²). Skinning precision 87.6% vs RigNet 73.7%, and 1.75× / 45× / 59× faster skinning than RigNet / MagicArticulate / GVB (https://arxiv.org/html/2508.10898).
  - **Make-It-Animatable** (CVPR 2025, humanoids): about 0.5 s; skeleton IoU 82.5% vs RigNet 53.5% (https://arxiv.org/html/2411.18197v3).
  - **Anymate** (SIGGRAPH 2025): 230,716 rigged assets; under a minute per mesh (https://doi.org/10.1145/3721238.3730743).
  - RigNet takes 1 s to 20 min. HumanRig: **not checked**.
  - All of these are learned models in practice run on a GPU. Pinocchio-style geometric rigging is the CPU fallback but is far less accurate (Puppeteer Table 1).
- Nanite's own skeletal path (UE 5.6/5.7) is rigid "animation banks" plus skinning without morphs. Epic recommends vertex animation textures for crowds (forum, 2025-08).

**[I] Cost and structure.** Linear blend skinning costs about 12k multiply-adds per vertex for k influences; dual-quaternion skinning is roughly 1.2–1.5× that. At k = 4, 10⁶ vertices is about 50 MFLOP per frame, trivial on 4 cores. The real cost for a path tracer is **refitting or rebuilding the deformed mesh's BVH** (≈0.1 s per 10⁶ triangles at the rates above). So the decisive choice is **mechanical figures as rigid part instances** (robots, action figures, clockwork): no per-vertex cost, top-level rebuild only, exact collision proxies. Reserve skinning for organic surfaces (refit each frame, full rebuild every N frames), and avoid correctives on dense meshes because they break instancing.

---

## 7. What "token-efficient" should mean here

**[P] Measured agent costs:**
- Real2Code: under 800 tokens per 7-part object, with geometry given.
- Articraft: $1.14 and 16.8 turns per object.
- LMBuild: median per episode 540k input / 9.4k output tokens and 51 actions (GPT-5.6 Sol).
- Workflow-CAD: 2.69M tokens per assembly task, about 12.6 components per task, so roughly 2×10⁵ tokens per component **[I]**.
- AID-SR: 0.9–2.6×10⁵ tokens per robot.
- Input tokens dominate everywhere. Articraft served 85.7% of prompt tokens from cache.

**[P] Failure modes:** missing moving part (57% of LMBuild motion failures), missing joint (17%), wrong axis or pivot (LMBuild injected errors cost 57 points on the kinematics score), wrong joint type, references to parts never placed (open models 7.2 per 100 calls vs 0.3 for closed models), closure separation and interference (MARC), touching rest geometry (Infinite Mobility).

**[P] Techniques with evidence:**
1. Named frames, sockets or mate connectors with a relational mate rather than coordinates (AssemCAD, MARC, Onshape).
2. Classification over candidate frames rather than numeric regression (Real2Code, Articulate AnyMesh).
3. High-level generators (hinge, wheel, grille) that "make programs more concise … more token efficient and more likely to be correct" (Articraft).
4. Executable self-tests (`expect_contact`, `expect_within`) and solver feedback localised to the failing joint (Articraft, MARC: 0% → 60%).
5. Explicit functional requirements in the brief: +12 on operability, versus +2 from two revision rounds (LMBuild).

**Standard-part libraries [P]:**

| Library | Licence | Covers | Source |
|---|---|---|---|
| bd_warehouse | Apache-2.0 | fasteners (ISO/DIN screws, nuts, washers with `RigidJoint`s), bearings (deep-groove, angular-contact, roller, tapered), gears (helical, rack, worm in v0.4.0), threads, press-fit holes | https://github.com/build123d/bd_warehouse |
| cq_warehouse | Apache-2.0 | parametric parts for CadQuery | https://github.com/gumyr/cq%5Fwarehouse |
| cq_gears | Apache-2.0 | spur, helical, herringbone, ring and planetary sets, bevel, rack | https://github.com/meadiode/cq_gears |
| FreeCAD Fasteners WB | LGPL-2.1 (relicensed from GPLv2; release note 2026-11-12) | fasteners | https://github.com/shaise/FreeCAD_FastenersWB |

**[I] Definition to adopt:** **tokens per correctly moving degree of freedom**, with correctness checked by the closed-form and interference tests. Budget: ≤30 output tokens per standard part (one archetype call, e.g. `bolt M6x20 at hole.A`), ≤60 per mate or relation, O(1) for patterns of n copies, and no numeric frames in agent text except driver parameters and archetype sizes.

---

## Markers

| Capability | Best published | Holder / source (date) | Realistic CPU-first target [I] |
|---|---|---|---|
| Agent-created articulation success (simple furniture, given geometry or image) | 75% joint success; 78% executable | Articulate-Anything (ICLR 2025); URDF-Anything (NeurIPS 2025) | ≥85% on text briefs, because our agents author the geometry and do not have to infer it |
| Agent success on real mechanisms (gears, closed loops) | 60% overall with Kimi-K3; 100% with GPT-6 Astra on 19 objects; 0.50 pass@1 on CAD assembly with motion | MARC (2026-10); Workflow-CAD (2026) | ≥60% on our mechanism suite at first release, ≥85% after archetypes and solver feedback |
| Joint accuracy | axis 6.3–6.6°, position 0.08 (normalised) | Articulate AnyMesh (2025) | exact by construction when the agent uses connectors; checked to 1e-9 |
| Physical validity through range of motion | AOR 0.1% (10 poses); 14/18 dynamics pass | Kinematic Kitbashing (2026); Procedura (2026) | 0 interpenetration above tolerance across a continuous sweep of ≥256 samples per driver |
| Parts / triangles | 39.3M instances (Moana, pbrt-v4); 1.64B unique triangles → cluster DAG (Zorah, 16 cores); 16M Nanite instances | Pharr 2021; Kapoulkine 2025; Epic | 10⁴–10⁵ parts; 10⁷ unique / 10⁹ instanced triangles in ≤32 GB |
| Step rate with N joints | **not found** (no comparable published CPU figure) | — | kinematic solve of 100 closure equations at ≥1 kHz; Rapier dynamics of 500 joints at ≥240 Hz (to be measured) |
| Memory per triangle | ≈26 B (CLBVH-compact); ≈70 B (fast) | Embree / Benthin 2018 | ≤48 B unique; ≤100 B per instance |
| BVH build rate (4 cores) | 5–7 M tris/s SAH; 30–34 M tris/s Morton (Haswell 2014) | Embree 2014 | ≥5 M tris/s SAH, f32 BVH over f64 source |
| Tokens per part | under 800 tokens per 7-part object (Real2Code, geometry given); ≈2×10⁵ tokens per component (Workflow-CAD) | 2025; 2026 | ≤30 output tokens per standard part; ≤60 per mate; ≤20k total per 50-part mechanism |

---

## Recommendations (ranked)

1. **Give agents a mate-graph DSL compiled by the engine, never raw URDF/MJCF.** (Confidence: high.)
   - The DSL has named parts, **named connectors** (frames derived from geometry features: axis of a bore, face centre, edge midpoint), and mates and relations between connectors.
   - It is compiled to the engine's kinematic model and exported to URDF, MJCF or USD, and to Blender.
   - Reason: every 2026 system that works (Articraft, MARC, AssemCAD, Workflow-CAD, Procedura) uses a domain SDK plus checks. Raw formats fail, and connectors turn regression into selection.
2. **Joint and coupling vocabulary.** (Confidence: high on the set; medium on cam and Geneva handling.)
   - Mates: `fixed, revolute(limits|continuous), prismatic, cylindrical, ball, universal, planar, pin_slot`.
   - Relations, each a scalar g(q_a, q_b) = 0: `gear(ratio|teeth, internal?)`, `rack_pinion(mm_per_rev)`, `screw(lead)`, `belt(r1, r2, crossed?)`, `linear(k, c)`, `cam(table|profile)`, `geneva(n)` (piecewise).
   - Explicit `loop_close` is automatic after spanning-tree extraction.
   - This is the union of the Onshape and FreeCAD sets and maps onto MuJoCo equality/tendon, Drake coupler, PhysX mimic and Rapier `add_dof_coupling` (linear only). Nonlinear relations (cam, Geneva) stay kinematic or become contact.
3. **Kinematic-first architecture with dynamics as an opt-in mode.** (Confidence: high.)
   - An f64 position-level Newton or LM solver over closure and relation residuals, with branch continuation, rank-revealing DoF and redundancy reports returned to the agent in text, and pose caching.
   - Dynamics maps to a Rapier multibody spanning tree, DoF couplings and impulse-joint loop closures, with a drift monitor against the kinematic solution.
   - Reason: animation and rendering need exactness and determinism. Rapier's couplings are velocity-level and its multibodies are trees.
4. **Density architecture.** (Confidence: high on the first two items; medium on the CPU numbers.)
   - (a) A mesh library plus per-instance 3×4 transforms in the frame format.
   - (b) A two-level BVH in the CPU tracer, with BLAS per unique part mesh, TLAS rebuilt per frame, and optional re-braiding.
   - (c) meshoptimizer (MIT) simplification and `clusterlod`-style cluster LOD for distant views only, to keep the CPU tracer simple. Screen-space error selection is per instance, not per cluster, at first.
   - (d) Per part, a primitive or convex-hull collider generated from the modelling ops (cylinder for a shaft, box for a plate). CoACD only for freeform parts, run offline and cached.
   - (e) Blender export as collection instances or geometry-nodes instancing. One object per *moving* part, keyframed or parented, static parts merged, no per-object modifiers; aim for under about 30k objects.
5. **Standard parts as native parametric archetypes** (gear, rack, bolt, nut, washer, bearing, spring, pulley, chain, shaft, linkage bar). Each carries **pre-named connectors** and relation hints: a gear exposes `bore`, `pitch_circle` and `teeth`, so `gear_mesh(A, B)` derives ratio and centre distance. Port dimensional tables from bd_warehouse and cq_gears (Apache-2.0 permits it with attribution). Avoid copying FreeCAD Fasteners code (LGPL). (Confidence: high.)
6. **Test suite**: the §3.3 closed-form cases as golden tests (ratio, phase drift after 10⁴ revolutions, branch stability, dwell angles, cam tables). Add continuous-sweep interference checks, Workflow-CAD-style driven-motion checks, and a PartNet-Mobility slice (non-commercial, gated) for "same object". (Confidence: high.)
7. **What needs a GPU or a hosted model** (confidence: medium):
   - Agent reasoning: a hosted LLM.
   - Image, scan or mesh → articulation (URDF-Anything, ArtLLM, Articulate AnyMesh segmentation) and learned auto-rigging (UniRig, Puppeteer, Make-It-Animatable): GPU.
   - Cluster-AS ray tracing (Mega Geometry): GPU.
   - **Everything else runs on CPU**: the mate solver, Rapier, procedural archetypes (Infinite Mobility runs at 0.46 s per object), the BVH and tracer, meshoptimizer, CoACD (slow but offline), and Blender/Cycles.

---

## Could not verify

- Head-to-head token or error counts for URDF vs MJCF vs SDFormat vs USD vs CAD-mate representations: none found.
- Published loop-closure or gear-phase drift numbers for any engine, including Rapier 0.36; CPU step rates per joint count.
- SolidWorks and Fusion mate and joint lists; Bullet gear constraint; MBDyn licence; Infinigen, Real2Code, Articulate-Anything, Articraft, CoACD and V-HACD licences (from memory or unchecked).
- Whether `rapier3d-mjcf` maps quartic `equality/joint` onto linear DoF couplings.
- The AKB-48 dataset licence, the ArtVIP licence, and the AutoMate CC0 status; the gap between ArtVIP's 992 (paper) and 476 (card).
- HumanRig numbers; meshoptimizer simplification throughput (secondary source only); Cycles bytes per triangle (second-hand developer quote).
- 2026 preprints (MUSE, Workflow-CAD, MARC, LMBuild, Procedura, AssemCAD, ArtifactArena) are not peer reviewed; their model names are as printed.
- A continuous range-of-motion interpenetration rate for agent-made mechanisms: not reported anywhere.
