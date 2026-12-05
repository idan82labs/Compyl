# R11 — Quantitative state of the art: physically valid, scene-aware humanoid motion (late 2026)

Date: 2026-12-05. Builds on R3 (`docs/world/research/R3_character_motion.md`) and the CMU control study (`bench/world/controls/RESULTS.md`). Topics R3 already covers are not repeated here: the metric definitions in its §1.5/§4, the LIPM/DCM formulas, and the qualitative survey of DeepMimic…InfCoiL.

**Tags.**
- **[V]**: I read it this session in the primary source (paper, official repo or model card). The URL is inline.
- **[S]**: secondary. Either another paper re-ran the method, or the source is an aggregator or forum.
- **[?]**: not verified.
- **[D]**: I derived it from the cited numbers.

No number here is invented. A blank means I did not find one.

---

## 0. Five findings that matter most for us

1. **The field now validates "physically plausible" by execution, not by kinematic lint.**
   - Two Dec-2026 / Sep-2026 studies retarget generated clips to a Unitree G1. They then execute them in MuJoCo with **public pretrained trackers**: the ProtoMotions G1 tracker, GMT and SONIC.
   - The verdict is "fail if torso height leaves the reference by > 0.25 m".
   - Both report that the kinematic metrics (skate, penetration, float) add almost nothing once you know the motion's intensity, mainly its flight time and pelvis rise. See "Plausible Is Not Executable" https://arxiv.org/abs/2612.00551 [V] and S3 https://arxiv.org/abs/2609.26420 [V].
   - Our L3 rung is exactly where the field has moved.
2. **Kinematic metrics are reported as "closer to real is better", never as "zero".**
   - On HumanML3D, real mocap has a foot-skate ratio of **0.057** (https://arxiv.org/html/2410.07296v2 [V]).
   - With joint-based floor metrics, real mocap floats **22.9 mm** (CLoSD Table 3 [V]).
   - This is the published counterpart of our control-study finding: our gates reject real mocap because they assume zero.
3. **Universal trackers are saturated on clean mocap and weak on contact-rich ground motion.**
   - SONIC tracks 98.5% of held-out mocap in MuJoCo [V].
   - The same SONIC tracks only **19.5%** of "Ground" (floor-interaction) clips in Holosoma's benchmark [S].
   - Scene contact other than feet is the open frontier.
4. **Trackers are usable on a CPU and permissively licensed, but only for one body at Earth gravity.**
   - ProtoMotions ships a G1 tracker as ONNX with a MuJoCo test script that "needs no simulator backend and no GPU" (Apache-2.0 code, NVIDIA Open Model License weights) [V].
   - Every learned tracker is bound to one body (SMPL, SOMA or G1) and to Earth gravity. None covers arbitrary rigs or arbitrary g.
5. **No published system optimizes all of our ladder at once:** arbitrary rig + arbitrary g + scene contact + torque limits on CPU. Model-based trajectory optimization (TO) is the only family that handles g and rig by construction. Its weakness is naturalness and cost, not validity.

---

## 1. Key systems

Columns: input → output (K = kinematic, T = torque-driven in a simulator). Licenses refer to the training data unless stated.

### 1a. Kinematic generators and physics-corrected generators

| System (date) | In → Out | Metrics (protocol) | Runtime / hardware | Data / license; code | Cannot do |
|---|---|---|---|---|---|
| MDM (2023) | text → K (SMPL joints) | PhysDiff protocol on HumanML3D: Penetrate 11.3, Float 18.9, Skate 1.41 mm [V, PhysDiff Table 1 https://openaccess.thecvf.com/content/ICCV2023/papers/Yuan_PhysDiff_Physics-Guided_Human_Motion_Diffusion_Model_ICCV_2023_paper.pdf]. Skate ratio 0.102 vs real 0.057 [V, ReinDiffuse] | — | HumanML3D ⊂ AMASS (non-commercial); code yes | scene, physics, other rigs |
| MoMask (2024) | text → K | FID 0.045. Re-measured by Morph: Pen 23.15, Float 10.66, Skate 5.26 [S, https://arxiv.org/html/2411.14951v3]. Upright execution on G1 with SONIC: **80.5%** single sample, 89.5% best-of-8 over 4,184 HumanML3D test prompts [S, S3] | — | AMASS non-commercial; code yes | same |
| PhysDiff (ICCV'23) | text → K projected by an Isaac Gym tracker inside diffusion | Pen 0.998 / Float 2.601 / Skate 0.512 mm (MDM backbone) [V] | — | AMASS | GPU sim inside sampling |
| ReinDiffuse (WACV'25) | text → K, RL-fine-tuned | Skate ratio **0.058** (real 0.057). Penetrate 0.000. PhysDiff metrics: Pen 0.000, Float 1.126, Skate 0.363 [V https://openaccess.thecvf.com/content/WACV2025/supplemental/Han_ReinDiffuse_Crafting_Physically_WACV_2025_supplemental.pdf] | — | AMASS | — |
| Morph (ICCV'25) | text → K, physics-refined (tracker) | MoMask+Morph: Pen 0.000, Float 2.141, Skate **0.010** mm. Imitation-failure rate 1.49% [V https://openaccess.thecvf.com/content/ICCV2025/papers/Li_Morph_A_Motion-free_Physics_Optimization_Framework_for_Human_Motion_Generation_ICCV_2025_paper.pdf] | — | AMASS | — |
| **PhysibleMDM** (Disney, Oct 2026) | style/text → K, inference-time noise optimization with an **inverse-dynamics cone program** | SMPL: ground penetration −75%, slip −74%, self-collision −92% vs unoptimized. Biped robot: median −79.5% ID residual, −89.5% acceleration-reconstruction error. DeepMimic tracking of the optimized jump improves body error 16.4% but root error +39.6% [V https://arxiv.org/abs/2610.30500] | Kinematic: 40 ms/iteration, 3.80 s per horizon. Dynamic: **4,515 s per 0.6 s jump horizon** on an RTX 4090 + i9 [V] | 100STYLE (CC BY 4.0); code [?] | needs a trained MDM; very slow when dynamic |
| Kimodo (NVIDIA, Mar–Oct 2026) | text + keyframes, end-effector, **2D waypoints/paths** → K on SOMA, G1, SMPL-X | Model card lists foot-skate, FID and constraint error; the numbers are in the technical report [?]. The card says "not aware of objects in the scene" and "may include foot skating" [V https://huggingface.co/nvidia/Kimodo-G1-RP-v1] | ~17 GB VRAM, or <3 GB with the text encoder on CPU [V https://github.com/nv-tlabs/kimodo] | Bones Rigplay, 700 h. Weights under NVIDIA Open Model License ("ready for commercial use"). SMPL-X variant is R&D-only [V] | scene, physics, gravity, ≤10 s clips, one skeleton per model |
| TRUMANS (CVPR'24) | scene + action → K | Static scenes: Contact 0.992, Pene_mean 1.820, Pene_max 11.74. Users picked the real clip among 5 only **25.8%** of the time (chance 20%) [V https://arxiv.org/pdf/2403.08629] | — | 15 h, 100 scenes; license [?] | physics |
| LINGO (SIGGRAPH Asia'24) | text + scene voxels → K | Locomotion in clutter: Pene_%scene 0.038, Pene_mean 0.402, Pene_max 0.948, FS 0.432. Reach error 0.061 [V https://dl.acm.org/doi/full/10.1145/3680528.3687595] | — | 16 h, 120 scenes; research release | "does not guarantee physical plausibility" [V] |
| HUMOTO (ICCV'25) | data: 736 HOI sequences, 7,875 s, Mixamo rig | Artist-cleaned for foot slide and penetration (metrics are relative) [V https://research.adobe.com/publication/humoto-a-4d-dataset-of-mocap-human-object-interactions/] | — | Gated research license; 10% public subset [V] | — |
| AnyTop (2025), UniMate (Sep 2026) | rig + (text) → K for **arbitrary topology** | UniMate on unseen skeletons: FID 2.711 → 0.757 vs AnyTop. It "can produce foot sliding … penetration" and has no contact model [V https://arxiv.org/html/2609.05415v1] | — | Truebones (no redistribution) | physics |

### 1b. Torque-driven controllers and trackers (all trained on GPU)

| System | Sim | Metrics | Train cost / inference | Weights / license | Cannot do |
|---|---|---|---|---|---|
| PHC / PHC+ (2023–24) | Isaac Gym, 30 Hz policy, 60 Hz sim | AMASS-test: PHC 97.1%; **PHC+ 99.2%**, g-MPJPE 36.1 mm (fail = mean joint error > 0.5 m) [V https://arxiv.org/pdf/2310.04582v2.pdf]. Train set: PHC+ 100% [V] | ~1 week on 1 A100; >30 FPS [V] | Repo license "Other"; SMPL is non-commercial [V] | non-SMPL bodies, g ≠ 9.81 |
| MaskedMimic (2024) | Isaac Gym, 120 Hz | Full-body tracking on test: FC **99.9%** (MPJPE 31.3), MaskedMimic 99.2%. Irregular terrain: FC 98.2% [V https://doi.org/10.1145/3687951] | 4×A100, ~2 weeks [V] | via ProtoMotions | same |
| Meta Motivo FB-CPR (2024–25) | **MuJoCo**, 450 Hz sim, 30 Hz control, torque-limited SMPL humanoid | Zero-shot tracking success 0.83 on test (strict per-step criterion) [V https://arxiv.org/html/2504.11054] | Notebook says CPU evaluation is "normally faster" [V] | **CC BY-NC 4.0** [V] | non-commercial |
| CLoSD (ICLR'25) | Isaac Gym (DiP planner + PHC tracker) | Success: reach 1.0, strike 0.9, sit 0.88, get-up 0.98. Open-loop sit is only 0.19. Pen 0.021 / Float 20.1 / Skate 0.0012 mm [V https://arxiv.org/html/2410.03441v1] | DiP 11.4 ms per call (GPU) [V] | code yes | — |
| UniPhys (ICCV'25) | sim | Floating 16.6 mm (Phys-GT 17.0). Naturalness 3.23/5 vs Phys-GT 3.43 [V https://doi.org/10.1109/iccv51701.2025.01228] | — | — | — |
| UniHSI (ICLR'24) | Isaac Gym | Sit 94.3%, lie 81.5%, reach 97.5%. ScenePlan simple 85.5% → **hard 40.5%** [V https://doi.org/10.48550/arxiv.2309.07918] | 8,192 envs on 1 A100 [V] | code yes | multi-object plans |
| TokenHSI (CVPR'25) | Isaac Gym | Follow 99.7, sit 99.6, climb 99.8, carry 92.2%. Climb+carry 99.2% [V https://openaccess.thecvf.com/content/CVPR2025/papers/Pan_TokenHSI_Unified_Synthesis_of_Physical_Human-Scene_Interactions_through_Task_Tokenization_CVPR_2025_paper.pdf] | 4,096 envs | MIT code; weights on HF [V] | — |
| GMT (2025) | Isaac Gym train, MuJoCo sim2sim, G1 | AMASS-test MPKPE 42.07 mm [V https://doi.org/10.48550/arxiv.2506.14770]. In MuJoCo with released models: mocap 84.6%, video-derived 72.4%, **ground-interaction 48.9%** [S https://arxiv.org/html/2601.23080] | — | released | — |
| BeyondMimic, Any2Track, OmniH2O, ExBody2 | — | MuJoCo, SONIC protocol: BeyondMimic 82.0 / 85.4 / 73.8%, MPJPE-L 40.9 mm; Any2Track 61.6 / 69.4 / 78.5% [S, SONIC]. High-dynamic LAFAN1 subset: OmniH2O 48.3%, ExBody2 58.9%, BeyondMimic 70.0% [S https://arxiv.org/abs/2602.23832] | — | — | — |
| **SONIC** (NVIDIA, 2025–26) | Isaac Lab train; **MuJoCo eval**; G1, 50 Hz | Held-out content / repetition / PHUMA: **98.5 / 99.2 / 97.2%**, MPJPE-L 23.7 mm (fail = root or end-effector height off by > 0.25 m). Real robot 99.2% [V https://arxiv.org/abs/2511.07820]. Holosoma test, "Ground" family: 19.5% [S https://arxiv.org/pdf/2611.40248] | 128 GPUs × 7 days. Encoder+decoder 0.93 ms on 1 CPU core (third-party GGML port) [S https://github.com/localai-org/motion-bricks.cpp] | Apache-2.0 code; NVIDIA Open Model License weights (commercial with attribution) [V https://github.com/nvlabs/gr00t-wholebodycontrol] | G1 only |
| ProtoMotions G1 deploy tracker (2026) | Isaac Lab train; **ONNX + MuJoCo CPU test script** | Executes 57/58 of its shipped test motions in MuJoCo; GMT executes 53/58 [S, 2612.00551] | 24 A100s [V https://nvlabs.github.io/ProtoMotions/tutorials/workflows/g1_deployment.html] | Apache-2.0 code; NVIDIA OML weights [V] | G1 only; flat ground |

### 1c. Model-based: trajectory optimization and MPC

| System | What it does | Numbers |
|---|---|---|
| Talos whole-body MPC (Dantec 2022, Crocoddyl) | DDP over full dynamics, 20 DoF, **1.5 s horizon, 100 Hz** policy plus 2 kHz Riccati feedback. Contact handled by wrench regularization toward a normal-force reference. Bézier swing feet; contact sequence given by the user | First full-dynamics MPC on a torque-controlled electric humanoid over non-flat terrain: **10 cm stair-step on hardware** [V https://gepettoweb.laas.fr/articles/dantechumanoid22.html] |
| Centroidal vs kinodynamic vs full MPC (Dantec 2024, Aligator) | T = 100, dt = 10 ms, one DDP iteration per cycle, i9-13900K (8 P-cores) | **2.67 / 20.3 / 24.1 ms per iteration**. On stairs, the centroidal model dissipates 588 J vs 347 J for full dynamics. Kinodynamics gives most of the benefit [V https://doi.org/10.1109/humanoids58906.2024.10769597] |
| MJPC iLQR on hardware (Google DeepMind 2025) | MuJoCo dynamics, finite-difference derivatives, H1 humanoid | ~50 Hz iLQR, 0.35–0.5 s horizon. Upper body disabled and 2 contact spheres per foot to stay real-time [V https://arxiv.org/html/2503.04613v2] |
| MJPC on HumanoidBench | iLQG (stand, walk); predictive sampling (push) | Walk: **1,484 s of compute for an 8 s episode** on an M1, at fixed iterations [V https://arxiv.org/html/2408.00342] → ≈186 s per second of motion [D] |
| RL-guided MPPI (Jun 2026) | MJPC rollouts on CPU around an RL prior, G1 | 280 Hz effective, 128 rollouts [V https://arxiv.org/html/2606.25123v1] |
| Falisse 2019 predictive simulation | Muscle-driven 3D gait by direct collocation (CasADi + IPOPT) | **23–36 min on 1 laptop core**. Cost of transport 3.55 vs measured 3.35 ± 0.25 J/kg/m. Predicts the walk→run transition at 2.23 m/s. Known flaws: knee too straight in mid-stance, weak push-off [V https://royalsocietypublishing.org/rsif/article/16/157/20190402/87166] |
| Al Borno 2013 | CMA-ES over PD-tracked spline key-poses in 0.5 s windows | ~20 min per window on 8 cores. Walking is "not entirely natural" [V https://www.cs.toronto.edu/~mazen/spacetime/spacetime.pdf] |
| 2PAC (2018) | Contact planner + centroidal QP + whole-body | CoM trajectory < 1 ms per second of motion. Whole body **0.1–2 s per second of animation**. Authors: less appealing than physics-based methods [V https://doi.org/10.1145/3213773] |
| DTC (ETH 2024) | TO footholds tracked by an RL policy (hybrid) | 0.6 m gaps 4/4 and stepping stones 10/10 where RL fails; planner at ~400 Hz [V https://www.science.org/doi/10.1126/scirobotics.adh5401] |
| Reduced-gravity IPC control (Song, CGA 2017) | Mocap + inverted pendulum on a cart + Froude scaling, torque-driven | Walk speed Earth / Mars / Moon 1.28 / 0.80 / 0.50 m/s, matching Froude predictions [V https://daeunsong.github.io/publications/paper/cga17.pdf] |

### 1d. Engines, benchmarks, datasets, retargeting

- **Engines.**
  - Learned motion matching cuts memory about 70×, from 590 MB to 8.5 MB [V https://www.ubisoft.com/en-us/studio/laforge/news/6xXL85Q3bF2vEj76xmnmIu/introducing-learned-motion-matching].
  - Choreograph costs 12 µs per character [S, GDC slides].
  - The UE 5.7 GASP motion-matching selection costs ~0.25 ms per character [S, forum profile].
  - **I found no published validity numbers (skate, GRF, torque) for Unreal/Unity physics animation or for Cascadeur's AutoPhysics.**
- **Benchmarks.**
  - HumanoidBench runs on MuJoCo with an H1 robot: 27 tasks, including stair, sit and hurdle. The RL baselines "perform below the success threshold on most tasks" [V https://www.roboticsproceedings.org/rss20/p061.pdf].
  - The RL perceptive-locomotion SOTA for stairs is HC2Robot: **96.2%** success on stairs of 0.05–0.23 m in Isaac Lab [V https://arxiv.org/abs/2610.36825]. CReF reaches 97.25% on 20 cm stairs and 73.45% on out-of-distribution 23 cm stairs [V].
- **Datasets.**

  | Dataset | License | Use for us |
  |---|---|---|
  | AMASS, and HumanML3D derived from it | Non-commercial; training for commercial use is banned [V https://amass.is.tue.mpg.de/license.html] | evaluation only |
  | LAFAN1 | CC BY-NC-ND 4.0 [V] | evaluation only |
  | Motion-X | Non-commercial [V] | evaluation only |
  | **100STYLE** | **CC BY 4.0** [V https://www.ianxmason.com/100style/] | the cleanest permissive mocap |
  | CMU | Free use [per our control] | permissive |
  | **BONES-SEED** | 142,220 motions, 288 h, SOMA + G1 formats. Gated: academic users or startups under $1M revenue only. **Bans using it to train generative motion models whose output substitutes for the data**; trackers are allowed [V https://bones.studio/info/seed-license] | check eligibility; consider legal review |

  SOMA-X and MHR are Apache-2.0 and avoid SMPL licensing [V].
- **Retargeting.** GMR is MIT-licensed, runs at 35–70 FPS on a CPU, covers about 19 robots, and was tuned for RL trackability [V https://github.com/YanjieZe/GMR]. Its paper shows that retarget artefacts decide tracking failure: e.g. a 60 cm penetration in PHC's retarget [V https://arxiv.org/abs/2510.02252].

---

## 2. Markers table (what defines SOTA here)

| # | Marker | Best published value (holder) | How it is measured, exactly |
|---|---|---|---|
| M-a | **Foot-skate ratio** | 0.058 (ReinDiffuse) vs **real 0.057**; MDM 0.102 [V] | GMD definition: share of frames where a foot joint is < 5 cm high and skids > 2.5 cm between frames. HumanML3D at 20 fps, joints. Report next to the real-data value; "→ real" is the goal |
| M-b | **Skate distance (mm)** | 0.010 (Morph-MoMask); CLoSD 0.0012 [V] | PhysDiff: mean horizontal displacement of foot joints in contact (≤ 5 mm high) across adjacent frames. On CLoSD's joint protocol the GT is 0.206 mm |
| M-c | **Ground penetration (mm)** | 0.000 (ReinDiffuse, Morph) [V] | Lowest body vertex (or joint) below the floor, 5 mm tolerance, averaged over frames |
| M-d | **Float (mm)** | 0.85–1.1 (Morph-MD, ReinDiffuse) on vertices. With joints, real mocap = 22.9 [V] | Lowest point above the floor, 5 mm tolerance. **Must be calibrated against real data on the same body proxy** |
| M-e | **Scene penetration** | LINGO: Pene_%scene 0.038, mean 0.402, max 0.948 [V] | DIMOS-style: share of body vertices inside scene SDF, plus mean and max depth, over 100 random start/goal pairs in clutter |
| M-f | **Sim-execution rate of generated clips** | 89.5% upright (MoMask, best-of-8, SONIC on G1); single sample 80.5% [S]. RLPF: 0.94 in MuJoCo [S] | Retarget to G1 → pretrained tracker starting from frame 0 → fail if torso height differs from the reference by > 0.25 m at any step. **Report per flight-length band**: 87–91% for flights < 0.2 s, 23–26% for ≥ 0.4 s [V 2612.00551] |
| M-g | **Universal tracking success on unseen mocap** | 98.5% / MPJPE-L 23.7 mm (SONIC, MuJoCo); 99.9% (MaskedMimic FC, Isaac Gym) [V] | Held-out clips; fail criteria are 0.25 m height (SONIC) or 0.5 m mean joint error (PHC lineage). State which one |
| M-h | **Ground- or scene-contact tracking** | GMT 48.9%, RGMT 90.1% (ground interaction) [V]; SONIC "Ground" 19.5% [S] | Clips with kneeling, sitting on the floor, crawling |
| M-i | **Scene-interaction task success (physics)** | Sit 99.6%, climb 99.8%, carry 92.2% (TokenHSI); get-up 0.98 (CLoSD) [V] | Pelvis within 20 cm of target for sit/climb; box centroid within 20 cm for carry; 512 trials; objects 1–5 m away |
| M-j | **Stairs / terrain** | Stairs 96.2% (HC2Robot, 0.05–0.23 m); MaskedMimic irregular terrain 98.2% [V] | Success = crossing without fall or illegal contact; 5 seeds × 1,000 trials |
| M-k | **Dynamic consistency** | PhysibleMDM: −79.5% median ID residual [V]. **No standard absolute torque-limit-violation metric exists** | ID residual through a cone program; acceleration-reconstruction error. Biomechanics anchor (Hicks): residual < 5% |
| M-l | **Compute per second of motion** | Kinematic diffusion: ms on GPU. Full-dynamics MPC: ~24 ms per 10 ms step on 8 P-cores [V] → ≈2.4 s per second of motion at 1 iteration per step [D]. MJPC HumanoidBench walk ≈186 s/s [D]. Falisse 23–36 min per gait cycle [V] | Wall-clock divided by motion seconds; state the cores |
| M-m | **Rigs without retraining** | Learned trackers: 1 body each. GMR: ~19 robots via IK configs. UniMate/AnyTop: arbitrary rigs, kinematic only [V] | Count of bodies or rigs evaluated without retraining |
| M-n | **Gravity generalization** | **No learned humanoid SOTA reports results across g.** Model-based IPC control matches Froude predictions at Moon and Mars g [V]. SimDiff conditions on g ∈ [−20, −1] m/s², qualitative only [V https://arxiv.org/html/2509.20927] | Speed and cadence vs Froude; execution success per g |
| (also) | Naturalness | TRUMANS: real clip picked 25.8% (chance 20%); UniPhys 3.23 vs 3.43 Likert [V] | 5-way or 2-AFC user study |

---

## 3. How the field validates "physically plausible", and whether we can borrow it

### The standard recipe (2025–26)

1. Generate a kinematic clip.
2. Retarget it. On SMPL, run PHC or PHC+ directly. On a robot, use GMR, PyRoki or soma-retargeter to reach the G1.
3. Execute it with a frozen universal tracker started from the clip's first frame.
4. Report success rate, then MPJPE or MPKPE for the frames that stayed alive.

Failure criteria:
- PHC lineage: mean joint deviation > 0.5 m (Isaac Gym).
- 2026 robot work: torso or root height deviation > 0.25 m (MuJoCo).

Kinematic PhysDiff and GMD metrics are reported alongside, relative to real data. The strongest 2026 recommendations come from the Dec-2026 study [V 2612.00551]:
- run two independent trackers (they agreed with Cohen's κ = 0.82);
- stratify by flight length and pelvis rise;
- check for left/right-swapped skeletons; motions whose feet point backwards fail 84–95% of the time.

### Can a public tracker be our L3 executor on a CPU?

**Yes, as a referee for the Earth-gravity humanoid subset. No, as our universal L3.**

| Candidate | CPU / MuJoCo | Weights license | Fit |
|---|---|---|---|
| ProtoMotions G1 deploy tracker | ONNX + `deployment/test_tracker_mujoco.py`: needs mujoco, onnxruntime, numpy, torch; "no GPU" [V] | NVIDIA OML (commercial OK with attribution); code Apache-2.0 | **Best first choice** |
| SONIC (GR00T-WBC) | MuJoCo sim2sim. Official deploy uses C++/TensorRT [V]; a third-party CPU port runs at 0.93 ms per step [S] | NVIDIA OML | Strongest; CPU path less turnkey |
| GMT | MuJoCo sim2sim, released [V] | [?] | Second, independent referee |
| Meta Motivo | MuJoCo, CPU evaluation [V] | **CC BY-NC** | Research only. SMPL body; torque limits are defined |
| PHC / MaskedMimic (SMPL) | Isaac Gym / Lab | SMPL non-commercial | Quote only |

**What it takes** [D]:
1. A rig → SOMA or G1 retarget (GMR, or soma-retargeter from our joint output).
2. Clip export at 30–50 fps.
3. One MuJoCo process per core.

The limits are structural:
- The G1 is 1.32 m with 29 DoF.
- Every tracker was trained at 9.81 m/s².
- The trackers mostly saw flat ground, and they do not reproduce flight (2,673 of 2,675 GMT failures were below the reference).
- Torque limits are the G1's, not our rig's.

**Our universal L3 must therefore be model-based:** our rig's own MJCF, declared g and μ, de Leva masses and R3 §3.3 torque limits, driven by a tracking controller we own (§4).

---

## 4. Recommendation

### Choice: a hybrid of (a) with physics projection, model-based L3, and learned trackers as external referees

Confidence: **medium** for reaching SOTA-level *validity* markers (M-a…M-k) within months; **low** for mocap-level naturalness without a learned prior.

**Why not (b) or (c) as the backbone.**
- Every generator and tracker above is tied to one skeleton, Earth gravity, GPU training and licensed data. The only permissive large corpora are BONES-SEED (gated, with an anti-generative-model clause) and Kimodo weights (NVIDIA OML, GPU, no scene awareness).
- Generator + projection is slow when done properly: PhysibleMDM's dynamic mode took 4,515 s for 0.6 s.
- Generator + tracker fails on exactly our hard cases: ground contact 19.5–48.9%, flights ≥ 0.4 s 23–26%.

**What published model-based systems did to get continuous walking and stairs.**
1. **Fixed contact schedule from a planner, then whole-body TO on top.**
   - Talos: user footsteps, Bézier swing feet, wrench regularization toward a normal-force reference so forces transition smoothly, 1.5 s horizon, DDP warm-started, 100 Hz.
   - This is exactly our footstep + DCM output feeding a DDP layer.
2. **Kinodynamic rather than centroidal-only models.** They capture whole-body angular momentum. Centroidal-only wasted 70% more energy on stairs (588 J vs 347 J) and lagged the swing foot [V].
3. **Effort-style costs give human-likeness.**
   - Falisse used squared metabolic rate + muscle activity + joint accelerations + passive torques + arm excitation, per unit distance. The squaring was essential: without it the trunk swayed too much.
   - The joint-acceleration term was needed for convergence and smoothness.
   - A torque-driven proxy: Σ‖τ/τ_max‖² + w‖q̈‖² + passive joint-limit torques + arm-swing coupling (Al Borno coupled shoulder to hip).
4. **Windowing / receding horizon.** Al Borno used 0.5 s windows optimized in overlapping pairs; MPC uses 0.35–1.5 s horizons.
5. **Hybrid execution.** DTC tracks TO footholds with a robust low-level controller; its update rate mattered (1 → 50 Hz improved success by 4.25 pp).

**Proposed pipeline (all CPU, deterministic)** [D]:

1. **Keep** the footstep and DCM planner. It handles arbitrary g, rigs and scene contact.
2. **Add an offline whole-body "projection" solve** per 1–1.5 s window on the rig's MJCF/Pinocchio model:
   - FDDP/Aligator or MJPC iLQR;
   - warm-started from the planner;
   - contact schedule fixed;
   - friction cones and torque bounds as constraints;
   - effort costs as in point 3 above;
   - tracking of footholds and task targets.

   This produces L1/L2-valid motion by construction. Expected cost: Dantec's 24 ms per iteration per 1 s horizon on 8 P-cores suggests seconds of compute per second of motion on 4 cores at tens of iterations. **That is an estimate; measure it.**
3. **L3:** execute the projected torques and states in MuJoCo with a model-based tracker: a TSID-style QP inverse-dynamics controller plus PD, or MJPC iLQR receding horizon, under the declared g and μ. Score with the 0.25 m height rule plus our task tolerances.
4. **Referees:** for Earth-g humanoid clips, retarget to the G1 and run the ProtoMotions tracker and GMT. Report M-f per flight band so the numbers are comparable to 2612.00551 and S3.
5. **Recalibrate L0** to "→ real". Report every kinematic metric next to CMU and 100STYLE values computed with *our* estimator. This mirrors ReinDiffuse/CLoSD practice and resolves the control-study rejections.

**Realistic ceiling of (a).**
- Validity can match or beat SOTA: penetration and skate at solver tolerance; ID residual ≈ 0 because the dynamics are constraints; stairs of 10–20 cm shown on hardware by Talos-class whole-body MPC.
- Naturalness will sit below mocap-trained systems. Even Falisse's muscle-driven optimum shows known gait deviations, and Al Borno and 2PAC call their results "not entirely natural" or "less appealing".
- The fix is an optional *reference prior* (100STYLE clips, or Kimodo output if licensing clears) fed into the same projection. That gives no new validity risk.

---

## 5. Head-to-heads runnable on a 4-core CPU

| Run and score with our verifier | Notes |
|---|---|
| CMU (done), **100STYLE** (CC BY, 60 fps BVH, includes transitions) | Real-motion baselines for M-a…M-d |
| BONES-SEED G1 CSVs (if eligible) | Real motion already on the G1; same data family as the SONIC and ProtoMotions trackers |
| ProtoMotions G1 tracker and GMT in MuJoCo, on (i) our clips retargeted to G1 and (ii) the shipped G1 example motions (`g1_bones_seed_mini.pt`, Kimodo-generated walk/dance clips) | Gives M-f and M-g on identical terms |
| Meta Motivo / humenv (non-commercial, internal research) | SMPL, MuJoCo, torque-limited |
| MJPC humanoid tasks; HumanoidBench walk / stair / sit with H1 | Compare compute per second of motion (M-l) and success |
| MoMask/MDM sample clips | CPU sampling is possible but its speed is unmeasured [?]; a small set (~50 prompts) is enough |

**Quote only** (GPU or Isaac-bound, or non-commercial training): PHC+, MaskedMimic, CLoSD, UniHSI, TokenHSI, TRUMANS, LINGO, SONIC's Isaac numbers, PhysibleMDM, HC2Robot stairs.

**Open gaps we could own** [D]:
- an absolute torque-limit-violation metric;
- execution success under non-Earth g;
- scene-contact (non-foot) execution success;
- results across rigs.

No published system reports these.
