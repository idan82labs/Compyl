# R3 — Character Motion That Belongs in the World

## A training-free, scene-grounded motion compiler and "motion lint" for a CPU-only Rust engine

Date: 2026-12-05. Scope: a survey (2007 to late 2026) plus an engineering recommendation for a pure-Rust, CPU-only, deterministic, headless engine that LLM agents drive. It covers physics-based character animation, model-based (no-learning) locomotion and interaction synthesis, anthropometry, physical-plausibility metrics, inverse dynamics, LLM-facing motion languages, prop coupling, and seeded variation.

**Evidence legend**
- **[V]** means I read the claim in the primary source or an authoritative page during this session. The URL is given.
- **[R]** means the claim comes from memory or standard textbook knowledge and was **not** re-checked this session. Treat these as correct-but-unverified.
- **[D]** means I derived it in this document from verified formulas or values. The arithmetic is shown.
- **[P]** means it is a proposal or engineering default from this report, not a literature value.

---

## 0. Executive summary

1. **Learned physics controllers are out of scope for this engine.** Every learned controller in the 2018–2026 line needs RL or behaviour-cloning training in GPU simulators on licensed mocap. That covers DeepMimic, AMP, ASE, PHC/PHC+, PULSE, MaskedMimic, PDP, CLoSD, UniHSI's controller, InterPhys, TokenHSI, HumanVLA, SIMS, Trace&Pace, UniPhys, InterMimic, InterPrior, LYRIC and InfCoiL. For example, MaskedMimic used 4×A100 for about 2 weeks [V]. A policy is also tied to the simulator it was trained in. **None is usable as a first release in a small, training-free, deterministic Rust binary.** What we *can* take from this line:
   - its **interfaces**: chain-of-contacts, target-joint plus text, skill tuples;
   - its **metrics**: PhysDiff, CLoSD, LINGO, Rempe et al.;
   - its **architecture lesson**: closed-loop planner → executor → checker.
2. **What fits is a model-based kinematic synthesizer with a dynamics checker.** The pieces are:
   - footstep planning on actual scene geometry;
   - LIPM / DCM (capture point) centroidal planning, parameterized by the **declared gravity vector**;
   - Froude-number gait scaling, so lunar gravity changes cadence, speed and gait choice;
   - analytic two-bone IK + pelvis solve + prioritized DLS whole-body IK;
   - Kovar-style contact enforcement;
   - primitives for sit, reach, jump, push and carry, built on COM-over-support, minimum-jerk and ballistic-flight rules;
   - a deterministic rigid-body layer for props only, with the character as kinematic colliders;
   - a **motion-lint** pass that runs centroidal inverse dynamics plus contact-wrench-cone feasibility. It reports residual "hand-of-god" force, ZMP margin, friction violations, ballistic consistency, skate, penetration and float in agent-readable text with frame ranges and fix hints.

   The closest published precedents for the "kinematic motion + inverse-dynamics feasibility check" idea are:
   - Rempe et al. 2020 (GRF and ballistic-GRF plausibility) [V];
   - the biomechanics residual guidelines (Hicks 2015; Gupta 2021) [V];
   - PhysibleMDM (Oct 2026): surrogate feasibility via an inverse-dynamics cone program [V];
   - Tak & Ko 2005 and Yamane & Nakamura 2003 dynamics filters [V].
3. **Seeded variation** comes from small, literature-sized perturbations:
   - stride-time CV ≤3%, step-length SD ≈1.6 cm, step-width SD ≈2.5 cm [V];
   - postural-sway OU processes (COP RMS ≈9 mm, median frequency ≈0.35 Hz) [V].

   Each perturbation is re-projected through the DCM and IK feasibility checks. Monte-Carlo runs sample K candidate plans, reject them by lint score and keep the best ("predictive sampling" in spirit, Howell et al. 2022 [V]).
5. **Hybrid mode (user Blender rigs, §9).**
   - **Plan on the rig's own measured skeleton**, so retargeting is only a rest-frame/roll change: R_b = K_b·(K⁰_b)⁻¹R⁰_b, converted to keys with Blender's `convert_local_to_pose`.
   - **Bone roles** come from convention tables (Mixamo, Rigify, ARP, UE5, VRM), cross-checked by a topology and geometry fallback.
   - **Keys go on deform bones or FK controls by default**, via a constraint-free proxy and visual bake. IK-control keys are an optional editability layer. Rigify/ARP deform bones are constraint-driven, so direct keys on them are silently overridden [V].
   - **Mass** = de Leva prior blended with winding-number voxel volumes from the skinned mesh.
   - **Foot contacts** come from the skinned sole band.
   - **Every bake is verified** by reading evaluated bones and mesh back from Blender (lint M17–M19).
4. **Honest limit.** This produces *physically consistent* motion, not *mocap-natural* motion. Expect "clean robot-ish" style: constant-height LIPM bob, synthetic arm swing, no subtle weight shifts beyond what we model, and no learned style. Tier 3 can add learned priors later as optional data files without changing the contract.

---

## 1. Survey

### 1.1 Physics-based and learned character control: can we use it?

Column meanings:
- **Train?** = needs offline training.
- **CPU/Rust w/o training?** = can a small pure-Rust CPU engine use it without any training step?
- **Min. viable version** = the smallest thing worth borrowing.

| Method (year) | Train? | CPU/Rust w/o training? | What it gives us / min. viable version | URL |
|---|---|---|---|---|
| **SIMBICON** (Yin, Loken, van de Panne 2007) | No (hand-authored FSM + PD) | Yes, but needs a forward-dynamics sim plus per-gait tuning | Balance feedback on swing-hip target, `θ_d = θ_d0 + c_d·d + c_v·v`. Typical `c_d=0.5`, `c_v=0.2`. Stable ranges in sagittal plane: `c_d∈[-0.71,1.4]`, `c_v∈[0.03,0.59]` [V]. **Use only as a Tier-2 "active ragdoll / perturbation recovery" controller**; it looks robotic. | https://www.cs.ubc.ca/~van/papers/2007-siggraph-simbicon.pdf [V] |
| **Generalized Biped Walking Control** (Coros, Beaudoin, van de Panne 2010) | No | Yes (needs sim) | Inverted-pendulum foot placement `d = v·sqrt(h/g + v²/(4g²))`, `d' = d − αV_d` with `α=0.05`, max step `0.6L`. Virtual COM force `F_V=k_V(V_d−V)` via Jacobian-transpose. Gravity compensation `τ_i = J_iᵀ(−m_i g)` [V]. **Borrow the IPM foot-placement law for recovery steps and lint "capture" checks.** | https://www.cs.ubc.ca/~van/papers/2010-TOG-gbwc/paper.pdf [V] |
| **SAMCON** (Liu et al. 2010; improved 2015; Guided 2016) | No NN; heavy sampling | Offline only. 2010: 1400 samples/iteration, about 25× slower than real time on an 80-core cluster [V] | Rebuilds open-loop PD targets that make a kinematic clip physically valid, and recovers contact forces. Min. viable: "SAMCON-lite" on short windows (0.1 s fragments, ~100–200 samples) as a Tier-2 offline "physicalize" pass. Cost is high and determinism needs fixed seeds. | https://www.cs.ubc.ca/~van/papers/2010-TOG-sampControl/2010-TOG-samcon.pdf ; https://libliu.info/Samcon2/Samcon2.html [V] |
| **Contact-Invariant Optimization** (Mordatch, Todorov, Popović 2012) | No | Offline: 2–10 min per clip on a quad-core (2012) [V] | Treats contact activation `c_i` as continuous variables per phase and optimizes them with LBFGS + continuation [V]. **Lesson: contact phases are the right abstraction.** We take them from the script or planner instead of optimizing them. | https://homes.cs.washington.edu/~zoran/behavior-discovery.pdf [V] |
| **MuJoCo MPC / Predictive Sampling** (Howell et al. 2022) | No | Yes in spirit. MJPC is C++/MuJoCo; the algorithm is trivial to port. Humanoid planning 1–20 ms/update; N=10 rollouts, σ=0.125 [V] | "Sample N−1 Gaussian perturbations of spline params plus the nominal, roll out, keep the best" [V]. **Min. viable: predictive sampling over *our plan parameters* (footstep timing, approach angle, lean), scored by the motion-lint cost.** No dynamics sim is needed for Tier 1. | https://arxiv.org/abs/2212.00541 [V] |
| **DeepMimic** (2018), **AMP** (2021), **ASE** (2022) | Yes (RL, GPU sims, mocap) | No. Inference is cheap, but policies need the training simulator and weights; dataset licensing is an issue | Imitation reward design and skill-embedding concepts. Not shippable here. | https://xbpeng.github.io/projects/DeepMimic/ ; /AMP/ ; /ASE/ [V] |
| **PHC / PHC+** (Luo 2023), **PULSE** (2024) | Yes (AMASS, IsaacGym) | No | A universal tracker plus a latent motion prior. Lesson: a robust tracker can "physicalize" noisy kinematic plans, which validates our planner/checker split. | https://www.zhengyiluo.com/PHC-Site/ ; https://www.zhengyiluo.com/PULSE-Site/ [V] |
| **MaskedMimic** (Tessler et al. 2024) | Yes: 16,384 envs on 4×A100 for ~14 days [V] | No | "Any-joint-any-time" sparse constraints as a control interface. **Adopt the interface idea:** a sparse keyframe/joint target plus objects plus text. | https://arxiv.org/abs/2409.14393 [V] |
| **PhysDiff** (Yuan et al. 2023) | Yes (diffusion + IsaacGym projection) | No | **Metric definitions:** Penetrate, Float, Skate, Phys-Err (mm), 5 mm tolerance [V]. Used in §4. | https://arxiv.org/html/2212.02500v3 [V] |
| **CLoSD** (Tevet et al. 2025) | Yes (DiP diffusion + PHC fine-tuned with PPO) | No | Interface = text + target location for one joint. Closed loop: the sim prefix is fed back to the planner. Success criteria: get-up = pelvis within 0.3 m; strike = bag angle <75° [V]. Joint-based physics metrics with a 5 mm ground-contact threshold [V]. **Lesson: open-loop plans fail at sit/get-up (0.19/0.23 success open-loop vs 0.88/0.98 closed-loop) [V].** Our analog is plan → lint → re-plan. | https://proceedings.iclr.cc/paper_files/paper/2025/file/7319b7561ffe5e2f6419acd4a2f52d6b-Paper-Conference.pdf [V] |
| **UniHSI** (Xiao et al. ICLR 2024) | Controller: yes. Planner: prompt-only LLM | Planner idea: yes | **Chain of Contacts (CoC):** steps of `{object, part, joint, contact∈{contact, not contact, not care}, direction∈{up,down,front,back,left,right}}` [V]. Rules: "first get close", "only interact with still objects" [V]. **Adopt as our intermediate representation (IR), extended with timing and numbers.** | https://arxiv.org/html/2309.07918 [V] |
| **InterPhys** (Hassan et al. SIGGRAPH 2023) | Yes (AMP + scene-conditioned discriminator) | No | Success thresholds: sit = hip within 20 cm of target; lie = hip and head within 30 cm; carry = box within 20 cm; 20 s timeout [V]. Use as *task-success* lint defaults; ours are stricter. | https://xbpeng.github.io/projects/InterPhys/ [V] |
| **TokenHSI** (Pan et al. CVPR 2025) | Yes (IsaacGym, AMP, PPO; AMASS/SAMP/OMOMO) [V] | No | Skill inventory: path-following, sit, climb, carry, plus compositions like sit-while-carrying [V]. A useful checklist of primitives. | https://liangpan99.github.io/TokenHSI/ [V] |
| **HumanVLA** (Xu et al. 2024) | Yes (teacher RL+AMP → VLA distillation) [V] | No | Object rearrangement task framing. | https://arxiv.org/abs/2406.19972 [V] |
| **SIMS** (Wang et al. ICCV 2025) | Controller: yes. Scripts: LLM+RAG | Script idea: yes | Script keyframe `f=(skill s, object o, caption c, emotion/style e)`. Executable **skill tuples** `(sit,getup)`, `(lie,getup)`, `(walk,carry)`, `(walk,reach)`, with walk as a universal transition [V]. **Adopt the tuple grammar for DSL validation.** | https://arxiv.org/abs/2411.19921 [V] |
| **Trace & Pace** (Rempe et al. CVPR 2023) | Yes (guided trajectory diffusion + RL) | No | Guidance from test-time cost, including the value function, for terrain and collision [V]. Analog: our sampling + lint rejection. | https://openaccess.thecvf.com/content/CVPR2023/html/Rempe_Trace_and_Pace_Controllable_Pedestrian_Animation_via_Guided_Trajectory_Diffusion_CVPR_2023_paper.html [V] |
| **PDP** (Truong et al. SIGGRAPH Asia 2024) | Yes (RL + behaviour-cloning diffusion policy) | No | Lesson: compounding errors in under-actuated bipeds need corrective data [V]. | https://arxiv.org/abs/2406.00960 [V] |
| **2025–2026 follow-ups**: UniPhys (2504.12540), InterMimic (2502.20390), PhysHSI (2510.11072), BRIC (2511.20431), InterPrior (2602.06035), LYRIC (2609.19688), InfCoiL (2611.11517) | All yes | No | Trend: unified diffusion planner+controller, closed-loop planner-controller co-training, test-time adaptation. Reported OMOMO success rates: InterMimic student 24.6% → InfCoiL 81.2% [V]. They are **still GPU-trained and sim-specific.** | arXiv URLs [V] |
| **PhysibleMDM** (Stölzle et al., Oct 2026) | Needs a pretrained MDM; no retraining | **Checker idea: yes** | Surrogate feasibility constraints: penetration, slip, contact-pattern preservation, plus **constrained inverse dynamics as a cone program** (torque bounds, unilateral friction cones, floating-base equation of motion) and acceleration residual `e_acc` [V]. **Closest 2026 precedent for our lint dynamics block.** | https://arxiv.org/abs/2610.30500 [V] |

**Takeaway.** The only family usable without training is the model-based one (SIMBICON/Coros-type controllers, CIO, predictive sampling, and §1.2). From the learned family we copy interfaces, metrics and success criteria, not weights.

### 1.2 Kinematic, model-based synthesis that is physically consistent (the no-training path)

#### 1.2.1 Centroidal templates

Notation: `g = |g_vec|`; "up" is `û = −g_vec/g`; horizontal quantities live in the plane ⟂ û. All formulas below generalize to any declared gravity by using `g` and that projection [D].

- **LIPM (3D linear inverted pendulum), Kajita 2003** [V]
  - Dynamics: `ẍ = (g/z_c)(x − p_x)` and `ÿ = (g/z_c)(y − p_y)`.
  - The constraint-plane slope does not affect horizontal dynamics [V].
- **ZMP for the cart-table model** [V]
  - `p_x = x − (z_c/g)·ẍ` and `p_y = y − (z_c/g)·ÿ`.
  - Preview control uses jerk as input, state `[x, ẋ, ẍ]`, output `p = [1 0 −z_c/g]·state` [V].
  - Kajita also shows a second preview pass that compensates the multibody-vs-cart ZMP error [V]. That pass is our Tier-2 refinement.
- **Natural frequency**
  - `ω = sqrt(g/z_c)` [V]. LIPM orbital energy is `E = ½ẋ² − (g/2z_0)x²` [V].
  - Example, z_c = 0.93 m: Earth ω = 3.25 s⁻¹; Moon (1.62 m/s²) ω = 1.32 s⁻¹ [D].
  - Lunar balance dynamics are therefore about 2.5× slower. Steps and recoveries should lengthen automatically [D].
- **Capture point, Pratt et al. 2006** [V]
  - `x_capture = ẋ·sqrt(z_0/g)`, i.e. `ξ = x + ẋ/ω` in 2D.
- **DCM in 3D, Englsberger, Ott, Albu-Schäffer 2015** [V]
  - Definition: `ξ = x + b·ẋ` with `b = 1/ω`.
  - CoM follows: `ẋ = −(1/b)(x − ξ)`.
  - DCM dynamics: `ξ̇ = (1/b)(ξ − r_vrp)`.
  - VRP: `r_vrp = r_ecmp + [0,0,Δz_vrp]`, with `Δz_vrp = b²g`.
  - Planning (point feet, `L̇=0`, instantaneous support exchange):
    - `r_vrp,i = r_foot,i + [0,0,Δz_vrp]`
    - end-of-step recursion backwards from the final step: `ξ_eos,i−1 = r_vrp,i + e^(−T_i/b)(ξ_eos,i − r_vrp,i)`
    - within a step: `ξ(t) = r_vrp,1 + e^((t−T)/b)(ξ_eos,1 − r_vrp,1)`
    - leg force: `F_leg = (m g/Δz_vrp)(x − r_ecmp)`
  - In practice, the current step plus the next three VRPs are enough [V].
  - **This is our Tier-1 CoM generator.** It is closed-form, handles stairs (3D foot positions) and is exact for the template.
- **Centroidal dynamics** (Orin, Goswami, Lee 2013) [R]
  - `ḣ_G = [M(c̈ − g_vec); L̇_G] = Σ_contacts [f_k; (r_k − c) × f_k + τ_k]`.
  - This equation is the backbone of the lint's dynamic check (§5).
- **SLIP for running, skipping and loping** (Blickhan 1989; Geyer et al. 2006) [R]
  - Point mass on a massless spring leg: stance ballistic plus spring, flight purely ballistic.
  - Use it for Tier-2 run/lope. Tier 1 can use the "ballistic flight + stance parabola" approximation [P].

#### 1.2.2 Gait scaling with gravity and size

- **Froude number** `Fr = v²/(gL)`, with L = hip height [V, Kram 1997; Alexander 1984].
- **Alexander's empirical rule** [V, via Vaughan & O'Malley 2005]
  - Relative stride length: `λ/L = 2.3·Fr^0.3`, so `v = 0.25·g^0.5·λ^1.67·L^−1.17`.
  - The scatter is large: about 1.5× in speed for a given stride length [V].
  - Dynamic similarity at equal Fr predicts equal duty factors, equal relative stride length and forces as equal multiples of body weight [V].
- **Walk-run transition** (Kram, Domingo, Ferris 1997, J Exp Biol) [V]

  | g (×Earth) | v_tr (m/s) | Fr_tr |
  |---|---|---|
  | 1.0 | 1.98 | 0.45 |
  | 0.8 | 1.84 | 0.49 |
  | 0.6 | 1.65 | 0.53 |
  | 0.5 | 1.55 | 0.56 |
  | 0.4 | 1.39 | 0.56 |
  | 0.2 | 1.18 | 0.83 |
  | 0.1 | 0.97 | 1.13 |

  Leg length was 0.89 m. Equal-Fr prediction holds within 11% down to 0.4 g. It **fails at ≤0.2 g**: subjects walked faster than predicted, explained by swing-leg-induced downward force [V].
  **Use the measured table, interpolated, rather than a constant 0.5.**
- **Preferred low-g gait.** Predictive musculoskeletal simulation finds **skipping** preferred on the Moon at both 1.1 and 2.0 m/s, and a walk-skip (not walk-run) transition at low g. On Mars all three gaits appear depending on criterion (Ackermann & van den Bogert 2012) [V]. Apollo reports and hypogravity experiments support skipping and bouncing gaits at lunar g (Minetti et al. 2012; Pavei et al. 2015) [V].
- **Walk ratio** (step length / cadence)
  - ≈0.0063–0.0069 m/(steps·min⁻¹) at preferred and fast speeds; the constancy breaks below ≈62 m/min (Murakami & Otaka 2017) [V]; ≈6.5 mm/(steps/min) (normalized; healthy adults) [V].
  - Measured at preferred speed (mean height 1.667 m): step length 0.70 m (≈0.42·H), cadence 112 steps/min, speed 79 m/min (1.32 m/s) [V].
- **Recommended gait parameterization** [D/P]
  - Inputs: target speed v (or `auto`), gravity g, hip height L ≈ 0.53·H [R].
  - `auto` speed = `sqrt(Fr_pref·g·L)` with `Fr_pref = 0.20` [P]. Earth, H=1.75: 1.35 m/s ✓ [D].
  - Step length `s = ½·c·2.3·L·Fr^0.3` with calibration `c ≈ 1.1`. This gives 0.73 m ≈ 0.415·H at Fr 0.2, matching the walk-ratio data [D].
  - Step time `T = s/v`.
  - Gait selection: if `Fr > Fr_tr(g)` (Kram table) → run if `g ≥ 0.4 g_E`, else **lope/skip** [P, from Ackermann 2012].
  - Lunar `auto`: v ≈ 0.55 m/s, T_step ≈ 1.3 s [D]. This is the **model's** prediction; real low-g walking deviates (Kram) — see §7.

#### 1.2.3 Footstep planning on terrain and stairs
- **Classic options** [R]:
  - A* over discrete footstep actions (Chestnutt et al. 2005);
  - mixed-integer convex footstep planning over convex safe regions (Deits & Tedrake 2014).

  For a first release, a **two-level planner** is simpler and deterministic [P]:
  1. 2D A* on a walkability grid with body-radius clearance (0.25–0.30 m) [P].
  2. Footstep placement along the path at the gait step length, snapped to surfaces, with stairs and obstacle special-cases (§2.3).
- **Semi-procedural foot placement** (Johansen 2009 thesis; Unity Locomotion System) [V]:
  - "footbase" heel+toe constraint;
  - previous/next footprint per foot;
  - "supporting ground height" for a sense of weight;
  - IK solved per frame from the *unadjusted* pose to avoid path dependence.

  These are directly reusable ideas.

#### 1.2.4 Game-procedural practice (no motion matching)
- **David Rosen, GDC 2014 "An Indie Approach to Procedural Animation"** (Overgrowth) [V]:
  - physics-first movement (input = acceleration);
  - lean into acceleration;
  - two keyframes (pass, reach) driven by a "surveyor wheel" so feet never slide;
  - stride size blended with speed;
  - bounce flattens with speed because "if you have half as much time … you can only fall a quarter as much distance";
  - cubic interpolation for velocity continuity.

  This is the right *taste* reference for Tier-1 style.
- **Industry IK practice**: full-body IK rigs and foot IK raycasts are standard in Unreal and Unity [R]. **Euphoria** (NaturalMotion) is the classic commercial active-ragdoll system [R].

#### 1.2.5 IK
- **Analytic two-bone (law of cosines) plus pole vector** for legs and arms [R].
- **Kovar, Schreiner, Gleicher 2002 footskate cleanup** [V]. Five steps:
  1. Pick plant positions (reuse the previous frame's, or average over the next L1 frames, then project to ground).
  2. Compute ankle targets.
  3. Place the root by the smallest move that makes the ankles reachable (sphere / sphere-intersection projection), then smooth with a weighted average.
  4. Analytic leg IK with **knee damping** near full extension, plus small **bone-length changes** to avoid knee pops.
  5. Blend adjustments off smoothly when constraints switch.
- **DLS / SDLS** (Buss & Kim 2005): SDLS damps each singular direction separately and needs no ad-hoc damping constant [V].
- **FABRIK** (Aristidou & Lasenby 2011): position-based forward/backward reaching, few iterations, multiple end effectors and constraints supported [V].
- **Prioritized / whole-body IK** (null-space projection, Nakamura-style) [R]. Our priority order:
  1. contacts;
  2. COM/ZMP target;
  3. hands / gaze;
  4. posture prior.

#### 1.2.6 Other primitives
- **Minimum-jerk** point-to-point (Flash & Hogan 1985) [R]: `x(τ) = x0 + (xf − x0)(10τ³ − 15τ⁴ + 6τ⁵)`, with `τ = t/T`.
- **Fitts' law** [R]: `MT = a + b·log2(2D/W)`.
- **Sit-to-stand** [V]:
  - Four phases: flexion-momentum → momentum-transfer (seat-off to max ankle dorsiflexion) → extension → stabilization.
  - The COM must come over the feet base of support before vertical rise.
  - Healthy young adult duration ≈1.6 s (mean of 30); 1.8–1.9 s in another cohort.
  - Phase split ≈28/18/54% (Schenkman via secondary source).
  - Sources: https://pmc.ncbi.nlm.nih.gov/articles/PMC8183776/ ; https://users.wfu.edu/marshap/MattErin.htm
- **Jump and landing** [V]:
  - From 40 cm: soft vs stiff landing peak vGRF 1.63 vs 2.60 BW; knee flexion range 55° vs 37°.
  - From 60 cm: mean peak vGRF across studies 2.38–4.91 BW.
  - Peak vGRF grows ∝ sqrt(drop height).
  - Sources: Myers et al. 2011, https://pmc.ncbi.nlm.nih.gov/articles/PMC4167636/ ; Niu et al. 2014, https://pmc.ncbi.nlm.nih.gov/articles/PMC4160626/

### 1.3 Kinematic ↔ physics "filters" (making kinematic motion feasible)
- **Dynamics filter** (Yamane & Nakamura 2003): an online filter that turns a physically infeasible reference into a feasible one. It uses PD feedback to desired accelerations, then an optimization over the equations of motion with contact-force feasibility checks [V].
- **Physically-based motion retargeting filter** (Tak & Ko 2005): a per-frame Kalman-filter (UKF) constrained state estimation with kinematic and dynamic (ZMP) constraints. ~150 fps with kinematic constraints only; ~10 fps with dynamic constraints too, for a 54-DoF human [V].
- **Rempe et al. 2020 "Contact and Human Dynamics from Monocular Video"** [V]:
  - Physics trajectory optimization with friction pyramid μ=0.5.
  - **Plausibility metrics**: mean/max GRF in %BW, **"Ballistic GRF"** (unexplained force when no foot should be in contact; ideal 0%), and foot Floating/Penetration/Skate fractions.
  - Kinematic-only motion implied 124% mean GRF, 1237% max and 255% ballistic, i.e. "as if wearing a jet pack".

**Lesson for us:** most of the value of these filters can be had by (a) *planning* with the centroidal model, so plans are feasible by construction, and (b) *checking* with inverse dynamics. A full filter or optimization is Tier 2.

### 1.4 Human-scene interaction planning with LLMs: vocabularies that worked

| Work | Vocabulary / DSL | What worked / lesson | URL |
|---|---|---|---|
| UniHSI (ICLR 2024) | CoC steps of `{object, part, joint, contact type, direction}`. Approach steps `{obj, none, none, none, direction}`. Scene given as objects, parts and coarse relations | Works when the prompt lists available object **parts** and humanoid **joints** explicitly and adds rules ("first get close", "be plausible", "only interact with still objects") [V] | https://arxiv.org/html/2309.07918 [V] |
| SIMS (ICCV 2025) | Keyframe `(skill, object, caption, style)`. Executable skill tuples; walk as universal transition | Retrieval of short scripts beats direct LLM generation for diversity and coherence [V] | https://arxiv.org/abs/2411.19921 [V] |
| Programmable Motion Generation (CVPR 2024) | Atomic constraint library: absolute position, geometric (dist to line/plane), relative distance, directional, key-frame, high-order dynamics, COM-in-support. **Logical operators:** `>` = `max(margin−E,0)`, `<` = `max(E−margin,0)`, AND = sum, OR = min, NOT = −E. LLM writes the error-function code | Expressive and composable, but needs a pretrained generator to optimize against [V]. **Adopt the operator semantics for our constraint and lint language.** | https://hanchaoliu.github.io/Prog-MoGen/ [V] |
| HOI from Human-Level Instructions (ICCV 2025) | LLM → scene map + ordered execution plan ("lift the monitor, move the monitor, put down…") → **A\*** 2D waypoints → diffusion → RL tracker | Ordering reasoning ("move the vase before the table") is something LLMs do well [V] | https://openaccess.thecvf.com/content/ICCV2025/papers/Wu_Human-Object_Interaction_from_Human-Level_Instructions_ICCV_2025_paper.pdf [V] |
| Move as You Say, Interact as You Can (CVPR 2024) | Scene **affordance map** from the distance field between scene points and joints, `c = exp(−d/(2σ²))`, max-pooled over time | An explicit affordance intermediate generalizes with little data [V]. We compute affordances analytically from object part annotations. | https://arxiv.org/abs/2403.18036 [V] |
| TSTMotion (2025) | LLM outputs sparse masked skeleton keypoints as guidance for a pretrained MDM | Training-free scene-awareness, but needs an MDM [V] | https://arxiv.org/html/2505.01182 [V] |
| Motion-Agent (ICLR 2025) | GPT-4 emits a **JSON plan** of calls to a motion LLM | Explicitly *no* scene interaction [V] | https://proceedings.iclr.cc/paper_files/paper/2025/file/77c6ccacfd9962e2307fc64680fc5ace-Paper-Conference.pdf [V] |
| PoseScript / MotionScript / CoMo / Kinematic Phrases / ChatPose | **Posecodes**: angle (straight … completely bent), distance (close / shoulder width / spread / wide), relative position (left/right, above/below, front/behind), pitch/roll, ground contact. **Motioncodes** with intensity and velocity classes. KP: 6 phrase types (position, pairwise relative position, pairwise distance, limb angle, limb orientation, global velocity) | Good for *describing* motion to an LLM and for light style edits ("left knee slightly bent") [V] | https://arxiv.org/abs/2210.11795 ; https://arxiv.org/abs/2312.12634 ; https://yh2371.github.io/como/ ; https://arxiv.org/abs/2310.04189 ; https://openaccess.thecvf.com/content/CVPR2024/html/Feng_ChatPose_Chatting_about_3D_Human_Pose_CVPR_2024_paper.html [V] |
| "How much can LLMs guide body movements…" (ANLP 2025) | LLM picks discrete body-part positions per step; linear interpolation | **LLMs are poor at body-part-level positioning.** Best body-part accuracy ≈72.7% (Claude 3.5 Sonnet) vs oracle 100% [V]. **⇒ Keep the agent at verb/contact/affordance level and let the solver produce poses.** | https://anlp.jp/proceedings/annual_meeting/2025/pdf_dir/Q3-15.pdf [V] |
| MoReGen (Dec 2025) | LLM agents write physics-sim code (Pymunk/Blender) plus render; evaluator loop | LLM-written simulation code plus an evaluator loop works for Newtonian object motion [V]. This supports our "agent writes script → engine simulates → lint feeds back" loop. | https://arxiv.org/html/2512.04221 [V] |

### 1.5 Plausibility metrics used in the literature (details in §4)
- **PhysDiff** [V]:
  - Penetrate = distance from ground to the lowest body vertex below ground.
  - Float = distance from ground to the lowest vertex above ground. Both have **5 mm tolerance**.
  - Skate = average horizontal displacement of foot joints in contact in two adjacent frames.
  - Phys-Err = sum of the three (mm).
  - Example values on HumanML3D: MDM Skate 1.41, Float 18.9, Penetrate 11.3 mm; PhysDiff 0.51 / 2.60 / 1.00 mm.
- **CLoSD** [V]: same metrics on joints; a frame pair "skates" if both frames have minimum joint height ≤5 mm.
- **Rempe 2020** [V]: Floating = fraction of foot joints >3 cm off ground when they should be in contact; Penetration >3 cm; Skate = moving >2 cm while in contact; plus GRF %BW and Ballistic GRF.
- **LINGO** [V], via DIMOS: `Pene_%scene` (fraction of body vertices inside scene objects), `Pene_mean`, `Pene_max`, plus foot sliding. Reach success = hand within 20 cm.
- **Biomechanics residuals** [V]:
  - Hicks et al. 2015: residual force <5% of net external force (peak and RMS); residual moment <1% of COM height × net external force.
  - OpenSim best practice: peak residual 10–20 N, mean 5–10 N.
  - Gupta et al. 2022: ZMP-based per-frame thresholds — ΔF_x,z <10%, ΔF_y(vertical) <5% of peak GRF, ZMP–COP distance <5 cm, free-moment change <10%.
- **Friction cone** [V]: μ = 0.5 (Rempe) or μ = 0.6 (PIP). Linearized pyramid `|f_x|,|f_z| ≤ μ f_y`, `f_y ≥ 0`.
- **Contact wrench cone for a rectangular foot** (Caron, Pham, Nakamura 2015) [V]:
  - `|f_x| ≤ μf_z`, `|f_y| ≤ μf_z`, `f_z > 0`;
  - `|τ_x| ≤ Y f_z`, `|τ_y| ≤ X f_z` (equivalent to ZMP inside the rectangle);
  - yaw bound `τ_min ≤ τ_z ≤ τ_max`, where `τ_min = −μ(X+Y)f_z + |Y f_x − μτ_x| + |X f_y − μτ_y|` and `τ_max = +μ(X+Y)f_z − |Y f_x + μτ_x| − |X f_y + μτ_y|`.

---

## 2. Recommended architecture: a training-free, scene-grounded "motion compiler"

### 2.0 Pipeline overview

```
Agent script (DSL) ──► Parser/validator ──► Contact-Phase IR (CPIR; UniHSI-CoC++)
                                                    │
World spec: gravity vec, units, surfaces(μs, μk,    ▼
compliance), props(mass, inertia, parts) ──► Scene queries (BVH/SDF, walkable grid,
                                             affordance resolver: part → target frames)
                                                    │
                     ┌──────────────────────────────┼───────────────────────────────┐
                     ▼                              ▼                               ▼
          Locomotion planner              Interaction primitives            Prop physics
          (A* path → footsteps →          (sit/stand, reach, grasp,         (deterministic rigid
           DCM CoM → swing trajs)          jump, push, carry, step-down)     bodies; char = kinematic
                     └──────────────► Whole-body kinematic solver ◄──────┘   capsules; attach/release)
                                      (contacts exact → pelvis/root solve →
                                       analytic limbs → prioritized DLS COM)
                                                    │
                       Seeded variation (bounded noise, OU sway, null-space)    
                                                    │
                                        Motion lint (kinematic + centroidal ID +
                                         CWC feasibility + prop checks) ──► text + JSON
                                                    │
                     Candidate sampling: K plans → lint cost → pick best (deterministic)
                                                    ▼
                                     Output: per-frame skeleton + props + contact labels
```

### 2.1 Determinism and the numeric substrate (Tier 1) [P]
- **Fixed internal rate**: 120 Hz. Resample to the output fps at the end; trajectories are analytic or piecewise-polynomial, so derivatives are exact, not finite differences.
- **Single-threaded solver**, or threads with fixed-order reductions.
- **PRNG**: explicit `seed` in the script; a counter-based or PCG/xoshiro generator; one sub-stream per actor and per subsystem (`hash(seed, actor_id, "footsteps")`), so adding an action does not reshuffle unrelated noise.
- **Floating point**: use the `libm` crate (or nalgebra `ComplexField`) for transcendental functions. Avoid fused or SIMD paths that vary by platform. Rapier states that cross-platform determinism requires its `enhanced-determinism` feature (incompatible with its SIMD/parallel features), IEEE-754-2008 compliance, and nalgebra's `ComplexField`/`RealField` versions of sin/cos rather than the std methods [V] (https://rapier.rs/docs/user_guides/templates/determinism/).
- **Dependencies**:
  - `glam` or `nalgebra` for math;
  - `parry3d` for collision queries [R: Rapier's collision crate];
  - `rapier3d` for props only (Tier 1) and active ragdoll (Tier 2).
  - Rapier supports kinematic position-based bodies whose velocity is inferred for realistic pushing of dynamic bodies [V], and multibody (reduced-coordinate) joints with motors (target position, stiffness, damping) [V].

### 2.2 World spec and the agent-facing DSL (Tier 1)

**World block (declared physics):**
```
world {
  units: m, kg, s                     # mandatory; lint flags implausible scale (§4 M14)
  gravity: [0, 0, -1.62]              # any vector; up = -g/|g|
  surface floor   { mu_s: 0.6, mu_k: 0.5, compliance: 0 }
  surface cushion { mu_s: 0.8, compliance: 0.03 }   # allowed penetration (m) for soft seats
}
prop chair  { mesh: "...", mass: 6,  parts: { seat: surf(...), back: surf(...) } }
prop crate  { box: [0.6,0.6,0.6], mass: 40, dynamic: true }
actor A { height: 1.75, mass: 73, sex: male, seed: 42, style: { arm_swing: 1.0, lean: 0.0 } }
```

**Verbs** (high-level only; agents never author joint angles; see §1.4 ANLP 2025):
```
A.walk(to=table.front, speed=auto|<m/s>|slow|fast, gait=auto|walk|run|lope)
A.turn(face=window)
A.sit(on=chair.seat) ; A.stand()
A.reach(hand=R, target=cup.handle, keep=[feet])   # keep = contacts that must persist
A.grasp(R, cup) ; A.release(R, onto=table.top)
A.carry(crate, hands=both, to=door)
A.push(crate, dir=+x, dist=1.0)
A.step_over(log) ; A.climb_stairs(stairs, to=top)
A.jump(to=box.top) ; A.jump_down(from=box.top, to=floor.spot)
A.idle(2.0s, sway=natural)
```

**Contact-Phase IR (CPIR).** Every verb compiles to phases. This is UniHSI's CoC [V] plus timing, numbers and force requirements:

```
Phase { t0, t1,
        contacts: [ (L_sole, floor, STICK), (pelvis, chair.seat, SUPPORT, normal:+up) ],
        targets:  [ (R_hand, cup.handle, POSE, tol: 0.02) ],
        com_rule: OVER_SUPPORT | DCM_PLAN | BALLISTIC,
        wrench_req: [ (R_hand, crate.face, force: 160 N along +x) ] }
```

**Validation rules (fail fast, with a message to the agent):**
- skill-tuple grammar, à la SIMS [V]: `sit` must be followed by `stand` before `walk`; `release` needs a prior `grasp`; `walk` can bridge any two skills;
- reachable affordances: the part exists, and its top surface normal is within 30° of up for `sit` [P];
- mass feasibility (push, carry; §2.4).

### 2.3 Locomotion planner (Tier 1)

**Step 1 — Walkability map**
- Rasterize the scene at 5 cm cells [P].
- A cell is walkable if it has an upward-facing surface whose slope θ satisfies `tan θ ≤ min(μ_s, tan 30°)` [D for the friction part, P for 30°].
- The headroom column must be clear up to H + 0.1 m.
- Inflate obstacles by the body radius, 0.28 m [P].
- Per cell, store surface height and the `surface_id` (for μ).

**Step 2 — Path**
- 8-connected A* with deterministic tie-breaking (lexicographic on (f, g, x, y)).
- Cost = length + 2·|Δheight| + turning penalty [P].
- Smooth with string-pulling; the curvature limit at speed v is `κ ≤ a_lat_max/v²` with `a_lat_max = 0.3·g` [P].

**Step 3 — Gait parameters from world rules (§1.2.2)**
- `L = 0.53·H` [R].
- `z_c = 0.55·H − 0.02` [R/P]. The COM sits at ≈55% of stature in standing [R].
- `ω = sqrt(g/z_c)`.
- Step length `s` and step time `T` per §1.2.2.
- Double-support ratio `r_ds = 0.2` at preferred speed, shrinking linearly to 0.05 at `Fr_tr` [R/P].
- Step width `w = 0.10 m` (×H/1.75) [R/P].

**Step 4 — Footsteps**
- March along the path with step length s. Alternate feet at ±w/2 lateral offsets. Yaw = path tangent; at turns, limit Δyaw per step to 30° [P] (spin-turns = in-place stepping).
- Snap each foot to the surface: raycast along −û. The foot box (≈0.26×0.10 m, scaled by H [V for foot length 258 mm, de Leva]) must have ≥80% of its sole area supported [P].
- **Stairs**: detect a riser when the height jump between consecutive candidate cells is in (0.05, 0.25] m [P]. Then quantize the steps to one foot per tread, centred, with heel ≥ 2 cm from the nosing [P]. Reduce speed so Fr is no more than 0.15. Use step time 0.7–0.9 s on Earth, scaled by sqrt(g_E/g) [P/D].
- **Obstacle step-over**: obstacle height ≤ 0.35·L (≈0.33 m) [P]. Place the pre-step ≥0.15 m before the obstacle and the post-step ≥0.15 m after [P]. Swing clearance = obstacle top + 0.06 m [P].
- **Step-up/-down >0.25 m** routes to `climb` or `jump_down` (Tier 1 provides `jump_down`; `climb` is Tier 2).

**Step 5 — CoM**
- 3D DCM per Englsberger [V].
- VRP for each footstep: the foot centre plus `Δz_vrp = g/ω²` along û, applied to the actual 3D foot heights, so stairs raise the CoM correctly.
- Recursion from the final rest step (ξ = final VRP); integrate `ẋ = ω(ξ − x)` at 120 Hz.
- For double support, interpolate the VRP linearly between feet over `r_ds·T`. This is the standard "continuous double support" refinement [R].

**Step 6 — Vertical CoM**
- Pure DCM with constant Δz_vrp yields CoM height = foot height + z_c.
- Add a small vertical bob: amplitude `A_b ≈ 0.02 m × min(1, Fr/0.2)` [R/P], with phase so the minimum is at double support (inverted-pendulum vaulting).
- **Then re-check the ballistic/unilateral constraint**: the vertical acceleration must stay above −g, i.e. GRF ≥ 0. Clamp `A_b ≤ 0.8·g/(2π f_step)²` [D]. This automatically **reduces the bob in low gravity**. Skipping it is exactly the bug that makes Earth-tuned gaits illegal on the Moon (§6, S10).

**Step 7 — Swing foot**
- Horizontal: minimum-jerk from lift-off to touch-down over `(1 − r_ds)·T`.
- Vertical: piecewise quintic through apex = max(terrain under the path, obstacle tops) + clearance (0.05 m flat, 0.06 m over obstacles) [P].
- Sweep-check foot capsules against the scene SDF and raise the apex if there is a hit.
- Foot pitch: heel-strike dorsiflexion ≈10°, toe-off plantarflexion ≈15–20° [R]. Use Johansen's footbase to keep heel/toe constraints consistent [V].

**Step 8 — Run / lope** (`Fr > Fr_tr(g)`)
- Tier 1 approximation: alternating stance phases (run) or same-foot double contacts (skip).
- Flight phases are **exactly ballistic**: `c(t) = c0 + v0t + ½g_vec t²`.
- In stance, the vertical CoM is a parabola with acceleration `a_s` such that the impulse balances gravity over the cycle: `a_s·t_stance = g·(t_flight + t_stance)` (momentum balance) [D].
- Check peak GRF `m(a_s + g)` ≤ 3 BW for running [R].

### 2.4 Interaction primitives (Tier 1), with formulas, defaults and failure modes

**(a) sit(on=part)**
- **Affordance**: from the seat part, take the seat point = the part's top-surface centroid shifted 0.12 m back from the front edge [P], the seat normal n_s and the front direction.
- **Approach**: walk so the feet land at seat-front + 0.08 m (ankles roughly under the knees) [P], facing away from the seat; turn in place if needed.
- **Descent** (≈1.4 s on Earth, scaled by sqrt(g_E/g)) [P/D]:
  - Pelvis target = seat point + n_s × (ischial clearance 0.01 m).
  - Trunk flexes to ≈30° [R] so the horizontal COM stays inside the feet polygon with margin ≥2 cm until the pelvis is 5 cm above the seat (controlled, eccentric descent).
  - Support then transfers to the seat over 0.2 s; the CPIR seat contact switches on.
- **Stand**: the reverse, with the verified phase structure [V]:
  - flexion-momentum (trunk forward until the COM projection is ≥3 cm inside the foot polygon [P]);
  - seat-off;
  - extension;
  - stabilization.
  - Total time 1.6–1.9 s at Earth gravity [V]. Phase fractions 0.28/0.18/0.54 [V-secondary].
- **Failure modes**:
  - seat too high or low relative to knee height (>1.4× or <0.6× knee height) [P] → lint SCALE warning;
  - seat surface not up-facing;
  - no free floor area in front;
  - soft cushion without a `compliance` value → spurious penetration.

**(b) reach(hand, target)**
- Comfortable reach radius from the shoulder `R_c = 0.85·(upper arm + forearm + ½ hand)` [P].
- **Decision**:
  - if distance ≤ R_c → arm only;
  - if ≤ R_c + lean budget, where lean = hip flexion up to 45° [P] subject to ZMP margin ≥2 cm → arm + lean;
  - otherwise insert a `walk` so the target lies within 0.75·R_c [P].
- **Timing**: Fitts `T = a + b·log2(2D/W)` with `a = 0.15 s`, `b = 0.12 s/bit`, `W` = target tolerance [R/P].
- **Hand path**: minimum-jerk with a via-point lifted 5 cm above any table SDF intersection [P].
- **Failure modes**: target inside a closed volume; elbow flips (needs a pole-vector heuristic: elbow down/out); reaching across the body with the wrong hand → choose the hand by side unless specified [P].

**(c) jump(to) / jump_down(from,to)**
- **Flight**: exact ballistic with the declared `g_vec`. For a target displacement Δ (horizontal d, vertical Δh) and chosen flight time T_f:
  - `v0 = Δ/T_f − ½ g_vec T_f`;
  - choose T_f by minimizing `|v0|` subject to clearance over edges [D].
- **Takeoff feasibility** [D]: `|v0| ≤ v_max(g) = sqrt(2·d_push·(a_max − g))`.
  - `d_push ≈ 0.35 m` [R/P].
  - `a_max ≈ 2.1·g_E` is calibrated so an Earth countermovement jump reaches ≈0.45 m: `v = sqrt(2·9.81·0.45) = 2.97 m/s`, so `a_max = 2.97²/(2·0.4) + 9.81 = 20.8 m/s²` [D].
  - Under lunar g this predicts v_max ≈ 3.9 m/s and a vertical jump ≈4.7 m [D]. That figure is a model extrapolation and should be labelled as one.
- **Landing**: absorb over depth `d_land` chosen so the average deceleration gives peak vGRF ≤ the target.
  - Average force ≈ `m(v_land²/(2 d_land) + g)`; peak ≈ 1.5× average [R/P].
  - Default target: soft landing 2.0 BW, hard cap 4.5 BW. Literature: 1.6–2.6 BW from 40 cm; 2.4–4.9 BW from 60 cm [V].
  - With `v_land = sqrt(2 g H_drop)` this gives `d_land = v²/(2(a_tgt − g))`, clamped to [0.1, 0.45]·L [P].
- **Failure modes**: d_land exceeds the knee range (deep squat) → lint TORQUE/ROM warning and suggest a smaller drop or a roll (Tier 2).

**(d) push(object, dir, dist)**
- **Required force**: start `F_s = μ_s,obj·m_obj·g`; sliding `F_k = μ_k,obj·m_obj·g`; plus `m_obj·a`.
- **Character limits** [D/P]:
  - foot friction `F ≤ μ_s,feet·m_body·g` (the vertical hand force component is ignored in Tier 1);
  - strength cap `F ≤ 0.6·m_body·g_E` [R, unverified rough figure for brief maximal horizontal push].
  - If infeasible → plan error: "crate (300 kg, μ=0.4) needs 1177 N; max ≈ 430 N".
- **Posture**: the hands at height h_h apply −F to the body. The required lean puts the ZMP at mid-foot: `x_c − x_mid = F·h_h/(m_body·g)` (moment balance about the ZMP; quasi-static) [D]. Stagger the feet (split stance, 0.35·L) [P].
- **Prop motion**: the crate is a dynamic Rapier body with the planned force applied at the contact face. The hands are kinematically attached to the face and the feet step to follow. The lint verifies hand–crate contact (≤1 cm) and that the crate's motion matches F − friction (one-way coupled) [P].

**(e) carry(object) / grasp / release**
- **Attach**: on grasp, the object becomes a rigid child of the hand frame(s) and its mass and inertia are **added to the hand segment(s)** for COM, ZMP and inverse dynamics.
- **Posture**: counter-lean so the combined COM stays over the support (same rule as (d) with gravity load).
- Reduce speed by `Fr_carry = Fr·(1 − 0.5·m_obj/m_body)` [P].
- **Release**: the object becomes dynamic with the hand's linear/angular velocity at release. "Place" = a release with velocity ≤ 0.05 m/s and the object's support polygon containing its COM projection (lint M15).

**(f) idle(sway)**
- OU process on the horizontal COM target: `dX = −X/τ dt + σ_s sqrt(2/τ) dW`, with τ = 0.5 s and stationary SD σ_s = 5 mm [P].
- The target COP RMS distance ≈ 9 mm and median power frequency ≈ 0.35 Hz in young adults [V] (Lin et al. 2008 data, via https://stacks.cdc.gov/view/cdc/186877/cdc_186877_DS1.pdf).
- Realize it with an ankle strategy (whole-body lean). Under lunar g, scale τ by sqrt(g_E/g) [D/P].

### 2.5 Whole-body kinematic solver (Tier 1)

Per frame, in priority order:
1. **Contacts exact.** Feet on the planned footbase poses (Johansen footbase: heel+toe) [V]; seated pelvis; grasping hands.
2. **Root / pelvis.** Start from the planned CoM. Compute pelvis position as `CoM_target − (COM_offset of the current pose relative to the pelvis)`. Iterate 2–3 times, because the offset depends on the pose [P]. Then apply the Kovar root projection so the feet are reachable (sphere / sphere-intersection) with knee damping near full extension [V]. Permit ≤1% bone stretch only as a last resort, and flag it in the lint [P].
3. **Limbs.** Analytic two-bone IK with pole vectors (knee forward along the foot direction, elbow down/out) [R].
4. **Spine and head.** Distribute the trunk lean target over 3 spine joints with weights 0.4/0.35/0.25 [P]. Head gaze is a look-at with rate limit 300°/s [P].
5. **COM refinement.** One or two prioritized DLS iterations (damping λ = 0.05 m, SDLS-style per-singular-value clamping [V]) to correct the residual COM error with arms/spine, in the null space of the contacts [R].
6. **Joint limits.** Clamp to the ROM table (§3) with a soft margin of 5° [P].
7. **Style layer, computed beforehand.**
   - Arm swing: shoulder flex/extend counter-phase to the same-side leg; amplitude `A = 25°·min(1, v/1.4)` [R/P].
   - Pelvis rotation ±5° and pelvic list ±4° [R].
   - Torso lean into acceleration: `θ = atan(a_h/g)` (Rosen) [V concept, D formula].

### 2.6 Prop physics coupling (Tier 1 → Tier 2)
- **Tier 1 (simplest robust):** one-way coupling.
  - Character capsules (16 segments) are `KinematicPositionBased` bodies updated with `set_next_kinematic_*`, so Rapier infers their velocity and pushes dynamic props realistically [V].
  - Props are dynamic with declared mass and μ.
  - The character does **not** feel reactions physically. Instead, the planner budgets the forces (push, carry), and the lint adds measured contact impulses from Rapier on character capsules into the character's required-wrench check. Unplanned collisions then show up as residuals or "unexplained impulse" warnings.
- **Attach/release:** use a fixed joint, or reparent to the hand while carried (avoids solver jitter); switch back to dynamic on release [P].
- **Tier 2 (active ragdoll):** on loss of balance or a big impact:
  - Trigger when the DCM leaves the reachable capture region (no feasible next step within `0.6L`, the Coros max step [V]), or when an incoming impulse exceeds `0.3·m·sqrt(g·L)` [P].
  - Swap the character to a Rapier multibody with joint motors targeting the last kinematic pose [V for motor API]. Blend stiffness to 20% over 0.3 s [P].
  - Optional **root assist**: a decaying residual wrench on the pelvis, as in RFC-Implicit's 6-D root force [V], so it can recover; it must be reported in the lint as a hand-of-god force.
  - SIMBICON-style balance feedback [V] can drive stepping recovery for short pushes.

### 2.7 Seeded stochastic variation (Tier 1)

**Per-step noise** (i.i.d. Gaussian, then clamped and projected):

| Parameter | SD | Source |
|---|---|---|
| step time | CV 2% (≤3% in healthy young adults) | [V] Beauchet 2009, https://pmc.ncbi.nlm.nih.gov/articles/PMC2731039/ |
| step length | 1.5 cm (<1.6 cm) | [V] dissertation summary of normative data, https://d-scholarship.pitt.edu/28172/1/Dissertation_ETD_Maha_Almarwani_2016.pdf |
| step width | 2.0 cm (<2.5 cm) | [V] same |
| foot yaw | 2° | [P] |

**Projection rule.** After perturbing step i:
1. Recompute the DCM recursion.
2. Require that the ZMP (VRP projection) stays inside the stance polygon with ≥1.5 cm margin and that `ξ_eos,i` is reachable by step i+1 (`|ξ_eos,i − foot_{i+1}| ≤ 0.6L`) [P].
3. If not, scale the noise down by 0.5 and retry (≤4 times), else drop it. This preserves validity by construction.

**Continuous noise.**
- OU processes (τ 0.3–1.0 s) on posture-prior targets: head yaw/pitch, arm-swing amplitude ±15%, spine twist ±2°, finger curl.
- Inject them as the *secondary* task in the prioritized IK, so contacts, COM and hand targets are untouched [P].
- Perlin-style coherent noise for idle "liveliness" (Perlin & Goldberg 1996, Improv) [R].

**Plan sampling** (predictive sampling, Howell 2022 [V]):
1. For each verb, generate K = 8 candidates [P] varying approach side, footstep count/phase, lean/crouch depth and timing ±10%.
2. Score with the lint cost `J = Σ w_m·violation_m + 0.1·duration + 0.05·effort` [P].
3. Keep the argmin, with ties broken by candidate index.
4. With `variants: N` (Monte Carlo), output the top-N *distinct* passing plans plus a robustness summary (fraction of seeds passing each metric).

### 2.8 Tier 2 (stretch)
1. **Full floating-base RNEA** (§5) for joint torques vs the limit table, and a CWC QP over multi-contact (sit + hands on armrests; push).
2. **Second-pass ZMP correction** (Kajita's multibody compensation): compute the true multibody ZMP of the IK result, feed the error to a preview controller, and re-solve the CoM [V concept].
3. **SLIP-based run, lope and skip** with true stance dynamics; lunar skipping templates per Ackermann & van den Bogert [V].
4. **Climb** (hands + feet multi-contact, CIO-style phase templates) and **roll on landing**.
5. **"Physicalize" pass**: short-window SAMCON-lite or predictive sampling over PD targets in a Rapier multibody, tracking the kinematic plan [V concepts]. Report the tracking error as an extra lint metric.
6. **Active ragdoll and reaction-to-impact** (§2.6).
7. **Spacetime smoothing** à la Tak & Ko (UKF per frame) to remove residual-heavy frames while staying close to the plan [V concept].

### 2.9 Tier 3 (future learned priors, optional data, never required)
- A small pose prior (VAE/flow, a few MB) used *only* as the posture-prior term in IK. Weights shipped as data and evaluated on CPU (~1 ms/frame) [P].
- A motion-matching or style database of *licensed* clips, used for the upper-body style layer while the lower body stays planned. This addresses the "robotic look" (§7).
- Optional offline integration with GPU stacks (CLoSD/MaskedMimic-style tracking) as an external service whose outputs still pass the same lint. Contract: learned components may propose; the lint disposes.

### 2.10 Failure modes (summary)

| Component | Failure mode | Detection / mitigation |
|---|---|---|
| Walkability / A* | Narrow gaps, thin props missed at 5 cm | Sweep-test capsules after footsteps; on hit → lint PENETRATION with the frame range; re-plan with a finer grid |
| DCM | Very short steps or long T in low g → long settling; extreme turns | Clamp T ∈ [0.3, 2.0]·sqrt(g_E/g) [P]; spin-turn limit |
| IK | Knee pop, over-extension, elbow flips | Kovar knee damping [V]; pole vectors; bone-stretch flag |
| Sit / stand | COM never gets over the feet (seat too low/deep) | Feasibility pre-check: max trunk flexion 60° [P] → error + hint "raise seat or move feet back" |
| Jump | Required v0 > v_max | Plan error with the numeric gap; suggest a step-down or a different landing |
| Push / carry | Force exceeds friction or strength | Plan error with numbers |
| Props | Rapier jitter on attach; stacking instability | Reparent while carried; sleep thresholds; lint M15 |
| Variation | Noise accumulates into infeasibility | Projection rule plus retry/drop (§2.7) |
| Determinism | Platform float differences | libm / nalgebra ComplexField; `enhanced-determinism`; golden-hash tests |

---

## 3. Parametric humanoid: segment table (16 segments, extendable to 18–19)

### 3.1 Segment inertial parameters (de Leva 1996, adjusted Zatsiorsky–Seluyanov) [V]

Source: https://robotics.unibs.it/Antropometria/deLeva-ParametriDinamiciAntropometria.pdf, Table 4. Reference subjects: males 73.0 kg, 1.741 m; females 61.9 kg, 1.735 m.

How to read the table:
- Mass is % of body mass.
- CoM is % of segment length measured from the **origin** endpoint (proximal or cranial).
- Radii of gyration are % of segment length about the sagittal (r_s), transverse (r_t) and longitudinal (r_l) axes.
- Segment moment of inertia: `I = (M·m%)·(ℓ·r%)²` [V].
- Scale lengths by stature/1.741 (M) or /1.735 (F).

| # | Segment (origin→end) | Len M (mm) | Len F (mm) | Mass M % | Mass F % | CoM M % | CoM F % | r_s M/F % | r_t M/F % | r_l M/F % |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | Head+neck (vertex→C7) | 242.9 | 243.7 | 6.94 | 6.68 | 50.02 | 48.41 | 30.3/27.1 | 31.5/29.5 | 26.1/26.1 |
| 2 | Upper trunk UPT (C7→xiphoid) | 242.1 | 228.0 | 15.96 | 15.45 | 50.66 | 50.50 | 50.5/46.6 | 32.0/31.4 | 46.5/44.9 |
| 3 | Mid trunk MPT (xiphoid→omphalion) | 215.5 | 205.3 | 16.33 | 14.65 | 45.02 | 45.12 | 48.2/43.3 | 38.3/35.4 | 46.8/41.5 |
| 4 | Lower trunk/pelvis LPT (omphalion→mid-hip JC) | 145.7 | 181.5 | 11.17 | 12.47 | 61.15 | 49.20 | 61.5/43.3 | 55.1/40.2 | 58.7/44.4 |
| 5,6 | Upper arm (shoulder JC→elbow JC) | 281.7 | 275.1 | 2.71 | 2.55 | 57.72 | 57.54 | 28.5/27.8 | 26.9/26.0 | 15.8/14.8 |
| 7,8 | Forearm (elbow JC→wrist JC) | 268.9 | 264.3 | 1.62 | 1.38 | 45.74 | 45.59 | 27.6/26.1 | 26.5/25.7 | 12.1/9.4 |
| 9,10 | Hand (wrist JC→3rd MCP) | 86.2 | 78.0 | 0.61 | 0.56 | 79.00 | 74.74 | 62.8/53.1 | 51.3/45.4 | 40.1/33.5 |
| 11,12 | Thigh (hip JC→knee JC) | 422.2 | 368.5 | 14.16 | 14.78 | 40.95 | 36.12 | 32.9/36.9 | 32.9/36.4 | 14.9/16.2 |
| 13,14 | Shank (knee JC→lateral malleolus) | 434.0 | 432.3 | 4.33 | 4.81 | 44.59 | 44.16 | 25.5/27.1 | 24.9/26.7 | 10.3/9.3 |
| 15,16 | Foot (heel→toe tip) | 258.1 | 228.3 | 1.37 | 1.29 | 44.15 | 40.14 | 25.7/29.9 | 24.5/27.9 | 12.4/13.9 |

Checks:
- Mass sum: males 50.40 (trunk + head) + 9.88 (arms) + 39.72 (legs) = **100.00%**; females **99.99%** [D].
- Trunk subsegment lengths C7→mid-hip: 242.1 + 215.5 + 145.7 = 603.3 mm, matching de Leva's whole-trunk CERV–MIDH length of 603.3 mm [V/D].
- Alternative hand endpoint (wrist→3rd fingertip): length 187.9/170.1 mm, CoM 36.24/34.27% [V].

**Extending to 18–19 segments [P]:**
- **Toes (×2)**: split the foot at the MTP line at ≈75% of foot length; give the toes ≈20% of foot mass [R]. This is needed for heel-toe roll.
- **Neck**: split head+neck at ≈80/20 mass with the neck CoM at mid-length [R].
- **Clavicle/shoulder girdle**: kinematic only (massless), for shrug and reach.

**Contact proxies** [P]:
- capsules per segment, radius ≈ 0.5 × transverse radius of gyration × segment length (rough);
- feet = boxes 1.00 × 0.38 × 0.30 of foot length;
- seat contact patch = pelvis box under the ischial tuberosities.

### 3.2 Joint ranges of motion (degrees)

AAOS reference values [V] (https://www.physio-pedia.com/Range_of_Motion_Normative_Values). In parentheses: CDC/Soucie 2011 normative means for ages 20–44, F/M [V] (https://archive.cdc.gov/www_cdc_gov/ncbddd/jointrom/index.html).

| Joint | Motion | AAOS | Soucie 20–44 (F/M) |
|---|---|---|---|
| Hip | flexion / extension | 120 / 20 | 133.8/130.4 ; 18.1/17.4 |
| Hip | abduction / adduction | 40 / 20 | — |
| Hip | internal / external rotation | 45 / 45 | — |
| Knee | flexion / extension | 135 / 0 | 141.9/137.7 ; hyperext 1.6/1.0 |
| Ankle | dorsiflexion / plantarflexion | 20 / 50 | 13.8/12.7 ; 62.1/54.6 |
| Shoulder | flexion / extension | 180 / 60 | 172.0/168.8 ; — |
| Shoulder | abduction / adduction | 180 / 30–40 | — |
| Shoulder | internal / external rotation | 70 / 90 | — |
| Elbow | flexion / extension | 150 / 0 | 150.0/144.6 ; hyperext 4.7/0.8 |
| Forearm | pronation / supination | 80 / 80 | 82.0/76.9 ; 90.6/85.0 |
| Wrist | flexion / extension | 80 / 70 | — |
| Neck | flexion / extension / rotation / lateral | 45 / 45 / 60 / 45 | — |
| Spine (thoraco-lumbar, total) | flexion / extension / lateral / rotation | ≈80 / 25 / 35 / 45 [R] | — |

Lint use: **WARN** beyond the Soucie mean; **FAIL** beyond AAOS + 10° [P].

### 3.3 Joint torque limits (for the Tier-2 torque lint)

Anderson, Madigan & Nussbaum 2007 [V] give peak isometric torque normalized by body weight × height (age 18–25, M/F). Absolute values below are for 73 kg × 9.81 × 1.75 m = 1253 N·m [D].
- hip extension 0.161/0.181 → **≈200 N·m**
- hip flexion 0.113/0.127 → ≈140 N·m
- knee extension 0.163/0.159 → **≈205 N·m**
- knee flexion 0.087/0.080 → ≈110 N·m
- ankle plantarflexion 0.095/0.104 → ≈120 N·m
- ankle dorsiflexion 0.033/0.027 → ≈40 N·m

**Caveat [V]:** Chen et al. 2025's meta-visualization argues the Anderson plantarflexion value (≈0.7 N·m/(kg·m)) is too low even for walking. They report 0.5–2.0 N·m/(kg·m) for plantarflexion, 1.0–2.0 for knee extension, and 1.5–2.0 for hip flexion when extended. They also note running needs ≈1.2 N·m/(kg·m) plantarflexion.
→ Defaults [P]: hip ext 250, hip flex 180, knee ext 250, knee flex 120, **ankle PF 200**, ankle DF 50 N·m (73 kg, 1.75 m), scaled ∝ m·H.

Upper body (rough [R], unverified): shoulder flexion/abduction ≈60–90 N·m, elbow flexion ≈70 N·m, trunk extension ≈250 N·m.

Lint: WARN above 80% of the limit; FAIL above 120% (the limits are crude) [P].

### 3.4 Gait norms vs height (Earth)
- Preferred speed ≈1.3–1.4 m/s; at preferred speed step ≈0.42·H, cadence ≈112 steps/min, walk ratio ≈0.0063–0.0069 m/(steps/min) [V].
- Stance/swing ≈60/40% of the stride; double support ≈20% of the cycle at normal speed [R].
- Variability (young healthy) [V]: stride-time CV <3%; step-length SD <1.6 cm; step-width SD <2.5 cm; stride-time SD <0.032 s.
- Walk-run transition ≈2.0 m/s (Fr 0.45) [V].
- Peak vertical GRF in walking ≈1.1–1.2 BW; in running ≈2–3 BW [R].

---

## 4. Motion-lint: metric definitions, formulas, thresholds

**Conventions**
- `û = −g_vec/|g|`.
- BW = m_total·|g|, the **declared** gravity, so lunar BW is smaller.
- Contacts come from the planner (CPIR); for imported motion, auto-labelled as: a point is "in contact" if its height above the surface is ≤5 mm (CLoSD [V]) **and** its tangential speed is ≤0.1 m/s [P].
- Frame rate f. Metrics are evaluated on the 120 Hz internal trajectory.
- Output per metric: PASS / WARN / FAIL, worst frame range, value vs limit, and a one-line fix hint.

| ID | Metric | Formula | Literature anchor | Default thresholds [P] |
|---|---|---|---|---|
| M1 | **Foot skate** | Per contact point j over in-contact frame pairs: `s_t = ‖Π_⊥û(p_j,t − p_j,t−1)‖`. Report mean (mm/frame at 30 fps equivalent) and **per-contact-phase drift** `D = ‖Π(p_end − p_start)‖` | PhysDiff Skate (mm): MDM 1.41, PhysDiff 0.51 [V]. Rempe: >2 cm while in contact = skate [V] | PASS: mean ≤0.5 mm/frame and D ≤1 cm. WARN: D ≤2 cm. FAIL: D >2 cm |
| M2 | **Ground / scene penetration** | `pen = max(0, −SDF_scene(x))` over body proxy points (capsule surface samples or mesh vertices). Report max, mean over frames, and `%verts inside` | PhysDiff tolerance 5 mm [V]. Rempe >3 cm [V]. LINGO Pene_%scene / mean / max [V] | Rigid surfaces: PASS max ≤5 mm; WARN ≤2 cm; FAIL >2 cm or %inside >1%. Compliant surfaces: allowance = `compliance` |
| M3 | **Float** | During declared contact: gap `= SDF(p_j) > 0`. Whole-body float: no point within 5 mm of any surface and phase not BALLISTIC | PhysDiff 5 mm tolerance; Rempe >3 cm [V] | PASS ≤5 mm; WARN ≤3 cm; FAIL >3 cm, or any non-ballistic whole-body float >50 ms |
| M4 | **Ballistic consistency** | Frames with no contact: `e_b = M‖c̈ − g_vec‖/BW` (%BW) and `‖L̇_G‖/(BW·L)` | Rempe "Ballistic GRF" (ideal 0%; kinematic baseline 255%) [V] | PASS ≤5% BW; WARN ≤20%; FAIL >20% ("character accelerates without contact: jet-pack") |
| M5 | **ZMP / CoP margin** | Required ZMP from the centroidal wrench (§5.2): `p = c + ((z_g − c_û)F_⊥ − (N × û)_⊥)/F_û` (planar formula in §5.2). Margin = signed distance from p to the convex hull of the active coplanar contact polygon (positive = inside) | Kajita ZMP [V]; Gupta: ZMP–COP ≤5 cm [V] | PASS margin ≥1 cm. WARN ≥ −2 cm. FAIL < −2 cm for >50 ms, or < −5 cm on any frame. Multi-level contacts → use M6 instead |
| M6 | **Contact-wrench feasibility / friction** | Solve NNLS `min‖Gλ − w_req‖²`, λ ≥ 0, over friction-pyramid generators (§5.3). Report the required friction `μ_req = ‖f_t‖/f_n` per contact | Caron CWC [V]; friction pyramid μ = 0.5–0.6 [V] | PASS `μ_req ≤ 0.8·μ_s(surface)` and residual (M7) passes. WARN ≤ μ_s. FAIL > μ_s ("feet would slip on surface 'ice'") |
| M7 | **Residual (hand-of-god) wrench** | `r = w_req − Gλ*`. Force %BW = ‖r_f‖/BW; moment % = ‖r_τ‖/(BW·h_com) | Hicks 2015: force <5% net external force; moment <1% of COM height × force (peak and RMS) [V]. RFC root residual [V] | PASS RMS ≤5% and peak ≤10%. WARN peak ≤25%. FAIL peak >25%. Unilaterality violations (ground must pull) are always FAIL |
| M8 | **GRF magnitude plausibility** | Peak `f_n,total/BW` per phase type | Walking ≈1.1–1.2 BW [R]; landing 1.6–4.9 BW [V]; kinematic-noise GRF up to 1237% [V] | Walk ≤1.6, run ≤3.5, landing ≤4.5 (soft target 2–3) BW; else WARN; >6 BW FAIL |
| M9 | **Joint limits** | Per DoF, excess beyond the ROM table (§3.2) | AAOS / Soucie [V] | WARN beyond Soucie mean; FAIL beyond AAOS +10° |
| M10 | **Joint torques** (Tier 2) | RNEA τ (§5.4) vs limits (§3.3) | Anderson 2007; Chen 2025 [V] | WARN >80%; FAIL >120% |
| M11 | **Smoothness / pops** | Per-joint angular velocity and jerk; normalized jerk; spike = value > 6× rolling median [P]; root/effector velocity discontinuity >0.5 m/s per frame at 30 fps | — | FAIL on a spike, or angular velocity >25 rad/s outside impacts [P] |
| M12 | **Self-collision** | Capsule–capsule penetration between non-adjacent segments | — | WARN >1 cm; FAIL >3 cm |
| M13 | **Contact / task achievement** | Distance from declared contact pairs to targets: pelvis–seat, hand–cup, object–target | InterPhys: sit hip ≤20 cm, carry box ≤20 cm [V]; CLoSD get-up pelvis ≤0.3 m [V]; LINGO reach ≤20 cm [V] | Ours stricter: PASS ≤2 cm (hands), ≤3 cm (pelvis/seat); FAIL >5 cm |
| M14 | **Scale / world consistency** | (a) Character H vs prop scales (seat/knee 0.6–1.4; table/H 0.35–0.55; riser ≤0.25 L). (b) Gait vs gravity: Fr of the actual speed; cadence vs `sqrt(g/L)` expectation; flag walking with Fr > Fr_tr(g) (Kram table). (c) Units sanity: H ∈ [0.5, 2.5] m when units = m | Kram 1997; Alexander [V] | WARN outside ranges; FAIL for impossible combinations (e.g., walk at Fr >1, which the inverted-pendulum model cannot do [V]) |
| M15 | **Prop consistency** | (a) Prop moves without contact or applied force (teleport): `‖Δx‖ > 1 mm` with no contact and not ballistic. (b) Unsupported prop at rest: COM projection outside its support polygon. (c) Carried prop separation from the hand >1 cm. (d) Prop–prop interpenetration >5 mm | — | FAIL for (a)–(c); WARN for (d) |
| M16 | **Balance recoverability** (optional) | Capture point / DCM `ξ` at each frame vs reachable step region (`‖ξ − stance‖ ≤ 0.6 L`, Coros) | Pratt; Coros [V] | WARN when outside for >100 ms in non-ballistic phases ("would fall") |

**Aggregate score** [P]: `S = Π_m (PASS = 1, WARN = 0.9, FAIL = 0.5)`. The summary line lists FAILs first.

**Example text output** [P]:
```
MOTION LINT  clip=jump_down_box  120Hz→30fps  g=(0,0,-9.81)  seed=42
FAIL M4 ballistic     f41-f52   residual 38%BW during flight (curve eased at apex) → use ballistic arc v0=(1.1,0,0.4) m/s
FAIL M8 grf           f53-f55   peak 7.9 BW on landing, knee flex 9° → absorb ≥0.28 m (knee ≥55°)
WARN M5 zmp_margin    f58-f63   ZMP 1.6 cm behind heels → shift CoM forward / step back
PASS M1 skate 0.2 mm/f   PASS M2 penetration max 3 mm   PASS M13 contact 1.1 cm
SCORE 0.23 (2 FAIL, 1 WARN)
```

**Implementation notes**
- **Imported (external) motion**: smooth positions with Savitzky–Golay (window 9 at 120 Hz, order 3) before differencing [R/P]. Planned motion uses analytic derivatives.
- Add a posecode-style text summary (PoseScript/MotionScript vocabulary [V]) so the LLM reads "left knee completely bent at landing" rather than raw numbers.

---

## 5. Inverse dynamics on a kinematic motion (~300 lines of Rust)

### 5.1 Inputs
- Per frame t: segment world poses `(R_i, p_i)` for i = 0…15 (0 = pelvis/root), with linear and angular velocities and accelerations. Planned motion uses analytic derivatives; imported motion uses central differences after smoothing.
- Masses `m_i`, CoM offsets, body-frame inertia `I_i` (from §3.1).
- `g_vec`.
- Contact set `C_t`: for each contact k, the segment, the surface normal n_k, friction μ_k, and the contact polygon vertices (4 for a foot box, 4 for a seat patch, 1 for a fingertip/palm push point).
- Prop interaction wrenches from the plan (push/carry) or from Rapier contact impulses / dt.

### 5.2 Centroidal required wrench (Tier 1; ≈60 lines)
1. `M = Σ m_i`; `c = Σ m_i c_i / M`; derivatives likewise.
2. `L_G = Σ_i [ m_i (c_i − c) × (ċ_i − ċ) + R_i I_i R_iᵀ ω_i ]`. Compute `L̇_G` by analytic or central difference of `L_G`.
3. Add known external non-contact wrenches (carried object treated as part of the hand mass; a pushed crate as an external wrench `w_obj` at the hand).
4. Required wrench from the environment, about c: `F_req = M(c̈ − g_vec) − F_obj`, `N_req = L̇_G − N_obj`.
5. **Planar required ZMP** for the coplanar case, with the support plane through point o and normal û [D]:
   - `p = c + [ (o − c)·û · F_⊥ − (û × N_req) ] / (F_req·û)` restricted to the plane.
   - On flat ground with z up this reduces to `p_x = c_x + ((z_g − c_z)F_x − N_y)/F_z` and `p_y = c_y + ((z_g − c_z)F_y + N_x)/F_z`.
   - For LIPM (N = 0, c̈_z = 0) this recovers Kajita's `p_x = x − (z_c/g)ẍ` [D ✓].
   - If `F_req·û ≤ 0` → **unilaterality violation** (ground would have to pull) → M7 FAIL.

### 5.3 Contact-wrench-cone feasibility via NNLS (≈110 lines)
1. For each contact vertex v with normal n and tangents t1, t2, build m = 4 (or 8) pyramid generators `g_k = normalize(n + μ(cos θ_k t1 + sin θ_k t2))`, θ_k = 2πk/m. Each column of the 6×K matrix G is `[g_k ; (v − c) × g_k]`.
2. Contacts marked "grasp" get an additional ± tangential/normal box of generators bounded by grip strength [P].
3. Solve `min_λ≥0 ‖Gλ − w_req‖² + ε‖λ‖²` (ε = 1e−6·BW⁻²) with **Lawson–Hanson NNLS** [R]:
   - augment `[G; sqrt(ε) I]`, `[w; 0]`;
   - deterministic, fixed max iterations 3K;
   - K ≈ 16–48, so ≈10–50 µs per frame [R estimate].
4. Outputs:
   - λ* → per-contact forces `f_k`, CoP per foot, `μ_req,k = ‖f_t‖/f_n`;
   - residual `r = w_req − Gλ*` → M7;
   - feasibility flags → M6.

   This is exactly the "does F = ma hold with admissible contact forces?" test of Hicks [V], with Caron's CWC [V] implicit through the vertex pyramids. Vertex pyramids are equivalent to the CWC for polygonal contacts.
5. Ballistic frames (C_t = ∅): `r = w_req`, which feeds M4.

### 5.4 Floating-base RNEA for joint torques (Tier 2; ≈130 lines; Featherstone) [R]
- **Spatial algebra** (≈60 lines): 6-D motion/force vectors; Plücker transforms `X` from (R, p); cross operators `v×` and `v×*`; spatial inertia from (m, c, I).
- **Forward pass**, root first, with joint motion subspaces S_i: 3-DoF ball joints as 3 columns; root as a 6-DoF free joint.
  - `v_i = X_i v_parent + S_i q̇_i`
  - `a_i = X_i a_parent + S_i q̈_i + v_i × S_i q̇_i`
  - **base acceleration** `a_0 = a_root − g_spatial` (gravity trick)
- Since we already have world-frame kinematics, an equivalent simpler form works: compute each body's spatial momentum rate directly, `f_i = I_i a_i + v_i ×* I_i v_i` in the world frame, using `a_i` that includes `−g`.
- Subtract external forces on body i: contact forces `f_k` from §5.3 mapped to the body's spatial force at its origin, plus prop wrenches.
- **Backward pass**, leaves → root:
  - `τ_i = S_iᵀ f_i` (joint torques, 3-vector for ball joints)
  - `f_parent += X_iᵀ f_i`
- **Root check**: `f_0` should be ≈0. Its magnitude equals the residual from §5.3 (up to differencing error). This is a strong unit test: assert |f_0 − r| < 1e−6·BW on synthetic motions.
- Compare `τ_i` against the §3.3 limits, decomposed into anatomical axes (flex/ext, ab/ad, rotation) → M10.

### 5.5 Unit tests that pin correctness (deterministic) [P]
1. Static standing: residual ≈ 0; ZMP = COM projection; τ_ankle ≈ m·g·(COM−ankle) lever.
2. Pure ballistic parabola under arbitrary `g_vec`: M4 = 0; perturb the apex with an ease curve → M4 > 20%.
3. LIPM-generated CoM: ZMP equals the planned VRP projection (±1 mm).
4. Free fall with spin: `L̇_G = 0` holds.
5. Lunar gravity with an Earth-gait vertical bob: unilaterality FAIL frames are detected.
6. RNEA root wrench vs centroidal NNLS residual agree.

---

## 6. Benchmark scenarios, baselines and expected deltas

**Baselines (to be implemented exactly as written) [P]**
- **B0 — naive keyframe: an LLM agent writes bpy keyframes on the armature without world knowledge** (the hybrid-specific version, B0-bpy, with rig-level failure modes is given in §9.10):
  1. Root translated linearly between waypoints at constant height above z = 0 (ignores terrain), constant speed.
  2. A looping in-place canned walk cycle (fixed 0.70 m step, 1.07 s stride), time-scaled to cover the distance (stride length not adapted).
  3. Action poses (sit, reach, crouch, landing) placed at target transforms and Bézier-eased between keys (ease in/out everywhere, including jump apexes).
  4. No IK, no contact enforcement, no physics.
  5. Carried props parented to the hand at grasp; pushed props translated in lockstep.
  6. Gravity value ignored.
- **B1 — "game foot-IK" baseline**: B0 plus per-frame foot raycast IK onto the ground and pelvis lowering. No COM / dynamics reasoning. This represents typical engine retargeting.
- **Ours-T1**: Tier-1 pipeline, default parameters, seed 0. Also report Monte-Carlo pass rate over 32 seeds.

All numbers in the table are **predictions for validation [P]**, derived from the mechanics of each baseline. They are not measured results.

| # | Scenario | Setup | Key metrics | Expected B0 → B1 → Ours |
|---|---|---|---|---|
| S1 | Flat walk | 6 m straight, H = 1.75 m, auto speed (1.35 m/s) | M1, M8, M14 | Skate: B0 ≈ stride-mismatch speed / fps. A 10% mismatch → 0.13 m/s ≈ 4.5 mm/frame; drift ≈7 cm per contact → FAIL. B1 ≈ same (IK doesn't fix horizontal slip). Ours ≤0.5 mm/frame, D <1 cm |
| S2 | Turns | 90° corner and 180° turn in place | M1, M12, M16 | B0: feet pivot-slide 10–20 cm on turns (FAIL); possible leg crossing (M12). Ours: spin-turn steps ≤30°/step; PASS |
| S3 | Stairs up | 5 steps, riser 0.17 m, tread 0.28 m | M2, M3, M5, M13 | B0: penetration ramps to ~0.85 m by the top step (root at z = 0) or floating if the root follows a ramp: FAIL (>17 cm). B1: penetration fixed but knee over-extension / stretched legs (M9, M11 pops). Ours: ≤5 mm, one foot per tread |
| S4 | Stairs down | same, descending | M2, M3, M5, M8 | Same as S3, plus B1 ZMP behind heels on descent. Ours: VRP follows treads; peak GRF ≤1.5 BW |
| S5 | Step over obstacle | 0.25 m-high log across the path | M2, M12, M13 | B0/B1: swing foot passes through the log (penetration ≈ log height). Ours: clearance ≥6 cm, M2 PASS |
| S6 | Sit + stand | Chair seat 0.45 m, then stand | M2, M3, M5, M13 | B0: pelvis eased to the seat → either thigh–seat penetration 2–8 cm or float; COM behind heels before seat contact → ZMP FAIL (would fall backwards). Stand-up without flexion-momentum → ZMP FAIL. Ours: margin ≥2 cm, pelvis–seat ≤3 cm, stand 1.6–1.9 s |
| S7 | Reach cup on table | Table 0.75 m, cup 0.55 m beyond the edge; also from seated | M9, M13, M5 | B0: hand short of target (M13 FAIL) or arm hyperextension if keyed to the target. Ours: lean or step inserted, hand error ≤2 cm, ZMP PASS |
| S8 | Jump down | From a 0.6 m box to floor 0.5 m ahead | M4, M8, M9, M3 | B0: eased arc → ballistic residual 30–100% BW (FAIL); landing with little knee flexion → implied peak GRF >8 BW (FAIL). Ours: M4 ≤5%, peak GRF 2–3 BW, knee flexion ≥50° |
| S9 | Push crate | (a) 40 kg, μ = 0.4 → needs ≈157 N; (b) 300 kg → ≈1177 N | M5, M6, M7, M15 | (a) B0: no lean → hand reaction makes the ZMP move 0.157·1.0/(73·9.81)≈… [D: Δx = F·h/(mg) ≈ 0.22 m at h = 1.0 m] behind the stance → FAIL; feet skate. Ours: leaned split stance, PASS. (b) Ours: **plan-time error** with numbers; B0 animates it silently |
| S10 | Lunar walk | g = 1.62, 10 m, "walk" at 1.35 m/s (Earth-typical) and at auto | M4, M7, M14 | B0 (Earth cycle): Earth walking COM vertical accelerations reach ≈ −0.3 g_E ≈ −3 m/s² [R], below −1.62 → **ground must pull** in mid-stance (M7 unilaterality FAIL) and Fr = 1.35²/(1.62·0.93) ≈ 1.2 > 1 (M14 FAIL: impossible walking). Ours: at 1.35 m/s selects **lope/skip** (Fr > Fr_tr(0.165 g) ≈ 0.9), ballistic flights PASS; at auto walks ≈0.55 m/s with ≈1.3 s steps |
| S11 | Carry box | 10 kg box 0.4 m cube, 4 m, place on table | M5, M13, M15 | B0: no counter-lean → combined COM shifts ≈ (10·0.35)/(83) ≈ 4 cm forward [D], ZMP margin shrinks toward toes (WARN); placement teleport/float (M15). Ours: counter-lean, place with velocity ≤0.05 m/s, prop rests stably |
| S12 | Jump up (Earth vs Moon) | Onto a 0.4 m box, 0.6 m ahead | M4, M8, M14 | B0: same eased curve on both worlds (ballistic FAIL; Moon flight time wrong by ≈2.5×). Ours: Earth v0 ≈ 3.2 m/s within v_max; Moon flight longer, consistent with g; lint PASS |
| (S13 opt.) | Slope / uneven | 15° ramp and bumpy floor (±3 cm) | M2, M3, M6 | B0 floats/penetrates by the terrain amplitude. Ours PASS; μ check flags ramps with μ < tan 15° = 0.27 |

**Protocol [P]**
- Fixed scenes as JSON fixtures; golden-hash the outputs for determinism.
- Report per-metric values and the aggregate score; run Monte Carlo over 32 seeds for "Ours-T1".
- Add a perceptual check: a 2-AFC user study (Ours vs B1) on rendered clips; until that exists, label any "looks natural" claim as unvalidated.

---

## 7. Risks and honest limits

1. **It will still look somewhat robotic.**
   - LIPM/DCM produces textbook CoM paths; real gait has heel-toe roll timing, a double-hump GRF, asymmetric arm swing and continuous micro-adjustments.
   - Our style layer (arm swing, pelvis rotation and list, lean) is parametric, not learned.
   - Rosen-style tricks (velocity-continuous interpolation, bounce scaling) help [V], but nuance such as weight-shift personality, hesitation and anticipatory gaze will be missing. Tier 3 (pose prior / style clips) is the realistic fix.
2. **Transitions are the weak spot.** Walk→sit, carry→place and stand→reach are hand-authored phase templates. Learned systems beat open-loop templates largely *because* of closed-loop correction; CLoSD's open-loop sit/get-up success was 0.19/0.23 [V]. Our "closed loop" is plan → lint → re-plan, which catches errors but does not invent new behaviour.
3. **Kinematic ≠ dynamic.** The character never physically reacts to props in Tier 1. A crate that doesn't slide as planned (wrong μ) leaves the hands drifting off the face; this is caught by M13/M15 but not "felt". Active ragdoll (Tier 2) is needed for true reactions and falls.
4. **Inverse-dynamics validity depends on the model.**
   - de Leva parameters are means for young Caucasian adults [V]; stylized or cartoon characters violate them.
   - Thresholds such as Hicks's 5% / 1% are biomechanics-lab standards [V] that animation may not need. Our animation thresholds (§4) are **proposals** and must be tuned against the benchmarks.
5. **Low-gravity gait is under-validated.**
   - Dynamic similarity breaks at ≤0.2 g (Kram) [V].
   - Skipping as the lunar preference comes from simulation plus Apollo anecdote [V].
   - Our cadence and lope parameters are model extrapolations. Jump heights under low g (§2.4c) are derived, not measured.
6. **LLM interface risk.** LLMs are weak at body-part-level specification (≈70% accuracy) [V]. Keep the DSL verb- and affordance-level, and make the lint text actionable. Agents may still pick infeasible goals (e.g. pushing 300 kg). Plan-time numeric errors are essential.
7. **Determinism and portability.** Cross-platform bit-exactness needs disciplined math (libm / ComplexField; Rapier `enhanced-determinism`, which excludes SIMD/parallel) [V]. Performance may suffer slightly.
8. **Scene understanding.** Everything depends on props carrying correct **part annotations** (seat, back, top, handle) and correct physical properties (mass, μ, compliance). Auto-deriving parts from raw meshes (largest up-facing surface at 0.35–0.55 m height = seat) is heuristic [P] and will misfire on unusual furniture.
9. **Hands and fingers.** No grasp synthesis beyond attach and fixed grip poses. Fine manipulation (cups, handles) will look stiff.
11. **Hybrid (Blender) risks** (detail in §9.9):
    - Arbitrary control rigs can defeat automatic bake targeting; render-proxy mode is the universal fallback but loses rig-driven correctives.
    - IK-control bakes are only approximate.
    - Skinned meshes are rarely watertight, so mesh-volume mass needs validity gates.
    - The Blender Python API drifts between majors (legacy Action API removed in 5.0 [V]), so the importer must be version-pinned and CI-tested per release.
10. **Unverified figures to re-check before freezing defaults**:
    - z_c / L ratios (0.53 H hip height, 55% COM height);
    - arm-swing amplitude;
    - Fitts constants;
    - max push force 0.6 BW;
    - walking GRF peaks;
    - spine ROM;
    - upper-body torque limits;
    - Lawson–Hanson NNLS timing;
    - Orin/Deits/Chestnutt citations.

---

## 9. Hybrid mode: planning in Rust, rendering the user's own Blender armature

**Scope.** The Rust engine plans and verifies motion. The character, however, is the user's rigged Blender armature (Rigify, Mixamo, Auto-Rig Pro, UE-style, VRM or custom), and final frames render in Blender. Everything in §1–§8 still applies. This section adds four things: (1) rig ingestion and retargeting, (2) where to write keys, (3) mass from a skinned mesh, (4) foot contact points. It ends with hybrid lint metrics and benchmarks.

**Design rule.** *Plan on the rig's own skeleton, not on an average human that is retargeted afterwards.* If the planner, IK and lint all run on the rig's measured joint offsets, then "retargeting" is reduced to a frame-convention change (rest orientation and bone roll). It is not a proportion change, so it cannot introduce foot skate. This rule is the single most important decision for the hybrid. [P]

### 9.0 Data flow (deterministic contract)

```
Blender (bpy exporter, read-only)              Rust engine                         Blender (bpy importer)
 rig.json:  bones, rest matrices,      ──►  role map + confidence      ──►  clip.json: per-mapped-bone
            parents, flags, constraints      rig-specific humanoid           armature-space pose matrices
            props, weights, mesh stats       mass model, foot contacts       (+ root), fixed fps, seed
                                             plan → IK → lint                 → bake keys (mode §9.5)
                                                    ▲                                    │
                                                    └── readback.json: evaluated deform-bone world
                                                        matrices + evaluated sole vertices per frame
                                                        → lint M17–M19 (closed loop, §9.8)
```

- **Rust stays the only source of numbers.** The Blender side only extracts data, converts spaces and writes keys. All maths is mirrored in Rust and unit-tested against Blender readback fixtures. [P]
- **Units.**
  - Engine metres = Blender units × `scene.unit_settings.scale_length` × armature-object world scale.
  - Use the full `object.matrix_world`. FBX imports, including many Mixamo files, often carry a 0.01 object scale with bones 100× longer [R].
  - Blender is Z-up. The declared world gravity vector is expressed in Blender world space.
- **API drift.** Blender 4.4 introduced slotted actions (layers → strips → channelbags). Blender 5.0 **removed** the legacy `action.fcurves`, `action.groups` and `action.id_root` [V: https://developer.blender.org/docs/release_notes/5.0/python_api/ ; https://developer.blender.org/docs/release_notes/4.4/upgrading/slotted_actions/].
  - The importer must write F-curves through `bpy_extras.anim_utils.action_ensure_channelbag_for_slot(...)` and `channelbag.fcurves.ensure(...)`, filled with `keyframe_points.foreach_set`, rather than per-frame `keyframe_insert`.
  - Pin one importer per Blender major version and run CI against each supported version.

### 9.1 Extracting the rig (rest pose)

Read the following per bone, in armature space:

| Field | Source (bpy) | Use |
|---|---|---|
| name, parent, children | `Bone.name/parent/children` | hierarchy, role mapping |
| head, tail (rest) | `Bone.head_local`, `Bone.tail_local` [V] | joint centres, segment lengths |
| rest frame | `Bone.matrix_local` (4×4, rest, armature space) [V] | rest orientation incl. roll (bone Y axis = head→tail; roll = rotation about Y [V: blender.stackexchange 165742]) |
| flags | `use_deform`, `use_connect`, `use_inherit_rotation`, `inherit_scale`, `use_local_location` (default True [V]) | space conversion; deform vs control |
| pose constraints | `PoseBone.constraints` (type, target, subtarget, influence, mute) | detect control rigs; which bones are driven |
| custom props | e.g. Rigify `IK_FK`, `IK_Stretch`; ARP IK/FK switch [V] | bake mode |
| rotation mode | `PoseBone.rotation_mode` | quaternion vs Euler keys |
| skinned meshes | objects whose Armature modifier targets this rig | vertex groups (deform bones only) |
| rest-pose mesh | evaluated mesh with `armature.pose_position = 'REST'` | foot soles, volumes, stature |

**Size control.** For the mesh, the exporter sends either per-bone statistics computed in Blender, or a vertex subsample. Voxelization needs triangles, so send a decimated proxy of at most about 50k triangles with per-vertex dominant bone and weight. Shape keys and drivers are recorded but not evaluated. [P]

**Sanity checks at ingest** [P]:
- **Rest pose = bind pose.** Compare evaluated-mesh-at-REST against the base mesh coordinates; mismatch >1 mm means the armature was edited after binding, so warn.
- **Rest pose type.** Read the upper-arm elevation: ~0° means T-pose, 30–50° means A-pose.
- **Forward axis.** Take the horizontal component of the ankle→ball direction, averaged over both feet. In Blender convention, characters usually face −Y [R].
- **Floor offset.** Lowest sole vertex z in rest (§9.7).

### 9.2 Automatic bone-role mapping

**Canonical roles.** We use the VRM 1.0 humanoid set. Required: hips, spine, head, upperLeg/lowerLeg/foot ×2, upperArm/lowerArm/hand ×2. Optional: chest, upperChest, neck, shoulder ×2, toes ×2, eyes, jaw, fingers [V: https://github.com/vrm-c/vrm-specification/blob/master/specification/VRMC_vrm-1.0/humanoid.md]. VRM explicitly allows non-humanoid bones between humanoid bones and expects only hips to translate [V]; we adopt both rules.

**Step 1 — normalize names.**
- Strip namespaces up to `:` (`mixamorig:`).
- Strip known prefixes `DEF-`, `ORG-`, `MCH-` (Rigify) [V] and `c_` (ARP controller prefix [V]).
- Lowercase.
- Tokenize on `_ . - space` and camelCase.
- Extract side from any of: suffix `.l/.r`, `_l/_r`, `.L/.R`, `-L`; prefix `left/right`, `l_/r_`. Note that ARP uses `.x` for centre bones [V].

**Step 2 — convention tables** (exact match first, then token regex). Left side shown:

| Role | Mixamo [V] | Rigify deform (DEF-) [V/R] | ARP deform [V] / controls | UE5 [V] | VRM [V] |
|---|---|---|---|---|---|
| hips | Hips | spine [R: first spine bone = hips] | root.x / c_root_master.x | pelvis | hips |
| spine | Spine | spine.001 | spine_01.x | spine_01 | spine |
| chest | Spine1 | spine.002 | spine_02.x | spine_03 | chest |
| upperChest | Spine2 | spine.003 | spine_03.x | spine_05 | upperChest |
| neck | Neck | spine.004 (+.005) [R] | neck.x | neck_01 | neck |
| head | Head | spine.006 | head.x | head | head |
| shoulder | LeftShoulder | shoulder.L | shoulder.l | clavicle_l | leftShoulder |
| upperArm | LeftArm | upper_arm.L (+.001 segment) [R] | arm_twist.l, arm_stretch.l [R] | upperarm_l | leftUpperArm |
| lowerArm | LeftForeArm | forearm.L (+.001) [R] | forearm_stretch.l, forearm_twist.l [V] | lowerarm_l | leftLowerArm |
| hand | LeftHand | hand.L | hand.l [R] | hand_l | leftHand |
| upperLeg | LeftUpLeg | thigh.L (+.001) [R] | thigh_twist.l, thigh_stretch.l [V] | thigh_l | leftUpperLeg |
| lowerLeg | LeftLeg | shin.L (+.001) [R] | leg_stretch.l, leg_twist.l [V] | calf_l | leftLowerLeg |
| foot | LeftFoot | foot.L | foot.l [V] | foot_l | leftFoot |
| toes | LeftToeBase | toe.L | toes_01.l [V] | ball_l | leftToes |

Sources:
- Mixamo↔Rigify mapping: https://gist.github.com/frnsys/e1eaea896bd01e6388b54e1ebf9782c7
- ARP bone lists: https://site-builder.wiki/posts/29829 and https://www.lucky3d.fr/auto-rig-pro/doc/rig_behaviour_doc.html
- UE5 list and parent indices from the engine's retarget template: https://zenn.dev/lath380/articles/d8fba28efe66f1

Notes on the table:
- **Twist and stretch segments.** One role may map to a **chain of 1–3 collinear bones** (Rigify `.001` B-bone segments; ARP twist + stretch; UE twist bones). A role is then defined as *proximal joint = head of first bone, distal joint = tail of last bone*.
- **Ambiguous spine indices.** Treat the Rigify spine indices and the Mixamo/UE spine-to-chest assignment as **ambiguous by design**. Resolve them geometrically:
  - chest = the spine bone whose tail is nearest the shoulder heads;
  - neck = the bone between that bone and the head.

**Step 3 — topology fallback** (any naming; also used to cross-check names) [P]:
1. Take deform bones that carry non-zero skin weight. Treat non-deform bones between them as pass-through, following the VRM rule.
2. **Up** is armature +Z (corrected by object rotation). **Hips** is the bone where at least 3 heavy subtrees meet: two **descending** chains whose distal ends reach the lowest 10% of rig height, and one **ascending** chain. Score candidates by descent extent and left/right length symmetry.
3. **Legs.** In each descending chain:
   - first merge near-collinear consecutive bones (angle <10°, connected) into segments;
   - the two longest segments are thigh and shin;
   - foot is the next segment, whose tail moves *horizontally forward*;
   - its child is toes, if present.
4. **Spine.** Follow the ascending chain up to the **branch bone** with three significant subtrees: two lateral arms plus a central neck. That branch bone is chest/upperChest. Above it come neck, then head (the terminal bone at the top of the chain).
5. **Arms.** Each lateral chain from the branch bone gives: shoulder (short first segment, <0.12 H [P]), then the two longest segments (upper arm, forearm), then hand (the segment whose children fan into ≥3 finger chains).
6. **Side.** Use the cross product, not names: with up = +Z and forward f measured from the feet, left = up × f. For a character facing −Y this gives left = +X [D]. ARP's own documentation phrases the axis convention from the viewer's side ("+X = right") [V]. To avoid that kind of ambiguity, **geometry decides, and names only confirm**.
7. **Confidence per role.** Score = 0.6·name score + 0.4·geometry score, where the geometry checks are:
   - left/right segment lengths within 5%;
   - thigh/shin ratio 0.8–1.3;
   - hip height 0.40–0.60 H;
   - arm span ≈ H ± 15% [R anthropometric];
   - hinge plane consistency.

   Any required role below 0.8, or any name-vs-geometry conflict such as mirrored sides, triggers a lint `MAP` error. The agent then has to confirm with `rig.map role=leftUpperLeg bone="Bone.012"`, and mappings persist per rig hash.

**Out of scope, detected and rejected with a message.** Digitigrade legs (three long leg segments), extra limbs, and quadrupeds. [P]

### 9.3 Proportions: build the planner's humanoid from the rig

- **Joint centres** are role heads in the rest pose: hip = upperLeg head, knee = lowerLeg head, ankle = foot head, ball = toes head, and likewise for the arm. Segment lengths are distances between consecutive joint centres.
- **Overall dimensions.**
  - Leg length L = hip-joint height above the sole plane (§9.7).
  - Stature H = top of head mesh − sole plane.
  - If there is no mesh, H = head tail z − sole, with a 4% scalp allowance [P].
- **Everything downstream uses these numbers.** This covers z_c (§1.2.1 LIPM height, set to the rig's own pelvis-COM height), Froude gait scaling with the rig's L (§1.2.2), reach envelopes, step height and ROM. A chibi rig (L ≈ 0.35 H) therefore automatically takes shorter, quicker steps at the same Froude number.
- **Joint limits.** ROM limits (§3.2) are anatomical, so they are kept. Hinge axes are estimated from rig geometry:
  - knee/elbow axis = normal of the hip-knee-ankle (or shoulder-elbow-wrist) plane in rest;
  - if the limb is straight in rest, axis = f × (limb direction), so a bend goes forward for knees and backward for elbows.

  Rigs whose rest knee is bent *backwards* are flagged.
- **Stylized warning.** If segment ratios fall outside de Leva ±30% [P], the rig is labelled `stylized`. The mass model then prefers the mesh volume (§9.6), and the lint notes that the anthropometric torque limits are extrapolated.

### 9.4 Retargeting math (canonical solution → rig keys)

**Notation.** All rotations are armature-space unless stated.
- R⁰_b = rotation part of `Bone.matrix_local` (rest).
- K⁰_b = canonical rest frame of the segment, built from the **same** head and tail: y = (tail − head)/‖·‖, x = estimated hinge axis orthogonalized, z = x × y.
- The planner outputs K_b(t), the posed canonical frame per segment, plus the pelvis position.

**1. Constant rest offset** (absorbs any roll convention or axis choice):
 O_b = (K⁰_b)⁻¹ · R⁰_b.

**2. Target rig bone orientation:**
 R_b(t) = K_b(t) · O_b.

 At rest, K_b = K⁰_b gives R_b = R⁰_b, so the identity pose produces zero keys. Odd rolls (Mixamo, ARP and custom rigs differ) cancel exactly. A-pose vs T-pose does not matter for this mapping, because both frames come from the rig's actual rest. [D]

**3. Local key for a bone with an inheriting parent p** (Blender: pose = parent_pose · parent_rest⁻¹ · rest · basis):
 Q_b(t) = (R⁰_p⁻¹ R⁰_b)⁻¹ · (R_p(t)⁻¹ R_b(t)) = R⁰_b⁻¹ · R⁰_p · R_p(t)⁻¹ · R_b(t).
 For a parentless root: Q_b = R⁰_b⁻¹ R_b(t). [D]

 In practice, the **importer does not hand-roll this.** Rust emits a full armature-space 4×4 target `P_b(t)` per mapped bone. Blender converts it with `Bone.convert_local_to_pose(P_b, matrix_local, parent_matrix=…, parent_matrix_local=…, invert=True)` in a recursive parent-first walk. This is exactly the documented recipe for assigning many pose-space matrices without a depsgraph update per bone [V: https://docs.blender.org/api/current/bpy.types.Bone.html]. It handles inherit-scale, local-location and non-inheriting bones correctly. Rust keeps the same formula for prediction, and the closed loop (§9.8) proves agreement.

**4. Unmapped intermediate bones.**
- *Twist bones*: decompose the distal joint's rotation into swing and twist about the bone's y axis a:
  - twist = normalize(q_w, (q_v·a)a);
  - swing = q·twist⁻¹.

  Each twist bone gets a fraction of the twist: 0.5 for one twist bone, or 1/3 and 2/3 for two [P]. Do this only on rigs where twist bones are **not** already constraint-driven; Rigify and ARP drive them by mechanism.
- *Extra spine bones*: distribute the pelvis→chest relative rotation along the chain, proportional to bone length, by slerp fractions.
- *Fingers, face*: hold at rest, or apply a fixed grip pose template (§2.4).

**5. Pose templates** (sit, grip, idle) are authored relative to anatomical neutral (arms down, palms in), not relative to the rig's rest. They are applied through K, so they work on A-pose and T-pose rigs alike.

**6. Root motion.** Choose by what the rig offers:
- **(a) Hips-only rigs** (Mixamo, VRM, plain custom): all translation and yaw go on hips. Location keys are in the hips rest frame: loc = R⁰_hips⁻¹ (p(t) − p⁰) / s_obj, with use_local_location = True [V default].
- **(b) Rigs with a ground root** (UE `root`, Rigify `root`, ARP `c_traj` [V]):
  - the root gets the ground-projected, critically-damped-smoothed (ω = 4 rad/s [P]) pelvis-or-COM path and heading;
  - hips get the residual.

  This keeps NLA blending and game export sane. ARP documents exactly this split and its own "Extract Root Motion" on c_traj [V: https://www.lucky3d.fr/auto-rig-pro/doc/rig_behaviour_doc.html].
- **Floor offset.** If the sole plane is not at z = 0 in rest, add a constant (−z_sole) to root height so feet meet the scene floor exactly.

**7. Key hygiene.**
- **Quaternion continuity**: flip q if q·q_prev < 0.
- **Euler-mode bones** (common on controls) are keyed with `to_euler(mode, compat=prev)` to avoid ±180° flips [R mathutils `compat`].
- **No interpolation surprises**: key every frame at the engine rate, resampled to scene fps, with LINEAR interpolation (never Blender's default Bézier ease). Optionally decimate afterwards with an error bound of ≤1 mm / 0.5°, then re-verify.

### 9.5 Where to write keys: deform/FK bones vs IK controls

**Key facts.**
- **Rigify.** DEF bones are fully driven by Copy Transforms constraints [V: https://projects.blender.org/blender/blender/issues/54159], and the DEF/MCH channels are locked [V: blenderartists 673570]. **Keys written on DEF bones of a Rigify rig are silently overridden.** This is the classic failure of the naive agent.
- **ARP** works the same way: deform bones are internal and are moved by `c_` controllers [V].
- **Rigify limbs** expose:
  - FK controls;
  - IK controls `foot_ik.L` / `hand_ik.L` and poles `thigh_ik_target.L` / `upper_arm_ik_target.L`;
  - an `IK_FK` property (0 = IK, 1 = FK) and `IK_Stretch`;
  - heel and toe pivots;
  - IK↔FK snap and bake operators.
  [V: https://docs.blender.org/manual/en/latest/addons/rigify/rig_features.html ; limb_rigs.py]
- **ARP**: `c_foot_ik.l`, `c_leg_pole.l`, FK `c_thigh_fk.l`/`c_leg_fk.l`/`c_foot_fk.l`, switch 0 = IK … 1 = FK, `c_root_master.x`, `c_traj` [V].
- **Visual bake.** `bpy.ops.nla.bake(visual_keying=True, clear_constraints=…, bake_types={'POSE'}, channel_types=…)` keys the final post-constraint transforms [V: https://docs.blender.org/api/current/bpy.ops.nla.html].
- **Shear caveat.** Visual baking cannot reproduce shear from non-uniform scale, which Rigify spine stretch can cause [V: issue 54159]. Our plans never stretch bones, so this does not arise.

**Options compared**

| Mode | What we key | Exactness | Robustness across rigs | Editability | Notes |
|---|---|---|---|---|---|
| A. Deform direct | mapped deform bones (+hips/root) | exact | **only for unconstrained deform rigs** (Mixamo, VRM, UE-named, most custom) | low (FK on dense keys) | Overridden on Rigify/ARP. Detect by any Copy Transforms/Child Of/IK constraint on a mapped deform bone |
| B. FK controls | rig's FK controls with the IK/FK switch keyed to FK (1.0) | exact if the FK control → deform path is rigid (no stretch, no auto-twist) | high for known profiles (Rigify, ARP) | good (FK) | Needs a per-profile control map: role → FK control. Torso controls (Rigify torso/hips/chest) are not a plain chain, so key them via visual bake (mode D) |
| C. IK controls | foot/hand IK + pole + hips/torso; toes FK | **approximate**: the rig's own IK solver picks the knee | medium: pole-angle conventions, IK_Stretch, foot-roll mechanisms (heel/toe pivots, ARP roll cursor) all add layers | **best** for animators (planted feet stay planted when edited) | Exact only if: stretch = 0; pole placed in our hip-knee-ankle plane at ≥1 thigh length in front of the knee; foot-roll controls neutral; reach ≤0.995 L |
| D. Proxy + visual bake | a temporary **constraint-free proxy** of the deform skeleton (same names, same rest) carries our keys exactly (mode A). Rig controls get world-space Copy Transforms to it; then `nla.bake(visual_keying=True, clear_constraints=True, only_selected=True)` on those controls | exact on the controls chosen | high (Blender does all space maths, including odd parent spaces) | as B or C, depending on which controls are baked | Bake cost ~ frames × bones inside Blender; still seconds for a 10 s clip [P] |
| E. Render proxy | point the skinned mesh's Armature modifier at the proxy for rendering | exact | **universal** fallback | none (bake-out rig) | Loses rig-driven extras (corrective shape keys, drivers, helper deformers on control bones). Warn when they exist |

**Recommendation** [P]:
1. **Always produce the proxy solution first** (mode A on a proxy). It is the exact, rig-agnostic ground truth that the lint verified.
2. **Default write path:**
   - unconstrained rig → **A**;
   - known control-rig profile (Rigify, ARP) → **B through D**: FK controls, with the IK/FK switch keyed to FK;
   - unknown control rig → **D** onto the controls the mapper can identify. If the readback fails M17, use **E**.
3. **IK controls are an optional editability layer (C via D).** Snap foot_ik/hand_ik and poles onto the proxy per frame, and key IK_FK = 0 *only* if the user asks for an editable IK result.
   - It is never the default, because the rig's IK solver, not ours, then decides the knee.
   - That leaves residual knee and foot-roll error, typically ≤1–2 cm when the conditions above hold [P], and unbounded when stretch or foot roll are active.
   - In practice, Rigify's own FK→IK snap gives the same result as D.
4. **Closed-loop verify every bake** (§9.8). Readback of evaluated deform-bone world matrices must match the proxy within M17 thresholds. If it does not, retry once with the next more robust mode (C → B → A/D → E).

**Why FK/deform over IK by default.** The goal is *physically verified* motion. Only FK/deform keys reproduce the verified joint trajectory independently of each rig's solver settings. IK control keys are a UI convenience layered on top. [P]

### 9.6 Mass and inertia from a skinned mesh

Three approaches:

**(a) Anthropometric prior, scaled to the rig.**
- Segment mass m_i = f_i·M, using the de Leva fractions (§3.1), with M the declared total. Default M = 22.5·H² kg (BMI ≈ 22.5 [P]).
- COM sits at the de Leva fraction along the rig's own segment.
- Principal inertias are I = m·(r_k·ℓ_i)², with radii r_k from §3.1 and the rig's segment length ℓ_i.
- Pros: cheap, robust, independent of mesh quality.
- Cons: wrong for stylized bodies (big heads, bellies, armour).

**(b) Mesh volume per bone.**
- Skinned character meshes are rarely closed: separate eyes, open neck seams, hair cards, layered clothing. Per-bone signed-tetrahedron volumes from partitioned surfaces are therefore invalid.
- **Robust approach** [P]:
  1. Use only mesh objects bound to the armature, minus shells excluded as accessories. Exclude a shell if its name matches hair/eyelash/cloth patterns, or if it is thin: <5 mm between front and back surfaces.
  2. Voxelize at 1 cm. Decide inside/outside with a **generalized winding number** (>0.5), which tolerates holes and self-intersections [R: Jacobson et al. 2013].
  3. A 1.75 m body is ≈0.6×0.4×1.8 m, ≈0.43 M voxels. A BVH-accelerated winding number makes this sub-second on one core [P].
  4. Assign each interior voxel to a role:
     - by nearest-surface-vertex dominant weight (summed over the role's bones); or
     - more robustly, by nearest role capsule, with weights only breaking ties.
  5. Per role, compute V_i, COM_i and I_i by voxel sums. Use density ρ = 1050 kg/m³ for the trunk and 1100 for the limbs [R: Dempster-type densities], then renormalize to the declared total M.
- Validity checks:
  - implied whole-body density M/V within 850–1250 kg/m³;
  - total voxel volume within ±30% of the prior volume M/1050.

  If either fails, reject (b) with a lint note.

**(c) Recommended: hybrid shrinkage** [P].
- m_i = normalize_M( (1−w)·m_i^(a) + w·m_i^(b) ), with w = 0.5 by default.
- Use w = 0.8 when the rig is labelled `stylized` and (b) passed its validity checks.
- Clamp each m_i^(b)/m_i^(a) ratio to [0.5, 2.0].
- COM and inertia: take them from (b) when (b) is valid, otherwise from (a).
- Attached props (backpack, sword) are added as point or box masses on their parent role.

**Why it matters.** Tier-1 lint depends on the **whole-body COM**: ZMP margins and residuals. Joint torques matter only in Tier 2. A chibi head carrying 20% of mass instead of 6.9% shifts standing COM height by several cm. In leaning and pushing tasks it also shifts horizontal COM by 1–3 cm [D for typical lean angles], which is the same size as the ZMP thresholds (§4 M5). For realistic rigs, (a) alone is adequate. [P]

### 9.7 Foot (and hand) contact points from the rig

**Bone-derived joints** (always available):
- ankle = foot-role head;
- ball (MTP) = toes-role head, which equals the foot tail on connected rigs;
- toe tip = toes-role tail.

**Forward axis f_foot** = horizontal component of (ball − ankle).

**Mesh-derived contacts** (preferred) [P]:
1. Gather rest-pose vertices whose summed weight to {foot, toes} role bones (including ARP `foot.l`, `toes_01.l`, Rigify `DEF-foot.L`, `DEF-toe.L`) is ≥0.3. This is the shoe or foot surface.
2. Express them in a foot frame: origin at the ankle, x = f_foot, z = world up.
3. **Sole band** = vertices within 8 mm of the minimum z.
   - If the band splits into a heel cluster and a forefoot cluster with different heights (a heeled shoe, or a non-flat rest foot), fit the sole as the **line through the lowest heel-cluster point and the lowest forefoot point**.
   - Otherwise fit a least-squares plane.
4. Contact points:
   - **Heel** = sole-band vertex with minimum x, giving medial and lateral heel points by ±y extremes in the posterior 15%.
   - **Ball** = sole-band vertices nearest to the ball joint's x, taking the medial and lateral extremes.
   - **Toe tip** = the sole-band vertex with maximum x.
5. **Contact polygon** = 2D convex hull of the sole band, simplified to 6–8 points. Points with x < ball_x belong to the **foot** bone and the rest to the **toes** bone. They are stored as offsets in each bone's rest frame, so the polygon bends at the MTP during toe-off.
6. Derived quantities:
   - ankle height h_a = ankle z − sole z at the heel, which includes shoe thickness;
   - foot length ℓ_f = toe-tip x − heel x.

   The footbase (Johansen-style heel/ball pivots, §1.2.4) and the walking ankle-roll schedule use these values directly.

**Fallback without a usable mesh** [R anthropometric ratios]:
- foot length ≈0.152 H;
- ankle height ≈0.039 H;
- heel ≈0.25 ℓ_f behind the ankle;
- ball at the toes head, or ≈0.73 ℓ_f ahead of the heel;
- sole at ankle z − h_a.

These are flagged `approx_contacts` in lint output.

**Validation at ingest:**
- left and right sole heights equal within 5 mm;
- left and right foot lengths within 3%;
- the rest sole is near z = 0, otherwise the offset is recorded (§9.4 item 6).

**Palms.** Hand contact for push and lean is the palm-band centroid: vertices weighted to the hand that lie in the palmar half-space (normal = hand-frame −z or +z, chosen by the thumb side) [P].

### 9.8 Hybrid lint additions (closed loop)

After every bake, the Blender side evaluates the depsgraph per frame. It returns the world matrices of mapped deform bones and the world positions of each foot's contact-polygon vertices on the **evaluated, skinned mesh**. The Rust lint then runs:

| Metric | Definition | PASS | WARN | FAIL |
|---|---|---|---|---|
| **M17 bake fidelity** | max over frames and mapped joints of ‖p_readback − p_plan‖; orientation error angle | ≤5 mm and ≤2° | ≤2 cm / ≤10° | >2 cm or >10°. Also FAIL if any mapped deform bone is static while its plan moves (overridden keys) |
| **M18 mesh contact** | M1–M3 (skate / penetration / float, §4) recomputed on skinned sole vertices rather than bone points | as §4 | as §4 | as §4. Catches shoe deformation and toe-bend "candy-wrapper" artifacts |
| **M19 mapping/rig health** | min role confidence; L/R symmetry; rest = bind; non-uniform scale on mapped bones; rig limit constraints violated by the plan | conf ≥0.9 | 0.8–0.9 or stylized | <0.8, mirrored sides, digitigrade, or shear-producing scale |
| (Tier 2) M20 mesh self-contact | sampled BVH test of hand↔thigh, arm↔torso on the evaluated mesh | ≤5 mm | ≤2 cm | >2 cm |

### 9.9 Hybrid failure modes

| Failure | Symptom | Detection | Mitigation |
|---|---|---|---|
| Keys on constrained DEF bones | no motion, or partial motion | M17 static-bone check; constraint scan at ingest | mode B/D |
| Mirrored L/R mapping | limbs cross, knees bend backwards | cross-product side test vs names (M19) | geometry wins; ask the agent |
| Bone roll differences | knee bends sideways under naive Euler keys | n/a in our path (O_b absorbs roll) | always key via matrices |
| Object scale 0.01 / unit scale | motion 100× too large or too small | ingest reads matrix_world and unit scale | scale-correct locations |
| Rest ≠ bind | mesh offset from bones | ingest REST-vs-base mesh check | warn; use the evaluated mesh as truth |
| IK stretch / foot roll on IK bake | knee or foot drift 1–5 cm | M17 | zero stretch; neutral roll; fall back to FK |
| Euler gimbal / sign flips | 360° spins between frames | quaternion dot / Euler `compat` | continuity filter |
| Corrective drivers lost in render-proxy mode | volume loss at elbows/knees | driver scan | prefer B/D; warn under E |
| Blender API drift (5.x actions) | importer crash | CI per Blender major version | channelbag API; version pin |
| Stylized proportions | odd lean/COM | M19 `stylized` label | volume mass (§9.6c); gait from rig L |

### 9.10 Hybrid benchmarks (naive baseline = LLM writing bpy keyframes without world knowledge)

**B0-bpy, implemented exactly as written** [P]:
1. The agent lists `armature.pose.bones` names.
2. It keys `rotation_euler` / `rotation_quaternion` on the bones it guesses from names, using whatever it finds first, often DEF or deform bones.
3. It keys hips `location` in metres (assuming a unit object scale), and assumes the floor is z = 0.
4. It guesses bend axes from names: e.g. "knee bends about local X by +θ".
5. Keys use Blender's default Bézier easing.
6. It uses the canned 0.70 m / 1.07 s stride and the §6 B0 rules for actions.
7. It has no scene geometry beyond object origins, and ignores gravity and masses.

**B1-bpy** = B0-bpy plus the rig's IK controls planted at the z = 0 floor (or at `scene.ray_cast` hits under the feet) and a pole keyed forward. This represents a careful agent.

Rig zoo: Mixamo (0.01-scale FBX), Rigify (human metarig), ARP, UE5-named, a VRM import, a custom rig with renamed bones (`Bone`, `Bone.001`…), a chibi (L = 0.35 H, large head), and a heeled-boots character.

| # | Scenario | Metrics | Expected B0-bpy → B1-bpy → Ours [P] |
|---|---|---|---|
| S14 | Role mapping over the rig zoo | mapping accuracy on 15 core roles | B0: names fine on standard rigs (~95%), ≤50% on the renamed rig, with L/R errors possible. Ours: 100% on named rigs (with confirmation on ambiguity), ≥95% topology-only, 0 silent mirror errors |
| S15 | "Sit on chair" on every rig | M17, M9, M13 | B0: Rigify/ARP DEF keys overridden → no motion (M17 FAIL); on ≥1 rolled rig the knee bends sideways (M9 FAIL). B1: IK reaches the seat but the knee flips on a wrong pole. Ours: M17 ≤5 mm, M9/M13 PASS on all rigs |
| S16 | 6 m walk, Mixamo 0.01-scale rig | M14, M1 | B0: 100× location error (character leaves the scene) or a 0.01× crawl → FAIL. Ours exact |
| S17 | Proportion stress: same walk on chibi and tall rigs | M1, M14, M5 | B0: canned stride on the chibi ≈2× too long → skate ≈ tens of cm per step (FAIL). Ours: rig-L Froude stride, D <1 cm; volume mass moves COM up, ZMP PASS |
| S18 | Heeled-boots rig: stand, walk, stairs | M18 (M2/M3 on mesh) | B0/B1: bone-height floor → sole float or penetration 2–8 cm (FAIL). Ours: mesh-derived sole and heel-line contacts, ≤5 mm |
| S19 | Editability round-trip: Rigify bake in mode C vs B | M17, M18 | Ours-C: ≤1–2 cm knee residual (WARN) unless stretch/roll neutral. Ours-B: ≤5 mm (PASS). Confirms the default choice |
| S20 | Lunar walk on a user rig (repeat of S10) | M7, M14, M17 | B0-bpy identical to Earth → FAIL (as S10). Ours: lope/skip with rig-scaled Froude, PASS, M17 PASS after bake |

### 9.11 Hybrid references (added)
- [V] VRM 1.0 humanoid: https://github.com/vrm-c/vrm-specification/blob/master/specification/VRMC_vrm-1.0/humanoid.md
- [V] Rigify features (IK/FK, poles, snapping): https://docs.blender.org/manual/en/latest/addons/rigify/rig_features.html ; limb rig source: https://fossies.org/linux/blender/scripts/addons_core/rigify/rigs/limbs/limb_rigs.py
- [V] Rigify DEF bones driven by Copy Transforms; baking shear caveat: https://projects.blender.org/blender/blender/issues/54159
- [V] Auto-Rig Pro naming, IK/FK switch, c_traj root motion: https://www.lucky3d.fr/auto-rig-pro/doc/rig_behaviour_doc.html ; https://lucky3d.fr/auto-rig-pro/doc/ge_export_doc.html ; bone list: https://site-builder.wiki/posts/29829
- [V] UE5 Mannequin bone names and hierarchy (from the engine retarget template): https://zenn.dev/lath380/articles/d8fba28efe66f1
- [V] Mixamo↔Rigify names: https://gist.github.com/frnsys/e1eaea896bd01e6388b54e1ebf9782c7
- [V] Blender `Bone` (`matrix_local`, `convert_local_to_pose`): https://docs.blender.org/api/current/bpy.types.Bone.html ; `PoseBone.matrix` / `matrix_basis`: https://docs.blender.org/api/current/bpy.types.PoseBone.html ; bone Y axis and roll: https://blender.stackexchange.com/questions/165742
- [V] `bpy.ops.nla.bake`: https://docs.blender.org/api/current/bpy.ops.nla.html
- [V] Slotted actions (4.4) and legacy Action API removal (5.0): https://developer.blender.org/docs/release_notes/4.4/upgrading/slotted_actions/ ; https://developer.blender.org/docs/release_notes/5.0/python_api/
- [R] Generalized winding numbers (Jacobson, Kavan, Sorkine-Hornung 2013); segment densities (Dempster 1955); foot-length / ankle-height ratios of stature (Drillis & Contini); Mixamo FBX 0.01 scale; characters facing −Y; mathutils Euler `compat`; exact Rigify DEF spine index ↔ anatomical role and twist-segment naming; ARP `arm_*`/`hand.l` deform names.

---

## 8. Reference list (status)

**Verified this session [V]**
- PhysDiff: https://arxiv.org/html/2212.02500v3
- CLoSD: https://proceedings.iclr.cc/paper_files/paper/2025/file/7319b7561ffe5e2f6419acd4a2f52d6b-Paper-Conference.pdf
- UniHSI: https://arxiv.org/html/2309.07918
- Kram et al. 1997: https://spot.colorado.edu/~kram/walk-run.pdf
- Ackermann & van den Bogert 2012: https://pmc.ncbi.nlm.nih.gov/articles/PMC3327825/
- Minetti et al. 2012: https://doi.org/10.1016/j.pss.2012.06.004
- Pavei et al. 2015: https://journals.physiology.org/doi/full/10.1152/japplphysiol.01021.2014
- de Leva 1996: https://robotics.unibs.it/Antropometria/deLeva-ParametriDinamiciAntropometria.pdf
- Englsberger DCM: https://elib.dlr.de/87255/1/IROS_2013_FinalSubmission_JEnglsberger.pdf ; https://doi.org/10.1109/tro.2015.2405592
- Kajita 2003: https://mzucker.github.io/swarthmore/e91_s2013/readings/kajita2003preview.pdf
- Pratt et al. 2006: https://www.cs.cmu.edu/~cga/legs/Pratt_Goswami_Humanoids2006.pdf
- MuJoCo MPC: https://arxiv.org/abs/2212.00541
- SAMCON: https://www.cs.ubc.ca/~van/papers/2010-TOG-sampControl/2010-TOG-samcon.pdf ; https://libliu.info/Samcon/Samcon_Slides.pdf ; https://doi.org/10.1145/2893476
- SIMBICON: https://www.cs.ubc.ca/~van/papers/2007-siggraph-simbicon.pdf
- Coros 2010: https://www.cs.ubc.ca/~van/papers/2010-TOG-gbwc/paper.pdf
- CIO: https://homes.cs.washington.edu/~zoran/behavior-discovery.pdf
- Kovar 2002: https://graphics.cs.wisc.edu/Papers/2002/KSG02/cleanup.pdf
- Rosen GDC 2014: https://gdcvault.com/play/1020583/ (transcript https://www.youtube.com/watch?v=LNidsMesxSE)
- Programmable Motion Generation: https://openaccess.thecvf.com/content/CVPR2024/papers/Liu_Programmable_Motion_Generation_for_Open-Set_Motion_Control_Tasks_CVPR_2024_paper.pdf
- Move as You Say: https://arxiv.org/abs/2403.18036
- TokenHSI: https://liangpan99.github.io/TokenHSI/
- MaskedMimic: https://arxiv.org/abs/2409.14393
- InterPhys: https://dl.acm.org/doi/fullHtml/10.1145/3588432.3591525
- HumanVLA: https://arxiv.org/abs/2406.19972
- SIMS: https://arxiv.org/abs/2411.19921
- Trace & Pace: https://openaccess.thecvf.com/content/CVPR2023/html/Rempe_Trace_and_Pace_Controllable_Pedestrian_Animation_via_Guided_Trajectory_Diffusion_CVPR_2023_paper.html
- PDP: https://arxiv.org/abs/2406.00960
- LINGO: https://dl.acm.org/doi/full/10.1145/3680528.3687595
- TRUMANS: https://openaccess.thecvf.com/content/CVPR2024/html/Jiang_Scaling_Up_Dynamic_Human-Scene_Interaction_Modeling_CVPR_2024_paper.html
- Motion-Agent: https://proceedings.iclr.cc/paper_files/paper/2025/file/77c6ccacfd9962e2307fc64680fc5ace-Paper-Conference.pdf
- MoReGen: https://arxiv.org/html/2512.04221
- ANLP 2025 LLM body movement: https://anlp.jp/proceedings/annual_meeting/2025/pdf_dir/Q3-15.pdf
- HOI from Human-Level Instructions: https://openaccess.thecvf.com/content/ICCV2025/papers/Wu_Human-Object_Interaction_from_Human-Level_Instructions_ICCV_2025_paper.pdf
- TSTMotion: https://arxiv.org/html/2505.01182
- UniPhys: https://arxiv.org/abs/2504.12540
- PhysHSI: https://arxiv.org/abs/2510.11072
- InterMimic: https://arxiv.org/abs/2502.20390v2
- InfCoiL: https://arxiv.org/abs/2611.11517
- LYRIC: https://arxiv.org/html/2609.19688
- InterPrior: https://arxiv.org/abs/2602.06035
- BRIC: https://arxiv.org/html/2511.20431
- PHC: https://www.zhengyiluo.com/PHC-Site/
- PULSE: https://www.zhengyiluo.com/PULSE-Site/
- RFC: https://arxiv.org/html/2006.07364v2
- Rempe 2020: https://arxiv.org/pdf/2007.11678v2
- PIP: https://arxiv.org/abs/2203.08528
- PhysibleMDM: https://arxiv.org/abs/2610.30500
- Hicks 2015: https://pmc.ncbi.nlm.nih.gov/articles/PMC4321112/
- Gupta 2022: https://doi.org/10.1109/tbme.2021.3119773
- OpenSim best practices: https://opensimconfluence.atlassian.net/wiki/spaces/OpenSim/pages/53087686/
- Caron CWC: https://arxiv.org/html/1501.04719
- Alexander via Vaughan & O'Malley: https://smithengineering.queensu.ca/mme/faculty/deluzio/jam/files/04.01.2011_Kevin.pdf
- Walk ratio: https://pmc.ncbi.nlm.nih.gov/articles/PMC5430280/ ; https://pubmed.ncbi.nlm.nih.gov/21629125/
- Anderson 2007: https://pmc.ncbi.nlm.nih.gov/articles/PMC6820133/
- Chen 2025: https://www.hs.mh.tum.de/fileadmin/w00bbr/nd/pdf/Chen_JBiomech_2025.pdf
- AAOS ROM: https://www.physio-pedia.com/Range_of_Motion_Normative_Values
- Soucie ROM: https://archive.cdc.gov/www_cdc_gov/ncbddd/jointrom/index.html
- Stride-time variability: https://pmc.ncbi.nlm.nih.gov/articles/PMC2731039/
- Gait variability SDs: https://d-scholarship.pitt.edu/28172/1/Dissertation_ETD_Maha_Almarwani_2016.pdf
- Sway: https://stacks.cdc.gov/view/cdc/186877/cdc_186877_DS1.pdf ; https://pmc.ncbi.nlm.nih.gov/articles/PMC4393163/
- Landing GRF: https://pmc.ncbi.nlm.nih.gov/articles/PMC4167636/ ; https://pmc.ncbi.nlm.nih.gov/articles/PMC4160626/
- Sit-to-stand: https://pmc.ncbi.nlm.nih.gov/articles/PMC8183776/ ; https://users.wfu.edu/marshap/MattErin.htm
- Johansen thesis: https://runevision.com/thesis/rune_skovbo_johansen_thesis.pdf
- Kinematic Phrases: https://arxiv.org/abs/2310.04189
- PoseScript: https://arxiv.org/abs/2210.11795
- MotionScript: https://arxiv.org/abs/2312.12634
- CoMo: https://yh2371.github.io/como/
- ChatPose: https://openaccess.thecvf.com/content/CVPR2024/html/Feng_ChatPose_Chatting_about_3D_Human_Pose_CVPR_2024_paper.html
- Tak & Ko 2005: https://doi.org/10.1145/1037957.1037963
- Yamane & Nakamura 2003: https://doi.org/10.1109/tra.2003.810579
- FABRIK: https://andreasaristidou.com/publications/papers/FABRIK.pdf
- SDLS: https://mathweb.ucsd.edu/~sbuss/ResearchWeb/ikmethods/SdlsPaper.pdf
- DeepMimic / AMP / ASE: https://xbpeng.github.io/projects/{DeepMimic,AMP,ASE}/
- Rapier determinism: https://rapier.rs/docs/user_guides/templates/determinism/
- Rapier rigid-body types: https://rapier.rs/docs/user_guides/rust/rigid_bodies/
- Rapier multibody joints and motors: https://rapier.rs/docs/user_guides/rust/joint_constraints/ ; https://rapier.rs/c/3d-f64/group__joints.html

**Recalled, not re-checked [R]**
- Featherstone, *Rigid Body Dynamics Algorithms* (2008): RNEA.
- Orin, Goswami & Lee 2013: centroidal dynamics.
- Blickhan 1989; Geyer et al. 2006: SLIP.
- Flash & Hogan 1985: minimum jerk.
- Fitts 1954.
- Chestnutt et al. 2005: footstep A*.
- Deits & Tedrake 2014: MIQP footstep planning.
- Lawson & Hanson 1974: NNLS.
- Perlin & Goldberg 1996: Improv.
- Euphoria / NaturalMotion active ragdoll.
- Typical gait phase percentages and GRF peaks (Perry; Winter).
- Spine ROM; upper-body torque limits; COM height ≈55% of stature; hip height ≈0.53 H.
