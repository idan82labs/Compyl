# R16 — The agent's modelling loop: what the agent writes, what it sees, and what judges and optimises for it

Research date: 2026-12-05. Scope: evidence through late 2026 on LLM/VLM agents that build 3D shapes, and on the representations, feedback, critics, optimisers and editing handles around them. Generative image/text-to-3D systems (Tripo, Hunyuan3D, TRELLIS and similar) are covered by a sibling report. Here they appear only where they plug into the loop.

**Legend.** **[V]** means verified: I opened the primary source (paper HTML/PDF, project page or official leaderboard) and read the number there. **[R]** means recalled, or taken from a secondary summary or a short search snippet. Treat [R] as unconfirmed. Many 2026 items are arXiv preprints or self-reported leaderboards, and the report says so where it matters. Model names in 2026 benchmarks (GPT-6-Astra, Opus 5, Fable 5 and others) are reproduced as the sources print them.

---

## Executive summary — six findings that should shape the design

1. **Have the agent write relations and structure, and let a solver set the coordinates.** This is the most consistent result in the literature.
   - Holodeck: LLM-written spatial constraints plus a solver reach mean reciprocal rank 0.706 in human preference. LLM absolute coordinates reach 0.364, which is no better than random placement (0.369) [V] (https://arxiv.org/html/2312.09067).
   - LayoutVLM: removing the constraint optimisation drops in-boundary placement from 94.9 to 14.1 and the overall score from 58.8 to 6.7 [V] (https://arxiv.org/html/2412.02193v2).
   - SceneCraft: removing the relation graph drops the constraint score from 88.9 to 3.2 [V] (https://arxiv.org/html/2403.01248).
   - R3L (2026): relative relations bring collision/out-of-bounds from 4.3%/8.1% (LayoutGPT, absolute poses) to 0%/0% [V] (https://arxiv.org/html/2605.06758v2).

   All of this evidence is on scene layout. The same principle at object level, with parts attached by a solver, has Infinigen's creature system as strong precedent [V] but no head-to-head ablation that I found. It is therefore an inference, at medium–high confidence.

2. **Code over raw meshes, and the vocabulary decides the quality.**
   - Raw-vertex LLMs top out at about 500 faces in an 8k context (LLaMA-Mesh: 64 vertices and 96 faces take 1,280 tokens) [V] (https://arxiv.org/html/2411.09595). LLaMA-Mesh also scores lowest on IoGT (overlap with ground truth) in ShapeCraft's comparison [V].
   - With code, the decisive factor is the level of the library the agent calls. With an LLM-designed, semantically named function library (ShapeLib), LLM edits were judged more plausible 75% of the time and closer to intent 73% of the time than with a geometry-only library [V] (https://dl.acm.org/doi/full/10.1145/3840293).
   - Frontier agents now reach about 100% executability for Blender code. Shape fidelity is still the bottleneck (3DCodeBench agent Uni3D ≤ 0.564 [V] https://www.3dcodebench.com/). Only 42.2% of BlenderWorld tasks pass every rubric item for the best agent [V] (https://arxiv.org/html/2610.23986).

3. **Numeric, itemised feedback beats pictures, and VLMs remain poor 3D judges.**
   - In CADCodeVerify the numeric geometric-solver feedback is the upper bound: point-cloud distance 0.102 against 0.132 for VLM visual question-answer feedback and 0.150 for "look at the render" [V] (https://proceedings.iclr.cc/paper_files/paper/2025/file/81a934cd364e18ea6fdeaf57a93c17d4-Paper-Conference.pdf).
   - 3DHarnessBench (2026): giving agents Blender queries (bounding boxes, dimensions, part statistics) produces the best geometry for all 7 agents. Free camera control alone raises Uni3D by up to 16% for strong agents and lowers it by up to 17% for weak ones [V] (https://arxiv.org/abs/2609.06535).
   - VLM spatial skill is weak: GPT-5 scores 41.9% on MMSI-Bench against 97.2% for humans [V]. On All-Angles, camera-pose accuracy is 16.7–38.9% against 88.9% for humans [V].

4. **Self-critique by looking plateaus after 1–2 rounds. Progress continues only when feedback becomes more concrete or the verifier is scaled.**
   - CADCodeVerify saw no gain after 2 refinements [V].
   - Seek-CAD: a second round lifts IoGT from 0.723 to 0.735 but drops pass@2 from 0.72 to 0.55 [V] (https://arxiv.org/abs/2505.17702).
   - An FEA-feedback CAD agent (2026) improved again only when feedback switched from pass/fail to failure margins plus the offending selector [V] (https://arxiv.org/html/2605.17448v2).
   - BlenderGym: scaling the verifier (choosing among candidates) beats scaling generation once the budget is large [V] (https://arxiv.org/html/2504.01786).

5. **The engine should run the numeric optimisation, starting from an LLM-authored structure.**
   - Chat2SVG: an LLM template followed by optimisation gives image FID 33.3. Optimisation without the LLM template gives 47.2 [V] (https://openaccess.thecvf.com/content/CVPR2025/papers/Wu_Chat2SVG_Vector_Graphics_Generation_with_Large_Language_Models_and_Image_CVPR_2025_paper.pdf).
   - Gradient-free MCMC (200 iterations) over a VLM-written procedural material cuts style loss from 0.019 to 0.015 [V] (https://arxiv.org/html/2501.18623v2). Differentiable parameter optimisation adds 6–8% to perceptual similarity, but only about 1% when the program starts far from the target [V] (MultiMat, ICLR 2026).
   - LLM–optimiser division of labour: the LLM sets discrete structure, the optimiser sets the numbers.

6. **No single learned "aesthetic vector" is a reliable objective. Use a stack: hard checks, priors, and reference-based perceptual distance, with VLM judging only at the gate.**
   - The best automatic text-to-3D scorer agrees with human pairwise choices 72.5% (text-to-3D) and 76.7% (image-to-3D) of the time (3DGen-Score). CLIP agrees 66.1%, HPSv2.1 50.5% and OpenShape 50.1% [V] (https://arxiv.org/html/2503.21745v3). A 3D-native encoder (OpenShape) is at chance as a quality critic.
   - Eval3D's normal-consistency check agrees with humans 83.0% of the time on geometry, against 46.9% for GPT-4V [V].
   - With a reference image available, DreamSim (96.2% 2AFC agreement with humans) [V] or DINOv2-S/B on CPU (about 45–255 ms and about 142 ms per 224² image, depending on runtime and hardware) [V] fits a sub-second budget for a 4–6-view sheet with the small model.

**Retrieval, briefly.** For static props, recent agentic systems now prefer generation over Objaverse retrieval:
- SceneSmith with generation is preferred to its retrieval ablation 63.8% of the time for realism [V] (https://arxiv.org/html/2602.09153v2).
- Articulated and simulation-ready objects are still retrieved or procedural (ArtVIP, Infinigen-Articulated) [V].

---

## Q1. What LLM agents achieve at 3D modelling today, with numbers

### 1a. Blender-Python and scene-program agents

| System (year) | Task | Metric | Best reported | Human / reference | Iterations / cost | Where it fails |
|---|---|---|---|---|---|---|
| BlenderGym (CVPR'25) https://arxiv.org/html/2504.01786 | 245 start→goal edits: blend shape, placement, procedural geometry, lighting, material | Photometric loss (PL), N-CLIP, Chamfer | GPT-4o geometry: PL 6.75, N-CLIP 8.56, CD 1.19 (×10⁻²) [V] | Human (10 Blender users, ≤8 min): geometry PL 1.27, N-CLIP 2.43, CD 0.334 [V] | About 8 min per instance (matched to humans) [V] | VLMs are 3–10× worse than average human users on every task. Open models fail to produce runnable code on >75% of geometry/material tasks [V] |
| VIGA (ECCV'26) https://fugtemypt123.github.io/VIGA-website/ | Write–run–render–compare–revise loop with memory | BlenderGym N-CLIP; BlenderBench | +35.3% over one-shot on BlenderGym; GPT-4o best-of-4 geometry N-CLIP 7.36 vs 24.91 one-shot [V]; +124.7% on BlenderBench [V] | — | best-of-1 vs best-of-4 reported [V] | Placement still poor (N-CLIP 17.5) [V] |
| BlenderAlchemy (ECCV'24) https://arxiv.org/html/2404.17672v3 | Material/geometry edit by VLM tree search | Qualitative + VLM eval | 8 hypotheses × 4 iterations (d=4, b=8) [V] | — | Dozens of GPT-4V calls per program [V] | Material realism "plateaus very quickly" [V] |
| LL3M (2025) https://arxiv.org/abs/2508.08228 | Text → Blender code; multi-agent with RAG over Blender documentation | Complex operations, error count | RAG: 5.86 vs 1.20 complex operations; 26% fewer errors [V] | — | About 4 min creation + 6 min auto-refine; 38 s per user edit; 59% of edits need 1 instruction, the rest 3–4 [V] | Spatial edits ("ice cream in the hand") need several follow-ups because the VLM critic misses spatial errors [V] |
| L3GO (NAACL demo'25) https://arxiv.org/abs/2402.09052 | Part-by-part construction in a Blender wrapper | Human recognition accuracy on ShapeNet-13 | 0.584 (human-judged) vs 0.445 for plain GPT-4; real ShapeNet meshes 0.894 [V] | 0.894 | — | Lamps, benches, speakers [V] |
| SceneCraft (ICML'24) https://arxiv.org/html/2403.01248 | Text → scene via relation graph → Blender | Constraint score | 88.9 vs 5.6 (BlenderGPT) [V] | — | Inner-loop VLM refinement | Without the relation graph: 3.2 [V] |
| ShapeCraft (NeurIPS'25) https://papers.nips.cc/paper_files/paper/2025/file/5e2217482fa75556f1970be809acd3f8-Paper-Conference.pdf | Text → structured shape program | IoGT, VQA pass | IoGT 0.471, VQA 0.44 (vs BlenderLLM 0.455/0.43, LLaMA-Mesh 0.346/0.28, CADCodeVerify 0.334) [V] | — | 11.7 min, 21 API calls [V] | "Difficulty producing complex or organic geometry (tails, wings)" [V] |
| 3DCodeBench (Google DeepMind, 2026) https://www.3dcodebench.com/ | 212 Infinigen-derived categories, text/image → Blender code | Exec, SigLIP-2, DINOv3, Chamfer, Uni3D, human Elo | Agent harness: exec 0.99–1.00; best Uni3D 0.564 (Fable 5 · Claude Code), Chamfer 0.061, SigLIP-2 0.816 (GPT-5.5 · Codex) [V] | — | About 4–14K tokens and 55–230 s per instance; $0.06–0.68 [V] | "Disconnected parts and misaligned structures": physical plausibility, not executability, is the bottleneck [V] |
| 3DHarnessBench (2026 preprint) https://arxiv.org/abs/2609.06535 | Reconstruct 100 objects as Blender code under 4 access levels | Uni3D, Chamfer, Betti numbers | Best Uni3D 0.927 with full 3D interaction (abstract) [V] | — | Active-visual mode: 43–431 API calls, 14K–341K output tokens, $3–11 per object [V] | Weak agents get worse with free camera control (−17%) [V] |
| BlenderWorld (2026 preprint) https://arxiv.org/html/2610.23986 | 223 real-reference creation tasks | Rubric + VLM dimension score; "Perfect" | GPT-6-Astra 79.9 score, 42.2% perfect; Opus-5 73.0 / 25.6% [V] | — | 45.6 turns, 79.1K output tokens, 79 tool calls (best) [V] | Fewer than half of tasks fully satisfy the rubric, even for the best agent [V] |
| Frontier3DBench (2026 preprint) https://doi.org/10.48550/arxiv.2611.09017 | 145 tasks: objects / scenes / open worlds | 0–100 | GPT-6.1-sol 66.0 overall, 71.2 on objects [V] | — | $1.01 per task (Sol) vs $21.17 (Opus 5.5) [V] | Image-to-code objects much harder than text-to-code (69.6 vs 82.1) [V] |
| CodeGen-3D (IEEE Access 2026) https://doi.org/10.1109/access.2026.3654948 | 100 Objaverse prompts → Blender | Error rate, CLIP, GPT-4o preference | Iterative agent: 3–4% failures vs 21–92% for single-pass LLMs [V-abstract] | — | — | CLIP does not separate systems that GPT-4o judging does [V-abstract] |
| 3D-PreMise (2024) https://doi.org/10.48550/arxiv.2401.06437 | Parametric sharp-feature shapes | Pass@1 | GPT-4 one-shot 12.3% [V-snippet → R] | — | — | — |
| MeshCoder (NeurIPS'25) https://proceedings.neurips.cc/paper_files/paper/2025/file/0d094d83efa5ea99f86527ac7207e023-Paper-Conference.pdf | Point cloud → part-structured Blender program (41 Infinigen categories) | IoU, CD | IoU 86.75% vs PLAD 67.6%, Shape2Prog 45.0% [V] | — | 1M object–code pairs, about 10M part pairs for training [V] | Trained in-distribution on Infinigen-Indoors. Fork and spoon IoU 59–74% [V] |
| SDFSpace (2026, independent preprint) https://sdfspace.app.nz/assets/paper.pdf | Mesh → SDF; agent edits in GLSL | Reviewer score ≥8 | 8/11 edits accepted; loop mean 7.7 vs 4.7 blind single pass; 91% of the surface untouched [V] | — | 1–8 rounds, 2–116 min per edit [V] | Adding new parts (tusks, crown, second spout) takes 8 rounds [V] |

**Blender MCP usage.** 3DHarnessBench and BlenderWorld are the first systematic MCP studies [V]. Community pilots (for example "Blender Agent Studio", 8 paired runs) are anecdotal [R].

### 1b. CAD-as-code

| System / benchmark | Task | Metric | Best | Notes |
|---|---|---|---|---|
| CADCodeVerify / CADPrompt (ICLR'25) [V] | 200 prompts → CadQuery | IoGT, point-cloud distance, compile | GPT-4 few-shot + CADCodeVerify: IoGT 0.944, PC 0.127, compile 96.5%; geometric-solver feedback PC 0.102 | 2 refinements; no gain beyond [V] |
| CADTestBench (2026) https://arxiv.org/html/2605.07807v1 | CADPrompt + 5,937 executable tests | Pass rate (PR) | Claude-4.6-Sonnet + CADTests + Log: PR 0.625 detailed / 0.810 abstract; ReAct GPT-5.2 0.480; **ReAct + Image 0.485 (images add about 0)** [V] | Executable requirement tests beat images as feedback [V] |
| Text2CAD-Bench (2026) https://arxiv.org/html/2605.18430 | 600 examples, L1–L4 | CD, IR, IoU | GPT-5.2 L1-Geo IoU 0.59, IR 11%. **L3 IR 68–92%**; Claude-4.5-Sonnet best L3 CD 70.1 [V] | Sweep/loft/shell make execution "plummet" [V]. Fine-tuned Text2CAD/CADFusion IoU 0.03–0.08 out of distribution [V] |
| BenchCAD (2026) https://benchmarklist.com/benchmarks/benchcad/ | 17,900 industrial CadQuery programs, image → code | IoU | Frontier zero-shot IoU 0.24–0.28 (Gemini-3.1-pro 0.279, Opus-4.7 0.274); RL-tuned Qwen3-2B 0.75 [V, self-reported leaderboard] | Frontier models replace sweeps/lofts with sketch-extrude [V] |
| CadQueryEval (archived Sept 2026) https://danwahl.net/cadqueryeval/ | 25 tasks | Watertight + bbox + volume pass | 4 models at 100% → saturated [V] | Easy dimensioned parts are solved |
| cadrille (2025/26) https://arxiv.org/html/2505.22914 | Point cloud / images / text → CadQuery | IoU, IR | Point cloud + RL: DeepCAD IoU 90.2, Fusion360 85.0, real scans CC3D 67.9, IR ≤0.2% [V] | CAD-Recode: 87.1/79.1/60.5 [V] |
| CAD-Recode (2024) | Point cloud → CadQuery | IoU | 87.1 DeepCAD; 92.0 with 10 samples [V via cadrille table] | 1M procedurally generated training programs [V] |
| FEA-feedback CAD agent (2026) https://arxiv.org/html/2605.17448v2 | Engineering requirements | Mean requirement pass | 60.5% after compounding feedback, 68 min per item [V] | Jumps occur when feedback gains margins and selectors [V] |

**Lesson.** CAD-style programs are solved for simple dimensioned parts. They degrade on advanced features (sweep, loft, shell) and on images. Specialised models trained on 1M synthetic programs, then RL with a geometric reward, beat frontier LLMs by 2–3× in IoU in-domain (BenchCAD, cadrille) [V].

### 1c. Shape programs and procedural generators

- **ShapeLib** (TOG 2026), compared with ShapeCoder [V] (https://dl.acm.org/doi/full/10.1145/3840293):
  - Fewer function calls per shape (9.6 vs 13.5).
  - Semantic F1 36 vs 27.
  - Voxel IoU 50.0 vs 32.3.
  - GPT-4o writing a shape program from an **image** reaches IoU 18.2, from **primitives** 38.4, and a recognition network over the ShapeLib library 62.2.
- **Infinigen.** The creature genome is a tree of parts. Edges carry an attachment coordinate (u, v, r) on the parent surface or skeleton plus a relative rotation. Parts are NURBS built from a skeleton curve plus profile cross-sections, with IK targets [V] (https://arxiv.org/html/2306.09310v2).
- **Infinigen-Articulated:** 18 articulated categories. Joint nodes are built into geometry nodes. Policies trained on these assets beat PartNet-Mobility 18/30 vs 3/30 on a real door [V] (https://arxiv.org/html/2505.10755v3).
- **Infinite Mobility:** procedural articulated objects comparable to human-annotated data [V-abstract].
- **3D-GPT:** an LLM fills Infinigen parameters; qualitative only [V-abstract].
- **PLAD / ShapeAssembly / ShapeCoder:** older visual program induction, used as baselines above. PLAD IoU 67.6 on MeshCoder's set [V].

### 1d. Vector-graphics analogue (code-as-vector lesson)

- **Chat2SVG** (CVPR'25) [V]:
  - The LLM writes a primitive template with semantic IDs.
  - Two VLM visual-rectification rounds "are typically sufficient".
  - A diffusion-guided latent and point optimisation then adds detail.
  - Image FID 33.3 vs 47.2 without the template. Path FID 36.1 without optimisation (more regular paths but less detail).
- **Constrained iterative SVG refinement** (2026) https://arxiv.org/html/2608.28678: for 9B–27B models, iterative refinement "has an inconsistent effect on visual quality, and often lowers compilation rates". Small models "struggle to link visual inconsistencies to the underlying SVG code" [V]. A structured action space (Add/Update/Remove with parameters) scored best on CLIP (0.790) [V].
- **TikZ customisation** (2026) https://arxiv.org/abs/2606.15693: imperfect verifiers still help weak generators (+11–20 perfect results out of 100). For strong generators feedback adds +2–5, and coarse feedback hurts. Precise scoring with early stopping gave the best result (85/100) [V].
- **SVGenius:** all 22 models degrade systematically with complexity [V-abstract].

**Failure modes across Q1** (all [V] in the cited sources):
- Proportions and spatial placement (BlenderGym placement; LL3M "hand" edits).
- Attachment: disconnected or floating parts (3DCodeBench; the SDF dragon with "floating legs").
- Advanced topology operations (Text2CAD-Bench L3).
- Organic shapes such as tails and wings (ShapeCraft).
- Fine detail (BenchCAD).

---

## Q2. Which representation should the agent author?

### 2a. Evidence by representation

| Representation | LLM accuracy evidence | Token cost per asset | Editability / locality of errors |
|---|---|---|---|
| Raw vertices/faces (LLaMA-Mesh, MeshXL) | Fine-tuned 8B only; ≤500 faces; lowest IoGT (0.346) in ShapeCraft's comparison [V] | 64 vertices + 96 faces = 1,280 tokens quantised (4,607 unquantised); 8k max [V] | Non-local: one vertex error breaks topology. Requires fine-tuning; zero-shot output is "simple and not immediately usable" [V] |
| Blender Python (bmesh, modifiers, nodes) | Agents about 100% executable; Uni3D about 0.52–0.56 (3DCodeBench) [V] | About 2–20K output tokens per object single-shot [V] | Local edits via code diffs. LL3M: 38 s per edit vs 10 min regenerate [V]. 3D-CoS (2026): code edits beat point-cloud editing on locality [V-abstract] |
| Sketch-extrude CAD (CadQuery) | Good for simple prismatic parts; IR 68–92% on sweep/loft/shell tiers [V] | Hundreds to a few thousand tokens [R] | Highly local, dimension-exact. Poor for organic shapes |
| CSG / primitive soups | L3GO, ShapeCraft; frontier LLMs default to primitives without RAG (LL3M) [V] | Low | Local. Coarse. Fails at blends and organic shapes |
| SDF expressions (smooth union, capsules, ellipsoids) | No benchmark. Anecdotal: GPT-4o dragon valid first try but "crude: floating legs"; small 7–8B models fail [V] (https://masoudjafaripour.github.io/Vibe_CADing/). SDFSpace: frontier agents edit SDF with 8/11 acceptance [V] | Dragon about 1.8 KB GLSL [V] | Blends are trivial; edits are local "by construction" (91% of the surface untouched) [V] |
| Part graph + templates (ShapeLib/Infinigen style) | Best LLM editability: 73–75% preference [V]. Infinigen creatures prove the organic case procedurally [V] | Compact: ShapeLib program DOF about 48 per shape [V] | Errors localised to one part; semantic slider names |
| Latent tokens (TRELLIS SLat, VecSet) | Not LLM-authored. Edited via latent methods (VoxHammer, Nano3D): about 1–7 min on GPU [V] | n/a | Unreadable to the agent; usable as a black-box "detail" or "edit" tool |

### 2b. What organic shapes need that CAD programs lack

- **A skeleton-plus-profile (generalised cylinder / loft) primitive with smooth blending at joins.**
  - Infinigen creatures: a skeleton line of N polar offsets plus N profile shapes of M points, lofted as NURBS. Randomising in that factored space gives plausible variation, while noise on control points gives "lumpy, unrealistic creatures" [V].
  - MeshCoder's library has the same pair under other names: "Translation" (a sweep along a trajectory) and "Bridge Loop" (a loft) [V].
- **Smooth implicit blending** (SDF smooth-min) for joins such as neck–torso and limb–body. This is the main gap of CSG/CAD (fillets are hard) [V Vibe-CADing comparison table].
- **Attachment on a surface parameter** rather than a world coordinate. Infinigen's (u, v, r) edge attachment [V] is the object-level analogue of Holodeck's relational constraints.
- **Cloth, plants and hair are generated procedurally or by simulation, not authored.** Infinigen grows plants and hair with node graphs, and models skin folds with cloth simulation [V]. For us this means hand cloth to the physics engine and use L-system or space-colonisation generators for plants [R].
- **B-rep vs subdivision vs SDF.** B-rep is for dimensioned hard surface. SDF or subdivision is for organic forms. Displacement or sculpt layers add detail after structure. No study compares LLM authoring of subdivision cages directly; this is unverified.

### 2c. Constraint part graph + solver vs absolute coordinates

The evidence is strong at scene level:

| Study | Absolute coordinates | Relations + solver |
|---|---|---|
| Holodeck MRR [V] | 0.364 (≈ random 0.369) | 0.706 |
| LayoutVLM [V] | w/o constraints: in-boundary 14.1, PSA 6.7 | 94.9 / 58.8 |
| R3L (2026) [V] | LayoutGPT CR 4.3%, OR 8.1% | 0.0% / 0.0%, plus higher semantic scores |
| SceneCraft [V] | w/o relation graph: constraint score 3.2 | 88.9 |
| Open-Universe scene synthesis [V-abstract] | "GPT4 often creates overlapping objects and objects that are floating" | Declarative relations |

Caveat [V]: pure relations lose semantics. Holodeck's DFS solver scores lowest on semantic metrics in later comparisons (R3L instruction-following 3.0 vs 9.1). LayoutVLM found that **numeric initial poses plus differentiable relations** beat either alone: without numeric initialisation, PSA falls from 58.8 to 41.0. **Design rule: the agent supplies rough numbers and relations, and the solver reconciles them.**

---

## Q3. What should the agent see?

### 3a. Feedback modalities — measured effects

| Feedback | Effect | Source |
|---|---|---|
| Numeric geometric diff (13 categories: dimensions, faces, volume…) | Best: PC distance 0.102 vs 0.132 (VLM QA) vs 0.150 (render) for GPT-4 zero-shot | CADCodeVerify [V] |
| Executable requirement tests with logs | PR 0.625 vs 0.485 for ReAct + image | CADTests [V] |
| Render image added to a ReAct loop | 0.480 → 0.485 PR (≈0) | CADTests [V] |
| VLM-generated yes/no checklist on 4 views (0/90/180/270°) | Beats a raw image (3D-Premise) by >7% PC distance | CADCodeVerify [V] |
| 1 view → 4 fixed views | Lower Chamfer, higher Uni3D for all 7 agents | 3DHarnessBench [V] |
| Free camera (active visual) | +16% Uni3D strong agents, −17% weak; gap traced to the observation interface | 3DHarnessBench [V] |
| Geometric queries (bbox, dimensions, part statistics) | Strongest geometry for every agent | 3DHarnessBench [V] |
| Set-of-marks style visual marks (asset labels, coordinate grid) | PSA 58.8 → 43.0 without any visual mark | LayoutVLM [V] |
| Annotated before/after sheet to a separate reviewer | Mean 4.7 → 7.7 | SDFSpace [V] |
| FEA report: typed pass/fail → margins + offending selector | Second large jump in requirement pass | FEA CAD agent [V] |
| Rich 21-view image judge | GPT-5.x improves (Box-IoU about +0.09); Opus-4.7 mixed | FEA CAD agent [V] |
| Observe-scene tool in a scene agent | Ablating it loses 61.5% of realism comparisons | SceneSmith [V] |

### 3b. VLM spatial-judgement weaknesses (numbers)

| Benchmark | Best model | Human |
|---|---|---|
| MMSI-Bench (ICLR'26), multi-image spatial | GPT-5 41.9%; "Measurement" 60.9% [V] | 97.2% [V] |
| All-Angles Bench, multi-view | Best about 58–61%; camera pose 16.7–38.9% [V] | 82.0%; camera pose 88.9% [V] |
| ViewSpatial-Bench | GPT-4o 35.0% (random 26.3%) [V] | — |
| SEERBench (ECCV'26) | Gemini-3-Pro 44.7% [V-snippet → R] | 91.5% |
| CityCube (2026) | ≤54.1% [V-abstract] | about 88% |

Implication: never ask the VLM "is the leg 0.4 m from the corner?". Measure it and return the number.

### 3c. Rounds before plateau

- CAD: 2 rounds (CADCodeVerify) [V]. 1 round, with a 2nd round raising compile failures (Seek-CAD) [V].
- SVG: 2 rounds (Chat2SVG) [V]. For small models, extra rounds hurt [V].
- Material: fast plateau (BlenderAlchemy) [V].
- Iterations keep paying when: (i) feedback becomes more specific (FEA, compounding to 60.5% over many attempts) [V]; (ii) the verifier gets more compute (BlenderGym: at large budgets, raise the share spent on verification) [V]; (iii) best-of-N with a good selector (VIGA best-of-4 roughly doubles the improvement of best-of-1) [V].

### 3d. Agents failing to act on their own renders

- LL3M's critic misses spatial errors [V].
- Small VLMs cannot map visual errors to code [V].
- On All-Angles, many open models score below random on camera pose [V].
- Weak agents degrade with free viewing [V].
- **Visual diff between iterations.** SDFSpace's annotated before/after sheet [V] and VIGA's render history in memory [V] are the closest published tools. I found no controlled ablation of a pixel-diff overlay; this is unverified.

---

## Q4. Automatic critics and scores (the "vectors")

### 4a. Human alignment of evaluators

| Evaluator | Alignment with humans | Source |
|---|---|---|
| CLIP score (multi-view average) | Pairwise 0.661 (text-to-3D), 0.531 (image-to-3D); Kendall τ 0.635 / 0.210 | 3DGen-Bench [V] |
| HPSv2.1 / PickScore / Aesthetic | Pairwise 0.505 / 0.645 / 0.535 | 3DGen-Bench [V] |
| OpenShape (3D encoder) | 0.501 (chance) | 3DGen-Bench [V] |
| GPTEval3D (GPT-4V Elo) | Pairwise 0.677; τ 0.622 (3DGen-Bench). Own paper: τ 0.710, pairwise 0.789 | [V] both |
| 3DGen-Score (CLIP fine-tuned on arena votes) | Pairwise 0.725 / 0.767; τ 0.711 / 0.856 | [V] |
| ImageReward on renders | SRCC 0.623 overall (MATE-3D) | [V] |
| DINOv2 + fine-tuning | SRCC 0.728 overall, 0.739 geometry | MATE-3D [V] |
| HyperScore (MATE-3D) | SRCC 0.792 overall | [V] (https://arxiv.org/html/2412.11170v2) |
| Eval3D geometric consistency (rendered normals vs normals from Depth-Anything) | 83.0% agreement vs GPT-4V 46.9%, CLIP 43.6% | [V] (CVPR'25) |
| Eval3D text-3D alignment (VQA across views) | 88.7% vs GPT-4V 72.8% | [V] |
| DreamSim (image–image) | 96.2% 2AFC on NIGHTS (ensemble); single-branch 93.6–95.9%, about 3× faster | [V] (https://github.com/ssundaram21/dreamsim) |
| Uni3D / SigLIP-2 / DINOv3 vs 3DCodeArena Elo | Used as automated metrics; per-metric correlation plotted on site, not tabulated | 3DCodeBench [V] |

Takeaways:
- **Text-only aesthetic or preference scorers are near chance on 3D.**
- Reference-based perceptual distances (DreamSim, DINO) are reliable when a target image exists.
- Geometry-specific consistency checks such as Eval3D's normal test are the most human-aligned geometry signal found.

### 4b. Geometric and physical checks (deterministic, CPU)

- Manifoldness, self-intersection, connected components (β₀), genus/holes (β₁) and enclosed voids (β₂).
  - 3DHarnessBench already scores Betti-number error [V].
  - CadQueryEval uses watertight, single-component, bounding box ±1 mm and volume ±2% as pass/fail gates [V].
- Thin walls, floating parts and overhangs. The Vibe-CADing engine caught a floating chain link and a lattice in 19 loose pieces that "renders hide" [V].
- Stability under gravity and penetration depth: SceneSmith uses Drake for COL and STB [V]. Our physics engine covers this natively.

### 4c. Proportion and dimension priors

| Dataset | Content | Size |
|---|---|---|
| PhysXNet (NeurIPS'25) | Absolute dimensions (cm), part materials, density, kinematics, part descriptions | 26K objects (from PartNet), about 5 parts each; PhysXNet-XL 6M procedural [V] (https://proceedings.neurips.cc/paper_files/paper/2025/file/86beeac1799c083e4597d4aa17385a25-Paper-Conference.pdf) |
| PhysDB (PhysForge, 2026) | Real-world scale, part materials, mass, joints | 150K Objaverse objects [V] (https://arxiv.org/html/2605.05163) |
| ABO | Physical dimensions + object-level material | 7.9K [V via PhysXNet table] |
| PartNet / PartNet-Mobility | Part hierarchy (no dimensions); kinematics | 26K / 2.7K [V via PhysXNet table] |
| OmniObject3D | Real scans | 6K [V via table]; real-world scale [R] |
| Semantically-enriched ShapeNet (2015) | Sizes, support, attachment surfaces, weight | [V-abstract] |
| Objaverse++ | Quality tags (low/medium/high/superior), scene/transparency flags | 790K tagged from 10K human labels [V] |

**Proposal [R/inference]:** build per-category priors on part-bbox ratios and absolute dimensions from PhysXNet + PartNet hierarchies + ABO. The critic returns z-scores and percentiles, for example "seat height 0.62 m = 97th percentile for chairs".

### 4d. CPU cost per evaluation

| Model | Params | CPU latency per 224² image | Source |
|---|---|---|---|
| DINOv2 ViT-S/14 | 21M | 44 ms (ONNX Runtime CPU, unspecified host); 255 ms (GGUF f16, 12 threads, GitHub runner); 80–110 ms (ONNX, i7) | [V] spatialhub page; dinov2.cpp benchmark; VisualSentry page |
| DINOv2 ViT-B/14 | 86M | 142 ms (ONNX CPU) | [V] spatialhub |
| DINOv2 ViT-L/14 | 300M | 512 ms | [V] spatialhub |
| CLIP ViT-B/16+ | about 150M | about 25 ms per batch (ONNX CPU) | [V] VisualSentry |
| DreamSim single-branch (ViT-B) | about 86M | ≈ ViT-B cost; ensemble about 3× | [V] README (relative); absolute [R] |
| Uni3D / OpenShape | Uni3D up to about 1B; OpenShape PointBERT about 30–70M | Not measured on CPU | [R] |
| VLM judge (API) | — | Seconds; $ per call | [R] |

**Budget:** a 6-view sheet with DINOv2-S or CLIP-B is about 0.15–1.5 s on CPU depending on runtime. Use 4 views at 224² with ONNX/INT8 to stay under 1 s [inference from V numbers].

---

## Q5. Optimisation on the agent's behalf

| Method | Setting | Gain | Cost | Source |
|---|---|---|---|---|
| Chat2SVG latent + point optimisation | LLM template → diffusion-guided target → differentiable raster | FID 33.3 vs 47.2 without template | 500 + 500 iterations per stage; GPU | [V] |
| VLMaterial MCMC post-optimisation | VLM-written Blender material program; gradient-free, 200 iterations, p_acc 0.05 | Style loss 0.019 → 0.015 (Blender set) | 200 renders | [V] |
| MultiMat + DiffMat | Differentiable material graph | +6–8% perceptual; only +1% when the initial program is far | GPU | [V] |
| CMA-ES + CLIP loss (black-box procedural shader fitting, 2026) | Renderer in the loop, scalar loss | Prompt-conditioned cue loss refines residual cues | CPU renders | [V-abstract] (https://diglib.eg.org/server/api/core/bitstreams/724cca65-d86d-4f9a-9023-c7043cbdb241/content) |
| PyTorchGeoNodes | Blender geometry nodes transpiled to PyTorch; genetic algorithm for discrete + gradient for continuous | Accurate ScanNet reconstruction with semantic parameters | GPU | [V-abstract] (CVPR'25) |
| "Design for Descent" (SIGGRAPH Asia'25) | What makes a shape grammar gradient-friendly | — | — | [V-abstract] |
| LayoutVLM | Differentiable spatial-relation losses | PSA 58.8 vs 6.7 without | Seconds | [V] |
| SuperDec | Point cloud → about 5.8 superquadrics, L2 0.047 | 6× lower L2 than learned baselines, 20× vs optimisation-only | 0.13 s per scene forward (RTX 4090) | [V] |
| Marching-Primitives | SDF → superquadrics | IoU 0.870 ShapeNet | 163 s per shape | [V] IoU; runtime [R, sota2] |
| PrimitiveAnything | Mesh → human-like assembly of cuboids, cylinders and ellipsoids (avg 30.9 primitives) | Voxel IoU 0.484 vs MP 0.201 | Transformer, GPU | [V] |
| MeshCoder | Point cloud → part-structured Blender code | IoU 86.75% | GPU, LLM | [V] |
| cadrille / CAD-Recode | Point cloud or images → CadQuery | IoU 85–92 | GPU VLM 1–2B | [V] |
| APAP | Handle deformation + SDS plausibility prior | More plausible than ARAP (qualitative + benchmark) | GPU, LoRA fine-tune per mesh | [V] |
| Score distillation as a critic | SDS from 2D diffusion for coarse-to-fine | — | Minutes–hours per asset, GPU | [R] |

**CPU vs GPU.**
- Gradient-free search (CMA-ES, MCMC) needs about 50–500 forward evaluations. With a fast CPU rasteriser or our ID/depth/normal passes at 128–256², plus a deterministic geometric loss, this is seconds to minutes on CPU [inference].
- Differentiable rasterisers: nvdiffrast is GPU-only; Mitsuba 3 / Dr.Jit has an LLVM CPU backend [R]. Analytic SDF gradients are cheap on CPU [R].
- Learned conversion models (SuperDec, PrimitiveAnything, PartField) are GPU-first [V for the GPU timings].

**Reparameterising for meaningful sliders.**
- ShapeLib functions expose semantically named parameters such as "runner height" and "top stretcher presence" [V].
- Infinigen's factored skeleton + profile parameterisation [V].
- ParSEL converts a structured shape into an edit-specific procedural model [V, mentioned in ShapeLib related work].

---

## Q6. Semantic handles for editing

| Method | What it gives | Robustness / speed | Source |
|---|---|---|---|
| Named parameters in a template library | Sliders an LLM edits reliably | 73–75% preference vs non-semantic library | ShapeLib [V] |
| ShapeLib program → cuboid-cage deformation of a detailed mesh | Edit the abstraction; detail follows by inverse-distance cuboid weights | Lightweight, qualitative | ShapeLib [V] |
| PartField | Class-agnostic part feature field | mIoU 79.2 on PartObjaverse-Tiny vs SAMPart3D 53.5; about 10 s per shape (<1 s feature field + clustering) | [V] (https://arxiv.org/html/2504.11451) |
| PartSAM | Promptable 3D part segmentation | Auto mIoU 69.5 / 72.4; 1 click IoU 56.1; about 12 s per shape (H20 GPU), 118M params | [V] (https://arxiv.org/html/2509.21965v3) |
| Find3D / PartSLIP (text-queried parts) | Open-vocabulary part naming | mIoU 21–32: weak | PartField table [V] |
| KeypointDeformer | Unsupervised keypoints → cage deformation | Category-specific training | [V] |
| Neural cages | Detail-preserving cage deformation | Category-trained | [V-abstract] |
| APAP | Plausibility-aware handle drag | GPU, per-mesh LoRA | [V] |
| Latent local editing (VoxHammer, Nano3D, 3DEditFormer, UMAS3D on TRELLIS) | Text/image-guided local edits that preserve unedited regions | VoxHammer masked PSNR 41.7, 133 s (A100); Nano3D 143 s; VS3D 57 s (RTX 4090); UMAS3D (2026) Pres-PSNR 24.9, 57% human preference | [V] |
| SDF edit layer (domain warp + distance edit + colour), written by the agent | Code-level local edits on any mesh-as-SDF | 8/11 accepted; 91% surface untouched | SDFSpace [V] |
| Product segment-and-edit (Tripo / Meshy / Rodin part tools) | Segment then regenerate a part | Not independently benchmarked | [R] |

**Robust enough to build on now:**
1. Named template parameters (our own code).
2. PartField/PartSAM-class segmentation for imported or generated meshes: about 10 s on GPU, with good class-agnostic mIoU but weak naming.
3. Cage or box-driven deformation from part edits.
4. The SDF edit layer for organic add-ons.

Latent editors are good (VoxHammer masked PSNR about 42 dB) but GPU-bound at 1–7 minutes, so they belong behind an asynchronous tool.

---

## Q7. Retrieval instead of generation

| Library | Size / annotations | Source |
|---|---|---|
| Objaverse 1.0 | about 800K objects (818K per PhysXNet table) | [V] |
| Objaverse++ | 790K with quality tags; trained on 10K human labels; about 1/5 of Objaverse are noisy scans; the high-quality 50K subset trains better than a random 100K | [V] (ICCVW'25) |
| Objaverse-XL | about 10M objects | [R] |
| Cap3D captions | Used by LLaMA-Mesh, CodeGen-3D | [V usage]; count [R] |
| ObjectTHOR (Holodeck subset) | About 50K annotated; retrieval score = 100·CLIP + 1·SBERT − 10·size difference | [V] (Holodeck) |
| ABO 7.9K; OmniObject3D 6K; PartNet-Mobility 2.7K; GSO about 1K scans; 3D-FUTURE about 10K furniture | — | [V table] / [R] for GSO, 3D-FUTURE |
| Infinigen / Infinigen-Articulated / 3DCodeData | Procedural; 12,720 code instances across 212 categories | [V] |
| ArtVIP | Articulated sim-ready library used by SceneSmith | [V] |

**Retrieve vs generate (2026 evidence):**
- SceneSmith with text→image→SAM3D generation for static objects beats its own "NotGenerated" retrieval ablation: 63.8% realism, 67.0% faithfulness win rate [V]. Articulated objects are still **retrieved**, because "text-to-3D approaches do not yet reliably produce articulated structure and kinematics" [V].
- Holodeck 2.0 switched from Objaverse retrieval to Hunyuan3D 2.1 generation for better description match [V]. Scenethesis (ICLR'26) chose retrieval for edit-ready manifold meshes, UVs and PBR [V].
- **Physical usability:** ScIntBench (2026): even the best scene system completes only 36.92% of prescribed interactions, and 7 of 12 systems support none [V-abstract].

**Conclusion.**
- Retrieval wins for articulated and simulation-critical assets, and where clean topology and UVs matter.
- Generation wins for prompt match on static props.
- Either way, assets need scaling to target dimensions plus validation; SceneSmith's asset-validation ablation loses 63.0% of comparisons [V].

---

## A proposed modelling loop for an agent-first engine

Design stance, carried over from physics and motion: **the agent chooses structure and intent in words, the engine sets numbers, enforces rules and returns itemised numeric findings with fix hints.** Each element below has a confidence level.

### 1. Representation ladder (what the agent writes) — confidence: high for L1–L2, medium for L3, medium-low for L4

| Level | Agent writes | Engine does | Evidence |
|---|---|---|---|
| **L0 Spec** | Category, purpose, target size ("dining chair, seat height ~standard"), symmetry, style words | Fills dimensions from priors (PhysXNet/ABO percentiles); returns the chosen numbers | Priors exist [V]; VLM measurement weak [V] |
| **L1 Part graph** | Named parts + relations: `seat on legs[0..3]`, `legs at seat.corners inset 0.03`, `backrest attached seat.rear angle≈100°`, `mirror x`, `arm attaches torso.shoulder (u=0.9, v=0.25)` | Solver sets poses and sizes; reports residuals and violations; guarantees contact or no-gap and single component | Relations + solver ≫ absolute coordinates [V]; numeric initialisation still helps [V]; Infinigen (u, v, r) attachment [V] |
| **L2 Part geometry** | Per part, one of: (a) template call with named params (`table_leg(style=tapered, taper=0.7)`); (b) hard surface: sketch-extrude / CSG / bevel; (c) organic: `limb(skeleton=curve, profiles=[…], blend=0.08)` = loft along skeleton + SDF smooth-union at joins | Builds B-rep, SDF or mesh; meshes; enforces watertight and manifold | ShapeLib editability [V]; MeshCoder sweep/loft vocabulary [V]; Infinigen skeleton + profile [V]; SDF blends [V-anecdotal] |
| **L3 Detail & deform** | Named deformers (bend, twist, taper, cage handle), displacement layers ("wood grain, 1 mm"), SDF edit layers for add-ons (horn, crown) | Applies; checks locality (fraction of surface changed) | SDFSpace locality 91% [V] |
| **L4 Surface/mesh** | Remesh target, UV policy, LOD | Remesh, unwrap, bake | Engineering [R] |

Rules:
- The agent never writes raw vertices.
- Numbers it writes are **hints with tolerances**, which the engine may override and report back.
- Keep the library small and semantic. LLM-only libraries without exemplars lose recall (ShapeLib LLM-Only F1 18 vs 36) [V], so seed templates from real exemplars, for example PartNet categories.

### 2. The "look" tool — confidence: high for numbers-first, medium for the image layout

Each call returns **JSON findings first, images second**:

- **Measurements:**
  - Overall bounding box in metres.
  - Per-part bounding box and key ratios, with prior percentile and z-score ("leg length 0.31 m, p3 for dining chairs → fix: raise to 0.42–0.46").
  - Contact and gap table between attached parts.
  - Symmetry error per mirror pair.
  - Constraint residuals.
  - Centre of mass vs support polygon, stability under gravity (our physics engine).
- **Validity:** manifold, self-intersections, components β₀ (with names of floating parts), β₁/β₂, thin walls below threshold, normals flipped.
- **Reference comparison** (if a reference image or sketch exists), per view: silhouette IoU, DreamSim or DINO distance, and the worst-matching part (via the ID pass).
- **Diff vs previous iteration:** parts changed, Δ of each measurement, plus an IoU-of-silhouette delta. This is cheap and makes regressions explicit. A visual diff is untested in the literature but cheap to provide.
- **Images:** one composite sheet, not many images.
  - 4 orthographic views (front, side, top, back) plus one 3/4 view at 256–384 px tiles, rendered with the fast proof renderer.
  - Overlays: ID-pass colouring with part-name labels (set-of-marks style; LayoutVLM marks are worth 15.8 PSA points [V]), dimension call-outs on key measurements, and a normal-shaded or matcap pass to expose geometry.
  - Optional: cross-section at a named plane, wireframe for topology, before/after side-by-side (SDFSpace-style [V]).
- **Active camera:** for strong models only. Expose free camera as an explicit tool, but default to the fixed sheet, because weak agents regress with free viewing [V].

### 3. Critic stack — confidence: high for tiers 0–1, medium for 2, medium-low for thresholds

| Tier | Checks | When | CPU budget | Thresholds (starting points; tune) |
|---|---|---|---|---|
| T0 Validity (deterministic) | Watertight, manifold, single component per part graph, self-intersection, thin wall, constraint residual | Every build | <100 ms typical [R] | Hard fail; itemised fix hints |
| T1 Priors | Dimension and ratio z-scores vs category priors; symmetry; stability; mass plausibility | Every build | <10 ms | Warn at \|z\|>2, fail at \|z\|>3 unless the agent declares "stylised" |
| T2 Perceptual (reference-based) | DreamSim single-branch or DINOv2-S on 4 views vs reference images; silhouette IoU from ID pass | Every build if a reference exists | About 0.2–1 s (4 × 224², ONNX) [V-derived] | Accept when distance improves; report per-view and worst part |
| T2b Text alignment (weak) | SigLIP/CLIP render–text similarity | Every build | About 0.1 s | Use only as a regression alarm (agreement 0.66) [V] |
| T3 Judge (gate) | VLM checklist QA across views (CADCodeVerify/Eval3D-style: LLM writes yes/no questions from the prompt, VLM answers per view); Eval3D normal-consistency if textured; optional 3DGen-Score-like model | At "accept" and every Nth iteration | Seconds; API or GPU | Accept if all checklist items "yes" on ≥2 views and T0–T1 pass |

The critic never collapses to one scalar for the agent. It returns the itemised table. Scalars are used only inside engine-side optimisation.

### 4. Optimisation the engine runs itself — confidence: medium-high

- **Constraint solve** (always): place and size parts to satisfy relations plus priors. Use LM or least squares for continuous variables and small combinatorial search for discrete choices (which corner, which side).
- **Parameter fit to a reference** (when a reference image or mesh exists): CMA-ES or Nelder–Mead over the continuous template and skeleton parameters (typically 10–60 DOF; ShapeLib programs about 48 DOF [V]).
  - Loss: silhouette IoU on ID passes + DINO/DreamSim distance + constraint residual + prior penalty.
  - Budget: 100–400 evaluations at 128–192 px, 4 views, CPU. Use differentiable SDF/AOV gradients where available. Report before/after per parameter.
  - Stop and hand back to the agent when the loss plateaus but a structural mismatch remains (worst part identified). This mirrors the MultiMat finding that optimisation helps only near the right structure [V].
- **Mesh → program conversion** (for generated, scanned or retrieved meshes): PartField/PartSAM segmentation → per-part primitive or superquadric fit (SuperDec-class, about 6 primitives per object [V]) → snap to template library (MeshCoder/ShapeLib-style recognition) → residual detail kept as displacement or SDF-brick layer (SDFSpace round-trip at 0.033% of the diagonal at p95 [V]). GPU recommended; CPU fallback is optimisation-based fitting (slower; Marching-Primitives about minutes [R]).
- **Best-of-N with verifier scaling:** for ambiguous structure, let the agent propose 2–4 part graphs. The engine optimises each and the critic ranks them. BlenderGym and VIGA show selection compute pays at higher budgets [V].

### 5. Editing handles — confidence: high (params, part names), medium (segmentation for imported assets), medium-low (latent edits)

- Named parameters and part paths (`chair.backrest.angle`, `dragon.wing_L.span`), plus feature selectors (`edges(of=seat, convex, >80°)`).
- Relation edits ("move armrest to attach at seat.side_mid").
- Cage or keypoint handles auto-built from the part graph (part boxes as cage, ShapeLib-style [V]). The engine applies them with ARAP/biharmonic smoothing [R].
- For imported meshes: PartField/PartSAM segmentation → agent names parts → handles as above.
- SDF edit layer for organic additions.
- Latent local editor (VoxHammer / Nano3D / TRELLIS-family) as an asynchronous tool for texture-rich or organic regions the program cannot express. 1–7 min on GPU [V].

### 6. Where a generative latent model plugs in — confidence: medium

1. **Reference generator:** text → image(s) (or multi-view) used as the T2 critic target and optimisation target. SceneSmith and Holodeck 2.0 use this pattern [V].
2. **Organic or hero-asset base:** image → 3D (sibling report) → mesh-to-program conversion (§4) → the agent edits parts and parameters; residual detail kept as displacement.
3. **Detail pass:** latent refine or local editing on L3 regions.
4. **Not as the authoring medium.** The agent cannot read latents, and edits must be explained back as part-level findings.

### 7. Rationale summary

- Relations over coordinates (Q2c).
- Numbers over pictures and VLM spatial weakness (Q3).
- Fast plateau of self-critique (Q3c).
- Optimiser-after-LLM gains (Q5).
- Critic alignment ceilings (Q4).
- Editability of semantic libraries (ShapeLib).
- Organic needs: skeleton, profile and blend (Infinigen, MeshCoder).

---

## Markers to beat

| Benchmark | What to run | Number to beat | Source |
|---|---|---|---|
| BlenderGym (geometry, placement, blend shape) | Our agent writing Blender edits via the bridge | VIGA best-of-4 (GPT-4o) N-CLIP: geometry 7.36, placement 17.48, blend shape 13.08. Human: geometry N-CLIP 2.43, CD 0.334; placement N-CLIP 13.34 | [V] |
| 3DCodeBench (212 categories, text/image → code) | Our engine language as target via an exporter, or the Blender bridge | Agent: Uni3D 0.564, Chamfer 0.061, DINOv3 0.557, SigLIP-2 0.816; exec 1.00; about 5–6K tokens, $0.3–0.7 per instance | [V] |
| 3DHarnessBench (100 objects, 4 access levels) | Our "look + measure" tool vs their Full 3D Interaction | Uni3D 0.927 (best, full interaction); cost $2–11 per object, 14K–380K output tokens | [V] |
| BlenderWorld (223 tasks) | End-to-end creation | Score 79.9, Perfect 42.2%; 45.6 turns, 79K output tokens, 79 tool calls | [V] |
| Frontier3DBench objects level | Text2Code / Img2Code | 82.1 / 69.6 (Sol); overall 66.0 at $1.01 per task | [V] |
| CADPrompt / CADTestBench | Hard-surface via our CSG/sketch-extrude | PR 0.625 (detailed) / 0.810 (abstract) | [V] |
| Text2CAD-Bench L1–L3 | Same | L1 IoU 0.59, CD 44.3; L3 IR ≤68%, CD ≤70.1 | [V] |
| BenchCAD image→code | Same | Frontier zero-shot IoU 0.279; RL specialist 0.75 | [V, self-reported] |
| cadrille / CAD-Recode | Our mesh→program converter (CAD subset) | DeepCAD IoU 90.2, Fusion360 85.0, CC3D 67.9; IR ≤0.2% | [V] |
| MeshCoder test set (41 categories) | Mesh→part-program converter | IoU 86.75%, CD 0.06×10⁻² | [V] |
| ShapeLib LLM-edit study | Template-library editability | ≥73% intent / ≥75% plausibility preference | [V] |
| SDFSpace edit set (11 requests) | Organic edits | 8/11 accepted, mean 7.7; median 91% surface untouched | [V, preprint] |
| L3GO ShapeNet-13 recognisability | Human-recognised category from 10 views | 0.584 (L3GO) → ceiling 0.894 (real meshes) | [V] |
| 3DGen-Arena / 3DCodeArena Elo | Human preference | Top Elo 1167 (GPT-5.5 single-shot, 3DCodeArena) | [V] |
| Iterations/tokens per accepted asset (internal KPI) | Accepted = passes T0–T1 + checklist | LL3M about 10 min per asset + 38 s per edit; 59% one-shot edits; BlenderWorld about 79K output tokens per task | [V] |

---

## Open questions / unverified

1. **Object-level part-graph + solver vs absolute coordinates.** All strong ablations are on scene layout. A clean object-level ablation, for example on PartNet chairs, is missing. We should run it ourselves. Unverified.
2. **SDF / skeleton-loft authoring by LLMs for organic shapes.** Only anecdotal evidence (Vibe-CADing) and one non-peer-reviewed editing study (SDFSpace). There is no benchmark for creatures, characters or plants authored as code. 3DCodeBench includes some creature categories (for example a chameleon example) but no per-category breakdown was read.
3. **Visual diff overlays between iterations:** no controlled study found.
4. **Exact CPU timings on our hardware:** third-party numbers vary 5× (44–255 ms for DINOv2-S). Re-measure. DreamSim and Uni3D CPU latencies are [R].
5. **Thresholds** in the critic stack are design proposals, not validated values.
6. **2026 leaderboards** (3DCodeBench, BlenderWorld, Frontier3DBench, 3DHarnessBench, BenchCAD) are preprints or self-reported, and model naming differs across sources. Metric scales (for example the first 3DHarnessBench table) were not fully decoded. Only abstract-level claims and cost tables are used.
7. **Product segment-and-edit tools** (Tripo, Meshy, Rodin) have no independent benchmark found. [R]
8. **Score distillation as a refinement critic** in an agent loop: cost and benefit unmeasured for program-based shapes. [R]
9. **Mitsuba 3 CPU (LLVM) differentiable rendering throughput** for our loss sizes: not verified. [R]
10. Whether **RL fine-tuning a small model on our own modelling language** (as cadrille/BenchCAD did for CadQuery: 2–3× IoU over frontier zero-shot) would beat prompting frontier models. This is likely for in-distribution categories, but the cost is unknown.

---

### Key sources (primary, opened)
BlenderGym https://arxiv.org/html/2504.01786 · VIGA https://fugtemypt123.github.io/VIGA-website/ · LL3M https://arxiv.org/abs/2508.08228 · 3DCodeBench https://www.3dcodebench.com/ · 3DHarnessBench https://arxiv.org/abs/2609.06535 · BlenderWorld https://arxiv.org/html/2610.23986 · Frontier3DBench https://doi.org/10.48550/arxiv.2611.09017 · cadrille https://arxiv.org/html/2505.22914 · CADCodeVerify (ICLR'25 PDF) · CADTests https://arxiv.org/html/2605.07807v1 · Text2CAD-Bench https://arxiv.org/html/2605.18430 · FEA CAD agent https://arxiv.org/html/2605.17448v2 · Seek-CAD https://arxiv.org/abs/2505.17702 · MeshCoder (NeurIPS'25 PDF) · LLaMA-Mesh https://arxiv.org/html/2411.09595 · ShapeLib https://dl.acm.org/doi/full/10.1145/3840293 · ShapeCraft (NeurIPS'25 PDF) · Infinigen https://arxiv.org/html/2306.09310v2 · Infinigen-Articulated https://arxiv.org/html/2505.10755v3 · Holodeck https://arxiv.org/html/2312.09067 · LayoutVLM https://arxiv.org/html/2412.02193v2 · R3L https://arxiv.org/html/2605.06758v2 · SceneCraft https://arxiv.org/html/2403.01248 · L3GO https://arxiv.org/abs/2402.09052 · MMSI-Bench (ICLR'26 PDF) · All-Angles https://danielchyeh.github.io/All-Angles-Bench/ · ViewSpatial (Springer) · 3DGen-Bench https://arxiv.org/html/2503.21745v3 · GPTEval3D https://arxiv.org/html/2401.04092 · MATE-3D https://arxiv.org/html/2412.11170v2 · Eval3D (CVPR'25 PDF) · DreamSim https://github.com/ssundaram21/dreamsim · Chat2SVG (CVPR'25 PDF) · SVG refinement https://arxiv.org/html/2608.28678 · TikZ verification https://arxiv.org/abs/2606.15693 · VLMaterial https://arxiv.org/html/2501.18623v2 · MultiMat (ICLR'26 PDF) · PartField https://arxiv.org/html/2504.11451 · PartSAM https://arxiv.org/html/2509.21965v3 · SuperDec https://arxiv.org/html/2504.00992v2 · PrimitiveAnything https://arxiv.org/html/2505.04622v1 · Marching-Primitives https://arxiv.org/html/2303.13190v1 · VoxHammer https://arxiv.org/html/2508.19247 · Nano3D https://arxiv.org/html/2510.15019 · UMAS3D https://arxiv.org/html/2610.15533 · KeypointDeformer (CVPR'21) · APAP (CVPR'24) · PhysXNet (NeurIPS'25 PDF) · PhysForge https://arxiv.org/html/2605.05163 · Objaverse++ (ICCVW'25) · SceneSmith https://arxiv.org/html/2602.09153v2 · Holodeck 2.0 https://arxiv.org/html/2508.05899v2 · Scenethesis (ICLR'26 PDF) · SDFSpace https://sdfspace.app.nz/assets/paper.pdf · Vibe-CADing https://masoudjafaripour.github.io/Vibe_CADing/ · DINOv2 CPU timings https://spatialhub-ai.github.io/spatialhub/models/dinov2/
