# R2 — Prior art: LLM agents for 3D modeling/scene creation, and what agent interface works

Date: 2026-12-05. Scope: modeling/scene-creation side and the **agent interface** (language, tools, feedback, query primitives) for an agent-first, physically grounded "world" layer on top of Forma.

**Verification legend.** `[V: URL]` = I read the primary source (arXiv abstract/HTML, project page, proceedings PDF, or README) during this session and the number/claim is taken from it. `[U]` = recalled, not re-verified in this session. Several 2026 sources are recent preprints (some name models I cannot independently check); I report them as stated by their authors. Numbers from the Forma repo itself (`docs/PHASE2_LANGUAGE_ABLATION.md`, `docs/AUTORESEARCH_HILLCLIMB.md`) are the project's own internal measurements, cited as `[Forma-internal]`.

**One-paragraph takeaway.** Across 2023–2026, the systems that produce physically valid content share one pattern: *the LLM chooses discrete structure (which objects, which relations, which generator parameters) and a deterministic solver/simulator owns the continuous numbers and the physical invariants*, with failures reported back as specific, located, actionable text. Pure "LLM writes coordinates/bpy" pipelines remain semantically good but physically poor (LayoutGPT in-boundary 24%; SceneWeaver/Holodeck stability 64–68% under simulation). Rendered-image critique helps but is weaker and costlier than people assume: strong models rarely act on their own renders (3DCodeEdit, VibePrevisBench), whereas a *separate* reviewer that states concrete differences, or a deterministic checker, moves results the most. Tool-augmented metric reasoning beats in-weights spatial reasoning by large margins (direction 25.9%→73.4%; Mind's Eye +27.9/+46.0 pts). Small tool surfaces, in-distribution syntax, and delta-only feedback keep it cheap.

---

## (a) Systems table

Repr. = what the LLM writes. FB = feedback loop.

| System (year) | Repr. | FB loop | Key result | Limitation | Source |
|---|---|---|---|---|---|
| BlenderGPT (2023 add-on) | free bpy | none / screenshot (as modified by SceneCraft) | Baseline: constraint score 5.6, CLIP 24.7 on SceneCraft's 20 test queries | No spatial planning; stacks/rows wrong | [V: arxiv.org/abs/2403.01248] |
| 3D-GPT (2023) | Parameters of Infinigen procedural functions (3 agents: dispatch, concept, modeling) | none to speak of; text enrichment | Output valid-by-construction; qualitative | Only what the generator library can make | [V: arxiv.org/abs/2310.12945] |
| SceneCraft (ICML'24) | Scene graph → Python constraint functions over asset poses in Blender; learned skill library | Inner loop: render → GPT-4V critique → edit constraint fns; outer loop library learning | Constraint score 88.9 vs 5.6 (BlenderGPT); CLIP 69.8 vs 24.7. Ablation: −library 64.5, −inner loop 26.1, −relation graph 3.2 | Asset retrieval; 40 synthetic queries; human scoring fns | [V: arxiv.org/abs/2403.01248] |
| L3GO (2024; NAACL'25 demo) | Part-by-part calls to 5 wrapped primitives (cube/cyl/cone/sphere/torus) in "SimpleBlenv" | **Text** env feedback: part bboxes, *continuity* (disconnected) and *total overlap* checks; part/spatial/completion critics | Beats ReAct/Reflexion, DALL-E 3, SDXL, Shap-E on UFO (50 unusual objects, human pref.) | Primitive-only; coarse | [V: arxiv.org/abs/2402.09052] |
| BlenderAlchemy (ECCV'24) | Edits to Blender programs (materials, geometry nodes, lighting) | VLM edit generator + VLM state evaluator, tree search (depth d × breadth b), revert, "visual imagination" images | CLIP B/32 28.2 vs BlenderGPT 25.2; **−Vision variant still beats BlenderGPT (25.7)**; d×b sweet spot 4×8/8×4 beats 1×32 and 32×1 | Many VLM calls (32/edit task); simple edits | [V: arxiv.org/abs/2404.17672] |
| BlenderGym (CVPR'25) | Blender code edits, start→goal | Generator + VLM verifier; inference scaling | Best VLM far from humans (e.g., placement CD 11.2 GPT-4o vs 1.53 human); more verifier compute helps, "Goldilocks" gen/verify split | Reconstruction-to-target only | [V: blendergym.github.io] |
| LL3M (2025) | Free bpy (bmesh, modifiers, shader nodes) w/ BlenderRAG | 6 agents; critic renders *m* views → VLM lists problem+fix ("legs not attached → move up z"); verification agent compares before/after | BlenderRAG: 5× complex ops, −26% total errors. Without passing current code, coder rewrites from scratch | No quantitative geometry accuracy; heavy multi-agent cost | [V: arxiv.org/abs/2508.08228] |
| blender-mcp / mcp-for-blender (2025–26) | Arbitrary bpy via MCP + scene info + asset APIs | User/agent screenshots | ~37k GitHub stars; de facto baseline (LL3M shows it yields lower-quality shapes) | No invariants, no physics, unbounded code | [V: github.com/ahujasid/blender-mcp] |
| BlenderLLM / BlendNet / CADBench (2024) | bpy CAD scripts, fine-tuned Qwen2.5-Coder-7B | Self-improvement w/ filter; MLLM-as-judge | CADBench-Sim avg 0.748 vs o1-Preview 0.687; syntax error 3.4% vs 15.6% | Judge-based metric; simple objects | [V: arxiv.org/html/2412.14203] |
| CADCodeVerify / CADPrompt (ICLR'25) | CadQuery-style Python | VLM generates 2–5 yes/no verification Qs, answers from 4 views (0/90/180/270°), feedback only on unresolved Qs | GPT-4 few-shot PC dist 0.155→0.127; compile 96.5%. GT-geometry-solver numeric feedback (oracle) 0.103. Removing images: 0.126→0.153 | Small gains; oracle needs GT | [V: arxiv.org/html/2410.05340] |
| CAD-Coder (NeurIPS'25) | CadQuery; SFT + CoT + GRPO w/ Chamfer reward (7B) | RL geometric reward | Mean CD 6.54 vs Text2CAD 29.29; Claude-3.7 zero-shot 186.5, IR 47% | Text2CAD-style simple parts | [V: doi.org/10.52202/085713-1999] |
| CAD-Recode (ICCV'25) | CadQuery from point clouds (Qwen 1.5B) | none (trained) | DeepCAD IoU 92.0%, IR 0.4%; CadQuery output lets GPT-4o answer CAD-QA 76.5% vs PointLLM 42.3% | Sketch-extrude only | [V: openaccess.thecvf.com/.../Rukhovich_CAD-Recode...] |
| LayoutGPT (NeurIPS'23) | CSS-like numeric layouts | none | Good semantics; LayoutVLM bench: CF 83.8, **IB 24.2**, PSA 16.6 | Physically infeasible | [V: arxiv.org/abs/2305.15393; arxiv.org/html/2412.02193v3] |
| Holodeck (CVPR'24) | LLM picks per-object soft constraints from 10 types; DFS (or MILP) solver; hard no-collision + in-room | none beyond solver | Human pref. 64.4% vs ProcTHOR. On LayoutVLM bench IB 8.1, PSA 5.6; SAGE bench stability 63.8%, collisions 22% | 2D grid, 4 rotations; fails with many assets/rigid constraints | [V: arxiv.org/html/2312.09067] |
| I-Design (2024) | Multi-agent LLM → scene graph → backtracking placement | — | LayoutVLM bench PSA 18.0 | — | [V via LayoutVLM table] |
| LayoutVLM (CVPR'25) | VLM outputs initial poses + **5 differentiable relations** (distance, on_top_of, align_with, point_towards, against_wall) | Projected gradient descent + DIoU collision loss; boundary projection | PSA 58.8 vs 18.0 (I-Design); IB 94.9 vs 8–34 | Axis-aligned-ish boxes; scoring by GPT-4o | [V: arxiv.org/html/2412.02193v3] |
| Infinigen Indoors (CVPR'24) | Constraint program (Python DSL): `with_semantics`, `related_to`, `StableAgainst`, `SupportedBy`, `min_distance`, `angle_alignment`, `accessibility_cost`, `freespace_2d`, symmetry, `count`, `in_range` | Simulated annealing; moves restricted to DoF implied by relations; staged large→medium→small | Example program: 1058 nodes, 11 hard, 25 soft terms | Human-authored programs (not LLM) | [V: arxiv.org/html/2406.11824] |
| Infinigen-Sim / Articulated (2025) | Blender geometry-node procedural generators w/ joint nodes → URDF/USD/MJCF | Self-collision-over-joint-range check script | Real door push 7/10 vs 0/10 with PartNet assets | Human-authored generators | [V: arxiv.org/html/2505.10755v2] |
| PhyScene (CVPR'24) | Diffusion (not LLM); guidance fns: collision (3D-IoU), room layout, reachability (A* on dilated walkable map, agent width) | Guidance at final diffusion steps | Lower collision than 3D-FRONT data; occupancy-field collision 55× slower | Data-bound; bbox-level | [V: openaccess.thecvf.com supplemental] |
| ARCHITECT (NeurIPS'24) | 2D diffusion inpainting with rendered background → lift with depth | Hierarchical inpainting | User-study OP 3.71 vs Holodeck 3.07 | Depth lifting errors | [V: NeurIPS PDF] |
| Scene Language (CVPR'25) | Program (entity functions) + words + embeddings | — | Higher fidelity than scene graphs; on Holodeck-2.0 bench CF 47% | Physically weak | [V: arxiv.org/abs/2410.16770; arxiv.org/html/2508.05899v3] |
| Scenethesis (ICLR'26) | LLM coarse layout → image guidance → scene graph (anchor/parent/child) | **SDF** collision + stability loss; GPT-4o judge triggers re-plan | Col-O 0.8%, Inst-O 3.2%, Reach 0.94, Walk 0.96 vs Holodeck 6.1%/7.0%. Ablation: +stability drops instability 69.8%→3.2% | Ground-level layouts; upright azimuth only | [V: arxiv.org/html/2505.02836] |
| SceneWeaver (NeurIPS'25) | Planner selects tools (initializers, implementers, refiners); refiners emit relational constraints → Infinigen | MLLM reflection with physical metrics (#OB, #CN) + perceptual scores; rollback | #OB 0, #CN 0 avg vs Holodeck #CN 3.9; but SAGE measured its sim stability 67.7% | No sim-in-loop | [V: arxiv.org/abs/2509.20414; arxiv.org/html/2602.10116v2] |
| Holodeck 2.0 (2025/26) | VLM → generated assets + iterative spatial constraints | — | CF 97.1%, PSA 82.7 vs Holodeck 51.4/38.0 | — | [V: arxiv.org/html/2508.05899v3] |
| SAGE (NVIDIA, 2026) | Agent selects generators; critics | **Isaac Sim after every add/move/remove**; reject unstable; critic suggests alternatives (smaller object, other target) | Collision 1.9%, stability 99.9% vs SceneWeaver 32.8%/67.7%. Ablation: physics critic 7.8%→1.9% collision | Heavy sim stack | [V: arxiv.org/html/2602.10116v2] |
| SceneSmith (MIT, 2026) | Designer/critic/orchestrator VLM agents per stage | Post-process: nonlinear penetration projection + Drake gravity settle | 71 objects/room, 1.2% collision, 95.6% stable vs 8–61% baselines | Physics fixed post hoc, not by agent | [V: arxiv.org/html/2602.09153] |
| PhyScensis (2026) | LLM proposes assets with spatial + **physical predicates** (place-on/in/anywhere, support ratio, stability target) | Occupancy-grid + physics engine solver; probabilistic stability estimate by perturbation sampling; feedback to agent | Beats priors on complexity & settle distance | Tabletop/shelf scale | [V: arxiv.org/html/2602.14968v1] |
| PAT3D (2025) | VLM scene tree → differentiable rigid-body sim | Sim-in-loop optimization | Intersection-free, stable (claimed) | — | [V: doi.org/10.48550/arxiv.2511.21978 (abstract only)] |
| Code2Worlds-2 (2026) | Code → SimReady compiler (convex decomposition, VLM-estimated mass/friction, support graph, gravity settle) → MJCF | **Physics critic with 7 signals** (penetration depth, collision pairs, settle speed, contact force peak, support at rest, joint limits/upright, interaction success) + VLM visual critic; accept only if all pass | Qualitative + SimCode4D | Preprint | [V: doi.org/10.48550/arxiv.2610.17651 (abstract)] |
| SceneAssistant (2026) | Atomic ops (Scale, Rotate, FocusOn…) over generated assets | Render each step → VLM | Pref. 61% vs SceneWeaver 36%; **NoVisFeedback** drops layout 7.60→6.26; NoActionAPI pref 36% | Human-rated only | [V: arxiv.org/html/2603.12238v1] |
| VIGA (2026) | Blender programs; code-render-inspect; memory | Interleaved multimodal | +35% BlenderGym, +125% BlenderBench vs one-shot; BlenderAlchemy overwrites earlier edits | Many renders | [V: arxiv.org/html/2601.11109v3] |
| VETR (2026) | Blender programs | Mines execution traces (which writes survived) to build repairs | Beats BlenderAlchemy & VIGA on BlenderGym/BlenderBench | Preprint | [V: arxiv.org/abs/2610.13098 (abstract)] |
| Procedura (2026) | Procedural parts + assembly graph | Per-part 3D feedback + critic | Ablation: −planning worst (0.791 vs 0.828); −3D feedback 0.819 | Small bench (36) | [V: arxiv.org/html/2608.26238] |
| 3DCodeBench (DeepMind, 2026) | Procedural Blender code (Infinigen factories), 26K triplets | Exec errors, retries, visual self-critique, docs | Failures mostly API mismatches; **successful renders still have disconnected/floating parts**; multi-turn helps | — | [V: arxiv.org/html/2606.01057v1] |
| 3DCodeEdit (2026) | Edit full Blender program | Checklist verifier on 6 views; multi-turn self vs separate reviewer | Avg all-pass 37%; structural edits 24.6%; failures shift to "geometric foresight" (18%→40%); **separate reviewer describing differences 64.7→85.6%** vs max reasoning 74.7%; strong models revise their own checked edits ≤0.6 times | Visual checklists only | [V: binjiew.github.io/3DCodeEdit] |
| 3DHarnessBench (2026) | Blender code from views/3D access | Single/multi-view/active-visual/full-3D tools | Richer access helps on average but active visual *hurts* some models (−8% to −16.5% Uni3D) | — | [V: arxiv.org/html/2609.06535v1 (abstract)] |
| BlenderWorld (2026) | Blender projects | Multi-view render vs 2,651 binary rubrics | Best "Perfect" rate 42%; models differ 4× in tokens/tool calls for similar scores | No physics checks | [V: arxiv.org/html/2610.23986] |
| VibeWorlding (2026) | MCP tools (retrieve/edit/render) | Rubric verifier incl. collision; RL | Frontier Pass@1 <60%; RL'd 30B-A3B 59.3% beats closed models; bottleneck = precise editing | — | [V: arxiv.org/abs/2608.15265] |
| VibePrevisBench (2026) | 4D Blender scenes | Rule-based scene check (re-run code vs hidden facts) + VLM screen check | "Agents inspect their own renders but fail to correct their errors" | — | [V: arxiv.org/html/2611.15789] |
| Forma Pipe vs bpy (internal) | Pipe DSL vs bpy vs compressed DSL | Text diff (~100 tok) | Pipe Pass@1 81% vs bpy 69%; 2.5× fewer total tokens; compressed DSL shorter code but more repair turns | 12 tasks, internal | [Forma-internal] |

---

## 1. LLM agents driving Blender/CAD tools — what representation and loop worked

**Representations, ordered by how much validity they guarantee:**
1. *Parameters of human-written procedural generators* (3D-GPT over Infinigen; Infinigen-Sim; 3DCodeBench's factories). Valid by construction; limited expressivity. [V]
2. *Relations/constraints compiled by a solver* (Holodeck, LayoutVLM, Infinigen constraint DSL, SceneCraft constraint functions, PhyScensis predicates). The LLM's discrete choices are good; the solver supplies numbers. The SceneCraft ablation is the cleanest evidence: removing the relation graph drops constraint score from 26.1 (no inner loop) to **3.2**. [V]
3. *Small wrapped primitive APIs with text env feedback* (L3GO). [V]
4. *Free imperative code* (BlenderGPT, blender-mcp, LL3M, BlenderLLM). Most expressive, least valid; needs RAG for API correctness (LL3M −26% errors) and suffers "API mismatch" failures (3DCodeBench). [V]

**What failed, repeatedly:**
- Direct numeric pose prediction by LLMs: high semantic coherence but physically infeasible (LayoutGPT IB 24.2; SceneWeaver notes data-driven methods beat LayoutGPT on physics). [V]
- Search-based solvers with rigid constraints at scale (Holodeck: PSA 5.6 on LayoutVLM's 80-asset rooms). [V]
- Bounding-box collision proxies (Scenethesis: "objects cannot be put within the shelf"). [V]
- Floating/disconnected parts even when code runs (3DCodeBench; 3DCodeEdit "Support" 5.3% and "Interaction" 9.2% of all failures). [V]
- Rewrite-from-scratch when the agent isn't given current state (LL3M Fig. 17; BlenderAlchemy overwriting earlier edits per VIGA). [V]
- Editing is much harder than generation: 3DCodeEdit structural-edit all-pass 24.6% vs parameter edits 82.9%. [V]

## 2. Scene layout with physical validity — relation vocabularies and enforcement

| System | Relation vocabulary given to the LLM | Enforcement of physics |
|---|---|---|
| Holodeck | global: edge, middle; distance: near (50–150 cm), far; position: in front of, side of, above, on top of; alignment: center-aligned; rotation: face to. Soft. | Hard: no collision, inside room; DFS on grid, 4 rotations, 30 s, maximize satisfied soft constraints; MILP alternative [V] |
| LayoutVLM | distance(min,max), on_top_of, align_with(φ), point_towards(φ), against_wall(w). Explicitly **frame-free** (no left_of/in_front_of) | DIoU on oriented boxes + PGD with boundary projection [V] |
| Infinigen Indoors | StableAgainst(child plane, parent plane, margin; no overhang), SupportedBy(parallel, zero margin, **centroid inside convex hull of contact** → zero gravity torque), plus min_distance, angle_alignment, accessibility_cost, freespace_2d, symmetry, facing, count/in_range; set filters with_semantics/related_to | Simulated annealing; each relation removes DoF (bookshelf against wall → 1D line) [V] |
| SceneCraft | Relation list (Appendix B, not read) translated to numeric scoring functions | VLM render critique [V for mechanism; relation list U] |
| Scenethesis | Scene graph hierarchy anchor→parent→child (support) | SDF collision (translation + scale losses) and stability loss (bottom points SDF≈0 on parent) [V] |
| PhyScene | n/a (diffusion) | collision 3D-IoU, room-layout, reachability via A* on dilated free space for agent width d [V] |
| PhyScensis | place-on, place-in, place-anywhere + numeric support ratio, target stability | Occupancy grid: penetration-free and **projected COM inside support hull**; then physics engine validation; stability probability via perturbation sampling [V] |
| SAGE / SceneSmith / Code2Worlds-2 | generator choices | Simulator in loop (Isaac / Drake / MuJoCo); stability thresholds; penetration projection [V] |

**Converging semantics** (useful to adopt verbatim):
- *on / supported_by*: contact with parallel surfaces at zero gap **and** COM projection inside the contact-support polygon (Infinigen, PhyScensis). [V]
- *against*: planar contact (or margin) with a wall/surface, parallel, **no overhang** (Infinigen StableAgainst; LayoutVLM against_wall also sets orientation). [V]
- *in / inside*: container relation, typically realized by drop-and-settle (PhyScensis uses physics packing). [V]
- *near / far*: distance ranges with explicit bounds (Holodeck 50–150 cm; LayoutVLM d_min/d_max). [V]
- *facing / point_towards*: relative yaw with optional offset angle (LayoutVLM). [V]
- *aligned_with*: shared axis or relative angle (Holodeck center-aligned; LayoutVLM align_with φ). [V]
- *accessible / reachable / walkable*: clearance in front of objects; A* over free space given agent radius (Infinigen accessibility_cost; PhyScene; Scenethesis Reach/Walk). [V]
- Hard (non-penetration, in-bounds, support) vs soft (aesthetic/semantic) split is universal. [V]

## 3. Tool/API design for spatial & physical reasoning

**Recurring primitives** (Code as Policies, VoxPoser, ViperGPT/VisProg, VADAR, TIGeR, "Seeing Is Not Measuring", PhysAgent, Think3D, SpaceTools, PhysMent):
- locate/ground object → 3D box (VADAR `loc`, TIGeR `box_2d_to_box_3d`); [V]
- deterministic solvers for **distance, size, bearing/direction**, projection 3D↔2D; [V]
- general code executor + numeric libs (Code as Policies uses NumPy/Shapely; TIGeR `code_executor`); [V]
- value/cost maps composed by code (VoxPoser 3D value maps → planner); [V]
- simulate-and-read-out (Mind's Eye MuJoCo; LLMPhy LLM writes sim programs, estimates params; PhysMent apply force/query state/advance time). [V]

**Evidence that calculators/simulators beat in-weights reasoning:**
- Mind's Eye: +27.9 pts zero-shot, +46.0 few-shot on 39 physics tasks; 1.3B+sim ≈ 175B vanilla. [V: arxiv.org/abs/2210.05359]
- Seeing Is Not Measuring (2026): relative direction 25.9% (below chance) → 73.4% (80.0% w/ GT boxes); distance MRA 0.46→0.74; *orchestration costs only 0.03 MRA*, the rest is perception; a bad detector is worse than no tool. [V: arxiv.org/html/2609.29073]
- VADAR: with oracle perception 83.0% CLEVR / 94.4% Omni3D-Bench vs ViperGPT 42.6/54.9 — dynamic API > static human API. [V]
- PhysBench: GPT-4o 49.5% vs human 95.9%; PhysAgent (detector/SAM/depth tools + knowledge prompts) relationships 64.8→84.2%. [V]
- LLMPhy: physics engine in loop 62.0 mIoU vs LLM-only 32.1. [V]
- Spatial Competence Benchmark (2026): tools help "constructive" tasks (+4 to +15 pts) but slightly hurt "axiomatic" ones (−4 to −7). [V: arxiv.org/html/2604.09594]
- PhysMent (2026): models fail by premature answers and inconsistent grounding in simulator feedback, not concepts. [V]

**Granularity lesson.** Our world is *synthetic with exact ground truth*, so the perception-error term that dominates these papers is zero for us; the remaining "orchestration" cost is small (0.03 MRA). Primitives should be mid-level, named, deterministic (distance/clearance, contact set, support graph, settle, raycast, reach), not raw physics stepping (PhysMent shows procedural multi-step tool use is where models fail).

## 4. Feedback modality — text diagnostics vs renders vs both

| Evidence | Finding |
|---|---|
| CADCodeVerify [V] | Oracle numeric geometric-solver feedback (13 properties vs GT) was best (PC dist 0.103 vs 0.127 VLM QA). Removing images from VLM QA refinement: 0.126→0.153. 3D-Premise (raw image + "fix discrepancies") *dropped* compile rate 20 pts on hard items. |
| BlenderAlchemy [V] | Text-only (−Vision) system still beat BlenderGPT; adding vision to the evaluator gave most of the gain (25.7→27.8), vision in generator a little more (28.2). |
| SceneCraft [V] | Inner (visual) loop = largest single component (removing it −38.4 constraint pts). |
| SceneAssistant [V] | Removing visual feedback: layout 7.60→6.26. |
| L3GO [V] | Pure text env feedback (bbox, disconnected, fully-overlapped) enabled correct part counts on unusual objects. |
| 3DCodeEdit [V] | Seeing renders > re-reading code (≤+7.1 pts) but **strong editors rarely revise after self-check (≤0.6 revisions)**; a separate reviewer listing unmet requirements helps; *describing how renders differ* adds up to 10 more pts; reviewer feedback (85.6%) > max reasoning (74.7%). |
| VibePrevisBench [V] | "Agents inspect their own renders but fail to correct their errors." |
| ReCAD/CADReview [V] | Closed MLLMs edited CAD *better without* generated feedback; one rendered image adds ~5% feedback accuracy. |
| 3DHarnessBench [V] | Active viewpoint control helps some models (+16%) and hurts others (−16.5%). |
| SAGE [V] | Visual critic and physics critic are complementary; physics critic does the physics (collision 7.8→1.9%). |
| Graph-of-Mark (AAAI'26) [V] | Textual-ID marks (`class_id`) on objects + relation edges improve spatial VQA up to +11 pts; benefit peaks at 3–10 entities; SoM boxes alone can *degrade* some models. |
| Coarse Correspondences [V] | Consistent ID marks across views: ScanQA/OpenEQA +6–20%; axis-label overlays ("3DAxies") were misread by GPT-4V. |

**Views that recur:** 4 orbit views at 0/90/180/270° (CADCodeVerify, BlenderLLM); 6 matched views (3DCodeEdit); top-down + side for layouts (LayoutVLM, SceneWeaver, Holodeck human eval); adaptive camera distance from bbox (LL3M). [V]

**Synthesis.** For *physical validity*, deterministic text checks are strictly better than images (exact, cheap, unambiguous). Images are needed for *semantic/aesthetic intent* and for catching what no checker encodes. Agents under-use their own images; feedback must be *explicit, itemized differences*, ideally produced by the engine (for physics) or a separate reviewer (for semantics).

## 5. Direct mesh generation — where it fits and how to ingest (short)

- Autoregressive "artist mesh" models: MeshAnything ≤800 faces, V2 ≤1,600 [V: github.com/buaacyw/meshanything]; Meshtron up to 64K faces at 1024 quantization [V: NVIDIA blog]; MeshMosaic >100K triangles via patches [V: arxiv.org/html/2509.19995v2]; QuadGPT native quads [V: ICLR'26 PDF]; HiFi-Mesh 6× longer sequences [V]. LLaMA-Mesh (text OBJ in an 8B LLM, few hundred faces) [U]. ShapeLLM-Omni [U].
- Flow/latent generators: TRELLIS (sparse structured latent; mesh/GS/RF decoders), Hunyuan3D-2.x (SDF → marching cubes, separate paint stage), TripoSG — dense, often non-manifold/self-intersecting, no part semantics [V: anylearn.cc summary + MeshMosaic related work; specifics of artifacts U].
- Role relative to a DSL: they supply **organic leaf assets** (characters, props) that a CSG DSL cannot; they do not supply editability, semantics, or validity. SceneSmith, Holodeck 2.0, SceneAssistant all generate assets with text-to-3D and then rely on layout/physics layers for validity [V].
- Ingestion pipeline (consistent with SceneSmith, Code2Worlds-2, Infinigen-Sim exporters [V for components]): `load` → weld/repair (remove degenerate, fix winding, fill holes) → watertight remesh (voxel/SDF) if repair fails → QEM decimate to budget → canonicalize (up-axis, scale from VLM/size prior, origin at base center) → derive colliders (convex hull for small, CoACD convex decomposition for concave [V via Infinigen-Sim]) → mass/COM/inertia from volume × density (density from material class; mark *estimated*) → semantic part tags if available → support-face detection (planar upward faces = placement surfaces).

## 6. Token efficiency & agent ergonomics

- **In-distribution notation beats compression.** Forma's own ablation: compressed positional DSL had 23% shorter code but more repair turns and higher total tokens on 3/4 models [Forma-internal]. Accepting the forms models naturally write (bare selectors, functional calls) lifted Pass@1 8/12→12/12 for one model [Forma-internal].
- **Grammar helps when shown, constrained decoding is mixed.** Grammar Prompting: GeoQuery 60.7→67.1 program accuracy without constrained decoding; constraint adds ~1 pt; oracle grammar 95.7 [V: arxiv.org/html/2305.19234v3]. "Let Me Speak Freely": strict formats hurt reasoning (key order "answer" before "reason" killed CoT); rebuttal (.txt) shows structured ≥ unstructured with fair prompts [V]; RANLP'25: instruction-tuned models often degrade under constraints, base models improve [V]. → Ship GBNF as optional, not mandatory, for frontier instruction models.
- **Tool count/schema size.** Tool-selection accuracy falls with pool size (RAG-MCP: blank-conditioning 13.6% vs retrieval 43.1%; >90% success only under ~30 candidates) [V]; full injection of 443 tools vs top-10 retrieval: +12 to +86 pts name accuracy, −97.7% schema tokens [V: ICAIR paper]. Anthropic tool guidance: fewer, consolidated tools, namespacing, meaningful/token-efficient responses, actionable errors [V: anthropic.com/engineering/writing-tools-for-agents].
- **Stateful, edit-preserving sessions.** Give the agent current program/state (LL3M), track state across steps (VIGA), checkpoint/revert (BlenderAlchemy "−Revert" hurts: 28.2→25.8 by edit 4) [V].
- **Search budget.** Balanced depth×breadth beats pure breadth or pure iteration (BlenderAlchemy) and verification compute should be a sizable share (BlenderGym "Goldilocks" ratio) [V].
- **Planning before acting is cheaper.** BlenderWorld: top model used ~45 turns / 79K output tokens vs others 150–200 turns for lower scores [V]. Procedura: removing planning costs the most [V].
- **Libraries/skills.** SceneCraft learned library: 64.5→88.9 constraint score [V]; VADAR dynamic API [V].

---

## (b) Design implications for the world layer's agent interface (18)

Confidence: H = multiple independent primary sources; M = one strong source or indirect; L = extrapolation.

1. **Relations, not coordinates, as the primary placement language; a solver owns the numbers.** Provide `on`, `in`, `against`, `near(min,max)`, `facing(target, offset=0)`, `aligned(target, axis|angle)`, `beside(target, side=, gap=)`, `under`, `above(gap=)`, `centered_on`. The agent may give an optional coarse init (`at=`) that the solver refines. *Evidence:* SceneCraft relation-graph ablation (→3.2); LayoutVLM PSA 58.8 vs ≤18; LayoutGPT IB 24%; LayoutVLM notes initial pose quality matters. **(H)**

2. **Give each relation an exact, published physical predicate** — the same code used by the solver, the checker, and the benchmark. `on(A,B)` ≡ contact gap ≤ ε, parallel faces, COM projection inside support polygon (Infinigen SupportedBy, PhyScensis); `against(A,W,margin)` ≡ parallel contact at margin, no overhang (StableAgainst); `in(A,C)` ≡ A ⊂ hull(C) and supported by C's interior after settle. Expose a `margin` (support ratio / overhang) parameter as PhyScensis does. **(H)**

3. **Prefer frame-free relations; when "front/left" is needed, bind it to the reference object's semantic frame.** LayoutVLM deliberately avoids `in_front_of/left_of`; Holodeck uses them and is weaker at scale. Forma already has semantic face tags (`front`, `top`); define `front` of an object by its tagged face, and say which frame in diagnostics. **(M)**

4. **Hard vs soft split, with explicit reporting of unsatisfied softs.** Hard (engine-enforced, transactional rollback like Forma `strict`): non-penetration (depth > tolerance), in-bounds, supported-or-explicitly-fixed. Soft: semantic relations, scored and listed when violated. *Evidence:* Holodeck, LayoutVLM, Infinigen (11 hard/25 soft), SceneWeaver reaching 0 #OB/#CN only after physics optimization. **(H)**

5. **Make `settle` / `stable` a first-class query with numeric output**, using standardized thresholds (e.g., displacement > 0.01 m or rotation > 0.1 rad after settle = unstable, SceneSmith; or 0.2 m / 8° after 120 steps, SAGE). Report per-object displacement and *why* (COM outside support, slope, no contact). *Evidence:* SAGE physics critic collision 7.8→1.9%, stability →99.6%; Scenethesis stability term 69.8%→3.2% instability; SceneWeaver/Holodeck only 64–68% stable under sim despite "0 collisions". **(H)**

6. **Use exact geometry (mesh/SDF/BVH), not bboxes, for contact and penetration; return penetration depth.** Scenethesis: bbox blocks shelf placement; SceneSmith reports mean penetration depth (3.8 mm) because depth predicts simulator explosions. Forma's `clearance` is already exact — extend to `contacts(a)` and `penetration(a,b)` with depth. **(H)**

7. **Diagnostics = itemized, located, signed, actionable, numeric.** Format each violation as `<relation/invariant> <subject> <object>: <measured> vs <required>; suggest <direction, magnitude>` (e.g., `on(cup,table): gap=+0.031 m (floating); move -z 0.031`). *Evidence:* L3GO text feedback (disconnected/overlap); LL3M critiques phrased as problem+fix ("move up z"); SAGE critic suggests alternatives; CADCodeVerify geometric-solver numbers were best; 3DCodeEdit: describing differences adds up to 10 pts over pass/fail. **(H)**

8. **Report only failures and deltas by default.** CADCodeVerify drops satisfied checks before feedback; Forma already emits delta-first ~100-token diffs. Default output: counts (`hard 0 / soft 2 unmet / unstable 1`) + only failing items; full list via `inspect`. **(M-H)**

9. **Do not rely on the agent to notice problems in renders; the engine (or a separate reviewer) must name them.** 3DCodeEdit (self-revision ≤0.6 times), VibePrevisBench (inspect but don't fix), ReCAD (closed models ignore feedback). Make deterministic physics/relational checks automatic on every `eval`; keep images for semantic intent. **(H)**

10. **Renders: opt-in, standardized, labeled.** Default pack: top-down orthographic (layout) + one 3/4 iso + optional quad (4 orbit views). Overlay **text IDs equal to DSL part names**, cap labels to ~10 most relevant (Graph-of-Mark peak 3–10 entities), draw violated relations in a contrasting color (e.g., red gap/penetration markers), and state axes/frames in the text channel rather than as glyphs (3DAxes misread). *Evidence:* LayoutVLM/SceneWeaver top-down+side; CADCodeVerify 4 views; Graph-of-Mark; Coarse Correspondences. **(M)**

11. **Offer a focus view (`view(target, from=side)`) but don't make free camera control the default.** Active-visual helps some models and hurts others (3DHarnessBench); VIGA benefits from camera tools on camera tasks. **(M)**

12. **Physics/geometry query vocabulary (read-only, deterministic, cheap):** `clearance(a,b)`, `contacts(a)`, `penetration(a,b)`, `support(a)` → supporting parts + support-polygon margin, `stable(a|scene)`, `settle(t)` (dry-run, no mutation unless committed), `raycast(from, dir)` / `line_of_sight(a,b)`, `free_space(region, radius)`, `reachable(agent_radius, from, to)` (A* on walkable map, PhyScene/Scenethesis), `accessible(a, side, depth)` (Infinigen), `mass(a)`, `com(a)`, `bbox/size`. *Evidence:* tools beat in-weights reasoning on metric questions (25.9→73.4% direction; Mind's Eye +46 pts); our world has GT so orchestration overhead is small (0.03 MRA). Keep tools at "answer a question" granularity, not "step the simulator" (PhysMent procedural failures). **(H)**

13. **Set-based semantic selectors for scene constraints.** Extend Forma's face selectors to entity sets: `all(tag="chair") facing table`, `count(tag="lamp") in 1..2`, `related_to(on, desk)`. Infinigen's `with_semantics / related_to / count / in_range` composes this way and scales to 1,000-node programs. **(M)**

14. **Keep the MCP surface at four tools; add the world layer as language verbs plus `inspect(topic="world"|"physics"|"relations")`.** RAG-MCP and selection-over-injection show accuracy losses as tool count/schema grows; Forma's 4-tool/~720-token surface is already on the right side. Progressive disclosure via topics mirrors Forma's existing `spec --topic`. **(H)**

15. **Syntax: in-distribution, forgiving, grammar available but not forced.** Accept aliases and bare identifiers for relation names (Forma Pipe evidence); publish GBNF for constrained decoding with open models only (mixed evidence for instruction-tuned models; Grammar Prompting shows showing the grammar helps more than enforcing it). **(M-H)**

16. **Stateful scene with stable names, transactional edits, and cheap branching for best-of-N.** Always echo current state compactly (LL3M, VIGA); support `tx checkpoint/rollback` and a `try` mode that evaluates N candidates and returns scores (BlenderAlchemy d×b ≈ 4×8; −Revert hurts; BlenderGym verification compute). **(H)**

17. **Procedural generators and a skill library as the default asset/placement source; free geometry is the exception.** 3D-GPT/Infinigen validity-by-construction; SceneCraft library +24 constraint pts; Forma `def` macros already exist — add parameterized world prefabs (table, shelf, stairs) with declared support surfaces and colliders. **(M-H)**

18. **Explicit provenance of physical properties.** Mark mass/friction/COM as `exact` (from Forma volume × declared density) vs `estimated` (VLM/class prior, as in SceneSmith, Code2Worlds-2) and surface it in diagnostics, so the agent knows which numbers it can trust. **(M)**

---

## (c) Gaps in prior art Forma could credibly fill

1. **Zero-GPU, deterministic, millisecond physical-validity feedback in text.** Every physics-valid system above uses Isaac Sim, Drake, MuJoCo, or Blender with renders (SAGE, SceneSmith, Code2Worlds-2, PhyScensis). None offers a tiny headless kernel that returns a ~100-token physics diff per edit. Forma's 25 ms eval + exact invariants is unusual here.
2. **One relation semantics shared by agent language, solver, and evaluator.** Each paper invents its own vocabulary and metric (Holodeck 10 types, LayoutVLM 5, Infinigen ~15 operators, PhyScensis predicates); evaluators use different stability thresholds. A published, versioned predicate set is missing.
3. **Physics queries as language primitives rather than post-hoc critics.** Prior systems check physics after generation (critics, post-process settle). Letting the agent *ask* `stable?`, `support margin?`, `reachable?` mid-plan is mostly unexplored for authoring (TIGeR/Think3D do this for perception QA, not creation).
4. **Bridging object-level modeling validity and scene-level physics.** 3DCodeBench/3DCodeEdit show floating/disconnected parts as a dominant residual failure; scene systems assume assets are sound. Forma already enforces watertightness and has a contact graph; extending "connected/supported" to parts within an object is a natural, unoccupied niche.
5. **Controlled ablation of feedback modality at fixed token budget for physical validity.** Existing evidence (CADCodeVerify, 3DCodeEdit, SceneAssistant) measures accuracy, not tokens-to-valid-scene; none compares text-diagnostics vs labeled-renders vs both with token accounting. Forma's bench harness already counts tokens per trial.
6. **Token/turn efficiency as a reported metric for scene building.** BlenderWorld reports tokens and tool calls but no physics; physics papers report no tokens.
7. **Reliable, deterministic rewards for agentic RL on 3D/world construction.** VibeWorlding shows RL with reliable rubric rewards beats frontier models; a byte-deterministic engine is an ideal reward environment.
8. **Character/motion-aware validity (reachability, walkability, clearance for a body).** Only PhyScene/Scenethesis use 2D walkable maps; nothing ties a character capsule and motion queries into the authoring language.

## (d) Benchmark tasks and metrics to reuse

**Physical validity metrics**
- Col-O / Col-S (object/scene collision rate via mesh-mesh intersection), Inst-O / Inst-S (instability after physics sim, following Atlas3D), Reach, Walk — Scenethesis [V: arxiv.org/html/2505.02836].
- Stability: displaced > 0.2 m or rotated > 8° after 120 steps (SAGE) [V]; or displacement < 1 cm and rotation < 0.1 rad after 5 s at 1 ms steps (SceneSmith STB), plus COL, mean penetration depth, OOB, ACC, NAV [V: arxiv.org/html/2602.09153].
- CF (collision-free), IB (in-boundary), PSA (semantic score × physical feasibility) — LayoutVLM [V]; also used by Holodeck 2.0 [V].
- #OB, #CN (out-of-boundary objects, collided pairs) — SceneWeaver/PhyScene [V].
- Settle distance (mean displacement after sim) — PhyScensis [V].
- Reachability via A* with agent width 0.2/0.3/0.5 m — PhyScene [V].
- Code2Worlds-2's seven physics signals as a checklist [V, abstract].

**Semantic/constraint metrics**
- SceneCraft constraint score: per-query scoring functions ≤1, =1 iff all constraints met [V].
- Checklist all-pass with change + preservation items (3DCodeEdit; 12,477 items over 2,592 tasks) [V]; binary rubrics (BlenderWorld, 2,651) [V]; rule-based hidden-fact checks re-running code (VibePrevisBench) [V].

**Geometry/modeling metrics**
- CADPrompt (200 objects; PC distance, Hausdorff, IoGT, compile rate) [V]; Text2CAD/CAD-Coder mean/median CD, invalidity ratio [V]; CAD-Recode IoU/IR [V]; BlenderGym PL/N-CLIP/CD with human reference [V]; 3DCodeBench Chamfer, Uni3D, SigLIP/DINO view similarity [V].

**Task suites to adapt into physically grounded tasks**
- L3GO UFO (50 unusual objects: "chair with five legs") → add "must stand stably" [V].
- SceneCraft-style relational queries (stacks, rows along a road) [V].
- PhyScensis tabletop/shelf/box packing with target support ratios [V].
- LLMPhy TraySim (which objects stay upright after tray push) as a physics-query QA task [V].
- Mind's Eye UTOPIA and PhysMent for physics-query correctness [V].
- VibeWorlding verified track (precise, rule-checkable edits) [V].

**Efficiency metrics (gap-filling)**: tokens-to-valid (Forma already measures), turns, tool calls (BlenderWorld reports), Pass@1/Pass@3 under hard-constraint validity.

---

## Source list (read this session)

arxiv.org/abs/2403.01248 (SceneCraft) · threedle.github.io/ll3m, arxiv.org/abs/2508.08228 (LL3M) · arxiv.org/abs/2404.17672 (BlenderAlchemy) · blendergym.github.io (BlenderGym) · arxiv.org/abs/2402.09052 (L3GO) · arxiv.org/abs/2310.12945 (3D-GPT) · arxiv.org/abs/2305.15393 (LayoutGPT) · arxiv.org/html/2312.09067 (Holodeck) · arxiv.org/html/2412.02193v3 (LayoutVLM) · arxiv.org/html/2505.02836 (Scenethesis) · arxiv.org/abs/2509.20414 (SceneWeaver) · arxiv.org/html/2406.11824 (Infinigen Indoors) · arxiv.org/html/2505.10755v2 (Infinigen-Sim) · CVPR'24 PhyScene supplemental (openaccess.thecvf.com) · NeurIPS'24 ARCHITECT PDF · arxiv.org/abs/2410.16770 (Scene Language) · arxiv.org/html/2508.05899v3 (Holodeck 2.0) · arxiv.org/html/2602.10116v2 (SAGE) · arxiv.org/html/2602.09153 (SceneSmith) · arxiv.org/html/2602.14968v1 (PhyScensis) · doi.org/10.48550/arxiv.2511.21978 (PAT3D) · doi.org/10.48550/arxiv.2610.17651 (Code2Worlds-2) · arxiv.org/html/2603.12238v1 (SceneAssistant) · arxiv.org/html/2601.11109v3 (VIGA) · arxiv.org/abs/2610.13098 (VETR) · arxiv.org/html/2608.26238 (Procedura) · arxiv.org/html/2606.01057v1 (3DCodeBench) · binjiew.github.io/3DCodeEdit · arxiv.org/html/2609.06535v1 (3DHarnessBench) · arxiv.org/html/2610.23986 (BlenderWorld) · arxiv.org/abs/2608.15265 (VibeWorlding) · arxiv.org/html/2611.15789 (VibePrevisBench) · arxiv.org/html/2410.05340 (CADCodeVerify) · doi.org/10.52202/085713-1999 (CAD-Coder) · CAD-Recode ICCV'25 PDF · arxiv.org/html/2412.14203 (BlenderLLM) · doi.org/10.18653/v1/2025.acl-long.489 (CADReview) · github.com/ahujasid/blender-mcp · arxiv.org/abs/2210.05359 (Mind's Eye) · arxiv.org/html/2411.08027v2 (LLMPhy) · arxiv.org/html/2502.06787v2 (VADAR) · alphaxiv.org/abs/2501.16411 (PhysBench) · arxiv.org/html/2510.07181v3 (TIGeR) · arxiv.org/html/2609.29073 (Seeing Is Not Measuring) · arxiv.org/abs/2512.04069 (SpaceTools) · arxiv.org/html/2601.13029v3 (Think3D) · arxiv.org/html/2604.09594 (Spatial Competence Bench) · arxiv.org/html/2609.13152v1 (PhysMent) · arxiv.org/abs/2209.07753 (Code as Policies) · arxiv.org/abs/2307.05973 (VoxPoser) · doi.org/10.1609/aaai.v40i36.40329 (Graph-of-Mark) · arxiv.org/html/2408.00754v2 (Coarse Correspondences) · arxiv.org/html/2310.11441v2 (Set-of-Mark) · arxiv.org/html/2505.03275 (RAG-MCP) · ICAIR "Selection over Injection" PDF · anthropic.com/engineering/writing-tools-for-agents · arxiv.org/abs/2408.02442 + blog.dottxt.ai/say-what-you-mean.html + RANLP'25 (format restrictions) · arxiv.org/html/2305.19234v3 (Grammar Prompting) · github.com/buaacyw/meshanything, ICCV'25 MeshAnything V2, NVIDIA Meshtron blog, arxiv.org/html/2509.19995v2 (MeshMosaic), arxiv.org/abs/2601.21314 (HiFi-Mesh), ICLR'26 QuadGPT.

Unverified recalls flagged inline: LLaMA-Mesh, ShapeLLM-Omni details; SceneCraft's full relation list (Appendix B); specific artifact characteristics of TRELLIS/Hunyuan3D outputs.
