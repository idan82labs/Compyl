# R9: SOTA markers for "LLM agent drives a 3D tool": numbers, runnability, gaps

Date: 2026-12-05. Builds on R2 (`/home/user/forma-world/docs/world/research/R2_llm_3d_prior_art.md`). R2 is about breadth and design. This report is about numbers: which metrics the field uses, the best published value on each, and which benchmarks we can run on a CPU-only Linux box with Blender 4.5–5.3 (`bpy` wheels 4.5.x–5.3.0 are on PyPI. 5.3.0 is cp313 only, and 4.2.10 is not on PyPI) [V: pypi.org/pypi/bpy/json].

**Legend.** [V] = I opened the primary source this session and saw the number. [S] = secondary source (vendor blog, aggregator, or R2's own [V] reading that I did not re-open, marked [S-R2]). [?] = unverified. "n.r." = not reported. Many 2026 preprints name models I cannot check independently (GPT-6-Astra, Opus 5/5.5, Fable 5, etc.). I report them as the authors state them.

---

## A. Benchmark and system rows

### A1. Blender agent benchmarks (2025–2026)

| Name (date) | Task | Metric | Best published number (system) | Tries / tokens / cost | Code+data, license | HW | Headless CPU, bpy 4.5–5.3? |
|---|---|---|---|---|---|---|---|
| **BlenderGym** (CVPR'25, Apr 2025) | 245 start→goal Blender code edits: geometry 50, lighting 40, material 40, blend shape 75, placement 40 | PL (photometric), N-CLIP (1−CLIP), Chamfer distance; lower is better; human reference | Humans beat every VLM on every metric, e.g. placement CD **1.532 human vs 8.324** best VLM (Gemini-1.5-flash); blend-shape PL 0.934 vs 9.140 (GPT-4o) [V: arxiv.org/html/2504.01786v1]. Later best: VIGA bo4 (GPT-4o), avg **+48.9%** over one-shot [V: arxiv.org/html/2601.11109v3] | Verifier scaling k=1..64; "every 100 queries ≈ $0.45" (open models) [V] | github.com/richard-guyunqi/BlenderGym-Open + HF `richard-guyunqi/BG_bench_data` (1.96 GB); license **not stated** [V] | Local VLMs optional; scenes built by an Infinigen fork | Probably yes for metrics (CLIP runs on CPU). **Blender version not pinned**: it comes from Infinigen's installer, so compatibility with 4.5+ is a risk [V for setup script; version ?] |
| **BlenderBench** (with VIGA, Jan 2026) | 27 tasks: camera adjustment, fixed-view edit, exploratory multi-step edit | PL, N-CLIP, VLM score 0–5 (GPT-4o judge) | Claude-Sonnet-4 + VIGA bo1, Task 2: PL 1.34 / NC 2.51 / VLM 3.67; GPT-4o VIGA bo4 avg **+159%** vs one-shot [V: arxiv.org/html/2601.11109v3] | max 10 rounds, best-of-1/4; tokens n.r. | github.com/Fugtemypt123/VIGA, HF `DietCoke4671/BlenderBench`; license n.r. [V] | n.r. | Likely; Blender version n.r. [?] |
| **3DCodeBench** (DeepMind, Jun 2026) | 212 Infinigen object categories → procedural Blender code | Executability, SigLIP-2/DINOv3, Chamfer, Uni3D | Executability single-turn **0.910 → multi-turn 1.000** (Claude Opus 4.7); agent harness raises the average from 0.747 to 0.973, but shape metrics "barely moved" [V: arxiv.org/html/2606.01057v1] | ≤2 retries; ≈1,006 output tok, 30 s, **$0.08/query** (Opus 4.7) [V] | 3dcodebench.com; license n.r. | n.r. | Blender **5.0** [V]; probably yes |
| **3DCodeEdit** (2026) | 2,592 edits of 108 Blender programs, 6 edit types, 12,477 checklist items | All-pass rate (every checklist item true), judged by a VLM on 6 views | Best single-shot **69.9%**; average 37%; structural edits 24.6%; GPT-6.1-sol **74.7% → 85.6%** with a separate reviewer [V: binjiew.github.io/3DCodeEdit] | ≤8 revision rounds; self-revision ≤0.6 rounds without a reviewer, ≥2.7 with one [V] | github.com/BinjieW/3DCodeEdit: code MIT, checklists CC BY 4.0, source programs under mixed licenses (some non-commercial) [V] | Judge: Gemini 3.8 Flash (API) [V] | Blender **5.1.0** [V]; renders probably CPU-feasible [?] |
| **3DHarnessBench** (Sep 2026) | 100 objects reconstructed as Blender Python, under 4 harnesses (single-view, multi-view, active visual, full 3D) | SigLIP/DINO, Chamfer, Uni3D, Betti-L1; plus API calls, MCP calls, versions, tokens, $, latency | Opus 5, full-3D: **CD 0.002, Uni3D 0.927**; single-view: Fable 5 CD 0.012 [V: arxiv.org/html/2609.06535v1] | Opus 5: single-view 4.3 versions, 101k out-tok, **$2.04, 780 s** → full-3D 15.2 versions, 380k tok, **$7.92, 1,962 s**. Cheapest strong run: Fable 5 single-view $2.00, 382 s [V] | github.com/llada60/3DHarnessBench, HF `lingada/3DHarnessBench`; license n.r. [V] | n.r. | **Blender 5.1.2 headless, official Blender Lab MCP v1.0.0** [V]. Best ready-made "raw Blender MCP" baseline |
| **BlenderWorld** (Qwen, Oct 2026) | 223 text/image/video-referenced creation tasks, 9 categories incl. "rendering & simulation" | 2,651 weighted binary rubrics + 8 visual dimensions; **Perfect** = all rubrics pass | GPT-6-Astra: Score 79.9, **Perfect 42.2%** [V: arxiv.org/html/2610.23986] | GPT-6-Astra **45.6 turns, 84.5k output tok, 79.1 tool calls**; Opus-5 158 turns / 241k / 155 calls; $ n.r. [V] | github.com/QwenLM/BlenderWorld, **MIT** [V] | Paper used GPU Cycles; "public evaluator also supports CPU Cycles"; judge GPT-5.6-terra (82.99% pairwise agreement with humans) [V] | Blender **4.2.10** (outside 4.5–5.3) [V]; CPU OK, but judge API required |
| **VibePrevisBench** (Kling, Nov 2026) | 242 4D previs tasks (staging people, timed actions, camera moves, cuts, routes) | Rule-based Scene Check (re-runs the code, compares to hidden facts across 9 dimensions incl. **physical validity**: interpenetration, floating, teleporting, sizes) + VLM Screen Check | GPT-6 Astra (max) **Overall 77.7, Scene 70.0**; Opus 5.5 74.1 [V: arxiv.org/html/2611.15789] | **$0.73–$32.59 per task**; GPT-6.1 Sol reaches 98% of the leader at 21% of the cost; 4 h budget; 13–40 images viewed [V] | github.com/vibeprevisbench/vibeprevisbench: **code Apache-2.0, annotations CC BY-NC-SA 4.0**, media not redistributed [V] | **8 CPU cores, 16 GB, no GPU**; Scene Check is "CPU only, no model API" [V] | **Yes**: Blender **5.2.2** [V] |
| **PhysCodeGym** (Oct 2026) | 156 video→Blender physical-process reconstructions (rigid 95, liquid 40, deformable 12, wind 9) | S_vis (SSIM, LPIPS, object acc) + S_phys (event, motion IoU, physical validity judged by an agent with Blender measurements and counterfactual re-simulation) | GPT-6-Astra (Codex) **S_tot 0.663** [V: arxiv.org/html/2610.17288v1] | ≤20 Blender launches; GPT-5.6-Sol 5.70M tok, $3.40/task; Astra $11.57 [V] | github.com/ShaoShuai0605/PhysCodeGym, code MIT [V] | Needs NVIDIA Container Toolkit [V] | No. Blender 4.0.2, GPU container [V] |
| **4DCodeBench** (Oct 2026) | Dynamic-scene inverse graphics as code | n.r. in abstract | "Static ability does not transfer to dynamics" [V: arxiv.org/abs/2610.03715]; ~10% of solutions use Blender physics [S: search snippet] | n.r. | github.com/4DCodeBench/4DCodeBench [V]; license ? | ? | ? |
| **SceneActBench** (Jul 2026) | 520 cases: layout, camera pose, articulation, reconstruction, dynamics, via MCP (`get_scene_info`, `execute_blender_code`, `render_scene_view`) | ADD-S, camera PE/AE, MPE, F@5%, MME/LE | Doubao Seed 2.0 Pro **Overall 50.2**; layout ADD-S 0.905 m; camera PE 4.8 m / AE 54.5° [V: huggingface.co/papers/2607.22393.md] | **11.4 tool calls/run** (Doubao) vs 39.1 (Opus 4.6) [V] | Links present, URLs not extracted [?] | n.r. | Headless Blender [V]; CPU ? |
| **VWE-Bench / VibeWorlding** (Aug 2026) | 6,828 world-editing queries over 323 worlds (verified + rubric tracks), MCP tools | Pass@1 with verifier: intent + **collision and grounding (height) checks** | VibeWorlder-30B-A3B (RL) **59.3% overall, 64.5% verified**; GPT-5.5 57.3%; SAGE / SceneWeaver backbones only 13.6 / 16.3% [V: arxiv.org/html/2608.15265v2] | n.r. | github.com/usail-hkust/VibeWorlding-Gym, HF `usail-hkust/VWE-Bench`; license n.r. [V] | Blender renderer, 5×1280×720 views/turn; Hunyuan3D for asset generation (GPU) [V] | Partly (retrieval-only) [?] |
| **SimWorlds / 4DBuildBench** (Jul 2026) | 50 dynamic scenes (cloth, fluid, rigid, particle, soft) | **MPR** (mechanism predicates, engine-state audit), **SPR** (spatial relations via BVH distance), VLM score | SimWorlds **MPR 0.87, SPR 0.89** vs VIGA 0.67 / 0.70 [V: arxiv.org/html/2607.01766v1] | ≤10 retries/stage; 70–120 min/scene; $ n.r. | dynsimworlds.github.io; license n.r. | **Apple M4, 16 GB** (no discrete GPU) [V] | Likely; Blender 5.1 [V] |
| **WorldAgent / AgenticSimBench** (Sep 2026) | 13 long-form physical-world prompts | Normalized max penetration, causal beat completion, … | Penetration **0.0415** (GPT-6 Astra + verifier); vs **Blender MCP** baseline, causal 0.408 vs 0.322 [V: arxiv.org/html/2609.33208v1] | n.r. | "Will release skills" | n.r. | ? |
| **LL3M** (2025) | Text→Blender asset, 6 agents | Errors/complex ops; qualitative vs BlenderMCP | BlenderRAG: errors **3.29→2.43**, complex ops 1.20→5.86 (17 objects) [V: arxiv.org/html/2508.08228] | ~4 min create + ~6 min auto-refine; 59% of user edits need 1 prompt [V] | project page only | n.r. | Blender 4.4 [V] |
| BlenderAlchemy / SceneCraft / L3GO / 3D-GPT | see R2 | CLIP / constraint score / human pref. | SceneCraft constraint score 88.9 vs BlenderGPT 5.6; BlenderAlchemy CLIP 28.2 [S-R2] | BlenderAlchemy 32 VLM calls/edit [S-R2] | ? | ? | ? |

### A2. MCP servers and game-engine agent evaluations

| Name | What / metric | Best number | Notes |
|---|---|---|---|
| **Blender Lab MCP** (official, Apr 2026; v1.0.3 Sep 2026) | Python API + docs access; Claude's "Blender" connector | No published eval of its own; used as the reconstruction harness in 3DHarnessBench [V] | projects.blender.org/lab/blender_mcp returned 403 to me; facts [S: mcpplaygroundonline.com] |
| **mcp-for-blender** (ex-blender-mcp, MIT, ~36k★) | ~10 tools incl. `execute_blender_code`, `look`, `get_scene_info`, asset search / generation | No formal eval. Used as the "Blender MCP" baseline in WorldAgent (loses on penetration and causal) [V] and SceneActBench-style harnesses | Socket without auth [S] |
| **CraftBench-UE** (Sep 2026) | 70 Unreal 5.8 tasks; deterministic build / Play-in-Editor / artifact checks, pass@1 | C++ all tasks: **87.9%** (MCP2) vs 77.9% file/shell baseline; Blueprint ≤62.9%; on paired tasks C++ beats Blueprint by **30–43 pts** [V: arxiv.org/html/2609.23142] | MCP2 has 3.99× the first-request input tokens; cost 1.8–2.7×; Windows + RTX 5080; not runnable here |
| **CEGame-Bench** (Oct 2026) | 50 games across Defold / Godot / Roblox / Unity / Unreal; executable play-test leaves | GPT-6 Astra **FF 65.0** vs engineer references 87.3; only **4% of runs fully solved** [V: arxiv.org/html/2610.26098v2] | Up to 295 steps and **65M tokens** per configuration |
| **3AGameFactory-GameBench** (Dec 2026) | 60 games, Unity / Godot / Three.js / UE5 | Opus-5.5 Mechanic 69.85%, Playability 100% [V: arxiv.org/html/2612.01413] | LLM judge (Sol 6.1) |
| ai-game.dev vendor tests (2026) | 12 tasks × 3 runs, headless graders, Opus 5.5 | Godot: Coding-Solo MCP 36/36 vs **no-server 35/36**; Unreal: MCP 35/36 vs no-server 33/36, median 143 s→23 s [S: ai-game.dev blog] | Vendor-authored. Optimized CLI cut tokens 60–83% [S] |

### A3. Scene layout and physical plausibility (numbers re-opened this session)

| System / bench | Collision ↓ | Stability ↑ | Out-of-bounds ↓ | Other | Source |
|---|---|---|---|---|---|
| **SceneSmith** (2026) | **1.2%** (Drake) | **95.6%** | **0.2%** | 71.1 obj/room; mean penetration 3.8 mm; ≥88% human preference vs every baseline; 8×L40S, GPT-5.2 | [V: arxiv.org/html/2602.09153] |
| **SAGE** (CVPR'26) | 1.9% | **99.9%** (Isaac; unstable = >0.2 m or >8° after 120 steps) | n.r. | 48.2 obj; Holodeck 22.0% / 63.8%; SceneWeaver 32.8% / 67.7% | [V: arxiv.org/html/2602.10116v2] |
| LayoutVLM (CVPR'25) | CF 81.8 | — | **IB 94.9** | PSA 58.8 (GPT-4o judged); in SceneSmith's eval: COL 25.9%, STB 19.4% | [V: arxiv.org/html/2412.02193v3; 2602.09153] |
| Holodeck / SceneWeaver / I-Design / HSM (in SceneSmith eval) | 12.3 / 12.5 / 3.0 / 20.6% | 31.9 / 37.3 / 60.8 / 45.2% | 0.8 / 0.0 / 4.3 / 5.5% | — | [V: 2602.09153] |
| **SceneEval** (WACV'26) | COL (mesh) | **Support is VLM-judged** | OOB | NAV, opening clearance; 500 prompts (100 hand-written); **MIT**; non-VLM metrics run without an API key | [V: github.com/3dlg-hcvc/SceneEval] |

### A4. CAD and motion (agentic metrics only)

| Name | Metric | Best | Tries / tokens | Release |
|---|---|---|---|---|
| **"Done Is Not Correct"** (Nov 2026), build123d | Silent failure (valid solid, claims DONE, fails a spec check); ECE of completion claims | Sonnet 4.6 tool-use **100% success, 0% silent, ECE 0.016**. Pooled across 4 models: silent **14.1%→3.2%**, success 64.1→77.6%, claim precision 64→96% [V: arxiv.org/html/2611.10063v1] | ≤4 turns; tokens/attempt 211 in / 735 out → 2,821 / 1,549 | MIT + CC BY 4.0, CPU |
| **Parametric CAD Bench v3** (Nov 2026), FreeCAD 1.1 | Harmonic mean of geometry and spec reward | Opus 5.5 + Claude Code **61.03%** [V: arxiv.org/html/2611.02659] | GPT-6 Astra $5.59 per score point, 14.4 min/trial | Apache-2.0 |
| CAD-Coder / CAD-Recode / CADmium | CD, IR, IoU (not agentic) | see R2 [S-R2]; CADmium TMLR'26 [S] | — | — |
| **DivDynBench** (3AGameFactory-Motion, Nov 2026) | 850 motion tasks; ground/self penetration (0.01–0.05 L), foot-slide ratio (0.05–0.30), floating, smoothness | Claude-ops5.5 + their skills **50.07/100**; humanoids 57.27 [V: arxiv.org/html/2611.30013] | 2.38 mean turns; **$0.047/case** | github.com/OpenDCAI/GameFactory-3A; **not scene-grounded** |

---

## B. Markers table: what defines SOTA today

| # | Marker | Definition (canonical source) | Current best published | Holder |
|---|---|---|---|---|
| 1 | **All-pass / Perfect rate** on verifiable rubrics | Share of tasks where every check passes | 42.2% (BlenderWorld); 69.9% single-shot, 85.6% with reviewer (3DCodeEdit) | GPT-6-Astra; GPT-6.1-sol + reviewer [V] |
| 2 | **Pass@1 with an executable verifier** (intent + collision + grounding) | VWE-Bench verified track | 64.5% verified / 59.3% overall | VibeWorlder-30B-A3B (RL) [V] |
| 3 | **Gap to human expert** | Same task, expert Blender user | Humans beat every VLM on all 13 BlenderGym metrics (placement CD 1.53 vs 8.32); game engines: best FF 65.0 vs engineer 87.3 | — [V] |
| 4 | **Scene collision rate** | % objects interpenetrating (mesh) | 1.2% (mean depth 3.8 mm) | SceneSmith [V] |
| 5 | **Scene static stability** | % objects not moving >0.2 m / 8° in sim (SAGE), or Drake static equilibrium | 99.9% (SAGE, Isaac); 95.6% (SceneSmith, Drake) | SAGE / SceneSmith [V] |
| 6 | **Out-of-bounds rate** | % objects outside the floor plan | 0.2% (SceneSmith); IB 94.9 (LayoutVLM) | SceneSmith [V] |
| 7 | **Dynamics / mechanism correctness** | Engine-state predicate pass rate (MPR) | MPR 0.87, SPR 0.89; PhysCodeGym S_tot 0.663 | SimWorlds; GPT-6-Astra [V] |
| 8 | **4D scene rule score incl. physical validity** | Re-run code vs hidden facts | Scene 70.0 / Overall 77.7 | GPT-6 Astra [V] |
| 9 | **Motion physical quality** | Penetration / foot-slide / floating thresholds | 50.07/100 (not scene-grounded) | Claude-ops5.5 + GameFactory-Motion [V] |
| 10 | **Interaction efficiency** | Turns, tool calls, output tokens per task | 45.6 turns / 79.1 calls / 84.5k out-tok at the top score (BlenderWorld); 11.4 calls/run (SceneActBench) | GPT-6-Astra; Doubao Seed 2.0 Pro [V] |
| 11 | **$ and wall time per task** | API cost; end-to-end latency | 3D object: $2.00 / 382 s (3DHarnessBench). 4D previs: GPT-6.1 Sol at 98% of best for 21% of the cost (range $0.73–$32.59). CAD: 14.4 min | Fable 5; GPT-6.1 Sol; GPT-6 Astra [V] |
| 12 | **Claim calibration / silent-failure rate** | P(valid ∧ claims done ∧ fails spec); ECE | 0% / ECE 0.016, CAD only. No 3D-world number exists. | Sonnet 4.6 + measured-geometry loop [V] |

**Expert-knowledge burden** has no standard metric. The best proxies are interface ablations at a fixed model: text C++ vs Blueprint +30–43 pts (CraftBench-UE) [V]; RAG docs −26% errors (LL3M) [V]; open models produce no executable code for >75% of BlenderGym geometry/material tasks [V].

---

## C. Runnable head-to-heads (our engine vs a raw-Blender agent)

Protocol for every head-to-head: same model, same harness (Claude Code / Codex as the papers use), arm A = our five tools (`world/ask/act/shot/tx`) + Blender bridge for export; arm B = Blender 5.x + official Blender Lab MCP (3DHarnessBench's baseline) or mcp-for-blender. Report the benchmark's own metric **plus** Pass@1/Pass@3, turns, tool calls, in/out tokens, $, wall time, and our independent physics verifier on both arms.

1. **VibePrevisBench, 94 script tasks first** (then the 23 continuations). It is the best fit: CPU-only (8 cores / 16 GB, no GPU), Blender 5.2.2, rule-based Scene Check with no API, and it covers people, timed actions, routes, cameras and physical validity, which are our motion and camera strengths [V]. *Adaptation*: the delivery is code that their sandbox re-runs, so our bridge must emit a self-contained bpy script that rebuilds the scene and baked animation. We must check that their delivery gates accept baked keyframes. *Effort*: ~1.5–2 engineer-weeks for adapter + gates; ~94×2 runs at ~$1–$5 each with a mid-tier model, ≤4 h cap each, so ~$400–$1,000 and days of CPU at `--parallel 4` (32 cores). *Published anchors*: Opus 5.5 74.1, GPT-6 Astra 77.7. *Pitfalls*: Screen Check needs a Gemini judge, so report Scene-only; annotations are CC BY-NC-SA, so research use only; their physical-validity check has a blind spot ("lifting floating people by 1 m costs 0.8 points"), so run our own verifier alongside it.

2. **SceneEval-100, non-VLM metrics + our stability/support verifier.** It measures physical plausibility of layouts. MIT; COL / NAV / OOB / opening-clearance run without an API key; it has converters for Holodeck/LayoutVLM/HSM outputs [V]. SceneSmith's COL/STB/OOB table gives published baselines to beat [V]. *Adaptation*: writer from our scene to their `scene_state` JSON (format still undocumented) + GLB export via the bridge; an asset source (Objathor/HSSD; check licenses, HSSD is non-commercial [?]). *Effort*: ~1 week. *Pitfalls*: SceneEval's *support* and *accessibility* metrics are VLM-judged (GPT-4o), so our physical support check is a genuine addition, not a duplicate. Room-scale assets are needed.

3. **BlenderGym placement (40) + lighting (40).** It has a human-expert reference and published one-shot / BlenderAlchemy / VIGA numbers. The metrics (PL, N-CLIP, CD) need no LLM judge [V]. *Adaptation*: import start `.blend` via the bridge → our `world`, edit with `act`/`tx`, export back, and render final metrics in Blender (not our path tracer) so renders match. *Effort*: ~1–2 weeks, mostly Blender-version porting (the Infinigen-fork installer, version unpinned) and import fidelity of procedural materials/lights. *Pitfalls*: public since Apr 2025, so leakage is likely; PL/CLIP reward pixel matching, not physics; per-table metric scaling differs between papers (check before comparing).

4. **(Optional, efficiency) BlenderWorld "architecture & interiors" + "rendering & simulation" subsets.** MIT, CPU Cycles supported, and it reports turns/tokens/tool calls for 13 models [V]. *Pitfalls*: Blender 4.2.10 (use a full binary, not `bpy`); score depends on GPT-5.6-terra judge (83% human agreement); GPU rendering in the paper, so CPU wall time is not comparable. Use it for tokens-per-Perfect, not absolute score.

Not runnable here: PhysCodeGym (NVIDIA container), CraftBench-UE / CEGame (Windows/Unreal/Unity licenses), SAGE / SceneSmith (Isaac/Drake + 8 GPUs; code/data release partial), VWE-Bench asset generation (Hunyuan3D GPU). 3DHarnessBench is runnable (Blender 5.1.2 headless), but object reconstruction is not our core.

---

## D. Gaps we could define a benchmark for (with evidence)

1. **Tries-to-pass under an independent physical verifier.** Agent benchmarks that report tokens/turns (BlenderWorld, 3DHarnessBench, VibePrevisBench, CEGame) check physics weakly or through judges: BlenderWorld physics criteria are judge-scored and its taxonomy lists floating parts but not interpenetration [V]; VibePrevisBench's check has a documented 1 m floating blind spot [V]. The physics-strong scene systems (SAGE, SceneSmith) report no tokens, tries or $ for the agent [V]. Nobody publishes *Pass@k vs tokens with a deterministic physics verifier*.
2. **Silent failure / claim calibration in 3D worlds.** The only measurement is CAD (14.1→3.2%) [V]. In 3D, agents claim success on erroneous output: in 1,377 of 2,582 VibePrevisBench runs with post-render comments the agent said its render matched, with error rates about the same as other runs [V]; a BlenderWorld verifier passed 150 mm when the part measured 102 mm [V].
3. **Scene-grounded character motion validity for agent-authored motion.** DivDynBench scores penetration and foot-slide but is not scene-grounded [V]; VibePrevisBench checks people only coarsely [V]; SceneActBench "dynamic" measures mover error, not contact validity [V]. No benchmark asks "walk this character up these stairs / around this table" with an exact contact and penetration verifier.
4. **One stability definition.** SAGE uses 0.2 m / 8° / 120 Isaac steps; SceneSmith uses Drake static equilibrium; VWE uses height checks; SceneEval's support is VLM-judged [V]. Holodeck stability ranges from 31.9% (SceneSmith eval) to 63.8% (SAGE eval) for the same method [V], which shows the metric is not portable.
5. **Interface ablation at fixed model and tasks.** Evidence that the tool surface matters is large but anecdotal: C++ vs Blueprint 30–43 pts, MCP2 3.99× input tokens (CraftBench) [V]; vendor CLI −60–83% tokens [S]. No 3D benchmark holds tasks and model fixed and varies only the tool surface (raw bpy-MCP vs high-level physical tools).
6. **CPU-only, deterministic, reproducible scoring.** Only VibePrevisBench is explicitly CPU-only and re-runs code in a fresh sandbox [V]. Most others need GPUs or LLM judges.

---

## E. Design ideas that measurably reduced tries or errors

| Idea | Effect (measured) | Source |
|---|---|---|
| Return **kernel-measured geometry** (bbox, volume, COM, features) without verdicts; forbid "DONE" until measured | Silent failures 14.1→3.2%; success 64→78%; ~4× tokens per attempt | [V: 2611.10063] |
| **Deterministic physics verifier in the loop** | Penetration 0.675→0.061 (GPT-5.6 Sol), 0.832→0.204 (Opus 5); SAGE physics critic collision 7.8→1.9% | [V: 2609.33208; S-R2 SAGE] |
| **Staged construction with per-stage deterministic verifiers** | MPR 0.87 vs 0.67, SPR 0.89 vs 0.70 (vs VIGA) | [V: 2607.01766] |
| **Separate reviewer naming unmet items** (not self-check) | 74.7→85.6% (GPT-6.1-sol); 27B model 37.2→50.3%; self-revision ≤0.6 rounds otherwise | [V: 3DCodeEdit] |
| **Render-inspect loop with memory, best-of-N** | +35% BlenderGym, +125% BlenderBench vs one-shot; bo4 > bo1 | [V: 2601.11109] |
| Exec-error retries | Executability 0.75→0.97, but shape quality barely moves | [V: 2606.01057] |
| **More images ≠ better** | Top-third image viewers only +0.8 pts; removing images −0.8 pts | [V: 2611.15789] |
| Richer 3D access (full scene) | Chamfer 0.015→0.002 but cost 3.9× and latency 2.5× (Opus 5) | [V: 2609.06535] |
| **RL on verified rewards** | 30B-A3B: 13.6→59.3% Pass@1, beats GPT-5.5 | [V: 2608.15265] |
| Plan-first efficiency | Same-tier score at 45.6 vs 158 turns | [V: 2610.23986] |
| Docs RAG / skill library | Errors −26% (LL3M) [V]; constraint score 64.5→88.9 (SceneCraft) [S-R2]; generated skill −31 to −63% tokens [S vendor] | — |
| Text surface over graph editor; lean tool schema | +30–43 pts C++ vs Blueprint; heavier MCP = 3.99× input tokens, 1.8–2.7× cost | [V: 2609.23142] |

Bottom line for us: the measured winners are deterministic, numeric, located feedback from the engine (not renders), verdict-free measurements before claiming done, staged verification, and lean text tool surfaces. These are the properties our `ask`/`tx` design already targets, and the field has no benchmark that scores them with tries, tokens and physics together (gaps 1–3).
