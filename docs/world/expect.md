# Track expect: queries that replace looking, expectations that persist

Status: in progress. Sections are filled as each deliverable is verified.

## 0. Research note (Step 0)


Access date for all sources: 2026-12-05. Every URL in "Sources" was opened for this note. Claims marked [unverified] come from search snippets or memory and were not confirmed in an opened primary source.

---

### 1. Design-intent capture and constraint inference in CAD

**What is known**

- **Sketch auto-constraining (learned).** SketchGraphs (Seff et al., 2020) has 15 million sketches from real CAD models, each with its ground-truth constraint graph. Its "autoconstrain" task predicts the constraints a human would have added, given only the primitives. The model was trained on 2.2 million sketches, limited to Point, Line, Circle and Arc and at most 16 primitives, with 50K held-out test sketches. It reports an average edge precision of 0.74, an average edge recall of 0.74 and an average F1 of 0.71. The test NLL is 0.495 bits per edge, against 6.09 bits per edge for a uniform choice among valid constraints.
- **Vitruvion (ICLR 2022)** factorises the problem into primitives first, then constraints conditioned on those primitives. In its constraint-model table (per-token perplexity / accuracy):
  - The uniform baseline scores 4.984 / 0.6%.
  - The SketchGraphs baseline has perplexity 0.246; no comparable accuracy can be computed for it.
  - The model trained on noiseless primitives scores 91.5% on a noiseless test set but only 68.6% on a noisy one.
  - The model trained with injected noise scores 90.3% (noiseless test) and 90.6% (noisy test).

  The point for us is that noise-robust training matters when the geometry comes from imprecise input. The noise here plays the role of float drift in a mesh. Vitruvion's combined sketch NLL is 85.3 bits per sketch, against 124.0 bits for the SketchGraphs generative baseline.
- **Commercial behaviour.**
  - Onshape's "Automatic Inferencing" adds horizontal/vertical, midpoint, parallel and coincident constraints while you draw, and holding Shift suppresses it. The page gives no tolerances.
  - Autodesk's research blog says Fusion's AutoConstrain uses a Transformer with a pointer network, and Classifier-Free Guidance to favour fully constrained results. The blog publishes no accuracy, fully-constrained rate or training-set size.
  - SolidWorks "Fully Define Sketch" behaviour: [unverified], no page opened.
- **Symmetry detection on meshes.** Mitra, Guibas and Pauly (SIGGRAPH 2006) pair local shape signatures and let the pairs vote in transformation space. Clustering, then a verification step, turns the votes into a symmetry graph. The paper gives a statistical-sampling guarantee on its success rate. The project page reports no timing or precision numbers. I did not open a source on pattern recognition for CAD features.
- **Assembly mate inference.**
  - AutoMate (SIGGRAPH Asia 2021) builds the first large-scale dataset of B-rep CAD assemblies and suggests mates with "72.2% accuracy" (abstract). The comparison figure of 46.3% for a discrete-geometry baseline appears only in search snippets [unverified].
  - JoinABLe (CVPR 2022) predicts joint axes between B-rep parts with 79.53% accuracy, close to a human baseline of 80%.

**What we take:** Inferred intent should be shown as ranked suggestions with confidence, not applied silently. Learned auto-constraining sits at about 0.74 precision/recall, and mate inference at 72 to 80% accuracy. That means roughly one in four guesses is wrong, so the agent should confirm each one before it becomes a stored expectation.

---

### 2. Runtime verification and incremental checking

**What is known**

- **Build systems à la carte** (Mokhov, Mitchell, Peyton Jones, ICFP 2018) defines the two properties we want.
  - Minimality (Definition 2.1): "A build system is minimal if it executes tasks at most once per build and only if they transitively depend on inputs that changed since the previous build."
  - Early cutoff: "When it executes a task and the result is unchanged from the previous build, it is unnecessary to execute the dependent tasks". Make and Excel lack it; Shake and Bazel have it.
  - Verifying traces support dynamic dependencies, minimality and early cutoff. Deep constructive traces cannot support early cutoff.
- **Salsa** (the Rust incremental framework):
  - It keeps one global revision counter that "is incremented" on each input set, and for each input it records the revision in which that input last changed.
  - A memoised query is reused if its inputs have not changed.
  - If a re-executed query returns the same value, Salsa "backdates" it, so dependents do not re-run. This is early cutoff.
  - "Durability" levels let it skip walking dependency edges when only low-durability inputs changed.
- **Adapton** (PLDI 2014) splits change propagation into two phases. It first dirties everything downstream of a change, then recomputes only what an observer demands. The abstract reports "reliable speedups" and says it "dramatically outperforms" prior incremental approaches. The specific figures I saw were 4× to 500× slowdowns for traditional incremental computation on switching patterns, and Adapton being 1.5× to 3.5× slower when every output is demanded. Those come from snippets only [unverified].
- **Incremental model-constraint checking.**
  - Egyed's Instant Consistency Checking for UML records which model elements each rule touched during evaluation. After an edit it re-runs only the affected rules. Across 29 models it needed "in average, less than 9ms evaluation time per model change". The worst case was under 2 seconds, and memory grew linearly (talk abstract).
  - Cabot and Teniente's incremental OCL evaluation uses structural events to limit which entities get re-checked [unverified, abstract not opened].
- **Incremental graph queries.** The Train Benchmark (Szárnyas et al., SoSyM 2017) compares 10 tools from four technology families. Incremental engines such as VIATRA Query are "well suited to continuous validation workload" but trade memory for speed: "The scalability of incremental tools is limited by memory constraints." Non-incremental tools take "well over 1 s for large models of 1M+ elements". Across technologies, revalidation times differ by up to 4 orders of magnitude.

**What we take:** Track dependencies for each expectation the way Egyed does: record what each check read. Then re-check only the expectations whose inputs changed, and use early cutoff when a recomputed geometric fact comes out the same. Plan for the memory cost of Rete-style caching. For "observed" facts that rarely change, a durability-like tier is cheap insurance.

---

### 3. Spatial question answering with and without images

**What is known**

- **SpatialEval (NeurIPS 2024)** poses each question with a text representation and an image representation, either of which is enough to answer it.
  - GPT-4o, text-only vs vision-only: Spatial-Map 0.616 vs 0.617; Maze-Nav 0.353 vs 0.410; Spatial-Grid 0.986 vs 0.833.
  - Vicuna-13B on text (0.39 / 0.23 / 0.46) mostly beats its vision counterpart LLaVA-1.6-Vicuna-13B on images (0.26 / 0.29 / 0.40).
  - The authors conclude that "multimodal models rarely surpass LLMs when relying on visual inputs".
  - Exact structured text gave the clearest win on the grid task.
- **Scene-graph QA.** GraphEQA on HM-EQA:
  - GraphEQA-GPT4o reaches 63.5% success, against 51.7% for the Explore-EQA baseline. GraphEQA-Gemini-2.5Pro reaches 67.0%.
  - In the ablations, scene graph only scores 13.6% and vision only scores 45.7%.
  - In open-world embodied settings, the graph helps as structure but does not replace perception. Our setting is a fully known synthetic world, which is closer to SpatialEval's text case.
- **Metric estimation from pixels is poor.**
  - SpatialRGPT-Bench counts an answer as a success if it falls within ±25% of ground truth. Results as success rate / absolute relative error:
    - GPT-4V direct distance: 29.7% / 0.92.
    - GPT-4V horizontal distance: 25.4% / 2.75.
    - GPT-4V direction: 43.9% / 69.9°.
    - The depth-aware SpatialRGPT-7B reaches 41.2% / 0.33 on direct distance.
  - SpatialVLM counts answers within 0.5× to 2× of ground truth. GPT-4V scores 0.0% and SpatialVLM 37.2%.
  - Q-Spatial Bench has 271 questions. It shows "an over 40-point gap between the two best performing models". The SpatialPrompt technique lifts Gemini 1.5 Pro, Gemini 1.5 Flash and GPT-4V by "over 40, 20, and 30 points".
- **Counting and low-level geometry.**
  - CountQA (over 1,500 QA pairs, 15 MLLMs): the top model reaches "a mere 42.9% accuracy". I did not find "BedBench".
  - "Vision language models are blind": four VLMs average 58.07% on trivial tasks such as counting line intersections. The best, Claude 3.5 Sonnet, reaches 77.84%.
  - BLINK: humans 95.70%, GPT-4V 51.26%, Gemini 45.72%.
- **Where pixels still win:** None of the papers I opened directly measures aesthetics, overall look and feel, or occlusion and silhouette judgments. My inference is that these stay image tasks, because they have no exact text representation. SpatialEval shows GPT-4o's vision input beating text on Maze-Nav, so images can help with path-like layouts [inference, not a measured claim].
- **Image token cost, Claude** (official vision page, accessed 2026-12-05):
  - The page says "Each patch is a 28×28-pixel block", so an image costs `⌈width / 28⌉ × ⌈height / 28⌉` visual tokens.
  - Standard tier: max long edge 1,568 px and max 1,568 visual tokens. High-resolution tier ("Claude 4.7 and later models"): 2,576 px and 4,784 tokens.
  - Worked examples on the page: 1000×1000 costs 1,296 tokens; 1920×1080 costs 1,560 (standard) or 2,691 (high-res).
  - The older rule "tokens ≈ width×height/750" does **not** appear on the current page [unverified as current].
- **Image token cost, OpenAI** (official images-vision guide, accessed 2026-12-05):
  - Tile models: "Tokens = base tokens + (tile tokens × number of 512px tiles)". GPT-4o and GPT-4.1 use 85 base and 170 per tile.
  - High/auto detail: first "Scale down to fit in a 2048px x 2048px square", then shrink the shortest side to 768 px, then count the 512 px tiles needed. Low detail costs base tokens only.
  - Newer patch models use `ceil(w/32)×ceil(h/32)` × a per-model multiplier, for example 1.2 for GPT-5.x and 1.62 for GPT-4.1-mini.
  - My calculation: a 1024×1024 image on GPT-4o at high detail is 85 + 4×170 = 765 tokens.

**What we take:** Answer geometric, metric and counting questions from the engine's exact state as text. That is cheaper than an image, and VLM pixel estimates miss ±25% on most distance questions. Reserve renders for appearance and aesthetic judgments.

---

### 4. Requirement-first workflows

**What is known**

- **LMBuild (2026)** compares three rounds of inspect-and-revise against adding explicit functional requirements to the prompt.
  - Revision gives "overall gains of only about 2%".
  - Explicit functional requirements grounded in Wikipedia improve "Functional-part completeness … by 10.3 points and physical operability by 12.0 points (p < 0.001)".
  - The authors conclude that "improving task specification can be more effective than increasing the revision rounds."
- **CADTests / CADTestBench (2026)** pairs 200 CAD programs with 5,937 tests.
  - In a human study, CADTests rank-score AUC is 0.928, against 0.663 for Chamfer distance and 0.665 for CLIP.
  - Test-guided generation with Claude-4.6-Sonnet: ReAct with no tests scores 0.580 / 0.715 pass rate (detailed / abstract prompts), and CADTests + Log scores 0.625 / 0.810. For GPT-5.2 the gains are flat to small: 0.480 → 0.515 and 0.695 → 0.700.
  - Image feedback did not help (0.480 vs 0.485 detailed) and adds tokens.
- **TiCoder (test-driven intent formalisation).**
  - The 2022 version, with Codex, raises pass@1 by 22.49% to 37.71% (MBPP) and 24.79% to 53.98% (HumanEval) with 1 to 5 simulated user queries.
  - The 2024 version reports "an average absolute improvement of 45.97%" across four LLMs within 5 interactions, plus a 15-programmer user study.
- **Tests as Prompt / WebApp1K:** 1000 challenges across 20 domains in which tests are both the specification and the check, evaluated on 19 frontier models.
- **MUSE (2026)** treats scene authoring as incremental requirement satisfaction with an Inspector agent.
  - On construction cases, All-Goal success rises from 37.9 to 80.7, and surface-constraint fulfilment from 35.0 to 92.6.
  - On the 240-case editing split: 49.6 All-Goal, 99.9 preservation rate, 0.6 unintended-change rate.

**What we take:** Ask agents to state expectations up front, as executable claims, before modelling. Then let the engine re-check them after every edit. The evidence suggests explicit specifications beat extra revision rounds, and preservation checks keep edits from breaking claims that were already met.

---

### Sources

1. https://platform.claude.com/docs/en/build-with-claude/vision (accessed 2026-12-05)
2. https://developers.openai.com/api/docs/guides/images-vision (accessed 2026-12-05)
3. https://arxiv.org/pdf/2007.08506 (SketchGraphs)
4. https://arxiv.org/pdf/2109.14124 (Vitruvion)
5. https://cad.onshape.com/help/Content/inferencing.htm
6. https://www.research.autodesk.com/blog/using-ai-to-power-autoconstrain-in-fusion-automated-sketching
7. https://graphics.stanford.edu/~niloy/research/approx_symmetry/approx_symm_sig_06.html (Mitra et al. 2006)
8. https://arxiv.org/abs/2105.12238 (AutoMate)
9. https://arxiv.org/abs/2111.12772 (JoinABLe)
10. https://www.microsoft.com/en-us/research/uploads/prod/2018/03/build-systems-a-la-carte.pdf
11. https://salsa-rs.github.io/salsa/reference/algorithm.html
12. https://docs.rs/crate/salsa/0.26.1/source/book/src/overview.md
13. https://drum.lib.umd.edu/handle/1903/14708 (Adapton tech report abstract)
14. https://www.talks.cam.ac.uk/talk/index/9284/ (Egyed, instant consistency checking)
15. https://pmc.ncbi.nlm.nih.gov/articles/PMC6132656/ (Train Benchmark)
16. https://arxiv.org/html/2406.14852v2 (SpatialEval)
17. https://arxiv.org/html/2412.14480v2 (GraphEQA)
18. https://arxiv.org/html/2406.01584v3 (SpatialRGPT)
19. https://arxiv.org/html/2401.12168 (SpatialVLM)
20. https://arxiv.org/abs/2409.09788 (Q-Spatial Bench / SpatialPrompt)
21. https://arxiv.org/abs/2508.06585 (CountQA)
22. https://arxiv.org/abs/2407.06581 (VLMs are blind)
23. https://arxiv.org/abs/2404.12390 (BLINK)
24. https://arxiv.org/pdf/2610.04292 (LMBuild)
25. https://arxiv.org/html/2605.07807v1 (CADTests)
26. https://arxiv.org/abs/2208.05950 (TiCoder 2022)
27. https://arxiv.org/abs/2404.10100 (TiCoder 2024)
28. https://arxiv.org/abs/2505.09027 (Tests as Prompt / WebApp1K)
29. https://arxiv.org/abs/2606.14168 (MUSE)
