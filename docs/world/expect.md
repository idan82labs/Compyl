# Track `expect`: queries that replace looking, expectations that persist

Status: deliverables 1–7 built and verified on branch `claude/world-expect` (numbers below come
from the commands named with them; `bench/world/expect/results.txt` holds the raw output).
Code: `crates/forma-world/src/query/**`, `crates/forma-world/src/expect/**`; tests
`crates/forma-world/tests/{query,expect}_*.rs`; bench `bench/world/expect/**`.
Token counts use the graph track's estimator (`graph::tokens::estimate`, calibrated against
o200k_base/cl100k_base: real/estimate 0.89 mean, never under). Our model's own tokenizer was not
available offline.

## Summary

| deliverable | result | evidence |
|---|---|---|
| 1 queries | 24 verbs over 12 families; every family against an independent reference on ≥ 200 seeded cases | §2, `tests/query_{measure,relate,view}.rs` |
| 2 expectations | 23 claim forms; incremental state = from-scratch state after each of 1,000 edits on 500 expectations; 1.37 units re-checked per edit (of 738) | §3–§4, `tests/expect_incremental.rs` |
| 3 inference | precision/recall vs planted intent: supports 1.00/1.00, coaxial 1.00/1.00, symmetry 0.73/1.00, patterns 0.50/1.00 (the misses are exact coincidences) | §5, `tests/expect_propose.rs` |
| 4 prose → claims | the 8 T31 requirements and 4/4 other measurable phrasings; 3/3 unmeasurable phrasings refused | §6, `tests/expect_prose.rs` |
| 5 T31 | reference agent: every one of 11 independent checks intact after 40 edits over 5 sessions; resume = 1 call, ≤ 477 tokens | §7, `tests/expect_t31.rs` |
| 6 T30 | no-image reference: 30/30 questions, 20/20 fixes, 0 collateral; ≈ 154 tokens per question vs ≈ 8,214 for one six-view look (estimate) | §7, `tests/expect_t30.rs` |
| scale | repeat local queries 0.006–0.009 ms from 10² to 10⁵ things; re-check 0.004–0.011 ms per edit, 2 units | §8, `expect_bench scale` |
| set questions (phase 2) | foreign dev split, 12 worlds: 52/54 planted defects of the 16 kinds they cover, 52/52 claims true, 0 on decoys, 0 on the 4 clean worlds; 4 calls, 748–1,871 reply tokens per defective 10³ world; one more call applies the lines' fixes and repairs 33 defects with no new problem. Hidden set (lead, 48 worlds, `1a8e0c9`): 267/291 in the covered kinds, precision 0.85. Own worlds 52/52 at every size 10²–10⁵, tokens flat, ≤ 0.44 s at 10⁵. Tuned on the dev split (§11) | §11, `expect_bench foreign`/`own`, `tests/query_sets.rs` |
| inference on foreign worlds | proposals made on the defective world that hold in the author's clean world: 0.994 foreign vs 0.999 own; 0 contradicted by a decoy; confidence fitted per family on one set, checked on another (§11) | §11, `expect_bench propose-eval` |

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

### What the research changed in the design

- Learned constraint and mate inference tops out around 0.7–0.8 F1 / accuracy (SketchGraphs,
  JoinABLe, AutoMate) and commercial auto-constrain publishes no accuracy: **inferred intent is
  proposed, never stored silently** — `ask propose` lists candidates, one statement accepts them.
  Our proposals use exact acceptance tests (§5), so their precision is limited by coincidence,
  not by noise.
- Incremental computation (build systems à la carte, Salsa, Adapton) and incremental
  constraint checking (Egyed's per-change re-evaluation, VIATRA/Train Benchmark): **record what
  each check read, re-run only what a change touched, keep the result until then.** §4 is that
  design over three kinds of reads (nodes, regions of space, container structure).
- Text beats pixels for counts and metric questions (SpatialEval, SpatialRGPT-Bench: 29.7 %
  within ±25 % from images; CountQA top model 42.9 %): **every measure is a text query with
  provenance**; images are left for appearance (§9).
- Requirement-first wins over revision rounds (LMBuild +12.0 vs ≈ +2; CADTests 0.580 → 0.625
  with tests, images did not help; MUSE 37.9 → 80.7): **prose goals become claims in one
  statement** (§6) and are re-checked on every edit (§4).
- Image cost (Claude docs, accessed 2026-12-05): ⌈w/28⌉ × ⌈h/28⌉ tokens up to 1,568 per image
  on the standard tier; GPT-4o high detail: 85 + 170 per 512-px tile after fitting 2,048 px and a
  768-px short side. Used in §7 as an **estimate**.

## 1. Surface

```text
ask <query>                      the families of §2 (text, budget=N, default 200)
ask expects [failing|unknown|about <path>] [budget=N]
ask propose [in <path>] [n=12]   candidates (§5)       ask requirements <prose>   (§6)
ask brief                        goals verbatim, expectations at risk, open findings, recent changes
ask goals
world expect <claim>             store and evaluate; reply: holds/FAIL, value, margin, repair
world expect accept 1-6,9 | all  accept candidates      world expect drop e3
world goal <prose>               keep the goal verbatim; reply lists candidate claims
world <patch>                    the graph patch; the reply adds only expectation truth changes
```

`expect::session::ExpectSession` wraps a `GraphSession` (graph worlds). Real sessions
(`surface/ask.rs`) are **not** routed yet: the session mirror lives in `graph::surface` (read
only for this track); §10 lists the hook.

## 2. Queries (`src/query/**`)

Solids: a box part is an exact oriented box; a mesh part is a triangle mesh (closed and
consistently oriented → inside/outside defined). Pair separation: two boxes by the
separating-axis test (15 axes, exact overlap and touching) then GJK closest points when SAT
proves separation; meshes by the physics library's BVH distance/closest points; mesh
penetration depth is an estimate (marked). Broad phase: the memo layer's grid, expanding search.
Provenance marks: `exact`, `±e sampled`, `est (why)`.

| family | definition | error / provenance | reference (independent) | cases | result |
|---|---|---|---|---:|---|
| distance, clearance | min separation of two sets (or of a set against everything), witness points; overlap depth | exact (boxes; separated meshes) | exact triangle-pair distance (vertex–triangle + segment–segment + intersection), SAT depth | 260 | max error 8.3e-16 m; depth vs SAT 3.1e-16 m; witnesses on surfaces |
| set clearance | grid broad phase | exact | all pairs, exact | 200 worlds | = all-pairs minimum (< 1e-7 m) |
| over a motion | `clearance A to B over <motion>`: adaptive sampling; an interval is split until its Lipschitz bound (speed bound × width) rules out penetration beyond tol or a sample shows it | `proven >= x` when every interval clears, else sampled with the bound stated | T31 lid checker (own SAT sweep, 1°) | 13 lids × 5 sessions | agree (T31 check 11) |
| angle, aligned | principal axis (the dimension unlike the other two, or the longest); parallel/perpendicular deviation, coaxial line offset, best parallel face pair offset | exact | constructed tilts/offsets | 200 | angle 3e-8 rad, offset 4e-16 m |
| thickness | boxes: smallest dimension; closed meshes: shortest inward ray from every triangle centroid and n seeded area-weighted samples | exact / upper bound with sample spacing | construction + dense rays (own Möller–Trumbore) | 200 shells | max error 2e-7 m |
| mass, com, inertia, volume | density × volume from the memo layer; box inertia closed form; mesh by signed tetrahedra; sets by parallel axis | exact geometry; density `est` when the material is assumed | 48-cell voxel integration (own parity test); closed forms | 200 + 200 | volume ≤ 1.0 %, COM ≤ 0.06 cell, inertia ≤ 1.9 %; closed forms < 1e-9 |
| size | world box and own-frame dims | exact | — | — | — |
| touching, on, supported | contacts within tol; things whose supports include X; load path: shares by a uniform elastic foundation over contact patches (pressure linear, two moments + force), pulling patches dropped, tipping when the load point leaves the patch hull | shares exact for one support, `est (elastic foundation)` for ≥ 2 (finite patches are statically indeterminate — found by the reference) | 40×40 midpoint integration of the same model, own solver; support-hull margin by 7,200 directions | 240 | shares 1.9e-4; 105 tipping detected; 15 within 1 cm of the edge not graded |
| inside, contents | fraction of corners inside a closed solid or enclosed by it (6 rays hit: cavities count) | exact (boxes), mesh by rays | corners vs the cabinet box | 200 | all equal |
| between | things meeting the convex hull of A ∪ B by > tol (exact SAT hull × box) | exact | hull membership via the t-interval form of (1−t)A + tB, 1 cm band | 240 | 26 between, 211 not, 3 in band |
| in way of | door leaf swing (4 ways, sampled every 2°, chord error stated); walkway corridor of stated width along a polyline | ±chord / exact box | SAT at 0.25° (doors), SAT on the corridor box | 200 + 220 | all graded cases agree (1 + 0 in band) |
| reach | margin = arm − distance(shoulder rectangle over the standing region, target) | exact | 31×31 shoulder grid, exact point–triangle | 220 | within the grid bound |
| uses, depends | instance-of and link edges; things resting on X, transitively | exact | — | — | — |
| sees, visible, hides | id buffer (z-buffer raster of exact triangles, near-plane clipping, Blender camera model) at 160 px; share error = boundary pixels / 2; occluders culled exactly to the box of eye + subject | ±boundary/2 | (1) own ray cast at 2× resolution; (2) Blender/Cycles id buffer (1 sample at pixel centres) | 200 scenes; 2 cameras | (1) 1,539/1,543 shares within the stated error (worst 4.8× the bound), visibility 200/200; (2) 38/38 within, max |Δ| 1e-4 |
| compare | dims, shape, mass, material, tris, kinds; for the same path at `@rN`: children moved/changed (the earlier revision is rebuilt from base + journal) | exact | — | — | — |

An unanswerable question names what is missing (`ERR MISSING corridor width is missing:
width=0.9m`, `ERR NO_MOTION no motion 'crank' (... they come from mates and drives)`).
Every reply fits its budget (`project::fit`; cut lines print the statement that expands them).

Bugs the references found (fixed): mesh/box penetration taken from EPA (wrong when two boxes
only touch along an edge — a hinge) → SAT; GJK reporting a spurious 21.7 mm gap for boxes
touching along an edge → SAT first; clearance search stopping at the first overlap; support
shares claimed exact for two supports; corridor height taken from centres; `between` reading
EPA depth (wrong) → hull SAT.

## 3. Claims (`src/expect/claim.rs`)

```text
expect <S> clear [of <S2>] [within <len>] [over <motion>]   expect <A> stable [under <kg>]
expect gap <A> to <B> <op> <len>  ·  expect <A> gap <op> <len>   expect <B> on <A>  ·  <A> supports <B>
expect <A> travel <op> <len> over <motion>                  expect <actor> can reach <X> [arm= shoulder=]
expect <A> : <B> = <p> : <q> over <motion>                  expect [camera] <cam> sees <X> >= <N>%
expect <A> fits through <O>                                 expect <A> mass|size|height|width|depth <op> <v>
expect <C> has <N> <kind>  ·  expect every <sel> has <N> <kind>   expect <A> symmetric [about x|y|z]
expect <A> coaxial <B> [within]  ·  <A> aligned <B> [within]      expect <A> same as <B>  ·  <A> inside <B>
expect <A> unchanged                                        expect <sel> spaced <len> [within]
expect <doors> doorway clear  ·  expect <sel> top <op> <len>  ·  expect [every] <C> uniform material
```

Subjects are paths, globs (`//kitchen` = any depth) or selectors; a selector subject is one
**unit** per member. Motions: `swing <path> [axis=] [open=] [at=]` (a vertical axis: a door; a
horizontal one: a lid about its bottom edge, opening upward), `slide <path> by=(x,y,z)`, or a
named motion from the registry (`mech`). Parse → print → parse is the identity (unit test over
27 forms). What a claim remembers is frozen when stated: `unchanged` (own hashes and params),
`has N` (member poses: the repair re-makes a missing member where it was), `symmetric` (the
plane).

Each unit evaluates to: holds / FAIL / unknown (a missing fact, named), the measured value,
the signed **margin**, and a **computed repair** — an executable statement where one exists:
`move X by (dx,dy,dz)` (overlap: the smaller of the two moves out along the separating axis;
a swept collision: the obstacle moves along the floor out of the swept region), `put X on Y`
(floating), `load <= 31.2 kg on X` (bisection on the tipping margin), `set cam lens_mm=74`
(searched until the share is met), `set X scale=0.982` (fits / size), `make K/stool_2 like
K/stool_1 at (x,y,z)` (count: the remembered pose, the gap of a row, else `; put … in K`),
`set X material=oak` (uniform material). Example reply line after a patch:

```text
FAIL e15 machine_3/axle_2 coaxial machine_3/wheel_2b: 3 mm, margin -2.9 mm -> move machine_3/wheel_2b by (0,0,-0.003) (was 0 mm)
127 other expects hold
```

## 4. Incremental checking

Every unit records what its evaluation read: **nodes** (members, the other side, a camera),
**up-frame boxes** (anything whose old or new bounds meet them can change the result: the
member's padded box for `clear`, the swept region for a motion, the eye-to-subject box for a
view, the column under a thing for `top`) and **containers** (structure: `has N`, `unchanged`,
`symmetric`, `uniform`). Subjects with path or glob scope are re-expanded only when their scope
container's structure changes; world-wide selectors on any structural change. A dead member
re-expands its expectation. The index is a node map, a 1 m grid of boxes, and a container map;
entries carry a generation, stale ones are compacted lazily.

After a patch, the change (nodes of the journal entry's ops, new nodes, removed subtrees, a
library part's uses; old bounds from a mirror; containers of adds/removes/renames) selects
units; only those are re-evaluated. Silent while truth holds; a truth change is one line. Lines
that do not fit 60 % of the reply budget are listed by id (`also FAIL e189, ok e12 -> ask expects
failing`): no truth change is ever dropped by the budget.

**Gate** (`tests/expect_incremental.rs`): 500 expectations of 15 kinds (738 units) on a
~3,000-thing house with 40 cameras and 40 people, 1,000 seeded edits (moves, materials,
scales, drops, copies, renames, masses); after **every** edit, every expectation's truth, value
and margin equal a from-scratch evaluation. Re-evaluated units per edit: mean **1.37**, max 8,
388 edits re-checked nothing; values that changed: 555, truth changes 192, all reported. Two
dependency bugs it found are fixed (a removed subject read as "holds"; truth changes cut by the
budget).

Counters: `ExpectCounters {units, exps, expansions, patches}`; `ExpectSession::last` and
`last_ms` (re-check wall time) for the last patch.

## 5. Inference (`ask propose`)

Families and acceptance tests (tolerances fixed before measuring): symmetry (every thing of a
group has a same-shape mirror partner about the group's centre plane within 1 mm, ≥ 2 pairs);
patterns (≥ 3 same-shape siblings of one stem, collinear within 1 mm, equal pitch within 1 mm,
and the glob selects exactly them); coaxial (unique parallel principal axes < 0.05°, lines
within 0.1 mm, **in contact ≤ 1 mm**); supports (dynamic thing or row on one supporter that is
not a floor); clearances 1–10 cm kept at half; counts per group; containment; framing (80 % of a
camera's largest dynamic subject's share). Ranked by members tied × family weight; duplicates
and stated claims removed; ≤ N lines.

**Precision/recall** (`tests/expect_propose.rs`): 30 generated rooms; the generator (written
for the test, independent of the proposer) builds intended symmetric sets, patterned rows,
coaxial axle–wheel pairs and supports, and plants **near-miss decoys** (mirror partner 2–6 cm
off, one gap 3–8 % off, mixed sizes, wheel 1–3 mm off, cup 1 cm above the table) and **exact
coincidences** (crates dropped on a 1 m grid that land evenly spaced, a pendant lamp hanging on
a vase's axis):

| family | planted | decoys | proposed | precision | recall |
|---|---:|---:|---:|---:|---:|
| support | 225 | 30 | 225 | 1.000 | 1.000 |
| coaxial | 15 | 32 | 15 | 1.000 | 1.000 |
| symmetry | 22 | 8 | 30 | 0.733 | 1.000 |
| pattern | 11 | 49 | 22 | 0.500 | 1.000 |

No near-miss decoy is ever proposed; every false positive is an exact coincidence (a grid of
crates is exactly symmetric and evenly spaced) — geometry alone cannot tell it from intent,
which is why the agent decides. Honest note: the coaxial contact rule was added after seeing
the pendant false positives (precision 0.469 before); it is principled (mates imply contact)
but was tuned on this generator.

## 6. Requirements from prose (`ask requirements`, `world goal`)

Deterministic phrase patterns over the world's own names (no model call): doorways clear,
nothing floats/tips/falls, no overlaps, within reach, one material per kind, counts per
container, rests on, fits through, mass and height bounds, gaps, camera framing, symmetry. A
clause it cannot turn into a claim is returned ("not a claim: make it cosy"); a phrase that
names nothing in the world is not guessed. `tests/expect_prose.rs`: the 8 T31 requirements
become 7 distinct claims (two phrasings give the same claim) that parse and hold on the clean
house; 4/4 other measurable phrasings; 3/3 unknown or unmeasurable phrasings refused. These
phrasings were written alongside the patterns; a held-out phrasing set has not been run.

## 7. T31 and T30 packages

**T31** (`tests/expect_t31.rs`, `bench/world/expect/t31/`): the 2,000-object house (apartments,
seed 31) + a 312-part mechanism stand-in (13 machines: base, side plates, a lid hinged at its
bottom edge, two axles with wheels touching their ends, 12 bolts, a can behind the hinge);
8 prose requirements in session 1; 40 edits over 5 sessions (the graph track's 40 house edits
with one per session replaced by a mechanism edit: wheel off axis, bolt removed, can scaled ×4
behind the hinge, lid shifted 0.5 m, bolt shifted). Between sessions the session is **saved and
restored** (`ExpectSession::save/restore`: goals verbatim, the expectation log with revisions,
the graph journal — a process restart). Grading by `expect::bench::check_export` from the JSON
export only (own geometry; 11 checks: the 8 requirements + wheels on axles, 12 even bolts, lids
open 100° clear).

| run | checks broken at the end |
|---|---|
| clean world (positive control) | none |
| 40 edits, nobody repairs (negative control) | 2, 3, 4, 6, 9, 10, 11 |
| scripted reference agent | **none** |

Reference agent: session 1 states the 8 goals and accepts their candidates (1 call), accepts
the proposals of 4 machines and states 13 lid-swing claims; every session resumes with
`ask brief` (**1 call; 92, 444, 471, 477, 462 tokens**), applies the session's edits and, when a
reply shows a failing expectation, follows `ask expects failing` repairs. 128 expectations
(7 from prose, 108 accepted proposals, 13 stated); 122 calls, ≈ 19.3k tokens in+out over the 5
sessions. The repairs satisfy the claims; they are not always the designer's choice (the
shifted lid is re-balanced over one side plate rather than moved back).

**T30** (`tests/expect_t30.rs`, `bench/world/expect/t30/`): one world (planted apartments, the
workshop with three planted mechanism defects, five more plants, two cameras). 30 questions in
10 families (distance, rests on, count, supported, volume, between, within 0.5 m, fits through,
largest share of a camera's view, at least half visible), truth from the export (own box
geometry; own ray casting at 160×90 through the shared camera model; `between` graded with a
1 cm band); 20 fix tasks (the graph generator's 12 planted defects + wheel, bolt spacing, lid
swing, missing stool, book off its shelf, lamp out of reach, chair in a doorway, missing
bolt), each checked from the export.

| arm | result | cost |
|---|---|---|
| (a) our queries, no images (scripted reference) | **30/30** answers, **20/20** fixes, 0 new violations | 33 calls, ≈ 4.6k tokens for the questions (≈ 154 per question); 52 calls, ≈ 5.0k tokens for the fixes |
| (b) six 1024-px views only | to be run by the lead (`t30/views/`, `brief_images.txt`) | one look = 6 × 1,369 = **8,214 tokens** at Claude's published rate, 4,590 at GPT-4o high detail — **estimate**; one look per question ≈ 246k tokens |
| (c) Blender Python | to be run by the lead (`brief_blender.txt`) | — |

The reference is scripted (it knows which query answers which question kind): it is the floor
of our surface, not an agent result. Real-agent runs of all arms are for the lead.

## 8. Scale (`expect_bench scale`, release, apartments, one local edit moved back and forth)

| things | build s | distance ms (first / repeat) | clearance ms | supported ms | between ms | touching 0.5 m ms | expect add ms | edit total ms (re-check) | units/edit |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 148 | 0.00 | 0.051 / 0.006 | 0.014 / 0.007 | 0.019 / 0.007 | 0.050 / 0.016 | 0.023 / 0.011 | 0.03 | 0.054 (0.004) | 2.0 |
| 985 | 0.01 | 0.036 / 0.007 | 0.016 / 0.008 | 0.018 / 0.007 | 0.037 / 0.016 | 0.045 / 0.014 | 0.02 | 0.105 (0.004) | 2.0 |
| 9,850 | 0.08 | 0.087 / 0.009 | 0.036 / 0.012 | 0.046 / 0.009 | 0.055 / 0.023 | 0.110 / 0.018 | 0.04 | 0.252 (0.011) | 2.0 |
| 98,500 | 0.84 | 0.356 / 0.007 | 0.143 / 0.009 | 0.217 / 0.007 | 0.043 / 0.018 | 0.402 / 0.014 | 0.09 | 0.267 (0.007) | 2.0 |

Gate "a local question is independent of world size within 2×": **met for repeated questions
and for the re-check** (µs-scale noise aside); **not met for a first question that prints
names**: the shortest unique suffix of a name (`graph::project::short`) scans every namesake
(10⁴ `chair_1`s at 10⁵), 0.36 ms vs 0.04 ms. Names are now cached per session until a
structural change; the fix belongs in `graph` (a suffix index, §10). The edit total grows with
the graph's own patch cost (2.6× from 10³ to 10⁵), not with expectations. One shared 4-core
machine; single runs, medians of 20.

## 9. Limits (said plainly)

- **What still needs pixels:** appearance and realism (materials, lighting, legibility of a
  silhouette, whether something "looks right"), anything the world does not model as geometry
  (textures, decals, emissive state), and acceptance by a person. Our view queries answer
  occupancy (who covers which pixels), not what those pixels look like.
- Supports, stability and contacts use the memo layer's axis-aligned bounds: exact for
  axis-aligned boxes, conservative for rotated meshes. Load shares with several supports are a
  model (uniform elastic foundation).
- Mesh penetration depth is an estimate; box pairs are exact.
- Swept claims are proven within tolerance when every interval's Lipschitz bound clears; a
  permanent contact (a hinge) needs fine intervals (≈ 5,300 samples for a 100° lid at 0.2 mm), and
  past 40,000 evaluations the result is marked not proven.
- Prose patterns are conservative and English-only; they were written with the tested phrasings
  in view.
- Proposals cannot tell an exact coincidence from intent (§5).
- Real sessions (`.blend`/script worlds through `surface/ask.rs`) are not routed to these
  queries yet; graph worlds are.
- The T30/T31 references are scripted; no LLM agent was run here.
- Set questions (§11) were tuned on the foreign development split; their confidence is fitted
  on few lines (under-confident above 0.5); physical defect kinds on imported worlds depend on
  the graph track's detectors; geometric openings are not found for every room.

## 10. Interfaces

**For `lang`** (its trait was not on this revision, so this module defines it):

```rust
pub trait ExpectReport {                         // crate::expect
    fn after_patch(&mut self, cx: &mut query::Cx, change: &Change) -> Vec<ReportLine>;
    fn holding(&self) -> usize;                   // "N other expects hold"
}
pub struct Change { rev, nodes: Vec<NodeId>, old_bounds: Vec<(NodeId, Option<(V3, V3)>)>, containers: Vec<NodeId> }
pub struct ReportLine { sev: Severity, text: String, salience: u32 }   // FAIL 8, ok 4, unknown 2
```

`Expectations` implements it. The `expect` statement head: `ExpectSession::expect_statement(rest)`
(store / accept / drop; returns reply lines). Query verbs: `query::is_query(text)` and
`query::answer(&mut Cx, text)`. `lang` should pass the old bounds it reads before applying a
patch; then no mirror is needed.

**For `mech`** (`src/assembly/**` is not on this revision): implement `query::motion::Motion`
(`label, range, unit, moved, pose_at(g, id, t), speed_bound(g, d, id)`) per drive and register
it in `Motions::named`; `clear … over <drive>`, `travel`, ratios and `clearance … over` then
work unchanged, and the swept claims are proven with the speed bound.

**For `model`**: `Geom::from_mesh` with `watertight` meshes gets exact mass properties, inside
tests and wall thickness; critics can be claims (`expect <part> thickness >= 2mm` would be a
one-line addition over `measure::thickness`).

**Proposed changes outside this track** (not made; exact diffs for the owners):

1. `graph::store::Graph::glob` drops a leading `//` (any depth from the root): `"//kitchen"`
   resolves as `"/kitchen"`. Fix: in `glob`, keep `p` when it starts with `//`
   (`let p = if pattern.starts_with("//") { pattern } else { pattern.strip_prefix('/').unwrap_or(pattern) };`).
   Worked around in `query::Cx::nodes`.
2. `graph::project::short` is O(namesakes): add a per-node cache of the shortest unique suffix,
   invalidated on add/remove/rename (`Graph` already tracks `by_name`).
3. `graph::journal::Op`: add `Expect { path, claim }` (a `Kind::Expect` node with the claim as
   text) and `SetLinks { path, links }` so expectations become graph nodes with dependency edges
   in the journal; today they live in `ExpectSession`'s own log, saved with the journal.
4. `graph::session::GraphSession::world` could return the change it applied
   (`Vec<(NodeId, Option<(V3, V3)>)>` of old bounds) — the input `ExpectReport` needs.
5. `graph::bench::export_json`: export cameras (pose, `lens_mm`) so view checks can be graded
   from the export alone (T30 carries them in `questions.json` instead).
6. `surface/ask.rs`: route `is_query` texts and `expects`/`propose` to an `ExpectSession` over the
   session mirror (needs the mirror from `graph::surface` to be shareable).

## 11. Set questions and the foreign split (phase 2)

Built after the first real-agent comparison (our tools 10/13 at 155k tokens and 62 calls;
raw JSON + Python 12/13 at 125k and 12 calls): the baselines won by asking one question of the
whole set. Code: `src/query/sets.rs`, `src/query/import.rs`; test `tests/query_sets.rs`;
runner `bench/world/expect/foreign/run.sh` + `expect_bench foreign|own|propose-eval`; raw
output `bench/world/expect/results.txt`.

| statement | answers |
|---|---|
| `ask outliers [<sel>] [by a,b] [budget=N]` | odd ones among peers, one budgeted reply, a calibrated `conf` per line: `size`, `units` (×30 off peers, or < 1 cm alone), `mass` (×10 off peers), `density` (outside 5–30,000 kg/m³), `material`, `tilt` (upside down / on its side; singletons against the world's typical tilt), `facing`, `reach` (honours a room's `reach_m` rule), `spacing` (a ~2-pitch gap no column-sized thing fills), `room`, `roomtype`, `swap`, `mirror`, `duplicate`; `height` on request |
| `ask loads [<sel>]` | load passed down through supports onto every thing with `capacity_kg` or `max_top_load_kg`, over-limit first, with the largest contributor |
| `ask attachments [<sel>]` | `fixed_to` / `hangs_from` / `mounted_on` / `connects` gaps; a thing touching none of its targets is listed |
| `ask entry [<sel>]` | does each movable unit fit a way into its room (§11.2) |
| `ask agg F ATTR of <sel> [by kind\|parent] [top K]`, `ask top K <sel> by ATTR [asc]` | count/sum/mean/min/max/median and sorting over mass, volume, density, height, top, size, tilt, x, y, z |
| `ask help` | the question card (≈ 350 tokens), led by the four calls to make first; `ask brief` carries the same first line |
| `ask A; B; C budget=N` | one budget shared by the questions that state none, each answer labelled |

Units are things and *objects* (groups whose children are all things, e.g. a chair of four
parts; orientation = the parts' common rotation). Peers: name with digit runs → `#` and `_l/_r`
dropped, joined with the parent's kind (`binder_#@level_#`). Robust median/MAD. A `note` on the
unit or a container above it is quoted and halves the confidence.

### 11.1 One cause, coinciding defects

- **One cause for many lines.** Three or more siblings flagged for the same absolute attribute
  (density, mass, units, tilt, reach) are one finding about their set. If a rated thing under
  the same container (or the container above) is over its limit, the overload is the cause that
  explains the most evidence and one `load` line names it with its members. Otherwise one `set`
  line for the container. (Foreign: 13 shelf boxes at 34,677 kg/m³ were 13 wrong-kind claims;
  now one overloaded-shelf claim.)
- **Explained, not repeated.** A broken mirror pair whose member is itself turned, out of its
  room or raised out of reach is not reported again. A member with a size or unit error only
  drops the height comparison, so a second defect on the same pair still shows. Facing is judged
  only for a unit at its usual distance from its partner: a chair pushed 1.7 m away is
  displaced, not turned. Lines about different attributes of one thing are all kept.
- **Ambiguity said, not guessed.** A swap of two kinds between two room types with only two
  rooms of each type fits two readings equally ("these two were swapped" or "the other two
  were"); both are listed at 0.25 each and neither is claimed.

### 11.2 Ways into a room without names

`entry` uses openings found from geometry: wall slabs (static, ≥ 1.5 m tall, < 0.35 m thick)
near the room's floor, grouped by the line they stand on; a gap ≥ 0.4 m between collinear walls
is an opening; a lower, thinner slab in the gap is a leaf and sets the width; a slab above sets
the height. Things whose name begins with `door` are added as leaves. Check with every door in
the 12 foreign worlds renamed `panel_N`: the oversized parts washer is still found (0.9 × 1.1 m
against a 0.8 × 2.1 m leaf in a wall gap) and the clean worlds give no entry claim. Not every
room gets an opening this way (e.g. 165 of 1,013 units in `office_1000_c29` are in rooms where
none was found); those units are counted, not judged.

### 11.2b Lines carry their fix

Where the repair is determinate and the `world` grammar can say it, the line ends
`-> world <statement>` before its `conf`; an agent applies all of them in one `world` call.

| attribute | fix |
|---|---|
| units | `set X scale=S`: the peers' scale when they are made from the same part, else ×10ⁿ (or ×25.4) undoing the ratio; then `put X on S` if it rested on S (a rescale pivots about the part origin) |
| size | the same, with the peers' scale or ÷ the ratio |
| mass | `set X mass=<peers' median>` |
| material | `set X material=<majority>` (when the name has no space) |
| reach | `move X by (…)`: onto the nearest free spot of a fixed support (or one rated to carry it) in its room whose top is within reach |
| room | `move X by (…)`: the whole object, to the nearest free spot inside its room's floor |
| spacing | `make <name> like <neighbour> at (…)`: the missing member at the gap's middle |
| mirror | `move <stray member> by (…)` onto the mirror image of its partner (two or more pairs set the plane) |
| duplicate | `drop <copy>` |
| load | `move <largest contributor> by (…)` to a free support, when that alone brings the load under the limit |

No fix for tilt and facing: the `world` grammar has no rotation edit (proposed to the graph
track: `turn X upright`, `turn X by Ndeg about z`). None for an overload that needs several
moves, a loose connector, or a misfit for a door.

Measured on the foreign split: the bench writes the given JSON back with only what the session
changed (poses, scales, materials, masses, dropped and made nodes; the author's props kept) and
the author's scorer grades it. **33 defects repaired, 0 new problems, 0 collateral changes, 0
decoys touched**, at 71–285 tokens for the repair reply (duplicate 3/3, mass 4/4, left_room 4/4,
out_of_reach 5/5, pattern_gap 4/4, set_mismatch 4/4, wrong_units 3/3, heavy_on_fragile 3/3,
mirror 3/4). On own worlds every fix applies (39 of 39 per size).

### 11.2c Rules added after the hidden-set run

The lead's first hidden-set run (48 worlds, 4 themes, two unseen) gave 267/291 in the covered
kinds and precision 0.85. It reported 12 false "too big for the door" claims in one unseen
theme and wrong-kind claims growing at 10⁴. Changes (none looks at those worlds; the hidden
set is not here):
- **door fit:** the cross-section is turned in the opening's plane (a tilt about the long
  axis, 0.5° steps); a way in is at least 0.6 × 1.8 m; an assembly, or a part of one, may have
  come in as parts (conf 0.3); a shortfall under 5 cm (0.3) and a way found only as a bare wall
  gap (0.35) are weak. None of these is claimed at 0.5.
- **reach** is said only of a thing that rests on something; one hanging above its support is
  floating (a graph kind), which removes one way to name the wrong kind.
- **facing** in a room: the partner is the nearest larger non-structure thing within 2 m.
- **size** from 15 % off the peers (was 25 %); a movable thing over 30 m alone is a unit
  error.

### 11.3 Detection on the foreign development split (scripted reference)

Reference: `ask outliers`, `ask attachments`, `ask loads`, `ask entry`. Every reply line with
`conf ≥ 0.5` becomes a claim `<kind> <path>`, chosen by its attribute alone. The split author's
scorer (`score_heldout.py`) grades them. 12 worlds: office, workshop; 10², 10³; seeds 21, 22 and
the clean seed 29.

| kind | found | | kind | found |
|---|---:|---|---|---:|
| upside_down | 6/6 | | pattern_gap | 4/4 |
| on_side | 5/5 | | set_mismatch | 4/4 |
| out_of_reach | 5/5 | | wrong_units | 3/3 |
| mirror_asymmetry | 4/5 | | duplicate | 3/3 |
| left_room | 4/4 | | overloaded_shelf | 3/3 |
| mass_implausible | 4/4 | | heavy_on_fragile | 3/3 |
| facing_away | 2/2 | | dangling_connector | 1/1 |
| too_big_for_door | 1/1 | | wrong_room_type | 0/1 (ambiguous, §11.1) |

Claims: **52, all true; 0 on decoys; 0 on the four clean worlds.** Reply tokens per 10³
world: 748–1,871 (defective, fixes included), 273 and 949 (clean).

**Hidden set** (lead's run of `1a8e0c9`, before this round): 412 defects in 48 worlds; 267
found, 0.92 of the 291 in the covered kinds; 323 claims = 275 true + 33 right object, wrong
kind + 15 false, 0 on decoys (precision 0.85; seen themes 0.94 / 0.91, unseen 0.88 / 0.70);
recall flat with size (0.66 / 0.61 / 0.67 of all kinds at 10² / 10³ / 10⁴); reply tokens
median 397 / 948 / 1,654. The miss: in a room jittered by 1.5 cm, a
6 cm move of one chair whose mirror partner is also shrunk (another defect) stays inside the
band the other pairs set. Not covered: overlap, embedded, floating, topple, door_blocked,
egress_narrow (0/23). These are the graph track's detectors.

**Honest note — tuned on this split.** The first run gave precision 0.01–0.40 (55 false
`facing` claims on monitors, walls "too big for the door", a hose touching only one of its two
targets in the author's clean world). The rules changed after looking at these worlds: facing
needs a partner arrangement, peers that agree, a kind authored at more than one yaw and the
usual distance; `entry` only for movable units; a connector is loose when it touches none of its
targets; a gap is filled by a column-sized thing; mass ×10; cause grouping; mirror tolerance
from the other pairs. They are general rules (no theme, room type or object name; `door` in a
name is one way into a room among the geometric ones), but every number in this section comes
after them. The hidden set is the number of record.

### 11.4 Own worlds, and scale

Same reference (`expect_bench own N`: warehouse, apartments, factory × 2 seeds). An
independent JSON planter adds 8–9 defects per world: upside down, on side, ×0.001 scale,
×1000 mass, ×0.6 size, glass among paper, a removed row member, a copy, and an item raised so
its bottom sits 0.1 m above the world's own reach rule. Release build:

| things | found | claims true | claims on clean | reply tokens (with fixes) | open (ms) | four questions (ms) |
|---:|---:|---:|---:|---:|---:|---:|
| 10² | 52/52 | 52/52 | 0 | 648–731 | ≤ 1 | ≤ 1 |
| 10³ | 52/52 | 52/52 | 0 | 724–884 | 2–4 | 2–5 |
| 10⁴ | 52/52 | 52/52 | 0 | 775–897 | 24–74 | 15–25 |
| 10⁵ | 52/52 | 52/52 | 0 | 775–896 | 265–826 | 251–435 |

Recall does not fall with size and reply tokens stay flat: the reply carries the outliers, not
the world. At 10⁵, `ask outliers` takes ≈ 0.36 s of that. It was 17 s before two quadratic
steps in `facing` were removed. Earlier misses here came from the planter, not the queries: an
item raised 2.2 m in a warehouse whose reach rule is 5 m, and a jar raised into the flat above.
The planter now puts the item on a thin wall shelf planted at the world's reach (it rests out of
reach rather than hanging in the air). Foreign worlds at 10⁴ are on the lead's side.

### 11.5 Confidence, fitted and checked

Both confidences are fitted rates, (right + 1)/(n + 2), from a **fit set**: own 10³ worlds plus
the foreign seed-21 worlds. They are checked on a **held-out set**: foreign seed 22 plus the
clean seed 29.

Outlier lines (`sets::calibrated`), all lines down to conf 0 (`CONF_MIN=0`):

| stated | fit set: n / right | held-out: n / stated mean / right |
|---|---|---|
| < 0.5 | 5 / 0.40 | 2 / 0.33 / 0.00 |
| 0.5–0.7 | 2 / 1.00 | 2 / 0.58 / 1.00 |
| 0.7–0.9 | 26 / 1.00 | 12 / 0.82 / 1.00 |
| ≥ 0.9 | 52 / 1.00 | 10 / 0.93 / 1.00 |

Lines are still under-confident above 0.5: with a few dozen lines per attribute, the Laplace
fit cannot reach the observed 1.00. Room type (0/3 right overall) is the one attribute below
0.5 and is never claimed.

Proposals (`propose::confidence`): every candidate of `ask propose n=400` made on the
**defective** world is stated in a session on the author's **clean** world. Holding there means
it captured intent. Candidates are now offered only if they hold where they were made; the
symmetry family's own acceptance test had been looser than the claim it wrote.

| family | fit n / held | held-out n / held | stated |
|---|---|---|---|
| pattern | 626 / 1.000 | 148 / 1.000 | 0.998 |
| symmetry | 386 / 1.000 | 94 / 1.000 | 0.997 |
| support | 945 / 0.996 | 873 / 0.998 | 0.995 |
| coaxial | 153 / 1.000 | 223 / 1.000 | 0.994 |
| count | 797 / 0.992 | 465 / 0.987 | 0.991 |
| clearance | 331 / 0.988 | 209 / 1.000 | 0.985 |

Overall: foreign 3,018 proposals checked, 0.994 hold (symmetry 140/140, was 140/185); own
2,232, 0.999. 99 proposals touch decoys and none is false. The failing ones learned a defect as
intent: a count that includes a duplicate, a support of a moved item. The evidence count (row
length, pairs) did not change the rate, so it is no longer used.

### 11.6 Set questions from geometry (the verifier's worlds, no keys)

What the four set questions read. Geometry and the graph's tree come first. Keys are hints
only, and every one is listed here:

| finding | from geometry and structure | hint read when present |
|---|---|---|
| room | a group with a floor-like child (static, > 2 m², < 0.5 m thick) or three wall-like children (static, < 0.35 m thick, ≥ 1.8 m tall); footprint and frame (yaw mod 90°) from its floors, else its walls | `room_type` |
| room type | the room's name stem (digits, case and side suffix dropped) | `room_type` |
| structure | static, thin in its own frame with a long side ≥ 1.5 m, or thin and above 1.5 m, or a column ≥ 2 m tall under 1 m² | `category: structure` |
| object / cluster | a group of ≥ 2 things with no 2 × 2 m slab, centres within 3.5 m; an object also has ≥ 2 part kinds | none |
| peers | the name stem `kind@parent kind`, any naming (`Chair.004`, `chair_4`, `Chair.L`) | none |
| mirror pairs | side suffixes in names (`_l/_r`, `.L/.R`, `left/right`); the plane from the pairs and the unpaired things between them; the frame from the members' common heading, else the room | none |
| ways in | door-named things plus geometric openings in a room's walls; every orientation tried | none |
| loads | support chains from contact | any key containing `capacity` or `load` with a kg value; a rated limit cannot come from geometry |
| attachments | gaps from geometry | declared `fixed_to` / `hangs_from` / `mounted_on` / `connects` |
| reach | height above the room's floor | the world's `reach_m` rule (default 2 m) |
| notes | none | `note` halves a line's confidence |

The graph track's rooms/assemblies API was not available on any branch reachable from this
one, so rooms and assemblies are derived here. Replies page instead of clamping (`ask more pN`).

Readings that are reported but **not claimed** (confidence 0.4, stated in the line): something
lighter than its peers by less than 100× ("may be empty"); every unit of a kind in a room tilted
alike ("looks deliberate", e.g. chairs put up on desks); a peerless unit held by a fixed part of
its own assembly ("looks designed", a cylinder in a cradle); a size outlier that cannot pass its
room's door (the claim is made once, by `ask entry`).

Result: the verifier's generator (`bench/world/expect/verify/sets`), 24 worlds per style
(10² to 10⁴ things, 4 themes, clean twins included), scored by the verifier's
`score_places.py` at conf ≥ 0.6:

| style | recall | precision | claims on clean worlds | on decoys |
|---|---|---|---|---|
| bare (no keys) | 323/381 (0.85) | 331/331 (1.000) | 0 | 0 |
| annotated | 323/381 (0.85) | 331/331 (1.000) | 0 | 0 |

By kind: wrong size 0.97, mass 0.81, upside down 0.97, on side 1.00, facing away **0.53**, out
of reach 0.91, row gap **0.56**, left room 1.00, wrong room type **0.48**, duplicate 1.00,
overloaded 1.00, too big for door 1.00, mirror 0.88. Below 0.8, said plainly:
- facing away: chairs standing directly in a room (no larger partner, not in a row) and
  armchairs are not judged;
- row gaps: missing members in rows that are not straight lines of one kind under one parent;
- wrong room type: only rare kinds (≥ 10 members, ≥ 90 % in one type) reach the fitted 0.93;
  weaker evidence stays at 0.33 and is not claimed.

The same build on the foreign development split did not change (52/52 claims true, 33 defects
repaired, 0 new problems). On own worlds with room plants: 56/56 at 10³ and 10⁴, 54/56 at 10²
(two room types with too few peers).

Confidence of the two new bins (`sets::calibrated`): `roomtype+` 0.93 and `entry` (a single
solid unit short of every way in by ≥ 1 cm) 0.92. Both were fitted on this engine's own worlds
with room plants (seeds 1–6 at 10² and 10³: 12/12 and 11/11 lines right) and checked on held-out
seeds 7–10 (8/8, 6/6) and on the foreign split (weak room-type lines 0/3, entry 1/1). They were
not fitted on the verifier's worlds. Weak bins (assemblies, borderline shortfalls, bare wall gaps)
keep unfitted constants below 0.5.

## 12. Hand-over

The state at hand-over (2026-12-12) is in `bench/world/expect/HANDOVER.md`. It covers:
- the goal and bar;
- binding rules and a code map;
- the verifier's round-2 verdict, with the 8 failing tests at the hand-over head;
- the next steps in order, each with its bar;
- every command needed to rebuild the measurements;
- a research note on NVIDIA's NeDO cloth solver and Newton, for the cloth track.
