# R19 — Worlds larger than the context window: representation, projection, patches, contracts and queries

Research date 2026-12-05. This report builds on earlier internal work and does not repeat it:
- R16: relations beat coordinates, programs beat meshes, measurements beat pictures, and critique plateaus after 1–2 rounds.
- R17 §1.3, §2, §7: named frames, an SDK plus executable expectations, and tokens per moving degree of freedom.
- MODELING.md §5–6 and ASSEMBLIES.md §4.
- SPEC.md: five tools, the `rN` header, FAIL/WARN lines with literal `->` fixes, and `… +N more (cmd)` truncation.

The subject here is **scale**: what happens when the world does not fit in the context.

**Legend.**
- **[P]** Published fact, with the source URL and the source's date ("acc." means accessed 2026-12-05).
- **[I]** My inference or arithmetic.
- **[M]** Measured by me in this session with tiktoken `o200k_base` and `cl100k_base`. The two tokenizers agreed within 1 token on every string. Claude's tokenizer was not available offline; on one MCP server, Claude counts tool schemas at 1.53× o200k (see Markers).

2026 model names are reproduced as the sources print them.

---

## Executive summary

1. **Full serialisation fails at scale; navigation and queries succeed.**
   - On a kilometre-scale Hydra scene graph (314 objects, 15,944 places), GPT-4.1 with the whole graph in context scored **0.33** on Q&A at **582,202** input tokens.
   - An agent writing Cypher queries scored **0.77** at **2,395** input tokens [P] (Ray et al., https://arxiv.org/html/2510.16643v1, Oct 2025).
   - SayPlan's collapse/expand cut initial tokens 82–87%. EmbodiedRAG cut cumulative tokens 2.6–3× [P].
2. **Long context degrades long before the window fills.** On NoLiMa, GPT-4o falls from 99.3 to 69.7 at 32K tokens. GPT-4.1's effective length is 16K of a claimed 1M [P] (https://github.com/adobe-research/NoLiMa, 2025).
3. **Engine computation beats in-context arithmetic, and text beats pixels for metric facts.**
   - GraFT symbolic tools score 95.2 against 89.3 for the serialised graph (GPT-o3), and 92.3 against 55.4 (Qwen2.5-VL-7B) [P] (https://arxiv.org/html/2609.03892, Oct 2026).
   - Adding images to a CAD agent changed its pass rate from 0.480 to 0.485 [P via R16].
4. **For edits, the format matters as much as the model.** AST-targeted edits applied correctly 100% of the time on 3 of 4 models; unified diff ranged from 20.7% to 93.1% [P] (https://www.geometric.so/research/ast-edits, Apr 2026).
5. **Compact, familiar, line-oriented text is cheapest.**
   - One object costs 14 tokens as a relation line, against 52 as compact JSON and 85 as pretty JSON.
   - Twelve chairs cost 24 tokens as one pattern statement, against 179 as twelve lines [M].
   - Novel formats pay a "prompt tax" [P].
6. **Persistence must live in the engine.** Memory plus context editing gave +39% on an agentic-search evaluation [P]. No published system re-checks user-stated expectations across sessions at world scale [I].

---

## Q1. How existing systems handle large scenes

| System (date) | Representation | What the model sees | Scale | Tokens / calls | Outcome |
|---|---|---|---|---|---|
| SayPlan (CoRL'23) https://proceedings.mlr.press/v229/rana23a/rana23a.pdf | Hierarchical 3D scene graph (3DSG) as JSON | Collapsed graph with `expand`/`contract` | 37 rooms with 151 assets; 28 rooms with 112 [P] | Office: 6,731 tokens full, 878 collapsed. Home: 6,598 vs 1,817. **16.5 tokens per entity**; object node 32.6, edge 8.45 [P] | GPT-4 found the right subgraph in 86.7% (simple) and 73.3% (complex) of searches. Failed on negation [P] |
| EmbodiedRAG (Oct 2024) https://arxiv.org/html/2410.23968v1 | Retrieved 3DSG subgraph | Task-relevant subgraph | Up to 1,135 distractor objects [P] | 423k cumulative tokens, against 1.11M (ReAct) and over 1.30M (full graph) [P] | Success 0.133 against 0.066 for the full graph [P] |
| GraphEQA (2025) https://arxiv.org/html/2412.14480 | Online 3DSG plus images | 5,425 graph tokens + 3×475 image tokens per step [P] | Homes | 2.2–5.1 planning steps [P] | 63.5–67.0% against 54.8% for a full-graph baseline, which failed because "the context is too large" [P] |
| Cypher interface (ICRA'26) https://arxiv.org/html/2510.16643v1 | Hydra 3DSG in a graph database | Schema plus query results | 314 objects, 15,944 places [P] | 2,395 tokens against 582,202 for the in-context baseline [P] | 0.77 against 0.33. Cypher needed fewer prompt tokens than a custom Python API because models already know it [P] |
| CAPruner (ACL'26) https://aclanthology.org/2026.acl-long.23.pdf | Pruned relation graph | Top task-relevant edges | InteriorGS averages over 554 objects; all pairs would be "million level" tokens [P] | — | LLMs "perform poorly on spatial relations not explicitly mentioned" [P] |
| Holodeck (CVPR'24) https://arxiv.org/html/2312.09067 | Relational constraints solved by a solver | Prompts per module | About 23 objects per room [P] | 3+3k API calls for a k-room house; about $0.20 and 3 minutes per room [P] | See R16 |
| SceneSmith (2026) https://arxiv.org/html/2602.09153v2 | Designer/critic agents with physics | Tools plus images | **71.1 objects per room, 214 per house** [P] | $13.98 and 3 h 26 min per room. Without images: 31% cheaper. Without memory: 17% dearer [P] | 1.2% collisions, 95.6% stable [P] |
| MUSE (Jun 2026) https://arxiv.org/abs/2606.14168 | Requirements plus three memories | Structured requirements | 1,584 edit cases | — | **99.9% of the scene preserved, 0.6% unintended change** [P] |
| mcp-for-blender https://github.com/ahujasid/blender-mcp (acc.) | Python plus text summary | 20 lines by default, filtered with `query=`/`root=` [P] | 580-object block | Describing it: 115,868 tokens ($0.19). Dumping every property: 242,782 tokens ($0.87). About 25k tokens per step is the client's own prompt [P] (https://tokensave.hashnode.dev/how-many-tokens-does-blender-mcp-really-use-72-claude-code-runs-and-a-racing-scene-for-0-47, 2026-10-22) | — |
| Unity MCP https://github.com/CoplayDev/unity-mcp/issues/317 ; Godot https://github.com/hi-godot/godot-ai/pull/742 | Editor RPC returning JSON | `get_hierarchy` | — | One reply was 29,320 tokens, over the 25k cap (Oct 2025). A prefab dump was 2.4M characters (Mar 2026). Tool definitions alone cost 16.7k–27.9k tokens (issue #1482, Oct 2026) [P] | Fixed afterwards with paging (Unity `page_size`/`cursor`; Godot, Jul 2026) [P] |
| Unreal, CraftBench-UE (Sep 2026, via R9) | MCP vs files/shell | — | 70 tasks | MCP: 3.99× the first-request tokens, 1.8–2.7× the cost [P] | 87.9% vs 77.9% pass@1 [P] |
| OpenUSD https://openusd.org/release/glossary.html (acc.) | Layers, payloads, variants, instancing | Not an agent | Production scale | Payloads load a chosen working set (`LoadAndUnload`). Instances share one prototype [P] | NVIDIA's USD Code NIM "may not produce accurate OpenUSD code" for complex hierarchies [P] (https://build.nvidia.com/nvidia/usdcode.md) |

**Pattern [I].** Every system that scaled replaced "show the scene" with one of three things:
- **navigate**: collapse and expand;
- **retrieve**: fetch a task subgraph;
- **query**: Cypher or tools.

The game-engine servers adopted paging only after they hit token caps. None of these systems has all of:
- a world summary with exact counts;
- persistent contracts;
- diff queries.

---

## Q2. Measured limits

**Context length.**
- NoLiMa: at 32K tokens, 11 of 13 models fall below half of their short-context score [P] (https://arxiv.org/html/2502.05167v3).
- Chroma's "Context Rot" study tested 18 models. Performance "consistently degrades" as input grows [P] (https://www.trychroma.com/research/context-rot, 2025-07-14).
- "Lost in the Middle": mid-context facts can score below no context at all [P] (https://doi.org/10.1162/tacl_a_00638).
- **Assumption [I]:** keep world data in context under about 16K tokens, with critical lines first and last.

**Scene size.**
- FloorplanQA (May 2026, https://arxiv.org/html/2507.07644v4). Accuracy falls with:
  - overlaps (r = −0.517);
  - polygon vertices (−0.451);
  - object count (−0.269).
- In the same study, metric questions score 75–95% on box layouts but 35–60% on real polygons. Free-space and path questions score 5–45% [P].
- A KTH study and InfiniBench report falling accuracy from about 10 to 50–80 objects in text, and from 5 to 50 in images [P] (https://urn.kb.se/resolve?urn=urn%3Anbn%3Ase%3Akth%3Adiva-360135; https://arxiv.org/html/2511.18200).
- Global aggregate questions are the ones that fail, so the engine should answer them [I].

**Text vs images.**
- SpatialEval: GPT-4o scored 0.986 on Spatial-Grid from text and 0.833 from images. Removing the image improved LLaVA-34B by 20.1 points [P] (https://proceedings.neurips.cc/paper_files/paper/2024/file/89cc5e613d34f90de90c21e996e60b30-Paper-Conference.pdf).
- Serialised scene text beat a same-size VLM: +0.043 at 7B, +0.076 at 3B [P] (https://arxiv.org/html/2609.29601, Aug 2026).
  - Drawing the facts into the image still left the VLM 0.124 behind.
  - A raw object list lost 0.140 against text phrased around the decision. **Phrasing matters, not just using text.**
- BedBench: the best VLM counts exactly 7.2% of the time from images [P] (https://leduckhai.github.io/BedBench/).
- Counter-evidence:
  - Free-form embodied QA annotations beat structured ones (GPT-4 57.6 vs 50.5), at about 41 tokens per object [P] (https://doi.org/10.15587/1729-4061.2025.323757).
  - SceneSmith without its image tool loses 61.5% of realism comparisons [P via R16].
- **Conclusion [I]:** images are for aesthetic judgement at an acceptance gate. They are a poor channel for counts and measurements.

**Image cost.** Claude charges ⌈w/28⌉×⌈h/28⌉ visual tokens per image, capped at 1,568 (standard) or 4,784 (high-resolution) [P] (https://platform.claude.com/docs/en/build-with-claude/vision, acc.). A 768×512 sheet costs 532 tokens [I]: about 38 object lines, or two whole-world summaries [M].

---

## Q3. Formats and language design

**Published comparisons.**
- TOON (4 models): 72.2% accuracy at 2,474 tokens, against 71.4% at 4,308 for pretty JSON. The confidence intervals overlap [P] (https://toonformat.dev/guide/benchmarks, acc.).
- IEEE Access 2026 (https://doi.org/10.1109/access.2026.3707409): TOON uses 39.6% fewer tokens than JSON [P]. Two caveats [P]:
  - It loses to compact JSON on nested or heterogeneous data.
  - Models scored 0% on detecting truncation from its length markers.
- When models must *write* TOON (Feb 2026, https://arxiv.org/abs/2603.03306) [P]:
  - Plain JSON had the best first-try accuracy.
  - TOON scored 0% first-try on an irregular nested case.
  - Its explanatory prompt cost more than it saved on small outputs.
- ImprovingAgents (2025-09-30 and 2025-10-14) [P]:
  - Markdown `key: value` lines: 60.7% at 52k tokens. JSON: 52.3% at 66k. CSV: 44.3% at 19.5k.
  - On nested data, YAML was best for 2 of 3 models and XML worst.

**Measurements [M]** (o200k; cl100k within ±1):

| Same content | Tokens |
|---|---|
| One object: pretty JSON / compact JSON / YAML | 85 / 52 / 58 |
| `chair_12 chair @kitchen p=1.23,0.50,2.10 r=90` | 23 |
| `chair_12 chair on floor near table_3 facing table_3` | **14** |
| 12 chairs: compact JSON / TOON table / 12 lines / `chair_1..12 = 12 x chair around table_3 r=0.9m facing table_3` | 327 / 216 / 179 / **24** |
| Room summary line vs the same facts in JSON | 48 vs 85 |
| Edit: `set chair_12.color=red` / `move chair_12 near(table_3,40cm)` / JSON Patch / Blender Python line / search-replace block / unified diff | **7 / 12** / 26 / 35 / 35 / 49 |
| Bulk edit `set kitchen/chair*.color=red` | 8 |
| Two expectations as DSL vs JSON | 16 vs 48 |
| Name: UUID / `chair_12` / `house/kitchen/chair_12` / handle `#a7f3` | 35 / 3 / 7 / 4 |
| `1.234567,0.500000,2.100000` / `1.23,0.5,2.1` / `123,50,210cm` | 14 / 11 / 6 |
| `a ~ b : hinge(y,-40..40)` vs `joint a to b hinge y -40..40deg` | 11 vs 11 |
| Mock summary of a 5,214-object, two-floor world at depth 2 (header, FAIL line, rooms, groups, expectations) | **270** |

**How numbers tokenise [M].**
- o200k splits digit runs into groups of three from the left: `1.234567` is 4 tokens, `2100mm` is 3 (`210|0|mm`).
- Integers with a unit suffix are the cheapest exact numbers.
- English keywords cost the same as symbols, so readable verbs are free.

**Constrained decoding.**
- JSONSchemaBench: grammar-constrained decoding *raised* Llama-3.1-8B accuracy by 0–3.7 points (GSM8K 80.1 → 83.8) [P] (https://arxiv.org/html/2501.10868v3).
- The losses reported in "Let Me Speak Freely" partly came from forcing the answer before the reasoning [P] (https://aclanthology.org/2024.emnlp-industry.91.pdf; rebuttal: https://blog.dottxt.ai/say-what-you-mean.html).
- **Lesson [I]:** in a statement, put name and kind first and numbers last, and make numbers optional.

**Edit formats [P].**
- Geometric benchmark (29 tasks, files up to 4,200 lines, Apr 2026, URL above):
  - AST edits: 86–100%. Whole-file rewrite: 83–100%. Search/replace: 62–100%. Unified diff: 20.7–93.1%.
  - 31 of the 40 unified-diff failures were format failures: the patch could not be applied at all.
- Diff-XYZ (https://arxiv.org/html/2510.12487), exact-match diff generation:
  - Search/replace: 0.94 (Claude 4 Sonnet) and 0.95 (GPT-4.1).
  - Unified diff: 0.82 and 0.81.
- Aider (https://aider.chat/docs/unified-diffs.html): GPT-4 Turbo was the reverse, 20% with search/replace against 61% with unified diff. The best format depends on the model.
- LMBuild (via R17): open models referenced parts that were never placed 7.2 times per 100 calls; closed models 0.3.
- **Lesson [I]:** use no line numbers, no copied context and no global counts. Anchor each operation on a stable name, make it independent, and have the engine check it. That is a semantic edit on a named graph.

**Names and familiarity.**
- Replacing UUIDs with meaningful names reduced hallucinated references (Anthropic, https://www.anthropic.com/engineering/writing-tools-for-agents, 2025-09-11) [P].
- A UUID costs 12× a short name [M].
- Cypher's advantage came from training familiarity [P].
- **Lesson [I]:** borrow familiar surface forms: shell-style verb lines, `name.prop=value`, globs, `where`, Python-style arguments.

---

## Q4. Progressive disclosure and budgets

**SWE-agent** (https://arxiv.org/abs/2405.15793, NeurIPS'24) shows there is an optimal observation size [P]:

| Setting | Resolved (SWE-bench Lite) |
|---|---|
| 100-line file window | 18.0% |
| 30-line window | 14.3% |
| Whole file | 12.7% |
| Summarised search results | 18.0% |
| Results shown one at a time (paging) | 12.0% |
| No search tool at all | 15.7% |
| Only the last 5 observations kept | 18.0% |
| Full history kept | 15.0% |
| Edits checked by a linter | 18.0% |
| Edits without the linter | 15.0% |

Paging one result at a time scored worse than having no search tool.

**Anthropic tool guidance** (2025-09-11) [P]:
- Claude Code caps a tool reply at 25,000 tokens.
- Use pagination, filters and truncation with sensible defaults.
- When truncating, tell the agent how to narrow.
- Offer concise and detailed modes (72 vs 206 tokens in their example).

**Code execution with MCP** (2025-11-04) [P]: keep data in the execution environment. Their example falls from 150,000 to 2,000 tokens (−98.7%).

**More turns do not buy quality.** On VibePrevisBench (11 agents), turns correlate ρ = −0.77 with the score; output tokens do not (ρ = 0.11). Opus 5.5 averaged 47 turns, 61 tool calls and 6.7M input tokens per task [P] (https://arxiv.org/html/2611.15789, Nov 2026).

**Summary trees work, with some risk.** RAPTOR's summary tree scored 82.6% on QuALITY, against 62.3% for the prior best. Searching the whole tree beat leaves only, 73.7 against 57.9. But 4% of its summary nodes contained hallucinations [P] (https://arxiv.org/abs/2401.18059). Summaries the engine computes (exact counts and extremes) carry no such risk [I].

**Handles.** A head-and-tail proxy that lets the agent fetch the rest of a long result by line range cut the 580-object dump from $0.87 to $0.17 [P].

**Implications for our replies [I]:**
- Every reply has a budget: about 400 tokens by default, with a hard cap around 4k.
- Content comes in this order: FAIL, then what changed since the agent last looked, then what expectations touch, then what the request names, then the largest groups.
- Every cut states exact counts and gives the literal command that expands it.
- A large result becomes a handle the agent can filter further, never pages to walk.

---

## Q5. Persistent understanding outside the window

**Contracts work as memory.**
- CADTests: executable tests reached a 0.625 pass rate, against 0.485 with images [P via R16].
- MARC: localised solver errors took success from 0% to 60% [P via R17].
- LMBuild: stating requirements explicitly gave +12; two revision rounds gave +2 [P via R17].
- Infinigen Indoors writes design intent as 105 hard and soft constraints, about 15 lines per room type [P] (https://openaccess.thecvf.com/content/CVPR2024/supplemental/Raistrick_Infinigen_Indoors_Photorealistic_CVPR_2024_supplemental.pdf).
- None of these keeps a user's expectations alive across sessions as the world grows [I].

**Agent memory [P].**
- Context editing plus the memory tool gave +39% on an internal evaluation; editing alone gave +29% and cut tokens 84% on a 100-turn task (https://claude.com/resources/articles/context-management, 2025-09-29; vendor evaluation).
- Anthropic's cookbook (2026-03-20): first-session notes cut a second session's peak context from 333,977 to 172,623 tokens, but the benefit "depends on the agent's judgment about what to write".
- SceneSmith without memory retried approaches that had already failed.
- **[I]** Journals the engine writes (`tx list`, an expectation digest, `diff` since a checkpoint) do not depend on what the agent chose to note.

**Cheap re-checking [P].**
- Salsa (https://salsa-rs.github.io/salsa/reference/algorithm.html; https://rust-analyzer.github.io/blog/2023/07/24/durable-incrementality.html, 2023):
  - Tracks dependencies per field and a revision counter.
  - *Backdating*: if a recomputed result is unchanged, dependants are not invalidated.
  - *Durability*: whole stable subgraphs skip validation in O(1).
- Bevy (https://docs.rs/bevy_ecs/latest/bevy_ecs/query/struct.Changed.html):
  - Stores a 4-byte change tick per component.
  - `Changed<T>` still visits every matching entity.

**[I] Mapping salsa onto our world:**
- Inputs are authored statements.
- Derived queries are frames, contacts, support graph, visibility and expectation verdicts.
- Durability separates the asset library from the world being edited.
- Backdating stops a moved cup from re-checking the whole house.

**Provenance [I].** Extend SPEC's `[estimated]`/`[simulated]` tags to `why(x)`: which statement set this value, and in which revision.

---

## Q6. Queries that replace looking

**Evidence [P]:**
- Cypher answered with 2.4k tokens where the in-context baseline used 582k.
- GraFT's tools added 5.9 points (GPT-o3) and 36.9 (Qwen-7B) over the serialised graph.
- On 3DHarnessBench, geometric queries gave the best geometry for all 7 agents (R16).
- On BedBench, giving counts as text raised the most-common-colour score from 35.0% to 74.2%.

**Query families, ranked by how many screenshots each replaces [I]:**
1. **Census:** `count`, `kinds`, `extremes(k)`, `bbox`, `tris` for any subtree. These are the global questions models fail.
2. **Validity:** `unsupported()`, `collides()`, penetration depth, `stable()` (already in SPEC).
3. **Clearance:** `clear(door_1)`, `blocks(door_1)`, `path(a,b)`, `reach`.
4. **Visibility:** `los` (exists), `coverage(x,cam)` as a percentage of pixels from the object-ID render, `occluders(x,cam)`.
5. **Relations on demand:** `relations(x)`, `near(x,r)`. Never all pairs (CAPruner).
6. **Diff:** `diff r40..r42` lists what was added, removed, moved (with distances) and changed, and which verdicts changed.
7. **Selection:** `find chair where not on(floor) or collides()` (13 tokens [M]). A large result returns a handle.
8. **Explanation:** `why(x)` and `lint(x)`.

A `where` clause in Cypher or SQL style is well within what models know [P/I]. I found no study of LLMs using Datalog or spatial SQL over scenes.

---

## Q7. Generating large worlds cheaply

| System | Objects | Time / cost | LLM cost per object |
|---|---|---|---|
| ProcTHOR-10K https://proceedings.neurips.cc/paper_files/paper/2022/file/27c546ab1e4f1d7d638e6a8dfbad9a07-Paper-Conference.pdf | 76±48 per house; asset groups give 19.3M combinations [P] | 10,000 houses in 1 hour on 4 GPUs, about 1.4 GPU-seconds per house [P/I] | 0 |
| Infinigen Indoors https://openaccess.thecvf.com/content/CVPR2024/papers/Raistrick_Infinigen_Indoors_Photorealistic_Indoor_Scenes_using_Procedural_Generation_CVPR_2024_paper.pdf | About 29 (solver test) [P] | 2,281 s per solve; 8–13 CPU minutes per room [P] | 0; about 15 constraint lines per room |
| Holodeck | About 23 per room | $0.20 per room [P] | About $0.009 [I] |
| SceneSmith | 71 per room | $13.98 per room [P] | About $0.20 [I] |
| mcp-for-blender with Claude Code | A table and 4 chairs | 125,563 input tokens [P] | About 25k input tokens [I] |
| VULCAN https://openaccess.thecvf.com/content/CVPR2026/supplemental/Kuang_VULCAN_Tool-Augmented_Multi_CVPR_2026_supplemental.pdf | — | Blender-MCP baseline: 91K tokens, 45.9% collisions. VULCAN: 184K tokens, 0% [P] | — |
| Our pattern statement [M] | 12 chairs | — | **2 tokens** |

**What keeps the cost of copies constant [P]:**
- USD instancing: one prototype per unique key, variant selections included (https://openusd.org/release/api/_usd__page__scenegraph_instancing.html).
- USD point instancers.
- ProcTHOR's semantic asset groups.
- Infinigen's seeded generators.
- Constraint languages solved by annealing.

**[I]** Thousands of objects need statements that scatter by seed, distribution and constraint, or the statements become thousands too. Each instance must stay addressable (`books[37]`) and detachable from its pattern, as USD instances can be.

---

## Q8. Benchmarks

| Benchmark | Protocol | Logs tokens and calls? | Licence |
|---|---|---|---|
| BlenderGym (CVPR'25) https://blendergym.github.io | 245 start-to-goal edits | No | Not found |
| 3DCodeBench https://github.com/gaoypeng/3dcodebench | 212 objects written as Blender code | **Yes** (82k logged trials) | MIT; BSD-3 [P] |
| 3DCodeEdit (Oct 2026) https://thelatestinai.com/papers/2610.38231 | 2,592 edits to 108 programs; 37% mean success [P] | — | Unknown |
| BlenderWorld https://arxiv.org/html/2610.23986 | 223 tasks scored against 2,651 rubric items | Yes | — |
| VibePrevisBench https://github.com/vibeprevisbench/vibeprevisbench | 242 4D scenes; 99k rule checks; 4-hour budget | **Yes**, including cost | Apache-2.0; annotations CC BY-NC-SA [P] |
| VWE-Bench https://github.com/usail-hkust/VibeWorlding-Gym | 254 cases; worlds of 8–258 assets (median 28) | — | Public |
| SimReadyBench https://hcltech-robotics.github.io/simreadybench/ | 100 USD assets; 46 mandatory checks | **Yes** | — |
| LMBuild / Workflow-CAD | Assemblies | Yes | CC BY-NC-SA / CC BY-NC [P] (https://datalicense.uk/task/text-to-3d/) |
| 3DSG Q&A (ICRA'26) | Q&A on a Hydra scene graph | **Yes** | — |

**What no benchmark measures [I]:** a world larger than the context (all above have ≤~260 objects); growth of tokens and calls with world size; edit locality at scale; constraint persistence across context resets; image use; recovery after context loss.

---

## Markers

| Capability | Best published | Holder, source, date | Our target |
|---|---|---|---|
| Objects in a validated agent-built scene | 214 per house, 0.9% collisions | SceneSmith, 2026 [P] | 5,000, 0 FAIL, ≤50 calls [I] |
| Q&A over a scene bigger than the context | 0.77 at 2,395 tokens | Ray et al., ICRA'26 [P] | ≥0.9 at ≤3k tokens, 10⁴ objects [I] |
| Tokens per object in a serialisation | 16.5 (SayPlan JSON); 41 (best text in embodied QA) | 2023; 2025 [P] | ≤14 written out; ≤2 in patterns [M] |
| Shrinkage of the initial view | 86.9% | SayPlan [P] | >99%: 270 tokens for 5,214 objects [M] |
| Tool calls per task | 79 (BlenderWorld best); 61 (Opus 5.5, VibePrevis) | 2026 [P] | ≤10 per edit, ≤3 per question [I] |
| Cost per placed object | ≈$0.009 (Holodeck); ≈$0.20 (SceneSmith) | [I] | ≤30 output tokens written out; ≤5 in patterns [I] |
| Edit apply rate | 100% (AST edits, 3 of 4 models); 0.94–0.95 (search/replace) | Geometric 2026; Diff-XYZ 2025 [P] | ≥99.5%, no format failures [I] |
| Edit locality | 99.9% preserved, 0.6% unintended | MUSE 2026 [P] | 100%, no unintended changes [I] |
| Format overhead vs JSON | −39.6% (TOON) | 2026 [P] | −70–85% [M] |
| Tool-schema overhead | 16.7k–27.9k (Unity MCP); 6.9k o200k = 10.6k Claude (BlenderMCP, https://athakur3.github.io/mcp-context-cost/servers/blender.html) | 2026 [P] | ≤1.5k [I] |
| Reply size | 25k cap; 29k overflow | 2025 [P] | ≤400 default, 4k cap [I] |
| Images per task | 3–5 per step | GraphEQA, VWE [P] | 0 by default, ≤1 at the gate [I] |
| Effective context | 16K (GPT-4.1) | NoLiMa 2025 [P] | World data in context ≤16K [I] |
| Constraints kept across sessions | Not measured | — | 100% re-checked on every write [I] |

---

## Design recommendations (ranked)

**1. The world is a typed, named, incremental graph, and every fact the agent sees is a query over it.** *Confidence: high* (Cypher, GraFT, SayPlan, salsa).
- Node kinds: object, part, group or pattern, relation, joint, expectation, camera, asset.
- Agent-facing names are paths such as `floor_1/kitchen/chair_7`, unique within their parent and resolvable by the shortest unique suffix. An ambiguous name returns ranked candidates.
- UUIDs are never shown.
- Patterns are nodes. Members are addressable (`chairs[7]`) and can be detached.
- Derived facts are memoised queries with backdating and durability.

**2. Text is a budgeted projection ordered by salience.** *Confidence: high for budgets and exact summaries; medium for the order.*
- The command: `world show [path] depth=N budget=T`.
- The reply, in order:
  1. a `WORLD rN` header with counts, instances, triangles, bounding box and FAIL/WARN totals;
  2. FAIL lines;
  3. a tree of collapsed nodes, each shown as `N objs (kind n, …, +k kinds) dims`;
  4. groups;
  5. a tally of expectations.
- Counts are exact. Every cut states what was cut and gives the expand command.
- Changes since the agent last looked are marked `[changed r41]`.
- Dimensions appear only when asked: they double the cost of a line, from 14 to 29 tokens [M].

**3. Statements are line-oriented, verb-first, with relations before numbers.** *Confidence: medium-high.*
- One statement per line; `;` joins statements, as now.
- Forms:
  - `add <name> = <kind>(params) <relations>`
  - `set <selector>.<prop>=<v>`
  - `move <selector> <relations>`
  - `del`
  - `swap`
- Selectors are paths, globs, or `where` predicates.
- Patterns: `<name>[n] = n x <kind> around|along|grid|scatter(<target>) seed=S`.
- Numbers are optional, come last, and are integers with units.
- Use English keywords and no JSON.
- Use grammar-constrained decoding where the client allows it. Otherwise, a parse error returns a valid example.
- Keep the reference card at or under 900 tokens.

**4. Patches are semantic operations on names, guarded by revision.** *Confidence: high.*
- Write `patch @r42 { … }`. If a node the patch touches has changed since r42, the patch is rejected and the diff returned.
- No line numbers and no copied context.
- The reply states only the effect, for example `ok r43: ~12 chairs color; expect 9 hold`, in 40 tokens or fewer [M].

**5. Expectations persist and are re-checked on every change.** *Confidence: high that they help; medium for the benefit across sessions, which nobody has measured.*
- Examples: `expect door_1 clear >= 0.9m`, `expect every chair on floor`, `expect count(book on shelf_7) == 40`. Four such lines cost 42 tokens [M].
- Each expectation is a graph node, re-evaluated incrementally when anything it depends on changes.
- A break is reported with its margin, the offending node and a literal fix.
- After a context reset, the agent reads `expect list` as its digest and `tx list` plus `diff` as its journal.

**6. Queries remove screenshots.** *Confidence: high for counts, validity and measurement; medium for visibility.*
- Ship the families in the order of Q6.
- Images remain available but are never sent by default. Allow one at the acceptance gate.

**7. Handles replace paging.** *Confidence: medium-high.*
- A result over budget returns an aggregate, the first k rows, and a handle such as `@q17`.
- The agent can narrow it (`ask @q17 where tris>1k`), use it as a selector (`set @q17.hidden=true`), or page through it, but paging is never the first suggestion.
- Handles expire with the revision.

**8. What to avoid:**
- whole-scene dumps;
- tool schemas that bundle every action (one Unity tool alone costs 2.7k tokens);
- JSON in replies;
- coordinates as the main language;
- line-number diffs;
- opaque IDs;
- images by default;
- paging one result at a time;
- listing all pairwise relations;
- cutting results without saying so;
- model-written summaries where the engine can compute exact ones.

---

## Three benchmark tasks that test scale beyond context honestly

**Shared setup.**
- Each world is generated from a seed and exported identically to our engine, to `.blend`, and to a Unity scene.
- Every agent gets the same model, the same budget and no human help.
- Scores: success; unintended changes to objects not named in the task; tokens; tool calls; images; wall time.

**Baselines:**
- (a) Blender through mcp-for-blender, with `execute_blender_code`;
- (b) Unity MCP with paging;
- (c) the whole JSON or TOON export placed in context, truncated where it no longer fits;
- (d) a Cypher agent over the exported graph.

**T-A "Audit a city".**
- Worlds of 10³, 10⁴ and 5×10⁴ objects. The JSON export is 10–50× the context window [I].
- 20 defects are planted, of six kinds:
  - floating objects;
  - interpenetration;
  - a blocked exit;
  - a count that contradicts the written spec;
  - a wrongly labelled kind;
  - a hero object hidden from a named camera.
- The agent must find and fix all 20 without collateral changes.
- Measures: recall, precision, and how tokens and calls grow with world size.

**T-B "Five sessions, one house".**
- A 2,000-object house plus a 300-part mechanism. 40 edits are spread over 5 sessions, with the context wiped between sessions.
- Session 1 states 8 requirements in prose, for example "egress clear ≥0.9 m", "40 books on shelf_7", "gear ratio 1:2". Later edits quietly threaten them.
- Measures: requirements still intact at the end, and tokens spent resuming each session.
- Baselines may keep memory files.

**T-C "Grow it tenfold".**
- Build a 5,000-object district from a written programme, then apply 10 global edits (for example, "every kitchen of 12 m² or more gets an island").
- Measures: rule-checked satisfaction of the programme, SceneSmith's collision and stability checks, output tokens per placed object, and preservation of untouched objects.

---

## Could not verify

- **Tokenizer:** Claude's counts for my syntax measurements. The 1.53× factor comes from one server's tool schemas.
- **Long context:** NoLiMa-style results for 2026 frontier models. They may degrade less than GPT-4.1 did.
- **Not re-opened this session:**
  - Build Systems à la Carte, Adapton and differential dataflow;
  - Clio and ConceptGraphs scale figures;
  - CraftBench-UE numbers, taken via R9 only.
- **Licences:** not found for BlenderGym, BlenderWorld, MUSE/AuthorBench or 3DCodeEdit. LMBuild and Workflow-CAD licences come from Hugging Face metadata only.
- **No study found:** LLMs using Datalog or spatial SQL over scenes; "semantic level of detail" with stated guarantees.
- **My own figures:**
  - Per-object costs are my division of per-scene totals.
  - The 270-token summary is a hand-written mock, not engine output, and has not been tested on an agent.
- **Text-over-image evidence:** it comes mostly from older or smaller models. Gemini 2.5 Pro used images better than text on some tasks (https://www.alphaxiv.org/abs/2511.13782).
