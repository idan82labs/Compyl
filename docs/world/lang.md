# lang — one small language for making and changing worlds

Status: implemented in `crates/forma-world/src/lang/` (write side of `LANGUAGE.md` §4, §7–§9),
tests `crates/forma-world/tests/lang_*.rs`, benchmarks `bench/world/lang/`. Every number in
this document comes from a command named next to it; what is not verified says so.

<!-- SECTIONS: 0 research · 1 grammar · 2 reference card · 3 errors · 4 patches · 5 diff ·
6 defaults · 7 bulk · 8 compatibility · 9 benchmarks · 10 interfaces · 11 limits -->

## 0. Research note (Step 0)

Tokenizers: `o200k_base` and `cl100k_base` (tiktoken, offline after the first fetch). The
owner's model's own tokenizer is **not available offline**; every count here is one of the
two public ones (they agreed within 1 token on every statement measured). Script:
`bench/world/lang/spellings.py`.

### 0.1 Token cost of syntax choices (measured)

| choice | candidates (o200k tokens) | taken |
|---|---|---|
| change one value | `set table height=75cm` 6 · `set table.height=75cm` 6 · `set table height = 0.75 m` 9 · JSON Patch 18 · Blender Python line 14 | `set <target> key=value` (dots are legal in Blender names: `Cube.001`, so the key is not glued to the path) |
| units | `75cm` 2 · `750mm` 2 · `0.75m` 4 · `0.75 m` 4 · `9.81m/s2` 6 | unit glued to the number; the canonical printer picks the unit that makes the number an integer (`750mm`, not `0.75m`) |
| create | `make kitchen/table : table` 5 · `make table in kitchen` 4 · `kitchen/table = table()` 6 | `make <path> : <archetype>` (path first: name and kind before numbers, R19 Q3) |
| place | `put cup on table` 4 · `put cup on(table)` 5 | `put <path> <relation> <path>` without parentheses |
| guard | `@r41 set …` +3 · `patch @r41 { … }` +6 | `@r41` prefix on the patch |
| distribution | `height~normal(740mm,15mm)` 12 · with spaces 13 | `~` replaces `=`; spaces optional |
| separators | `;` and newline both 11 for two statements | both accepted |
| names | `chair_12` 3 · `kitchen/chair_12` 6 · a UUID 36 · handle `@q7` 3 | paths and handles only; ids never shown |
| bulk | `set kitchen/chair_* material=oak` 8 · `set rooms where stem=kitchen and area>=12m2 floor=tile` 15 · `make shelf/books : books count=40 varied seed=7` 12 | selectors of the graph (`graph_slice1.md` §5) are the target of every statement |

### 0.2 What is known about languages LLMs write reliably [P = published, I = inferred]

- **Familiar surface forms win.** A Cypher interface beat a custom Python API on prompt tokens
  because models already know Cypher [P] (Ray et al., ICRA'26, https://arxiv.org/html/2510.16643v1,
  via R19). Meaningful names instead of UUIDs reduced hallucinated references [P]
  (https://www.anthropic.com/engineering/writing-tools-for-agents). → shell-like verb lines,
  `key=value`, globs, `where … and …`, Python-like call syntax only for distributions.
- **Keywords cost the same as symbols** [M, R19 and §0.1]: English verbs (`make set put drop`)
  are free; there is no reason for sigils.
- **Numbers**: digit runs split in threes; an integer with a unit suffix is the cheapest exact
  number [M]. Mandatory units remove a whole class of silent errors (metres vs millimetres)
  at a cost of 0–1 tokens per number [M].
- **Name and kind first, numbers last** [I, from JSONSchemaBench and the "Let Me Speak Freely"
  rebuttal: constraining the answer before the reasoning is what hurt, not constraint itself]
  (https://arxiv.org/html/2501.10868v3; https://blog.dottxt.ai/say-what-you-mean.html).
- **Declarative constraints vs coordinates.** LLMs placing objects by metric coordinates
  perform poorly ("mismatch between metric location coordinates and … natural language")
  [P] (LayoutGPT-style baselines, discussed in https://arxiv.org/abs/2504.05482); purely
  declarative DSLs (Holodeck) fail on expressiveness (no constraint for a spiral) and on
  solve time [P] (same paper; humans preferred the imperative system's scenes 94 % of the
  time). → relations (`put … on/in/against`) plus a solver, with coordinates still possible
  (`set x pos=(…)`), and procedural statements (`pattern`, `make … count=`) for the
  structured cases a relation cannot say.

### 0.3 Grammar-constrained decoding: who supports it

| client / engine | grammar input | notes |
|---|---|---|
| llama.cpp | GBNF | the format we publish (`lang::card::GBNF`) |
| vLLM | XGrammar backend (GBNF/EBNF, JSON schema, regex), Outlines fallback [P] | https://vllm.ai/blog/struct-decode-intro |
| XGrammar / TensorRT-Edge-LLM | `ebnf` with a `root` rule (GBNF style) [P] | https://arxiv.org/abs/2411.15100 |
| OpenAI API (GPT-5 family) | custom tools with `format: {type: grammar, syntax: lark}` [P]; conformance not guaranteed in practice, checked with llguidance [P, community] | https://developers.openai.com/cookbook/examples/gpt-5/gpt-5_new_params_and_tools |
| Anthropic API | JSON-schema tool inputs; no free CFG [I — not found in public docs searched] | — |

Effect: JSONSchemaBench reports +0–3.7 points from constrained decoding [P]; R19. Constraint
removes *format* failures, not *meaning* failures (a valid statement naming the wrong part).
→ We publish GBNF (§2) for local engines, but the default path for hosted models is the
reference card plus errors that repair themselves (§3).

### 0.4 Error messages that lead to a correct retry

- FeedbackEval (https://arxiv.org/abs/2504.06939): compiler-only feedback gave 49.2 % repair
  success against 63.6 % for mixed feedback; "LLMs often fail to translate these diagnostics
  into semantically meaningful repairs" [P]. Gains diminish after 2–3 iterations [P].
- A Java replication (https://arxiv.org/pdf/2609.00362) found the reverse ordering on
  compiler-detectable mutations (compiler feedback Repair@1 94 %) [P]: precise, local
  diagnostics are repaired; vague ones are not.
- Olausson et al. (via https://arxiv.org/pdf/2308.03188): self-repair is bottlenecked by the
  feedback, not the fix [P].
- LMBuild (via R17/R19): references to never-placed parts were the leading failure; robot
  code studies report invented object arguments as a main error class
  (https://arxiv.org/pdf/2311.11183) and use an explicit object list as the mitigation
  (ProgPrompt; https://arxiv.org/pdf/2309.09919) [P].
→ Our error = line + construct + what was expected + **the corrected statement built from
the agent's own tokens** (copyable) + nearest valid names from the graph. The corrected
statement is the most specific feedback possible: we measure how often copying it verbatim
does what was meant (§3, gate ≥ 90 %).

### 0.5 Edit formats

Published apply rates (R19 Q3): AST/semantic edits 86–100 %; whole-file rewrite 83–100 %;
search/replace 62–100 % (0.94–0.95 exact-match in Diff-XYZ); unified diff 20.7–93.1 %, and 31
of 40 unified-diff failures were format failures [P]
(https://www.geometric.so/research/ast-edits; https://arxiv.org/html/2510.12487;
https://aider.chat/docs/unified-diffs.html). → statements are semantic operations on names,
with no line numbers and no copied context; a revision guard replaces the context lines a
diff uses to detect drift.

### 0.6 Domain languages that agents drive, and their measured failure modes

| language | domain | measured failure mode [P] |
|---|---|---|
| Blender Python (bpy) | scenes, modelling | open models fail to produce runnable geometry code > 75 % of BlenderGym tasks; frontier ~100 % executable but placement poor (VIGA placement N-CLIP 17.5); ≈ 79k output tokens per task (BlenderWorld); describing a 580-object block 115,868 tokens through blender-mcp (R16, R19) |
| CadQuery | CAD parts | compile 96.5 % with verification (CADCodeVerify); sweep/loft/shell make execution "plummet", L3 invalid rate 68–92 % (Text2CAD-Bench) (R16) |
| OpenSCAD / CSG | CAD | coarse; primitives only; frontier models default to primitives (LL3M) (R16) |
| Holodeck constraint DSL | room layout | expressiveness gaps, slow solving; lost 94 % of preferences to an imperative program + error correction (arXiv 2504.05482) |
| LayoutGPT-style coordinates | layout | metric coordinates poorly predicted (same) |
| Code as Policies / ProgPrompt | robot tasks | invented object/location arguments, lost state, ignored primitive preconditions (arXiv 2311.11183); format drift (RoboInspector, arXiv 2508.21378) |
| Game-engine MCP (Unity/Godot/Unreal) | scenes | replies over the 25k cap before paging; tool schemas 16.7k–27.9k tokens (R19) |

### 0.7 Design choices against that evidence

1. Semantic statements on stable paths, never diffs or line numbers (0.5).
2. One verb per line, English keywords, `key=value`, globs and `where` (0.2).
3. Units are mandatory on every dimensional number and cost 0–1 tokens (0.1); a missing unit is
   an error whose fix picks the unit that keeps the value plausible for the parameter (§3).
4. Relations and procedural statements before coordinates (0.2, 0.6).
5. Unknown names never pass silently: every miss lists the nearest names from the graph (0.4).
6. Errors carry the corrected statement (0.4), ≤ 60 tokens.
7. The reply is the consequence, not an echo (LANGUAGE.md §4); ≤ 40 tokens when nothing follows.
8. GBNF published for engines that take it (0.3); the card is ≤ 900 tokens for those that do not.
