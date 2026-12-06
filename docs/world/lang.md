# lang — one small language for making and changing worlds

Status: implemented in `crates/forma-world/src/lang/` (write side of `LANGUAGE.md` §4, §7–§9),
tests `crates/forma-world/tests/lang_*.rs`, benchmarks `bench/world/lang/`. Every number in
this document comes from a command named next to it; what is not verified says so.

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

## 1. Grammar

A **patch** is one or many statements, separated by `;` or new lines, applied atomically.
`#` starting a token comments out the rest of the line. An indented line after a `make`
belongs to it (form statements of a part, routed to the model track's registry).

```ebnf
patch    = [ "@r" int ] stmt { (";" | NL) stmt } [ "budget=" int ] ;
stmt     = make | set | put | drop | pattern | fasten | rule | pass ;
make     = "make" path ":" archetype [ size ] { word } { arg } [ "for" "each" selector ]
           { NL INDENT formstmt } ;
size     = qty [ "x" qty [ "x" qty ] ] ;
set      = "set" target assign { assign }
         | "set" path "." key ( "=" | "~" ) value { assign } ;     (* dotted form *)
put      = "put" target relation path { arg } ;
relation = "on" | "in" | "against" | "beside" | "near" | "under" | "centred" | "facing" ;
drop     = "drop" target ;
pattern  = "pattern" path ( ("around" | "along") path | "grid" int "x" int [ "x" int ] ) { arg } ;
fasten   = "fasten" path "to" path "with" int "x" word [ "on" word ] { arg } ;
rule     = "rule" assign { assign } ;
pass     = passhead { any token } ;     (* mate couple drive expect profile sweep boss hole round split extrude *)
target   = path | selector ;
selector = source [ "on" path ] [ "in" path ] [ "where" cond { "and" cond } ] ;
cond     = key op value | flag ;
assign   = key "=" value | key "~" dist ;
arg      = key "=" value ;
value    = qty | number | vector | dist | range | word | string ;
qty      = number unit ;                (* glued: 75cm, 9.81m/s2, 12m2 *)
unit     = atom [ digit ] { ("/" | "*") atom [ digit ] } ;
vector   = "(" value { "," value } ")" [ unit ] ;
dist     = ("normal" | "uniform" | "lognormal") "(" value "," value ")"
         | "choice" "(" value { "," value } ")" ;
range    = value ".." value ;
```

Lexical rules (`lang::lex`): a **word** is letters, digits and `_ . / * ? [ ] - @ '` (paths,
globs, handles `@q3`, members `bolts[7]`, Blender names `Cube.001`); a **number** may carry a
glued **unit** (`75cm`, `9.81m/s2`, `12m2`, `7.5deg/frame`); `"…"` quotes names with spaces;
symbols `= ~ : , ( ) .. > < >= <= !=`. Every token keeps its line and column.

**Units** (`lang::units`, mandatory on every dimensional value; `%` = 0.01):

| dimension | units |
|---|---|
| length | `mm cm m km um in ft` |
| mass | `g kg mg t lb` |
| time | `s ms min h` |
| angle | `deg ° rad turn` |
| frame | `frame` (for `deg/frame`) |
| area, volume | `m2 cm2 mm2`, `m3 cm3 l ml` (any atom with a power 1–4) |
| derived | `N kN Nm J W Pa kPa MPa bar Hz rpm K` |
| compound | atoms joined by `/` and `*`: `m/s`, `m/s2`, `kg/m3`, `g/cm3`, `N*m`, `deg/frame` |

Conversion to SI divides by the exact inverse of sub-unit scales (`350g` → 350/1000 = 0.35
exactly). Each key has a dimension (`lang::keys`); a value of the wrong dimension or without a
unit is an error with a repair (§3). Dimensionless keys (`scale friction restitution count
seed fps`) take plain numbers.

**Values**: numbers, quantities, vectors `(1,2,0)m` or `(1m,2m,0m)`, ranges `-40..40deg`,
words, strings, and **distributions** `normal(740mm,15mm)`, `uniform(8h,18h)`,
`lognormal(a,b)`, `choice(oak,beech)`. `key~dist` stores the distribution on the node
(`dist.<key>` text) and applies its mean / midpoint / first choice until the `dist` track
samples it.

**Targets** are a path or a selector everywhere a path is allowed. Paths are the graph's
(`graph_slice1.md` §2: shortest unique suffix, globs, `//`, `bolts[7]`, renamed paths); a glob
under a suffix (`apt_1/living/chair_*`) resolves its prefix first. Selectors are the graph's
(`source [in path] [where cond and …]`) plus lang sources and keys: `rooms` (containers with
walls, or tagged `kind=room`), a plural naming no node (`chairs` = things of stem `chair`),
`area width depth` (from the container's extent), `kind=<word>` (the node's `kind` text or
name stem). Handles `@qN` from `ask` work as targets and are re-evaluated at the current
revision first. Pass-through heads (`mate couple drive expect profile sweep boss hole round
split extrude`) are parsed (head + rest of the line) and routed to the registry (§10).

**Parser**: hand-written recursive descent (`lang::parse`, ~1,100 lines) with spans; no parser
generator (none is a dependency of this crate, a generator would not give the repairs of §3,
and the grammar is LL(2)). The canonical printer (`Stmt::print`) is its inverse: **5,000
random statements** (every statement kind, values, units, vectors, ranges, distributions,
selectors with scopes, flags and conditions, `for each`) print and re-parse to the same tree
and the same text (`tests/lang_grammar.rs::parse_print_parse_is_identity`).

## 2. Reference card and published grammar

`lang::card::CARD`, served by `forma-world spec`-style tooling; **770 tokens o200k_base,
772 cl100k_base** (≤ 900; estimator 897, test `reference_card_fits`):

```text
WORLD STATEMENTS (tool `world`; `world?` = dry run, applies nothing)
One statement per line or `;`. `#` comments. A patch applies whole or not at all.
`@r41` first = refuse if anything it touches changed after r41. `budget=N` last caps the reply.

make <path> : <what> [W x D x H] [material] [static|dynamic] [key=value]
  what: table desk chair stool sofa bed shelf bookcase cabinet counter island fridge
  wardrobe nightstand lamp vase cup jar book crate rug door plant bench, wall 4m,
  slab 5m x 4m, box 40cm x 30cm x 20cm, M8, a library part, group, room 4m x 3m, like <path>
  keys: at=(x,y,z)m count=N seed=N varied mass= role= yaw=
  books/chairs (a plural) or count=N: a group of N uses, placed in a row
  make each/island : island for each rooms where stem=kitchen and area>=12m2
set <target> key=value ...        change; key~normal(740mm,15mm) stores a distribution
  keys: material mass role scale width depth height size pos x y z yaw density
  friction restitution color finish floor label kind note hour name
put <target> on|in|against|beside|near|under|centred|facing <path> [gap=5cm]
drop <target>                      removes it and everything below it
pattern <path> around <path> count=6 [r=90cm] | along <path> count=5 [step=]
        | grid 4 x 3 [x 2] [step=50mm]          members are uses of one part
fasten <path> to <path> with 4 x M4 [on corners|edge|line]
rule gravity=1.62m/s2 seed=7 reach=2.1m door_clear=90cm
mate couple drive expect profile sweep boss hole round: other tracks (refused until built)

Targets: a path or a selector.
  path: kitchen/table, table (shortest unique suffix), car//bolt_*, bolts[7], @q3
  selector: <source> [in <path>] [where cond and cond ...]
  source: all things parts uses groups rooms chairs (things of that stem) @q3
          things on <path> | unsupported floating failing warning changed
  cond: key=value key!=value key>value (< >= <=); keys: name stem kind material
        mass size height width depth area x y z role finding part
Units are required on every dimensional number: mm cm m km in ft; g kg t lb;
  s ms min h; deg rad turn; m2 m3 l; m/s m/s2 kg/m3 N Nm Pa bar Hz rpm %;
  compounds with / and *: 7.5deg/frame. Vectors: (1,2,0)m or (1m,2m,0m).

Reply = what followed: r42 <changes old->new> · N nodes T ms; findings that appeared
(+FAIL/+WARN, with a literal fix) or cleared (-); moved quantities; defaults said once;
`holds:` what still holds. Errors: ERR CODE Lline verb: expected …; try: <corrected
statement> (near: names) — copy the `try:` text.
ask defaults <path> | ask outline | ask brief | ask find <selector> | ask changed
```

`lang::card::GBNF` (llama.cpp format, 1,056 o200k tokens; not part of the card) is checked
offline with XGrammar (`bench/world/lang/gbnf_check.py`): it compiles, accepts **33/33**
valid statements (every common and bulk statement below plus multi-statement patches with a
guard and a budget) and rejects **5/5** malformed ones (a dimensional value without a unit,
`put cup`, a misspelt verb, `==`, a bare `drop`). Units are enforced by the grammar per key
(`height=75` cannot be generated). Not checked: llama.cpp itself (not installed here).

**Token targets** (`tests/lang_grammar.rs`, tiktoken in `bench/world/lang/card_tokens.py`):
the **common set** is the single-object edits an agent writes most: one parameter, a
relation, a drop, a make from an archetype, a small pattern, a rule, a guard, a copy (22
statements). All are **≤ 12 tokens** in both tokenizers (median 7, max 12: `set table
height~normal(740mm,15mm)`). Bulk statements (6; one line for many objects or a full size)
are 12–21 tokens (`make each/island : island for each rooms where stem=kitchen and
area>=12m2` 19; a full size `box 40cm x 30cm x 20cm` 17) — LANGUAGE.md sets no target for
them; the test pins ≤ 24 estimated.

| common statement | o200k | | common statement | o200k |
|---|---:|---|---|---:|
| `set table height=75cm` | 6 | | `put cup on table` | 4 |
| `set kitchen/table material=oak` | 6 | | `put lamp beside bed gap=5cm` | 8 |
| `set cup mass=350g` | 6 | | `drop kitchen/chair_3` | 6 |
| `set lamp pos=(1,2,0)m` | 10 | | `drop things on table` | 4 |
| `set chair_3 yaw=90deg` | 8 | | `make kitchen/table : table` | 5 |
| `set table height~normal(740mm,15mm)` | 12 | | `make kitchen/island : island oak` | 7 |
| `set kitchen/chair_* material=oak` | 8 | | `pattern chair around table count=6` | 7 |
| `set chairs where material=pine material=oak` | 9 | | `rule gravity=1.62m/s2` | 9 |
| `@r41 set table height=75cm` | 9 | | `make kitchen/chair_5 : like chair_1` | 11 |

## 3. Errors that fix themselves

Format (≤ 60 estimated tokens, enforced by `LangError::render`, which drops nearest names
first, then shortens the message, never the fix while it fits):

```text
ERR <CODE> L<line> <construct>: <what was expected>; try: <corrected statement> (near: <names>)
nothing applied
```

The corrected statement is built by applying a **repair** (a span of the agent's own text
replaced) and re-parsing and re-resolving the result against the world, up to four repairs;
only a statement that parses and lowers is offered. Resolution suggestions keep the agent's
written prefix and change only the misspelt segment (`apt_2/livng/table` →
`apt_2/living/table`, never another flat's table).

| code | when | example (from the corpus) |
|---|---|---|
| `UNIT` | a dimensional value without a unit, or an unknown unit | `ERR UNIT L1 set: mass needs a mass unit (kg g); try: set apt_2/living/chair_2 mass=34kg` — the unit is the one that keeps the value nearest the parameter's current value |
| `DIM` | a unit of the wrong dimension | `height=2kg` → `height takes a length, not a mass (kg); try: … height=2m` |
| `UNKNOWN_HEAD` | a misspelt verb or a synonym | `ERR UNKNOWN_HEAD L1 SET: no verb 'SET'; try: set apt_3/kitchen/fridge height=81cm (near: set)` (`place`→`put`, `delete`→`drop`, `create`→`make`, `ste`→`set` by transposition distance) |
| `UNKNOWN_NAME` / `AMBIGUOUS` | a path that resolves to nothing / to several | `ERR UNKNOWN_NAME L1 set: no node 'apt_1/bedroom/wardroeb'; try: set apt_1/bedroom/wardrobe mass=46kg (near: apt_1/bedroom/wardrobe)` |
| `ORDER` | target after values, relation first, verb second, path and archetype swapped | `ERR ORDER L1 set: set <target> key=value: the target comes first; try: set apt_2/living/chair_2 mass=10kg` |
| `SEPARATOR` | `,`/`and`/`&&` between statements, `.` for `/`, `,` between assignments, missing `=` or `:` | `ERR SEPARATOR L1 set: statements are separated by ';'…; try: set …height=84cm; put … on apt_2/kitchen/counter` |
| `SELECTOR` | `wher`, `==`, `&&`, an unknown key or flag | `ERR SELECTOR L1 set: no selector key 'materal'; try: set chairs in apt_1/living where material=wood material=walnut (near: material)` |
| `UNKNOWN_KEY` | a parameter no statement takes | `materail=oak` → `try: … material=oak` |
| `VALUE` | a missing or ill-typed value | `ERR VALUE L1 set: 'height' needs a value, e.g. height=75cm` (no `try:` — the value cannot be inferred) |
| `QUESTION` | a fact the engine must not default | `make k/b : box` → `how big is b? a box has no default size; e.g. make k/b : box 40cm x 30cm x 20cm`; an unknown archetype asks for size and material |
| `EXISTS`, `EMPTY`, `NO_ROOM` | name taken (fix: the next free name), nothing matches, no free spot | |
| `NOT_AVAILABLE` | a pass-through head no track has registered | `ERR NOT_AVAILABLE L1 mate: 'mate' statements come with the mech track, not in this build yet; nothing applied` |
| `STALE` | the `@rN` guard refused | §4 |

**Corpus** (`lang::corpus`, `tests/lang_errors.rs`; `lang_bench corpus`): 315 malformed
statements, 45 per class, generated by seeded mutation of valid statements written against a
150-thing apartments world (single and two-statement patches; set height/width/mass/
material/pos, put, drop, make, glob and selector edits). For each mutant the reply's `try:` is
applied verbatim to a fresh world (in a two-statement patch it replaces the statement it
corrects) and the content hash is compared with what the original did:

| class | cases | fix does what was meant | outcome |
|---|---:|---:|---|
| dropped unit | 45 | 45 (100 %) | |
| wrong keyword (typos, synonyms, capitals) | 45 | 45 (100 %) | |
| misspelt path (name or room segment) | 45 | 45 (100 %) | |
| wrong order | 45 | 45 (100 %) | |
| missing value | 45 | **0 (0 %)** | 45 × asks for the value, no `try:`, nothing applied |
| bad selector | 45 | 45 (100 %) | |
| mixed separators | 45 | 45 (100 %) | |
| **total** | **315** | **270 (85.7 %)** | worst error 60 estimated tokens; 0 mutants silently did something else |

**Gate (≥ 90 %) not met: 85.7 %.** Cause: a missing value cannot be recovered without guessing
(`height=` — any number offered would be the engine inventing a dimension), so with seven
equally weighted classes the reachable maximum is 6/7 = 85.7 %. The six recoverable classes
are at 100 %. What would close it: none within the rule "no guessing"; a corpus weighted by
how often agents actually make each mistake (the lead's real-agent runs) would give the rate
that matters. Caveat on the 100 %: the mutation operators and the repairs were written by the
same builder; an independently written mutation set is the honest next test.

## 4. Patches

`LangSession::call("world", text)` (and `"world?"` or a leading `?` for a dry run):

1. **Parse** every statement; any error → all errors are returned, nothing applied.
2. **Order** by dependency (order-free within a patch): `drop P` that a `make P` replaces →
   `make` (shallow paths first; `for each` after plain) → `rule` → `set` → `pattern` →
   `fasten` → `put` (a `put a on b` after any `put b …`) → pass-through heads → `drop` (all
   drop targets are resolved before any is removed, so `drop table; drop things on table`
   works). Ties keep the written order.
3. **Lower and apply** statement by statement on the live graph (`lang::ops`: the graph's
   `Op`s plus `Add`, `SetBox`, `Rule`), keeping an undo record per op. Any failure — a
   resolution error, a refused op, an injected test failure — undoes everything in reverse,
   refreshes the memo layer, and returns the error with its fix; **nothing is half-applied**.
4. **Guard** `@r41`: if any pre-existing node the patch touched changed after r41, the patch is
   undone and refused with the patches that changed them:
   `ERR STALE L1 patch: apt_1/living/table changed since r0; nothing applied; re-read, then resend with @r1` + `r1: set apt_1/living/table height=80cm`.
5. **Diff** (§5). A dry run stops here and undoes; otherwise the revision is committed: graph
   memory (`mtime`, touched), the graph journal (graph ops, appeared/cleared findings — so
   `ask changed`, `brief`, `journal` see lang patches) and the lang journal (`LEntry {rev,
   text, ops}`: the source of truth for replay).

Tests (`tests/lang_patch.rs`, all green): failure injected after **every statement index of 6
mixed patches (18 cases)** leaves content hash, revision, journal and root finding tallies
unchanged; order-free (same hash for both orders); guard refuses with the difference and
passes when untouched; dry run reply equals the real reply and changes nothing; **replay of
the journal (also through JSON lines) reproduces the hash** after 36 patches including
procedural makes, patterns, rules, distributions and selectors; delegated legacy forms are in
the journal too.

## 5. The consequence diff

```text
r1 apt_1/living/table height 75->90cm · 22 nodes 1.18ms        changed parameters, recompute
+FAIL TOPPLE vase: … -> world put vase on table                findings that appeared
WARN expect clear: … -> lift <= 8.4 mm                         expect-track lines (salience ≥ 90)
-WARN MATERIAL apt_1/living/chair_4                            findings that cleared
apt_1/living/vase rests on apt_1/living/table (was side_table)  derived changes
apt_1/kitchen mass 15632->16726kg (+7%)                         (beyond 5 % relative)
defaults island: 180x90x90cm, oak, static, on floor            said once
holds: 0 FAIL 2 WARN · 14 expects                              what still holds
```

Header: up to ~26 tokens of change items (`set` on many nodes is one item: `256 things
material -> pine (was oak)`; creations `+path`, removals `-path (+3 below)`), then `+N more`,
recomputed node count and time. Derived quantities: support changes of touched things, mass
and size of their two nearest containers beyond `threshold` (5 %). Lines are ordered by
salience and fitted to the budget (`budget=N`, default 300); for tiny budgets the counters,
then the holds line, then header words go. Measured: **120 random single-node edits at 1,000
things, random budgets 30–330: no reply over budget; every reply with nothing notable ≤ 40
estimated tokens** (typically 25–37; latency table below: median 33–42 including long paths).

## 6. Defaults said once

`make` resolves its word to a library part already in the world (a new use of it), a
built-in archetype (29: furniture, building elements, fasteners `M3`–`M24`; a library part is
created once and used), a container (`group place room zone building`), or a copy (`like
<path>`). What is not stated is defaulted and **said once** in one line, and stored on the node
(`ask defaults <path>`):

```text
defaults island: 180x90x90cm, oak, static, on floor
defaults books: as book 20x4x25cm, dynamic, count=14 (fills the free 1m), on building_1/floor_1/apt_1/living/wall_shelf
```

Placement: `at=(x,y,z)m` (base centre, whatever the part's local origin: corner, middle or
base), else on top of the parent when the parent is a thing,
else a free spot on the container's floor (the graph session's search: nearest free spot,
touching nothing, outside door zones); when a `put` in the same patch places the new thing
(`make x : like y; put x on z`), no free floor spot is needed. **Questions instead of guesses**: a `box`, `wall`,
`slab` or `beam` without its size, an unknown archetype without size and material, a make in
an empty container without `at=` — each is an error that asks one precise question, and
nothing is applied (`defaults_are_said_once_and_queryable`).

## 7. Bulk and procedural writes

* `set <selector> …` over thousands of nodes in one statement; the reply summarises. On the
  9,850-thing world (`lang_bench demo`): `set things where material=wood material=oak` →
  `r1 3800 things material -> oak (was wood) · 31912 nodes 189.95ms`, then the cleared
  findings by salience, cut at the budget (299 estimated tokens at the default 300).
  Physical keys set on a container apply to the things below it; text keys to the container.
* `pattern <path> around|along <path> count=N | grid A x B [x C]` makes **uses** of the
  source's part (the source becomes member 1); members are named `<stem>_<k>`.
* `make shelf/books : books count=40 varied seed=7` makes a group of N addressable uses
  (`books/book_17`) of 1–3 library variants chosen by the seed, in rows on the parent thing's
  top or the container's floor, skipping occupied spots; too many for the space is `NO_ROOM`
  with the count that fits. **Not lazy**: the members are materialised as uses at once (a use
  is one node; T32 places 5,120 objects in 229 ms). Lazy materialisation would need the graph
  to hold a pattern node expanded on demand.
* Conditional global edits: `set rooms where stem=kitchen and area>=12m2 …`, `make
  each/island : island for each rooms where …` (one per match, defaults said once).
* Output tokens per placed object: **T32, 6.58 o200k tokens written per placed object**
  (5,120 objects from 65 patches) and 3.28 read (§9.2).

## 8. Compatibility

| form | where | status | as a lang statement |
|---|---|---|---|
| `world open <file>` | session | unchanged (old grammar first; reply byte-identical) | — |
| `world show [name]` | session | unchanged | — (`ask outline` on graph worlds) |
| `world set a.mass=0.3 a.material=x gravity=1.62 fps=24 seed=7` | session | unchanged | `set a mass=300g material=x`; `rule gravity=1.62m/s2 fps=24 seed=7` |
| `world place a on(b) near(c,0.1,0.4) …` | session | unchanged | `put a on b` (`against beside near facing` map to the calls) |
| `world check` | session | unchanged | — |
| lang text on a session | session | **new**: the old grammar rejects it, `lang::compat` maps `put`, `set` of `mass material role friction restitution`, `rule gravity seed fps` onto the forms above — the reply is the old form's reply, byte for byte (test); anything else → `NOT_AVAILABLE` naming what a session can take | |
| `set <sel> material= mass= scale= role=` | graph | old entry unchanged; lang same statement, same effect (hash-equal test) | same |
| `set <sel> pos=(x,y,z)` | graph | same effect | `pos=(x,y,z)m` — units mandatory; **lang carries what rests on the thing** (old `set pos` does not; old `move` does) |
| `put a on b`, `put a in c` | graph | same effect when the spot is free (same algorithms); lang's `put … on` additionally moves to the nearest free spot on the top when the old spot is taken, and refuses with `NO_ROOM` when there is none (the old form would overlap) | same |
| `drop <sel>` | graph | same effect | same |
| `drop things on x` | graph | **different by design**: lang's `things on x` also takes what rests on those things (a jar stacked on a jar), the old form only what touches x (test `things_on_is_transitive_in_lang`) | same text |
| `rename a b` | graph | delegated, reply identical | `set a name=b` (same effect) |
| `make a like b at (x,y,z)` | graph | delegated, reply identical | `make a : like b at=(x,y,z)m` (same effect) |
| `move <sel> to/by (…)`, `goal <text>`, `dry <stmt>` | graph | delegated through `LangSession`, reply identical, recorded in the lang journal | `set … pos=` / — / `world? <stmt>` |
| `@rN <stmt>` | graph | same refusal | `@rN` on the patch |

Tests: `tests/lang_compat.rs` (6): every SPEC.md `world` example parses with the old grammar;
13 old graph forms have the same content hash through lang; 6 delegated forms reply
identically (modulo wall time); 4 lang texts on a Blender-backed session reply exactly as the
old forms; `drop` on a session is `NOT_AVAILABLE`; a text that is neither keeps the old error.

## 9. Benchmarks (`bench/world/lang/`)

Runner: `cargo run --release -p forma-world --example lang_bench -- edits|t32|latency|corpus|demo
--out DIR`. Big outputs (world exports, `.blend` files) go to a scratch directory, never the
repository; the tables below are copied from the runs named.

### 9.1 Edit suite (200 tasks, four interfaces)

`lang_bench edits` generates 200 seeded tasks, 25 per class (move with what rests on it,
retarget onto another support, resize, replace by another library part, bulk material change
in a scope, conditional material change by height, add with a relation, remove with
dependents) over three generated worlds: apartments with **148, 985 and 9,850 things** (80,
70 and 50 tasks). Each task has a plain-text brief naming objects by full path
(`briefs/edit_tasks_{ours,blender,json}.md`, for the lead's real-agent runs), a spec, and
our reference statement, applied on a fresh world and exported. `edit_suite.py` then:

* writes the **JSON whole-file** solution (read the file, write it back edited) and the
  **JSON Patch** solution (read the file to find indices, send RFC 6902 ops) with its own
  geometry code;
* runs the **Blender Python** solutions (one script per task, objects named by path) on the
  same world exported to `.blend` (the mapping of `bench/world/scale/export_blend.py`)
  and by `export_blend_fast.py` (the same mapping without rigid-body settings, which the
  truth checks do not read; adding them one operator call per object is quadratic — the
  shared exporter ran > 15 min on the 9,850-thing world and was stopped; the fast variant also
  defaults absent rotation/scale and tags library meshes with their part path), used for every
  world in the final runs, then dumps the saved scene with `dump_blend.py`;
* grades **every interface with `truth.py`**, which reads only exported records (ours: the
  engine's JSON export after our statement; JSON: the edited file; Blender: the dump) and
  shares no code with any solution: the asked change happened (positions/bounds to 1 mm,
  materials, parts, existence), nothing else changed (all other things identical to 1e-9 m
  in JSON, 1e-4 m in `.blend`: Blender stores float32), nothing else was added or removed;
* counts tokens with tiktoken (o200k_base, cl100k_base): what the agent sends (`in`) and
  what it reads (`out`).

**Two columns** (lead's request): the same eight task classes on the generated worlds
above and on **worlds by an independent author** (`bench/world/foreign_dev`, 12 worlds:
office and workshop themes, 88–1,032 things, seeds c29/s21/s22; deep site/building/room/
fixture/item hierarchies, corner and centre local origins, rotated parts, implicit
containers, `props` and `rule` nodes). The foreign worlds are read by `lang::import`
(interim, until the graph track's `world open` lands) and exported by the same exporter as
everything else; an untouched world round-trips exactly (`tests/lang_import.rs`; the author's
rounded quaternions are kept as written, not re-normalised). Their tasks are chosen by
`lang_bench edits --foreign` from geometry and structure only (supports by top height and
area, small dynamic things, upright things for resizing, uses and library parts, stems with
≥ 3 members in a container); no theme, name or property of this author is used. A retarget
or add task is generated only if the engine's free-spot search finds room on the support
(feasibility from geometry; the independent JSON reference found a spot for every one of
them too). 186 foreign tasks (replace: 18, where the world has uses and alternative
library parts). Median in+out tokens (o200k), truth-check passes:

| class | column | tasks | ours ok | blender ok | json ok | ours | blender | json_patch | json_whole | blender/ours |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| add | generated | 25 | 25 | 25 | 25 | 110 | 534 | 92198 | 184294 | 4.9 |
| add | foreign | 24 | 24 | 24 | 24 | 122 | 491 | 89348 | 178601 | 4.0 |
| bulk | generated | 25 | 25 | 25 | 25 | 109 | 219 | 92370 | 184222 | 2.0 |
| bulk | foreign | 24 | 24 | 24 | 24 | 50 | 225 | 89366 | 178526 | 4.5 |
| conditional | generated | 25 | 25 | 25 | 25 | 247 | 227 | 93404 | 184142 | 0.9 |
| conditional | foreign | 24 | 24 | 24 | 24 | 55 | 238 | 89350 | 178526 | 4.3 |
| move | generated | 25 | 25 | 25 | 25 | 78 | 277 | 92141 | 184222 | 3.6 |
| move | foreign | 24 | 24 | 24 | 24 | 100 | 279 | 89330 | 178537 | 2.7 |
| remove | generated | 25 | 25 | 25 | 25 | 105 | 258 | 92180 | 183704 | 2.5 |
| remove | foreign | 24 | 24 | 24 | 24 | 142 | 257 | 89292 | 177521 | 2.0 |
| replace | generated | 25 | 25 | 25 | 25 | 94 | 221 | 92133 | 184222 | 2.4 |
| replace | foreign | 18 | 18 | 18 | 18 | 166 | 277 | 89927 | 179719 | 1.6 |
| resize | generated | 25 | 25 | 25 | 25 | 54 | 158 | 92172 | 184254 | 2.9 |
| resize | foreign | 24 | 24 | 24 | 24 | 76 | 155 | 89298 | 178534 | 2.3 |
| retarget | generated | 25 | 25 | 25 | 25 | 186 | 422 | 92150 | 184230 | 2.3 |
| retarget | foreign | 24 | 24 | 24 | 24 | 139 | 423 | 89302 | 178537 | 3.0 |
| **all** | generated | 200 | 200 | 200 | 200 | 103 | 256 | 92150 | 184222 | 2.5 |
| **all** | foreign | 186 | 186 | 186 | 186 | 99 | 259 | 89303 | 178526 | 3.3 |

generated: tasks where ours costs more tokens than the Blender script: 19/200

foreign: tasks where ours costs more tokens than the Blender script: 5/186

**All four interfaces pass the truth checks on every task in both columns** (200 + 186).
The full per-class × world-size tables are in `results/edit_suite.md` (generated) and
`results/edit_suite_foreign.md` (foreign). Running on the foreign worlds found and fixed
four engine defects, each now covered by a test or the suite: `put … on` dropped a thing
onto whatever already stood on the support (now: nearest free spot on the top, else
`NO_ROOM`); `make P : library/path/part` was mistaken for swapped arguments; `make` placed a
library part whose origin is not its base centre at the wrong height; in `drop P; make P`
the make re-resolved P's prefix after the drop (ambiguous in deep hierarchies). The Blender
arm also needed two harness fixes (stale world matrices until a depsgraph update; objects
without a material slot) — those were my reference scripts' bugs, not Blender's.

Reading: these are **scripted minimum** costs, not agent runs. Ours: median 103 tokens
(generated) and 99 (foreign), 1 call, nearly flat in world size. JSON grows with the file
because the agent must read it to edit it. Blender Python is flat and a median 2.5×
(generated) / 3.3× (foreign) ours: a correct script computes contacts, free spots and bounds
itself, which our statements leave to the engine. Ours costs more than the Blender script on
19/200 generated and 5/186 foreign tasks — mostly the conditional class on the generated
worlds, where the reply lists the material findings that cleared (≈ 250 tokens): a
consequence an agent may want, but tokens nonetheless. On the foreign worlds the engine's
own checks are known to report many false findings (lead's measurement); they show up in our
replies as appeared/cleared lines and inflate our read tokens there. Real agents add discovery and retries to every interface; those runs
are the lead's (briefs provided).

### 9.2 T32: a 5,000-object district and 10 global edits

`lang_bench t32` builds the district of `t32_programme.txt` (64 houses × 3 rooms with walls,
doors and slabs; furniture; 36 books, 6 jars, 3 stools per house) with a **scripted reference**
of 65 patches, then applies the programme's 10 global edits. `t32_check.py` checks everything
from the exported worlds only (programme counts per house and room, each edit's effect, and
**byte-identical JSON of every object an edit does not address**):

| measure | value |
|---|---|
| placed objects | **5,120** (5,200 after the edits) |
| build: tokens written (o200k / cl100k) | 33,673 / 33,801 = **6.58 per placed object** |
| build: reply tokens read | 16,785 = 3.28 per placed object |
| build wall time | 228 ms (65 patches) |
| programme counts (64 houses × 22 kinds × rooms) | all as written |
| findings after build / after the 10 edits (engine's collision, support, stability, door, reach checks) | 0 FAIL 0 WARN / 0 FAIL 0 WARN |
| untouched objects changed by an edit | **0** in all 10 edits |

| # | edit | objects addressed | in (o200k) | out (o200k) |
|---:|---|---:|---:|---:|
| 1 | `make each/island : island for each rooms where stem=kitchen and area>=14m2` | 22 islands | 19 | 45 |
| 2 | `set chairs material=pine` | 256 | 5 | 235 |
| 3 | `set tables height=76cm` | 64 | 6 | 32 |
| 4 | `set things in district where stem=jar material=ceramic` | 384 | 12 | 227 |
| 5 | `make each/rug : rug 160cm x 120cm for each rooms where stem=living` | 64 rugs | 20 | 47 |
| 6 | `set wardrobes material=walnut` | 64 | 6 | 27 |
| 7 | `drop things on district/house_1/kitchen/counter` | 6 | 12 | 54 |
| 8 | `set beds width=1.8m` | 64 | 8 | 31 |
| 9 | `set sofas material=leather` | 64 | 6 | 27 |
| 10 | `rule reach=2.3m` | rule | 7 | 24 |

Honest limits: the programme was written by this builder together with its reference script,
and the layout numbers were adjusted twice while building it (a bedroom door clear zone, a
chair radius, books per shelf) — the final run is what is reported; no agent wrote it. The
"rule check" counts the programme; it does not judge whether the district is pleasant.

### 9.3 Latency of a one-node edit

`lang_bench latency` (release; 60 single-node edits per size — `set` of material, height or
mass on a table, sofa or bookcase by its shortest unique path; apartments seed 31; idle
4-core machine, load average 0.9–1.9):

| things | load ms | edit ms median | p90 | max | lower+apply | refresh+findings | reply | nodes recomputed (median) | reply tokens (median, est.) |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 148 | 1 | 0.06 | 0.07 | 0.13 | 0.01 | 0.04 | 0.01 | 20 | 33 |
| 985 | 6 | 0.13 | 0.16 | 0.20 | 0.01 | 0.10 | 0.01 | 22 | 37 |
| 9,850 | 87 | 0.42 | 0.47 | 0.55 | 0.05 | 0.34 | 0.01 | 22 | 42 |
| 98,500 | 900 | 0.65 | 0.73 | 0.82 | 0.10 | 0.51 | 0.01 | 22 | 42 |

**Gate (independent of size within 2×) not met**: 0.06 → 0.65 ms from 10² to 10⁵ (10.8×;
10³ → 10⁵ 5×). The work is flat — 20–22 nodes recomputed at every size — and the lang
phases are small (parse+lower+apply 0.01–0.10 ms, reply 0.01 ms); the growth is in the
graph memo layer's re-derivation of those nodes (`refresh+findings`, 0.04 → 0.51 ms;
callgrind of the run puts `Derived::compute_local`, its grid queries and `NodeId` sorts on
top). An attempt to skip the root aggregate (refresh only the touched containers, keep
running finding tallies) changed nothing measurable and was reverted. What would close it:
a constant-cost local derivation in `graph/derive.rs` (another builder's file). In absolute
terms a local edit stays under 1 ms at 10⁵ things.

### 9.4 Property and gate tests (`cargo test -p forma-world --test lang_*`)

| test file | what it proves |
|---|---|
| `lang_grammar.rs` (6) | parse→print→parse identity on 5,000 random statements; card ≤ 900; 22 common statements ≤ 12 tokens; 6 bulk statements ≤ 24; card examples parse; every reserved head parses and is refused precisely (NOT_AVAILABLE naming its track, ≤ 60 tokens, world unchanged) |
| `lang_errors.rs` (1) | the 315-statement corpus (§3): six classes ≥ 90 % (measured 100 %), missing values never offered a fix, every error ≤ 60 tokens, no mutant silently did something else |
| `lang_patch.rs` (10) | atomicity under injected failures at every statement index; order-free; guard; dry run; replay (also via JSON lines); budgets and ≤ 40-token quiet replies; defaults said once and questions; expectation hook and registered heads; bulk/procedural at 10⁴; form statements routed with their part |
| `lang_compat.rs` (6) | §8 |
| `lang_import.rs` (2) | foreign worlds round-trip exactly through import → export; `put … on` an occupied top finds a free spot or refuses, never overlaps |
| unit tests in `src/lang` (6) | lexer, units, parser repairs, compat translation |

## 10. Interfaces left for other tracks

**Registry** (`lang::registry`, held by every `LangSession` as `s.reg`):

```rust
pub trait Head: Send {
    fn lower(&mut self, head: &str, rest: &str, cx: &mut HeadCx)
        -> Result<(Vec<LOp>, Option<String>), LangError>;   // ops + one line for the reply
}
pub struct HeadCx<'a> { pub g: &'a Graph, pub d: &'a mut Derived,
                        pub subject: Option<String>,   // the part of an indented form statement
                        pub rev: u64 }
pub trait ExpectReport: Send {
    fn after_patch(&mut self, v: &mut PatchView) -> ExpectLines;
}
pub struct PatchView<'a> { pub g: &'a Graph, pub d: &'a mut Derived,
                           pub changed: &'a [NodeId], pub stale: &'a [NodeId],
                           pub rev: u64, pub dry: bool }
pub struct ExpectLines { pub lines: Vec<ExpectLine>, pub holding: usize, pub rechecked: usize }
pub struct ExpectLine { pub salience: u32, pub text: String }   // ≥ 90 for a violation
impl Registry { pub fn register(&mut self, head: &str, h: Box<dyn Head>);
                pub fn report(&mut self, r: Box<dyn ExpectReport>); }
```

* **expect**: `s.reg.register("expect", …)` lowers `expect <claim>` to ops (e.g. an `Add` of an
  `expect` node with the claim as text and links to what it depends on — applied atomically
  with the rest of the patch, journaled and replayed); `s.reg.report(…)` contributes the truth
  changes to every patch reply (placed by salience: after new FAILs, before new WARNs) and
  the `· N expects` count of the holds line. Tested with a mock (`expectation_hook_and_registered_heads`).
* **model**: `profile sweep boss hole round split extrude` register the same way. Indented
  lines under `make <part> : …` are routed with `cx.subject = Some(<part path>)` (the part is
  made in the same patch; tested with a mock `hole`).
* **mech**: `mate couple drive` register the same way; a `drive` handler that needs the
  revision gets `cx.rev`.
* Until registered, each head is refused with `NOT_AVAILABLE` naming its track; nothing is
  applied.

**Proposed additions to `graph/**`** (read-only here; exact signatures):

1. `journal::Op::Add { path: String, kind: String, spec: Spec }`, `Op::SetGeom { path:
   String, lo: [f64; 3], hi: [f64; 3] }`, `Op::Rule { key: String, value: String }` with
   `Spec` as in `lang::ops::Spec` — so the graph journal alone replays lang patches (today
   the lang journal, `LangSession::journal`, is the replay source; the graph journal gets the
   graph-representable ops for `ask changed/brief/journal`).
2. `pub fn journal::touch(g: &mut Graph, d: &mut Derived, id: NodeId)` (duplicated in
   `lang::ops::touch`) and `#[derive(PartialEq)]` on `derive::Rules`.
3. `pub fn Derived::set_rules(&mut self, g: &Graph, rules: Rules)` re-deriving what depends on
   the changed rule (lang rebuilds the memo layer, 11–21 ms at 5,000 things).
4. Selector keys `area width depth`, the `rooms` source and `kind=<word>` text matching in
   `select::KEYS`/`eval` (lang evaluates them on top today).
5. `bench::export_json` should carry `params.text` (distributions, `floor`, `kind`, …):
   today truth checks cannot see text parameters, so the edit suite uses geometry and
   materials only.
6. The latency gate (§9.3) needs the per-node derivation cost to stop growing with world size
   (`compute_local` and its grid queries dominate a callgrind profile of the edit path).

**Import** (`lang::import::from_export(&Value) -> Result<(Graph, Rules), String>`): reads
`forma.graph-export/1` into a graph (implicit containers made as groups, library flags
inherited, `props`/`shape` as text, rules and gravity kept). Interim: when the graph track's
`world open <file>` lands, this should be replaced by it (or become its implementation).

**Contract changes outside `src/lang` (listed as required)**: `src/lib.rs` (`pub mod lang;`),
`src/surface/world.rs` (10 lines: a text the old grammar rejects goes to
`lang::compat::session_text`; marked `CONTRACT CHANGE (lang)`), `Cargo.toml` (the
`lang_bench` example).

## 11. Limits, said plainly

* Real agents have not been run; every token and call number here is a scripted minimum.
* The foreign column uses one author's development split; the test of record (other themes,
  another author) has not been run here. Task feasibility for retarget/add was decided with
  the engine's free-spot search (an independent reference also found room for each).
  The briefs for the lead's runs are in `bench/world/lang/briefs/`.
* The error corpus misses the 90 % gate (85.7 %) because a missing value cannot be inferred;
  its six other classes are 100 % on mutations written by the same builder as the repairs.
* The latency gate (≤ 2× from 10² to 10⁵) is not met (§9.3); the lang part of the edit path
  is not where the time grows.
* On Blender-backed sessions only `put`, physical `set`s and `rule` are carried (mapped to the
  old forms); `make`, `drop`, selectors and patterns need a graph world. Lowering graph ops to
  session overrides is the graph slice's open item.
* `make … count=` materialises its members at once (uses, one node each); nothing is lazy yet.
* Distributions are stored and their mean/midpoint/first choice is applied; sampling is the
  `dist` track's.
* `fasten` places stand-in fastener boxes (d × d × 3d) at corners/edge/line and records a
  `fasten_*` group with links; it is not a joint and has no preload.
* `set … pos/x/y/z` carries what rests on the thing (an intentional difference from the old
  graph `set pos`, documented in §8).
* The first commit on this branch carries a co-author trailer naming a model, against the
  brief; later commits do not. Rewriting the pushed history needs a force push the session was
  not allowed to make.
