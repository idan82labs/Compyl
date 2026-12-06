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
stmt     = make | set | put | drop | pattern | fasten | rule | pass | "confirm" ;
           (* confirm: apply the destructive patch whose dry run was just shown *)
make     = "make" path ( ":" ( archetype | "like" path ) [ size ] | size )   (* a size alone: a box *)
           { word } { arg } [ "for" "each" selector ] { NL INDENT formstmt } ;
size     = qty [ "x" qty [ "x" qty ] ] | number "x" number [ "x" number ] unit ;  (* 40x30x20cm *)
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
selector = source [ ( "on" | "above" ) path ] [ "in" path ] [ "where" cond { "and" cond } ] ;
           (* on: resting on it directly; above: at any depth. Not in put, where on/in relate. *)
cond     = key op value | flag ;
assign   = key "=" value | key "~" dist | relkey "+=" value ;   (* spaces around = are allowed *)
relkey   = "pos" | "x" | "y" | "z" | "yaw" ;     (* += adds to the current value; set only *)
comment  = "#" { any char but NL } ;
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
glued **unit** (`75cm`, `9.81m/s2`, `12m2`, `7.5deg/frame`); a size may give the unit once
(`40x30x20cm`); `"…"` quotes names with spaces;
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
unit is an error (§3: a repair only when it is the one unit that fits). Dimensionless keys
(`scale friction restitution count seed fps`) take plain numbers. Two documented exceptions:
a **plain angle is degrees** (`yaw=90`; a small fractional one such as `yaw=1.57` looks like
radians and is refused with the question, offering `1.57rad` only when it is a multiple of
π/4), and a **plain `hour` is the hour of the day** (0–24).

**Bounds** (`lang::session::bound`): every value is finite; sizes in (0, 1 km], positions
within 100 km, masses in (0, 10,000 t], angles within ±3,600°, `scale` in (0, 1000], gravity
≤ 1,000 m/s², rule lengths in (0, 100 m]. Outside them: `RANGE`, nothing applied, no fix.

**Relative values**: `set x pos+=(0.2,0,0)m`, `x+=30cm`, `yaw+=90deg` — added to the current
value (only `pos x y z yaw`; `+=` elsewhere is an error without a fix, since `=` would set the
increment as the value).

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
`<source> on <path>` (resting on it **directly**, the graph's `things on`) and `<source> above
<path>` (resting on it **at any depth**) after any source, `area width depth height
elevation` (from the bounds or container extent), `kind=<word>` (the node's `kind` text or
name stem). **One meaning per word**: `height` is the size, in `set` and in selectors alike;
the level of a thing's bottom is `elevation`; `x y z` are its centre (the graph's keys).
Library parts never shadow world things: `table` resolves to the one world table even when
`lib/table` exists; a library part is named by its library path. Handles `@qN` from `ask` work as targets and are re-evaluated at the current
revision first. Pass-through heads (`mate couple drive expect profile sweep boss hole round
split extrude`) are parsed (head + rest of the line) and routed to the registry (§10).

**Parser**: hand-written recursive descent (`lang::parse`, ~1,100 lines) with spans; no parser
generator (none is a dependency of this crate, a generator would not give the repairs of §3,
and the grammar is LL(2)). The canonical printer (`Stmt::print`) is its inverse: **5,000
random statements** (every statement kind, values, units, vectors, ranges, distributions,
selectors with scopes, flags and conditions, `for each`) print and re-parse to the same tree
and the same text (`tests/lang_grammar.rs::parse_print_parse_is_identity`).

## 2. Reference card and published grammar

`lang::card::CARD`, served by `forma-world spec`-style tooling; **900 tokens o200k_base,
902 cl100k_base** (≤ 900 o200k, measured with tiktoken by `card_tokens.py`, which stores the
count with the exact card text in `results/card_tokens.json`; `reference_card_fits` fails if
the card changed since it was measured or the count is over the limit):

```text
WORLD STATEMENTS (tool `world`; `world?` = dry run, applies nothing)
One statement per line or `;`. `#` comments. A patch applies whole or not at all.
Lines indented under `make P : …` act inside P; `for k in 1..4` repeats the indented lines.
`@r41` first = refuse if anything it touches changed after r41. `budget=N` last caps it.

make <path> : <what> [W x D x H | 40x30x20cm] [material] [static|dynamic] [key=value]
  what: table desk chair stool sofa bed shelf bookcase cabinet counter island fridge
  wardrobe lamp vase cup jar book crate rug door plant, wall 4m, slab 5m x 4m, M8,
  a library part, group, room 4m x 3m, like <path>
  make <path> 40x30x20cm = a box of that size
  keys: at=(x,y,z)m count=N seed=N varied mass= role= yaw=
  books/chairs or count=N: a group of N uses in a row
  make each/lamp : lamp for each desks          (one on each)
set <target> key=value ...        change; key~normal(740mm,15mm) stores a distribution
  keys: material mass role scale width depth height size pos x y z yaw density
  friction restitution color finish floor label kind note hour name carry part
  pos+=(0.2,0,0)m x+= yaw+= add; things on it move along (carry=no: alone)
put <target> on|in|against|beside|near|under|centred|facing <path> [gap=5cm]
drop <target>                      removes it and everything below it
  set x part=chair                   replaces x in place (same name and spot)
  a selector drop or a set of >20 things replies with its dry run; then send confirm
pattern <path> around <path> count=6 [r=90cm] | along <path> count=5 [step=]
        | grid 4 x 3 [x 2] [step=50mm]
fasten <path> to <path> with 4 x M4 [on corners|edge|line]
rule gravity=1.62m/s2 seed=7 reach=2.1m door_clear=90cm
mate couple drive expect profile sweep boss hole round: other tracks

Targets: a path or a selector.
  path: kitchen/table or table (unique suffix), car//bolt_*, bolts[7], @q3
  selector: <source> [in <path>] [where cond and cond ...]
  source: all things parts uses groups rooms chairs (things of that stem) @q3
          unsupported floating failing warning changed
          <source> on <path> (resting on it) | <source> above <path> (any depth)
  cond: key=value key!=value key>value (< >= <=); keys: name stem kind material
        mass size height width depth area elevation x y z role finding part
        (height = size; elevation = bottom; x y z = centre)
Units on every dimensional number: mm cm m km in ft; g kg t lb;
  s ms min h; deg rad turn; m2 m3 l; m/s m/s2 kg/m3 N Nm Pa bar Hz rpm %;
  compounds 7.5deg/frame. Vectors: (1,2,0)m.
  Plain angles are degrees; plain hour is the hour of the day.

Reply: r42 <changes old->new> · N nodes T ms; +FAIL/+WARN appeared (with a fix), -
cleared; moved quantities; defaults once; last line always `findings: …; now F FAIL W WARN`
or `holds: …`.
Errors: ERR CODE Lline verb: expected …; try: <fix> (near: names) — copy the fix.
`suggest:` = a likely value you left out (never applied).
ask: defaults <path> | outline | resume | find <selector> | changed | assembly Q
```

`lang::card::GBNF` (llama.cpp format, 1,160 o200k tokens; not part of the card) is checked
offline with XGrammar (`bench/world/lang/gbnf_check.py`): it compiles, accepts **46/46**
valid statements (every common and bulk statement below, multi-statement patches with a
guard and a budget, and the forms the verifier found it rejected: `make x : like
kitchen/chair_1`, a `# comment`, `material = oak`, `<source> on|above <path>`, `40x30x20cm`, `pos+=`, `carry=no`, `part=lib/chair`, `confirm`)
and rejects **5/5** malformed ones (a dimensional value without a unit,
`put cup`, a misspelt verb, `==`, a bare `drop`). Units are enforced by the grammar per key
(`height=75` cannot be generated). Not checked: llama.cpp itself (not installed here).

**Token targets** (`tests/lang_grammar.rs`, tiktoken in `bench/world/lang/card_tokens.py`):
the **common set** is the single-object edits an agent writes most: one parameter, a
relation, a drop, a make from an archetype, **a sized box**, a small pattern, a rule, a guard,
a copy (23 statements). All are **≤ 12 o200k tokens** (median 7, max 12: `set table
height~normal(740mm,15mm)` and `make garage/box 40x30x20cm`; the gate reads the tiktoken
counts, not an estimate). A size may carry its unit once (`40x30x20cm`), and `make <path>
<size>` is a box of that size; the spelled form `box 40cm x 30cm x 20cm` is 17. Bulk
statements (6) are 12–21 tokens; the test pins ≤ 24 estimated.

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
| | | | `make garage/box 40x30x20cm` | 12 |

## 3. Errors that fix themselves — only when the fix is certain

Format (≤ 60 tokens; measured with tiktoken on the verifier's corpus: max 56 o200k):

```text
ERR <CODE> L<line> <construct>: <what was expected>; try: <corrected statement> (near: <names>)
ERR <CODE> L<line> <construct>: <what is missing>; suggest: <ready statement with a likely value>
nothing applied
```

**A suggestion is never applied, never destructive, and offered only when a stated confidence
test passes; otherwise the reply lists candidates or asks.** The corrected statement is built
by applying a repair (a span of the agent's own text replaced) and re-parsing and
re-resolving the result against the world (up to four repairs); only a statement that parses
and lowers is offered, and only when its repair passed its test:

| repair | confidence test (all must hold) | otherwise |
|---|---|---|
| a path (`lang::session::confident_fix`) | exactly one candidate is nearest; it differs from the written path in **one segment** (the scope written is kept) by ≤ 2 edits (a swap counts 1), strictly nearer than every other; the numbers in that segment agree (`chair_9` is not `chair_1`, `apt_1` is not `apt_2`); it is not a suffixed variant of the written name (`lamp` is not `lamp_l`); never a library part unless the path was written in the library | `UNKNOWN_NAME` with the nearest names, or `AMBIGUOUS` with the matches |
| a unit (`units::confident`) | one unit symbol at edit distance 1, or the written unit is a plural (`cms`) | the nearest units are listed (`90mc`: `m` and `cm` are equally near) |
| a material (`confident_word`) | one vocabulary word at ≤ 2 edits, strictly nearest; vocabulary = the physical-material table's names and aliases plus materials already in the world | `UNKNOWN_MATERIAL` with the nearest |
| a key, verb, relation, separator, order | the repaired statement parses and resolves | the error alone |
| a unit of another dimension (`height=75kg`) | — never repaired: nothing says which length was meant | `DIM` with the units that fit |
| a plain angle that looks like radians (`yaw=1.57`) | the value is a multiple of π/4 to 3 decimals → `1.57rad` | the question alone |

A **left-out value** (`set chair height=`) is not a mistake with a fix: the reply asks and
offers `suggest:` — the same statement with the value most peers (same name stem, not
library parts) have, else the thing's own (its own position for `pos`). It is checked to parse
and resolve and is never applied; the agent decides.

**Destructive statements** need their dry run first (§4): a selector `drop`, a `set` over more
than 20 things or over library parts or containers. A repair is never destructive: a
corrected statement that is would go through the same rule.

| code | when | example |
|---|---|---|
| `UNIT` | no unit or an unknown unit | `ERR UNIT L1 set: mass needs a mass unit (kg g); try: set apt_2/living/chair_2 mass=34kg` |
| `DIM` | a unit of another dimension | `height takes a length, not a mass (kg) (mm cm m)` — no fix |
| `RANGE` | a value outside its bounds (§1), a statement that would make more than 2,000 members | `ERR RANGE L1 pattern: 1000000 members; one statement makes at most 2000` |
| `UNKNOWN_HEAD` | a misspelt verb, a synonym, a filler word | `please drop x` → `try: drop x`; `move x onto y` → `try: put x on y` |
| `UNKNOWN_NAME` / `AMBIGUOUS` | no node / several | `ERR UNKNOWN_NAME L1 set: no node 'apt_1/bedroom/wardroeb'; try: set apt_1/bedroom/wardrobe mass=46kg (near: apt_1/bedroom/wardrobe)`; `drop apt_2/living/chair_9` lists `chair_1…` without `try:` |
| `UNKNOWN_MATERIAL` | not a known material | `material=ssteel` → `try: … material=steel` |
| `ORDER`, `SEPARATOR`, `SELECTOR`, `UNKNOWN_KEY` | as before; also `height to 80cm`, `on top of`, `90 kg`, `drop a b`, `set x mass=1kg gravity=…` (the rule becomes its own statement) | `try: set t height=80cm` |
| `VALUE` | a left-out or ill-typed value | `ERR VALUE L1 set: 'height' needs a value, e.g. height=75cm; suggest: set apt_2/living/chair_2 height=90cm` |
| `QUESTION` | a fact the engine must not default | `make k/b : box` → `how big is b? …` |
| `USED` | dropping a library part that uses still instantiate | `ERR USED L1 drop: lib/table is used by 3 things (apt_1/living/table +2); drop them in the same patch, or keep it` |
| `CONFIRM` | a destructive patch sent the first time | §4 |
| `STALE` | the `@rN` guard refused (also a future revision) | §4 |
| `EXISTS`, `EMPTY`, `NO_ROOM`, `NOT_AVAILABLE` | as before | |

**Corpora.** (1) The builder's mutation corpus (`lang::corpus`, `tests/lang_errors.rs`): 315
malformed statements, 45 per class, seeded mutations of valid statements on a 150-thing
world. The `try:` is applied verbatim to a fresh world and the content hash compared with the
original; for the missing-value class the correct outcome is `asked` (refused, nothing
applied, a `suggest:` statement that is ready to send). **Gate ≥ 90 % in every class, no class
excluded:**

| class | cases | ok | outcome |
|---|---:|---:|---|
| dropped unit | 45 | 45 | fixed |
| wrong keyword | 45 | 45 | fixed |
| misspelt path | 45 | 45 | fixed (typos inside a scope segment included) |
| wrong order | 45 | 45 | fixed |
| missing value | 45 | 45 | asked with a ready `suggest:` (no `try:`) |
| bad selector | 45 | 45 | fixed |
| mixed separators | 45 | 45 | fixed |
| **total** | **315** | **315** | worst error 60 estimated tokens |

Caveat: these mutations were written by the same builder as the repairs. (2) **The verifier's
independent corpus** (`bench/world/lang/verify/make_corpus.py`, 446 cases in 10 classes,
analysed with its own `analyse_errors.py`; table in `results/verify_corpus.md`): of 249 cases
with an inferable intent, **243 fixed or accepted (97.6 %)**; **0 wrong fixes, 0 guessed fixes,
0 silent changes, 0 stale guards passed**; the 6 misses are ambiguous unit typos (`90mc`,
`70xm`, `70cmm`, `75cn`) that are listed, not fixed, by design. First error line: median 33,
max 56 o200k tokens. The verifier's announced fresh corpus has not been run here.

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
   A patch with a `rule` snapshots the memo layer first and a rollback restores it exactly
   (rebuilding it could find findings the incremental state had not — the verifier's D6).
4. **Confirm** destructive patches: a selector `drop`, or a `set` over more than 20 things or
   over library parts or containers, is answered first with its dry run, nothing applied:
   `ERR CONFIRM L1 patch: drop of 5 selected things; nothing applied; resend the same patch to
   apply` + the dry-run diff. Sending `confirm` (or the same patch again) at the same revision
   applies it — also after a `world?` dry run of it; the reply is then the header and the
   findings line only (`· as in the dry run`). A drop by exact path needs no confirmation; a drop that
   would leave uses pointing at a removed library part is refused (`USED`).
5. **Guard** `@r41`: refused when r41 is a future revision, and when any pre-existing node the
   patch touched **or read** (the support of a `put`) changed after r41; the patch is
   undone and refused with the patches that changed them:
   `ERR STALE L1 patch: apt_1/living/table changed since r0; nothing applied; re-read, then resend with @r1` + `r1: set apt_1/living/table height=80cm`.
6. **Diff** (§5). A dry run stops here and undoes; otherwise the revision is committed: graph
   memory (`mtime`, touched), the graph journal (graph ops, appeared/cleared findings — so
   `ask changed`, `brief`, `journal` see lang patches) and the lang journal (`LEntry {rev,
   text, ops}`: the source of truth for replay).

Tests (`tests/lang_patch.rs`, `tests/lang_verify_atomic.rs`, all green): 300 random patches
with injected failures leave hash and tallies unchanged (the verifier's property test); failure injected after **every statement index of 6
mixed patches (18 cases)** leaves content hash, revision, journal and root finding tallies
unchanged; order-free (same hash for both orders); guard refuses with the difference and
passes when untouched; dry run reply equals the real reply and changes nothing; **replay of
the journal (also through JSON lines) reproduces the hash** after 36 patches including
procedural makes, patterns, rules, distributions and selectors; delegated legacy forms are in
the journal too.

## 5. The consequence diff

```text
r1 lamp_l pos (17.9,4.69,0.55)m->(0,2,0)m · 16 nodes 0.12ms
+FAIL OVERLAP apt_2/bedroom/lamp_l: 0.07 m into apt_1/living/wall_w -> world move apt_2/bedroom/lamp_l by (-0.085,0,0)
findings: +1 FAIL OVERLAP (lamp_l), +1 WARN ASYMMETRY (lamp_r), +1 WARN OUTSIDE (lamp_l); now 1 FAIL 1 WARN · ask changed
```

(the default budget, 100 tokens: the peer `lamp_r` that became asymmetric is named in the
findings line; `budget=300` or `ask changed` shows every line with its fix).

**Replies never hide failures.** The last line is mandatory at every budget: the counts of
appeared (`+`) and cleared (`-`) findings by severity and kind with the first subject's name,
the world's totals, and `· ask changed` (the handle to the details) whenever some line was
cut; the most salient appeared finding, with its literal fix, is shown at any budget too; with nothing new it is
`holds: 0 FAIL 2 WARN` or `holds: no findings` — printed only when the world has none. A
budget shortens the header and drops body lines, never this line. Findings are compared over
the changed nodes **and their peers** (the other things in the same containers: moving one
lamp makes its mirrored partner asymmetric), and over **every thing** when a `rule` changes.

The parts of a reply:

```text
r1 apt_1/living/table height 75->90cm · 22 nodes 1.18ms        changed parameters, recompute
+FAIL TOPPLE vase: … -> world put vase on table                findings that appeared
WARN expect clear: … -> lift <= 8.4 mm                         expect-track lines (salience ≥ 90)
-WARN MATERIAL apt_1/living/chair_4                            findings that cleared
apt_1/living/vase rests on apt_1/living/table (was side_table)  derived changes
apt_1/kitchen mass 15632->16726kg (+7%)                         (beyond 5 % relative)
defaults island: 180x90x90cm, oak, static, on floor            said once
holds: 0 FAIL 2 WARN · 14 expects                              what still holds (mandatory)
```

Header: when the patch changed one thing the agent named, its leaf name (`r1 chair_3 height
90->108cm`); otherwise up to ~26 tokens of change items (`set` on many nodes is one item: `256 things
material -> pine (was oak)`; creations `+path`, removals `-path (+3 below)`), then `+N more`,
recomputed node count and time. Derived quantities: support changes of touched things, mass
and size of their two nearest containers beyond `threshold` (5 %). Lines are ordered by
salience and fitted to the budget (`budget=N`, **default 100**: counts and handle always,
details on request); for tiny budgets the counters
and then header words go — never the last line. Measured: **120 random single-node edits at 1,000
things, random budgets 30–330: no reply over budget; every reply with nothing notable ≤ 40
estimated tokens** (typically 25–37; latency table below: median 33–42 including long paths).

## 6. Defaults said once

`make` resolves its word to a library part already in the world (a new use of it), a
built-in archetype (29: furniture, building elements, fasteners `M3`–`M24`; a library part is
created once and used), a container (`group place room zone building`), or a copy (`like
<path>`). What is not stated is defaulted and **said once** in one line, and stored on the node
(`ask defaults <path>`):

```text
defaults island: 180x90x90cm, oak, 150kg, static, on floor
defaults books: as book 20x4x25cm, dynamic, count=14 (fills the free 1m), on building_1/floor_1/apt_1/living/wall_shelf
```

**Masses**: furnishings are frames and shells, not solid blocks of their material; an
archetype made without `mass=` takes a typical mass (`lang::arch::typical_mass`: table 40 kg,
chair 6, fridge 75, wardrobe 80, cup 0.3 …; estimates of common household items, scaled by
volume when a size is given) and says it. Building elements (wall, slab, box, beam) keep the
mass of their material and volume.

**Replacing**: `set X part=chair` (an archetype or a library part by name or path) makes the use
instantiate the other part, keeping its name, bottom centre, yaw and role; material and mass
are the new part's. One statement, no confirmation (one thing, by path).

Placement: `at=(x,y,z)m` (base centre, whatever the part's local origin: corner, middle or
base); in `drop X; make X : chair` the replacement **stands where X stood** (said: `in place of
the dropped one`); else on top of the parent when the parent is a thing,
else a free spot on the container's floor (the graph session's search: nearest free spot,
touching nothing, outside door zones); when a `put` in the same patch places the new thing
(`make x : like y; put x on z`), no free floor spot is needed. **Questions instead of guesses**: a `box`, `wall`,
`slab` or `beam` without its size, an unknown archetype without size and material, a make in
an empty container without `at=` — each is an error that asks one precise question, and
nothing is applied (`defaults_are_said_once_and_queryable`).

## 7. Bulk and procedural writes

* **Cost before expansion**: one statement makes at most 2,000 members (`pattern … grid`,
  `count=`); the count is computed from the statement before anything is placed and a larger
  one is refused (`RANGE`) — `grid 1000 x 1000` returns at once (2,000 members take ~1.2 s).
* A `set` over more than 20 things needs its dry run first (§4).
* `set … height=` (or `size=`) moves what rests on the thing's top with the top (the lamp on a
  desk made taller stays on it); the reply's findings line says what still floats, if anything.
* `set <selector> …` over thousands of nodes in one statement; the reply summarises. On the
  9,850-thing world (`lang_bench demo`): `set things where material=wood material=oak` →
  `r1 3800 things material -> oak (was wood) · 31912 nodes 189.95ms`, then the cleared
  findings by salience, cut at the budget (299 estimated tokens at the default 300).
  Physical keys set on a container apply to the things below it; text keys to the container.
* `pattern <path> around|along <path> count=N | grid A x B [x C]` makes **uses** of the
  source's part (the source becomes member 1); members are named `<stem>_<k>`.
* `make shelf/books : books count=40 varied seed=7` makes a group of N addressable uses
  (`books/book_17`) of 1–3 library variants chosen by the seed, in rows on the parent thing's
  top or the container's floor (the top of its slab), skipping occupied spots and door clear
  zones; too many for the space is `NO_ROOM`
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
| `set <sel> pos=(x,y,z)` | graph | **different by design**: lang carries what rests on the thing (old `set pos` does not; old `move` does) | `pos=(x,y,z)m` — units mandatory; the old behaviour, the thing alone: `set x pos=(x,y,z)m carry=no` (hash-equal test `set_pos_carry_no_is_the_old_form`) |
| `put a on b`, `put a in c` | graph | same effect when the spot is free (same algorithms); lang's `put … on` additionally moves to the nearest free spot on the top when the old spot is taken, and refuses with `NO_ROOM` when there is none (the old form would overlap) | same |
| `drop <sel>` | graph | same effect | same |
| `drop things on x` | graph | same: `on` = direct support in both (hash-equal test `things_on_is_direct_and_above_is_transitive`); lang asks for the dry run first (§4) | `drop things above x` also takes what rests on those (a jar on a jar) |
| `rename a b` | graph | delegated, reply identical | `set a name=b` (same effect) |
| `make a like b at (x,y,z)` | graph | delegated, reply identical | `make a : like b at=(x,y,z)m` (same effect) |
| `move <sel> to/by (…)`, `goal <text>`, `dry <stmt>` | graph | delegated through `LangSession`, reply identical, recorded in the lang journal | `set … pos=` or `pos+=(…)m` / — / `world? <stmt>`; `move x onto y` → `try: put x on y` |
| `@rN <stmt>` | graph | same refusal | `@rN` on the patch |

Two intended differences remain (above): `set pos` carries, and destructive selector forms
ask for their dry run. Tests: `tests/lang_compat.rs` (7): every SPEC.md `world` example parses with the old grammar;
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
| add | generated | 25 | 25 | 25 | 25 | 114 | 534 | 92198 | 184294 | 4.7 |
| add | foreign | 24 | 24 | 24 | 24 | 117 | 491 | 89348 | 178601 | 4.4 |
| bulk | generated | 25 | 25 | 25 | 25 | 42 | 219 | 92370 | 184222 | 5.3 |
| bulk | foreign | 24 | 24 | 24 | 24 | 46 | 225 | 89366 | 178526 | 4.9 |
| conditional | generated | 25 | 25 | 25 | 25 | 91 | 227 | 93404 | 184142 | 2.5 |
| conditional | foreign | 24 | 24 | 24 | 24 | 52 | 238 | 89350 | 178526 | 4.6 |
| move | generated | 25 | 25 | 25 | 25 | 73 | 277 | 92141 | 184222 | 3.8 |
| move | foreign | 24 | 24 | 24 | 24 | 92 | 279 | 89330 | 178537 | 3.2 |
| remove | generated | 25 | 25 | 25 | 25 | 112 | 258 | 92180 | 183704 | 2.3 |
| remove | foreign | 24 | 24 | 24 | 24 | 159 | 257 | 89292 | 177521 | 1.6 |
| replace | generated | 25 | 25 | 25 | 25 | 45 | 221 | 92133 | 184222 | 4.9 |
| replace | foreign | 18 | 18 | 18 | 18 | 109 | 277 | 89927 | 179719 | 2.6 |
| resize | generated | 25 | 25 | 25 | 25 | 44 | 158 | 92172 | 184254 | 3.6 |
| resize | foreign | 24 | 24 | 24 | 24 | 68 | 155 | 89298 | 178534 | 3.3 |
| retarget | generated | 25 | 25 | 25 | 25 | 157 | 422 | 92150 | 184230 | 2.7 |
| retarget | foreign | 24 | 24 | 24 | 24 | 108 | 423 | 89302 | 178537 | 4.0 |
| **all** | generated | 200 | 200 | 200 | 200 | 91 | 256 | 92150 | 184222 | 3.9 |
| **all** | foreign | 186 | 186 | 186 | 186 | 93 | 259 | 89303 | 178526 | 3.8 |

generated: tasks where ours costs more tokens than the Blender script: 0/200

foreign: tasks where ours costs more tokens than the Blender script: 2/186

**All four interfaces pass the truth checks on every task in both columns** (200 + 186).
Full tables: `results/edit_suite.md` (generated), `results/edit_suite_foreign.md` (foreign).

**Against the verifier's tighter baselines** (`bench/world/lang/verify/tight_baselines.py`,
run unchanged on this run's tasks; `results/edit_suite_tight.md`): `blender_tight` is the
Blender Python a competent user writes per class, `json_grep` a JSON agent that reads only the
records it needs. The verifier's `ours+read` adds the position read that absolute `pos=`/`at=`
statements needed; the statements now need none (`pos+=(dx,dy,0)m` for a move, `set X
part=chair` for a replacement), so `ours+read` = `ours`. Destructive patches (selector drops,
sets over > 20 things) are counted with their dry run and `confirm`: 40/200 generated and
24/186 foreign tasks take 2 calls.

| class | things | ours | ours+read | blender (builder) | blender tight (x ours+read) | json_grep (x) |
|---|---:|---:|---:|---:|---:|---:|
| add | 148 | 102 | 102 | - | 522 (5.1) | 2071 (20.3) |
| add | 985 | 118 | 118 | - | 522 (4.4) | 2071 (17.6) |
| add | 9850 | 131 | 131 | - | 517 (3.9) | 2071 (15.8) |
| bulk | 148 | 42 | 42 | - | 93 (2.2) | 1311 (31.2) |
| bulk | 985 | 41 | 41 | - | 91 (2.2) | 1727 (42.1) |
| bulk | 9850 | 41 | 41 | - | 91 (2.2) | 1743 (42.5) |
| conditional | 148 | 45 | 45 | - | 97 (2.2) | 1747 (38.8) |
| conditional | 985 | 91 | 91 | - | 97 (1.1) | 10512 (115.5) |
| conditional | 9850 | 91 | 91 | - | 97 (1.1) | 21202 (233.0) |
| move | 148 | 70 | 70 | - | 243 (3.5) | 1923 (27.5) |
| move | 985 | 78 | 78 | - | 243 (3.1) | 1919 (24.6) |
| move | 9850 | 81 | 81 | - | 238 (2.9) | 1924 (23.8) |
| remove | 148 | 110 | 110 | - | 226 (2.1) | 1914 (17.4) |
| remove | 985 | 112 | 112 | - | 227 (2.0) | 1958 (17.5) |
| remove | 9850 | 124 | 124 | - | 227 (1.8) | 1958 (15.8) |
| replace | 148 | 42 | 42 | - | 51 (1.2) | 219 (5.2) |
| replace | 985 | 46 | 46 | - | 51 (1.1) | 219 (4.8) |
| replace | 9850 | 50 | 50 | - | 51 (1.0) | 220 (4.4) |
| resize | 148 | 40 | 40 | - | 54 (1.4) | 258 (6.5) |
| resize | 985 | 44 | 44 | - | 54 (1.2) | 263 (6.0) |
| resize | 9850 | 48 | 48 | - | 54 (1.1) | 265 (5.5) |
| retarget | 148 | 140 | 140 | - | 412 (2.9) | 1345 (9.6) |
| retarget | 985 | 164 | 164 | - | 410 (2.5) | 2033 (12.4) |
| retarget | 9850 | 177 | 177 | - | 412 (2.3) | 1344 (7.6) |
| **all** | | 91 | 91 | - | 225 | 1727 |

blender_tight truth ok: 200/200; json_grep (patch) truth ok: 200/200

**Targets** (lead): ≥ 2× cheaper overall — **2.5× (225 vs 91 median)**; never more expensive
on any class at any size — **no cell below 1.0× (replace at 9,850 things: 50 vs 51, 1.0×)**, and
per task **0/200** generated tasks cost more than the tight Blender script (the verifier had
measured 65/200 before). The foreign column has no tight baseline (the verifier's script
handles the generated spec only); against the builder's Blender scripts **2/186** foreign tasks
cost more (159 vs 156 and 275 vs 263 tokens: a resized bench leg and a removed box whose
replies report findings the foreign worlds' checks raise — overlap of the leg with the top, a
gap in a pattern row).

What changed since the verifier's run: replies default to a 100-token budget (counts and the
handle always, the top finding with its fix always, details on request); relative and
in-place forms (`pos+=`, `part=`); `confirm` instead of resending, with a terse reply; a
finding that continues on the same subject no longer shows as both appeared and cleared;
the leaf name in single-subject headers.

Reading: these are **scripted minimum** costs, not agent runs. JSON grows with the file; the
verifier's `json_grep` grows with what must be read. Real agents add discovery and retries to
every interface; those runs are the lead's (briefs in `briefs/`, regenerated for this run).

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
| build: reply tokens read | 4,610 = 0.90 per placed object (default budget 100) |
| build wall time | 646 ms (65 patches) |
| programme counts (64 houses × 22 kinds × rooms) | all as written |
| findings after build / after the 10 edits | 0 FAIL 0 WARN / 0 FAIL 0 WARN |
| untouched objects changed by an edit | **0** in all 10 edits |

| # | edit | objects addressed | in (o200k) | out (o200k, both replies) |
|---:|---|---:|---:|---:|
| 1 | `make each/island : island for each rooms where stem=kitchen and area>=14m2` | 22 islands | 19 | 47 |
| 2 | `set chairs material=pine` + `confirm` | 256 | 5 (+1) | 73 |
| 3 | `set tables height=76cm` + `confirm` | 64 | 6 (+1) | 77 |
| 4 | `set things in district where stem=jar material=ceramic` + `confirm` | 384 | 12 (+1) | 73 |
| 5 | `make each/rug : rug 160cm x 120cm for each rooms where stem=living` | 64 rugs | 20 | 47 |
| 6 | `set wardrobes material=walnut` + `confirm` | 64 | 6 (+1) | 71 |
| 7 | `drop things on district/house_1/kitchen/counter` + `confirm` | 6 | 12 (+1) | 99 |
| 8 | `set beds width=1.8m` + `confirm` | 64 | 8 (+1) | 75 |
| 9 | `set sofas material=leather` + `confirm` | 64 | 6 (+1) | 71 |
| 10 | `rule reach=2.3m` | rule | 7 | 24 |

**The verifier's independent world** (`tests/lang_verify_t32.rs`, an office campus of 13 × 10
offices, 5,070 objects, graded by its own `verify/t32v_check.py`): written as the verifier
wrote it, **13.87 tokens per placed object**. By cause (o200k, per office of 39 objects, 541
tokens): the six lamps as `make` + `put` pairs 208 (38 %); paths repeated in every statement
53 % of all tokens; coordinates and the rest the remainder. Two general means remove the
causes: a **scope block** — lines indented under `make P : …` act inside P (paths relative
to it, selectors look in it), and **`make each/lamp : lamp for each desks`** — one statement
puts a lamp on every desk (`for each` now runs after the patch's own makes and patterns).
The same campus written with them (`lang_bench campus`, `results/campus_patches.json`):
**6.64 tokens per placed object** (33,679 written; 2.12 read), 0 FAIL 0 WARN after the build
and the edits, graded unchanged by the verifier's checker (`results/campus_check.txt`): the
same 5,070 objects, 4,290 at identical bounds and materials, the 780 lamps on the same desks
at a different spot of the top (the free-spot search of `for each` starts at the desk's
centre, `put` at where the lamp was made). The checker counts the lamps moved by `set desks
height=72cm` as untouched (780): the carry rule lifts them with the tops on purpose.
Both programmes now cost about the same per object (6.58 on my district, 6.64 on the campus).

**Cold start** (`lang_bench coldstart`, `results/coldstart.json`): the T32 district is built
beside the 9,850-thing apartments world and interrupted after 32 of 64 houses (12,410
things). A scripted agent that knows only the programme sends `ask resume` and reads the
reply — **440 o200k tokens** (≤ 500): revision and guard, goals, findings by kind, things by
kind in the most recently changed top containers, and the last patches as written. From the
highest house number in those patches it continues with the remaining 32 patches; the
finished world has **the same content hash as the uninterrupted build**.

Honest limits: the programme was written by this builder together with its reference script,
and the layout numbers were adjusted twice while building it (a bedroom door clear zone, a
chair radius, books per shelf) — the final run is what is reported; no agent wrote it. The
"rule check" counts the programme; it does not judge whether the district is pleasant.

### 9.3 Latency of a one-node edit

`bench/world/lang/latency_repro.sh` (one command; release; 60 single-node edits per size —
`set` of material, height or mass on a table, sofa or bookcase by its shortest unique path;
apartments seed 31), through lang with its phases and through the graph session alone on the
same kind of edits:

## through lang
| things | load ms | edit ms median | p90 | max | lower+apply | refresh+findings | reply | nodes median | reply tokens median |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 148 | 1 | 0.06 | 0.09 | 0.16 | 0.01 | 0.04 | 0.01 | 20 | 27 |
| 985 | 6 | 0.14 | 0.19 | 0.20 | 0.02 | 0.11 | 0.01 | 22 | 27 |
| 9850 | 89 | 0.41 | 0.81 | 0.86 | 0.04 | 0.33 | 0.01 | 22 | 27 |
| 98500 | 933 | 0.63 | 0.69 | 0.75 | 0.11 | 0.49 | 0.01 | 22 | 27 |

## graph session only
| things | edit ms median (graph session only) | p90 | max |
|---:|---:|---:|---:|
| 148 | 0.05 | 0.07 | 0.10 |
| 985 | 0.12 | 0.16 | 0.19 |
| 9850 | 0.30 | 0.37 | 0.54 |
| 98500 | 0.48 | 0.53 | 0.59 |

**Gate (independent of size within 2×) not met**: 0.06 → 0.63 ms from 10² to 10⁵ through
lang, 0.05 → 0.48 ms through the graph session alone. The work is flat — 20–22 nodes
recomputed at every size — and the lang phases are small (lower+apply 0.01–0.11 ms, reply
0.01 ms); the growth is in the graph memo layer's re-derivation (`refresh+findings`, 0.04 →
0.49 ms), which the graph-only run shows by itself. What would close it: a constant-cost
local derivation in `graph/derive.rs` (another builder's file; the reproducer is for them).
A local edit stays under 1 ms at 10⁵ things.

### 9.4 Property and gate tests (`cargo test -p forma-world --test lang_*`)

| test file | what it proves |
|---|---|
| `lang_grammar.rs` (6) | parse→print→parse identity on 5,000 random statements (`on`/`above` after any source included); card ≤ 900 o200k and 23 common statements ≤ 12 o200k (tiktoken counts in `results/card_tokens.json`, checked current); 6 bulk statements ≤ 24 estimated; card examples parse; every reserved head is refused precisely |
| `lang_errors.rs` (1) | the 315-statement corpus (§3): every class ≥ 90 % (measured 100 %; missing values `asked` with a ready `suggest:`), every error ≤ 60 tokens, no mutant silently did something else |
| `lang_patch.rs` (10) | atomicity under injected failures; order-free; guard; dry run; replay (also via JSON lines); budgets; defaults and questions; expectation hook and registered heads; bulk/procedural at 10⁴ (with the dry run first); form statements routed with their part |
| `lang_compat.rs` (7) | §8, including `on` = direct in both forms and `carry=no` = the old `set pos` |
| `lang_import.rs` (2) | foreign worlds round-trip exactly; `put … on` an occupied top finds a free spot or refuses |
| unit tests in `src/lang` (6) | lexer, units, parser repairs, compat translation |
| **the verifier's** `lang_verify_{defects,oom,bounds,roundtrip,atomic,compat,harness,t32,latency}.rs` | the gate for merging: D1–D19 (17 defect tests), `scale=1e308` refused (D15), `grid 1000 x 1000` refused at once (D18), `<source> on <path>` parses, 300 random patches with injected failures restore hash and tallies exactly — **all pass; none of their expectations was edited** |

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
7. **One write language** (lead's request; `graph/**` is read-only here): a hook so
   `GraphSession::call("world", t)` hands every text its own grammar does not take to lang —
   `pub fn set_world_fallback(&mut self, f: fn(&mut GraphSession, &str) -> Option<GReply>)`,
   called where `call` now returns the parse error. Old forms keep their exact replies (lang
   already delegates them back, tested byte-identical in `delegated_graph_forms_reply_identically`
   and hash-identical for 13 forms in `graph_forms_have_the_same_effect_in_lang`); the two
   intended differences are `set pos` carrying (old behaviour: `carry=no`) and the dry run a
   destructive selector form asks for first.
8. Selector keys `height` (size) and `elevation` (bottom level) in `select::KEYS`: today the
   graph's `height` is the bottom level, which lang overrides (one meaning per word).

**Import** (`lang::import::from_export(&Value) -> Result<(Graph, Rules), String>`): reads
`forma.graph-export/1` into a graph (implicit containers made as groups, library flags
inherited, `props`/`shape` as text, rules and gravity kept). Interim: when the graph track's
`world open <file>` lands, this should be replaced by it (or become its implementation).

**Contract changes outside `src/lang` (listed as required)**: `src/lib.rs` (`pub mod lang;`),
`src/surface/world.rs` (10 lines: a text the old grammar rejects goes to
`lang::compat::session_text`; marked `CONTRACT CHANGE (lang)`), `Cargo.toml` (the
`lang_bench` example).

## 12. Mechanisms in the one language (`lang::asm`)

The mech track's assemblies (`src/assembly/**`, `forma.assembly/1`, its text form
`assembly/text.rs`, solver and `ask assembly`) are authored with lang statements: same
shapes, same units rule, same errors, budgets and dry-run rule. A patch's mechanism
statements are translated, in written order, into the assembly's text form and built by the
mech track's own builder (`assembly::answer::build`); the text is stored on the assembly node
(a group with `kind=assembly`, text `asm`), so revisions, the journal, replay, the guard, dry
runs and atomicity are lang's. A build error is the patch's error (nothing applied); the
reply carries the build report and the assembly's FAIL/WARN counts in its mandatory line.

| mech text | lang | notes |
|---|---|---|
| `assembly NAME` / `frames 1 97 fps 24` / `ground INST` | `make NAME : assembly frames=1..97 fps=24 ground=INST` | an assembly node in the world graph |
| `param bore=80 firing_order=1,3,4,2` | `set NAME bore=80mm firing_order=(1,3,4,2)` | units required (lengths, angles); counts plain |
| `part INST = GEN k=v … at x,y,z turn z 90 finish F` | `make INST : GEN k=vmm … at=(x,y,z)mm turn_z=90deg finish=F` (or `make NAME/INST : …`) | a generator word makes a part of the current assembly |
| `mate A.C to B.C KIND lead L limits a..b init v as N` | `mate A.C to B.C KIND lead=2mm limits=-40..40deg init=10deg name=N` | options are `key=value` with units |
| `couple A to B gear 20:40 internal carrier C` (rack, screw, belt, chain, geneva) | the same words; lengths with units | |
| `cam F on CAM.S face F.C roller R` | `cam F on CAM.S face F.C roller=4mm` | |
| `drive X at 7.5 deg/frame from V` | `drive X speed=7.5deg/frame from=V` | |
| `spring S from A.C to B.C`, `chain N on W1, W2 pitch P` | the same; `pitch=9.525mm` | |
| `fasten A to B with 5 x M10x190 bolt on bolt_*` | `fasten A to B with 5 x M10x190 on bolt_*` | lang's fasten statement |
| `expect X travel 86mm`, `expect A : B = 1 : 2`, `expect dof 1`, `expect clear` | `expect X travel=86mm`, the others the same | inside an assembly; elsewhere the expect track's |
| `pattern k = 1..4 [phase=[…]] … end` | `for k in 1..4 [phase=(…)]` + indented lines | a lang block for every statement, not only mechanisms |
| edit by editing the file | `set NAME/INST k=v`, `drop NAME/INST` (with the statements naming it: dry run first) | |
| `world assemble FILE` / `ask assembly Q` | the patch itself / `ask assembly [NAME] Q` | |

Which assembly a statement belongs to: the one made earlier in the patch, else the one its
first path names (`engine/rod_1.big`), else the only one in the world; otherwise the
statement asks (`ERR QUESTION … which assembly?`).

**Equivalence** (`tests/lang_asm.rs`): the inline four of the mech track
(`bench/world/modeling/assemblies/engine_i4.asm`) written in lang builds **the same assembly
— equal `content_hash`** — 68 instances (170 bodies with chain links), 71 mates, dof 1, in
29 ms (release, without the sweep). Text cost (o200k): **874 tokens in lang, 818 in the mech
text** (853 with its comment line): units on every length cost 56 tokens (+7 %). Reply to the
whole build: 73 estimated tokens. Edits: a part parameter (`set engine_i4/flywheel
r=120mm`), a missing unit fixed with the mech text's own unit (`try: … r=120mm`), a wrong
connector refused with the builder's message and nothing applied, a part dropped with its
mates after the dry run, `ask assembly dof`/`ratio …`.

Not yet: the range-of-motion sweep runs only on request (`ask assembly sweep|clear`):
on the full engine it does not finish in minutes (the mech track's own open item), so `expect
clear` is not re-checked on every patch. Parts are not graph nodes (paths inside an
assembly resolve in its text, not by suffix in the world); the 500-part, 60-joint authoring
target and its 10 global edits are the next step on this base.

**Requests to the mech builder** (`src/assembly/**` is theirs; exact asks):

1. `pub fn parts::param_dim(gen: &str, key: &str) -> Option<Dim>` (length, angle or plain)
   so lang checks the unit of every generator parameter from the generator itself; today
   lang copies the text form's private `UNITLESS` list.
2. `AsmError { line: Option<usize>, … }` instead of `line N (…)` inside `message`, so an
   error maps back to the statement exactly.
3. The text form accepting `key=value` options and a unit on every number (`lead=2mm`,
   `limits=-40..40deg`, `name=`, `drive X speed=7.5deg/frame`) — then the two texts are one
   and lang's translation becomes the identity for those statements.
4. A sweep cheap enough for every patch (their §10 plan), so `expect clear` holds per
   revision like every other expectation.
5. `Assembly` edits by name (`set_param(inst, key, value)`, `remove_instance(inst)` with the
   mates and couplings it ends) — lang now edits the text, which is correct but rebuilds
   everything.

## 13. The agent-facing surface

What an agent can reach today, and how the language gets there (tools `world`, `ask`, `act`
of `crates/forma-world/src/surface/**` on a session; the graph mirror of `graph/surface.rs`):

| text sent | on a session (Blender-backed, the agent surface today) | on a graph world |
|---|---|---|
| old forms (`open`, `show`, `set a.mass=…`, `place …`, `check`, `assemble FILE`) | unchanged, first (replies byte-identical) | graph's own grammar |
| lang mapped to old forms (`put`, physical `set`, `rule`) | **done**: `lang::compat::session_text`, reply = the old form's reply (test) | `LangSession` |
| lang mechanism statements (`make X : assembly`, parts, `connector`, `mate`, …, `for` blocks, edits `set X/part k=v`, `drop X/part`) | **done**: `lang::compat::session_assembly` builds the assembly text with a lang session holding the session's current assembly, then the mech track's `world assemble` path builds, stores and reports it; `ask assembly …` answers on it (test `lang_mechanisms_on_sessions`: same reply as `world assemble` of the mech text, byte for byte; an edit; a lang error) | `LangSession` (`tests/lang_asm.rs`) |
| any other lang (`make` of things, `drop`, selectors, `pattern`, relative moves) | refused `NOT_AVAILABLE` naming what a session takes | `LangSession` |
| `ask resume`, `ask defaults`, `ask assembly` | `ask assembly` via the mech surface; `resume`/`defaults` not yet | `LangSession` |
| `act …` | the simulation tool; no lang statements (by design: lang changes the world, `act` runs it) | — |

Two things a session lacks, each needing a change outside my files:

1. **The graph builder: one write language on graph worlds.** In `graph/session.rs`, exactly:

   ```rust
   /// Called by `GraphSession::call("world", t)` when the graph grammar rejects `t`; returns
   /// the reply that replaces the parse error, or None to keep it.
   pub type WorldFallback = fn(&mut GraphSession, &str) -> Option<GReply>;
   impl GraphSession {
       pub fn set_world_fallback(&mut self, f: WorldFallback);
   }
   ```

   lang registers `lang::session::graph_fallback` (to be added on my side once the hook
   exists): it runs the patch on the same `g`, `d`, journal and memory (a `LangSession` view
   over `&mut GraphSession`, no copy), so the old forms keep their replies (tested:
   `delegated_graph_forms_reply_identically`, `graph_forms_have_the_same_effect_in_lang`) and
   every other text is lang. For the view, `LangSession` needs `GraphSession` by `&mut`
   instead of by value: I will make `LangSession<'a>` borrow it, or keep both by value and
   swap them in for the call (`std::mem::take` needs `GraphSession: Default` — a one-line
   derive on their side).
2. **The graph builder: lang on Blender-backed sessions beyond the mapped forms.** The graph
   mirror is private (`graph/surface.rs::live`). Needed, exactly:

   ```rust
   /// Runs `f` on the session's graph mirror at the session's revision (rebuilt if stale).
   pub fn with_mirror<R>(s: &mut Session, f: impl FnOnce(&mut GraphSession) -> R) -> Result<R, Out>;
   /// Applies graph ops to the session as engine overrides (moves → placements, material/
   /// mass/role/scale → overrides); refuses what a session cannot hold (Add, Remove) by name.
   pub fn lower_to_session(s: &mut Session, ops: &[Op]) -> Result<(), String>;
   ```

   Then the `world` hook runs a lang patch on the mirror in dry mode (`LangSession::dry_ops`
   returns the ops it would apply, nothing applied; tested), lowers them with
   `lower_to_session`, and replies with lang's consequence diff; selectors, relative moves,
   `part=` (on uses) and bulk edits reach real scenes.

A destructive mechanism edit on a session is answered by its dry run; the `confirm` must be
carried across calls by the session (today `session_assembly` makes a fresh lang session per
call, so the confirmation is not kept): needs the same `with_mirror`-style persistent lang
state, or a `lang` field on `Session` (surface code, not mine).

## 11. Limits, said plainly

* Real agents have not been run; every token and call number here is a scripted minimum.
* The foreign column uses one author's development split; the test of record (other themes,
  another author) has not been run here. The briefs for the lead's runs are in
  `bench/world/lang/briefs/`.
* The error corpora: 100 % on the builder's own mutations (same author as the repairs);
  97.6 % with 0 wrong or guessed fixes on the verifier's independent corpus. The verifier's
  announced fresh corpus has not been run.
* A destructive patch costs one more call (its dry run). That is the price of never deleting
  more than the agent saw.
* The latency gate (≤ 2× from 10² to 10⁵) is not met (§9.3); the lang part of the edit path
  is not where the time grows. `bench/world/lang/latency_repro.sh` reproduces it in one
  command, through lang and through the graph session alone.
* `GraphSession::call("world")` still runs the graph's own grammar: `graph/**` is another
  builder's; lang delegates the old forms to it (replies identical, tested) and the reverse
  routing is proposed in §10.
* On Blender-backed sessions only `put`, physical `set`s and `rule` are carried (mapped to the
  old forms); `make`, `drop`, selectors and patterns need a graph world.
* `make … count=` materialises its members at once (at most 2,000 per statement).
