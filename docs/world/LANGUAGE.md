# The World Graph and its language (v2)

The bar, in the owner's words: the agent must understand worlds far larger than its context,
with fewer tokens and fewer tool calls than anything that exists, without depending on
screenshots, and the world must keep scaling as it grows. A new language is allowed if it wins.

This document replaces the idea of "a modelling language plus some commands" with one design:

> **The world is a database, not a file. Text is a view of it at a chosen depth and token
> budget. Edits are small patches addressed by name. What must stay true is stored in the world
> and re-checked by the engine, so understanding does not live in the agent's context.**

The legacy modelling language (Forma-Pipe) is retired as the agent's surface; its geometric
kernel stays underneath. `MODELING.md` (form and surface of a part) and `ASSEMBLIES.md` (mates
and motion) are the two largest consumers of this design and keep their content; where they
describe syntax, this document wins. v2 folds in `research/R19_agent_world_scale.md`.

### What the literature says (R19), and what it changed here

- **Whole scene in context fails; querying works.** On a scene graph of 314 objects and 15,944
  places, a frontier model with the whole graph in context scored 0.33 at 582k input tokens; an
  agent writing graph queries scored 0.77 at 2.4k tokens. Collapse/expand views and sub-graph
  retrieval point the same way; game-engine agent servers added paging only after hitting reply
  caps. → §3 and §5 are the right foundation.
- **Long context degrades early** (one benchmark: 85 % of short-context accuracy holds only to
  16k tokens). → budgets are small by default, and `brief` is ≤ 500 tokens.
- **Text beats images for counts and measurements**; images added almost nothing to a CAD agent
  (0.480 → 0.485) and cost about 530 tokens for a 768×512 sheet. → images are never sent by
  default; one at the acceptance gate.
- **Edit format matters as much as the model**: edits anchored on structure applied correctly
  100 % of the time on three of four models; unified diffs 21–93 %. → patches are semantic
  operations on names, guarded by a revision, never line diffs.
- **Measured tokens** (public tokenizers; our model's own counts not yet measured): one object
  as a relation line 14 tokens against 52–85 as JSON; twelve chairs as one pattern statement 24
  against 179 as twelve lines; a name like `chair_12` 3 tokens against 35 for a UUID; adding
  dimensions doubles a line (14 → 29); English keywords cost the same as symbols.
- **More turns correlate with worse results** on an agent benchmark (ρ = −0.77). → fewer, richer
  calls; consequence diffs instead of a follow-up query.
- **Nobody has measured** persistence of stated requirements across context resets, or edit
  locality at scale. → T29 and T31 are ours to define; they are also where a claim of "best"
  cannot be compared with anyone and must be shown against baselines we run.

## 1. Why the current surfaces cannot get there [measured]

- Trial zero: a 4× shorter program gave no end-to-end saving; 3 of 10 evaluations died on
  language limits; the agent iterated blind between renders.
- A program is all-or-nothing: to change one dimension the agent re-sends or re-reads the whole.
  At 200 parts that is the context window.
- Three surfaces are growing apart (modelling programs, `world/ask/act` words, a text form for
  mates). An agent has to hold three grammars and the engine three sets of names.
- Published systems that work on mechanisms all converge on named frames + relations + checks
  (R17); those that scale to large scenes collapse and expand a hierarchy (to be detailed by R19).

## 2. The World Graph

One typed, named, versioned graph holds everything.

**Nodes** (each has a stable path, a kind, parameters, a content hash, provenance):

| Kind | What it is |
|---|---|
| `place`, `group` | containers: a world, a room, a vehicle, a sub-assembly |
| `part` | a rigid thing with a form program, a finish and a material |
| `use` | an instance of a part or group (bolts, teeth, trees, chairs) |
| `feature` | a step of a form program that leaves named geometry (a hole, a face, an edge loop) |
| `connector` | a frame on a part, usually born from a feature (`rod.small_end` is the axis of a hole) |
| `mate`, `couple`, `drive` | joints, couplings and inputs (`ASSEMBLIES.md` §2) |
| `relation` | placement between things: on, against, inside, facing, aligned, spaced |
| `body` | physical state: pose, velocity, mass properties, contact material |
| `actor`, `action` | characters and robots, and what they do (`act`) |
| `camera`, `light`, `shot` | what is rendered |
| `rule` | the world's physics: gravity, air, friction model, scales, random seeds |
| `expect` | something that must stay true (§6) |
| `dist` | a parameter that is a distribution, not a number (§8) |

**Edges**: contains, depends-on (parameter and geometry dependencies), relates (mates,
relations), instance-of, checked-by.

**Paths** are the only way anything is referred to: `garage/car/engine/piston_1.pin`. Names are
short words unique within their parent; the shortest unique suffix resolves (`piston_1` if there
is one); an ambiguous name returns ranked candidates; opaque identifiers are never shown.
Members of a pattern are addressable (`bolts[7]`) and can be detached into ordinary nodes. Paths
are stable across sessions; a rename is recorded and old paths keep resolving for the session;
an unknown path is answered with the nearest names, never with a silent failure (references to
things that do not exist are a leading published failure).

**Evaluation is incremental.** Every derived thing — mesh at a tolerance, mass, bounds, collision
proxy, solved pose, sweep result, text summary, render cache — is a function of node hashes and
is cached by them. An edit recomputes what depends on it and nothing else; expectations are
re-checked only where their inputs changed. Cost of an edit is proportional to its consequences,
not to the size of the world.

**Revisions.** Every patch makes a revision; `tx` checkpoints, diffs and reverts are graph
operations. The journal of patches *is* the source: a world can be rebuilt from it, exported as
one text, or replayed with other seeds.

## 3. Text is a projection

Nothing is ever printed "in full" by default. Every reply is a view with a depth and a budget.

```
ask outline garage depth=2 budget=300
```
```
garage  r41  place 6.0x4.0x2.8 m  3 groups 1 actor  412 parts (371 uses)  2.3M tris  all 14 expects hold
  car        group  1 dof groups: doors(4) hood(1) wheels(4 coupled to drive)  184 parts  1210 kg
    engine   group  214 uses of 41 parts  43 mates  1 dof driven by crank  84 kg  9 expects hold
    body     group  22 parts  2 open findings (door_fl gap 1.2 mm > 0.8)
    ...3 more (wheels, interior, lights)
  shelf      group  6 boards 40 books(seed 7)  on wall_n  stable
  bench      group  11 parts  vise(1 dof)  tools(12 uses) on top
  mechanic   actor  adult 1.78 m  standing at bench  idle
```

Rules of the projection:

- **Budgeted.** The engine guarantees the reply fits the budget (default per verb; the agent can
  raise it). When it does not fit, sub-trees collapse to one line with counts and the remainder
  is addressable (`...3 more (names)`), never truncated mid-thought.
- **Salience-ordered.** What changed, what is violated, what is anomalous and what the agent
  touched recently come first; uniform things are summarised as counts and ranges ("188 bolts M8,
  3 lengths"). A summary line always carries: counts, size, mass, degrees of freedom, open
  findings, and whether expectations hold.
- **Same shape at every level**, from a world to a feature of a part, so one reading skill
  serves all scales. Text level of detail mirrors geometric level of detail.
- **Numbers carry units and provenance class** (exact / simulated / estimated) in a compact
  mark, as today. Dimensions and positions appear only when asked for or when salient: they
  double the cost of a line.
- **Exact, never model-written**: counts and totals in a summary are computed, and every cut
  says what was cut and gives the literal statement that expands it.
- **Handles for big results**: a query that matches 2,000 things returns a count, an aggregate,
  the first few rows and a handle (`@q7`) that can be narrowed (`ask @q7 where tris>1k`) or used
  as a selector (`set @q7 finish zinc`); paging is possible but never the first suggestion. A
  handle is tied to its revision; after a change it re-evaluates or says it is stale.

## 4. Statements

One line-oriented grammar for making, changing, relating, asking. Design constraints: common
statements ≤ 12 tokens; keywords are ordinary English words; one level of nesting at most
(lists); every dimensional number has a unit; everything not said is a default the engine picks
and reports once; statements are order-free within a patch (the graph orders them).

```
make <path> : <archetype or form> [key=value ...]     create
set  <path|selector> <param>=<value> ...              change (delta)
put  <path> <relation> <path> [key=value ...]         place: on, against, inside, facing, centred
mate <conn> to <conn> <kind> [range=..]               joint
couple <path> to <path> <kind> <ratio|profile>        coupling
drive <path> <motion>                                 input: 7.5deg/frame, profile, by sim
pattern <path> <along|around|grid> ... count=N        repeat as uses
fasten <path> to <path> with <N> x <standard part> on <pattern>
expect <claim>                                        contract (§6)
drop <path|selector>                                  remove
```

Form of a part, in the same grammar (kernel operations re-surfaced; each leaves named features):

```
make rod : forged steel
  profile web = hbar 22mm x 14mm flange 3mm
  sweep web along line small_end -> big_end length=143mm
  boss small_end d=30mm w=24mm ; hole small_end d=20mm
  boss big_end d=58mm w=24mm ; hole big_end d=48mm ; split big_end with 2 x M9 bolts
  round all
```

Selectors address many things in O(1) tokens: `engine/piston_*`, `car//bolt where size=M8`,
`@q7`, `parts where finish=raw and mass>1kg`.

The whole grammar fits a reference card of ≤ 900 tokens. Where the client supports
grammar-constrained decoding the grammar is published for it; otherwise a parse error returns a
valid example of the intended statement.

Patches are what the agent sends: one or many statements applied atomically, optionally guarded
by the revision they were written against (`@r41 set …`): if a node the patch touches changed
since, the patch is refused and the difference returned. No line numbers, no copied context.
The reply to a patch is the **consequence diff**, not an echo (≤ 40 tokens when nothing
notable follows):

```
world: set engine.stroke=90mm
```
```
r42  engine.stroke 86 -> 90 mm   recomputed 23 nodes in 0.4 s
  crank.throw 43 -> 45 mm · deck +4 mm · compression 10.1 -> 10.6
  WARN expect clear: valve_in_2 to piston_2 0.3 mm at crank 368 deg (was 1.2) -> lift <= 8.4 mm or relief 1 mm
  13 other expects hold
```

Errors name line, construct and fix, and list the nearest valid names or values. A failed
statement in a patch fails the patch; nothing is half-applied.

## 5. Queries replace looking

`ask` is a query language over the graph; images are a last resort, and when asked for they are
labelled and differential.

| Family | Examples |
|---|---|
| Structure | `outline`, `tree`, `where is …`, `what uses bolt_m8`, `what depends on stroke` |
| Measure | distance, clearance, angle, wall thickness, mass, centre of mass, inertia, volume |
| Relation | touching, supported by, inside, between A and B, reachable by actor, in the way of door |
| Motion | degrees of freedom, what moves when X moves, range, ratio, events table, clearance over motion |
| Physics | stable?, where does it fall, load path, required torque, what breaks first |
| View | what a camera sees by screen share, what hides X, is X in frame, legibility of silhouette |
| Difference | what changed since r12, what a patch would change (dry run), compare A with B |
| Quality | critics from `MODELING.md` §6: geometric, physical, semantic, appearance |
| State | `brief`: goals, open findings, recent changes, in ≤ 500 tokens — the resume point after context loss |

Each answer is text first, budgeted, with paths the agent can use in the next statement.

## 6. Expectations: understanding stored in the world

```
expect engine clear                          no interpenetration over the whole motion
expect engine/piston_* travel = stroke
expect cam : crank = 1 : 2
expect shelf stable under 40 kg
expect door_fl gap <= 0.8mm
expect mechanic can reach bench/vise.handle
expect camera hero sees engine >= 30% of frame
```

- Stated once, kept forever, re-checked incrementally, reported only when the truth value
  changes. A world with 500 expectations costs zero tokens while they hold.
- The engine proposes expectations it can infer (symmetry, coaxiality, contact, support,
  ratios, clearances it measured) — the agent accepts or drops them in one statement. This is
  how design intent survives a context reset.
- Functional requirements from a brief become expectations before anything is built; R17 found
  explicit requirements worth six times more than extra revision rounds.

## 7. Scaling beyond context

- **Nothing requires the whole.** Outline, selectors, handles, consequence diffs and `brief`
  mean no step needs more than a few hundred tokens of world text, whatever the world's size.
- **Edits are local**; cost follows consequences (§2).
- **Instancing and patterns** everywhere: 10,000 bolts are one part, one pattern, one line of
  outline.
- **Procedural population** with seeds: `make shelf/books : books count=40 varied seed=7`
  creates real, addressable things lazily — summarised until asked for.
- **Sessions resume from the world**, not from the transcript: `ask brief`.
- **Sub-worlds can be delegated**: a path prefix is a unit of work another agent can own, with
  the expectations at its boundary as the contract between them.

## 8. Stochastic by construction

Any parameter may be a distribution: `set table.height ~ normal(740mm, 15mm)`,
`set scene.light.hour ~ uniform(8, 18)`. A world with distributions is a generator: `sample
n=200 seed=3` yields reproducible variants, each checked against the same expectations, each
exportable with labels. Physical rules (`rule`) are parameters too — gravity, air density,
friction — so "as stochastic as possible and as physically accurate as possible to the rules of
the world you create" is one statement, not a pipeline.

## 9. Tools

Still five: `world` (patches), `ask` (queries), `act` (actors and drives over time), `shot`
(pixels), `tx` (revisions). One grammar across them. MCP and CLI are thin shells over the same
functions.

## 10. Markers and tests (World-Bench T28–T31)

| Tier | Question | Test | Target |
|---|---|---|---|
| T28 scale ("audit a city") | Does understanding survive size? | the same find-and-fix tasks in worlds of 10², 10³, 10⁴, 10⁵ parts (seeded generators, planted defects with ground truth: floating, interpenetrating, blocked exit, count against the written spec, mislabelled kind, hero object hidden from a named camera…): recall, precision, collateral changes, tokens, tool calls, images | success flat with size; tokens per task grow ≤ logarithmically; no reply over budget; 0 collateral changes |
| T29 locality | Is an edit as cheap as its consequences? | 50 edits per world size: recompute time, nodes touched, reply tokens | time and tokens independent of world size for local edits |
| T30 no-look | How far can an agent get without pixels? | the modelling and assembly trials with images disabled until the final shot; and with images allowed — count looks used | no-look success within 5 points of with-look; ≤ 2 looks per task when allowed |
| T31 persistence ("five sessions, one house") | Does intent survive a context reset? | a 2,000-object house plus a 300-part mechanism; 40 edits over 5 sessions with the context wiped between them; session 1 states 8 requirements in prose, later edits quietly threaten them | all requirements intact at the end; each session resumes in ≤ 1 call and ≤ 500 tokens |
| T32 growth ("grow it tenfold") | Can the world be built and changed in bulk? | build a 5,000-object district from a written programme, then 10 global edits ("every kitchen ≥ 12 m² gets an island") | programme satisfied by rule check; collision and stability checks pass; output tokens per placed object reported; untouched objects unchanged |
| baselines | | the same seeded worlds exported identically for: an agent with Blender Python, an agent with a game-engine agent server with paging, a whole-export-in-context agent, a graph-query (Cypher) agent; baselines may keep memory files; plus published numbers (R16, R17, R19) | reported whatever they are |

Cost units: tokens per correct part, per correct degree of freedom, per successful edit; tool
calls per task. Published reference points so far: ≈ 79k output tokens per task for a Blender
agent benchmark; 2.69 M tokens per CAD assembly task; 582k input tokens for a failing
whole-graph answer against 2.4k for a querying agent; about $0.009–0.20 per placed object in
scene-building systems; ours in trial zero 124.6k. Token counts in our reports must name the
tokenizer; our model's own tokenizer is still to be measured.

## 11. Build order

| Track | Delivers | Depends on |
|---|---|---|
| `graph` | node store, paths, incremental evaluation and caches, revisions/journal, outline with budgets and salience, selectors and handles, `brief`; existing worlds load into it; T28/T29 harness and world generators | — (read side starts now on today's world model) |
| `lang` | the statement grammar and patches with consequence diffs, error format, form statements over the kernel, migration of the `model` and `mech` text forms onto it | `graph`, `model`, `mech` |
| `expect` | expectations, inference of candidates, incremental checking wired to critics, sweep and physics | `graph`, critics, `mech` |
| `query` | the §5 families beyond what exists, view queries, differences | `graph` |
| `dist` | distributions, sampling, labelled export | `graph` |

## 12. Limits, said plainly

- This is a specification; only fragments exist (the five tools, text replies, relations,
  transactions, and what `model` and `mech` are building now).
- "Fewer tokens than anything that exists" is a claim to be measured against baselines we run
  and against published numbers; where a public benchmark exists we should run it, and the
  costly ones need the owner's go-ahead.
- An incremental graph is a real engineering investment; the first slice proves it on the read
  side before every producer is moved onto it.
