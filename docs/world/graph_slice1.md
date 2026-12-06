# World Graph, slice 1 — node store, memo layer, budgeted projection, selectors, journal

Status: implemented in `crates/forma-world/src/graph/` (read side + graph-world edits),
measured by `bench/world/scale/` (T28/T29, T31 fixtures). Spec: `LANGUAGE.md` v2 §2–§7, §10.
Numbers below were measured on a shared 4-core machine with load average 18–26 (five other
workers building); latencies are wall times under that load.

## 1. Types

| type | what |
|---|---|
| `Graph` | arena of `Node`s (`NodeId(u32)`, dead slots kept so ids never move), root = a `place` |
| `Node` | `name` (unique in its parent), `kind`, `parent`, `children`, `params`, `own_hash`, `alive`, `library` |
| `Kind` | all 19 of §2: place group part use feature connector mate couple drive relation body actor action camera light shot rule expect dist |
| `Params` | `pose`, `scale`, `material`, `mass`, `role`, `geom` (parts), `part` (instance-of edge of a `use`), `links` (depends-on edges), `text` (parameters of kinds not modelled in fields), `how` (provenance) |
| `Geom` | local box + optional triangle mesh, volume, COM, tris, exactness, content hash (1 µm) |
| `Derived` | memo layer: `Local` per thing, `GroupMemo` per container, `Agg` per node, uniform 2-D grid, `Counters` |
| `GraphSession` | graph + memo + `Memory` (revision, per-node change/seen/touched revisions) + journal + handles + goals |

Containers are `place`/`group`; things are `part`/`use`/`body` with geometry. Instancing:
uses of one library part share its `Geom` (hash-identical shapes become one part in
`from_world`); a use's own hash includes its part's geometry hash.

## 2. Path grammar

```text
path   := seg ("/" seg)*             zone_1/rack_3/bay_2/level_4/box_6
seg    := name | glob | name"["k"]"  box_*  bolts[7] (k-th member of a pattern, 1-based)
"//"   := any depth                  zone_1//box_6
```

Resolution: exact walk → renamed-path map (old paths keep resolving) → shortest unique
suffix (`bay_2/level_4/box_6`) → miss with ranked candidates (`2 nodes match 'floor_2/apt_3/
living/book_2' (did you mean building_1/…, building_2/…?)`), never an opaque id. Replies
print the shortest unique suffix of every path.

## 3. Incremental derivation

Every derived value is memoised per node and invalidated by `Derived::changed(id, old_bounds)`
after an edit:

* **Local** (bounds, mass, COM, supports, carried, pair findings) of: the thing; neighbours
  whose 3-D boxes are within the door-clear/contact pad of its old or new box and that are
  dynamic, above it, smaller (owner of a pair finding) or shape-identical; its supporters
  (load) and what rests on it; dynamic supporters' supporters (load chain); things in the
  same column only if they carry a FLOATING/UNSUPPORTED finding (their fix names what is
  below them).
* **Groundedness** is not closed over eagerly. A recomputed local whose support set or
  ground contact changed cascades to its dependents (`compute_local` → `cascade`), so only
  real support changes spread; mid-pass invalidations go to a redo list that
  `Derived::refresh` drains (≤ 8 passes).
* **Group** (peer findings: SCALE, MATERIAL, PATTERN_GAP, ASYMMETRY; extent) of the
  containers of every stale local; an extent change re-checks the dynamic things below.
* **Agg** (deep hash, counts, tris, mass, bounds, finding tallies, stems, distinct parts) of
  every stale node and its ancestors. Summary lines are cached by the agg's stamp.

`Counters {local, group, agg, invalidated}` count recomputations; every `world` reply
states them (`recomputed 22 nodes (6 local, 5 group, 11 agg) in 1.29 ms`).
`tests/graph_incremental.rs` checks after every edit (12 agent fixes + 25 random edits ×
3 themes at 1,000 parts) that incremental findings and root aggregates equal a
from-scratch computation, and that 50 edits in 3,000-part worlds recompute ≤ 120 nodes.

The first version closed groundedness eagerly over supporters and used the 2-D grid
columns as neighbourhoods: an apartment edit recomputed 1,955 nodes (every floor of the
building). Lazy cascade + 3-D filtering: 20 nodes, same results.

## 4. Projection, salience and budgets

`ask outline [path] [depth=2] [budget=400] [dims]`, `ask tree`, `ask where is <path|sel>`,
`ask find <sel>`, `ask changed [since rN]`, `ask brief`, `ask journal`, `ask dry <stmt>`.

Order (LANGUAGE v2 §3): header (`label kind N obj, U uses of P parts, T tris, M kg, W×D×H m,
FAIL a WARN b`) → FAIL/WARN lines with the literal fix (`-> world put box_6 on deck`) → the
collapsed tree (runs of ≥ 3 uniform things become one line; dimensions and positions only
when asked or salient) → cut lines that state what was cut and print the literal expand
statement (`...5 more (shelf 1, table 1, +3 kinds) -> ask outline Collection depth=1
budget=400`). Counts are exact. `[changed rN]` marks what changed since the agent last saw it.

**Salience** of a node: changed since last seen = 8, has FAIL below = 4, has WARN below = 2,
named in the last 5 calls = 1. Findings take ≤ 40 % of the budget, then breadth-first
selection by salience, then render-and-verify: entries are dropped until the reply fits.

**Budget guarantee.** Every reply's estimated size ≤ `clamp(budget, 24, 4000)` (defaults
outline 400, where 200, find 300, changed 400, brief 500, world 300). Property test
`tests/graph_budget.rs`: 720 random calls (random worlds of 3 themes, random budgets
1–5,240, random queries, edits and multi-statement texts) never exceed; defaults hold at
2,000 parts. It found two bugs (an over-long WORLD header at budgets < 30, an underflow on
an edit that compiles to no operation), both fixed. The benchmark's budget sweep (7 budgets
× 4 verbs × every world) had 0 overruns.

**Estimator** (`graph::tokens::estimate`): ASCII letter run = 1 + (len−1)/6 (1 + len/3
when it has ≥ 2 capitals); digit run = ⌈len/3⌉; a space before a digit or a run of ≥ 2
spaces = 1; other ASCII = 1; non-ASCII = 2. Tokenizers: `o200k_base` and `cl100k_base`
(tiktoken 0.14, offline, reusing R19's setup). On 531 benchmark replies (queries, budget
sweep, agent transcripts; 100–10,000 parts): real/estimate mean 0.895 (o200k) / 0.889
(cl100k), max 0.967, **0 replies where the real count exceeds the estimate**. The rule for
a space before a number was added after the first calibration, where 56/354 replies
exceeded by up to 9 % (both tokenizers split the space off a number). `chars/4` (the
surface's `approx_tokens`) under-counts these replies: it gives 0.66 of the real count.
Script: `bench/world/scale/tokenizer_check.py transcripts.jsonl`.

## 5. Selectors and handles

```text
selector := source ["in" path] ["where" cond ("and" cond)*]
source   := all | things | <kind plural> | <path or glob> | @qN | things on <path> | <flag>
cond     := key op value | flag        keys: kind name stem material mass size x y z height tris role finding part
flag     := unsupported floating failing warning finding changed touched dynamic static
```

A query returns an aggregate, the first rows by salience, and a handle:
`@q3 = things where dynamic: 9 match, 74kg; in Collection 9`. Handles are tied to the
revision they were evaluated at; used later they are re-evaluated and the reply says so
(`(@q1 r1->r2: 41 -> 42)`). They narrow (`ask @q7 where tris>1k`), act as selectors in edits
(`world set @q2 mass=2kg`) and persist across processes (`<session>/graph.json`). Finding
conditions walk only subtrees whose tallies are non-zero (cost ∝ findings, not world size).
`world @r41 <stmt>` refuses with `ERR STALE <nodes> changed since r41; nothing applied` plus
the consequence-level difference when any node it touches changed after r41. Tests:
`tests/graph_select.rs` (narrowing ⊆, determinism, revision tie, unknown handle, handle as
edit target, guard refuse/pass).

## 6. Brief, journal, replay

`ask brief` (≤ 500): header, goals, open finding tallies, the top FAIL lines with fixes,
recent patches, unusual containers, live handles, next statements. `ask changed since rN`:
patches, nodes changed, findings appeared/cleared (net), newest first. Edits made by other
tools on a real session appear as `(edit outside the graph: r1 -> r2, 3 nodes changed)`
with their finding diff (the mirror diffs own hashes by path on rebuild).

The journal is the list of resolved `Op`s (serde, JSON lines): copy, group, remove,
set pose/scale/material/mass/role/text, rename. Replay = regenerate the base from
`(theme, n, seed)` and apply the ops: identical content hash (`tests/graph_t28.rs`, 12
agent fixes + 20 edits, with a JSONL round trip; `tests/graph_t31.rs`, 40 edits).

## 7. Benchmark (T28/T29/T31)

`bench/world/scale/graph_scale.rs` (example `graph_scale`): generators for 3 themes
(warehouse, apartments, factory) at 10²–10⁵ things with the 12 planted defects (FLOATING,
UNSUPPORTED, TOPPLE, OVERLAP, BLOCKED_DOOR, OUTSIDE, UNREACHABLE, DUPLICATE, SCALE, MATERIAL,
PATTERN_GAP, ASYMMETRY), the reference agent, the budget sweep, 50 edits, JSON export
(`--export`, schema `forma.graph-export/1`, with truth files) and `export_blend.py` (same
world as a `.blend`). Round trip at 135 objects: a session that opens the `.blend` reports
all 12 planted codes on the same subjects through `ask brief`; it also reports 34 extra
UNREACHABLE warnings because the mirror uses the default reach (2.1 m, warehouse rule 5 m). Briefs for real agents:
`bench/world/scale/briefs/`. Curves: `curves.py` → `curves.png` + tables.

The reference agent is scripted (it knows which finding answers which task kind) and
copies the fix the reply prints; it is the floor our surface gives, not an LLM result.

Results (seed 1; `bench/world/scale/results/`; sizes 10²–10⁴ in one process, 10⁵ one
process per theme; peak MB is the process high-water mark, so it is cumulative across the
sizes of one process). Reference agent: one `ask find all where finding=CODE` + the printed
`world` fix per task.

| theme | things | load ms | peak MB | outline ms | brief ms | where ms | find ms | scan ms | T28 ok | calls | tok/task (max) | edit nodes mean/max | edit ms mean/max | budget overruns | loadavg |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| apartments | 150 | 0 | 51 | 0.09 | 0.08 | 0.02 | 0.05 | 0.03 | 12/12 | 24 | 178 (222) | 19.2/22 | 0.06/0.08 | 0 | 18.25 20.74 19.76 |
| apartments | 987 | 5 | 51 | 0.14 | 0.18 | 0.03 | 0.09 | 0.11 | 12/12 | 24 | 196 (246) | 19.7/24 | 0.27/8.16 | 0 | 18.25 20.74 19.76 |
| apartments | 9852 | 110 | 51 | 0.39 | 0.23 | 0.06 | 0.25 | 0.97 | 12/12 | 24 | 217 (276) | 19.4/22 | 0.37/4.43 | 0 | 18.25 20.74 19.76 |
| apartments | 98502 | 1373 | 190 | 11.93 | 1.02 | 0.54 | 0.79 | 25.08 | 12/12 | 24 | 217 (276) | 19.1/22 | 1.14/6.16 | 0 | 18.18 20.77 19.76 |
| factory | 217 | 1 | 51 | 0.10 | 0.07 | 0.02 | 0.05 | 0.03 | 12/12 | 24 | 182 (241) | 18.1/20 | 0.04/0.07 | 0 | 18.25 20.74 19.76 |
| factory | 1044 | 7 | 51 | 0.23 | 0.12 | 0.02 | 0.07 | 0.11 | 12/12 | 24 | 206 (265) | 17.9/20 | 0.05/0.10 | 0 | 18.25 20.74 19.76 |
| factory | 10243 | 51 | 51 | 0.91 | 0.21 | 0.06 | 0.19 | 1.02 | 12/12 | 24 | 206 (263) | 17.8/20 | 0.09/0.13 | 0 | 18.25 20.74 19.76 |
| factory | 102245 | 564 | 188 | 12.38 | 6.66 | 0.65 | 5.12 | 24.31 | 12/12 | 24 | 207 (263) | 18.0/18 | 1.30/8.90 | 0 | 18.25 20.74 19.76 |
| warehouse | 135 | 1 | 4 | 0.10 | 0.07 | 0.02 | 0.04 | 0.02 | 12/12 | 24 | 183 (237) | 31.5/40 | 0.06/0.14 | 0 | 18.25 20.74 19.76 |
| warehouse | 1024 | 13 | 9 | 0.22 | 8.19 | 0.03 | 0.06 | 0.13 | 12/12 | 24 | 216 (277) | 33.4/38 | 0.32/12.17 | 0 | 18.25 20.74 19.76 |
| warehouse | 10138 | 101 | 51 | 0.71 | 0.33 | 0.10 | 0.18 | 5.21 | 12/12 | 24 | 217 (277) | 31.2/38 | 0.12/0.22 | 0 | 18.25 20.74 19.76 |
| warehouse | 101397 | 797 | 195 | 11.58 | 1.71 | 5.75 | 1.40 | 20.54 | 12/12 | 24 | 217 (285) | 32.7/38 | 1.69/5.82 | 0 | 18.18 20.77 19.76 |

Reply size (estimated tokens) against budget, max over themes and sizes:
| budget | brief | find | outline | tree |
|---:|---:|---:|---:|---:|
| 30 | 20 | 30 | 5 | 5 |
| 60 | 20 | 56 | 56 | 56 |
| 120 | 89 | 115 | 99 | 83 |
| 250 | 245 | 242 | 246 | 246 |
| 500 | 282 | 497 | 487 | 486 |
| 1000 | 495 | 993 | 996 | 981 |
| 2000 | 893 | 1994 | 1996 | 1993 |


![curves](../../bench/world/scale/results/curves.png)

Reading: T28 tokens per task are flat from 10³ to 10⁵ (≈ 180–220 estimated tokens, 2 calls,
12/12 solved, 0 collateral, 0 new findings, all themes, all sizes). T29: a local edit
recomputes 18–33 nodes whatever the world size (flat curve). Replies never exceed their
budget (0 overruns in 336 sweep replies; at budget 30 `outline`/`tree` return only the
header line because the header + one cut line do not fit).

T31 (`tests/graph_t31.rs`, brief `briefs/t31_house.txt`): 2,000-part house (`apartments`, seed 31), 8 goals
stored with `world goal`, 5 sessions × 8 scripted edits. Brief at each session start
196, 399, 378, 423, 393 tokens (≤ 500, goals included); `changed since` lists each session's 8
patches; requirements left broken per session are pinned (`[2,6] [2,6,7,8] [2,4,5,6] [4,6]
[4,6]`); the 40 edits replay to the identical hash. Requirements 7–8 (per-kitchen counts,
`on` relations) need the `expect` track and are scored through proxies.

## 8. Engine scale at 10⁵

At ~10⁵ things (warehouse 101,397; apartments 98,502; factory 102,245), release build,
load average 18–21:

* load (generate excluded; full memo build: every local, group, aggregate): 0.56–1.37 s;
  peak memory 176–195 MB;
* `ask outline` 12 ms, `ask brief` 1–7 ms, `ask where is` 0.5–6 ms, `ask find all where
  finding=X` 0.8–5 ms, full scan selector (`things where material=glass`) 20–25 ms;
* edits 1.1–1.7 ms mean, ≤ 9 ms max, 18–33 nodes recomputed; T28 12/12 per theme.

Bottlenecks found and fixed in `graph/` (first three):

1. **Invalidation spread** (`derive::changed`): groundedness was closed eagerly over every
   supporter, and the 2-D grid's columns were used as neighbourhoods. Stacked floors made
   one apartment edit recompute the whole building (1,955 nodes at 3,000 things, 336 ms in
   debug). Fixed by the lazy support-change cascade and 3-D filtering: 20 nodes.
2. **`short()` path suffixes**: built and compared full path strings of every namesake
   (10⁴ `box_6`s at 10⁵): O(namesakes × path length) per printed name. Now walks parents
   comparing names, no strings.
3. **`find` rendered every row** before fitting the budget: a selector matching 10⁵ things
   rendered 10⁵ lines (the first 10⁵ run stalled in the budget sweep and was stopped). Now
   rows are scored, sorted, and rendered only until the budget is full.

Remaining in `graph/`: root `outline` is 12 ms at 10⁵ (linear in the root's container
count; fine, not constant); full-scan selectors are O(n) (25 ms); load is O(n log n);
`journal::touch` rescans all nodes when a library part changes; the session mirror is
rebuilt O(n) after every edit made by another tool.

Bottlenecks in other modules (not changed): `surface::session::Session::ingested` re-ingests
the whole world after every revision (meshes, mass properties, static analysis), so the
mirror rebuild sits behind a full ingest; `surface::ask` builds `static_findings` over all
bodies for many queries; the Blender bridge pull/load is per-object and dominates `world
open` at 10⁴+ objects (not measured at 10⁵ here: the `.blend` path was tested at 135
objects only).

## 9. On real sessions

`ask` texts whose first word is a graph verb or a selector source and is not followed by
`(` go to `graph::surface`, which mirrors the session's ingested world (`from_world`:
collections → groups, a collection named `a/b/c` nests under `a/b`; repeated shapes →
library part + uses; cameras, lights, actors, the rule node, placements as relations).
Everything else (`where(mug)`, `mass(cup)`) is untouched. A trailing `budget=N` on any
`ask` text caps the rendered reply (cut line: `... +K lines cut; ask findings() budget=3N`);
without it replies are byte-identical. Graph edits (`world set @q3 …`, `world @r41 …`) run on
graph worlds; on sessions only `ask dry <stmt>` runs them, on the mirror.

## 10. Interfaces left for other tracks

* **lang**: `Op` (journal) is the lowered form of every statement; `GraphSession::call`
  is the text entry. A parser can emit `Op`s directly.
* **expect**: `Kind::Expect` nodes exist; `GFinding` is the shape an expectation result should
  take (code, sev, subject, value/limit/unit, literal fix); `Derived::findings_under` and the
  tallies make them show up in outline/brief/selectors without change. Goals are stored as
  text only today.
* **query**: `select::eval` over `Ctx {g, d, s, handle}`; add keys/flags in `KEYS`/`FLAGS`.
* **mech**: `Kind::{Mate, Couple, Drive, Connector}` and `Params.links` (depends-on edges);
  `Derived::changed` is the invalidation hook; mechanical findings would join `Local`.
* **model**: `Geom::from_mesh` + `from_world::from_ingested`; parts/uses by content hash.
* **world tool**: a `world` statement that lowers graph `Op`s to session overrides
  (`state.bodies`, placements) would make graph edits work on real sessions
  (`src/surface/world.rs`, not changed here).

## 11. Limits

* Contact, support and overlap use world-axis boxes (exact for the generator's boxes,
  conservative for rotated meshes; marked `~`).
* The mirror of a `.blend` uses default rules (reach 2.1 m); theme rules travel in the JSON
  export and as scene custom properties but the ingest does not read them.
* The reference agent is scripted; no LLM agent was run on T28/T31 in this slice.
* Token counts are estimates calibrated on our own replies; other text shapes (long
  identifiers, non-ASCII names) are covered by the conservative rules but were not measured.
