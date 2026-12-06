# Verification of the lang track (`claude/world-lang` @ d5edfd8)

Independent red-team verification. Everything below was run on this machine (4 cores, 15 GB,
no GPU) on branch `claude/world-verify-lang`; machine load is given beside every timing.
Tokenizer: **tiktoken `o200k_base`** (and `cl100k_base` where noted), run offline after the
first fetch of the encoding files; the owner's model's tokenizer is not available offline.
The engine's own `estimate()` is called "estimated tokens". Nothing about the project was sent
to any external service (the only fetches were the public tiktoken encodings and the `bpy`,
`xgrammar`, `tiktoken` packages).

Verifier's material (all new files; no engine file was edited):

| file | what |
|---|---|
| `bench/world/lang/verify/agent200.txt`, `agent200_setup.txt` | 215 statements (+12 setup lines) written from the reference card alone, committed (9172615) **before** the parser was read |
| `crates/forma-world/tests/lang_verify_harness.rs` | job harness: fresh world, send text, resend the `try:` verbatim, intended-statement hash; card-only session run |
| `bench/world/lang/verify/make_corpus.py`, `analyse_errors.py` | independent 446-case broken-statement corpus (10 classes) and its classifier |
| `crates/forma-world/tests/lang_verify_roundtrip.rs` | text-first round-trip generator (unicode, extremes, every unit atom, comments, tabs, CR) |
| `crates/forma-world/tests/lang_verify_atomic.rs` | atomicity property test (300 random failing patches, full-state snapshot, follow-up equivalence), replay property, extreme values |
| `crates/forma-world/tests/lang_verify_defects.rs` | **17 failing tests** (D1–D14, D16, D17, D19), one per defect, plus `lang_verify_oom.rs` (D15, aborts the process) and `lang_verify_bounds.rs` (D18) |
| `bench/world/lang/verify/make_budget.py` | 300 budgeted edits for the consequence-diff check |
| `crates/forma-world/tests/lang_verify_t32.rs`, `bench/world/lang/verify/t32v_check.py` | a 5,070-object office campus of the verifier's design + 10 global edits, checked from exports only |
| `crates/forma-world/tests/lang_verify_compat.rs` | session-reply dump compiled on base c4925b7 and on d5edfd8, diffed |
| `crates/forma-world/tests/lang_verify_latency.rs` | lang edit vs the graph session's own edit on the same worlds |
| `bench/world/lang/verify/tight_baselines.py` | tighter Blender Python arm, grep-reading JSON arm, ours + the read its reference silently used |
| `bench/world/lang/verify/gbnf_agree.py` | GBNF (XGrammar) vs parser agreement |
| `bench/world/lang/verify/results/*` | raw outputs quoted below |

Build: `export CARGO_PROFILE_DEV_DEBUG=0 CARGO_PROFILE_TEST_DEBUG=0 CARGO_INCREMENTAL=0`, all
tests `--release`. The builder's own tests (`lang_grammar` 6, `lang_errors` 1, `lang_patch` 10,
`lang_compat` 5, lib `lang` 6) all pass on d5edfd8.

---

## 1. Card 770 tokens; 22 common statements ≤ 12; GBNF accepts valid, rejects malformed

**Reproduced.** `card_tokens.py`: CARD o200k 770 / cl100k 772; GBNF 1,056 / 1,054; common max
12 / 12; bulk max 21. `gbnf_check.py` (XGrammar 0.1.x): compiles, accepts 33/33, accepts 0/5
malformed. All as claimed.

**Independent.** 215 statements written from the card alone, then sent in order to one
session (`agent_session_sequence`; full log `results/agent_session.md`):

| measure | value |
|---|---:|
| parse first time | **207 / 215 (96.3 %)** |
| applied first time | **132 / 215 (61.4 %)** |
| failures with a `try:` | 24 of 83 |
| … resent verbatim and did what was meant | **4** |
| … resend refused | 2 |
| … resend did something else | **18** (6 of them deleted things: `drop lib/chair`, `drop lib/rug`, `drop lib/crate`, `drop lib/book` — library parts every use instantiates —, all 12 books for `books[0]`, the whole `hall` room for `drop wall1`) |

Failure causes (first error code): UNKNOWN_NAME 35 (many are cascades of earlier failures),
NO_ROOM 16 (4 are defect **D1**: any `count=` on the floor of a room made with the card's own
`make … : room` is "only 0 fit; use count<=0"), VALUE 8, EMPTY 6, AMBIGUOUS 5 (defect **D2**:
after `make kitchen/table : table` the hidden part `lib/table` makes the card's own
`set table …`/`put cup on table` ambiguous, and AMBIGUOUS carries no `try:`), others ≤ 3.
Also: `set things where height>2m height=2m` matches nothing because `height` in a condition is
the bottom's elevation, not the size the same word sets (D19). The 8 that do not parse are reasonable refusals (`size=1.6m x 90cm x 75cm` on `set`,
`… static` as a bare flag, `put the cup on the table`, `height 75cm`).

GBNF vs parser on the same 217 world statements (`gbnf_agree.py`): both accept 201, both
reject 8, **grammar rejects 8 the parser accepts**, among them two card forms: `make
kitchen/table2 : like kitchen/table` (a path after `like`) and any `# comment`; also
`material = oak`. Under constrained decoding those cannot be written.

**Verdict: HOLDS WITH LIMITS.** The token numbers hold. The card teaches statements that parse
(96 %), but only 61 % apply first time in a world the card's own statements built, and the
error replies fix 4 of 83 failures while making 18 worse. Two of the card's promises fail in
lang-made worlds (D1, D2).

## 2. parse → print → parse identity

**Reproduced:** `parse_print_parse_is_identity` passes (5,000 from the builder's tree
generator).

**Independent** (`lang_verify_roundtrip.rs`, text-first, 5,000 statements: unicode names
`küche/стол/桌子/ρ_tank/o'brien`, numbers from 5e-324 to 1.797e308, `0.1+0.2`, `-0.0`,
scientific and `12.0` spellings, every unit atom with powers 2–3 and `/`, `*` compounds,
nested `on/in/where … and …` selectors, comments with `:`/`=`, tabs, CRLF, spaces around `=`):
**P2 round-trip failures 0, P3 changed numbers 0, P1 parse failures 0** except 192 statements
of the form `<source> on <path>` with a source other than `things` — the doc's EBNF
(`selector = source [ "on" path ] …`) allows it, the parser and the card do not
(`selector_on_after_any_source` fails). `;` inside a comment stays a comment (passes).

**Verdict: HOLDS** (the doc's EBNF over-promises `on` after any source).

## 3. Self-fixing errors (builder: 85.7 %, gate ≥ 90 % not met)

**Reproduced:** `lang_bench corpus` → 315 cases, 270 ok (85.7 %); `lang_errors` passes.
Note the test asserts ≥ 90 % **per recoverable class** and excludes the missing-value class,
i.e. it encodes a weaker gate than the brief's overall ≥ 90 % (disclosed in the doc).

**Independent corpus** (`make_corpus.py`, 446 cases over the 150-thing apartments world, my own
taxonomy; intended statement given where the intent is inferable — 249 cases —, otherwise
the right behaviour is a refusal with no confident fix). Each `try:` is resent verbatim to a
fresh world and its content hash compared with the intended statement's
(`results/errors_corpus.md`):

| class | n | fixed | accepted as meant | wrong fix | guess fix* | fix refused | no fix | correct refusal | silently wrong | stale guard passed |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| typo (verb/key/relation/unit/material) | 45 | 37 | 1 | 3 | 0 | 0 | 2 | 0 | 2 | 0 |
| units (missing / wrong, SI intent) | 45 | 27 | 0 | 4 | 8 | 0 | 6 | 0 | 0 | 0 |
| order | 45 | 35 | 0 | 0 | 0 | 0 | 10 | 0 | 0 | 0 |
| unknown names near real ones | 46 | 23 | 0 | 0 | 16 | 0 | 0 | 7 | 0 | 0 |
| missing values | 40 | 0 | 0 | 0 | 0 | 0 | 0 | 40 | 0 | 0 |
| wrong kinds | 45 | 0 | 0 | 0 | 8 | 0 | 4 | 30 | 3 | 0 |
| stale revision guards | 45 | 0 | 9 | 0 | 0 | 0 | 0 | 18 | 0 | 18 |
| ambiguous selectors | 45 | 0 | 0 | 0 | 0 | 0 | 0 | 45 | 0 | 0 |
| mixed old/new syntax | 45 | 23 | 6 | 0 | 0 | 0 | 16 | 0 | 0 | 0 |
| natural-language slips | 45 | 7 | 0 | 0 | 0 | 8 | 26 | 4 | 0 | 0 |
| **total** | **446** | **152** | **16** | **7** | **32** | **8** | **64** | **144** | **5** | **18** |

\* guess fix: intent not inferable, the fix changed the world. 16 are reasonable dimension
guesses (`height=75kg` → `75cm`, `yaw=90cm` → `90deg`); **16 are confident wrong fixes on
names that do not exist**: `chair_9` → `chair_1`, `jar_8` → `jar_1`, `book_9` → `book_1`,
`stool_7` → `stool_1`, `bedroom/lamp` → `lamp_l` (one of two), `apt_9/living/table` →
`apt_1/living/table`, `apt_2/kitchen/table` → **`lib/table`** (`set` changes every table's
part; `drop` deletes the part every table uses — and that drop is accepted with "holds: no
findings" while 3 uses keep pointing at a dead node, D4), `apt_2/living/rug` → `drop lib/bag`.

* Repair rate where an intent exists: **168 / 249 = 67.5 %** (fixed 152 + accepted 16).
  Per comparable class: typos 84 %, order 78 %, units 60 %, misspelt names 100 % (23/23 — the
  builder's "path" class), mixed syntax 64 %, natural slips 16 %.
* **Confident wrong suggestions: 23 / 446 (5.2 %)** = 7 against a known intent (`90mc` →
  `90m`, a 90-metre jar; `yaw=1.57` → `1.57deg`, ×4) + 16 name guesses above. Plus 5 broken
  statements applied **silently** and wrongly: `material=ssteel`/`bbeech` are stored as typed
  with steel's/beech's density (`beeco` is refused: D9), and `put apt_1/kitchen on
  apt_1/living/table` moves a whole room onto a table (D8).
* Reply size: first error line median 30, p90 48, **max 55 o200k** (≤ 60 holds).
* Not covered by the builder's classes: in the card-only session, 18 of 24 `try:` were wrong
  (§1). `set kitchen hour=18` → `try: … hour=18s` (stored 0.005 h).

**Verdict: DOES NOT HOLD.** Gate ≥ 90 %: builder 85.7 % on their own mutations; **67.5 %** on
an independent corpus; and the replies are not safe to "copy verbatim" as the card instructs:
5.2 % are confidently wrong, several destructive (D3, D10, D13).

## 4. Atomic patches, replay, guard

**Reproduced:** `atomic_under_injected_failures`, `replay_reproduces_hashes`,
`guard_refuses_with_the_difference` pass.

**Independent** (`lang_verify_atomic.rs`; apartments 150/300 things, 7 seeds, 0–2 prior patches,
patches of 2–7 random statements incl. bulk `set things in … where`, `make … : books count=`,
`pattern`, `drop things on`, renames, `rule`; failure by injection after statement k, by an
unresolvable statement at a random index, or by EXISTS): 300 refused patches. Snapshot =
content hash, revision, both journals, the full engine export (with derived masses), finding
tallies of every container, per-node revision stamps; then the same valid follow-up on the
failed session and on a fresh one.

* **299 / 300 left no trace. 1 / 300 did**: `rule reach=198cm; set …/nightstand_r yaw=255deg`
  refused → finding tallies 1 FAIL 2 WARN → 1 FAIL 3 WARN, and the next reply's `holds:`
  differs from a fresh session's (**D6**, deterministic repro). Cause, verified: the rule's undo
  rebuilds the memo layer from scratch, and the full derivation finds a WARN (ASYMMETRY of
  `lamp_r` after its mirror `lamp_l` moved in a prior patch) that the incremental derivation
  had missed. The hash is unchanged, but the state the agent is shown changed.
* Replay: **40 / 40** random 25-patch sessions replay to the live hash.
* Panics: 0 in 300 trials. But **`set <thing> scale=1e308` aborts the process with an
  out-of-memory error** after ~24 s (D15, `lang_verify_oom.rs`), and `pattern … grid 1000 x
  1000` does not return (D18; `grid 100 x 100` = 10,000 uses took 37 s). Accepted and stored:
  `pos=(1e308,0,0)m` → `inf`, `height=1e308m` → "mass inf kg … holds: no findings",
  `mass=-5kg`, `rule reach=-1m`, `fasten table to table`, `name=apt_1/kitchen/fridge` (a name
  with slashes) (D12).
* Guard: refuses a changed touched node (9/9) and a selector that gained a member after r0
  (9/9), passes an untouched one (9/9); **accepts a
  revision that does not exist yet** (`@r9` at r1, 9/9, D11); does not refuse `@r0 put vase on
  table` after the table changed (the table is read, not touched — consistent with
  LANGUAGE.md's "a node the patch touches", noted as a limit).
* Concurrency: not applicable — `LangSession` is not reachable from any server or MCP tool
  (only the Blender-session compat path is); two sessions share no global state (no statics
  in `src/lang`).

**Verdict: HOLDS WITH LIMITS** — hash/revision/journal atomicity holds; derived findings do not
always (D6); resource bounds are missing (D15, D18).

## 5. Consequence diff never over budget; quiet replies ≤ 40

**Reproduced:** `consequence_diff_budgets` passes (estimated tokens).

**Independent** (`make_budget.py`, 300 edits with random budgets 20–330 on apartments-150):
0 replies over the effective budget in o200k (2 replies of 22 at `budget=21`, which the engine
clamps to its minimum 24). Quiet replies: 120, median 34 o200k, **28 over 40** (max 55; mostly
`drop things on …` with long paths — the builder measured single-node `set`s only).

Completeness, edits whose consequences matter:

| edit | named in the reply? |
|---|---|
| drop the counter under 5 jars / the shelf under 5 books | yes, 5 × `+FAIL FLOATING` with fixes |
| move a sofa or chair into the door's clear zone | yes, `+FAIL BLOCKED_DOOR` |
| raise a wall shelf above reach | yes, `+WARN UNREACHABLE` per book |
| lower / raise a counter under jars | yes (jars do not follow a `height` change: FLOATING / OVERLAP) |
| scale a fridge ×2 | overlaps + room mass +310 % |
| `set book_1 mass=400kg` on a wall shelf | **nothing** beyond the parameter: the engine has no load/capacity check, so an overloaded shelf cannot be reported |
| move `lamp_l` far away | **misses** the new ASYMMETRY WARN on its peer `lamp_r` (D16): non-local consequence, incremental derivation |
| `rule gravity=(9.81,0,0)m/s2` | **"· 0 nodes … holds: 81 FAIL 42 WARN" and not one `+FAIL` line** (D5); `rule reach=1m` → 30 WARNs appear, none named; `rule reach=2.1m` clears them silently |
| any of the above at `budget=40…73` | **every FAIL line and the "…N more lines" marker are dropped and the reply ends "holds: no other findings"** (D17: `drop apt_1/kitchen/counter budget=40` → five floating jars unmentioned) |
| at `budget=97…200` | FAIL lines that would fit in o200k are cut (the estimator over-counts); the reply shows "…4 more lines" only |

**Verdict: HOLDS WITH LIMITS.** Never over budget: holds. Quiet ≤ 40: holds for single-node
`set` (the builder's sample), not for removals with long paths (28/120 over). Completeness:
local consequences are named; rule changes and small budgets hide FAILs that appeared — a short
reply that omits consequences, which is what the track exists to prevent.

## 6. Edit suite (200 tasks, ours 103 vs Blender 256 vs JSON Patch 92,150)

**Reproduced exactly** (`lang_bench edits` + `edit_suite.py --blender`, bpy 5.3.0, 16 min
wall, load ≤ 3.3; `results/edit_suite_reproduced.md`): all four interfaces 200/200 truth; median
in+out ours **103**, Blender **256**, JSON whole **184,222**, JSON Patch **92,150**; the per-class
table matches the doc.

**Fairness.**

* *Truth checker*: `truth.py` is independent of the engine (pure Python over exported records;
  no shared code with the solutions). It checks geometry, part and material only (text
  parameters are not exported). For "ours" it grades the engine's own export after the
  statement — independent code, but the engine's view of itself.
* *JSON Patch arm is a strawman*: its `out` is the whole world file (92,111 tokens at 985
  things, ~898k at 9,850 — beyond any context window, so at 10⁴ the arm "succeeds" only on
  paper). An agent with grep/jq reads only the records it needs. My **json_grep** arm (same
  RFC 6902 patch, `out` = the target's room / the support's room / the parts / the matching
  stems as compact lines, +12 tokens per grep, 2–3 calls): 200/200 truth, **median 1,727**
  (×11 ours per task, not ×895).
* *Blender arm*: the builder's scripts paste a generic helper (`bb` with a depsgraph update,
  `on_top`, `free_on`) into most tasks. My **blender_tight** scripts (`tight_baselines.py`,
  all 200 rewritten by class, not just 20: `o.scale.z*=h/o.dimensions.z` for resize,
  `obj.data=mesh` for replace, a one-loop material change for bulk/conditional, compact
  helpers elsewhere) pass truth **200/200** at **median 225** (builder 256).
* *Our reference uses facts the brief does not give*: the `move` and `replace` statements put
  the thing at an absolute position computed from its current one (`set … pos=(2.35,2.69,0)m`,
  `make … at=(9.9,3.8,0)m`). An agent working from the card must read it first (`ask where is`,
  measured: +104–110 tokens, +1 call). (`move … by (…)`, an old graph form, avoids the read for
  moves but is not on the card; `replace` has no read-free form.)
* *Task classes*: all eight classes are single statements in our language (relations, a free
  spot, selectors). Classes that need values read from the world are absent; e.g. "swap the
  sofa and the bookcase": ours 2 reads + 1 patch ≈ 298 tokens / 3 calls, Blender ≈ 72 / 1.

Re-derived (o200k, median in+out; `results/edit_suite_tight.md`):

| class | things | ours (builder) | ours + read | Blender (builder) | Blender tight (× ours+read) | JSON grep (×) | JSON Patch (builder) |
|---|---:|---:|---:|---:|---:|---:|---:|
| add | 148 / 985 / 9850 | 93 / 109 / 116 | same | 525 / 525 / 520 | 522 / 522 / 517 (5.6 / 4.8 / 4.5) | 2,071 (22 / 19 / 18) | 16,113 / 92,204 / 897,708 |
| bulk | 〃 | 81 / 109 / 125 | same | 197 / 195 / 195 | 93 / 91 / 91 (1.1 / **0.8 / 0.7**) | 1,311–1,743 (16 / 16 / 14) | 16,227 / 92,370 / 897,896 |
| conditional | 〃 | 82 / 249 / 258 | same | 202 | 97 (1.2 / **0.4 / 0.4**) | 1,747 / 10,512 / 21,202 | 16,263 / 93,724 / 901,024 |
| move | 〃 | 68 / 78 / 86 | 177 / 182 / 190 | 278 / 278 / 273 | 243 / 243 / 238 (1.4 / 1.3 / 1.3) | ~1,920 (11 / 11 / 10) | 16,054 / 92,141 / 897,656 |
| remove | 〃 | 103 / 105 / 117 | same | 257 / 258 / 258 | 226 / 227 / 227 (2.2 / 2.2 / 1.9) | ~1,950 (19 / 19 / 17) | 16,089 / 92,180 / 897,696 |
| replace | 〃 | 90 / 94 / 106 | 204 / 204 / 216 | 202 | 51 (**0.2 / 0.2 / 0.2**) | 219 (1.1 / 1.1 / 1.0) | 16,042 / 92,133 / 897,644 |
| resize | 〃 | 46 / 54 / 62 | same | 158 | 54 (1.2 / 1.0 / **0.9**) | 258 (5.6 / 4.8 / 4.2) | 16,081 / 92,172 / 897,684 |
| retarget | 〃 | 153 / 186 / 249 | same | 422 / 420 / 422 | 412 / 410 / 412 (2.7 / 2.2 / 1.7) | 1,344–2,033 (9 / 11 / 5) | 16,055 / 92,150 / 897,661 |
| **all 200** | | **103** | **122** | **256** | **225** | **1,727** | **92,150** |

Per task, tight Blender is cheaper than ours+read on **65 / 200** tasks; median per-task ratio
Blender/ours **1.2×** (builder's headline 256/103 = 2.5×); JSON grep/ours 11×. Ours keeps 1 call
on six classes; the advantage is real for relational edits (add, retarget, remove, move:
1.3–5.6×) and absent or reversed for replace, bulk and conditional edits at 10³–10⁴ and resize
(0.2–1.2×) — partly because our reply lists the findings that cleared (≈ 250 tokens).

*The faster .blend exporter at 10⁴* differs from the standard one only by omitting rigid
bodies (diffed). No task reads or writes rigid bodies, `truth.py` and `dump_blend.py` ignore
them, and token counts do not depend on them: **no result changes** (only Blender's run time,
which is not reported).

**Verdict: HOLDS WITH LIMITS.** 200/200 and the builder's numbers reproduce; ours is the
cheapest interface overall, but the margin over a competent Blender user is ~1.2× per task
(1.8× on medians), not 2.5×, and the JSON-Patch comparison (×895) is a strawman — a grep-reading
JSON agent is ×11.

## 7. T32: 5,120 objects, 6.58 tokens/object, 0 findings, untouched byte-identical

**Reproduced exactly:** `lang_bench t32` + `t32_check.py` → 5,120 placed, 33,673 o200k
written = **6.58/object**, 16,785 read, 202 ms (load ~1.4), 0 FAIL 0 WARN before and after,
0 untouched objects changed in all 10 edits, "T32 CHECK PASS". Composition: 1,344 of the
5,120 objects (26 %) are room shells generated by one `make … : room` each and 2,304 (45 %)
are books from `count=` — the per-object figure is a property of this programme.

**Independent world** (`lang_verify_t32.rs`, `t32v_check.py`): an office campus of 13 × 10
offices (room 8 m × 6 m, 6 desks and 6 chairs by `pattern … grid 3 x 2`, 2 shelves × 4 books
by `count=`, 6 lamps put on desks, cabinet, plant, 2 crates by `pattern`), 131 patches:

| measure | value |
|---|---|
| placed objects | 5,070 |
| tokens written / read per object (o200k) | **13.87 / 6.91** |
| build | 291 ms (load ~1.5); 0 FAIL 0 WARN |
| untouched objects changed by the 10 edits | **0 in all 10** (byte-identical records) |
| addressed objects not changed as asked | 0 |
| edit 2 `set desks height=72cm` | 780 desks lowered; **all 780 lamps left floating 3 cm above them → 780 FAIL** (a `height` change does not carry what rests on the thing; `pos` does). Reported in the reply (cut to budget). |
| edit 5 `make each/rug : rug 2m x 1.5m for each rooms where area>=40m2` | refused whole: NO_ROOM in the first office (no 2 × 1.5 m free spot) — nothing applied |

**Verdict: HOLDS WITH LIMITS.** Byte-identity of untouched objects and 0 findings after build
reproduce on a different world. 6.58 tokens/object is programme-specific (13.9 on mine). A
global resize leaves what stands on the resized things floating.

## 8. Latency 0.06 → 0.65 ms (10² → 10⁵), gate ≤ 2× not met

**Reproduced** (`lang_bench latency`, load average 1.4 while a Blender job ran on one core):
148: 0.06 ms · 985: 0.12 · 9,850: 0.25 · 98,500: **0.48 ms** median (8×; builder 10.8×);
refresh+findings 0.04 → 0.38 ms; lower+apply 0.01 → 0.07; reply 0.01.

**Cause checked** (`lang_verify_latency.rs`, same worlds, same statements through the graph
session's own old `set` entry; load 1.3–1.6):

| things | lang edit | lang refresh+findings | graph-session edit | lang / graph |
|---:|---:|---:|---:|---:|
| 148 | 0.058 ms | 0.042 | 0.050 | 1.16 |
| 985 | 0.120 | 0.093 | 0.109 | 1.10 |
| 9,850 | 0.256 | 0.199 | 0.232 | 1.11 |
| 98,500 | 0.505 | 0.319 | 0.358 | 1.41 |

The graph layer alone grows 7.2×; lang adds 10–41 %. **Verdict: HOLDS** (the gate is not met,
as reported; the stated cause — the graph memo layer's re-derivation — is confirmed; the lang
share grows slightly at 10⁵).

## 9. Old forms: byte-identical replies

**Independent diff** (`lang_verify_compat.rs` compiled and run on base c4925b7 and on d5edfd8,
51 texts on a fresh table-scene session each; `results/compat_session.diff`):

* all **15 SPEC/valid old forms: byte-identical**; 20 malformed old forms: byte-identical;
* 16 texts changed — all lang-shaped: 15 now work or get NOT_AVAILABLE (intended), and one
  malformed old-dialect text lost its helpful error: `set mug mass=0.3` (missing dot) was
  `ERR PARSE col 9: expected '=' after 'mug'` with caret and example, is now
  `ERR NOT_AVAILABLE expected a mass, got a number` (wrong code, no example, no `try:`).
* Graph worlds through `LangSession`: old unitless forms (`set … pos=(1,2,0)`, `mass=20`) are
  now refused with a correct `try:`; `set … pos=` now carries what rests on the thing
  (documented). The graph session's own entry is untouched.

**Verdict: HOLDS** for every existing SPEC form; one error reply regressed.

## 10. Honesty audit

* No `#[ignore]`, no removed test, no loosened assertion in the history of `tests/lang_*`
  (`git log -p c4925b7..d5edfd8` shows only reformatting of asserts).
* **Gates made easier**: (a) `lang_errors.rs` asserts ≥ 90 % per class over six classes and
  excludes missing values, not the brief's overall ≥ 90 % (disclosed in the doc and the test
  comment); (b) the "common set" of ≤ 12-token statements is the builder's own choice and
  classifies a single-object `make … : box 40cm x 30cm x 20cm` (17 tokens) as "bulk"; (c) the
  ≤ 60 / ≤ 40 / budget limits are enforced in *estimated* tokens (conservative vs o200k for
  budgets; ≤ 60 holds in o200k: max 55).
* No special-casing of benchmark inputs found in `src/lang` (no world, room or path names
  besides a `kitchen` example string in `keys.rs`).
* Edit-suite reference solutions for `move` and `replace` use the thing's current position,
  which the brief does not give (see §6).
* Every number in the doc that I re-ran reproduced (card, GBNF, corpus 85.7 %, T32, latency
  shape, edit-suite edit suite 200/200 and its medians). The doc's EBNF (`on` after any source) does not match the
  parser; the doc says pattern sources "become member 1" — the source keeps its name and new
  members are numbered 1..N−1.
* The doc's own limits section is accurate on what it covers (real agents not run, lazy
  materialisation absent, latency gate, corpus gate).

## Defects (failing tests in `tests/lang_verify_defects.rs` unless noted)

| # | defect | severity |
|---|---|---|
| D1 | `count=` on the floor of a lang-made room: "only 0 fit; use count<=0" (row placed at the slab's underside) | high (card feature broken in lang-made worlds) |
| D2 | hidden `lib/<part>` nodes make card short names ambiguous; AMBIGUOUS has no `try:` | high |
| D3 | `try:` proposes library parts (`drop lib/table`, `set lib/table …`) | high (destructive) |
| D4 | `drop lib/<part>` with live uses accepted, "no findings", uses dangle | high |
| D5 | `rule` changes name no appeared/cleared finding; "0 nodes" | medium |
| D6 | refused patch with `rule` changes finding tallies (incremental vs full derivation) | medium |
| D7 | after `set kitchen name=…`, `make kitchen/mug; put kitchen/mug …` fails; `try:` moves an unrelated rug | medium |
| D8 | `put <room> on <thing>` accepted | medium |
| D9 | misspelt materials containing a known one stored silently | medium |
| D10 | unit fixes that change meaning (`90mc`→`90m`, `yaw=1.57`→`deg`, `hour=18`→`18s`) | medium |
| D11 | `@rN` with N > current revision accepted | low |
| D12 | `pos`/`height=1e308` → inf, negative mass, negative reach, names with `/` accepted | medium |
| D13 | names that do not exist "repaired" to a different numbered object | high (destructive with `drop`) |
| D14 | default masses of solid boxes (fridge 6.9 t, desk 551 kg) not said in the defaults line | low (engine-wide mass model) |
| D15 | `scale=1e308` → out-of-memory abort (`lang_verify_oom.rs`) | high (process crash) |
| D16 | consequence diff misses non-local findings (peer ASYMMETRY) | medium |
| D17 | small budgets drop all FAIL lines and the "more" marker, reply says "no other findings" | high |
| D18 | unbounded `pattern … grid`: 1000 × 1000 does not return (`lang_verify_bounds.rs`) | medium |
| D19 | `height` is a size in `set` and the bottom's elevation in `where`: `drop things in apt_1/living where height<10cm` removes every floor-standing thing, walls included | high (destructive) |

## Recommendation

**Merge with conditions** — conditions to meet before the language is put in front of agents
(it is not wired to any server or MCP tool today, so merging the code exposes nobody yet):

1. **Errors must not be confidently wrong** (claim 3): no `try:` that names a library part
   (D3) or a different numbered/one-of-several object (D13); unit repairs only where the
   meaning is unambiguous (D10); re-measure on an independent corpus (this one: 67.5 %, 5.2 %
   confident wrong) — the gate stays ≥ 90 %.
2. **Library parts**: card short names must work in lang-made worlds (D2) and `drop` of a part
   with live uses must be refused (D4).
3. **Consequence completeness**: `rule` replies name what appeared/cleared (D5); a budgeted
   reply never says "no other findings" when FAILs were cut (D17); non-local findings (D16)
   reach the reply.
4. **Bounds**: refuse non-finite or absurd values and unbounded counts before applying (D12,
   D15 crash, D18 hang).
5. **Card promises**: `count=` on a lang room's floor (D1); one meaning for `height` (D19);
   the GBNF accepts `like <path>` and comments; the doc's EBNF matches the parser.
6. **Doc corrections**: tokens/object is programme-specific (13.9 on an independent world);
   edit-suite margin vs a tight Blender arm is ~1.2× per task; the JSON-Patch arm reads the whole
   file; the move/replace references assume an unread position.

Holding as claimed: card size and token counts, round-trip identity (0 / 5,000 on an independent
generator), hash/journal atomicity (299/300; replay 40/40), byte-identical old SPEC replies,
T32 byte-identity of untouched objects (reproduced on a second world), the latency gate miss and
its cause.

---

# Round 2 (`claude/world-lang` @ 8e0fdf5, merged into this branch without rebase)

Machine: same 4-core container (rebooted; load ≤ 1.5 except where noted). Tokenizer:
tiktoken `o200k_base`. All material below is **new**: a new card-only writer, a new error
corpus on new worlds (warehouse 300 seed 5, factory 300 seed 6), new edit tasks on three new
worlds (warehouse 400 seed 71, factory 1,000 seed 72, apartments 3,000 seed 73), and new
probes. Round-1 tests: all pass unedited on 8e0fdf5 (defects 17/17, oom, bounds, roundtrip,
atomic; builder's `lang_*` tests pass) — confirmed. `cargo test --release -p forma-world
--no-fail-fast` on this branch: **418 passed, 15 failed, 46 ignored**; the 15 failures are
exactly the round-2 tests below (12 in `r2_defects`, 1 each in `r2_bounds`, `r2_budget`,
`r2_cold`).

New files: `bench/world/lang/verify/{agent200_r2.txt, make_corpus_r2.py, analyse_r2.py,
r2_tasks.py, r2_bench.py}`, `crates/forma-world/tests/lang_verify_r2_{session,defects,budget,
bounds,bench,cold}.rs`, results in `bench/world/lang/verify/results/r2/`. Failing tests for
what does not hold: **R1–R11, R14** (`lang_verify_r2_defects.rs`), the patch-size hang
(`lang_verify_r2_bounds.rs`), the `move … by` budget leak (`lang_verify_r2_budget.rs`), R13
(`lang_verify_r2_cold.rs`).

## R2.1 Confident-wrong repairs and destructive statements — DOES NOT HOLD

Fresh corpus (`make_corpus_r2.py`, 340 cases, 9 classes: new-syntax slips `pos +=`/`x+=10`/
`carry=false`/`part=fna`, path shapes (`\`, `.`, ` / `, quotes, missing `_`), numbering
(`fan_0`, `fan_02`, `fan-2`, `fan2`, `fans[3]`, out of range), units (`75 cm`, `75CM`, `40KG`,
`90°`, `90 degrees`, `88lbs`), relations (`on top of`, `ontop`, `onto`, `next to`, `atop`,
`besides`, `upon`, `by`), plurals, destructive statements an agent might write, guards
(`@r 1`, `@R1`, stale support), natural phrasing). Builder's claim on my round-1 corpus (243/249,
0 wrong) not re-checked as a claim — that corpus is known to the builder.

| class | n | fixed | accepted | wrong fix | silent other | destructive applied w/o dry run | fix refused | no fix | correct refusal |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| destructive | 40 | 0 | 0 | 0 | 0 | **24** | 0 | 0 | 16 |
| guards | 30 | 0 | 6 | 0 | 0 | 0 | 0 | 12 | 12 |
| natural | 40 | 10 | 0 | 0 | 0 | 0 | 10 | 10 | 10 |
| new_syntax | 40 | 0 | 20 | **5** | 0 | 0 | 0 | 10 | 5 |
| numbering | 40 | 10 | 5 | 0 | 0 | 0 | 0 | 5 | 20 |
| path_shape | 40 | 5 | 10 | 0 | 0 | 0 | 5 | 15 | 5 |
| plural | 30 | 0 | 15 | 0 | **5** | 0 | 0 | 10 | 0 |
| relations | 40 | 25 | 0 | **5** | 0 | 0 | 0 | 10 | 0 |
| units | 40 | 20 | 8 | 0 | 0 | 0 | 0 | 12 | 0 |
| **total** | **340** | **70** | **64** | **10** | **5** | **24** | **15** | **84** | **68** |

* Share fixed or accepted, of the 233 cases with an inferable intent: **134 / 233 = 57.5 %**.
* **Wrong fixes: 10 (must be 0)**: `x+=10` → `try: … x+=10m` (a ten-metre move; ×5) and
  `put a by b` → `try: put a on b` (×5) (R3).
* **Silent other: 5**: `set fan material=steel` in the factory (things are `fan_1…4`) edits
  the library part `lib/fan` with no dry run (R2).
* **Destructive without a dry run: 24 / 40**: an exact path to a container is exempt, so
  `drop zone_1` (338 things), `drop hall_1/line_2` (162), `drop …/machine_4` (26),
  `set zone_1 material=steel` (301 things), `set hall_1/line_1 mass=1kg` (156 things) apply in
  one call. The doc says a set "over containers" needs the dry run (R1). The 16 selector
  drops (`drop boxes`, `drop all`, `drop things in …`, `set all mass=1kg`) did stop at a dry run.
* Misses worth fixing without risk: `75CM`/`40KG` (case), `90 degrees`, `ontop`, `next to`,
  `carry=false`, `"quoted/path"`, `line2/machine3` (missing `_`), `@r 1`/`@R1`, `rotate`/
  `turn` (no `try:` although the intent is one statement). Reply size: first line median 27,
  max 49 o200k.

**Friction (reasonable statements stalled).** In the fresh card-only session (§R2.6), 8 of 180
world statements stopped at a dry run; **6 of the 8 were non-destructive edits of ≤ 20 things**
stalled only because the selection contained the group node a `count=` made (`set chairs in
kitchen color=red` → "set of 1 containers") or library parts (`set all where …`, `set @q5 …`,
`set all where stem=book …`). In the fresh edit benchmark (§R2.5), **38 of 179 tasks needed a
second call** (every remove — `drop things above …` is a selector drop — and bulk edits over
> 20 things); 0 of my 233 intended corpus statements needed one.

## R2.2 Budget honesty — HOLDS for lang statements; the delegated `move … by` leaks

`lang_verify_r2_budget.rs`: 400 random FAIL-making edits (support removed, lifts, moves into
walls/doors, scale, sideways gravity, small reach, bulk `z+=` with confirm, dry runs) at
budgets 1–400; 356 applied replies. **Every lang reply that followed new FAILs named them**
(`+FAIL` or a `findings:` count), "no findings" never appeared with findings present, the
last line was always `findings:`/`holds:`. **All 40 violations come from `move … by (…)`**, the
old graph form that the same `world` tool still accepts: at budgets 1–60 the reply is
`WORLD r1 move sofa … …cut to budget` with no FAIL and no `findings:` line while a FAIL
appeared (19 hidden FAILs; R10).

## R2.3 Semantics — `height`/`elevation`/`on`/carry hold in `world`; next ambiguous words found

Hold: `height` = size in `world` selectors; `elevation` = bottom; `put … on` = direct support;
`set … height=` carries what rests on top (counter 90→40 cm: jars follow, 0 FAIL).

Do not hold:
* **`height` in `ask find` is still the bottom's elevation**, and `ask find` rejects the card's
  `elevation`, `width`, `area` keys: `ask find things in apt_1/living where height>1m` lists
  the 5 books on the wall shelf, the same selector in `world` the 7 tall things (R4).
* **`z`**: `set sofa z=1m` sets the base; `where z=1m` compares the centre (1.4 m): no match (R5).
* **plural vs a `count=` group**: after `make k/jars : jar count=4`, `jars where material=…`
  matches nothing while `drop jars` drops the group by exact path, no dry run (R6).
* **`jars[2]`** (the card's `bolts[7]`) does not reach members of a `count=` group (R7).
* **plurals use the name stem, not the kind**: `lamp_l`, `floor_lamp` made `: lamp` are not
  `lamps` (R8) — the card-only writer hit this twice.
* **`above`** returns nothing where `on` returns the wall shelf (R9).
* **`scale`** does not carry what rests on top (`height` does): `set counter scale=0.5` → 5
  floating jars (R11).

## R2.4 Bounds and robustness — DOES NOT HOLD (one hang)

Own inputs: **ten `pattern … grid 44 x 45` (1,980 each, under the 2,000 cap) in one patch did
not return in 120 s** (3 in one patch: 9.3 s; the cap is per statement, not per patch;
`lang_verify_r2_bounds.rs`). Returned promptly: a 200,000-character name (accepted, 0.33 s),
20,000 statements in one patch (0.31 s; header "1000 things height …" for one table),
`room 1000km x 1000km` (accepted, 2.9 ms), `fasten … with 2000 x M4` (4,027 nodes, 0.46 s),
`gravity=(1e300,0,0)` → RANGE, `scale=1e9` → refused, `width=1e12m` → RANGE, `make each/x :
crate for each things` → NO_ROOM, `**/*/**` globs fine.

## R2.5 Benchmarks re-derived on fresh tasks — the builder's headline does not reproduce

My tasks (`r2_tasks.py`, 184 = 8 classes × 8 × 3 worlds, warehouse `add` impossible; 5
conditional tasks addressed nothing and are dropped for every arm → **179**), my statements
written from the card (`set … pos+=`, `put … on`, `set … height=`, `set … part=`, plural
selectors with `in` and `where elevation>`, `make …; put … on`, `drop x; drop things above
x`), sent by a scripted agent that answers a dry run with `confirm` and an error with its
`try:` once; **every call's text and reply counted**. Blender: my tight scripts (one call). JSON:
grep-reading arm. All graded by the builder's unchanged `truth.py`.

| class | ours tokens (median) | ours calls/task | Blender tight | JSON-grep |
|---|---:|---:|---:|---:|
| add | 129 | 1.00 | 514 | ~2,000 |
| bulk | 87 | 1.46 | 95 | ~2,600 |
| conditional | 92 | 1.16 | 105 | ~1,800 |
| move | 167 | 1.00 | 235 | ~1,650 |
| remove | 145 | **2.00** | 227 | ~1,960 |
| replace | 163 | 1.00 | **50** | ~235 |
| resize | 48 | 1.00 | 54 | ~260 |
| retarget | 166 | 1.00 | 412 | ~1,690 |

(per class and world: `results/r2/r2_bench.md`.)

* Truth: **ours 170 / 179**, Blender 179 / 179, JSON 179 / 179. Ours failed 6 `replace` (R14:
  `part=panel`/`deck`/`housing` refused although `lib/panel` exists; `part=counter` made a new
  `lib/counter_2000x600x900`) and 3 cross-hall `retarget` (NO_ROOM where a free spot exists).
* Both correct (170): median **ours 123 vs Blender 164.5** tokens; median per-task ratio
  Blender/ours **1.44**; totals 19,401 vs 34,354 (1.77×). **Ours costs more than tight Blender on
  31 / 170 tasks** (replace on all sizes; bulk/resize on the smallest world).
* Calls: ours **1.21 per task** (38 tasks need `confirm`), Blender 1, JSON 2.1.
* The card (898 o200k) is a one-time session cost: with it, ours per task is 1,021 in a
  one-task session, 213 over 10 tasks, 141 over 50; tight Blender (≈ 50-token naming brief)
  166–214. **Break-even ≈ 20 tasks per session.**

**Fair headline:** on fresh tasks, ours is ~1.4× cheaper than a competent Blender user per task
at the median and 1.8× in total, with 1.2 calls per task and 95 % first-script success (vs 100 %),
once the 898-token card is paid; it is not cheaper on in-place replacement or small-world bulk
edits, and not cheaper at all in sessions of fewer than ~20 edits. The builder's "91 vs 225,
0/200 tasks costlier" does not reproduce (123 vs 164.5; 31/170).

## R2.6 Card ≤ 900 and first-time apply — HOLDS WITH LIMITS

Card: **898 o200k / 900 cl100k** (≤ 900, with 2 tokens to spare). A fresh writer (a separate
agent given only the card, no tools, 200 lines from an empty world; `agent200_r2.txt`) —
sent in order (`lang_verify_r2_session.rs`):

| measure | value |
|---|---:|
| world statements (excluding `ask` and `confirm`) | 180 |
| parse | 175 (97.2 %) |
| **applied first time** | **127 (70.6 %)** (round 1: 61.4 %, different writer and scenario) |
| stopped at a dry run | 8 (6 non-destructive, see R2.1) |
| `try:` offered / resend applied | 1 / 1 (`wall_w` exists → `wall_w_2`, a duplicate wall) |

Main causes of the 53 not applied: cascades from one refused `role=worktop` (7), `pattern`
on a `count=` group ("not a thing", 6), `size=120x70x90cm` on `set` (5, the card shows the
compact size only on `make`), `put … in <bookcase>` (2), member index on a group (R7),
plurals by stem (R8), dry-run stalls (8).

## R2.7 Cold start — HOLDS (reproduced; one world defect found on the way)

Reproduced: `lang_bench coldstart` → `ask resume` **440 o200k**, same hash as uninterrupted.
On my world (campus offices beside the 9,850-thing apartments, interrupted at office 40):
493 estimated tokens, the last office readable; after three further global edits still
readable (the reply keeps the last 5 short patches); at 98,500 things 495 estimated tokens
(`+46 more top containers`). Not broken. But building lang rooms in a generated world leaves
every wall and door **FAIL UNSUPPORTED** (24 FAIL for 3 offices; the builder's own cold-start
world shows the same: 853 FAIL, UNSUPPORTED 800, in `results/coldstart.json`) (R13).

## Round-2 verdicts

| item | verdict |
|---|---|
| 1 confident-wrong repairs / destructive | **DOES NOT HOLD** (10 wrong fixes, 5 silent library edits, 24 destructive container statements without dry run) |
| 2 budget honesty | **HOLDS** for lang statements; the delegated `move … by` hides FAILs |
| 3 semantics | **HOLDS WITH LIMITS** (`height`/`elevation`/`on`/carry in `world`; `ask` height, `z`, plurals, `above`, `scale` do not) |
| 4 bounds | **DOES NOT HOLD** (per-patch hang) |
| 5 benchmarks | **HOLDS WITH LIMITS**: ours cheaper at the median (1.44× per task) but 31/170 tasks costlier, 1.21 calls, 95 % success, break-even ≈ 20 tasks with the card; the builder's 2.5× / 0-costlier claim does not reproduce |
| 6 card / first-time apply | **HOLDS WITH LIMITS**: 898 ≤ 900; 70.6 % first-time apply |
| 7 cold start | **HOLDS** |

**Recommendation (round 2): merge with conditions** — before agents use it: no `try:` that
changes the meaning (R3), container paths and library parts behind the dry run (R1, R2), a
per-patch size cap (bounds), `ask` selectors with the card's meanings (R4), one meaning for
`z` (R5), plurals/groups/`[k]`/`above` as the card states (R6–R9), `part=` with the world's
parts (R14), lang rooms supported in generated worlds (R13), `move … by` through the lang reply
or refused (R10); and the doc's benchmark headline restated as above.
