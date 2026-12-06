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
