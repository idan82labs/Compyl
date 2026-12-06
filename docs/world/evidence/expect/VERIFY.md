# Verification of track `expect` (branch `claude/world-expect` @ 1a8e0c9)

Independent red-team reading. Verifier branch: `claude/world-verify-expect` (this file, plus
`bench/world/expect/verify/**` and `crates/forma-world/tests/expect_verify_*.rs`). No engine
code was changed. Build: `CARGO_PROFILE_DEV_DEBUG=0 CARGO_PROFILE_TEST_DEBUG=0
CARGO_PROFILE_RELEASE_DEBUG=0 CARGO_INCREMENTAL=0`, release, one shared 4-core machine.
Tokenizer: tiktoken `o200k_base` (offline after a one-time encoding download; no project data
sent anywhere). The engine's own estimator (`graph::tokens::estimate`) is quoted where the
builder used it; on every reply compared it was ≥ o200k (e.g. foreign 10³ replies: estimate
695–2,012, o200k 629–1,823).

Per claim: (1) reproduce, (2) independent test with the verifier's own material, (3) verdict.

## Summary

| # | claim | verdict |
|---|---|---|
| 1 | 24 query verbs vs brute-force references ≥ 200 cases | **HOLDS WITH LIMITS**: 6 of 24 verbs have no reference; agreement on 13 of 17 independent checks; 5 confirmed defects (distance over-stated for turned boxes, false `on`, zero-size things missed by clearance, resting read as inside, groups) |
| 2 | incremental re-check = full re-check (1,000 edits × 500 expectations, 1.37 units/edit) | **DOES NOT HOLD** in general; holds with limits for path subjects under leaf edits |
| 3 | set queries 52/54, 0 false, 0 decoys, 0 on clean worlds | reproduced exactly on the dev split; **DOES NOT HOLD** on independent worlds (recall 0.36 / precision 0.09 without the dev author's keys; 0.64 / 0.26 with them) |
| 4 | confidence 0.5–0.91 while bins held ≥ 0.97 (not calibrated) | reproduced; on independent worlds the outlier confidence is **not calibrated and over-confident** (≥ 0.9 bin: 0.13–0.28 true) |
| 5 | `propose`: 0.975 held in clean; symmetry 140/185 | reproduced; **HOLDS WITH LIMITS** — the 0.975 is mostly proposals unrelated to any defect; 4.0 % of proposals are false on the world they were made on |
| 6 | T31 resume ≤ 477 tokens, 11/11; T30 30/30, 20/20 | numbers reproduce; **the comparison is not fair** (image arm cannot name things, duplicate and leading questions, 16/30 from names alone, fixes by construction) |
| 7 | local queries flat 10²→10⁵ | **HOLDS WITH LIMITS**: repeated questions only; first questions grow 6–66×; set queries and `propose` are linear (1.5 s / 7.6 s at 10⁵) |
| 8 | no reply over budget; no finding hidden without counts + handle | no reply over budget (252 probed); **DOES NOT HOLD** for hiding: 30 silent cuts, unexpandable pointers, truth changes behind `ask changed` |
| 9 | honesty audit | no test loosened, removed or ignored; thresholds tuned on the dev split (disclosed); rules keyed to the dev author's property keys (not disclosed as such) |

**Recommendation: do not merge as "verified".** Merge with conditions is possible for the
query layer and the expectation store if the conditions in §10 are met; the set-question and
`propose` numbers must not be quoted as general results.

## 1. Query verbs (claim 1)

**Reproduce.** `cargo test --release -p forma-world --test query_measure --test query_relate
--test query_view --test query_sets -- --nocapture` is green and prints the documented numbers.

**Audit of the builder's references** (`tests/query_ref/mod.rs`): own triangle distance, ray
casting, voxel integration — genuinely separate code. But: 6 of the 24 verbs have **no
reference** (size, touching, on, uses, depends, compare); `supported` shares are checked against
the **same elastic-foundation model** (numerics, not physics); clearance over a motion has 65
cases and the Blender view check 38 (< 200); every reference calls the inner Rust function,
never the `ask` text an agent sends (so parsing, selection and formatting are untested).

**Independent test** (`bench/world/expect/verify/queries/`, Python + numpy, engine driven only
by `ask` text through `expect_bench foreign`): 17 checks over 220 generated scenes with turned
and L-shaped rooms, nested groups, exact face/edge contact, zero-size things and a 1 km slab.
Full agreement: distance (aligned and tilted), touching, size, volume, mass, centre of mass,
contents, between, corridor, door swing, visible, top, agg. Disagreements, each with a minimal
repro in `queries/repros/`:

| defect | rate | repro |
|---|---|---|
| distance / clearance between **yaw-turned boxes over-stated** and labelled `exact` (witness points correct: they are 0.713 m apart, the reply says 1.198 m) | 8 of ≈ 89 separated turned pairs, up to +0.90 m | `yaw_distance_overestimate` |
| `on` / `supported`: a thing near a table corner "rests on" a table it does not touch (gap up to 161 mm; one reported "stable, support margin 60.9 mm" at 41 mm gap) | 37/220 scenes; 49/299 corner cases | `on_yaw_false_support` |
| `ask clearance A` never finds a zero-size neighbour (`distance` does) | 0/100 | `zero_size_clearance` |
| a thing resting on a block is reported "inside block: 50 % of its points" | 100/100 | `resting_reads_inside` |
| `on desk` / `touching desk` on an object made of parts: "nothing" | 0/50 | `group_relations` |

`sees` disagreed on 42/220, all one ambiguous case (a zero-thickness sheet flat on the floor);
not counted against the engine. The verifier's own 20 spatial questions (§6) were answered
19/20.

**Verdict: HOLDS WITH LIMITS.** Most families agree with independent geometry, but "every verb
against a reference on ≥ 200 cases" is not true (6 verbs none, two families < 200, references
bypass the text surface), and distance between turned boxes — the most basic query — is wrong
in ≈ 9 % of separated turned pairs while marked exact.

## 2. Incremental re-check (claim 2)

**Reproduce.** `cargo test --release -p forma-world --test expect_incremental -- --nocapture`
passes: 500 expectations (738 units), 1,000 edits, mean 1.37 units re-evaluated per edit (max
8), 388 edits re-checked nothing, 192 truth changes all reported
(`bench/world/expect/verify/incremental/results/builder_gate.txt`).

What the gate actually tests: its "from scratch" is `Expectations::full`, which calls the same
`eval::expand` / `eval_unit` on the same frozen claim state. It checks the **dependency index**
(what is re-run), not the evaluator. Its edits are leaf edits only (move, material, scale, mass,
drop, copy, rename of a dynamic thing). The claim enum has 22 variants; "23 forms" counts
statement spellings. There is no undo verb, no re-parent verb and no statement that changes a
world rule, so those edits cannot be exercised (re-parenting was done as copy + drop).

**Independent test** (`crates/forma-world/tests/expect_verify_incremental.rs`): 30 claim
templates × 8 apartments = 240 expectations (432 units); 400 random edits of 18 kinds (moves,
drops, copies, renames of things / rooms / apartments, re-parenting, role, material, mass,
scale, camera, actor, static structure, library parts, whole-room move/drop); after every edit
each expectation is compared with `full` **and** with a fresh session in which every claim is
re-stated from its text.

| result | count |
|---|---:|
| edits applied | 359 of 400 |
| stale onsets vs `full` (the engine's own from-scratch) | 62 |
| stale onsets vs a fresh session | 58 |
| … caused by renaming a room / an apartment / a material change on a selector | 25 / 34 / 3 |
| truth changes missing from the patch reply (multi-statement calls) | 5 |
| replies over budget (estimator) | 1 (301 > 300) |

No staleness for moves, drops, copies, re-parenting, role, camera, actor, structure, library
parts. Failing tests (minimal): `verify_stale_selector_after_material_change` (selector stays
`unknown`, from scratch FAIL; reply silent; `ask expects failing` omits it),
`verify_stale_selector_after_role_change` (set mass 7,098 kg vs 174 kg),
`verify_stale_after_ancestor_rename`, `verify_stale_glob_after_room_rename_and_back`,
`verify_truth_change_hidden_in_multi_statement_reply` (the cut line points to `ask changed`,
which does not list expectations), `verify_incremental_random_edits_all_kinds`. Whether a
path claim should follow a rename is a design choice; the defect is that the incremental state
and the engine's own `full` disagree.

**Cost vs world size** (fixed 433 units; 10²–10⁵ things; `verify_recheck_cost_vs_size`):
local move 5 units, 0.64–0.80 ms flat; moving a floor slab 152 units (3–4 ms); a library part
104 units (5–10 ms; call total 2 → 301 ms, graph cost); far copy/drop and renaming a top
container re-check 0 units but cost 0.2 → 11 ms (linear) — and the rename result is stale.

**Verdict: DOES NOT HOLD** in general (stale results after container renames and attribute
edits that change selector membership; truth changes hidden behind a handle that does not show
them). HOLDS WITH LIMITS for path subjects under leaf edits (the builder's gate).

## 3. Set queries (claim 3)

**Reproduce.** `bench/world/expect/foreign/run.sh bench/world/foreign_dev
target/release/examples/expect_bench OUT` reproduces `results.txt` line for line
(`verify/sets/results/foreign_dev_repro.txt`): 52 of the 54 planted defects of the 16 kinds it
detects at all (52/77 over all 22 kinds), 66 claims = 52 TP + 14 kind mismatches, 0 FP, 0 on
decoys, 0 on the 4 clean worlds; reply tokens per 10³ world 695–2,012 (estimator) = 629–1,823
o200k. `expect_bench own 1000` also reproduces (51/52). Note: "16 kinds covered" is defined
after the fact as the kinds it finds; the own-world planter is the builder's own.

**Independent test** (`bench/world/expect/verify/sets/`, README there). My generator: clinic,
school, warehouse, flat; 10², 10³, 10⁴ things; 2 defective seeds + 1 fully clean; Blender-like
names (`Chair.004`, `Door.001`, `.L/.R`), own hierarchy, a wing turned 25° every third wing,
almost no properties. 13 kinds × 3 magnitudes, **381 planted defects**; 6 decoy classes
(3 unambiguous, 3 contestable). Each world also exists as `annotated`: identical geometry and
defects plus the dev author's keys and spellings (`room_type`, `capacity_kg`,
`category: structure`, `door_N`, `_l/_r`). The builder's reference (4 questions, budgets
4000/1000/1000/1000, claims at conf ≥ 0.6, its load-suppression rule) is applied to every
reply line.

| | bare (my conventions) | annotated (dev author's keys) |
|---|---:|---:|
| recall | **139/381 = 0.36** | **244/381 = 0.64** |
| claims | 1,590 | 963 |
| TP / wrong kind / on decoys / false | 139 / 27 / 443 / 981 | 250 / 29 / 517 / 167 |
| precision (TP / claims) | **0.087** | **0.260** |
| precision without the 3 contestable decoy classes | 0.121 | 0.557 |
| claims on the 12 fully clean worlds (false + decoy) | 337 + 157 | 57 + 181 |
| recall 10² / 10³ / 10⁴ | 0.56 / 0.52 / 0.19 | 0.78 / 0.83 / 0.47 |
| precision 10² / 10³ / 10⁴ | 0.31 / 0.08 / 0.05 | 0.65 / 0.33 / 0.16 |
| recall blatant / clear / marginal | 0.39 / 0.39 / 0.31 | 0.67 / 0.65 / 0.60 |
| reply tokens o200k (median 10² / 10³ / 10⁴) | 856 / 2,796 / 3,917 | 755 / 1,786 / 4,024 |
| ask time max 10² / 10³ / 10⁴ (+ open) | 9 / 25 / 506 ms (+290) | 18 / 46 / 697 ms (+344) |

Recall per kind (bare → annotated): wrong size 20→24/32, mass 24→26/32, upside down 20→24/32,
on side 20→24/32, facing away 9→6/32, out of reach 20→23/32, row gap 7→7/32, left room
**0→24/32**, wrong room type **0→10/31**, duplicate 19→22/32, overloaded **0→16/16**, too big
for the door **0→30/30**, broken mirror pair **0→8/16**.

Why (each traced to a reply line and the rule in `query/sets.rs`):
* **Property keys of the dev author** decide five kinds outright: rooms exist only through
  `room_type` (left room, wrong room type, `entry`; on bare worlds `entry` says "10,107 in rooms
  without doors"), loads only through `capacity_kg` / `max_top_load_kg`, structure is excluded
  from outliers only through `category: structure` (bare: **966 false claims on walls** — size
  and mass "outliers" with conf 0.97 that fill the 4,000-token reply), attachments through
  `fixed_to / hangs_from / mounted_on / connects`, reach exceptions through a `reach_m` child.
  These keys first appear in the repository with the dev split (commit a3d3738) and nowhere in
  an engine schema.
* **Names**: mirror pairs only as `_l/_r/_left/_right` (Blender `.L/.R` → 0/16); doors only when
  the name starts with lowercase `door` (`Door.001` → no door); peers are digit-stripped names
  joined with the parent's name (a renamed parent splits a peer group).
* **Rotated buildings**: `mirror` assumes a mirror plane normal to world x or y — every correct
  pair in a 25°-turned wing is claimed (150 false claims, annotated).
* **Peer logic**: parts are grouped across objects, so with two chairs one knocked over, the
  upright chair is claimed "tilted 0° (8 peers at 45°)"; a classroom of chairs put up on
  desks makes the upright chairs of other classrooms "tilted".
* **Rows** are found only among single-part things directly under one parent: rows of beds,
  desks or chairs (multi-part objects) are invisible; a 2-member gap (3 pitches) is outside
  the 1.6–2.6 window (row gap 7/32, all magnitudes).
* **Duplicates** need bounds equal after rounding to 1 mm: an offset of 0.4 mm can round apart,
  4 mm always does (0/4 marginal; a duplicate named `Chair.004.001` is not grouped either).
* **Budget at 10⁴**: the outliers reply is clamped to 4,000 tokens; the cut line says how many
  lines are hidden (e.g. "...337 more lines") but its pointer (`ask outliers budget=8000`)
  returns the same lines (the clamp), so recall at 10⁴ falls to 0.19 / 0.47.
* **Decoys**: unambiguous decoys drew 3 claims (cylinder lying in its cradle; pillar in a locker
  row: 0; long bench through a door: 0). Contestable decoys drew the rest: chairs upside down
  on desks after class (220), an empty carton among full ones (190 / 261), a projector on a
  ceiling mount above reach (30).

Failing tests (`crates/forma-world/tests/expect_verify_sets.rs`):
`verify_mirror_pairs_in_a_rotated_room_are_not_outliers`,
`verify_upright_chair_not_claimed_when_its_only_peer_is_tilted`,
`verify_walls_without_category_key_are_not_outliers`, `verify_outliers_cut_pointer_expands`.

**Verdict: reproduced on the dev split; DOES NOT HOLD as a general result.** On worlds written
with other conventions the same reference finds 36 % of the defects with 9 % precision; with
the dev author's keys added, 64 % at 26 % precision, and claims on every size of clean world.

## 4. Confidence (claim 4)

Reproduced: `expect_bench propose-eval bench/world/foreign_dev` matches `results.txt` (stated
0.5–0.91, held ≥ 0.97 in every bin). The builder's own statement that it is not calibrated holds.

Outlier confidence on my worlds (every reply line, all confidences; "true" = a planted defect
of the right kind):

| stated conf | bare n / true | annotated n / true | annotated, contestable decoys removed |
|---|---|---|---|
| 0.5–0.6 | — | 3 / 0.00 | 3 / 0.00 |
| 0.6–0.7 | 30 / 0.00 | 161 / 0.05 | 161 / 0.05 |
| 0.7–0.8 | 345 / 0.02 | 15 / 0.87 | 15 / 0.87 |
| 0.8–0.9 | 253 / 0.04 | 30 / 0.53 | 30 / 0.53 |
| 0.9–1.0 | 962 / 0.13 | 757 / 0.28 | 243 / 0.88 |

`propose` confidence on my worlds (visible candidates, held in the clean twin): 0.5 → 0.973,
0.6 → 0.909, 0.7 → 0.998, 0.8 → 0.989 (n = 150 / 11 / 1,394 / 698): under-confident, does
not rank. **Verdict: the outlier `conf` is over-confident and non-monotone off the dev split;
the `propose` `conf` is under-confident; neither is calibrated.**

## 5. `propose` (claim 5)

Reproduced: own 2,239 checked / 0.998 held; foreign 3,033 / 0.975; symmetry 140/185.
What the number measures: a proposal "holds in the clean world" whether or not it has anything
to do with a defect; most do not, so 0.975 says little about learning defects as intent.

On my worlds (`verify/sets/propose_places.py`; `ask propose n=400 budget=4000` on each
defective world; the 2,377 visible candidates (5,596 more hidden by the reply budget) stated on
the same world and on its clean twin):

| class | n | share |
|---|---:|---:|
| holds on both | 2,230 | 0.938 |
| **false on the world it was proposed on** (`<room> symmetric about x`, "2 mirror pairs", FAILs by up to 3.6 m with a repair "move Board.001 by (3.6,0,0)") | 96 | 0.040 |
| **encodes a defect**: holds on the defective world, FAILs on the twin (counts after a removed or duplicated member, "gap Floor to Leg ≥ 16 mm" of a lifted desk) | 16 | 0.007 |
| encodes a defect: its subject exists only in the defective world (a planted duplicate) | 28 | 0.012 |
| true but useless: counts of walls / legs / posts / boards, structure-only claims | 230 | 0.097 |

Of the 189 candidates that touch a planted defect, 44 (23 %) encode the defect. 60 % of all
candidates are `symmetric` claims (rows of identical books, a chair about its own centre).
Failing test: `verify_accepted_proposals_hold_on_the_world_they_came_from` (2 of 129
proposals on the clean fixture fail the moment they are accepted).

**Verdict: HOLDS WITH LIMITS.** The 0.975 is reproduced but is not a measure of intent capture;
4 % of proposals are false when accepted; a quarter of the proposals near a defect learn it.

## 6. T30 / T31 packages (claim 6)

**Reproduce.** `expect_bench package OUT`; `cargo test --release -p forma-world --test
expect_t30 --test expect_t31 -- --nocapture`: T30 30/30 questions, 20/20 fixes; T31 resume
briefs 92–477 tokens (estimator; the last one 411 o200k), 0 of 11 checks broken; negative
control breaks 7 of 11.

**Fairness** (`bench/world/expect/verify/t30t31/`):
* The **image arm cannot answer** as posed: the views carry no labels while the questions name
  things by full path; the whole world is squeezed into 1,024 px; the camera views are square
  while the questions' cameras are 16:9; Q28 asks about a can outside the frame.
* **Duplicates / leading wording:** Q25 = Q29 and Q26 = Q30 (28 distinct questions); the
  no-image brief lists `touching A tol=0.5m`, the exact form of the "within 0.5 m" question.
* **Names alone:** a script using only node paths, no geometry, answers **16/30**; all three
  distance answers equal 0.125 m, so a constant guess lifts it to 19/30.
* **Fixes by construction:** the scripted reference is handed the subject path or the engine's
  own finding code; the agents' briefs carry no path. 20/20 is the floor of the surface, not an
  agent result (the builder says so).
* T31: several threats are undone by the next session's own scripted edits; the negative
  control still breaks 7/11, so the package does discriminate.
* **20 new spatial questions** (occlusion from a camera, behind / under, what fits where, what
  blocks a door or path, between) with own truth: **19/20** answered by the queries, 1 has no
  verb ("what is behind the table from this camera"), 21 calls, 2,197 o200k tokens. Caveat: the
  verifier wrote them after reading the verb list, so most map onto one verb.

**Verdict:** numbers reproduce; T31 is a reasonable package; **T30 is not a fair three-arm
comparison** as packaged (fix: label views or give the image arm a name ↔ pixel key, use the
cameras' aspect, de-duplicate, remove verb-shaped wording, add questions names cannot answer).

## 7. Scaling (claim 7)

**Reproduce.** `expect_bench scale 100000` reproduces the §8 table within ≈ 1.5× (repeated
local queries 0.009–0.025 ms, flat; `verify/incremental/results/bench_scale.txt`).

**Independent** (`crates/forma-world/tests/expect_verify_scale.rs`, `VERIFY_SIZES`): each
local question asked **once** per apartment over 20 apartments (first asks, as an agent asks):

| question (first ask) | 10³ | 10⁵ | growth |
|---|---:|---:|---:|
| distance | 0.012 ms | 0.127 ms | 10× |
| touching (0.5 m) | | | 8× |
| clearance | | | 6× |
| supported | 0.12 ms | 7.8 ms (max 40 ms) | 66× |
| between | | | flat |

Not local: `outliers` 4 ms → 85 ms → **1.5 s** (10³ → 10⁴ → 10⁵), `propose` 6 → 174 ms →
**7.6 s**, `agg` / `top` / `entry` linear (≤ 41 ms at 10⁵), a world-wide selector expectation 74
ms at 10⁵; `brief`, `expects`, `find failing` flat (< 1 ms). On my worlds the four set
questions take up to 0.5–0.7 s at 10⁴ plus 0.3 s to open. Reply tokens (o200k) are flat in
world size for every query (≤ 461) because of budgets — which is the source of §8's cut.

**Verdict: HOLDS WITH LIMITS** — only for repeated local questions.

## 8. Budgets (claim 8)

**Reproduce.** No reply over its budget among the builder's tests.

**Independent** (`queries/budget_probe.py`, 252 replies at budgets 24–400; plus §2, §3):
* Over budget: **0/252** by the estimator and by o200k (one expectation reply 301 > 300 in §2).
* **Silent cuts: 30/252** — 27 replies completely empty at budgets 24–48 (no answer, count or
  marker), 3 keep a header but drop rows unmarked (`top 60 … budget=64` shows 3 of 60).
* **Pointers that do not expand:** `ask outliers` cut lines point to `budget=8000`, clamped to
  4,000 → the same lines and the same pointer; `ask propose` points to `ask expects`; a batched
  `outliers; attachments; loads; entry budget=160` drops `entry` and points to `ask expects`
  (none exist in that session).
* **Patch replies:** 80 expectations failing in one patch → at the default budget 1 FAIL line
  and a pointer to `ask changed`, which does not list expectations; the id list appears only at
  budget 4,000. This contradicts expect.md §4 "no truth change is ever dropped by the budget".
* Failing tests: `crates/forma-world/tests/expect_verify_queries.rs` (4),
  `verify_outliers_cut_pointer_expands`, `verify_truth_change_hidden_in_multi_statement_reply`.

**Verdict:** budgets are respected; **DOES NOT HOLD** for "no finding hidden without counts
and a handle".

## 9. Honesty audit (claim 9)

* Tests: no test was removed, `#[ignore]`d or loosened across the track's 13 commits
  (assertion lines in `git log -p` change only by formatting; tolerances unchanged).
* Thresholds tuned on test worlds: the set-question rules were changed on the dev split
  (disclosed in `docs/world/expect.md` §11; the pre-tuning state was never committed, so the
  "precision 0.01–0.40 at first" cannot be reproduced from history). The coaxial contact rule
  was tuned on the builder's own propose generator (disclosed).
* Name / key special cases: "nothing names a theme, a room type or an author's object names;
  `door` is the one name rule" (expect.md §11) is incomplete — `_l/_r/_left/_right` decide
  mirror pairs, and ten property keys of the dev author (`room_type`, `capacity_kg`,
  `max_top_load_kg`, `fixed_to`, `hangs_from`, `mounted_on`, `connects`, `note`, `reach_m`,
  `category: structure`) decide rooms, loads, attachments, structure and reach. They appear in
  the repository first with the dev split.
* "References independent" (§2 of expect.md): separate code for 18 verbs, none for 6; `supported` checked against its own model; references bypass the `ask` surface (§1).
* Numbers the code does not reproduce: none found — every builder number I re-ran matched
  (foreign split, own worlds, propose-eval, incremental gate, scale table within 1.5×).
* Silent skips: the cut line of `ask outliers` / `ask propose` points to statements that do
  not show the hidden lines (clamp at 4,000; `ask propose` points to `ask expects`); truth
  changes cut in multi-statement replies point to `ask changed`, which omits expectations.
* "No mirror decoy / near-miss is proposed", "0 on decoys": true on the builder's and the dev
  author's decoys; on mine, contestable decoys draw 443–517 claims.

## 10. Recommendation

**Do not merge as verified.** Merge with conditions would require:
1. Fix the stale incremental results (renames of containers, selector membership changed by
   attribute edits) and make the builder's gate compare against a re-stated fresh session
   with container renames, re-parenting and attribute edits in the edit mix.
2. Make every cut line's statement actually expand (no clamp below what it points to;
   `propose` → a candidates view; multi-statement truth changes → `ask expects`).
3. `propose` must not emit candidates that fail when accepted (2 failing tests).
4. Re-state the set-question results as dev-split-only; document the property keys and name
   conventions as an input schema (or infer rooms / structure / doors / mirror pairs from
   geometry); handle rotated rooms; run the held-out split before quoting any recall.
5. Do not publish the outlier / propose confidences as probabilities.
6. Fix distance/clearance for turned boxes (marked `exact` while wrong), false `on` near corners, zero-size clearance, resting-as-inside and group relations; add references for size, touching, on, uses, depends, compare through the `ask` text; make T30 fair (§6).

## Commands

```bash
export CARGO_PROFILE_DEV_DEBUG=0 CARGO_PROFILE_TEST_DEBUG=0 CARGO_PROFILE_RELEASE_DEBUG=0 CARGO_INCREMENTAL=0
cargo build --release -p forma-world --example expect_bench
bench/world/expect/foreign/run.sh bench/world/foreign_dev target/release/examples/expect_bench OUT   # claim 3 reproduce
target/release/examples/expect_bench own 1000; target/release/examples/expect_bench propose-eval bench/world/foreign_dev
bench/world/expect/verify/incremental/run.sh OUT                                                      # claims 2, 7
cargo test --release -p forma-world --test expect_verify_sets --test expect_verify_incremental       # failing tests (expected)
cd bench/world/expect/verify/sets && python3 gen_places.py OUT && ...                                 # claims 3-5, see README
cargo test --release -p forma-world --test expect_verify_queries                                      # budget/cut failing tests
cd bench/world/expect/verify/queries && cat README.md   # Python references (ref_verbs.py, pair_distance.py, on_yaw.py, edge_cases.py, budget_probe.py)
cd bench/world/expect/verify/t30t31 && cat README.md    # names_only.py, own_questions.py
```
