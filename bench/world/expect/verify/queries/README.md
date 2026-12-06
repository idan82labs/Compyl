# Verifier: query verbs (claim 1) and reply budgets (claim 8, reply side)

Everything here is the verifier's own: Python (numpy, scipy, tiktoken), no engine code.
The engine is driven through its text surface only:
`FOREIGN_Q="ask ...;ask ..." target/release/examples/expect_bench foreign WORLD /dev/null`
(`fq.py`). Release build of `claude/world-expect` @ 1a8e0c9.

## (a) The builder's tests, reproduced and audited

`cargo test --release -p forma-world --test query_measure --test query_relate --test query_view --test query_sets -- --nocapture`
→ all green; the REF lines print the same numbers as `docs/world/expect.md` §2
(distance 260, set clearance 200, angle 200, thickness 200, mass 200+200, inside 200,
between 240 (237 graded), corridor 220, door 680 swings / 200 scenes, reach 220,
load shares 240, view 200 scenes (1,541/1,543 shares within the stated error)).

| verb (of the 24) | builder's reference | independent? | ≥ 200 cases? |
|---|---|---|---|
| distance, clearance | own triangle-pair exact distance, SAT depth | yes (separate code, same exact-geometry idea) | yes |
| clearance over a motion | T31 lid checker, 13 lids × 5 sessions | own SAT sweep | **no** |
| angle, aligned | constructed tilts/offsets | yes | yes |
| thickness | construction + own rays | yes | yes |
| mass, com, inertia, volume | voxel integration, closed forms | yes | yes |
| size | **none** | – | – |
| touching | **none** | – | – |
| on | **none** (only through load shares) | – | – |
| supported | 40×40 integration of **the same elastic-foundation model** | numerics only, not the physics (by construction) | yes |
| inside, contents | corners vs a hollow *mesh* cabinet | yes, but only that case (no box contact, no groups) | yes |
| between | hull membership, 1 cm band | yes | yes |
| in way of (door, corridor) | SAT at 0.25° / SAT on the corridor box | yes | yes |
| reach | 31×31 shoulder grid | yes | yes |
| uses, depends | **none** | – | – |
| sees, visible, hides | own ray cast at 2×; Blender id buffer on 38 | yes (Blender only 38) | yes (own), no (Blender) |
| compare | **none** | – | – |

Every reference test calls the inner Rust function (`measure::clearance`, `relate::*`,
`view::*`), not the `ask` text a user sends; parsing, name resolution, formatting and budgets
are not graded against a reference. 6 of the 24 verbs (size, touching, on, uses, depends,
compare) have no reference at all.

## (b) Own references on own worlds

`ref_verbs.py 220 results_ref_verbs.json` — 220 generated scenes: a randomly yawed room
(rotated room), L-shaped by its walls (non-convex), tables with things on them at random yaw
(30 % placed diagonally at a table corner), tilted crates, an exactly touching pair (shared
face or shared edge only), a zero-height sheet and a zero-size point, a nested assembly
`rig/frame/arm/seg_*`, a solid vault with a gem inside, a door with obstacles, an actor and a
camera; every 7th scene sits on a 1 km slab. References (`refgeo.py`): distance by bounded
least squares on the box parameters (scipy `lsq_linear` bvls — a different algorithm from
SAT/GJK and from the builder's triangle pairs), intersection with ±1–3 mm margins by linear
programming (HiGHS), exact footprint polygons for "rests on", own ray caster with the Blender
camera model (looks along local −Z, +Y up, sensor 36 mm fitted to the wider axis, pixel
centres, 1920×1080 → 160×90).

Results (`results_ref_verbs.json`, 220 cases per verb, one per scene):

| verb | agree | disagreements, classified |
|---|---:|---|
| distance (things of the room, incl. zero-size, touching, tilted) | 220/220 | – |
| clearance (set) | 208/220 | 7 nearest neighbour of zero size not found; 3 yaw-only pairs with an over-stated gap (same bug as `pair_distance.py`); 2 my generator's overlaps the engine correctly reports (my reference cannot measure depth) → engine wrong 10/220 |
| touching | 220/220 | – |
| on | 183/220 | 37 things reported resting on a table they do not touch (axis-aligned bounds of yawed boxes) |
| reach | 219/220 | 1: margin 1.6 mm smaller than the truth (yawed table; same distance path) |
| size, volume, mass, com (nested `rig/frame/arm`, a 24-gon cylinder) | 220/220 each | (the cylinder volume is the inscribed 24-gon's, 1.1 % under π r² h, and is labelled `exact`) |
| contents (solid vault) | 220/220 | – |
| between | 220/220 | – |
| in way of corridor | 220/220 | (graded at budget=4000; at the default 200 the cut replies carry a correct count and marker) |
| in way of door (4 swings) | 220/220 | – |
| sees | 178/220 | all 42: a zero-thickness sheet lying on the floor top (coplanar) gets 0.1–0.3 % in the engine and 0 in my caster; ambiguous, not counted against the engine. Every other share is within the stated error |
| visible | 220/220 | – |
| top 5 by mass, agg sum mass | 220/220 each | – |

Edge tags (`edge` in the JSON): zero-size subjects (distance 34+15, touching 18, reach 19, size 22, visible 15) all agree; exactly touching pairs (shared face or edge) agree in touching 51/51, distance 43/43, between 112/112, corridor 112/112; clearance from a touching-pair member 31/36 (the 5 are the zero-size class); 1 km slab scenes agree except the classes above.

Targeted classes (each its own script and result file):

| script | class | result |
|---|---|---|
| `pair_distance.py 400` | wall 8×0.1×2.6 m vs a small box: aligned / yawed / tilted | **8 of the ~89 separated yaw-only pairs report a gap larger than the truth by up to 0.90 m, marked `exact`; the printed witness points are right** (aligned and tilted: 0 errors). `repros/yaw_distance_overestimate.*` |
| `on_yaw.py 300` | yawed thing near a yawed table's corner | **49/299 reported "on" the table while not touching it (gaps up to 161 mm)**, 3 of them "stable" with a positive margin; 0 missed. `repros/on_yaw_false_support.*` (41 mm gap, "stable, support margin 60.9 mm") |
| `edge_cases.py` | (1) thing resting on a block | 100/100 `ask inside` say "inside block: 50 % of its points" (face contact counted as containment) — `repros/resting_reads_inside.*` |
| | (2) set clearance whose nearest neighbour has zero size | 0/100 found: zero-size things are invisible to `ask clearance A` (pair `distance` finds them) — `repros/zero_size_clearance.*` |
| | (3) thing listed in room A, standing in room B | 50/50 "within no walled place" (room membership is the hierarchy, not geometry) plus the spurious "inside room_b/floor 50 %" |
| | (4) relations of an object made of parts (desk group) | 0/50 `ask on desk` find the mug on its top ("nothing rests on desk"); 0/50 `ask touching desk` find the floor ("touches nothing") — `repros/group_relations.*` |
| | (5) 1 km slab, small things above it | 100/100 distances within print precision |

## Budgets (claim 8, reply side)

`budget_probe.py budget_probe_results.json T30-world-with-cameras workshop_1000_s22 office_1000_s21`:
36 questions × budgets 24, 32, 48, 64, 100, 200, 400 (252 replies) against the same question
at 4,000. **0 replies over budget** (engine estimator ported to Python: max 0.99 of the budget;
o200k_base: max 0.92). 168 replies were cut; **30 cut silently**: 27 replies were empty (no
line, no count, no marker) at budgets 24–48 when the expand statement itself did not fit, and
3 kept a header but dropped rows with no marker (`top 60 … budget=64` shows 3 of 60;
`touching … budget=64`; `agg … by parent budget=100`). 108 expand statements repeat the
option (`… budget=32 budget=64`; works because the last one wins).

`crates/forma-world/tests/expect_verify_queries.rs` (4 tests, all FAIL on 1a8e0c9, by design):
* `small_budget_reply_is_not_silently_empty` — `ask depends <floor> budget=24`, `ask on <floor> budget=24`: empty replies.
* `cut_tables_say_they_are_cut` — `top 60 site by mass budget=64`: 3 rows of 60, no marker.
* `batched_cut_points_to_the_cut_question` — `ask outliers; attachments; loads; entry budget=160`: the `entry` answer is dropped and the only handle is `...2 more lines -> ask expects budget=1000` (there are no expectations).
* `many_truth_changes_in_one_patch_are_all_reported` — 80 holding expectations, one patch breaks all 80; the patch reply at the default world budget shows **1** FAIL line and `...3 more lines -> ask changed budget=1000` — no count of failing expectations, the handle points at the graph's change list. At budget 4,000 the reply has the `also FAIL e30, …` line the doc describes (so the mechanism exists, but at the default budget it is itself cut). The 80-id `also` line is unbounded (≈ 400 tokens).
