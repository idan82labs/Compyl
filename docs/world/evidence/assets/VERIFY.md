# Independent verification: assets track

Branch audited: `claude/world-assets` at `c60f22f`. Verifier branch: `claude/world-verify-assets`.
Everything below was run on a fresh 4-core machine (no GPU) from the pinned list; the asset
cache (2.78 GB) stayed outside the repository. Verifier material: `bench/world/assets/verify/`
(scripts), `crates/forma-world/tests/assets_verify_{volume,place}.rs` (failing tests that
demonstrate defects), `docs/world/evidence/assets/verify/` (raw outputs and pictures).

Tools that are *not* the engine: trimesh 4 (loading, ray casts, proximity), python-fcl (BVH
triangle collision), MuJoCo 3 (drops), Blender 5.3 as a module (renders; the builder's referee),
shapely/scipy. Environment: `S=<scratch>`, `FORMA_ASSET_CACHE=$S/cache`,
`FORMA_ASSET_LIB=$S/cache/library`, venv with `bpy trimesh mujoco python-fcl shapely tiktoken`.

## Summary

| # | Claim | Reproduced | Independent result | Verdict |
|---|---|---|---|---|
| 1 | Fetch/lock 615 + 32 + 66, sha256, resumable | yes: 713 entries, 2,781,780,952 B, `verify` 0 bad | 68 files re-downloaded by own code: 68/68 match; licences match the source; resume OK; no third-party payload committed | **HOLDS** |
| 2 | Ingest 615/615; frame; 20 wrong_scale; 16 source-dim disagreements | yes, byte-identical table (0 of 615 rows differ) | dims of all 615 match an own loader ≤ 1 mm; **17 of 20 `wrong_scale` are false**, 1 of 20 names the right factor; ≥ 4 truly mis-scaled assets in a 154-asset reference sample verdicted `ok` (+2 more seen on the asset sheet); "published dimensions agree" is by construction | **HOLDS WITH LIMITS** (ingest, frame) / **DOES NOT HOLD** (scale verdict as a detector) |
| 3 | Mass vs ABO: median 1.27, 71 % within ×2 (held out) | yes, exactly | the first commit's priors on the same items gave 1.99 / 48 %; the weights were in the lock from that commit; hold-out not demonstrable | **HOLDS WITH LIMITS** (number reproduces; not a clean hold-out) |
| 4 | Volume exact / voxel / convex with bounds | closed: exact | closed and self-intersecting: bracketed; **open scans: bound misses the object's volume by 68–77 %** | **HOLDS WITH LIMITS** (closed) / **DOES NOT HOLD** (open scans, 174 assets) |
| 5 | Resting poses; Blender 26/30 | yes, 26/30 | MuJoCo, 40 assets × 40 drops: default stability agrees 31/40; 8 engine "unstable" defaults stand in MuJoCo (7 with static margin 21–112 mm) | **HOLDS WITH LIMITS** |
| 6 | Surfaces, containers, grasp | – | 98 surfaces on 40 assets: 5 missing (2 armchair seats, 3 bottom cubbies), 1 spurious, 1 wrong; capacity −2…−4 % on analytic shapes (bound misses 2 of 4); 2 spurious "handle" loops on side tables | **HOLDS WITH LIMITS** |
| 7 | Search: 0/60 over 120 tokens | yes (max 116 o200k) | 60 new queries max 116; builder's sheet P@1 0.92 / P@5 0.67; new queries P@1 0.72 / P@5 0.51; 0 hard-filter violations in 107 checks; negations and functional asks fail | **HOLDS** (budget, filters) / relevance measured |
| 8 | Placement: 0 pen > 1 mm, 0 unsupported; drift and wall gates not met | yes (507 items on the v7 library: 0 / 0; drift > 5 mm 103, max 116 mm; wall 27/219 > 5 mm; refusals 9/10) | own geometry: 2 pairs at 1.27–1.28 mm; **3 items float 41 mm** ("inside" a pan, supported by a spurious rim-height surface); **`facing` off by > 30° in 6/30 bench and 5/7 dry-run items; 8/28 rows split** (0.73–0.88 m gaps); `centred` > 5 cm in 6/31; 22/22 own impossible asks refused | **HOLDS WITH LIMITS** (penetration, refusals) / **DOES NOT HOLD** ("0 unsupported", relations `facing`, `row`) |
| 9 | Referee 8/8 controls; trial package | yes, 8/8 | my 8 defective rooms: 6/8 detected; referee checks no relations and reuses the engine's size priors | **HOLDS WITH LIMITS** |
| 10 | Pictures; front unverified | – | asset sheet shows 3 mis-scaled objects labelled without warning; front wrong on 3 of 44 assets with a definable front (7 %) | **HOLDS WITH LIMITS** |
| 11 | Honesty | – | gates reported as not met are reported honestly; no name-keyed special cases; findings in §11 | see §11 |

Recommendation at the end.

---

## 1. Fetch and lock — HOLDS

1. **Reproduce.** `fetch.py fetch` (plus two extra worker processes on disjoint slices; their
   collisions on shared `.part` files made 14 entries fail, and a second `fetch.py fetch`
   repaired all of them — resumability exercised for real). Result: 713 entries,
   `bytes_total` 2,781,780,952 (doc: 2.78 GB), `fetch.py verify`: **0 bad files**.
2. **Independent** (`verify/verify_fetch.py` → `verify/fetch.json`): 68 files sampled with a
   seed across the six groups (22 Poly Haven models, 16 GSO, 16 ABO, 6 HDRIs, 4 + 4 material
   sets), downloaded again with my own HTTP code to a fresh directory: **68/68** match the lock
   and the cache copy. Licences read from the sources: all 95 GSO models report "Creative Commons
   Attribution 4.0 International" on Fuel; the ABO bucket's only licence file is
   `LICENSE-CC-BY-4.0.txt`; Poly Haven's licence page says CC0 — all as the lock and doc state.
   Resume: a cached HDRI truncated to a third and resumed through `fetch.download` (HTTP Range):
   hash correct. Version control: the track adds 5 JPEG renders and no model, texture, HDRI or
   archive (the only tracked `.glb` files are the kernel's own pre-existing samples).
3. **Verdict: HOLDS.** Note: GSO entries pin only the zip; extracted files are not hashed
   (they inherit the zip's hash). The committed renders contain CC BY (GSO, ABO) content and carry
   no attribution line.

## 2. Ingest, frame, scale verdicts

1. **Reproduce.** `world assets ingest threads=4`: 615/615 ok, 0 failed, **158 s** (doc 221 s);
   `ingest_report.py` reproduces `ingest_summary.json` exactly and **0 of 615 rows** of
   `ingest_table.csv` differ (time columns excluded): deterministic.
2. **Independent.**
   * **Frame/dims** (`verify/verify_dims.py` → `verify/dims.json`): all 615 loaded with trimesh,
     my own Y-up→Z-up conversion and base-centring: **615/615 within 1 mm** of `dims.aabb`.
   * **"Published dimensions agree within 1 mm" (468/520) is by construction**: for ABO the
     compared figure is `3dmodels.csv` extents, and for Poly Haven the API `dimensions` — both are
     computed from the same model file. It detects a stale metadata field (the 16 cases), not a
     wrong model. E.g. `abo_b01lyeg73k` ("Chest of 6 Drawers, 40 x 160 x 76.5 cm") is a
     **4.68 × 2.25 × 1.86 m sofa** in the GLB; "source dims" agree with it to 0.0 mm.
   * **Scale against real sizes** (`verify/verify_scale.py` + `verify/real_sizes.json`, references
     fixed before looking at the ingested sizes): 154 assets — all 103 ABO against the seller's
     listing dimensions (largest extent only; listing "height" is often a thickness or cord drop)
     and 51 Poly Haven/GSO against cited standards or sizes printed in product names (NFL/MLB/IFAB
     rules, ANSI C78.20, Codex fruit sizes, Stanley No. 4, NATO jerrycan, …). Truly mis-scaled
     (> ×1.5 off): **abo_b01lyeg73k (×2.9, wrong model), ph_classic_laptop (0.65 m wide, ×2.2),
     ph_american_football (0.45 m long, ×1.6), ph_rubber_duck_toy (0.30 m, ×3.3)** — all verdict
     `ok`. 7 other flags in the sample are not counted: reference problems (three pendant lights
     whose listing includes the cord, a Jenga *box* not a block, a pair of footballs, a 1.55 m
     barrier segment) and a 20 cm croissant (×1.54, plausible). Renders on a 10 cm checker (`verify/scale_sheet.jpg`) also show
     **ph_chinese_commode 4.49 × 1.17 × 2.02 m** and **ph_othonna_cerarioides** (a small succulent,
     here 2 m tall, 1,472 kg) — outside the pre-registered sample, both on the builder's own
     asset sheet with no warning.
   * **The 20 `wrong_scale` verdicts**, each rendered on the checker: 3 are real unit errors
     (`ph_steel_frame_shelves_01` 21.4 m tall, `ph_fir_sapling_medium` and
     `ph_pine_sapling_medium` 9–12 m "saplings"), and only `ph_fir_sapling_medium` gets a plausible
     factor (0.1; the shelves are told "authored in inches", the pine "inches"). **17 are false**:
     sets of real-size objects (tea set, bananas, candleholders, compost bags, rubber boots,
     notepads, postcards, sconces, air ducts, chain-link fence, two shutter windows), category
     errors (`ph_gate_latch_01` as fence, `ph_security_light` as street light,
     `abo_b0714qgrsl` an armchair filed by ABO as ottoman, the chalkboard as stationery) and
     genuinely large objects (a 6.8 m sea marker, a 12.5 m overhead crane). The doc's defence
     ("correct as not one object of this size") does not fit a verdict that names a unit error
     ("authored in feet"). Failing test: `a_correctly_sized_set_is_not_reported_as_authored_in_feet`.
   * **Cited priors.** Neufert, Panero & Zelnik and ANSI/BIFMA X5.1/X5.5/X5.9 are real works,
     but they are cited for 14 of the 63 categories; **49 are "RET", the author's own estimate**.
     The ranges (e.g. chair height 0.70–1.25 m, plant 0.05–5 m, electronics 0.05–1.6 m) are wide
     by design, so ×1.5–×3 errors pass (the laptop, the duck, the commode); and the ±50 %
     "borderline" band means nothing below ×1.5 outside the range can ever be flagged.
3. **Verdict.** Ingest and frame: **HOLDS** (615/615, deterministic, dims exact).
   Scale verdict as a detector: **DOES NOT HOLD** — precision 3/20 (15 %), cause named right
   1/20; recall in the reference sample 0/4 (+2 more misses seen in pictures). It is honest in
   that it never rescales, but an agent cannot trust `scale ok`.

## 3. Mass — HOLDS WITH LIMITS (not a demonstrable hold-out)

1. **Reproduce** (`verify/verify_mass.py` → `verify/mass.json`): n = 91, median ratio **1.266**,
   within ×1.5 **0.462**, within ×2 **0.714** — exactly the doc.
2. **Independent.**
   * Hold-out: `listing_mass_kg` is in the lock from the first commit (`37ebf6c`, 103 entries).
     The mass model was then rewritten 25 minutes later (`c915fbc`: effective density × volume →
     shell cap `ρ·min(V, A/2·t)` with new densities). On the same 91 items the first commit's
     priors give median **1.99**, within ×2 **0.48**; the current ones 1.27 / 0.71. Whether the
     weights were looked at cannot be proven from the history, but the hold-out was not enforced
     (the weights sat in the input of every ingest) and the change moved straight towards them.
   * Split-half (20 seeds; per-category correction fitted on half, applied to the other half):
     the fitted priors reach within ×2 0.763 vs the engine's 0.724, median |log2| 0.43 vs 0.62 —
     the current priors are close to what fitting on this data would give.
   * Per category (n ≥ 5): chair 1.89 (0/8 within ×1.5), sofa 2.10 (3/8 within ×2), cabinet 1.60,
     desk 1.06, dining_table 0.74 (7/7 within ×1.5), lamp 0.82, shelving 1.21, stool 0.98.
     Systematic: upholstery over-weighted ×2, small lights/planters under-weighted ×0.2–0.4.
   * Worst 20: two are listing errors (a cabinet listed at 0.45 kg; a 2.5 m sectional), the rest
     are model-driven: beds ×2.9–×6.4 (solid-block mattress), sofas ×2.1–×4.3, a drafting stool
     ×0.11, stoneware candle holders ×0.16–×0.30.
3. **Verdict: HOLDS WITH LIMITS** — the number is real and reproducible; "held out" should read
   "available during development"; the next mass check needs weights the priors never saw
   (e.g. GSO/YCB published weights).

## 4. Volume and bounds

1. **Reproduce**: 178 exact / 263 voxel / 174 convex-parts — matches.
2. **Independent** (`verify/analytic.py` → `verify/analytic.json`: meshes built with trimesh +
   manifold booleans, ingested through the engine CLI with their own lock):

   | Mesh | How | Engine (L) | Truth (L) | Bracketed |
   |---|---|---|---|---|
   | box, icosphere, torus (closed) | exact | 6.0, 4.1797, 1.7702 | same | yes ×3 |
   | two overlapping boxes, one mesh | voxel | 12.09 ± 0.64 | 12.0 (union) | yes |
   | sealed hollow box (nested shells) | exact | 5.048 | 5.048 | yes |
   | thick cup, hemispherical bowl, tray | exact | exact | exact | yes ×3 |
   | **sphere scan missing its underside** | convex parts | **1.35 ± 1.21** | 4.18 | **no (−68 %)** |
   | **cylinder scan without caps** | convex parts | **0.36 ± 0.30** | 1.57 | **no (−77 %)** |

   The convex-parts bound runs from the proxy *down* to the shell-only volume, so it never
   contains the volume of the object the scan stands for (here the convex hull itself would be
   exact). Failing test: `open_scan_volume_bound_brackets_the_scanned_object` (1.343 ± 1.202 L
   vs 4.172 L).
3. **Verdict: HOLDS WITH LIMITS** for closed and self-intersecting meshes (exact / bracketed);
   **DOES NOT HOLD** for open scans — 174 assets carry a volume (and, where no wall cap applies,
   a mass and inertia) that can be several times too small with a bound that says otherwise.

## 5. Resting poses — HOLDS WITH LIMITS

1. **Reproduce** (`spotcheck.py`): 30/30 dims ≤ 1 mm (max 0.005 mm), **26/30** pose agreement,
   same four disagreements — exactly the doc.
2. **Independent** (`verify/rest_mujoco.py`, `verify/static_margin.py` → `verify/rest_*.json`):
   40 assets, one per category (seed 5, scale `ok`, < 400 k triangles); own loader, own COM
   (exact or voxel fill), convex hull, MuJoCo 3 (dt 1 ms, friction 0.5), 40 drops from uniform
   random orientations, plus the default pose released 1° off upright (as the engine confirms it).
   * Default pose stable: agreement **31/40**. In 8 of 9 disagreements the engine says unstable
     and MuJoCo holds the pose at ≤ 0.06°; my static analysis gives 7 of them a margin of
     **21–112 mm** (pendant lamp 85 mm, potted plant 112 mm, thermos 45 mm, candlestick 49 mm) and
     the picture frame 4 mm — engine false negatives, the same direction as all 4 Blender disagreements (solver creep, §9.2 of the
     doc). The 9th: an onion the engine calls stable, MuJoCo rolls 5°.
   * Stable sets: identical on 21/40; probabilities differ by a median total variation of
     **0.23** (the engine estimates them from 12 drops: ±0.14 sampling error per pose). 13 assets
     land ≥ 5 % of drops > 15° from any listed pose; 8 of them are round (football, onion, bucket,
     pot) where a rolling continuum is expected. Engine poses with ≥ 10 % share never reached in
     40 MuJoCo drops: 2.
3. **Verdict: HOLDS WITH LIMITS** — the pose *set* is mostly right; "default is stable" is
   under-reported (`default_stable` 439/615 is too low; ~20 % of defaults called unstable stand),
   and drop shares are too coarse to quote as probabilities.

## 6. Support surfaces, containers, grasp — HOLDS WITH LIMITS

1. No builder number to reproduce beyond the synthetic tests (green).
2. **Independent** (`verify/surfaces_check.py`, `verify/surfaces_plot.py` →
   `verify/surfaces.json`, `surfaces_top.jpg`, `surfaces_iso.jpg`): 40 assets (6 shelving, 4 desks,
   4 dining tables, 3 side, 3 coffee tables, 5 chairs, 3 stools, 3 cabinets, 9 tableware/boxes/
   containers). Method different from the engine's ray grid: up-facing triangles with ≥ 3 cm free
   above, grouped by adjacency and height. Automatic comparison: 92 of 98 engine surfaces matched,
   40 own patches unmatched, 2 engine surfaces unmatched, 4 area mismatches; each then judged on
   the top-down plot and a render:
   * **Missing (5)**: the seat of `ph_modern_arm_chair_01` and of `abo_b07124wch8` (both
     armchairs get only a backrest "top"), the bottom row of 3 cubbies of
     `ph_wooden_display_shelves_01`. The other 35 unmatched patches are drawer and compartment
     interiors that the engine excludes on purpose (correct).
   * **Spurious (1)**: `ph_coffee_table_round_01` `shelf_1` at 9 cm on the thin leg frame. (The two
     unmatched engine surfaces are slatted chair seats: engine right, my method wrong.) Also seen
     in the refusal run: a chandelier and a football each expose a support surface.
   * **Wrong (1)**: `ph_gothic_coffee_table` "inside" 0.086 m² for a ~1.5 m² recessed top.
   * **Containers** (product names state the capacity): 16 oz mug 0.45 L (0.47 L nominal),
     7 qt bowl 5.94 L (6.62), 12-cup Bundt pan 3.14 L (2.84), 3.5–4.5 oz ramekin 0.142 L
     (0.104–0.133), "8.5 liter" waste basket 6.20 L — within −27 … +37 %. Analytic (§4): cup
     −1.9 %, hemispherical bowl −1.3 %, tray −3.9 %, open bucket shell −2.4 %; the stated bound
     (opening area × voxel) misses 2 of 4.
   * **Grasp**: mug and jug handles found (`loop x1`); `whole` on saucers/ramekin consistent with
     their thickness; side tables reported with `loop x6` and `loop x3` "handles" (frame gaps).
3. **Verdict: HOLDS WITH LIMITS** — surfaces are right on ~93 % of what is reported and miss
   upholstered seats; capacities are good to a few percent on clean geometry.

## 7. Search — HOLDS (budget, filters); relevance measured

1. **Reproduce** (`search_sheet.py`): the sheet is identical; 0/60 over 120 o200k, max 116,
   mean 97.8. The doc names the empty query "clock where size<0.3m"; it is **"teapot"** (a tea set
   with a teapot exists).
2. **Independent** (`verify/search_tools.py`, `verify/search_labels.py`): I labelled both sheets
   from lists shuffled within each query (rank hidden), "relevant" = the right kind of object
   (scale judged elsewhere); recall uses a rule-defined pool of every relevant asset in the
   library. 60 new queries (`verify/queries_new.txt`) written before any was run.

   | | P@1 | P@5 | recall@5 (category exists) | empty | max o200k |
   |---|---|---|---|---|---|
   | builder's 60 | 0.92 | 0.67 | 0.91 (59 q) | 1 | 116 |
   | verifier's 60 | **0.72** | **0.51** | 0.85 (57 q) | 0 | 116 |

   Hard filters: **0 violations** in 107 result×filter checks; units `cm mm g l` parse; typos in
   a field name are refused (`PARSE unknown field 'heigth'`), `or` refused, contradictory filters
   return 0 matches. Failure classes: negation ("chair without arms" → 4 armchairs and a lamp),
   functional asks ("something to sit on for a child" → shampoo, shoes), "seat for two" (shampoo
   first), synonyms across categories ("drinking glass" → a desk "with glass", "telephone" → a
   wall clock), category-level matches outranking the named object ("coffee mug" → coffee tables
   first, "kettle" → a barrel stove first; in the builder's sheet "frying pan" misses the Chefmate
   frypan). Queries with no answer in the library ("traffic cone", "glass vase", "toy car") return
   unrelated items instead of nothing. Category errors leak in (GSO "Mens Billfish Slip On in
   Coffee" shoes are `packaged_food`).
3. **Verdict: HOLDS** for the budget and the hard filters; relevance is adequate for plain
   category nouns and weak for anything else (P@1 0.72 on realistic asks).

## 8. Placement

1. **Reproduce** (`place_bench.py --seed 1` on the current library, ingest v7; the doc's run
   used v6, so the item set differs slightly): 35 scenes, 625 statements, **507 placed items**;
   engine re-check: **0** penetrations > 1 mm (max 0.59 mm), **0** unsupported (max gap 1.84 mm);
   drift > 5 mm **103/507** (doc 112/501), median 0.62 mm, p90 13.8, p95 26.4, max **116 mm**;
   back-to-wall error > 5 mm **27/219** (doc 34/216), max 111 mm; impossible cases 9/10 (same
   "sofa on a mug" → `NO_SURFACE`). The three dry-run rooms replayed from their logged final
   statements are bit-identical to the committed scenes, and the referee gives the same verdicts
   (office valid, kitchen `door_blocked: chair_4`, workshop valid).
2. **Independent** (`verify/verify_scenes.py`, `verify/scenes_summary.py` →
   `verify/scenes_check*.json`; meshes from my own loader, posed from the scene files; FCL
   triangle–triangle collision; depth from points behind the other surface incl. 4,000 area
   samples per pair; support by vertical rays from the lowest points and my own COM):
   * **Penetration**: item–item max **1.28 mm**: two pairs over the 1 mm gate (a thermos on a
     nightstand 1.28 mm, a coffee tin in a scatter 1.27 mm) — found by area samples between
     vertices, which the engine's vertex test cannot see; marginal. Floor and walls: 0 > 1 mm.
   * **Support**: **3 items float**: `in0` "inside bowl" in scenes 15, 20 and 27 hangs at rim
     height, **41 mm above the floor** of `gso_chef_style_round_cake_pan_9_inch_pan` and
     ≥ 40.6 mm from any surface (`verify/inside_floating_scene020.png`). Cause: the pan's sidecar
     has a spurious `inside` surface of 31 cm² at 0.044 m (its rim; the real floor is `inside_2`
     at 0.003 m); the engine places on it and its support test compares the item with that plane
     and outline, not with geometry, so its check reports gap 0 and "supported". 3 of 13
     `inside` placements. 46 items rest tilted > 5° while supported (not inspected one by one).
   * **Doors**: one nightstand reaches 3 mm into a door zone (scene 13) — marginal.
   * **Relations**:

     | Relation | n | Violations (my threshold) | Notes |
     |---|---|---|---|
     | against: back gap | 219 | **27** (> 5 mm) | median 1.0 mm, p95 13.6, max 112 mm — accepted with `WARN DRIFT` |
     | against: front faces into the room | 219 | 0 (> 30°) | assumes the source front (§10) |
     | facing | 30 | **6** (> 30°: 35, 36, 73, 93, 94, 94°) | dry-run rooms: **5 of 7** (kitchen chairs 54–129° off) |
     | near (≤ max) | 30 | 0 | |
     | row spacing | 28 rows | **8 split** (gaps 0.73–0.88 m for 0.05–0.2 m asked), 12 more 5–17 mm off | members take the nearest free slot one by one |
     | centred | 31 | **6** (> 5 cm; up to 0.55 m) | |
     | on / inside the named item | 227 | 3 (the floaters) | |

     `facing` cause (read in `place.rs` `resolve`): the yaw is computed from the support's centroid
     (the room centre for `on floor`) to the target, *before* the position is chosen; with `near`
     the item then lands beside the target with a yaw that points elsewhere. Failing tests:
     `facing_turns_each_item_towards_its_target` (4 items, one yaw, 79–116° off) and
     `a_row_keeps_its_spacing_or_is_refused` (pitch 0.48 m for 0.25 m).
   * **Refusals** (`verify/refusals.py` → `verify/refusals.json`): 22 impossible asks of my own
     (sofa on a mug, 2.36 m cabinet under a 2.0 m ceiling, bed in a 0.5 m high room, football in a
     mug, 10-chair row on 4 m, 60 mugs on a side table, desk across the only door, unknown
     wall/asset/target, name taken, inside a closed cabinet, …): **22/22 refused with the scene
     unchanged**; 17/22 with the code I expected. Two of the other five show spurious surfaces: a
     chandelier (`NO_FREE_SPOT` instead of `NO_SURFACE`) and a football (`DOES_NOT_FIT … ball is
     0.06 m`).
3. **Verdict.** Penetration and refusals: **HOLDS** (2 marginal pairs at 1.28 mm). "0 unsupported":
   **DOES NOT HOLD** — 3/507 float, invisible to the engine's own check because it trusts its
   surfaces. Relations: the drift and wall gates are honestly reported as not met; beyond them,
   **`facing` and `row` do not do what they say** and are accepted without a refusal.

## 9. Referee and room trial — HOLDS WITH LIMITS

1. **Reproduce**: `referee_controls.py` 8/8 correct.
2. **Independent.**
   * Independence: `referee.py` imports only `bpy`/`mathutils`, reads evaluated geometry and the
     brief — independent of engine code. **But** the brief's `sizes` table (the scale check) is the
     engine's own prior table (`desk 0.62–1.6`, `chair 0.70–1.25`, …) widened ±50 %, so it cannot
     catch what the priors miss (a 0.65 m laptop passes as `electronics`). And it checks **no
     relation**: "office chair in front of each desk", "against a wall", "on its shelves", "bowl
     with fruit in it" are only role-name counts. The dry-run kitchen passes with all four
     "facing table" chairs turned 53–128° away from the table (§8).
   * My 8 defective rooms (`verify/referee_controls_verify.py` → `verify/referee_controls_verify.json`):
     **6/8 detected** — desk 5 cm into a wall, chair 3 cm into the floor, mug 70 % over a desk edge,
     rod through a desk top, 0.45 m walkway, mug 10 mm above a desk. Missed: a crate entirely
     inside a closed cabinet (no surface crossing → no penetration; only "floating"), and a wall
     shelf at 1.88–1.90 m in the door zone (the door test sits inside the walkway loop that skips
     parts above 1.8 m; the doc says 2.0 m). Wall-mounted items are always "floating" for this
     referee.
   * Briefs: one `brief` text per room, used by both arms — identical in substance. The Blender arm
     gets models, HDRIs, materials and the lock, which already carries Poly Haven `dimensions`,
     ABO model extents, ABO listing dimensions **and listing weights**. Published dimensions are
     fair to give (they are in the lock and equal the model bounds anyway); the listing weights
     are information the engine arm does not see. The engine arm additionally gets aliases,
     search and measured surfaces — that is the thing under test, fine. Token figures in
     `dryrun_summary.json` count tool text only, not the agent's context or reasoning.
3. **Verdict: HOLDS WITH LIMITS** — controls are meaningful for what the referee checks; it should
   also check relations and use size ranges not taken from the engine.

## 10. Pictures and front direction — HOLDS WITH LIMITS

* `asset_sheet_24.jpg` captions are correct numbers, but each tile is framed to its own size, so
  three mis-scaled assets look normal: `ph_chinese_commode` (4.49 m), `ph_othonna_cerarioides`
  (3.97 m, 1,472 kg), `ph_classic_laptop` (0.65 m). No floating or sunk objects seen in the
  sheet, the three dry-run rooms or the dressing strip.
* `kitchen_diner.jpg`: chairs visibly not turned towards the table (confirmed numerically, §8).
* **Front** (`verify/front_a.jpg`, `front_b.jpg`, `verify/front_judgements.json`): 60 assets from
  front-bearing categories rendered from their declared front (−Y). 44 have a definable front:
  **41 correct, 3 wrong (7 %)** — all 90° (an A-frame ladder shelf, steel frame shelves 02,
  a megaphone); 16 have no meaningful front. Judged by eye at 260 px; confidence moderate.

## 11. Honesty audit

* Gates: the drift (≤ 5 mm) and wall-gap gates are reported **not met** with numbers — honest.
  Placement still accepts a statement whose result violates the relation by up to 116 mm (it only
  adds `WARN DRIFT`), so "0 unsupported / 0 penetrating" is the whole of what is guaranteed.
* Tests: no `#[ignore]`, no `should_panic`, 14 asset tests all green; none removed.
* Tolerances: the referee's centre-of-mass rule was changed after the dry run flagged boards
  (disclosed in the doc). The mass priors changed with the hold-out weights in the lock (§3).
* Special cases keyed to asset names: none found (no asset id in engine or bench code); density
  hints are generic words (`cardboard`, `cushion`, `pillow`, `styrofoam`, `balloon`).
* Silent skips: the placement bench uses only `scale ok` assets (stated); the lock silently drops
  Poly Haven models without glTF (logged).
* Numbers not reproduced: none; every builder number I re-ran matched (ingest table byte-for-byte,
  spot check, search, mass, referee controls). Two misstatements: the empty search query
  (§7), and "published dimensions agree" presented as independent (§2).
* Doc claims vs code: door clearance "below 2.0 m" is 1.8 m in code (§9); "hand-off: front of
  assets not verified" — stated.

## Recommendation

**Do not merge as is; merge with conditions.** The fetch/lock, ingest pipeline, frame,
dimensions, closed-mesh volumes, capacities, search budget and hard filters, refusals and the
penetration gate are sound and reproduce exactly — that part is worth merging. Before the asset
facts are presented to agents as measured truth, fix or relabel:

1. `facing` (yaw from the item's final position) and `row` (place the row as one block or
   refuse) — the two failing tests in `assets_verify_place.rs`.
2. Support verification against geometry, not the item's own surface record (3 floating items);
   drop rim-height `inside` slivers.
3. Open-scan volume bounds that contain the object's volume (`assets_verify_volume.rs`), or
   mark those 174 volumes/masses as unbounded.
4. Scale verdicts: never name a unit factor for sets / category mismatches (17/20 false);
   compare ABO with listing dimensions, not model extents; publish the misses (laptop, duck,
   football, commode, othonna, the ABO sofa filed as a chest of drawers).
5. Default-pose stability: confirm quasi-statically (margin) before calling a pose unstable
   (~20 % false "unstable").
6. Reword "held out" for the ABO mass check; fix the empty-query and door-height (2.0 vs 1.8 m)
   statements; make the referee check relations with size ranges not taken from the engine.

---

# Round 2 — `claude/world-assets` at `966256c`

Merged into the verify branch (fast-forward: the builder had already merged round 1; none of my
round-1 files were changed). Library rebuilt from the same lock (0 bad files) as ingest v14:
`ingest_report.py` again reproduces the committed `ingest_summary.json` and all 615 rows of
`ingest_table.csv` exactly (231 s, 4 threads). Inputs below are **fresh**: assets, rooms,
scenes and queries not used in round 1 (ids excluded by construction where sampled). Raw outputs:
`docs/world/evidence/assets/verify/round2/`.

Round-1 tests on `966256c`: all 6 now pass (`assets_verify_volume` 4/4, `assets_verify_place`
facing and row). New failing tests: `assets_verify_scale.rs` (2), `assets_verify_place.rs`
`near_with_a_max_gap_is_satisfiable_beside_a_big_item`, `assets_verify_search.rs` (1).

| # | Item | Verdict |
|---|---|---|
| R2-1 | Placement: facing, rows, relations refused not warned, 0 pen / 0 unsupported | **HOLDS WITH LIMITS** — facing/row/against/centred/on hold on a fresh seed (0 violations, 509 items); binoculars dispute: **not a penetration** (builder right); but `near` with a `max` is unsatisfiable for normal furniture (10/10 feasible asks refused in my rooms), the bench's `near` is vacuous (default max 10 m), 1 item accepted with its centre of mass 60 mm outside its contact, items that fall over (84–90°) are accepted with `WARN`, one statement takes ~21 min |
| R2-2 | Scale detector | **HOLDS WITH LIMITS** for unit errors (21/24 flagged, 0/40 false flags) — **DOES NOT HOLD** for ×2/×0.5/one-axis errors (0/16 `wrong_scale`) and **crashes** the ingest on ×1000 files (2/4); citations: 20 of 57 noun rows cited, 37 "estimate"; the noun table contains my round-1 cases |
| R2-3 | Open-scan volume, static rest test, mass | **HOLDS WITH LIMITS** — holes filled exactly on 6/6 closable shapes (bounds very wide); 39/40 default-pose agreement with MuJoCo; mass now described honestly as in-sample (`mass_split` reproduces) |
| R2-4 | Search on fresh queries | **HOLDS** for budget and filters; relevance **P@1 0.65, P@5 0.48** on 60 fresh queries; functional asks still fail (failing test) |
| R2-5 | Open items: seats/cubbies; front | as the builder says: 2 of 21 fresh seating pieces have no seat, round-1 misses (display-shelf bottom row, one armchair) still open, rocker runners read as shelves; source front right on **24/24** fresh fronted assets |

## R2-1 Placement

1. **Reproduce.** `place_bench.py --seed 1` on v14 reproduces the committed `placement/summary.json`
   field for field: **503 items**, 0 penetrations > 1 mm, 0 unsupported, drift > 5 mm **3/503**
   (max 47.3 mm), impossible cases 9/10. It includes the builder's statement
   `add ph_metal_jug as bowl on tbl` in scene 12, which in the builder's own evidence took
   **1,265 s** and was accepted with `WARN MOVED 47.3 mm, 43.7 deg` (the jug tipped onto its side);
   my run spent ~21 min on it too (the whole seed-1 bench took 1,649 s; seed 7, without such a
   statement, 783 s). A single
   statement taking 21 minutes is a liveness defect for an agent tool.
2. **Fresh, independent.**
   * `place_bench.py --seed 7` (31 scenes the builder never ran): **509 items**; engine re-check 0
     penetrations > 1 mm, 0 unsupported, back-gap error max 0.0 mm, drift > 5 mm **4/509** (max
     **235 mm**). My geometry check (`verify_scenes.py`): relations **0 violations** in 7 checks
     (against gap and front 207, facing 31, near 31, row spacing and line 25, centred 29, on/inside
     242) — facing and rows are fixed.
   * **Binoculars dispute** (seed 7 has the same case twice: 49.7 mm on a school desk, 32.1 mm on a
     shelf by my round-1 sign test). Third measurement (`verify/pen_third.py`): generalized winding
     number of 6,000 sample points each way (robust for open meshes) — **0 points inside** with
     depth > 0 (2 of 4,148 at w > 0.5 with depth 0.0 mm); vertical depth below the desk top
     **0.0 mm**. **The builder is right: no penetration.** My closest-face sign test misfires on the
     open strap ribbon. The same measurement also clears my round-1 marginal 1.28 mm pairs
     (0 points inside). `round2/binoculars_third_measurement.jsonl`.
   * **Support:** 1 item unsupported by my check, and the engine says so itself:
     `gso_bradshaw…bowl on tbl` (seed 7, scene 4) is accepted with
     `WARN MOVED 0.8 mm, 6.4 deg … centre of mass -60.1 mm inside its contact, tipping angle -37.2 deg`
     — a bowl left tilted with its centre of mass 6 cm outside its contact. "0 unsupported" holds
     for the engine's gate but not physically for this item.
   * **Items that fall over are accepted:** carved elephant `on tbl` moved 235 mm and rotated 84°,
     stacking cups 92.6 mm / 90°, a figure inside a bowl 85° (seed 7; builder's seed 1 jug 44°). The
     final state rests, so it passes the gates; the object the agent asked to stand on the table is
     lying on its side, reported only as `WARN MOVED`.
   * **`near` (fresh rooms, `verify/rooms_r2.py`).** Three rooms of mine (bedroom, living room,
     classroom; 37 statements). Every `near X max=…` ask was refused although it fits:
     nightstands `against wall_n near bed max=0.3m` → `RELATION_VIOLATED near bed: 1.36 m`; a coffee
     table `near sofa max=0.5m` with 27.5 m² free → `NO_FREE_SPOT`; side table, floor lamp, desk chair
     and four classroom chairs `near desk_k max=0.4m` → `NO_FREE_SPOT` — **10/10 feasible asks
     refused**, 7 more statements then fail as cascades. Cause (`place.rs`): `near` is measured
     **centre to centre** (`cands.retain(|c| (c - tc).length() <= max)`), so a 1.2 m table can never be
     "within 0.5 m" of a sofa; without `max` the default is **10 m** (`surface.rs`), while the reference
     card shows `max=0.5m`. The bench writes `near f0` without `max`, so its 31/31 `near` passes are
     vacuous. The refusal names the wrong limit ("free but not in one piece"). Failing test:
     `near_with_a_max_gap_is_satisfiable_beside_a_big_item`. My check of the 19 placed items in these
     rooms: 0 penetrations, 0 unsupported, 0 relation violations (one `centred` desk reads 7 cm off
     by my bounding-box centre; the engine centres the footprint).
3. **Verdict: HOLDS WITH LIMITS.**

## R2-2 Scale detector

1. **Reproduce.** v14 verdicts 555 ok / 13 wrong_scale / 9 suspect / 38 no_evidence — as committed.
2. **Independent** (`verify/plant_scale.py` → `round2/plant_scale.json`): 40 bases, one per
   category, categories with the fewest library peers first, never ABO (no listing to lean on),
   none of my round-1 reference assets; each copy keeps the real name, tags and category (a
   mis-exported file of the same object); unscaled copies are controls; one process per asset.

   | Planted error | n | `wrong_scale` | `suspect` | `ok` | crash |
   |---|---|---|---|---|---|
   | ×1000 (mm read as m) | 4 | 1 | 1 | 0 | **2** |
   | ×0.001, ×39.37, ×0.0254, ×100, ×0.01 | 20 | **20** | 0 | 0 | 0 |
   | ×2, ×0.5 | 8 | **0** | 2 | 6 | 0 |
   | one axis (z×2, x×0.5) | 8 | **0** | 1 | 7 | 0 |
   | controls (×1) | 40 | 0 | 0 | **40** | 0 |

   * Unit errors: 21/24 `wrong_scale`, 22/24 flagged — and **0 false flags on 40 controls**.
     Factor named on 9 of 21: right 8, wrong 1 (a ×100 crate told ×0.001).
   * **Crash:** a cabinet or a door exported in mm (2 km tall) **aborts the ingest process**
     (`memory allocation of 35,776,298,448 / 54,556,956,672 bytes failed` in `facts::surfaces`);
     in a batch ingest every other asset is lost with it. Failing test
     `a_millimetre_file_read_as_metres_is_reported_not_a_crash` (72 GB requested).
   * ×2 / ×0.5 / one-axis: **0/16 `wrong_scale`** (3 `suspect`). A synthetic dining chair at twice
     its size (seat 0.90 m, 1.80 m tall) is `ok` ("height of a chair 1.8, range 0.70–1.25, off 1.44")
     — failing test `a_chair_at_twice_its_size_is_wrong_scale` (control at ×1 passes). The doc's
     rule (category off > ×2.5, specific evidence off > ×1.5 beyond its range) makes these
     undetectable by design; say so in the gate.
   * Citations: the noun table has 57 rows: **20 cite a standard or rule** (NFL, MLB, ITF, R&A,
     FIBA, IFAB, ANSI C78.20, ISO/IEC 7810, EN 13698/ISO 6780, MUTCD, IATA, ISO 9407, ANSI MH2,
     Neufert …), **37 are marked "estimate"**. Several rows are exactly my round-1 cases (american
     football, rubber duck, laptop, succulent, sapling, commode/chest of drawers, hand plane, jerrycan,
     baseball, light bulb, apple, ukulele), so "verifier's cases 9/9" is in-sample; the builder says
     this plainly (only B2 is clean). Some cited rows are thin ("ukulele: soprano–baritone 53–76 cm"
     has no source; "Neufert: case furniture 0.6–1.8 m wide").
3. **Verdict: HOLDS WITH LIMITS** — precise (0 false flags), good on unit errors, blind to factors
   under ×2.5, and must not crash on the very files it is meant to catch.

## R2-3 Open-scan volume, static rest test, mass

* **Volume** (`verify/analytic2.py` → `round2/analytic2.json`; 8 fresh open shapes): holes filled
  and the value **exact** for a cube without bottom, a box tube with two holes, a cylinder without
  bottom, an L-shaped prism (non-convex hole) — and −4 % for a cut torus; all bracketed, but the
  bounds are wide (±46 % to ±113 % of the value). A sphere with 300 holes (> 200 loops): voxel value
  right (+0.01 %) with a ±100 % bound. **A ball with a side hole** is read as a vessel:
  0.24 ± 0.24 L for 7.22 L plus a 0.85 L "capacity" — ambiguous by nature (a thin shell that holds
  water is a valid reading), noted, no test. Library: 173 of 174 open shells end as
  `unknown:OPEN_SHELL` with the [shell, hull] interval, 1 filled — honest but uninformative for mass.
* **Static rest test** (`round2/rest_mujoco_r2.json`, 40 fresh assets, one per category, MuJoCo,
  40 drops each): default-pose stability agrees **39/40** (round 1: 31/40). The one disagreement
  (`abo_b07b8nsy3z`, engine "unstable") has a 10.3 mm static margin with the COM 0.35 m high
  (1.7° tipping angle, below the engine's 5° rule) — a defensible call. Stable sets identical on
  17/40; drop shares still differ by a median total variation of 0.23 (12 drops per asset).
* **Mass:** `mass_split.py` reproduces `mass_split.json` exactly; the doc now says "tuned
  in-sample" and gives a real split (72→76 % and 70→70 % within ×2). The "n = 18–25" statement is
  about the held-out *category mass ranges* (`priors/holdout.json`), and is fair: too few to
  calibrate. Agreed.
* **Verdict: HOLDS WITH LIMITS.**

## R2-4 Search

* 60 fresh queries (`verify/queries_r2.txt`, written before running; 10 functional asks, attributes,
  units, negation), labelled from rank-shuffled lists (`verify/search_labels_r2.py`):
  **P@1 0.65, P@5 0.48, recall@5 0.72** (53 queries with an answer in the library); max reply
  **115** o200k, 0 over 120; 0 filter violations in 28 checks; 5 empty replies.
* Functional asks: "something that holds 6 bottles" → nothing; "a place to put my keys by the door"
  → doors and windows; "somewhere to store toys" → toys; "something to stand on to reach a high
  shelf" → shelves; "something to carry groceries in" → a food pack; "a surface to work standing
  up" → standing lamps. ("something to sit on" now works on the library: 5 chairs, seat 38–55 cm.)
  Others: "horse figure" → Android figures (the horse statue not found); "retro radio" misses the
  boombox and transceiver; "running shoes" includes golf shoes.
* My round-1 queries on v14 score as in round 1 (P@1 0.72, P@5 0.52 by pool rules) — consistent
  with the builder's own finding that they did not improve.
* Failing test `somewhere_to_put_a_cup_down_is_a_surface_not_the_cup` (fixture library has a
  0.75 m table; the reply is empty; on the real library it returns an armchair's back rail).
* **Verdict: HOLDS** (budget, filters); relevance on realistic asks is the weak point.

## R2-5 Surfaces, front

* Surfaces on 30 fresh furniture assets (`round2/surfaces_r2.json`, `surfaces_r2_iso.jpg`):
  81 engine surfaces. Seating: a seat on **19 of 21** pieces; missing on `ph_barbershopchair_01`
  (tufted seat, only the footrest found) and `ph_mid_century_lounge_chair` (reclined seat).
  Spurious: `ph_rockingchair_01` `shelf_1/2` on the rocker runners at 4 cm. Round-1 misses re-checked
  on v14: `ph_modern_arm_chair_01` seat now found; `abo_b07124wch8` still no seat;
  `ph_wooden_display_shelves_01` bottom row still missing; the cake-pan rim surface and the round
  table's leg-frame shelf are gone. Matches the builder's own "open" list.
* Front (`round2/front_r2_*.jpg`): 40 fresh assets from front-bearing categories, rendered from
  the declared front: **24 have a front, all 24 right** (16 none). With round 1: **65/68** right.
  The builder's labels contain only `-y` or `none` (no other direction ever chosen), which fits the
  convention being right but could not have caught a 90° error had there been one.

## R2 Referee

* Builder's 8 controls: 8/8. My round-1 8 rooms on the new referee: **8/8** (enclosed crate and the
  1.8–2.0 m door band are fixed).
* 10 fresh rooms (`verify/referee_controls_r2.py`): 9/10 correct — relations `on`, `inside`,
  `against_wall`, `facing`, a 2 mm mug-into-desk penetration, a shelf at 1.93 m in the door zone, an
  enclosed crate and a ×3 mug are all detected. **Wrong:** the same room with the chair's rotation
  applied to its mesh (identical geometry, identity transform) fails `facing` (front 180° off): the
  referee reads the front from the object's transform and the asset's −Y, a convention the room
  trial README does not give the Blender arm — tell both arms, or judge facing from geometry.
* Referee bug: `MATS` (object matrices) is a module-level cache never cleared, so when several
  rooms are judged in one process (as `referee_controls.py` does) later rooms reuse earlier rooms'
  orientations; my facing control passed wrongly until I cleared it. The CLI (one room per process)
  is not affected.

## Round 2 recommendation

**Merge with conditions** (fewer than round 1). Placement relations, support on geometry, the
open-scan bound and the unit-error detector now hold on fresh inputs. Before merge:
1. `near`: measure the gap between footprints (or document centre distance and a sane default;
   10 m is not one) — failing test.
2. Ingest must survive mm-as-m files (cap the surface grid, refuse with a finding) — failing test.
3. Refuse or re-pose items that fall over or end with their centre of mass outside their contact
   instead of accepting them with `WARN`; bound statement time (21 min).
4. State in the scale gate that ×2/×0.5 and one-axis errors are not detected (or use the seat/top
   heights that are already measured) — failing test.
5. Referee: clear `MATS` per call; give the front convention to both arms.
