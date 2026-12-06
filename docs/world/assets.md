# Assets: real, measured objects an agent can find and place in one line

Slices 1–2 of the asset track (slice 2: static placement, knowledge for world checks,
functional search, and the conditions from the independent verification, §12). An agent finds a real scanned or authored object by words and
numbers, knows its true size, mass, resting poses and where things can be put on it, and
places it by a relation — without looking at a picture. Everything here was run on this
machine (4 CPU cores, no GPU); numbers come from the commands named next to them, and the
raw outputs are in `docs/world/evidence/assets/`.

| Part | Where |
|---|---|
| Fetch and cache (pinned list, sha256) | `bench/world/assets/fetch.py`, `assets.lock.json` |
| Ingest and measured facts | `crates/forma-world/src/assets/{source,facts,voxel,rest,lod,priors,record,ingest}.rs`; scale verdict `scale.rs`; front `front.rs`; knowledge `priors.json` |
| Catalogue and search | `assets/catalog.rs`, functional needs `assets/afford.rs` |
| Scenes and placement by relation | `assets/{scene,place,body}.rs`, statements in `assets/surface.rs` |
| Cycles + HDRI finals | `blender/forma_bridge/assets.py` (fixed JSON commands) |
| Tests | `crates/forma-world/tests/assets_{facts,search,place}.rs` (synthetic fixtures, no network); the verifier's `assets_verify_{volume,place}.rs` |
| T37 benches and referee | `bench/world/assets/{spotcheck,place_bench,search_sheet,search_rescore,ingest_report,mass_split,priors_build,scale_sheet,scale_eval,front_labels,dyn_repro,referee,referee_controls,pictures}.py`, `room_trial/` |

## 1. Sources (step 0) and why

Surveyed 2026-12-05. "Verified" = counted through the source's own API or index from this
machine; other counts are the publishers' figures, not re-checked. Licences were not a
constraint for this personal tool (owner's decision); sources needing an account are listed,
not used. Raw assets never enter the repository.

| Source | Licence | Account | Formats | Count | Scale reliability | PBR | API | Used |
|---|---|---|---|---|---|---|---|---|
| Poly Haven models | CC0 | no | glTF, blend, fbx, usd; 1k–8k maps | 522 (verified) | real-world, published mm dimensions per model | colour, normal, roughness, ARM, displacement | JSON API | **417** everyday models |
| Poly Haven HDRIs | CC0 | no | hdr/exr 1k–24k | 1001 (verified) | calibrated, unclipped | – | JSON API | **32** at 1k |
| Poly Haven textures | CC0 | no | jpg/png/exr maps 1k–8k | 874 (verified) | real-world texel density | full set | JSON API | **52** sets at 1k |
| ambientCG | CC0 | no | zip of jpg/png maps 1K–8K | 2047 materials (verified) | stated physical size | full set | JSON API | **14** sets at 1K |
| Google Scanned Objects | CC BY 4.0 | no (Gazebo Fuel) | OBJ + albedo PNG, SDF | 1033 listed (verified) | metric scans | albedo only | Fuel REST | **95** household items |
| Amazon Berkeley Objects | CC BY 4.0 | no (S3) | GLB, PBR up to 4k | 7953 3D models (verified) | metric; listing dimensions and weights | colour, normal, metal-rough | S3 index + CSV | **103** furniture/decor |
| Khronos glTF sample assets | mixed CC | no | glTF | ~100 test models | varies | yes | GitHub index | no: test content, few household objects |
| Kenney | CC0 | no | glTF/obj, stylised | thousands | stylised | flat colours | – | no: not realistic |
| Objaverse 1.0 / XL | mixed (mostly CC BY) | no (Hugging Face) | GLB | ~800 k / ~10 M | arbitrary units, often unit-normalised | mixed | HF API | no: scale unreliable; next slice with the same validation |
| YCB | CC BY 4.0 | no (S3) | scans | 77 | metric | albedo | – | no: overlaps GSO |
| 3D-FUTURE | research licence | application | OBJ + textures | 16.5 k furniture | metric | partial | – | listed only |
| PartNet-Mobility (SAPIEN), GAPartNet | research | sign-up / form | URDF + OBJ parts | 2.3 k / 1.1 k articulated | normalised | partial | – | listed only (next slice: articulation) |
| ShapeNet | research | account | OBJ | 51 k | normalised | no | – | listed only |

Choice by realism per effort: Poly Haven first (CC0, photoscanned and authored with real
dimensions and full PBR, an API, no account), ABO for furniture (metric, PBR, and product
weights that let us *measure* our mass priors), GSO for small household scans (metric; only
albedo). Objaverse is the largest pool but its scale is the problem this slice detects; it
comes next with the same validation.

## 2. Fetch and cache

`fetch.py lock` selects by fixed rules (category maps per source, caps per category, 1k
resolution by default), downloads once, hashes every file and writes `assets.lock.json`;
`fetch.py fetch` re-downloads exactly those files into `$FORMA_ASSET_CACHE`, verifying
sha256, resumable (HTTP Range on `.part` files), one connection with a 0.15 s pause, client
name `asset-fetch/1.0`, nothing about the owner or project in any request. Higher
resolutions: change `res` for the entries needed and re-lock.

## 3. Ingest

glTF/GLB (own reader: TRS/matrix hierarchies, data URIs, GLB chunks, every index type,
strips/fans; refuses Draco/meshopt) and OBJ+MTL → one triangle list per asset. Materials
are kept as references (texture paths relative to the asset folder, factors), never copied
or decoded. `.blend` sources go through the existing pull path (`world open`) as before.

**Frame normalisation.** glTF +Y up / +Z front → engine +Z up / −Y front, i.e.
`(x, y, z) → (x, −z, y)` (Blender's importer does the same, which the spot check confirms to
0.003 mm); OBJ scans keep Z up. The asset frame has its base centred on the origin and its
lowest point at z = 0; the offset is recorded. `frame.front` is the source's convention
("not verified"); `frame.front_measured` is the engine's own answer from the shape alone
(§5, error rate in §9.7).

**Units and scale.** Never changed; judged from evidence that does not come from the mesh
(`assets/scale.rs`): the seller's listing dimensions (ABO; not `3dmodels.csv`, which is
computed from the same file), sizes printed in the name (`9 inch`, `40 x 160 x 76.5 cm`;
"3m" and lone sizes under 4 cm are not read: brands and formats), the real size of the
named object (`NOUNS`: 57 rows, sports rules and lamp/paper/card standards cited by clause,
the rest marked as estimates; the noun must be the head of the name — "Baseball Bat" is
not a baseball — or a tag equal to it, then judged on the part that fits it best), a
functional height (seat 0.25–0.85 m, table top 0.30–1.15 m), and the category (a cited
range where one exists, else the library peers' log-median ± 2.5 σ, σ = 1.4826·MAD ≥ 0.25,
n ≥ 5). `wrong_scale` needs a specific piece off by > ×1.5 beyond its range and none
agreeing, or — with no specific evidence — the category off by > ×2.5 (not when the name
pluralises the category word: "Wooden Barrels"). Specific evidence that agrees keeps a
genuinely large object, or one filed in the wrong category, `ok`; conflicts give
`suspect`. **Sets** (separate similar objects: ≥ 2 groups of parts whose boxes do not
touch within 1 cm, every sorted extent within ×1.6, the largest ≤ 70 % of the whole) are
judged by their largest member and listing evidence is skipped. A **factor** is named only
when exactly one unit ratio (10, 100, 1000, 2.54, 25.4, 0.3048, 39.37 and inverses) makes
every off piece agree — all three dimensions for listings and printed sizes, within ×1.15
of a range's centre for nouns — never from a part-based piece. Each sidecar lists every
piece of evidence (`scale.evidence`). Results: §9.8.

**Idempotent.** Each sidecar carries `content_hash` = sha256 of (schema, ingest version,
id, category, main file, up axis, every file's sha256). Re-ingest skips current sidecars;
a forced re-ingest is byte-identical (test `reingest_is_idempotent_and_deterministic`).

## 4. The sidecar record (`forma.asset/1`)

`<library>/<id>.json` plus the normalised mesh `<id>.mesh` and LODs `<id>.lod1.obj`,
`<id>.lod2.obj`. Every fact carries `how`: `exact`, `estimated:<reason>`,
`simulated:seed=…,dt=…`, or comes from the source.

| Field | Content |
|---|---|
| `id name category source source_id licence tags main` | identity; `main` relative to the cache folder |
| `content_hash ingest_version` | idempotency |
| `frame` | `up_from`, `offset`, `front` (source convention), `front_measured` (`+x -x +y -y none`, mirror IoUs, access depths, margin) |
| `mesh` | vertices, triangles, watertight, boundary / non-manifold edges, overlapping shells, cause, components |
| `dims` | `aabb` (x, y, z), upright `obb` (long, short, height) and its yaw, published dimensions and the largest difference (mm), the 8 largest connected `parts` (boxes) |
| `scale` | verdict (`ok`, `wrong_scale`, `suspect`, `no_evidence`), deciding measured value and range, likely factor and cause, `set`, and every piece of `evidence` (kind, what, measured, range, how far off, source) |
| `volume`, `mass` | value, ± bound, how, method |
| `com`, `inertia`, `inertia_full` | centre of mass; principal moments; full tensor about the COM |
| `rest` | poses (`default`, `p1`…): down direction, rotation, COM height, quasi-static margin, settle tilt, share of seeded drops, how; `default_stable`, tolerance, drops, seed |
| `surfaces` | `top`, `seat`, `shelf_1…`, `inside`, `surf_k`: height, area, min-area rectangle and its centre and yaw, outline (≤ 16 points), headroom, flatness, load note |
| `containers` | capacity (L) and its bound, rim and floor height, opening size and area |
| `grasp` | `whole` (span ≤ 8.5 cm, axis, centre) and `loop xN` (through-holes) |
| `collision` | hull or VHACD parts (points), measured out/in error, volume ratio |
| `lods` | triangles, max/mean two-sided distance, file |
| `materials` | name, base colour, metallic, roughness, map paths, blend/transmission |
| `findings` | `SCALE_SUSPECT`, `SOURCE_DIMS_DISAGREE`, `VOLUME_PROXY`, `DEFAULT_POSE_UNSTABLE` with value and limit |
| `listing_mass_kg` | published product weight (ABO), kept only to measure the mass prior |

## 5. How each fact is measured, and its error

| Fact | Method | Error / provenance |
|---|---|---|
| Dimensions | exact vertex bounds; upright OBB = min-area rectangle of the footprint hull × height | exact (f64); Blender agrees to ≤ 0.005 mm on 30 assets (§9) |
| Watertightness | edge-use check after welding, shell overlap test (`world::mass::check_mesh`) | exact |
| Volume | closed, non-overlapping mesh → polyhedral integrals; otherwise a voxel solid (edge `L/128`, closing radius 2 voxels, surface voxels at half weight). Open shells without a basin: holes filled when the border is ≤ 200 simple loops (fan from each loop's centroid; the filled mesh must be watertight and non-overlapping) → `estimated:HOLES_FILLED`; otherwise **`unknown:OPEN_SHELL`** with the interval from the shell-only voxel volume to the convex hull (value = its middle) | exact; voxel ± h³·(½·surface + closing-filled voxels); holes filled ± Σ (2/3)·A·r per hole (a hemispherical bulge or dent over each fill, r = √(A/π)); unknown: the honest interval (the object is inside its hull and at least its shell) |
| Mass | `ρ · min(V, A/2 · t)`, ρ and wall t per category or a name hint (cardboard, cushion…) | always `estimated:DENSITY_PRIOR`; measured against ABO product weights (§9) |
| COM, inertia | same integrals / voxels at uniform density, scaled to the mass | follows the volume method |
| Resting poses | hull facets with COM margin > 1 mm and the as-authored pose. **Static test first** (no simulation): hull points within 1 mm of the floor span the contact polygon; stable when the COM projects ≥ 5 mm inside it *and* the tipping angle atan(margin / COM height) ≥ 5° (`static:margin=…,tip_deg=…`). Only poses that fail it are confirmed by a Rapier settle (convex hull on a static floor, 1° perturbed start, `settle_profile`) to ≤ 2° tilt; plus 12 seeded drops clustered by facet (curved resting regions merged within 20°: `rolls`) | `static` exact for a rigid body on a plane; agrees with Blender's rigid-body solver on 30 of 30 (§9.2) |
| Front direction (`frame.front_measured`, a check beside the source convention) | shape only, never the source axes (`assets/front.rs`): mirror IoU of the solid voxels across the two vertical centre planes picks the left–right axis (when one is ≥ 0.03 better); along the other axis, horizontal rays into the silhouette measure the access depth from each side (seat space, open shelves, knee space, handles); the more open side is the front when it beats the opposite by ≥ 2 % of the extent, else `none` | error rate against 100 blind picture labels: **52 %** (§9.7) — not good enough to replace the source convention |
| Support surfaces | vertical ray stacks on a grid (`c = extent/96`, 2–20 mm): every up-facing hit (≤ 15°) with ≥ 3 mm clearance above, merged by 4-neighbour continuity within 6 mm; kept when ≥ 4×4 cm, ≥ 2 % of the footprint, RMS ≤ 1 cm (2.5 cm on seating: domed cushions), short side ≥ 3 cm, headroom ≥ 3 cm, the patch fills ≥ 50 % of its convex outline (rims, rings and bar frames do not: a cake pan's rim read as an "inside" 4 cm above its floor), and not sealed inside the solid (shelves behind doors); outline through cell centres | heights to the grid cell / ray precision (synthetic shelf: 0.02 m found at 0.020; table top 0.75 ± 1 mm) |
| Containers | liquid fill on the voxel grid: priority flood from the sides and bottom; an air voxel holds liquid when its spill level is above it | under-estimate ≤ opening area × h (stated per container) |
| Grasp | `whole` when an OBB side ≤ 8.5 cm (Garrett 1971 grip breadth) for portable items; `loop` = tunnels of the voxel solid (β1 = components − Euler characteristic), not on furniture (frames, stretchers and open sides are tunnels, not handles) | location of loops not resolved |
| Collision proxy | hull when it inflates ≤ 15 %, else VHACD (resolution 64, ≤ 32 parts) | out error (proxy beyond mesh) and in error (mesh beyond proxy) measured |
| LOD | vertex clustering to 25 % and 6 % of triangles | two-sided vertex-sampled Hausdorff, max and mean |

**Settling physics, measured.** The engine's `accurate` profile (contacts 60/120 Hz) made a
0.49 kg lamp on a level base creep 7.2° in 3 s without ever sleeping; with the solver's
default contact stiffness (30/60 Hz) it stays within 0.02° from an exact start. Asset
settles therefore use `rest::settle_profile` (dt 1/240 s, 4 substeps, 30/60 Hz). A VHACD
proxy rocked objects that rest flat; on a plane the contact is a hull facet, so the hull is
used for settling. Confirmations start 1° off (seeded axis) so unstable equilibria fall.
Since the static test (resting poses and placement) a pose that is statically stable is
never simulated, so this creep no longer reaches results; what is still simulated is listed
with its reason (§9.4).

**Penetration depth** (placement gate and `room check`): a vertex of one item is inside
another when it lies in that item's voxel-solid interior, or in its surface band behind the
nearest face *and* at generalized winding number > ½ (double-sided shelf faces otherwise
read as 6.9 mm penetrations); depth = distance to that surface; both ways. Vertex-sampled:
an edge crossing a face between vertices is not seen (the referee samples intersecting
triangles too).

## 6. Search

`ask assets "office chair" where height<1.2m and mass<20kg` → ≤ 5 lines, ≤ 120 tokens.
Several searches go in one call: `ask assets mug; assets "floor lamp" where height>1.2m`
(each keeps its own budget; the reply's 40-line cap applies to the call).

Ranking, exactly: Okapi BM25 (k1 = 1.2, b = 0.75) over one weighted bag of words per asset
— category and its synonyms × 3, name × 2, tags × 1 — lower-cased, split on non-letters, one
trailing `s` dropped from words longer than three letters. Filters are hard (`height width
length depth size mass volume capacity tris seat top` with `< <= > >= =` and units; `category=`,
`source=`, `has=seat|top|shelf|container|grasp`, `scale=`). Ties: scale `ok` first, then id.
Zero-score assets are dropped when the query has words. Words after `without`, `no`,
`not` exclude assets carrying a word that starts with them ("chair without arms"); in a
query of two or more words the head noun (last content word before `with/for/of/that`)
must be one of the asset's words, so an ask the library cannot answer ("traffic cone")
returns nothing rather than neighbours. The budget is counted with `catalog::tokens`, a conservative estimate (letter runs ⌈len/5⌉,
digit runs ⌈len/3⌉, other characters 1, a space before a letter free), never below the o200k
count on the 60-query sheet. When a reply would exceed it, fields are dropped in a fixed
order (surface and capacity, then triangles and poses, then mass), then lines. Property
test: 500 seeded queries over 400 synthetic entries with long ids never exceed it.

**Functional needs** (`assets/afford.rs`): plain language is read into tests on measured
affordances, and the remaining words stay search text. `something a child can sit on` → a
support patch 0.20–0.40 m high with nothing of the asset above it, short side ≥ 22 cm, on an
asset that rests as authored (adult 0.38–0.55 m, ≥ 30 cm; seat heights of EN 1729-1 sizes,
quoted from memory, and Neufert); `somewhere to lie down` → a patch ≥ 1.70 × 0.60 m at
0.15–0.80 m; `something to put a lamp on` → a patch 0.30–1.20 m (nearest 0.6 m first);
`holds 2 litres` → measured container capacity ≥ 2 L (closest capacity first);
`fits under a 0.7 m desk` → height ≤ 0.69 m (tallest first; the desk is not searched for);
`carry` → ≤ 23 kg (NIOSH 1991 load constant), `with one hand` → a grasp site and ≤ 5 kg,
`seat for two` → a seat patch ≥ 0.5 m long per person.
Without other words, assets whose catalogue words name things made for the need (chair,
stool, bed, table…) rank first, then by measured fit. The header states the reading:
`17 match something a child can sit on [seat 20-40cm]`.

One line reads: `chair_24 cm68x57x101 kg11 tris6k poses5 seat50` — alias (`<category>_<k>`,
accepted by every statement in place of the source id), upright box in cm, mass (always
estimated), thousands of triangles, stable resting poses, a support surface and its height
in cm, and `holds…L` for containers.

## 7. Placement by relation (reference card)

```text
world room 4x5m h=2.7m door=s[:offset[:width]]
world add <alias | id | "words"> as <name> [on floor|<item>|<item>.<surface>] [inside <item>]
          [against wall_n|wall_e|wall_s|wall_w|<item> [gap=1cm]] [facing <item|wall>]
          [near <item> [max=0.5m]] [centred] [row=N spacing=0.1m] [pose=p1] [seed=N]
world scatter <N> <alias | id | "words"> on|inside <target> [as <prefix>] [seed=N]
world drop <name> ; world room show ; world room check
world render <file.png> [hdri=<id>] [samples=N] [width=W] [focus=<item>] ; world save <file.blend>
```

Resolution (`assets/place.rs`): orientation from the default pose (kept when it is stable or
only rocks ≤ 10° onto a resting facet), else the most frequent stable pose; yaw from
`against` (back to the wall: front = inward normal), `facing`, or the support's long side.
Support from the target's measured surfaces (in world coordinates through the target's
pose). Fit checks give the limiting number: `does not fit: needs 1.80 m, largest gap is 1.10
m`, `needs 0.752 m height, headroom on bookcase.shelf_2 is 0.391 m`, `holds nothing`.
Candidate positions (2 cm grid or along the wall) are free when the rotated footprint hull
does not overlap another item's at an overlapping height and avoids door swing zones
(0.9 m deep). **The resting pose is computed, not simulated**: the item's convex hull is
dropped along gravity onto the support's exact geometry (vertical rays from every hull
vertex onto the owner's triangles, or the floor plane) to first contact, zero penetration;
the hull points within 1 mm of the surface form the contact polygon; the pose is statically
stable when the COM projects ≥ 5 mm inside it, the tipping angle is ≥ 5° and every contact's
slope is within the friction cone (tan θ ≤ μ of the item/support material pair). An item
whose contact band misses its COM on a level support (uneven legs) is tipped quasi-statically
about the contact edge nearest the COM until the next hull point touches, repeated until the
COM is over the contact (pivot fixed, ≤ 5° in total; `static, rocked 0.4 deg onto its base`). Only when the static test fails is the item simulated (convex hull, 2 mm above,
exact-triangle statics, earlier items fixed), and the reply says so with how far it moved and
why: `MOVED 3.1 mm, 2.0 deg while settling: centre of mass 4.4 mm inside its contact, tipping
angle 8.6 deg (needs 5 mm and 5 deg)`; the solver's vertical slop is then removed against the
exact surface (`snap`). Wall contact is exact by projection of the hull along the wall
normal. **Relations are positions, then checks**: `facing` turns the item towards the target
from each candidate position (not from the support's centre); a `row` is placed as one
block — the first member's slot is accepted only when every slot of the row is free, later
members sit exactly one pitch on or the statement is refused; `centred` accepts only
positions within 1 cm of the support's centre. Every relation is re-verified on the final
poses (`place::relation_errors`; facing ≤ 10°, row pitch and line ≤ 5 mm, back-to-wall gap
≤ 5 mm, front within 10° of the room, near ≤ max, centred ≤ 1 cm) and a violation refuses
the statement (`RELATION_VIOLATED …` with the numbers) — no warnings. The same checks run
in `world room check`, where support is measured against the owner's geometry (rays onto
its triangles), not against its surface record. It is verified — penetration with every item and the room ≤ 1 mm (vertex and voxel-solid depth,
both ways), resting on its support within 2 mm with the COM over it — or the statement is
refused and nothing changes. Scatter draws positions and yaws (quarter turns ± 15° to the
surface) from `Rng::stream(seed, …)`: same seed, same bytes.

## 8. Looks real

`world render` builds the scene in Blender through fixed bridge commands
(`assets.build`: room boxes with box-projected PBR material sets, each asset imported once
with Blender's own importer and instanced at `pose · offset`; `assets.render`: Cycles on the
CPU, the HDRI as world light, AgX, OIDN). No agent-written Python runs in Blender. Lighting
is HDRI-only through `assets.render`; `lighting.py` was not changed.

**Hand-off to the engine renderer** (`crates/forma-render`, not edited here): everything it
needs is in the sidecar — `materials[*]` (base colour, metallic, roughness factors; colour,
normal (OpenGL), metal-rough and occlusion map paths relative to
`$FORMA_ASSET_CACHE/models/<id>/`), the normalised mesh `<id>.mesh` (FAM1: f64 vertices, u32
triangles, asset frame) and `frame.offset` to map source UVs/meshes into the asset frame;
HDRIs are `$FORMA_ASSET_CACHE/hdris/<id>/<file>.hdr` (Poly Haven, 1k, equirectangular). A
renderer that reads glTF directly can use `main` + `frame` exactly as `assets.build` does.

## 9. Results (T37)

All raw outputs are in `docs/world/evidence/assets/`. Machine: 4 CPU cores, no GPU (Cycles
ran on the CPU). Token counts name their tokenizer: o200k via `tiktoken`.

### 9.1 Fetch and ingest (`ingest/ingest_summary.json`, `ingest/ingest_table.csv`, `ingest/mass_split.json`)

| | |
|---|---|
| Pinned | 615 models in 62 categories (Poly Haven 417, GSO 95, ABO 103), 32 HDRIs, 66 PBR sets |
| Bytes | 2.78 GB (models 2.45 GB, materials 278 MB, HDRIs 52 MB), all 1k textures |
| Ingested | **615 / 615, 0 crashes, 0 errors** (ingest v14, 4 threads, 317 s; v14 only fixes the order of tied parts — every verdict and count equal to v13, on which §9.4 ran) |
| Time per asset | median 1.04 s, p95 4.4 s, max 87 s (a 6 M-triangle sapling) |
| Scale verdicts | 555 ok, 13 wrong_scale, 9 suspect, 38 no_evidence; 27 sets — never changed (gate in §9.8) |
| Published dimensions | 468 of 520 within 1 mm — **by construction**: ABO `3dmodels.csv` extents and Poly Haven `dimensions` are computed from the same model file, so this detects stale metadata (16 differ by > 5 %), not a wrong model |
| Volume | 178 exact (closed, non-overlapping), 263 voxel solid, 1 holes filled, **173 unknown** (open shells that do not close: interval from shell to hull) |
| Default pose | stable for 485 (408 by the static test alone); ≤ 10° (rocks onto a resting facet) for 525 |
| Facts | support surfaces on 408, containers on 99, grasp regions on 224 |
| Mass vs ABO product weights (n = 91) | median ratio 1.27; 46 % within ×1.5, 71 % within ×2 — **tuned in-sample**: the density priors were written while these weights were in the lock (the first priors gave 1.99 / 48 %). Real split (`mass_split.py`, halves by hash): a per-category correction fitted on one half takes the other half from 72 % to 76 % within ×2 (n = 54) and from 70 % to 70 % (n = 37); a held-out check needs weights the priors never saw |

### 9.2 Independent spot check in Blender (`spotcheck/`)

30 assets (every 20th id: all three sources), Blender's own importer and bounding box, and
Blender's rigid-body solver (Bullet, convex hull, its own centre of mass, 72 frames).

| Gate | Result |
|---|---|
| Dimensions within 1 mm | **30 / 30**; largest difference 0.005 mm (f32 storage in the files), frame origin within 0.003 mm |
| Resting pose agreement (both stable or both not, 2° tolerance) | **30 / 30** (26 / 30 before the static test) |
| Default pose against the verifier's MuJoCo drops (40 assets, `spotcheck/mujoco_default_agreement.json`) | **37 / 40** (31 / 40 audited) |

The four Blender disagreements were light, flat-based objects the solver left rocking 3–6°;
they are now confirmed statically (centre of mass ≥ 5 mm inside the contact polygon and a
tipping angle ≥ 5°) and never simulated. Seven of the verifier's eight false "unstable"
defaults are stable now; the eighth, a picture frame on a 4 mm edge, stays unstable by the
5 mm rule. Two new disagreements with MuJoCo: a scanned football and an onion that rest on a
small flat facet by the static test and roll 5–10° in MuJoCo. Drop shares come from 12
drops (± 0.14 per pose) and are a coarse estimate, not probabilities to quote.

### 9.3 Search (`search/search_sheet.csv`, `search/search_summary.json`)

60 fixed queries; top 5 of each written to the sheet with an empty "relevant" column for the
lead. Not graded by the builder.

| | |
|---|---|
| Replies over 120 tokens (o200k) | **0 / 60**; max 114, mean 97 (12 functional asks: 0 / 12, max 115) |
| Engine estimate below the real o200k count | 0 / 72 |
| Queries with no result | 1 (`teapot`: the library's only teapot is part of a tea set, filed as tableware without the word) |
| Property test (500 random queries, 400 synthetic entries, long ids) | no reply over budget |

The first version fit 120 in the crate's characters/4 unit but measured 182 o200k tokens on
average (max 235): ids like `abo_b074kkxlk1` and spaces before numbers are expensive. It now
names assets by alias (`shelving_3`), writes units before numbers (`kg30 tris3k poses6`), and
budgets with a calibrated conservative estimate.

**Relevance, scored with the verifier's rules** (`search_rescore.py` → `search/rescore/`: an
asset counts as relevant when the verifier labelled it so or it is in the verifier's
rule-defined pool; not re-labelled by hand; both runs scored the same way):

| Query set | Before (audited results) | Now |
|---|---|---|
| Verifier's 60 (synonyms, negations, functional, multi-constraint) | P@1 0.754, P@5 0.536 | P@1 **0.754**, P@5 **0.552** |
| Builder's 60 | — | P@1 0.932, P@5 0.684 |
| Asks with no answer in the library (3) returning nothing | 0 / 3 | 0 / 3 |

Small gain only. Still failing: "something to sit on for a child" (a dining set with
benches and sofas first: the seat test is measured, the ranking prefers names), "chair
without arms" (armless chairs carry `arm…` words in their tags and are excluded with the
armchairs), "drinking glass", "baking tin", "telephone", "toy car", "glass vase" and
"traffic cone" (the head noun matches a tag or a synonym, so they are not empty). Functional
asks and negation are next slice item (c).

### 9.4 Placement (`placement/summary.json`, `placement/placements.json`, `dyn_repro/cases.json`)

31 seeded scenes (`place_bench.py --seed 1`), 555 statements through the agent surface,
**503 placed items** re-verified at the end by `world room check`. Library: ingest v13.

| Gate | Result (audited revision in brackets) |
|---|---|
| Interpenetration > 1 mm | **0 / 503**, max 0.013 mm (0 / 501, max 0.59) |
| Unsupported (support measured on the owner's geometry) | **0 / 503**, max gap 0.0 mm (0 / 501 by the old surface-record check; the verifier found 3 floating) |
| Relations violated on the final poses (facing, row, centred, near, against) | **0 / 503** — violations now refuse the statement |
| Back-to-wall gap error ≤ 5 mm (199 `against` items) | **0 / 199 exceed**, max 0.0 mm (34 / 216, max 111 mm) |
| Drift from the resolved pose ≤ 5 mm | **3 / 503 exceed**, median 0.0 mm, p95 0.07 mm, max 47 mm (112 / 501, max 116 mm) |
| Simulated at all | 22 / 503 (statically unstable); every one reports how far it moved and why |
| Constructed impossible cases refused with the pre-stated code | 9 / 10 (unchanged; "sofa on a mug" is `NO_SURFACE`) |

The three that moved more than 5 mm are statically unstable and say so: a figurine dropped
into a wicker basket and into a waste basket (centre of mass 5–12 mm outside its contact on
the basket's curved floor) and a jug on a table top (28 mm outside: the jug's as-authored
pose leans). `dyn_repro.py` extracted each as the shortest statement list (room, support
chain, statement) and replayed it in a fresh session: one reproduces alone (the figurine in
the wicker basket, 18 mm), two only move with their full scene's earlier items present.
They are for the `dyn` track (`dyn_repro/cases.json`).

**Independent re-check** with the verifier's own tool (`verify/verify_scenes.py`: trimesh,
FCL, own loader and centre of mass; `placement/verifier_scene_check*.json`) on the same 503
items: 0 unsupported, 0 gaps > 3 mm, 0 in door zones, 0 violations of against (gap, front),
facing, near, row (spacing, line), centred or on/inside; 31 items rest tilted > 5° (their
chosen resting pose). It reports **2 penetrations**: the same binoculars asset on two table
tops, 16.8 and 39.6 mm. Measured directly (`ph_binoculars` in scene 13): its lowest vertex is
0.0000 mm above the flat table top and no vertex of the 15,412 near the top is below it, so
I read these as the closest-face sign test misfiring on the asset's open strap ribbon, not a
penetration — confidence moderate; the verifier should judge.

127 of 555 statements were refused: 68 `UNKNOWN_TARGET` cascades, 22 `DOES_NOT_FIT`, 20
`NO_FREE_SPOT` (rows that no longer split into scattered members land here), 5
`NO_HEADROOM`, 5 `PENETRATES`, 4 `UNSUPPORTED`, 3 `NO_SURFACE`. Median statement 1.3 s.
Verifier's tests: `facing_turns_each_item_towards_its_target` and
`a_row_keeps_its_spacing_or_is_refused` pass.

### 9.5 Referee and room trial (`referee/`, `room_trial/`)

Referee controls: **8 / 8** of the builder's and **8 / 8** of the verifier's
(`referee/referee_controls_verify.json`; 6 / 8 audited). Fixed after the audit: the door
zone is checked for every part below the door's height (2.0 m unless the brief says
otherwise — the old test sat inside the walkway loop and skipped parts above 1.8 m); a body
wholly inside a closed solid (a crate shut in a cabinet) is reported (`enclosed`, and as a
penetration); the brief's **relations** are checked (`on`, `inside`, `against_wall`,
`near`, `facing` with the front as local −Y); and the size ranges in the briefs come from
cited sources or stated estimates (`src` per role), not from the engine's priors.

**Arm packages** (`room_trial/README.md`): both arms get the same `models/`, `hdris/`,
`materials/` and `published_metadata.json` (each source's name, categories, published
dimensions with their axis note, ABO listing dimensions, tags, licence, path); neither gets
listing weights or the lock file; the engine arm additionally has the engine's measurements
through `ask`/`world`, which is what is under test.

**Replay** (`room_trial/replay/`): the three dry-run rooms' final statements, replayed
unchanged on the current engine, are all accepted and all three are **valid** under the new
referee (relations included: the kitchen chairs now face the table — the audited run had
them 53–128° off).

Dry run of the engine arm by the builder (biased: I know the system and the aliases; a fresh
agent will need more calls). Times include one Cycles render per room (~90 s at 64 spp,
1200 px) and ran while the placement bench used a core.

| Brief | Tool calls (ask / world) | Refused calls | Tokens in / out (o200k) | Wall time | Referee |
|---|---|---|---|---|---|
| Office 4 × 5 m | 11 (2 / 9) | 8 | 2,155 / 4,827 | 207 s | **valid**, 18 objects |
| Kitchen-diner 3.5 × 4.5 m | 6 (2 / 4) | 3 | 1,078 / 3,426 | 168 s | 16 objects; **1 flag**: a chair's bounding box touches the door zone (the engine keeps its hull out; the referee tests triangle bounding boxes) |
| Workshop 3 × 3 m | 5 (2 / 3) | 2 | 662 / 2,554 | 146 s | **valid**, 16 objects |

Refusals were real: a full cabinet top, a bowl holding one fruit only, vases that the solver
leaves rocking on a shelf, a crate that did not settle flat, and — during the office run —
engine faults found and fixed (double-sided shelf faces read as penetration; an item left
tilted on one edge passing the support check). A failed patch applies nothing, so each retry
resends the whole room; one call per room is the floor.

Pictures: `room_trial/{office,kitchen_diner,workshop}.jpg` (Cycles, HDRI, the assets' own
PBR maps), `asset_sheet_24.jpg` (measured box and mass under each asset, drawn from the
sidecar), `dressing_seeds_1_2_3.jpg` (`scatter 10 "tableware" on table seed=1|2|3`, settled).

### 9.6 Knowledge for world checks (`assets/priors.json`, `priors/holdout.json`)

`bench/world/assets/priors_build.py` writes `crates/forma-world/src/assets/priors.json`
(embedded; `assets::priors::knowledge()`, `category_prior`, `asset_prior`, `dims_outside`).
Per category (62): length / width / height 90 % ranges (log-normal prediction interval
`exp(m ± t₀.₉₅,ₙ₋₁ · s · √(1 + 1/n))` over the measured library, with n), mass and bulk density
from published listing weights where n ≥ 3 (ABO, 91 assets with a weight), the share of the
category that rests as authored (up), the distribution of measured fronts, the support
relation and room types (stated as a convention: the category's definition), and a test load
where a standard was checked (EN 527-2 desks and EN 12521 tables: 1000 N vertical static,
both from CATAS summaries; BIFMA X5.1 back 667 N functional — BIFMA states there is no
load-rating method; shelf loads left empty: not confirmed). The older load notes in
`priors.rs` (e.g. "BIFMA X5.1 2225 N seat") were written from memory and were **not**
confirmed by this check. Per asset (615): measured dims, mass with a range (listing weight,
or the estimate divided by the 95th/5th percentile of estimate ÷ listing over n = 91),
measured front, whether the as-authored pose rests.

Held-out gate (split by `sha256(id)[0] mod 2`; ranges from one half, tested on the other):

| Train half | Dims coverage (gate 85–95 %) | Mass (listings) | Bulk density |
|---|---|---|---|
| 0 → 1 | **88.4 %** (721 / 816) | 66.7 % (12 / 18) | 88.9 % (16 / 18) |
| 1 → 0 | **90.8 %** (722 / 795) | 100 % (25 / 25) | 96.0 % (24 / 25) |

Dims meet the gate both ways. Mass and density from listings rest on n = 18–25 test values
and 3–8 per category: not a reliable calibration either way. Values from categories with
fewer than 3 training assets have no range and are not counted (141 and 93 values).

### 9.7 Front direction (`front/LABELS.md`, `front/labels.json`, `front/finder_vs_labels.json`)

100 assets (every k-th id), five pictures each (`front_labels.py`), labelled blind by the
builder against a convention written first (`LABELS.md`); the finder (ingest v9) was fixed
before labelling and not changed after.

| | Shape-only finder | Source convention (−Y) |
|---|---|---|
| Assets with a front (38) | 27 right | **38 right** |
| Assets with no front (62) | 21 say `none` | (always says −Y) |
| All 100 | **48 right — error 52 %** | — |

The finder over-assigns fronts to round and loose objects (bowls, tools, sets: 41 of 62)
and misses 11 of 38 real fronts (appliances, frames, boxes, a nightstand, a ukulele). The source convention held on every fronted asset
here (and on 41 of 44 in the verifier's check), so `frame.front` stays the source's and
`frame.front_measured` is only a flag for disagreement. Labels by one person (the builder),
confidence noted per row.

### 9.8 Scale verdict gate (`scale/gate.json`, `scale/gate_blind2.json`, `scale/labels*.json`)

Gate: `wrong_scale` precision ≥ 0.9 and recall ≥ 0.9, factor right ≥ 0.9 when named, on the
verifier's cases and on ≥ 150 labelled assets not tuned on. Truly mis-scaled = more than
×1.5 off the reference (verifier) or visibly so against a 10 cm checker and a 1.80 m
figure (`scale_sheet.py`, labels made on pictures that show only the id).

| Set | n | Mis-scaled | Flagged right | False flags | Precision | Recall | Factor right / named |
|---|---|---|---|---|---|---|---|
| A — verifier's cases (reference sample + picture-judged cases, 7 references the verifier set aside left out) | 167 | 9 | 9 | 0 | **1.00** | **1.00** | 1 / 1 checkable |
| B1 — first blind sample (152, hash rule) | 152 | 2 | 2 | 0 | 1.00 | 1.00 | 1 / 1 |
| B2 — second blind sample (153, labelled after the code was frozen, never tuned on) | 153 | 2 | 2 | 0 | **1.00** | **1.00** | 1 / 1 |

What this does and does not show, plainly: A was used while fixing the verdict (its false
flags drove the set, head-noun, plural and printed-size fixes) and B1 too (two of its false
flags); only **B2 is clean**. B2 contains just 2 mis-scaled assets, and both (a 2 m
succulent, a 0.30 m rubber duck) were already known from the verifier's report when the noun
rows for them were written; B2's strong result is therefore the **0 false flags among 151
plausible assets**, and recall is shown on 2 + 9 known cases, not on unseen ones. Where
evidence is thin the verdict says `no_evidence` (38) or `suspect` (9) instead of guessing.
Factors named: 3 (fir sapling ×0.1, steel shelves ×0.1, rubber duck ×0.3048 — the last is the
ratio that fits, not a claim that it was authored in feet).

## 10. Limits

- **What scans cannot give.** No articulation (doors and drawers are solid), no interior
  (a closed cabinet is a box), no true mass (every mass is a prior; the ABO check measures
  how wrong), no material identity beyond texture names; the front is the source's
  convention (the shape-only finder is wrong on 52 % of 100 labelled assets, §9.7).
- **Mass and inertia** assume uniform density over the solid; the shell cap fixes the total
  mass of board furniture but the inertia keeps the solid distribution.
- **Open, thin scans**: 173 volumes are `unknown` with the interval shell…hull (often ×5
  wide); their masses come from the wall-thickness cap where the category has one and are
  otherwise as uncertain as the interval.
- **Handles** are counted (loops), not located; grasp regions are whole-object only.
- **LODs** are vertex clustering, visibly crude at 6 %; errors are reported per level.
- **Placement**: furniture is placed upright on the floor or a measured surface; no hanging
  (wall art, ceiling lights), no stacking on soft surfaces, no packing optimisation; earlier
  items stay fixed while later ones settle; settling uses the convex hull, so concave items
  (a chair's under-seat space) cannot receive other items inside that concavity.
- **Search** is lexical (no synonyms beyond the category table, no embeddings); no individual
  books exist in the no-account sources used.
- **Front**: `against` and `facing` assume the source's front (right on 38 / 38 fronted
  assets in the labelled sample, 41 / 44 in the verifier's).
- **Aliases** (`chair_24`) are numbered within the current library; adding assets can
  renumber them. Scenes store the resolved source id, so placed items never change.
- **Simulation only when unstable**: items whose geometric rest is not statically stable
  (§7) are still simulated and can move; how far and why is in the reply, and their
  relations must still hold or the statement is refused. Residual cases go to the `dyn` track
  as reproducer scenes (§9.4).
- **Scale verdict**: recall is shown on known cases only (§9.8); the noun table covers 57
  kinds of object; a verdict on an object outside it rests on its category's range.
- **Search relevance**: P@1 0.75 / P@5 0.55 on the verifier's 60 realistic asks (§9.3);
  negation and functional asks are weak.

## 11. Next slice

1. Search relevance (next-slice item c): negation by attribute (armrests measured, not
   words), functional asks ranked by measured fit first, synonyms across categories; graded
   on the verifier's 60 and a fresh labelled set.
2. Front direction from shape that beats the source convention (today 48 % vs 100 % on the
   labelled sample), or a learned front from pictures, before `facing` relies on it.
3. Recall of the scale verdict on unseen mis-scales: more noun rows from cited sources, and a
   labelled set that contains more than two mis-scaled assets.
4. Articulated assets (PartNet-Mobility/GAPartNet), wall/ceiling mounts, re-settling earlier
   items; the `dyn` reproducers (§9.4).

## 12. Conditions from the independent verification (`evidence/assets/VERIFY.md`)

| # | Condition | State |
|---|---|---|
| 2 | Placement correctness: facing, rows, support on geometry, relations re-verified, violations fail | done — verifier's two placement tests pass; 503 placements: 0 unsupported, 0 relation violations, 0 penetrations > 1 mm by the engine, 2 by the verifier's tool that I read as false (§9.4) |
| 1 | Scale verdict from independent evidence, sets, unit ratios; gate P ≥ 0.9, R ≥ 0.9, factor ≥ 0.9 | met on the verifier's cases (9/9, 0 false) and a clean blind sample (2/2, 0 false in 151) — recall only on known cases (§9.8) |
| 3 | Open-scan volume bound that bounds | done — verifier's test passes; 173 volumes now `unknown` with an interval |
| 4 | Default poses that stand are stable | 7 of 8 fixed; MuJoCo agreement 37/40; picture frame on a 4 mm edge still unstable by rule |
| 6 | Words and consistency: in-sample mass, door height, empty query, scaled asset sheet, referee relations and independent sizes, equal arm packages | done (§9.1, §9.3, §9.5, `asset_sheet_24.jpg`) |
| 5 | Missing upholstered seats, cubbies, spurious surfaces and handles, search relevance | partly: `ph_modern_arm_chair_01` seat found (0.54 m, 0.31 m²), `abo_b07124wch8` seat still missing, bottom cubbies still missing; the round coffee table's 9 cm frame "shelf" and the cake pan's rim are gone, the gothic table's recessed top reads 1.52 m² (was 0.086); handle loops on furniture removed; search P@1 0.754 then; this round see §13 (verifier 60: 0.877; fresh held-out 0.807) |


## 13. Round 3: search on held-out queries, usable surfaces, front direction, scale recall

Every number below comes from a command in this section; the evidence paths are under
`docs/world/evidence/assets/`.

### 13.1 Search (`search/rescore_r2/`, `search/fresh/`, `bench/world/assets/search_fresh/`)

Held-out discipline: the verifier's 60 queries were split by `sha256(query)[0] % 2`; fixes
were made on the dev half. The test half's misses had been read once before this round (to
classify causes), so it is no longer fully clean. A **fresh set** of 60 queries was written
and committed (`search_fresh/queries.txt`, commits a17ad69 and the next) before any change of
this round was run, and its relevance pools (`pools.py`, rules on category, name and measured
size) were committed before the search ran on it.

| Set | Before (P@1 / P@5) | After ranking fixes | After size words + functional phrasing |
|---|---|---|---|
| verifier 60, dev half (31 scored) | 0.935 / 0.877 | 0.935 / 0.877 | 0.935 / 0.877 |
| verifier 60, test half (26 scored) | 0.731 / 0.710 | 0.808 / 0.742 | 0.808 / 0.742 |
| verifier 60, all | 0.842 / 0.801 | 0.877 / 0.816 | 0.877 / 0.816 |
| builder 60 | 0.915 / 0.837 | 0.949 / 0.860 | 0.949 / 0.860 |
| **fresh 60 (clean)** | 0.789 / 0.769 | **0.807 / 0.790** | 0.825 / 0.818 (not clean: causes read on this set) |

The clean held-out number is **P@1 0.807, P@5 0.790**: below the 0.9 / 0.8 target.

Changes (general rules, none keyed to a query): multi-word names rewritten before parsing
("chest of drawers" → dresser, "bedside table" → nightstand); the head noun naming the
entry's category ranks before modifier matches ("wooden chair" no longer returns wooden
stools); query modifiers found in the entry's own name rank before modifiers found only in
source tags (tags are loose: a lemon tagged "vegetable", a cloth sofa tagged "leather");
dictionary sub-types tested on measured shape (wardrobe ≥ 1.5 m tall, nightstand ≤ 0.8 m,
sideboard wider than tall, loveseat ≤ 1.9 m long …); a seat "for k people" ranked by seat
length nearest 0.675 m × k (Neufert, 0.6–0.75 m per person); the relative cutoff taken from
the best score in the list, not the first. Then: size words (small/large/tall/low) against
the median of the entry's own category; "somewhere to put a lamp" read as put-on;
"carry water" as a container that holds ≥ 0.5 l.

Misses left on the fresh set, by cause (P@1 misses after the ranking fixes, 10 of 57
scored): attribute within the right category 6 (kitchen table → a chest-like table, frying
pan → cake pan, power drill → drill press, leather armchair, ceramic bowl, houseplant → an
ice-plant ground cover); size words 2 (small box, low
shelf; fixed afterwards); functional phrasing 2 (put a lamp on, carry water; the first fixed
afterwards); answerless queries that return results 3 of 3 (alarm clock, glass vase, red
chair: colour and material are not measured, so the engine cannot say "none").

### 13.2 Usable surfaces on furniture (`surfaces/LABELS.md`, `surfaces/labels.json`, `surfaces/score.json`)

All 148 assets of the 14 furniture categories, labelled from four views each
(`surface_labels.py render`, id-only captions) with the convention written first. Scored
after one general fix (counter and bar stool seats above 0.65 m were named `top`; seats now
0.25–0.90 m on stools, ingest v15):

| Kind | Truth | Found | Recall | Precision | Recall, open containers counted as places |
|---|---|---|---|---|---|
| seat | 65 | 56 | 0.862 (was 0.785) | 1.00 | 0.862 |
| top | 100 | 97 | 0.970 | 0.758 | 1.000 |
| shelf levels | 73 | 63 | 0.863 | 0.724 | 0.973 |
| compartments (cubbies) | 79 | 68 | 0.861 | 0.607 | 0.962 |

Shelving: 44/44 levels, 49/50 compartments. Misses: chair seats (5 of 26: barber chair,
lounge chair, Chinese armchair, a mis-scaled 2.27 m wooden chair, an upholstered armchair
whose seat is too domed); open boxes and rimmed trays named `inside` rather than as a level
(lift-top coffee tables, nightstand niches with a lip, cart trays) — counted as places in
the last column; benches of a picnic table (category dining_table names no seat).
Precision is lower because arm and backrest tops of chairs and sofas are reported as `top`
and the labels do not count them.

### 13.3 Front direction (`front/labels2.json`, `front/v2_vs_labels.json`, `front_score.py`)

v2 (shape + function cues: backrest/headboard, heel/toe, open side; categories without a
front answer `none`) was frozen before the second 100 were labelled.

| | dev 100 | held-out 100 | all 200 |
|---|---|---|---|
| v1 (shape only) exact | 48 | 46 | 94 |
| **v2 exact** | 72 | **78** | **150** |
| assets with a front: v1 / v2 right | 27 / 18 of 38 | 20 / 18 of 36 | 47 / 36 of 74 |
| assets without a front: v2 says none | 54 of 62 | 60 of 64 | 114 of 126 |
| v2 high confidence: right | 71 of 95 | 72 of 89 | 143 of 184 |
| v2 low confidence (a flag): right | 1 of 5 | 6 of 11 | 7 of 16 |
| v2 wrong direction at high confidence | 10 | 5 | 15 |

v2's gain is in saying `none`; on assets that do have a front it is worse than v1 (36 vs
47 of 74), mostly toys, figurines, boxed products and signs whose category is treated as
frontless (21 of the 38 misses), and flat things (TVs, clocks, frames) where the more-open
side is the back. `facing` should keep treating v2's direction as advisory.

### 13.4 Scale (`scale/planted.json`, `scale/labels3.json`, `scale/gate_blind3.json`)

Planted errors (every asset scaled by each factor, verdict re-run): share flagged
`wrong_scale` (and with `suspect`), by category size:

| Factor | thin (< 5 assets, n 28) | 5–14 assets (n 231) | 15+ assets (n 296) |
|---|---|---|---|
| ×0.001 | 0.96 / 0.96 | 0.98 / 1.00 | 0.98 / 1.00 |
| ×0.01 | 0.96 / 0.96 | 0.97 / 0.99 | 0.95 / 0.98 |
| ×0.1 | 0.75 / 0.86 | 0.86 / 0.95 | 0.62 / 0.75 |
| ×1/2.54 | 0.43 / 0.46 | 0.30 / 0.42 | 0.18 / 0.24 |
| ×2.54 | 0.61 / 0.64 | 0.41 / 0.58 | 0.33 / 0.38 |
| ×10 | 0.86 / 0.89 | 0.87 / 0.96 | 0.59 / 0.70 |
| ×25.4 | 0.82 / 0.89 | 0.96 / 1.00 | 0.77 / 0.84 |
| ×100, ×1000 | 0.96 | 0.97–0.98 / 1.00 | 0.94–0.98 / 0.97–1.00 |

Factor named and right when named: 1814 of 1983 (0.915). Thin categories are not the weak
spot; the large mixed categories (electronics, toy, plant, outdoor props) are, at ×10 and
×0.1, because their peer range spans orders of magnitude and only a noun or listing bounds
them. Inch and foot factors (×2.54, ×0.3937, ×3.28, ×0.3048) are caught 18–61 %.

Third blind sample (153 assets, `sha256(id)[0] % 4 == 0`, labelled on pictures before the
frozen verdict was run): raw P 0.20 (1/5), R 1.0 (1/1). Every disagreement was re-checked
against the measured size and a cited reference: three of the four "false flags" were
labeller errors (a 4.49 m commode, 21.4 m shelving, a 0.45 m American football; the figure
is out of frame on large assets), one is a real false flag (a pendant listing that
includes its cord). Adjudicated: P 0.80 (4/5), R 1.0 (4/4). Picture labels miss what the
labeller cannot see; the planted table is the clean recall measure.
