# Assets: real, measured objects an agent can find and place in one line

Slice 1 of the asset track. An agent finds a real scanned or authored object by words and
numbers, knows its true size, mass, resting poses and where things can be put on it, and
places it by a relation — without looking at a picture. Everything here was run on this
machine (4 CPU cores, no GPU); numbers come from the commands named next to them, and the
raw outputs are in `docs/world/evidence/assets/`.

| Part | Where |
|---|---|
| Fetch and cache (pinned list, sha256) | `bench/world/assets/fetch.py`, `assets.lock.json` |
| Ingest and measured facts | `crates/forma-world/src/assets/{source,facts,voxel,rest,lod,priors,record,ingest}.rs` |
| Catalogue and search | `assets/catalog.rs` |
| Scenes and placement by relation | `assets/{scene,place,body}.rs`, statements in `assets/surface.rs` |
| Cycles + HDRI finals | `blender/forma_bridge/assets.py` (fixed JSON commands) |
| Tests | `crates/forma-world/tests/assets_{facts,search,place}.rs` (synthetic fixtures, no network) |
| T37 benches and referee | `bench/world/assets/{spotcheck,place_bench,search_sheet,ingest_report,referee,referee_controls,pictures}.py`, `room_trial/` |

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

**Units and scale.** Never changed. The height (furniture) or largest extent (objects) is
judged against a category range (`assets/priors.rs`: Neufert *Architects' Data*; Panero &
Zelnik *Human Dimension & Interior Space*; ANSI/BIFMA X5.1, X5.5, X5.9; for small objects a
stated engineering estimate). Verdicts: `ok`, `borderline` (within ±50 %), `wrong_scale`
(a unit factor — mm, cm, inch, dm, feet, 10× — brings it into range; the one closest to the
range's centre is named), `out_of_prior`. Where the publisher states dimensions they are
compared too (`SOURCE_DIMS_DISAGREE` when > 5 %).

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
| `dims` | `aabb` (x, y, z), upright `obb` (long, short, height) and its yaw, published dimensions and the largest difference (mm) |
| `scale` | verdict, dimension used, measured value, range, likely factor and cause, source of the range |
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
| Volume | closed, non-overlapping mesh → polyhedral integrals; otherwise a voxel solid (edge `L/128`, closing radius 2 voxels, surface voxels at half weight); open shells without a basin → the collision proxy's convex parts (capped by the hull) | exact; voxel ± h³·(½·surface + closing-filled voxels); convex parts: the range down to the shell-only volume |
| Mass | `ρ · min(V, A/2 · t)`, ρ and wall t per category or a name hint (cardboard, cushion…) | always `estimated:DENSITY_PRIOR`; measured against ABO product weights (§9) |
| COM, inertia | same integrals / voxels at uniform density, scaled to the mass | follows the volume method |
| Resting poses | hull facets with COM margin > 1 mm and the as-authored pose. **Static test first** (no simulation): hull points within 1 mm of the floor span the contact polygon; stable when the COM projects ≥ 5 mm inside it *and* the tipping angle atan(margin / COM height) ≥ 5° (`static:margin=…,tip_deg=…`). Only poses that fail it are confirmed by a Rapier settle (convex hull on a static floor, 1° perturbed start, `settle_profile`) to ≤ 2° tilt; plus 12 seeded drops clustered by facet (curved resting regions merged within 20°: `rolls`) | `static` exact for a rigid body on a plane; agrees with Blender's rigid-body solver on 30 of 30 (§9.2) |
| Front direction | shape only, never the source axes (`assets/front.rs`): mirror IoU of the solid voxels across the two vertical centre planes picks the left–right axis (when one is ≥ 0.03 better); along the other axis, horizontal rays into the silhouette measure the access depth from each side (seat space, open shelves, knee space, handles); the more open side is the front when it beats the opposite by ≥ 2 % of the extent, else `none` | error rate against 100 picture labels in §9.7 |
| Support surfaces | vertical ray stacks on a grid (`c = extent/96`, 2–20 mm): every up-facing hit (≤ 15°) with ≥ 3 mm clearance above, merged by 4-neighbour continuity within 6 mm; kept when ≥ 4×4 cm, ≥ 2 % of the footprint, RMS ≤ 1 cm, short side ≥ 3 cm, headroom ≥ 3 cm, and not sealed inside the solid (shelves behind doors); outline through cell centres | heights to the grid cell / ray precision (synthetic shelf: 0.02 m found at 0.020; table top 0.75 ± 1 mm) |
| Containers | liquid fill on the voxel grid: priority flood from the sides and bottom; an air voxel holds liquid when its spill level is above it | under-estimate ≤ opening area × h (stated per container) |
| Grasp | `whole` when an OBB side ≤ 8.5 cm (Garrett 1971 grip breadth) for portable items; `loop` = tunnels of the voxel solid (β1 = components − Euler characteristic) | location of loops not resolved |
| Collision proxy | hull when it inflates ≤ 15 %, else VHACD (resolution 64, ≤ 32 parts) | out error (proxy beyond mesh) and in error (mesh beyond proxy) measured |
| LOD | vertex clustering to 25 % and 6 % of triangles | two-sided vertex-sampled Hausdorff, max and mean |

**Settling physics, measured.** The engine's `accurate` profile (contacts 60/120 Hz) made a
0.49 kg lamp on a level base creep 7.2° in 3 s without ever sleeping; with the solver's
default contact stiffness (30/60 Hz) it stays within 0.02° from an exact start. Asset
settles therefore use `rest::settle_profile` (dt 1/240 s, 4 substeps, 30/60 Hz). A VHACD
proxy rocked objects that rest flat; on a plane the contact is a hull facet, so the hull is
used for settling. Confirmations start 1° off (seeded axis) so unstable equilibria fall. A
residual creep remains for some light objects (§9.2, §9.4) — the main open problem of this
slice.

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
Zero-score assets are dropped when the query has words. The budget is counted with `catalog::tokens`, a conservative estimate (letter runs ⌈len/5⌉,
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
`carry` → ≤ 23 kg (NIOSH 1991 load constant), `with one hand` → a grasp site and ≤ 5 kg.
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
normal. It is verified — penetration with every item and the room ≤ 1 mm (vertex and voxel-solid depth,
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

### 9.1 Fetch and ingest (`ingest/ingest_summary.json`, `ingest/ingest_table.csv`)

| | |
|---|---|
| Pinned | 615 models in 62 categories (Poly Haven 417, GSO 95, ABO 103), 32 HDRIs, 66 PBR sets |
| Bytes | 2.78 GB (models 2.45 GB, materials 278 MB, HDRIs 52 MB), all 1k textures |
| Ingested | **615 / 615, 0 crashes, 0 errors** (ingest v7, 4 threads, 221 s) |
| Time per asset | median 0.97 s, p95 3.2 s, max 48 s (a 6 M-triangle sapling) |
| Scale verdicts | 534 ok, 58 borderline, 20 wrong_scale, 3 out_of_prior — never changed |
| Published dimensions | 468 of 520 within 1 mm; 16 differ by > 5 % (`SOURCE_DIMS_DISAGREE`), e.g. `ph_steel_frame_shelves_01`: the published glTF is 21.4 m tall, the publisher states 2.14 m (×0.1) |
| Volume | 178 exact (closed, non-overlapping), 263 voxel solid, 174 convex-part proxy (open shells) |
| Default pose | stable (≤ 2°) for 439; ≤ 10° (rocks onto a resting facet) for 517 |
| Facts | support surfaces on 421, containers on 99, grasp regions on 227 |
| Mass vs ABO product weights (n = 91, not used by ingest) | median ratio 1.27; 46 % within ×1.5, 71 % within ×2 (listing weights may include packaging) |

Most `wrong_scale` flags are sets published as one asset (a tea set 0.92 m wide, a bunch of
bananas, a candleholder pair) — correct as "not one object of this size", and the reason
the verdict is reported rather than fixed.

### 9.2 Independent spot check in Blender (`spotcheck/`)

30 assets (every 20th id: all three sources), Blender's own importer and bounding box, and
Blender's rigid-body solver (Bullet, convex hull, its own centre of mass, 72 frames).

| Gate | Result |
|---|---|
| Dimensions within 1 mm | **30 / 30**; largest difference 0.005 mm (f32 storage in the files), frame origin within 0.003 mm |
| Resting pose agreement (both stable or both not, 2° tolerance) | **26 / 30** |

The four disagreements are light, flat-based objects (two ABO vases/appliances, a lamp, a
propane torch) that the engine leaves rocking 3–6° where Bullet rests at 0°. Diagnosis,
measured: the solver's contact creep (§5) — with the engine's stiff `accurate` contacts a
level 0.49 kg lamp crept 7.2°; the softer settle profile fixed it unperturbed but not with
the 1° perturbation that unstable equilibria require (without the perturbation a light bulb
balanced on its tip; with it, it falls, as in Blender). Not closed here; what would close it:
a resting-contact treatment in the physics core (the `dyn` track) or sleeping on confirmed
quasi-static equilibrium.

### 9.3 Search (`search/search_sheet.csv`, `search/search_summary.json`)

60 fixed queries; top 5 of each written to the sheet with an empty "relevant" column for the
lead. Not graded by the builder.

| | |
|---|---|
| Replies over 120 tokens (o200k) | **0 / 60**; max 116, mean 98 |
| Engine estimate below the real o200k count | 0 / 60 |
| Queries with no result | 1 (`clock where size<0.3m`: the clocks in the library are larger) |
| Property test (500 random queries, 400 synthetic entries, long ids) | no reply over budget |

The first version fit 120 in the crate's characters/4 unit but measured 182 o200k tokens on
average (max 235): ids like `abo_b074kkxlk1` and spaces before numbers are expensive. It now
names assets by alias (`shelving_3`), writes units before numbers (`kg30 tris3k poses6`), and
budgets with a calibrated conservative estimate.

### 9.4 Placement (`placement/summary.json`)

35 seeded scenes (`place_bench.py --seed 1`), 633 statements through the agent surface,
**501 placed items** re-verified at the end by `world room check`. Library: ingest v6 (v7 only drops shelves inside closed compartments from the offered surfaces).

| Gate | Result |
|---|---|
| Interpenetration > 1 mm after settling | **0 / 501** (max 0.59 mm) |
| Unsupported (lowest point > 2 mm off its support, or centre of mass off its contact polygon) | **0 / 501** (max gap 1.8 mm) |
| Drift from the resolved pose ≤ 5 mm | **not met: 112 / 501 exceed it**; median 0.76 mm, p90 15 mm, p95 26 mm, max 116 mm |
| Back-to-wall gap error ≤ 5 mm (`against`, 216 items) | **not met: 34 / 216 exceed it**, max 111 mm |
| Constructed impossible cases refused with the pre-stated code | **9 / 10**; the tenth ("sofa on a mug", expected `DOES_NOT_FIT`) was refused as `NO_SURFACE` — correct, different code |

By relation (n, max penetration mm, unsupported, max drift mm): against 149 / 0.23 / 0 / 116;
centred 31 / 0.59 / 0 / 82; facing+near 29 / 0 / 0 / 34; row 67 / 0.09 / 0 / 17; on a named
shelf 70 / 0.23 / 0 / 29; on a top 69 / 0.08 / 0 / 68; inside a container 13 / 0 / 0 / 34;
scatter 73 / 0.59 / 0 / 32. Median statement 1.4 s (settle and verification included).

193 of 633 statements were refused: 90 `UNKNOWN_TARGET` are cascades (a piece refused, then
the statements that name it), 34 `UNSUPPORTED` and 10 `PENETRATES` are settles the
verification rejected, 29 `DOES_NOT_FIT`, 20 `NO_FREE_SPOT`, 8 `NO_HEADROOM`, 2 `NO_SURFACE`.
Nothing that violated a hard gate was ever kept.

Why drift fails: the largest drifts are light, stable furniture (side tables, stools, chairs:
default pose stable within 0.3°) that slide several centimetres while settling on a flat
floor — the same slow contact creep as in §9.2, not a geometric cause. Final poses remain
valid (rows above), but they are not where the relation put them. What would close it: a
resting-contact fix in the physics core, or a vertical-only settle for items whose resting
pose was already confirmed at ingest.

### 9.5 Referee and room trial (`referee/`, `room_trial/`)

Referee controls: **8 / 8 correct** — the positive control passes; floating 50 mm, chair
30 mm into a desk (measured 30.0 mm), crate in the door zone, walkway blocked by a row of
cabinets, a 0.8 m "mug", a missing chair and a post leaning on one edge are each detected
as planted. Building the controls caught two referee faults first (edge-through-face
penetrations missed; a mis-built control) and the dry run a third (vertex-mean centre of
mass flagged flat boards as tipping; now area-weighted).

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

## 10. Limits

- **What scans cannot give.** No articulation (doors and drawers are solid), no interior
  (a closed cabinet is a box), no true mass (every mass is a prior; the ABO check measures
  how wrong), no material identity beyond texture names, no front direction (taken from the
  source convention).
- **Mass and inertia** assume uniform density over the solid; the shell cap fixes the total
  mass of board furniture but the inertia keeps the solid distribution.
- **Open, thin scans** get a closed proxy whose bound can be ± 100 % of the volume; it is
  stated, not hidden.
- **Handles** are counted (loops), not located; grasp regions are whole-object only.
- **LODs** are vertex clustering, visibly crude at 6 %; errors are reported per level.
- **Placement**: furniture is placed upright on the floor or a measured surface; no hanging
  (wall art, ceiling lights), no stacking on soft surfaces, no packing optimisation; earlier
  items stay fixed while later ones settle; settling uses the convex hull, so concave items
  (a chair's under-seat space) cannot receive other items inside that concavity.
- **Search** is lexical (no synonyms beyond the category table, no embeddings); no individual
  books exist in the no-account sources used.
- **Front** of assets is never verified; `against` assumes the source's front.
- **Aliases** (`chair_24`) are numbered within the current library; adding assets can
  renumber them. Scenes store the resolved source id, so placed items never change.
- **Settling creep**: light objects can creep or slide while settling (§9.2, §9.4); the
  placement gates on penetration and support hold, the drift gate does not.
- **Search relevance** is not graded here (sheet for the lead); dry runs showed misses such
  as a circuit board returned for "computer monitor laptop" while `ph_classic_laptop` exists.

## 11. Next slice

1. Articulated assets from part datasets (PartNet-Mobility/GAPartNet, after sign-up) onto the
   engine's mate model: doors and drawers as joints, interiors as containers.
2. Learned image-to-3D and Objaverse as further sources, through the same validation (scale
   verdicts, spot checks, mass priors) before anything enters the catalogue.
3. Material assignment by retrieval (texture → physical material and density), replacing
   category priors where it is confident.
4. Scene-level style consistency (palette, era, material families) as a search filter and a
   critic.
5. A ceiling/wall mount relation, and placement that moves earlier items (re-settle).
