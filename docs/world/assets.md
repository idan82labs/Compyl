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
lowest point at z = 0; the offset is recorded. The front is the source's convention and is
marked "not verified".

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
| `frame` | `up_from`, `offset`, `front` |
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
| Resting poses | hull facets with COM margin > 1 mm, each confirmed by a Rapier settle (convex hull on a static floor, 1° perturbed start, `settle_profile`) to ≤ 2° tilt; plus 12 seeded drops clustered by facet (curved resting regions merged within 20°: `rolls`) | `simulated`; Blender rigid-body agreement 3 cases out of 30 differ (§9) |
| Support surfaces | vertical ray stacks on a grid (`c = extent/96`, 2–20 mm): every up-facing hit (≤ 15°) with ≥ 3 mm clearance above, merged by 4-neighbour continuity within 6 mm; kept when ≥ 4×4 cm, ≥ 2 % of the footprint, RMS ≤ 1 cm, short side ≥ 3 cm, headroom ≥ 3 cm | heights to the grid cell / ray precision (synthetic shelf: 0.02 m found at 0.020; table top 0.75 ± 1 mm) |
| Containers | liquid fill on the voxel grid: priority flood from the sides and bottom; an air voxel holds liquid when its spill level is above it | under-estimate ≤ opening area × h (stated per container) |
| Grasp | `whole` when an OBB side ≤ 8.5 cm (Garrett 1971 grip breadth) for portable items; `loop` = tunnels of the voxel solid (β1 = components − Euler characteristic) | location of loops not resolved |
| Collision proxy | hull when it inflates ≤ 15 %, else VHACD (resolution 64, ≤ 32 parts) | out error (proxy beyond mesh) and in error (mesh beyond proxy) measured |
| LOD | vertex clustering to 25 % and 6 % of triangles | two-sided vertex-sampled Hausdorff, max and mean |

**Settling physics, measured.** The engine's `accurate` profile (contacts 60/120 Hz) made a
0.49 kg lamp on a level base creep 7.2° in 3 s without ever sleeping; with the solver's
default contact stiffness (30/60 Hz) it stays within 0.02°. Asset settles therefore use
`rest::settle_profile` (dt 1/240 s, 4 substeps, 30/60 Hz). A VHACD proxy rocked objects that
rest flat; on a plane the contact is a hull facet, so the hull is used for settling.

## 6. Search

`ask assets "office chair" where height<1.2m and mass<20kg` → ≤ 5 lines, ≤ 120 budget
tokens (characters / 4, the crate's unit; o200k counts in §9).

Ranking, exactly: Okapi BM25 (k1 = 1.2, b = 0.75) over one weighted bag of words per asset
— category and its synonyms × 3, name × 2, tags × 1 — lower-cased, split on non-letters, one
trailing `s` dropped from words longer than three letters. Filters are hard (`height width
length depth size mass volume capacity tris seat top` with `< <= > >= =` and units; `category=`,
`source=`, `has=seat|top|shelf|container|grasp`, `scale=`). Ties: scale `ok` first, then id.
Zero-score assets are dropped when the query has words. When a reply would exceed the budget,
fields are dropped in a fixed order (surfaces, then triangles and poses, then mass), then lines.
Property test: 500 seeded queries over 400 synthetic entries with long ids never exceed it.

One line reads: `ph_sofa_02 sofa 1.81x.82x.71m 34kg~ 2ktri 4pose top@.70,seat@.40` —
id, category, upright box, mass (`~` = estimated), triangles, stable poses, surfaces.

## 7. Placement by relation (reference card)

```text
world room 4x5m h=2.7m door=s[:offset[:width]]
world add <id | "words"> as <name> [on floor|<item>|<item>.<surface>] [inside <item>]
          [against wall_n|wall_e|wall_s|wall_w|<item> [gap=1cm]] [facing <item|wall>]
          [near <item> [max=0.5m]] [centred] [row=N spacing=0.1m] [pose=p1] [seed=N]
world scatter <N> <id | "words"> on|inside <target> [as <prefix>] [seed=N]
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
(0.9 m deep). The item, as its convex hull (contains the mesh), is dropped 2 mm onto
exact-triangle statics and simulated to rest; the solver's ≤ 1 mm vertical contact slop is
then removed analytically (lowest hull point onto the support, reported as `snap`). It is
verified — penetration with every item and the room ≤ 1 mm (vertex and voxel-solid depth,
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

Filled from `docs/world/evidence/assets/` — see the summary JSON files there.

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
