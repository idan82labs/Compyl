# R1 — Forma codebase extension-point map for `forma-world` (hybrid Blender ↔ Forma physics/motion addon)

Repo: `/home/user/wrong-nebula/forma` @ `5cecae8` (v0.4.5, GPL-3.0-or-later, MSRV 1.82, edition 2021).
Study was read-only; no cargo invoked. All paths are relative to the repo root. Line numbers are as of this commit.

Confidence legend: **[H]** read the code directly; **[M]** inferred from code + docs; **[L]** educated guess.

---

## 0. TL;DR

* Core is a **baked-geometry, transform-less** kernel: every named part is an `Arc<PolyMesh>` of world-space `f64` vertices (Z-up, model units, default metre). No per-part transform, no node hierarchy except slash-path "groups", no physics fields on `Material`, no quaternion/matrix types (only `[[f64;3];3]` helpers and `[f64;4]` quats in `instancing.rs`).
* **GLB import flattens everything into ONE `PolyMesh`**: node names, hierarchy, per-node transforms (baked), skins, animations, cameras, UVs, normals and morph targets are all dropped; vertices of *different objects* are globally welded on a 1e-5 grid. The world layer **needs its own glTF reader** (or a JSON scene dump) to keep per-object identity.
* `.blend` export = write temp GLB → `blender --background --factory-startup --python-expr "<import gltf; save_as_mainfile>"`. One-way, no add-on, no reverse path. A two-way bridge must be built from scratch (Rust schema + Python add-on).
* The renderer is an auto-framed **orthographic-only** studio previewer with private framebuffer; for per-frame cameras, depth/normal/ID/flow passes, ground/shadows and text overlays the addon needs its **own rasterizer** (reuse only the PNG encoder, ideally made `pub`).
* Language (`forma-lang`) is a hard-coded `match` table with **no extension hook**; forma-print *wraps* it (`eval_script` → `Scene` → domain code). Recommend the same wrapping for v1 and an optional, small call-hook in `forma-lang` later.
* A ready-made public BVH with Möller–Trumbore ray casts + closest point exists in `crates/forma-print/src/bvh.rs` (core's three BVHs are private). Copy/promote it.
* Policy risk: `CONTRIBUTING.md:28` and `ROADMAP.md:24-27` say "Rigging, animation, map baking, full PBR … are separate companion apps, not part of core Forma". An opt-in workspace crate is allowed by rule 4, but a design issue must be opened first (`CONTRIBUTING.md:33`).

---

## 1. Core data model

### 1.1 Mesh — `crates/forma-core/src/mesh.rs` [H]

```rust
pub type LineageId = u64;                                   // mesh.rs:9
pub struct Face {                                           // mesh.rs:78
    pub verts: SmallVec<[usize; 4]>,  // arbitrary n-gon, CCW outward
    pub lineage: LineageId,
    pub tags: SmallVec<[String; 2]>,  // semantic tags: "top","bottom","side","hole","bevel","imported",...
    pub op_id: u32,
    pub mat_id: u16,                  // index into PolyMesh::materials
    pub uvs: Vec<[f32; 2]>,           // per-corner, optional
}
pub struct PolyMesh {                                       // mesh.rs:137
    pub verts: Vec<Vec3>,             // f64
    pub faces: Vec<Face>,             // polygons (tris/quads/n-gons), NOT triangles
    pub materials: Vec<Material>,
    pub smooth_angle_deg: Option<f64>,
    pub weighted_normals: bool,
    next_lineage: LineageId,          // private
}
```

* Precision: `f64` vertices; renderer/export downcast to `f32`.
* Triangulation is on demand: `triangulate_face(fi) -> SmallVec<[[usize;3];2]>` (mesh.rs:458; fan for tri, shorter-diagonal for quads, ear clipping for n-gons), `triangulate_face_corners(fi)` (mesh.rs:278), `triangulated() -> PolyMesh` (mesh.rs:550). Every spatial algorithm calls `triangulate_face` per query — cache triangles in the addon.
* Useful API: `aabb()` 369, `face_normal()` 378 (Newell), `face_area()` 401, `face_centroid()` 416, `build_adjacency()` 428, `signed_volume()` 614, `ensure_outward_winding()` 627, `weld_and_clean(tol)` 638, `compact_unused_verts()` 731, `append_mesh()` 757, `translate/scale/rotate_deg` 580-603 (Euler XYZ deg), `compute_corner_normals()` 174, `add_material/assign_material` 300/310.
* No half-edge structure stored; adjacency built on demand (`EdgeAdjacency`, mesh.rs:129).

### 1.2 Material — mesh.rs:21 [H]

```rust
pub struct Material { pub name: String, pub color: [f32;4] /*sRGB+alpha*/, pub metallic: f32, pub roughness: f32,
    pub emissive: [f32;3], pub emissive_strength: f32, pub transmission: f32, pub ior: f32, pub double_sided: bool }
```

**No density, friction, restitution, or any physical field.** Materials are per-*face* (`Face::mat_id`), so one part can carry several. `Material::name` is free text (`mat("oak", ...)` in Forma-Pipe, pipeline.rs:2214; glTF material `name` on import, import.rs:~540) — the natural key for an addon-side physical-material library. forma-print already keys its own `MaterialProfile { density_g_cm3, .. }` (crates/forma-print/src/profiles.rs:88-92) by id, not by Forma material name.

### 1.3 Scene — `crates/forma-core/src/scene.rs` [H]

```rust
pub struct Scene {                                          // scene.rs:135
    parts: BTreeMap<String, Arc<CachedPart>>,   // CachedPart{mesh: Arc<PolyMesh>, inv: MeshInvariants, OnceLock caches for overlap/self-ix/features}
    part_groups: BTreeMap<String, String>,      // "pavilion/drum" slash paths (export hierarchy only)
    instances: BTreeMap<String, Vec<SceneInstance>>, // SceneInstance{name, mesh: Arc<PolyMesh>, trs: Trs, group}
    scalars: BTreeMap<String, f64>,
    last_modified: Option<String>, snapshots, undo_stack, op_counter, revision, ...
    pub unit: Unit, pub strict_manifold: bool, pub allow_fs_import: bool, pub fs_import_root: Option<PathBuf>,
    pub max_faces_per_part: usize /*200_000*/, pub max_statements: usize /*4096*/,
    pub assets: BTreeMap<String, Vec<u8>>, pub query_notes: Vec<String>, pub eval_warnings: Vec<String>,
}
```

Public read API the addon will use: `part_names()` 573, `get_part(&str) -> Result<&Arc<PolyMesh>,_>` 585, `get_invariants()` 593, `invariants_map()` 601, `part_group()` 891, `last_part_name()` 838, `get_scalar()/scalars()` 253/258, `features(Option<&str>)` 355 (cached), `clearance(a,b)` 343, `section_z()` 349, `lint(LintOptions)` 1460, `merged_scene_mesh()` 1222, `observe()` 1275, `revision()` 192. Write API: `set_part(name, PolyMesh) -> Result<MeshInvariants,_>` 720, `remove_part` 842, `set_part_group` 859, `add_instances(name, proto, Vec<Trs>, group)` 897, `insert_asset` 268, `transform()` 1160 (bakes).

**Transforms:** parts carry none — `transform()`, `align_bottom_z()`, `place_on()` clone the mesh and rewrite vertices then `set_part` (scene.rs:1160-1196). Only `SceneInstance` has a `Trs`, and **`instances` has no public accessor** (only `total_instance_count()` scene.rs:986) — gap.
**Hierarchy:** none beyond group paths used by GLB export.
**Naming:** any `String` key works in `set_part`; but Forma-Pipe can only *reference* `[A-Za-z_][A-Za-z0-9_]*` identifiers (grammar/forma_pipe.gbnf:37) and `_`-prefixed names are treated as script-local temps by the parser (pipeline.rs:~716). Blender names like `Chair.001` are storable but not scriptable → the bridge needs a name map.
**Up axis:** Z-up right-handed (scene.rs:1182 `align_bottom_z`, architecture.md:86). Blender is also Z-up → no axis swap in a JSON bridge; glTF is Y-up (swap handled by `Trs::to_gltf_space`, instancing.rs:151, and importer).

### 1.4 Snapshots / transactions [H]

* `SceneSnapshot` = clone of the parts/groups/instances/scalars BTreeMaps (Arc pointer copies) + op_counter + unit (scene.rs:104-113). O(#parts) per snapshot, no mesh copies.
* `begin_transaction()` 620 clones the current snapshot **and all named checkpoints and the whole undo stack** (≤64 snapshots each) → O(64·#parts) Arc clones per `eval_script` call. `commit_transaction` 629 pushes onto undo (cap 64). `abort_transaction` 643 restores. `checkpoint/rollback/undo` 666/676/700.
* Lazy per-part caches in `CachedPart` (`OnceLock` for features/overlap/self-intersection, scene.rs:37-91) survive snapshots because the `Arc<CachedPart>` is shared. **Addon caches (BVH, mass props, hulls) should be keyed by `Arc::as_ptr(scene.get_part(n)?)` while holding an `Arc` clone** (same trick as `deduplicate_scene_nodes`, instancing.rs:633).
* Addon state (bodies, joints, characters, trajectories) does **not** participate in Scene transactions; World must version itself against `scene.revision()`.

### 1.5 Units — `units.rs` [H]
`enum Unit { Micrometer, Millimeter, Centimeter, Meter(default), Inch, Foot }`, `Unit::parse`, `meters_per_unit()` (units.rs:41). Geometry is unitless; physics must convert: `x_SI = x_model * mpu`, `volume_SI = vol * mpu³`. GLB import via `Scene::load_asset_mesh_with_opts` rescales metres → scene unit (scene.rs:316-322); the raw `import::read_glb_bytes` does not.

### 1.6 Invariants — `invariants.rs` [H]
`MeshInvariants { verts, edges, faces, tris, euler, genus, watertight, consistent_winding, non_manifold_edges, non_manifold_verts, boundary_edges, degenerate_faces, nan_verts, components, signed_volume, volume, surface_area, bbox_min/max, size, tags }` (invariants.rs:32), `compute()` 60 (sort-based, union-find), `is_valid_solid()` 370, `has_negligible_volume()` 361, `summary_line()` 379. Lint types: `LintSeverity{Warn,Info}` 419, `LintOptions` 436, `LintFinding{severity, code, part, message}` 463, `LintReport{clean, findings, contacts}` 472 with `critique_text()` (0 tokens when clean) / `full_text()`. **Reuse the `LintFinding` shape and the `lint[WARN|CODE]: part: msg` text convention for motion lint.**

---

## 2. Math — `math.rs` (231 lines) [H]

Provides: `Vec3 {x,y,z: f64}` with `new, from_array, to_array, to_f32_array, dot, cross, len, len_sq, normalized (zero-safe), lerp, min, max, is_finite, rotate_x/y/z, splat, rotate_euler_xyz_deg, euler_xyz_deg_matrix -> [[f64;3];3] (Rz·Ry·Rx), mul_mat3`, ops `Add, Sub, Mul<f64>, Div<f64>, Neg, AddAssign`; `Aabb {min,max}` with `empty, include, is_valid, size, center, overlaps(eps)`.
Elsewhere: `instancing.rs` — `Trs { translation:[f64;3], rotation:[f64;4] /*xyzw*/, scale:[f64;3] }` (21) with `IDENTITY, from_translation, from_translation_rot_deg_scale, from_mat3_translation, rotation_mat3, linear_mat3, apply_point, compose, to_gltf_space(yup, unit_scale), transform_mesh`; `pub fn mat3_to_quat` (282), `pub fn quat_to_mat3` (335); private `mat3_det/mat3_mul/mat3_inv` (238-280). `import.rs` has private 4x4 helpers (173-260).

**Missing for dynamics (all go in the addon `math` module):** `Quat` type (mul, conjugate, normalize, from_axis_angle, integrate with ω, slerp/nlerp, to/from matrix, swing-twist decomposition), `Mat3` type (mul, transpose, inverse, symmetric eigen decomposition — Jacobi — for principal inertia), `Isometry/Pose` (R,t compose/inverse/transform point & vector), `Mat4` (camera view/projection), `SubAssign/MulAssign/Index`, component-wise mul, `Default` for Vec3, spatial vector/6D helpers, `Ray`, `Plane`, 2D vectors + convex hull / point-in-polygon (exist privately in forma-print dfm.rs:2329+). Keep f64 throughout.

---

## 3. Spatial queries

### 3.1 `spatial.rs` (core) [H]
* Public: `clearance(a,b) -> ClearanceReport{min_distance, intersecting, closest_a, closest_b, aabb_gap}` (561); `classify_contact(a,b,grazing_ratio) -> (ContactKind{Intersecting,FlushContact,NearGap,Disjoint}, f64)` (718) — this is the **interpenetration test used by `Scene::lint`** (scene.rs:1474-1500, pairwise, capped at 64 parts); `section_z(mesh,z) -> SectionReport{z, area, perimeter, loops, bbox, size}` (780); `align_mesh` (905), `place_on_mesh` (932).
* Private: `FastTri`, `mesh_tris`, `SpatialBvh` (flat binary AABB BVH, leaf ≤8, median split, spatial.rs:263-470) with `closest_to_tri`, `query_overlap`, `point_within_dist_sq`; `closest_pt_on_tri` (pub(crate), 97); `tri_tri_closest`; `point_inside_tris` (solid-angle winding number, O(T), 248); `has_deep_penetration`.
* **No ray cast, no point query, no persistent BVH object** — every call re-triangulates and rebuilds. Unsuitable per-frame; fine for one-shot oracle checks.
* `clearance`/`classify_contact` work on open meshes too (they use triangles), but "inside" detection uses winding numbers which are meaningless for open shells → false containment possible.

### 3.2 Other BVHs (all private in core) [H]
* `boolean.rs:114-128` `TriBvh` + ray parity (`ray_tri_intersect`, 6-ray voting) for inside/outside classification.
* `features.rs:934-985` `RayTri`, `ray_hits_aabb`, `ray_tri_hit` (Möller–Trumbore) for wall thickness.
* `remesh.rs:13` scanline parity voxelizer (occupancy only, no distances, ≤128 cells/axis) — **not an SDF**; no reusable SDF/voxel grid exists.

### 3.3 forma-print's public BVH — `crates/forma-print/src/bvh.rs` (672 lines) [H]
```rust
pub struct BvhTri { pub face_idx: usize, pub v0, v1, v2, normal: Vec3, pub aabb: Aabb, pub centroid: Vec3 }
pub struct RayHit { pub t: f64, pub point: Vec3, pub face_idx: usize, pub tri_idx: usize, pub normal: Vec3, pub u: f64, pub v: f64 }
pub struct ClosestPointHit { pub dist_sq, dist: f64, pub point: Vec3, pub face_idx, tri_idx: usize, pub normal: Vec3 }
pub struct TriBvh { .. }   // bvh.rs:47
impl TriBvh {
  pub fn build(mesh: &PolyMesh) -> Self;                                            // 55 (skips degenerate/NaN tris)
  pub fn tris(&self) -> &[BvhTri]; pub fn root_aabb(&self) -> Aabb; len; is_empty;
  pub fn raycast(&self, origin: Vec3, dir: Vec3, skip_face: Option<usize>) -> Option<RayHit>;          // 137 nearest hit
  pub fn raycast_min_t(&self, origin, dir, min_t: f64, skip_face) -> Option<RayHit>;                  // 141
  pub fn closest_point(&self, p: Vec3) -> Option<ClosestPointHit>;                                     // 226
  pub fn surface_distance(&self, p: Vec3) -> Option<f64>;                                              // 289
  pub fn query_aabb(&self, query: &Aabb, eps: f64, out: &mut Vec<usize>);                              // 293
}
```
Why duplicated: forma-print's blueprint states a "0 bytes core impact" guarantee (contribute/forma-print.md:5-9); core's BVHs were private and specialised, so print shipped its own rather than touching core [M].
**Reuse plan:** copy into `forma-world/src/geom/bvh.rs` (do NOT depend on forma-print) and add: `raycast_any(origin, dir, t_max)` (occlusion/LOS early-out), `sphere_cast/capsule_overlap`, `closest_point_within(max_d)`, `refit()` for animated rigid bodies (or rebuild per body in local space + transform rays), parity/winding inside test for watertight bodies. Optional later: promote to `forma_core::bvh` (new file + `pub mod` line; unreferenced code is linker-GC'd, so core binary sizes are unaffected [M]).

### 3.4 Reuse map
| Need | Reuse | Notes |
|---|---|---|
| Ray cast / LOS / ground probe | print `TriBvh` copy | per-static-part BVH in local/world space |
| Closest point, penetration depth on mesh | `TriBvh::closest_point` + face normal sign | open meshes: use unsigned distance + normal side |
| Broadphase | `Aabb::overlaps` + sweep-and-prune in addon | deterministic sorted order |
| One-shot "do A and B interpenetrate" oracle | `spatial::classify_contact` | O(T) rebuild each call; watertight-only semantics |
| Cross-sections (support footprint at height z) | `spatial::section_z` | returns area/bbox/loops only, not polygons |
| Walkable surface extraction | none; build from `face_normal` + downward `raycast` height-field | addon |
| SDF for collisions | none | addon: sparse narrow-band from `closest_point` if needed |

---

## 4. Features — `features.rs` [H]
`extract_features(&PolyMesh) -> MeshFeatures` (1110), cached per part via `Scene::features()`.
```rust
pub struct PlanarRegion { orientation: String /* "+z","-x",... or "n=[..]" */, normal:[f64;3], offset:f64, area:f64,
    centroid:[f64;3], bbox_min/max:[f64;3], span:[f64;3], face_count: usize }             // 15
pub struct CylindricalFeature { kind /*"bore"|"boss"*/, axis_label, axis, center, radius, diameter, height, arc_deg, face_count } // 29
pub struct WallThicknessReport { min, p01, median: f64, samples: usize }                  // 43
pub struct MeshFeatures { bbox_min/max, size, center, surface_area, symmetry:[bool;3], wall_thickness: Option<_>,
    planes: Vec<PlanarRegion> /* top-16 by area, ≥1e-5·total area */, cylinders: Vec<CylindricalFeature> }   // 53
```
Affordance reuse: `planes` with `orientation=="+z"` → candidate support/seat/table/shelf tops (height = `offset`, area, bbox); `-z` large planes → ceilings/overhangs; vertical planes near a seat → backrest; `cylinders` (boss) → graspable handles/rails/poles (radius → grip size). Limits: **no face ids or polygon outline** (only bbox/centroid; `segment_coplanar_patches` at 381 is private), truncation to 16 planes, coplanarity tol 1.5° — fine for furniture, too coarse for terrain. Real Blender meshes (subdivided, bevelled, noisy) will fragment into many small patches; the addon should implement its own up-facing patch clustering with face ids (reuse the algorithm shape) for walkable/seat extraction.

---

## 5. Mass properties [H]
* Core: `MeshInvariants.signed_volume/volume/surface_area/bbox` (origin-shifted tetra sums, invariants.rs:60-130); `PolyMesh::signed_volume` (mesh.rs:614). **No centre of mass, no inertia tensor anywhere in core.**
* forma-print: private `compute_volumetric_com(mesh, inv)` (dfm.rs:2295, signed-tetra COM about bbox centre) and CoM-inside-support-hull tipping check (dfm.rs:2098-2160, convex_hull_2d 2329, point_in_convex_hull_2d). Copy these ideas.
* Put in addon `world/mass.rs`: exact polyhedral integrals (Mirtich/Eberly/Tonon) over `triangulate_face` tris → `MassProps { volume, mass, com, inertia_com: Mat3, principal_moments, principal_axes: Quat }`. Must handle: open/non-manifold meshes (signed volume meaningless) → fallback chain: convex-hull volume → voxel (`remesh_voxel`) volume → bbox → explicit `mass=` override, each with a `missing/approx` reason; multi-component parts (sum); multi-material parts (per-face materials can't partition volume → area-weighted density or override; flag it). A later optional core addition `mass(part, density=)` query is generally useful but not required.

---

## 6. Renderer — `render.rs` (1531 lines) [H]

Pipeline (`render_views_to_png`, render.rs:525-811):
1. Input: **one merged `PolyMesh`** (Scene merges all parts → part identity lost; materials survive via `mat_id`) — scene.rs:369-418.
2. Pre-extract `RenderTri {verts, face_n, corner_n[3], is_smooth, base, emissive, alpha, double_sided}` per triangle; corner normals if `smooth_angle_deg` (549); feature edges by dihedral threshold (636-660).
3. Camera: `OrthoCam {right, up, fwd}` from a view direction + world up (490-503). **Orthographic only.** Views: quad (F/R/T/ISO in 2×2 viewports), front/back/right/left/top/iso (render.rs:826-889). Each viewport **auto-fits** the projected bbox (`project_view_bounds` 505; scale 0.86 of viewport) and **normalises depth to the per-view [d_min,d_max]** (670-686) → frames are not temporally consistent; there is no near/far plane and no clipping (not needed for auto-fit ortho).
4. Raster: Pineda half-space, flat `raster_tri` (81), Gouraud `raster_tri_gouraud` (178), alpha `raster_tri_blend` (297); f32 z-buffer, back-face cull unless double-sided (706), sorted translucent pass (764-796).
5. Shading: camera-attached key + fill + hemisphere (`hemi = 0.5+0.5·n.z`) (690-735); emissive additive.
6. Post: feature-edge lines `draw_line_z` (419) depth-tested; `apply_ssao_and_silhouettes` 3×3 depth-discontinuity silhouette + cavity darkening (900-953).
7. Labels: `draw_label` (453) — 3×5 bitmap font with **only uppercase A,B,C,E,F,G,H,I,K,L,N,O,P,R,S,T** (no digits, no lowercase).
8. Framebuffer: private `struct Framebuffer { w, h, rgb: Vec<u8>, zbuf: Vec<f32> }` (26) in a `thread_local!` pool (15). Size clamped to `128..=2048`, square only. **Not accessible before encoding.**
9. PNG: private `fn encode_png_rgb(w: u32, h: u32, rgb: &[u8]) -> Vec<u8>` (1149) — fixed-Huffman deflate, Sub filter, RGB8 only, single IDAT; zero deps.
Public: `render_quad_png(_bytes)`, `render_view_png(_bytes)` (816-897), blueprint SVG `render_blueprint_svg_string_with_unit` (1325, emits vector `<text>` labels — a cheap route for annotated 2D plots).
Performance claim: <3 ms for 512² quad (doc-comment line 1; README).
forma-print heatmaps reuse it by recolouring `mat_id` (crates/forma-print/src/heatmap.rs:78-180) — a segmentation hack but shading still modulates colour.

What a per-frame animation renderer needs (all addon-side, `forma-world/src/render/`):
| Requirement | Core status | Plan |
|---|---|---|
| (a) arbitrary camera (eye/target/up, fov, ortho/persp, fixed near/far) | ortho auto-fit only | new `Camera` + view/proj `Mat4`; homogeneous clip + near-plane polygon clipping; perspective-correct interpolation (1/w); fixed depth range across frames |
| (b) depth / normal / object-ID / flow passes | single RGB + private zbuf | G-buffer `{rgb:u8x3, depth_lin:f32, normal:f32x3 or oct16, id:u32, flow:f32x2}`; ID = body/part index; flow from previous-frame poses per vertex; export PNG (RGB-packed or false colour) + raw `.npy`/`.pfm` for floats |
| (c) overlays (lines, points, text) | depth-tested lines + 16-glyph font | own 3D line/point raster with optional depth test; embed a 5×7 ASCII font (digits/lowercase); or emit SVG overlays |
| (d) ground plane + shadows | none | analytic infinite ground plane in shader or large quad; directional shadow map (second raster from light ortho cam, PCF), contact AO optional |
| contact sheets | quad layout exists | tile N frames into grid with frame labels |
| non-square/video sizes | square, 128–2048 | own framebuffer `w×h` |
Reuse: the shading formula (render.rs:690-735) for visual parity, and the PNG encoder. **Surgical core change C3:** make `encode_png_rgb` `pub` (one keyword) — otherwise copy ~170 lines (encoder + CRC + BitWriter + LUTs, render.rs:955-1316,1503-1531).

---

## 7. Export / import

### 7.1 GLB writer — `export.rs` [H]
* Single mesh: `write_glb_bytes_with_unit(mesh, yup, unit)` (339).
* Scene: `pub fn write_scene_glb_bytes_with_options(nodes: &[SceneExportNode<'_>], unit: Unit, opts: GlbSceneOptions) -> Result<Vec<u8>, String>` (559) where `SceneExportNode { name: &str, group: Option<&str>, mesh: &Arc<PolyMesh>, trs: Trs }` (instancing.rs:575) and `GlbSceneOptions { yup, deduplicate, gpu_instancing, preserve_node_names }` (instancing.rs:727). **One glTF node per part/instance** (named by part name), slash-path groups become empty parent nodes (export.rs:~775-815), node `translation/rotation/scale` written from `Trs::to_gltf_space(yup, mpu)` (export.rs:~818-842). Dedup (default on) may re-base structurally identical parts to a shared mesh + recovered TRS (instancing.rs:608). Root JSON is a `serde_json::Value` assembled then serialised; node indices are **not returned**.
* Positions/normals/uv only (`pack_glb_primitives`, export.rs:183, welds & reorders vertices). No `JOINTS_0/WEIGHTS_0`, no skins, no animations, no cameras, no extras except `asset.extras.forma_yup`.
* Adding animation without touching core: call `write_scene_glb_bytes_with_options` with `deduplicate:false, gpu_instancing:false, preserve_node_names:true`, passing **pivot-centred meshes** (each body re-centred at its COM, `trs = from_translation(com)`) → then post-process the GLB: parse JSON chunk, map node `name`→index (only nodes with `"mesh"`), append sampler input (times) / output (T vec3, R quat in glTF space via `Trs::to_gltf_space`) to BIN, add `accessors/bufferViews/animations`, rewrite chunk headers. ~250 LOC in addon.
* Skinned characters: core packer welds/reorders, so skin weights cannot be attached post hoc → **addon-owned glTF writer** for skinned meshes (joints hierarchy, inverseBindMatrices, JOINTS_0/WEIGHTS_0, animations). `build_gltf_material` (export.rs:61) is private; the addon can emit simple PBR JSON itself (or core change: make it `pub`).
* `.blend`: `write_blend_from_glb_bytes(glb, out)` (export.rs:1637) — see §15.3.

### 7.2 Importers — `import.rs` [H] (detailed in §15.1)
`read_obj_bytes` (30), `read_stl_bytes` (101), `read_glb_bytes(_with_opts)` (263/268), dispatch `import_mesh_bytes_with_opts(bytes, ext, yup)` (616), `import_mesh_with_opts(path, yup)` (631). All return **a single flattened `PolyMesh`**.

---

## 8. Language — `forma-lang` [H]

* `lib.rs`: `enum Dialect {Pipe, Compact}`; `pub fn eval_script(scene: &mut Scene, dialect: Dialect, src: &str) -> Result<Observation, String>` (33) — wraps `begin_transaction`, clears notes/warnings, runs `pipeline::eval_pipe` / `compact::eval_compact`, commits + `scene.observe(ms, Some(&prev))` or aborts. `is_invariant_violation_err` (62, CLI exit 3). `SPEC_PIPE_GBNF = include_str!("../../../grammar/forma_pipe.gbnf")` (67). `SPEC_PIPE` (71, ~485 tokens, embedded in MCP `eval` description). `op_usage_hint(name)` (85). `spec_topic(topic)` (104) — progressive disclosure: hard-coded `match` over `deform|curves|uv|normals|remesh|scene`; MCP `inspect.topic` enum must match (forma-mcp main.rs:99 + test at 705).
* `compact.rs` is **the positional Forma-DSL dialect** (`new f box 4 2 .4`), not the observation text. The compact observation text is `Scene::observe` (scene.rs:1275-1441): header `OK [ms] parts=N`, per-part `summary_line`, `unchanged(k)`, `instances:`, `diff:`, `WARN:`, `query: <note>` lines from `scene.push_note()`, `sync:`.
* `pipeline.rs` (2446 lines): hand-written tokenizer (68) → `enum Val { Num, Bool, Str, List, Mesh(PolyMesh) }` (179, private) → recursive-descent `Parser` (599) with `vars: HashMap<String,Val>`, `macros`, budgets (`MAX_PARSE_DEPTH` 128, `MAX_COMP_ITERS` 512, `MAX_MACRO_CALLS` 2048, 274-279).
  * Statements: `def` macro (759), `ID = expr` (mesh → `scene.set_part` unless `_`-prefixed; number → `scene.set_scalar`), bare expression (mesh stored as `result` if scene empty) — `parse_stmt` 679-757.
  * Pipes: `expr | op(args)` → `apply_pipe_op_inner` big `match op_name` (2017-2423). Pipe-op names enumerated in `PIPE_OP_NAMES` (437) **and** in the GBNF `pipe-op` rule (gbnf:30-36) — must be kept in sync by hand (no test).
  * Calls: `eval_call_inner` (1326) — order: user macros → kwarg/arity validation (`allowed_call_kwargs` 506, `max_call_positional` 364) → math + query `match` (`clearance`, `section`, `features` push notes and return a number; 1356-1450) → checkpoint/rollback/undo/units/del/group/inst → functional op aliases → primitive `match` → `_ => unknown function '{name}'` with edit-distance hint (1936-1940). Call names are generic `ident(...)` in GBNF, so new *call* names need no grammar change.
  * Lists, tuples `(x,y,z)`, comprehensions `[e for i in range(n)]` (1059), arithmetic (+-*/ unary), `pi/true/false` constants.
  * Identifier resolution (`parse_atom` 991-1027): vars → scene part (cloned `Val::Mesh`) → bare selector keyword → error. Source identifier names of args are tracked in private `ArgNames` (18) — that is how `clearance(a,b)` reports part names.
* **Registration = hard-coded match tables; no trait/registry/hook.** Addon options:
  * (a) **Wrap (what forma-print did):** `Scene::new(); scene.strict_manifold=false; eval_script(&mut scene, Dialect::Pipe, src)` then read parts (`crates/forma-print/src/lib.rs:518-532 load_forma_script`). forma-print never extended the language; domain inputs come via CLI flags/MCP args/spec JSON.
  * (b) **Optional core hook C4 (~120 LOC, design review):** in `forma-lang`, add `pub enum HostVal {Num,Bool,Str,List,Mesh}`, `pub struct HostArg { kw: Option<String>, ident: Option<String>, val: HostVal }`, `pub trait CallHook { fn call(&mut self, scene: &mut Scene, name: &str, args: &[HostArg], line: usize) -> Option<Result<HostVal, String>>; fn names(&self) -> &[&str]; }`, `pub fn eval_script_with_hook(...)`; invoke in the `_ =>` arm of `eval_call_inner` and include `names()` in the unknown-name hint. Gives agents one language (`walk(hero, to=table)` as a call statement). Keep addon verbs call-style (no pipe ops) so the GBNF needs no change.
  * (c) No-core-change interim: world/motion statements in a separate section/file (e.g. JSON or a small `.world` DSL parsed by the addon) referencing part names and scene scalars.

---

## 9. forma-print as the addon template [H]

* Layout: `crates/forma-print/{Cargo.toml, src/{lib.rs, main.rs, mcp.rs, bvh.rs, dfm.rs, orient.rs, heatmap.rs, export_3mf.rs, profiles.rs, units.rs}, tests/{library_pipeline.rs, cli_and_mcp.rs}}`; Python opaque-box E2E in `tests/e2e/` (+`research/` corpus).
* Cargo: own `version = "0.4.2"` (not workspace), `rust-version.workspace`, deps `forma-core`, `forma-lang` (path), `serde`, `serde_json`, `thiserror` only; `[lints] workspace = true`; `[[bin]] forma-print`. In `[workspace] members` but **not** `default-members` (Cargo.toml:3-17).
* Library: `PrintError` (thiserror, lib.rs:45) with `#[from] SceneError`, `#[from] io::Error`, string variants; `pub type Result<T>`; `LoadedInput { source_label, is_forma_source, geometry: LoadedGeometry{Mesh|Scene} }`; loaders `load_input_path(path|"-")` sniffs GLB/STL/OBJ/Forma (798), `load_input_or_inline` (855, MCP: inline script if contains `\n = | (`), `load_forma_script` (518).
* CLI (`main.rs`): subcommands `check | orient | export | profiles | --mcp | --version | --help`, manual flag parsing (`split_flag`, `next_value`), `--json` emits `serde::Serialize` structs (one JSON object to stdout), exit codes `0 ok, 1 runtime, 2 usage, 3 gate fail` (main.rs:14-19) mapped from `PrintError` (34-52).
* MCP (`mcp.rs`): **stateless** stdio JSON-RPC (`initialize`, `ping`, `tools/list`, `tools/call`), 4 tools `print_check|print_prep|print_export|print_profiles` (~391 o200k tokens, mcp.rs:1), handlers `fn(&Value) -> (is_err, String)` returning pretty JSON or `ERR: ...`, text-only content (no inline images). Protocol `2024-11-05`, server name `forma-print-mcp`.
* Tests: `tests/*.rs` use `env!("CARGO_BIN_EXE_forma-print")`, `CARGO_TARGET_TMPDIR` temp dirs (cli_and_mcp.rs:12-38); lib unit tests inside modules; Python E2E runner with tiered test IDs and coverage thresholds (tests/e2e/run_e2e.py:46-60), helpers (`McpClient`, `count_o200k_tokens` via tiktoken, PNG/3MF/STL inspectors — tests/e2e/helpers.py).
* Lint conventions: workspace clippy (Cargo.toml:22-47): `all=warn`, `unwrap_used=warn`, `expect_used=allow`, `panic_in_result_fn=warn`, `allow_attributes(_without_reason)=warn` → use `#[expect(lint, reason = "...")]` (e.g. lib.rs:72, render.rs:174), `redundant_clone`, `clone_on_ref_ptr` (use `Arc::clone(&x)`), `wildcard_imports`, `dbg_macro`, `todo`. `clippy.toml` allows unwrap/expect/print in tests. CI runs `cargo clippy --locked --workspace --all-targets --all-features -- -D warnings` → the new crate is clippy-gated automatically.

---

## 10. MCP server — `crates/forma-mcp/src/main.rs` [H]
* Tools declared as one `json!([...])` in `tools_schema()` (73-136): `eval{code,strict,out[],part,scene,size,view}`, `inspect{topic,part,lint}`, `tx{action,tag}`, `export{path,paths,part,scene,size,view}`. Dispatch `handle_tool_call(&mut Scene, name, &Value) -> ToolCallResult{is_error,text,png_blocks}` (316). PNGs returned inline as base64 `image/png` blocks (`base64_encode` 49, `tool_call_content` 492). Stateful: one `Scene` for the process lifetime (575); `catch_unwind` per call (650); optional JSONL journal `--log`/`FORMA_MCP_LOG` (508-565). Auto-lint after eval (334).
* Token budget: core tools/list must stay `< 800` o200k (CONTRIBUTING.md:26; e2e tests T1-13-4, T3-*, tests/e2e/test_tier1_features.py:663-669, test_tier3_cross_feature.py:641-645 asserts tool names exactly `["eval","inspect","tx","export"]`). Unit test `schema_and_tool_parity` (699) pins the topic enum.
* Addon guidance: **never add tools to forma-mcp**; ship `forma-world --mcp` (separate server, like print), but **stateful** (iterative world/motion work) holding `Scene + World`; reuse base64/PNG inline pattern (copy `base64_encode`); keep schema ≲ 800 tokens with progressive `world_inspect{topic}` specs; add a tiktoken budget test in Python E2E.

---

## 11. Tests / bench / CI [H]
* `cargo test` (no `-p`) covers default members only. CI test job: `cargo test --locked --release -p forma-core -p forma-lang -p forma-cli -p forma-mcp -p forma-server -- --skip test_10000_fuzzed...` (.github/workflows/ci.yml:24-28) — **forma-print tests are not run in CI**; add `-p forma-world` explicitly if desired (CI change needs review).
* CI jobs: clippy `-D warnings` (workspace, all targets/features); WASM build + `npm test` smoke (`tests/npm_smoke.mjs`); `scripts/check_local_paths.py` (fails on hard-coded `/home/<user>/`, `/Users/<user>/`, `C:\Users\<user>\` in tracked files — keep fixtures/docs free of local paths). **No `cargo fmt` check, no MSRV job.**
* E2E size gates: `BASELINE_SIZES = {forma: 1818160, forma-mcp: 1775040, wasm: 786102}` exact-equality (tests/e2e/helpers.py:29-33, test_tier2_boundaries.py:968-979, tier3:638-640, tier4:332-334) → **any core change that alters core binaries/WASM breaks these** (C3 `pub` visibility of an already-linked fn should be size-neutral [M]; new unreferenced pub modules should be GC'd [M] — verify).
* bench: `bench/verify.py` (trimesh + scipy: watertight, Chamfer, Hausdorff-99, volumetric IoU via winding, Blender import check), `bench/tasks.py` (12 canonical tasks, Z-up metres, Blender reference generators), `gate_verify.py` (end-to-end gate incl. token & binary footprint). Good pattern for a `bench/world_verify.py` (e.g. compare trajectories with an analytic ballistic oracle / Bullet via pybullet offline).
* Core tests of note: `crates/forma-core/tests/{clearance_fit.rs, feature_extraction.rs, mcp_ergonomics.rs, fuzz_invariants.rs}`; `forma-lang/tests/lint_critique.rs`.

---

## 12. Constraints & conventions for the addon
1. Opt-in workspace member, excluded from `default-members`; zero bytes/tokens on core (`forma`, `forma-mcp`, `forma.wasm`); `package.json files` must not include it (e2e T1-13-5).
2. MSRV 1.82 / edition 2021: no let-chains, no `slice::as_chunks`, no `f64::midpoint`; `#[expect]` OK (1.81), `Option::is_none_or` OK (1.82).
3. Deps: precedent is `serde`, `serde_json`, `thiserror` (+ core's `smallvec`). No physics/linear-algebra crates (rapier/nalgebra/glam) — "pure Rust, minimal deps" (CONTRIBUTING.md:24), and in-house math keeps f64 determinism. Python add-on is separate (not on crates/npm).
4. Determinism: core claims byte-identical GLB across runs (README:252). Use fixed timestep, `BTreeMap`/sorted `Vec` (never iterate `HashMap` with RandomState), stable pair ordering, no data races/threads-order effects (if parallel: fixed partitions + ordered reduction), f64. Cross-platform (native glibc libm vs wasm libm) transcendental results can differ by ULPs → chaotic sims may diverge; tests should compare same-platform bit-exact and cross-platform with tolerances [M].
5. WASM: keep lib code wasm32-compatible (`std::time::Instant` must be `cfg`-gated like forma-lang/lib.rs:12; no threads, no `std::process`/fs in core paths). forma-print has no WASM build yet; parity not required for v1 but note in docs.
6. Errors: thiserror enum in lib, `ERR: ...` text for agents; CLI exit codes 0/1/2/3; `--json` one object; MCP `isError` + text.
7. Strictness: `Scene::strict_manifold` default `false` in `Scene::new()` but CLI/MCP default strict=true; addons construct non-strict scenes (print lib.rs:519).
8. Docs to update: `README.md` (contributing section line ~280), `ROADMAP.md`, `CONTRIBUTING.md` (rule 4 wording re animation), `contribute/README.md` + new `contribute/forma-world.md` blueprint (design review required), `docs/README.md:67`, `docs/explanation/architecture.md` (crate tiers), `llms.txt` (repo map), `AGENTS.md`/`SKILL.md` only if agents should discover it; Python E2E README if extending `tests/e2e`.

---

## 13. Gaps list (core vs addon)

| # | Gap | Where | Size |
|---|---|---|---|
| G1 | Public BVH with ray cast / closest point / any-hit | addon copy of print `TriBvh` (optionally core `bvh.rs` later) | ~700 LOC copy |
| G2 | `Scene::instances()` read accessor | **core C2** (`pub fn instances(&self) -> impl Iterator<Item=(&str,&SceneInstance)>`) — else ignore instances with warning | ~8 LOC |
| G3 | PNG encoder access | **core C3** make `render::encode_png_rgb` `pub` (or copy) | 1 word |
| G4 | Language extension hook | **core C4 optional** in forma-lang (design review); v1 wraps | ~120 LOC |
| G5 | Per-node GLB import (names, hierarchy, TRS, per-object meshes, skins, anims, cameras, extras) | addon `bridge::gltf_in` (optional later core `read_glb_nodes`) | ~700 LOC |
| G6 | Quat/Mat3/Mat4/Isometry, eigen solver | addon `math` | ~600 LOC |
| G7 | Mass properties (COM, inertia) incl. open-mesh fallbacks | addon `phys::mass` | ~300 LOC |
| G8 | Physical material library (density, μs, μk, restitution) keyed by `Material.name` + Blender custom props | addon `phys::materials` | data |
| G9 | Convex hull (QuickHull 3D), OBB fit, collider selection, (later) convex decomposition | addon `geom` | ~800 LOC |
| G10 | Rigid-body + articulated solver (contacts, friction, joints/limits, sleeping) | addon `sim` | large |
| G11 | Physics oracle queries (stability, support, reach, LOS, trajectories, tip/slide thresholds) | addon `oracle` | medium |
| G12 | Skeleton/character model, IK, retarget, motion planners (walk/sit/reach/jump), navgrid | addon `motion`, `nav` | large |
| G13 | Motion lint | addon `lint` | medium |
| G14 | Animation renderer (camera, passes, overlays, shadows, sheets) | addon `render` | ~1.5k LOC |
| G15 | glTF animation/skin export | addon `bridge::gltf_out` (rigid: post-process core GLB; skinned: own writer) | ~800 LOC |
| G16 | Two-way Blender bridge (schema in/out, Python add-on) | addon `bridge` + `addons/blender/forma_world/` (Python, outside Cargo) | medium |
| G17 | CLI + stateful MCP | addon `main.rs`, `mcp.rs` | medium |

Core changes kept to C2/C3 (tiny), C4 optional. Everything else lives in the addon.

---

## 14. Recommended crate layout and parallel tracks

```
crates/forma-world/
  Cargo.toml                  # forma-core, forma-lang, serde, serde_json, thiserror; [lints] workspace=true; [[bin]] forma-world
  src/
    lib.rs                    # pub mod ..; WorldError (thiserror); pub type Result<T>
    main.rs                   # CLI: import | sim | ask | motion | lint | render | bake | materials | --mcp
    mcp.rs                    # stateful stdio MCP (world_eval, world_ask, world_motion, world_render/export, world_inspect{topic})
    math/{mod,quat,mat3,mat4,iso,eigen,hull2d}.rs
    geom/{bvh.rs (from print), hull3d.rs, obb.rs, heal.rs (weld/fill/voxel fallback), collider.rs}
    world/{mod.rs (World, Body, BodyId, Pose), units.rs, from_scene.rs, mass.rs, materials.rs (PhysMaterial table)}
    sim/{mod.rs, broadphase.rs, narrowphase.rs, contact.rs, solver.rs (TGS/XPBD), joints.rs, integrate.rs, trace.rs (Trajectory/Frame)}
    oracle/{mod.rs, stability.rs, support.rs, reach.rs, los.rs, ballistic.rs, affordance.rs}
    motion/{skeleton.rs, character.rs (mannequin gen), ik.rs, nav.rs (walkable heightfield + A*), footsteps.rs, planners.rs (walk/sit/reach/jump), clip.rs}
    lint/{mod.rs (MotionFinding), skate.rs, penetration.rs, floating.rs, balance.rs, ballistic.rs, limits.rs}
    render/{camera.rs, raster.rs, gbuffer.rs, passes.rs, shadow.rs, overlay.rs, font5x7.rs, sheet.rs, png.rs}
    bridge/{schema.rs (serde types, versioned), gltf_in.rs, scene_dump.rs, names.rs, gltf_out.rs (anim/skin), bake.rs (keyframe package), blend.rs (Blender CLI runner)}
  tests/{world_lib.rs, sim_determinism.rs, oracle.rs, motion.rs, bridge_roundtrip.rs, cli_and_mcp.rs}
addons/blender/forma_world/   # Python add-on (not a Cargo member): __init__.py, export_dump.py, import_bake.py, ui.py, runner.py
tests/e2e_world/              # optional Python opaque-box E2E (tiktoken budget, bpy round-trip when BLENDER_BIN set)
```

Key public types (sketch):
```rust
pub struct World { pub unit: Unit, pub gravity: [f64;3] /*SI, default (0,0,-9.80665)*/, pub dt: f64,
                   pub bodies: Vec<Body>, pub joints: Vec<Joint>, pub characters: Vec<Character>, scene_rev: u64 }
pub struct Body { pub id: BodyId, pub name: String, pub source: BodySource /*ScenePart|BridgeObject*/, pub kind: BodyKind /*Static|Dynamic|Kinematic*/,
                  pub mesh_local: Arc<PolyMesh>, pub rest: Iso, pub pose: Iso, pub collider: Collider, pub mass: MassProps,
                  pub material: PhysMaterial, pub provenance: Vec<Provenance> /*e.g. MASS_FROM_HULL, ASSUMED_DENSITY, OPEN_MESH*/ }
pub enum Collider { Sphere{r}, Capsule{r,h}, Box{half}, Convex(Arc<Hull>), TriMesh(Arc<TriBvh>) /*static or kinematic*/, Compound(Vec<(Iso,Collider)>) }
pub struct Trajectory { pub fps: f64, pub frames: Vec<FrameState>, pub contacts: Vec<ContactEvent> }
pub struct MotionFinding { pub severity: LintSeverity, pub code: String, pub subject: String, pub frames: (u32,u32), pub value: f64, pub message: String }
```

Parallel tracks (disjoint file ownership; each depends only on `math` + `world` type stubs, which Track A lands first as a thin PR):

| Track | Owns | Depends on |
|---|---|---|
| A. Foundations | `math/*`, `world/*` (types, units, mass, materials, from_scene), `geom/bvh.rs, hull3d.rs, obb.rs, collider.rs, heal.rs`, `lib.rs` | — (lands stubs day 1) |
| B. Simulation | `sim/*`, `tests/sim_determinism.rs` | A |
| C. Oracle + Lint | `oracle/*`, `lint/*`, `tests/oracle.rs` | A (+ B's `Trajectory` type stub) |
| D. Characters & Motion | `motion/*`, `tests/motion.rs` | A (+ `Trajectory` stub) |
| E. Rendering | `render/*` (+ optional core C3) | A |
| F. Bridge + Surfaces | `bridge/*`, `main.rs`, `mcp.rs`, `addons/blender/**`, `tests/bridge_roundtrip.rs, cli_and_mcp.rs`, docs | A; integrates B–E late |

Core edits (C2/C3, optional C4) should be one separate small PR owned by Track A or the lead, merged first.

---

## 15. Hybrid Blender ↔ Forma — deep dive (scope change)

### 15.1 Exactly what `import.rs` keeps/drops for GLB (`read_glb_bytes_with_opts`, import.rs:268-612) [H]

Kept:
* Triangle primitives only (`mode` 4 default; others skipped, 357-360). `POSITION` read **as f32 regardless of `componentType`** (393-399) — honors `byteStride`, `byteOffset`.
* Node world transforms: traverses the active scene (`scene` index, else first, else all parentless nodes) with stack, applies `matrix` or TRS (`node_local_matrix` 206) and **bakes them into vertices** (`mat4_transform_pt`, 400). Negative-determinant transforms flip winding (356). Same mesh referenced by multiple nodes is duplicated per node.
* Y-up → Z-up `(x,y,z)→(x,-z,y)` unless `asset.extras.forma_yup==false`/legacy forma generator (296-317), overridable via `yup` arg.
* Indices u8/u16/u32 (453-480); non-indexed triples.
* Materials per primitive: `name`, `baseColorFactor` (linear→sRGB), metallic, roughness, emissive (+`KHR_materials_emissive_strength`), `KHR_materials_transmission`, `KHR_materials_ior`, `doubleSided` (412-449) → face `mat_id`.
Dropped:
* **Node names, hierarchy, per-node local transforms (baked), object identity**: all primitives of all nodes go into **one `PolyMesh`**; faces tagged `"imported"`, op_id 0.
* **Global vertex weld** across *all* objects on a 1e-5 (model/metre) grid (`weld_key`, 21; `weld` map 343) → touching/coincident objects share vertices → spurious non-manifold edges and merged components.
* NORMAL, TEXCOORD_n, COLOR_0, tangents, textures/images/samplers, KHR_texture_transform.
* **Skins** (`skins`, `JOINTS_0`, `WEIGHTS_0`, `inverseBindMatrices`) — skinned meshes import in **bind pose** with the node transform applied (glTF says skinned-mesh node transform should be ignored → possible misplacement for exporters that parent meshes oddly) [M].
* **Animations, morph targets/shape keys, cameras, lights (`KHR_lights_punctual`), `extras` (Blender custom properties), `EXT_mesh_gpu_instancing`** (instanced node imports only base mesh), multiple scenes beyond active.
* Compression/quantization: `KHR_draco_mesh_compression` (accessor without bufferView → error "POSITION missing bufferView"), `EXT_meshopt_compression`, `KHR_mesh_quantization` (non-float positions misread as f32 garbage), sparse accessors.
* Limits: 32 MiB file (11), 200k faces total (12), 4096 mesh instances, 16384 node visits, depth 64 (366-373).
* Post: `ensure_outward_winding_if_closed` (14) only if closed.
* Units: raw importer returns metres; only `Scene::load_asset_mesh_with_opts` rescales to `scene.unit` (scene.rs:316-322).
OBJ (30-99): `v`, `f` (n-gons, negative indices; `vt/vn` parsed only to skip), no groups/objects/materials kept. STL (101-170): binary/ASCII, welded.

**Implication:** the world layer must not use `import.rs` for Blender scenes. Write `bridge::gltf_in` (addon) that returns per-node records: `{name, parent, local_trs, world_iso, mesh_local: Option<PolyMesh> (no cross-object weld; weld only within an object), materials, extras: serde_json::Value, skin: Option<SkinData{joints, ibm, weights per vertex}>, camera: Option<Cam>}` + `animations`. It can reuse the bounds-checked accessor reading approach (copy, ~300 LOC) and must reject/flag Draco/quantized inputs with a clear error (or ask the Blender add-on to export uncompressed float).

### 15.2 Imperfect real-world meshes [H]
* `Scene::set_part` (scene.rs:720-836): always computes invariants; if `boundary_edges==0 && signed_volume<0` flips winding. With `strict_manifold=true` it **rejects** empty, non-watertight, inconsistent winding, non-manifold, NaN, negligible-volume (compactness < 1e-9), overlapping multi-shell, self-intersecting (budget 40M tri-pair work, `SELF_INTERSECTION_BUDGET` boolean.rs:3666) — and "Unverified" (budget exceeded) is also a rejection. MCP `eval` and CLI default to strict; `Scene::new()` itself defaults non-strict.
* Non-strict: part stored; `observe()` then marks `ok=false` with `WARN: invalid solid…` and **lazily runs the self-intersection check once per part** (scene.rs:1310-1322) — costly for dense imported meshes (up to the 40M budget each). `Scene::lint` → `INVALID_SOLID` and skips further per-part checks.
* Healing available: `PolyMesh::weld_and_clean(tol)` (not exposed as a Forma-Pipe verb), `ensure_outward_winding`, `remesh(voxel_size)` Surface-Nets (watertight but lossy, ≤128 cells/axis → coarse for big scenes), `decimate`, `bisect`. **No hole filling, no non-manifold repair, no self-intersection resolution.**
* Recommendation for colliders: the world layer must **never require watertightness**. Static environment = `TriMesh` collider from raw triangles (double-sided contact; unsigned distance with face-normal side test). Dynamic props: convex hull of vertices (always valid) or OBB/capsule fit; watertight test (`MeshInvariants::is_valid_solid`) only decides whether exact volume/inertia is trustworthy, else fall back (hull volume → voxel occupancy → bbox → declared mass) and record provenance (`OPEN_MESH_MASS_FROM_HULL`). Bypass `eval_script`/`observe` when ingesting bridged scenes (call `set_part` directly only if Forma ops/exports are needed) to avoid per-part self-intersection costs.

### 15.3 Can `Scene` hold many imported parts with stable names and per-part transforms cheaply? [H/M]
* Many parts: yes — `BTreeMap<String, Arc<CachedPart>>`, no part-count limit; per part cost = `MeshInvariants::compute` O(F log F) at `set_part`, `max_faces_per_part` 200k (scene.rs:722). Snapshots are O(#parts) Arc copies, but `begin_transaction` clones up to 64 undo snapshots + checkpoints → O(64·#parts) per eval (fine at hundreds of parts, noticeable at 10k [M]). `lint()` pairwise contacts only for 2..=64 parts. `observe()` emits a line per part (token cost) unless collapse rules apply.
* Stable names: arbitrary strings OK as keys; stable across snapshots; but not scriptable unless identifier-safe; group paths can mirror Blender collections/parents for GLB export only.
* Per-part transforms: **not supported** — moving a part means rewriting all vertices + recomputing invariants + new Arc (scene.rs:1160). Instances have `Trs` but share one prototype and are private. ⇒ **World must own poses**: keep `mesh_local` (object-local, from Blender) + `Iso` pose per body; never push per-frame states into `Scene`. Mirror into a `Scene` only for Forma-side ops (features, clearance, lint, GLB export at a chosen frame) by baking `pose` once.
* Name policy: `bridge::names` builds a bijection `blender_name ↔ forma_id` (replace non `[A-Za-z0-9_]` with `_`, prefix `o_` if leading digit/underscore, dedupe with `_2`), and every output (bake package) uses the original Blender name.

### 15.4 `.blend` path and `bin/blend-bridge.mjs` [H]
* Rust (`export.rs:1637-1772`, native only): writes GLB to `$TMP/forma_blend_bridge_<pid>_<seq>.glb`, finds Blender via `BLENDER_BIN` → `blender` on PATH (→ macOS app path), runs
  `blender --background --factory-startup --python-expr "import bpy; bpy.ops.wm.read_factory_settings(use_empty=True); bpy.ops.import_scene.gltf(filepath=<tmp>); bpy.ops.wm.save_as_mainfile(filepath=<abs out>)"`
  (paths embedded with Rust `{:?}` Debug quoting — non-ASCII paths may produce `\u{..}` escapes Python doesn't parse [M]); polls `try_wait` every 25 ms with `BLENDER_TIMEOUT_SECS` (default 60, clamp 5–600); returns stderr on failure; deletes temp GLB. Used by `Scene::export_scene_path` for `.blend` (scene.rs:548-560) and `write_blend_with_unit` (1775).
* Node (`bin/blend-bridge.mjs:16-66`): identical one-liner with `JSON.stringify` quoting, `execFile` with timeout, same env vars; used by `bin/forma.mjs` and `bin/forma-mcp.mjs` for `.blend`.
* It is **one-way, stateless, no add-on, no keyframes, no reverse import**; Blender's glTF importer handles Y-up→Z-up and metres. `bench/verify.py:172-200` has a similar headless-bpy import check.
* For the two-way bridge reuse only the *runner pattern* (binary discovery, timeout, temp files); generate a real Python script file (not `--python-expr`) and pass args after `--` as JSON paths.

### 15.5 `bridge` module design (Rust) and Rust vs Python split

Schema in — `forma.world.scene/v1` (JSON manifest + companion GLB, or GLB-only with extras):
```jsonc
{ "schema": "forma.world.scene/v1", "source": {"blender": "4.x", "file": "...", "unit_scale": 1.0, "up": "Z"},
  "fps": 24, "frame_range": [1, 240],
  "geometry": {"glb": "scene.glb"},                    // exported by add-on: evaluated meshes, export_extras=True, skins, no Draco
  "objects": [ { "name": "Chair.001", "type": "MESH|ARMATURE|CAMERA|EMPTY", "parent": "Room", "parent_bone": null,
                 "matrix_world": [16], "collection": "Furniture",
                 "physics": {"role": "static|dynamic|kinematic|character", "mass": null, "density": null,
                             "friction": 0.6, "restitution": 0.1, "shape": "auto|hull|box|mesh", "material": "oak"},
                 "affordances": ["seat"] } ],
  "armatures": [ { "name": "Hero", "bones": [ {"name": "thigh.L", "parent": "pelvis", "head": [3], "tail": [3], "roll": 0.0,
                   "rest_matrix_local": [16], "use_deform": true } ], "mesh_children": ["HeroBody"] } ],
  "rigid_body_constraints": [ {"type": "HINGE", "a": "Door", "b": "Frame", "pivot": [3], "axis": [3], "limits": [0, 1.6]} ],
  "cameras": [ {"name": "Cam", "lens_mm": 50, "sensor_mm": 36, "clip": [0.1, 100]} ] }
```
Schema out — `forma.world.bake/v1` (keyframe package):
```jsonc
{ "schema": "forma.world.bake/v1", "fps": 24, "frame_start": 1, "unit_scale": 1.0, "space": "blender_world_Z_up",
  "objects": { "Ball": { "loc": [[x,y,z],...], "rot_quat": [[w,x,y,z],...], "scale": null } },   // per frame, Blender quat order wxyz
  "armatures": { "Hero": { "root_loc": [...], "bones": { "thigh.L": {"rot_quat": [...]} } } },   // pose-bone matrix_basis space
  "markers": [ {"frame": 37, "name": "contact:Ball/Floor"} ],
  "lint": [ {"code": "FOOT_SKATE", "subject": "Hero/foot.L", "frames": [12,18], "value": 0.042} ],
  "cameras": { "Cam": {...} }, "glb": "anim.glb" /* optional animated glTF */ }
```
Belongs in **Rust (`bridge/`)**: schema types + versioning/validation (serde), per-node GLB reader (`gltf_in`), name mapping, units (Blender unit_scale ↔ `Unit`), rest/pose math (convert world-space solver output into Blender `matrix_basis` per pose bone using the dumped rest matrices; object local vs parent space), retargeting/bone mapping, resampling to fps, quaternion continuity (hemisphere flips), contact markers, animated/skinned GLB writer (`gltf_out`), bake writer, headless Blender runner for CI round-trips (`blend.rs`). Rationale: deterministic, testable without Blender, reusable from CLI/MCP.
Belongs in **Python add-on** (`addons/blender/forma_world/`, thin): UI panels & custom properties (physics role/material/affordance per object), exporting the evaluated depsgraph (modifiers applied, triangulated) via `bpy.ops.export_scene.gltf(export_extras=True, export_skins=True, export_draco_mesh_compression_enable=False, export_apply=True)` + JSON manifest (armature rest data, rigid-body settings, constraints, scene unit/fps), invoking `forma-world` (subprocess CLI, JSON over files/stdout), and applying the bake (create Actions/fcurves with `keyframe_points.foreach_set`, set `rotation_mode='QUATERNION'`, markers, optional NLA strips, camera keys). No physics/math in Python beyond matrix plumbing.
Round-trip test: `tests/bridge_roundtrip.rs` (pure Rust, synthetic dump) + optional E2E that runs Blender when `BLENDER_BIN` is set (mirrors `bench/verify.py`).
