# Scene manifest — `forma.scene/1`

Written by the bridge worker's `scene.pull` (`blender/forma_bridge/pull.py`), read by
`forma_world::bridge::load::load_scene` (`crates/forma-world/src/bridge/load.rs`; serde
mirror in `schema.rs`). Design background: `docs/world/research/R7_blender_bridge.md` §3.

## Layout

```
<out>/scene.json          the manifest (UTF-8 JSON, sorted keys, no timestamps)
<out>/buffers/geom.bin    object-mesh positions / triangles / material indices
<out>/buffers/skin.bin    skinned-mesh rest positions / triangles / weights
<out>/buffers/samples.bin per-frame samples
```

`out` is a path inside the worker's job directory. Only buffers that hold data are listed.

## Conventions

* Right-handed, **Z up**, Blender's forward `-Y`. Lengths in **metres**: every length is
  Blender units × `frame_of_reference.bu_to_m` (and × the armature's uniform object scale
  for armature-space values). Angles in radians unless the key says `_deg`.
* Matrices: 16 numbers, **row-major** (`m[r*4+c]`, translation in `m[3], m[7], m[11]`).
  Object `matrix_world` keeps the object's scale/shear in its 3×3 part and has its
  translation in metres (world_m = A · local_m + t_m with local_m = Blender local × bu_to_m).
* Quaternions: `w, x, y, z`, `w ≥ 0` where a single orientation is reported.
* Array references `{"buf", "offset", "dtype", "shape"}`: little-endian, C order, `offset`
  8-byte aligned, dtype one of `<f8 <f4 <i4 <u4 <i2 <u2`. `buffers[]` lists
  `{name, bytes, sha256}`; readers must check both.
* **Deterministic**: the same file and arguments give byte-identical output across
  processes (tested on every fixture). Objects, meshes, materials, bones are sorted by
  name; mesh ids are assigned in that order; `pull_id = "pull_" + sha256(body)[:16]`.

## Top level

| key | content |
|---|---|
| `schema` | `"forma.scene/1"` |
| `source` | `blend_path_rel`, `blend_sha256`, `blend_dirty`, `blender_version [M,m,p]`, `python`, `worker`, `frame` (pulled frame), `scene`, `detail` (`full`/`physics`), `depsgraph_mode`, `pull_id` |
| `frame_of_reference` | `up "+Z"`, `forward "-Y"`, `handedness "right"`, `bu_to_m`, `unit_system`, `length_unit`, `mass_unit`, `units_confidence` (1.0 metric/imperial, lower for `NONE`) |
| `time` | `fps` (= fps/fps_base), `fps_raw`, `fps_base`, `frame_start`, `frame_end`, `frame_step`, `frame_current`, `frame_map [old,new]` |
| `physics` | `gravity_raw` (BU/s², as stored), `gravity_m_s2`, `use_gravity`, `rigidbody_world` (`enabled`, `collection`, `time_scale`, `substeps_per_frame`, `solver_iterations`, `use_split_impulse`, `effector_gravity_weight`, `cache{frame_start, frame_end, is_baked}`) or `null` |
| `objects[]` | see below; includes evaluated instances |
| `meshes[]` | `id "mesh:N"`, `source`, `n_verts`, `n_tris`, `positions <f4 [V,3]`, `triangles <u4 [T,3]`, `tri_material <u2 [T]`, `tri_smooth <u2 [T]` (1 = smooth-shaded triangle), `n_sharp_edges`, `custom_normals`, `space "object"`, `units "m"`, `aabb_m`, `sha256` (content hash; see the dedupe note below) |
| `materials[]` | `name`, `base_color_linear [r,g,b,a]`, `base_color_source`, `metallic`, `roughness`, `custom_props`; shading (for the film snapshot): `surface_node` (type of the node feeding the active output's Surface, `"NONE"` without nodes, `null` when unlinked), `emission_linear [r,g,b]` (colour × strength), `alpha`, `transmission`, `linked_inputs` (surface-node inputs driven by other nodes), `node_types`, Principled only: `lobes {input: value}` (Subsurface/Coat/Sheen/Transmission Weight, Specular IOR Level, Anisotropic, Thin Film Thickness, IOR); Emission/Diffuse/Glossy/Metallic: `surface_color`, `surface_roughness`. Materials named in any object or instance slot are included |
| `cameras[]` | `object`, `data`, `is_scene_camera`, `type` (`PERSP/ORTHO/PANO`), `lens_mm`, `lens_unit`, `angle_rad`, `angle_x_rad`, `angle_y_rad`, `sensor_width_mm`, `sensor_height_mm`, `sensor_fit`, `shift [x,y]`, `clip_m [near,far]`, `ortho_scale_m`, `dof{use, focus_object, focus_distance_m, fstop}`, `resolution [x,y]`, `resolution_percentage`, `pixel_aspect [x,y]`, `matrix_world`, `samples_ref` |
| `lights[]` | `object`, `data`, `type`, `color`, `energy`, `energy_unit` (`W`, `W/m2` for sun), `use_shadow`, `shadow_soft_size_m`, `matrix_world`, `exposure`, `normalize`, `use_temperature`, `temperature_color`, `use_soft_falloff`, `visible_render` (renders, collections included); AREA: `shape`, `size_m`, `size_y_m`, `spread_rad`; SPOT: `spot_size_rad`, `spot_blend`, `use_square`; SUN: `angle_rad` |
| `world` | `null` or `{name, color, surface_node, background_color, background_strength, linked_inputs, node_types}` (Background node feeding the world output) |
| `armatures[]` | see below (`detail: full` only) |
| `skins[]` | skinned meshes (`detail: full` only) |
| `samples[]` | per-frame series (when requested) |
| `warnings[]` | `{code, subject, message?, …}` |
| `buffers[]` | `{name, bytes, sha256}` |

### `objects[]`

`name` (instances: `"<instancer>/<object>#<persistent id>"`), `name_full`, `type`, `data`,
`parent`, `parent_type`, `parent_bone`, `matrix_world` (evaluated, metres), `visible_render`,
`visible_render_effective` (not `hide_render` and reachable from the scene collection through
collections none of which is disabled for rendering; instances: their instancer's value),
`visible_viewport`, `in_view_layer`, `collections`, `is_instance`, `instancer`, `mesh_ref`
(evaluated mesh incl. modifiers, or `null`), `material_slots` (names, `null` for empty),
`rigid_body` (`type ACTIVE/PASSIVE`, `enabled`, `kinematic`, `mass_kg`, `friction`,
`restitution`, `collision_shape`, `collision_margin`, `use_margin`, `mesh_source`,
`linear_damping`, `angular_damping`, `collision_collections`), `armature_binding`
(`armature`, `modifier`, `modifier_index`, `skin_ref`) for meshes deformed by an armature,
`uid` (`ids.stamp`), `fingerprint`, `animated`, `custom_props` (JSON-safe; ID pointers as
`{id_type, name}`).

Skinned meshes are extracted with the armature at **rest** (`pose_position = REST`
temporarily) and their binding is given in `skins[]`; their `mesh_ref` is the rest mesh.

### `armatures[]`

`object`, `data`, `uid`, `pose_position`, `rig_family {guess, score, scores, control_rig}`
(guess ∈ `MIXAMO RIGIFY_GENERATED RIGIFY_METARIG AUTO_RIG_PRO UNREAL VROID CHARACTER_CREATOR
DAZ_GENESIS8 GENERIC`; a hint only), `rest_fingerprint` (16 hex; echoed into bake packages),
`matrix_world`, `armature_unit_m` (= bu_to_m × uniform object scale; armature-space values
below are multiplied by it), `object_scale`, `uniform_scale`, `world_rigid {location_m,
rotation_wxyz}` (`world_from_armature` without scale), `parent`, `bone_collections`,
`bones[]`, `sole_points [{bone, point_m}]`, `sole {height_m, band_m, up_armature, n_band_verts}`,
`skins [ids]`, `animation` (`active_action`, `active_slot`, `use_nla`, `action_blend_type`,
`action_influence`, `nla_tracks[{name, mute, is_solo, strips[…]}]`, `n_drivers`) or `null`.

Bones are listed parent-first. Each bone: `name`, `parent`, `children`, `use_deform`,
`use_connect`, `inherit_rotation`, `inherit_scale`, `use_local_location`, `head_m`, `tail_m`,
`length_m`, `matrix_local` (rest `armature_from_bone`, metres), `collections`,
`fingerprint`, `bbone_segments`, `pose {rotation_mode, matrix_basis, loc_m, rot_wxyz, scale,
matrix_armature, locks}`, `constraints [{name, type, mute, influence, target?, subtarget?, pole_target?, pole_subtarget?}]`,
`driven_channels`, `custom_props`, `capsule` (`radius_m`, `length_m`, `y_range_m`, `axis`,
`volume_m3`, `n_verts`, `weight_threshold`, `radius_percentile`, `fit_rms_m`,
`provenance "estimated:capsule_fit"`) or `null`.

### `skins[]`

`id "skin:<object>"`, `mesh_object`, `armature`, `modifier`, `modifier_index`,
`modifiers_before`, `use_vertex_groups`, `use_bone_envelopes`, `preserve_volume`,
`joint_names` (deform vertex groups that name bones), `max_influences` (≤ 8; extra weights
dropped with `SKIN_INFLUENCES_TRUNCATED`), `n_verts`, `n_tris`, `space "armature"`,
`units "m"`, `topology "original_mesh"`, `weight_topology_matches_eval`,
`rest_positions <f4 [V,3]`, `triangles <u4 [T,3]`, `joint_index <i2 [V,K]` (−1 = none),
`joint_weight <f4 [V,K]` (normalised per vertex), `tri_material <u2 [T]`, `tri_smooth <u2 [T]`,
`modifiers_after` (render-visible modifier types after the armature modifier),
`n_sharp_edges`, `shape_keys` (count; not applied).

Mesh dedupe note: `meshes[]` are deduplicated by positions, triangles, material indices and
source. `tri_smooth`, `n_sharp_edges` and `custom_normals` are not part of that key, so two
objects whose evaluated meshes differ only in shading (e.g. one has a Smooth-by-Angle
modifier) share the first one's shading flags.

### `samples[]`

Requested with `scene.pull {samples: {frames: "scene" | "current" | [a, b], objects:
"animated" | "all" | "none" | [names], armatures: bool}}`.

| kind | fields |
|---|---|
| `object_matrix_world` | `id "objects"`, `frames [first,last]`, `frame_list <i4 [F]`, `names`, `data <f8 [F,N,4,4]` (world, metres) |
| `camera` | `id "cam:<name>"`, `object`, `frame_list`, `matrix_world <f8 [F,4,4]`, `lens_mm <f8 [F]` |
| `bone_matrix_armature` | `id "pose:<armature>"`, `object`, `frame_list`, `bones` (parent-first), `data <f8 [F,B,4,4]` (armature space, metres) |

## Warning codes

`OBJECT_NOT_IN_VIEW_LAYER` (one entry with `count` and `objects`), `UNITS_NONE`,
`FRAME_MAP_REMAPPED`, `ARMATURE_NONUNIFORM_SCALE`, `ARMATURE_MIRRORED`,
`ARMATURE_PARENT_DEFORM`, `SKIN_INFLUENCES_TRUNCATED`, `SKIN_UNWEIGHTED_VERTS`,
`SKIN_TOPOLOGY_CHANGED_BEFORE_ARMATURE`, `SKIN_MULTIPLE_ARMATURES`, `SCRIPTED_DRIVERS`,
`UNSUPPORTED_SIM`. `scene.summary` adds `REST_POSITION_ON`, `UNITS_SCALED_PHYSICS`, `NO_CAMERA`.

## Loader (`load_scene`) contract

`LoadedScene { meta, objects, skinned, rigs: Vec<RigDump>, rig_extras, cameras, lights,
object_samples: Option<Trajectory>, sample_frames, bone_samples, warnings, materials,
world }`.

* Render extras are optional keys: pulls that predate them load with neutral values
  (`tri_smooth: None`, `render_visible = visible_render`, lights visible, exposure 0,
  normalize on, materials with `has_shading: false`, `world: None`).

* `objects`: every non-skinned `MESH` object with triangles (instances included). `pose` is
  the rigid part of `matrix_world` (Gram-Schmidt `A = R·K`); `mesh` holds `K · positions`
  so scale/shear live in the geometry; mirrored objects get reversed winding.
  `watertight` = every directed edge has exactly one reverse. Equal `(mesh, K)` pairs share
  an `Arc` (K compared to 1e-6: Blender matrices are single precision).
* Rigid-body data is a hint (`RigidBodyHint`): `ACTIVE→Dynamic`, `PASSIVE→Static`,
  kinematic → `Kinematic`; declared mass/friction/restitution as stored.
* No mass properties and no role mapping are computed here.

## Versions

Produced identically (byte-equal across processes; same numbers across versions) by
Blender 4.5.17 LTS, 5.2.5 LTS and 5.3.0 binaries and the `bpy` 5.3.0 module; version
branching lives only in `blender/forma_bridge/compat.py`.
