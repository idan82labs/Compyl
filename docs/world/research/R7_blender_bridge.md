# R7 — Forma ⇄ Blender bridge: implementation-ready design

Date: 2026-12-05. Author: research subagent (Blender pipeline TD / Python API).
Scope: two-way bridge between the headless Rust "world engine" (Forma kernel) and stock Blender, usable by an LLM agent through MCP/CLI.

**Coordinator constraints applied throughout (these override the original brief where they conflict):**
1. Blender runs **headless** (`blender -b` / `import bpy`). Headless is the PRIMARY transport. An interactive add-on/socket server is a secondary option.
2. **Any user, any setup**: no assumptions about rig type, Blender version, OS or GPU. Everything is auto-detected, reports a confidence, and has a fallback.
3. North star: **remove Blender know-how and trial-and-error**. See §10 "Know-how as code": preflight checks, automatic fixes, and intent-level presets.

**Evidence labels.** `[V: Sx]` means I verified it against source Sx in the source list at the end (§14). `[R]` means recalled and not re-verified in this session; treat it as a hypothesis to test. `[R-hi]` means recalled with high confidence: a stable, long-standing fact. `[3P]` means a third-party measurement: verified that the source says it, but not an official Blender statement. Every API detail that changed between versions is marked `[V]`. If I could not verify one, it is marked `[R]` and guarded at runtime with `hasattr`/`try`.

---

## 0. Executive summary

- **Versions to support (Dec 2026):** Blender **5.3** (current stable, 10 Nov 2026), **5.2 LTS** (to Jul 2028), **4.5 LTS** (to Jul 2027). **4.2 LTS reached end of life in July 2026**; support it best-effort only. `[V: S1]`
- **Biggest API break for us:** Blender 5.0 **removed the legacy Action API** (`action.fcurves`, `action.groups`, `action.id_root`). Animation is written through **slots → layers → strips → channelbags**, introduced in 4.4. `[V: S2, S3]` The push code therefore has exactly two paths: `>= (4,4)` slotted and `< (4,4)` legacy.
- **Transport:** one **long-lived headless Blender worker per blend file**. It is started as `blender -b --factory-startup --python forma_worker.py -- --ipc stdio` and receives JSON-lines declarative commands. Measured cold start is **0.46 s (Apple M4)** to **1.59 s (Windows/Ryzen)** on 5.2.2 `[3P: S18]`. GPU kernel/shader warm-up comes on top: **8–9 s first Cycles render per session on an RTX 4090** `[3P: S37]`, and about 3.2 s for the first EEVEE frame versus 0.75 s steady state `[3P: S20]`. Restarting Blender per item measured **19.1× (EEVEE) and 6.3× (Cycles) slower** than one process for 100 items `[3P: S18]`. A persistent worker amortises all of this. Secondary path: an interactive add-on (Blender extension) that drains the same command queue on the main thread with `bpy.app.timers`. Tertiary path: file-drop packages.
- **No raw `exec`.** Both existing MCP servers (Blender Lab's official one and the community `blender-mcp`) execute LLM-written Python. Blender Lab itself warns: "will execute LLM generated code in Blender without any guards" `[V: S26]`. We expose about 20 declarative commands instead (§7).
- **PULL format:** our own **manifest JSON plus raw little-endian binary buffers**, Blender-native Z-up, with lengths converted to metres. glTF is offered only as an optional visual proxy. glTF drops what the engine needs: rigid-body settings, gravity, unit scale, bone tails/roll, deform flags, constraints, bone collections, and per-bone custom props. It also forces Y-up. `[V: S29]`
- **PUSH:** analytic per-bone `matrix_basis` solve for deform-only rigs (Mixamo, UE, VRM, CC, Daz). For control rigs (Rigify, ARP, custom IK) we use a **proxy-armature + Copy Transforms + visual bake**. Results always go into a **new Action on a new NLA track**, so the user's action is never modified. We also write a **relocatable `.blend` library** of our datablocks with `bpy.data.libraries.write()` `[V: S33]`, which the user can append.
- **Render:** lint-gated pipeline: `lint → proof (EEVEE, low-res, every Nth frame) → auto-metrics → final (only dirty frame ranges)`. The render device is auto-discovered as OPTIX→CUDA→HIP→ONEAPI→METAL→CPU and verified. The #1 silent failure is **headless renders running on the CPU**: with `--factory-startup` the user's device preferences are not loaded `[V: S11, S25]`. The #2 is **OIDN denoising on the CPU** (`denoising_use_gpu` off): 5.5–11.8 s versus 1.6–2.1 s per Full HD frame on an RTX 4090 `[3P: S37]`.

---

## 1. Version matrix

| Item | 4.2 LTS (EOL Jul 2026) | 4.5 LTS (→ Jul 2027) | 5.0 (Nov 2025) | 5.1 (Mar 2026) | 5.2 LTS (→ Jul 2028) | 5.3 (current, Nov 2026) |
|---|---|---|---|---|---|---|
| Support status for us | best-effort, read-only tests | **supported** | not targeted (superseded) | not targeted | **primary LTS** | **primary current** |
| Bundled Python | 3.11 `[R-hi]` | 3.11 `[R-hi]` | 3.11 `[R-hi]` (5.0 notes list no upgrade `[V: S2]`) | **3.13** `[V: S4]` | 3.13 `[V: S4 implies]` | 3.13 (`bpy` 5.3 wheel requires `==3.13.*`) `[V: S9]` |
| Actions | legacy (`action.fcurves`) | **slotted** (4.4+) with the legacy API as a back-compat shim acting on the first slot `[V: S3]` | legacy API **removed** `[V: S2]` | slotted | slotted | slotted; new `convert_rotation_mode`, world-space copy/paste ops `[V: S8]` |
| `channelbag.fcurves.new` | n/a | `new(data_path, *, index=0)` (no group arg) `[V: S33 4.4 page]` | adds `group_name=`, `fcurves.ensure()`, `anim_utils.action_ensure_channelbag_for_slot()` `[V: S2]` | same | same | same |
| EEVEE engine id | `BLENDER_EEVEE_NEXT` (EEVEE Next introduced in 4.2) `[R-hi]` | `BLENDER_EEVEE_NEXT` | **`BLENDER_EEVEE`** `[V: S2]` | `BLENDER_EEVEE` | `BLENDER_EEVEE` | `BLENDER_EEVEE` |
| GPU backend default (Win x64/Linux) | OpenGL | OpenGL (Vulkan "on par", opt-in) `[V: S40]` | OpenGL | OpenGL | OpenGL | **Vulkan default** (macOS Metal, Win-ARM OpenGL) `[V: S40]` |
| Headless GPU context | Linux EGL fallback in background mode (since 3.4) `[V: S13]`; Windows needs a desktop session `[3P: S41]` | + Vulkan headless (merged for 4.4) `[V: S14]` | same | same | **`gpu.init()`** to initialise the GPU backend in `--background` `[V: S5]` | same |
| Cycles devices | CPU/CUDA/OPTIX/HIP/ONEAPI/METAL | same | sm_50 minimum `[V: S15]` | HIP-RT on by default for AMD `[V: S15]` | OptiX needs NVIDIA driver ≥ 575; texture cache (`.tx`) added `[V: S15]` | DLSS **viewport-only** denoiser (driver ≥ 620); RTX Spark support `[V: S15]` |
| Path guiding | CPU only `[V: S16]` | CPU only | CPU only | CPU only | CPU only | CPU only `[V: S16]` |
| OIDN on GPU | yes (since 4.1, RTX/GTX16xx) `[V: S36]` | yes | yes | yes | not on AMD RDNA2 `[V: S15]` | yes |
| Extensions platform (`blender_manifest.toml`) | introduced in 4.2 `[V: S39]` | yes | yes | yes | yes | yes; extension-defined asset libraries `[V: S6]` |
| `bpy.props` data via `scene['cycles']` | works (unsupported) | works | **broken**: use RNA attributes `[V: S2]` | — | — | — |
| `ImageFormatSettings.media_type` | n/a | n/a | **must be set before `file_format`** `[V: S2]` | — | — | — |
| Compositor tree | `scene.node_tree` | `scene.node_tree` | `scene.compositing_node_group` (`node_tree` removed) `[V: S2]` | — | — | — |
| GN modifier inputs | `mod["Input_2"]` | same | same | same | **`mod.properties.inputs.<id>.value`** `[V: S5]` | same |
| New physics | Bullet rigid body | same | same | same | **experimental GN XPBD cloth/hair** (not rigid) `[V: S7]` | same |
| Colour management | AgX default since 4.0 `[V: S34]` | AgX | AgX | AgX | AgX | + `interop_id` for colour spaces `[V: S6]` |
| `bpy` wheel on PyPI | 4.2.x wheels kept to 4.2.23 `[V: S9]` | 4.5.x (to 4.5.15) | — | — | (5.2.x) `[R]` | 5.3.0, Python 3.13 `[V: S9]` |

**Command-line facts (all `[V: S10]` unless noted):**
- `-b/--background`. `-P/--python FILE`. `--python-expr EXPR` takes a multi-line script, limited only by the OS argument length. `--python-exit-code N` makes an uncaught exception return N; **always pass it**, or failures exit 0. `-y/--enable-autoexec` / `-Y` (default is autoexec disabled). `--factory-startup` skips user `startup.blend`. `--addons a,b`. `-c/--command` implies background, e.g. `--command maketx` `[V: S15]`. `--disable-depsgraph-on-file-load` skips building and evaluating view-layer depsgraphs on load, which matters for heavy GN files `[V: S10, S21]`.
- Render: `-E ENGINE`, `-s/-e/-j`, `-f 1,5,10..20` (comma lists and `..` ranges), `-a`, `-o //path_####`, `-F PNG|OPEN_EXR|FFMPEG…`, `-t threads`. Cycles flags go after `--`: `-- --cycles-device OPTIX` (or `CUDA|HIP|ONEAPI|METAL|CPU`, optionally `+CPU`) and `--cycles-print-stats`.
- GPU: `--gpu-backend vulkan|metal|opengl`. `--gpu-device <idx|vendor/device/idx>` is **Vulkan only**.
- **Arguments execute in order:** the `.blend` file must come before `-f/-a`, and `-a`/`-f` render immediately when parsed.
- `bpy` as a module behaves as if `--factory-startup` was passed. It has **no command-line arguments**, so `--threads` and `--log` have no equivalent. It does not install Blender's signal handlers or crash logs. It holds a single `.blend` at a time and cannot be reloaded (`importlib.reload` raises). `[V: S11]`. GPU: "on Linux, using the GPU to render is supported (for EEVEE rendering)" from `bpy` `[V: S12]`. Whether PyPI wheels include CUDA/OptiX kernels is **unverified** `[R]`. Recommendation: use the official Blender binary for all rendering, and the `bpy` wheel only for CI/data tasks.

---

## 2. Existing repo baseline (Forma, read-only)

From `/home/user/wrong-nebula/forma` (data only):
- `bin/blend-bridge.mjs` and `crates/forma-core/src/export.rs::write_blend_from_glb_bytes` give a **one-way** GLB → `.blend` conversion. It spawns `blender --background --factory-startup --python-expr "<read_factory_settings(use_empty=True); import_scene.gltf; save_as_mainfile>"`. Binary lookup: `BLENDER_BIN`, then `blender` on PATH, then the macOS app path. Timeout comes from `BLENDER_TIMEOUT_SECS` (default 60 s, max 600 s).
- `export.rs` writes glTF with `asset.extras.forma_yup` and scales from `Unit` to metres. `import.rs` reads GLB **static meshes only**: positions, indices, node TRS, PBR materials. It has no skins, joints or animation. It converts glTF Y-up to Forma Z-up via `(x,y,z)→(x,-z,y)` unless `forma_yup` says otherwise. **Forma is Z-up internally, the same as Blender.**
- Licence: **GPL-3.0**. Python that runs inside Blender (`import bpy`) is GPL-bound in any case, so the bridge add-on/worker script should be GPL-3.0-or-later, like the Blender Lab MCP add-on `[V: S26]`. Flag for the lead: if the product *links* Forma, the product inherits GPL obligations. Product/legal decision, outside this report's scope.

Implication: the existing path can stay for "engine → new .blend" scene export. The bridge needs a new **pull** path that understands Blender semantics, and a new **push** path that writes into existing user files without destroying anything.

---

## 3. Scene-dump schema (PULL)

### 3.1 Decision: manifest + raw buffers primary; GLB optional proxy

| Need | glTF exporter gives it? `[V: S29]` | Sidecar needed |
|---|---|---|
| Evaluated meshes (modifiers applied) | yes (`export_apply`) | — |
| GN instances | "experimental" option only | yes: we read `depsgraph.object_instances` directly |
| Object hierarchy + world matrices | yes, but converted to **Y-up** (`export_yup` default True) | we keep Z-up |
| Units | glTF metres; the exporter applies `scale_length` `[R]` | record `scale_length` and system explicitly |
| Cameras / punctual lights | yes (`export_cameras`, `export_lights`, KHR_lights_punctual) | sensor fit, shift, DoF, clip need the sidecar |
| Skins / joints / inverse bind matrices | yes (`export_skins`), influences capped (4/8 by default) | bone **tails, roll, `use_deform`, inherit flags, constraints, bone collections, IK** need the sidecar |
| Animations | yes, sampled; modes Actions/NLA/Scene | we need pose state per frame for *our* rig solver; sidecar |
| Custom properties | object-level `extras` (`export_extras`) | bone/pose-bone props need the sidecar |
| Rigid body world/object settings, gravity | **no** | sidecar |
| Material base colour | yes (PBR) | name + base colour is cheap in the sidecar anyway |
| Performance | Python exporter, minutes on large scenes `[R]` | `foreach_get` + numpy is roughly 10–100× faster `[R]` |

Conclusion: the **primary PULL artefact is `forma_scene/`**: `scene.json` (manifest), `buffers/*.bin` (raw LE arrays, offsets in the manifest), and an optional `proxy.glb`. The proxy is exported with `export_apply=True, export_yup=True, export_skins=True, export_animations=False, export_extras=True, export_cameras=True` for engine visual debugging and for reuse of Forma's existing GLB reader. The package is **relocatable**: all paths are relative, and every buffer is content-addressed (`sha256`).

### 3.2 Coordinate and unit normalisation (written into the manifest)

- Blender is always **right-handed, Z-up**. Characters conventionally face **−Y** `[R-hi]`. Forma is Z-up `[V: S44]`. **No axis conversion is needed between Blender and Forma.** Record `up:"+Z", forward:"-Y", handedness:"right"`.
- Lengths: Blender units (BU) × `unit_settings.scale_length` = metres when `system=='METRIC'` or `'IMPERIAL'` (scale_length is metres per BU) `[R-hi]`. With `system=='NONE'`, assume 1 BU = 1 m and set `units.confidence=0.6`. **All lengths in the dump are metres.** Store `bu_to_m` so PUSH can convert back.
- Gravity: `scene.gravity` defaults to `(0,0,-9.81)` and `scene.use_gravity` to True `[V: S33]`. Whether gravity is in BU/s² or m/s² when `scale_length≠1` is **unverified** `[R]`. Export both raw and metre-converted values, and raise preflight `UNITS_SCALED_PHYSICS` when `scale_length≠1` and rigid bodies exist.
- Time: `render.fps / render.fps_base`, `frame_start/end/step`, `frame_current`, **and `render.frame_map_old/new`** (time remap; a common surprise) `[R-hi]`.

### 3.3 `scene.json`, field by field

```jsonc
{
  "schema": "forma.scene/1",
  "source": {
    "blend_path_rel": "shot010.blend", "blend_sha256": "…",
    "blender_version": [5,3,0], "python": "3.13.x",
    "pull_id": "uuid4", "pulled_at": "ISO8601", "worker": "forma-blender 0.1.0",
    "frame": 1, "depsgraph_mode": "RENDER|VIEWPORT"
  },
  "frame_of_reference": { "up": "+Z", "forward": "-Y", "handedness": "right",
                          "bu_to_m": 1.0, "unit_system": "METRIC", "length_unit": "METERS",
                          "mass_unit": "KILOGRAMS", "units_confidence": 1.0 },
  "time": { "fps": 24, "fps_base": 1.0, "frame_start": 1, "frame_end": 120, "frame_step": 1,
            "frame_map": [100,100], "frame_current": 1 },
  "physics": {
    "gravity_raw": [0,0,-9.81], "gravity_m_s2": [0,0,-9.81], "use_gravity": true,
    "rigidbody_world": null | { "enabled": true, "collection": "RigidBodyWorld",
       "time_scale": 1.0, "substeps_per_frame": 10, "solver_iterations": 10,
       "use_split_impulse": false, "effector_gravity_weight": 1.0,
       "cache": {"frame_start":1, "frame_end":250, "is_baked": false} }
  },
  "ids": {                                   // stable-ID table (see §3.5)
    "obj:Hero": { "uid": "8f…", "uid_source": "custom_prop|fingerprint", "fingerprint": "…" }
  },
  "objects": [ {
    "name": "Hero_body", "name_full": "Hero_body", "uid": "…", "type": "MESH",
    "parent": "Hero_rig", "parent_type": "OBJECT|ARMATURE|BONE", "parent_bone": null,
    "matrix_world": [16 floats, row-major, metres],      // evaluated
    "matrix_parent_inverse": [16],
    "visible_render": true, "visible_viewport": true, "in_view_layer": true,
    "collections": ["CHR"], "is_instance": false, "instancer": null,
    "mesh_ref": "mesh:3",                      // prototype id; instances share
    "material_slots": ["skin", "cloth"],
    "rigid_body": null | { "type": "ACTIVE|PASSIVE", "enabled": true, "kinematic": false,
        "mass_kg": 1.0, "friction": 0.5, "restitution": 0.0,
        "collision_shape": "CONVEX_HULL", "collision_margin": 0.04, "use_margin": false,
        "mesh_source": "BASE|DEFORM|FINAL", "linear_damping": 0.04, "angular_damping": 0.1,
        "collision_collections": [0] },
    "armature_binding": null | { "armature": "Hero_rig", "modifier": "Armature",
        "modifier_index": 2, "modifiers_before": ["Mirror"], "use_vertex_groups": true,
        "use_bone_envelopes": false, "preserve_volume": false, "weights_ref": "skin:1" },
    "shape_keys": { "count": 52, "animated": true },       // recorded, not used (see 3.6)
    "custom_props": { "forma_uid": "…" }                   // JSON-safe subset only
  } ],
  "meshes": [ { "id": "mesh:3", "source": "evaluated", "n_verts": 12034, "n_tris": 23880,
      "positions": {"buf":"b0","offset":0,"dtype":"f32","shape":[12034,3],"space":"object","units":"m"},
      "triangles": {"buf":"b0","offset":144408,"dtype":"u32","shape":[23880,3]},
      "tri_material": {"buf":"b0","offset":…,"dtype":"u16","shape":[23880]},
      "aabb_m": [[…],[…]], "sha256": "…" } ],
  "materials": [ { "name": "skin", "base_color_linear": [0.8,0.6,0.5,1.0],
      "base_color_source": "principled_input|viewport_color|default",
      "physical_guess": {"class":"skin","friction":0.6,"confidence":0.3} } ],
  "cameras": [ { "object": "CAM_main", "is_scene_camera": true, "type": "PERSP",
      "lens_mm": 50, "sensor_width_mm": 36, "sensor_height_mm": 24, "sensor_fit": "AUTO",
      "shift": [0,0], "clip": [0.1, 1000], "ortho_scale": null,
      "dof": {"use": false, "focus_object": null, "focus_distance_m": 10, "fstop": 2.8},
      "animated": true, "samples_ref": "camtrack:0" } ],
  "lights": [ { "object": "KEY", "type": "AREA", "color": [1,1,1], "energy_w": 300,
      "size_m": 1.0, "spot_size": null, "use_shadow": true } ],   // preview only
  "armatures": [ { "object": "Hero_rig", "uid": "…", "data": "Hero_rig_data",
      "pose_position": "POSE", "rig_family": {"guess": "RIGIFY_GENERATED", "confidence": 0.92},
      "bone_collections": [ {"name":"DEF","bones":["DEF-spine", "…"], "visible": false} ],
      "bones": [ { "name": "DEF-thigh.L", "parent": "DEF-spine", "children": ["DEF-thigh.L.001"],
          "use_deform": true, "use_connect": false,
          "inherit_rotation": true, "inherit_scale": "FULL", "use_local_location": true,
          "head_m": [x,y,z], "tail_m": [x,y,z], "length_m": 0.21,
          "matrix_local": [16],                      // rest, armature space (Y along bone)
          "collections": ["DEF"],
          "pose": { "rotation_mode": "QUATERNION", "matrix_basis": [16], "matrix_armature": [16],
                    "locks": {"loc":[f,f,f],"rot":[f,f,f],"scale":[f,f,f]} },
          "constraints": [ {"type":"COPY_TRANSFORMS","name":"…","mute":false,"influence":1,
                            "target":"Hero_rig","subtarget":"ORG-thigh.L"} ],
          "ik": null | {"chain_count":2,"target":"…","pole":"…","pole_angle":…},
          "custom_props": {"IK_FK": 0.0},
          "capsule": {"radius_m":0.07,"length_m":0.40,"axis":"Y","volume_m3":0.0061,
                      "n_verts":812,"weight_threshold":0.5,"fit_rms_m":0.006},
          "role": {"name":"LeftUpperLeg","confidence":0.97,"evidence":["name:rigify","topology"]} } ],
      "roles_report_ref": "rigmap:0",                 // see §4
      "animation": { "active_action": "walk", "active_slot": "OBHero_rig",
                     "nla_tracks": [ {"name":"Base","mute":false,"strips":[…]} ],
                     "use_nla": true, "action_blend_type": "REPLACE" } } ],
  "skins": [ { "id": "skin:1", "mesh_object": "Hero_body", "vertex_group_names": ["DEF-spine", "…"],
      "max_influences": 4,
      "joint_index": {"buf":"b1","dtype":"i16","shape":[12034,4]},   // -1 = none
      "joint_weight": {"buf":"b1","dtype":"f32","shape":[12034,4]},  // normalised
      "topology": "original_mesh|evaluated_pre_armature", "weight_topology_matches_eval": true } ],
  "samples": [ { "id": "camtrack:0", "kind": "object_matrix_world", "frames": [1,120],
      "data": {"buf":"b2","dtype":"f32","shape":[120,16]} } ],
  "warnings": [ {"code":"UNITS_SCALED_PHYSICS","severity":"warn","subject":"scene"} ]
}
```

Notes:
- `matrix_local` follows Blender's bone convention: **the bone's local Y axis points head→tail**, and roll rotates around Y `[R-hi]`. Keep the full 4×4. Never re-derive it from head/tail/roll.
- Shape keys: record count and animated flag only. They do not change mass or support and are ignored by physics. Exception: hold the shape-key evaluation constant during PULL so the collision mesh is deterministic.
- Lights are included only for preview rendering and auto-exposure (§10).

### 3.4 Extraction recipe (performance)

- Get the evaluated depsgraph once: `dg = bpy.context.evaluated_depsgraph_get()`. In a file opened with `--disable-depsgraph-on-file-load`, this call builds it on demand `[V: S10]`.
- Iterate `dg.object_instances`. This covers regular objects, collection instances and GN instances. **Copy `inst.matrix_world` and the identity data immediately**: the instance objects are temporary.
- Prototype dedup: for `inst.is_instance`, key by the evaluated data pointer; otherwise key by `obj.original.name_full`.
- Meshes: `me = ob_eval.to_mesh()` (evaluated mesh, works for curves/text/metaballs too) `[V: S33]`, then `me.calc_loop_triangles()`, then `foreach_get('co')` into float32, `loop_triangles.foreach_get('vertices')` into int32, and `foreach_get('material_index')`. Finish with `ob_eval.to_mesh_clear()`.
- Skinned characters: for the **rest** collision proxy, temporarily set `armature.data.pose_position='REST'` `[V: S33]`, call `dg.update()`, extract, then restore. For **per-frame** posed meshes, the engine does not need them: it skins its capsules from bone matrices.
- Vertex weights: `MeshVertex.groups` has no bulk accessor I could verify `[R]`. Use a Python loop over the **original** mesh, cached by mesh hash. If any topology-changing modifier precedes the Armature modifier (Mirror, Subdivision, GN), set `weight_topology_matches_eval=false`. In that case fall back to an evaluation with the armature modifier disabled and `to_mesh(preserve_all_data_layers=True, depsgraph=dg)`; whether that keeps deform weights is `[R]` and must be tested.
- Per-bone capsules: for each deform bone, take the vertices whose dominant weight is that bone (w ≥ 0.5). Transform them into bone-local space (`bone.matrix_local⁻¹ · armature_obj⁻¹ · mesh_world`) and fit a capsule along local Y: radius = 80th percentile of the radial distance, length = Y extent. Volume × body density gives the mass split. Human density is about 1.0–1.07 g/cm³ `[R]`. Engine policy: normalise to the user-specified total mass when one is given.
- Camera/animated objects: `scene.frame_set(f)` per frame is the only safe evaluator. Batch all sampled objects per frame. For about 100 objects and 200 frames this takes seconds `[R]`.
- Big files: opening the `.blend` already evaluates every modifier in background mode (issue #104564: six minutes of GN before the script ran) `[V: S21]`. Use `--disable-depsgraph-on-file-load` for `scene.summary`-type commands that do not need evaluated geometry.

### 3.5 Stable IDs for incremental re-sync

- `ID.session_uid` is "a session-wide unique identifier … that remains the same across renames" `[V: S33]`. It is not designed as a persistent cross-process ID: treat it as **per-process only**, and use it for caching inside the long-lived worker.
- Persistent ID policy, in order:
  1. `forma_uid` custom property (UUID4). It is written only when we are *already writing* (PUSH or an explicit `ids.stamp` command), never silently on PULL. User custom properties stay dict-accessible in 5.x; only `bpy.props`-defined storage changed `[V: S2]`.
  2. `name_full` (includes the library for linked data).
  3. Fingerprint `sha1(type, data.name, n_verts, n_tris, rounded AABB, parent name)` for rename detection.
- Bones: key by `(armature_uid, bone.name)`. Bones can be renamed with the new 5.2 "Duplicate and Rename" operator `[V: S33 5.2 anim]`, so also store a bone fingerprint: rest head/tail rounded to 0.1 mm plus parent.
- Incremental PULL: the worker keeps a `{session_uid → (fingerprint, last_hash)}` map and returns only changed objects (`since_pull_id`). Across processes, fall back to the custom-prop UID or the fingerprint.

### 3.6 What we deliberately ignore
Shape keys (beyond flags), hair/curves dynamics, the 5.2 experimental XPBD cloth/hair `[V: S7]` (recorded as `unsupported_sim` warnings), drivers (listed so preflight can flag them, never evaluated by us), compositor, VSE.

---

## 4. Rig understanding: canonical humanoid roles and mapping

### 4.1 Canonical role set (22 roles; VRM-1.0/Mecanim compatible)

VRM 1.0 *required*: hips, spine, head, and upper leg/lower leg/foot plus upper arm/lower arm/hand on each side (15 required) `[V: S30]`. Unity Mecanim also needs at least 15 bones `[V: S31]`. Our set adds the optional bones that matter for physics and contact:

| # | Role | VRM name | Required | Physics use |
|---|---|---|---|---|
| 1 | Root (ground/motion root, non-deform) | (root, not humanoid) | no | root motion |
| 2 | Hips | hips | **yes** | COM, pelvis capsule |
| 3 | Spine | spine | **yes** | |
| 4 | Chest | chest | no (VRM 0.x required) | |
| 5 | UpperChest | upperChest | no | |
| 6 | Neck | neck | no | |
| 7 | Head | head | **yes** | |
| 8–9 | L/R Shoulder (clavicle) | leftShoulder/rightShoulder | no | |
| 10–11 | L/R UpperArm | leftUpperArm/… | **yes** | |
| 12–13 | L/R LowerArm | leftLowerArm/… | **yes** | |
| 14–15 | L/R Hand | leftHand/… | **yes** | hand contacts |
| 16–17 | L/R UpperLeg | leftUpperLeg/… | **yes** | |
| 18–19 | L/R LowerLeg | leftLowerLeg/… | **yes** | |
| 20–21 | L/R Foot | leftFoot/… | **yes** | foot-skate, support polygon |
| 22–23 | L/R Toes | leftToes/… | no | toe contact, support polygon |

That is 23 roles counting Root. Fingers, eyes and jaw are optional extras, reported but not required. Twist bones (`*_twist`, `*.001` segments) are **not** roles. They are recorded as `segments` of their parent role so PUSH can distribute the rotation (§6.4).

### 4.2 Name tables (known rig families)

All bone names below are `[R]` from memory of each tool's conventions, unless marked otherwise. They must be validated against fixture files in CI (§12). Patterns are case-insensitive regexes after normalisation: lower-case, strip namespace prefixes such as `mixamorig\d*:`; `.L/_L/Left/l_/lf` → side token.

| Family | Detection signature | Hips | Spine chain | Head/Neck | Arm L (sh/up/lo/hand) | Leg L (up/lo/foot/toe) | Root |
|---|---|---|---|---|---|---|---|
| **Mixamo** | prefix `mixamorig:` (sometimes `mixamorig1:`…) | `Hips` | `Spine`,`Spine1`,`Spine2` | `Neck`,`Head` | `LeftShoulder`,`LeftArm`,`LeftForeArm`,`LeftHand` | `LeftUpLeg`,`LeftLeg`,`LeftFoot`,`LeftToeBase` | none (hips carries translation) |
| **Rigify (generated)** | bones `DEF-*`,`ORG-*`,`MCH-*` + `root`; armature data has `rigify_rig_ui`/`rig_id` custom prop `[R]` | `DEF-spine` (pelvis) | `DEF-spine.001…003` | `DEF-spine.004/.005` neck, `DEF-spine.006` head | `DEF-shoulder.L`,`DEF-upper_arm.L`(+`.001`),`DEF-forearm.L`(+`.001`),`DEF-hand.L` | `DEF-thigh.L`(+`.001`),`DEF-shin.L`(+`.001`),`DEF-foot.L`,`DEF-toe.L` | `root` |
| **Rigify metarig** | no prefixes; `spine`,`spine.001`…,`thigh.L` and `rigify_type` on pose bones `[R]` | `spine` | `spine.001–.003` | `spine.004–.006` | `shoulder.L`,`upper_arm.L`,`forearm.L`,`hand.L` | `thigh.L`,`shin.L`,`foot.L`,`toe.L` | none → **refuse PUSH; tell the user to generate the rig** |
| **Auto-Rig Pro** | controls `c_*`; deform names with `.x/.l/.r` suffix | `root.x` (deform hips) | `spine_01.x`,`spine_02.x`,`spine_03.x` | `neck.x`,`head.x` | `shoulder.l`,`arm_stretch.l`,`forearm_stretch.l`,`hand.l` | `thigh_stretch.l`,`leg_stretch.l`,`foot.l`,`toes_01.l` | `c_traj` (control) |
| **Unreal Mannequin (UE4/UE5)** | `pelvis`,`spine_01`,`clavicle_l`,`ik_foot_root` | `pelvis` | `spine_01…03` (UE5: `…05`) | `neck_01`(UE5 `neck_02`),`head` | `clavicle_l`,`upperarm_l`,`lowerarm_l`,`hand_l` | `thigh_l`,`calf_l`,`foot_l`,`ball_l` | `root` |
| **VRM / VRoid** | glTF ext `VRMC_vrm` → **explicit humanoid map** `[V: S30]`; VRoid names `J_Bip_*` | `J_Bip_C_Hips` | `J_Bip_C_Spine`,`J_Bip_C_Chest`,`J_Bip_C_UpperChest` | `J_Bip_C_Neck`,`J_Bip_C_Head` | `J_Bip_L_Shoulder`,`J_Bip_L_UpperArm`,`J_Bip_L_LowerArm`,`J_Bip_L_Hand` | `J_Bip_L_UpperLeg`,`J_Bip_L_LowerLeg`,`J_Bip_L_Foot`,`J_Bip_L_ToeBase` | none |
| **MakeHuman / MPFB (default)** | `spine05…01`, `upperleg01.L` | `root`/`pelvis.L/R`? (ambiguous) | `spine05`→`spine01` | `neck01–03`,`head` | `clavicle.L`,`upperarm01.L`(+`02`),`lowerarm01.L`(+`02`),`wrist.L` | `upperleg01.L`(+`02`),`lowerleg01.L`(+`02`),`foot.L`,`toe1-1.L` | `root` |
| **MPFB game_engine** | UE-like names | as UE | | | | | |
| **Character Creator (CC3/CC4)** | prefix `CC_Base_` (or `RL_`) | `CC_Base_Hip`/`CC_Base_Pelvis` | `CC_Base_Waist`,`CC_Base_Spine01`,`CC_Base_Spine02` | `CC_Base_NeckTwist01`,`CC_Base_Head` | `CC_Base_L_Clavicle`,`CC_Base_L_Upperarm`,`CC_Base_L_Forearm`,`CC_Base_L_Hand` | `CC_Base_L_Thigh`,`CC_Base_L_Calf`,`CC_Base_L_Foot`,`CC_Base_L_ToeBase` | `RL_BoneRoot`/`CC_Base_BoneRoot` |
| **Daz Genesis 8** | `lShldrBend`,`abdomenLower` | `hip` (+`pelvis`) | `abdomenLower`,`abdomenUpper`,`chestLower`,`chestUpper` | `neckLower`,`neckUpper`,`head` | `lCollar`,`lShldrBend`(+`Twist`),`lForearmBend`(+`Twist`),`lHand` | `lThighBend`(+`Twist`),`lShin`,`lFoot`,`lToe` | none |
| **Daz Genesis 9** | `l_upperarm`,`spine1` | `hip`/`pelvis` | `spine1…4` | `neck1`,`neck2`,`head` | `l_shoulder`,`l_upperarm`,`l_forearm`,`l_hand` | `l_thigh`,`l_shin`,`l_foot`,`l_toes` | none |
| **Human Generator** | Rigify-metarig-like naming; may ship generated Rigify `[R]` | → Rigify rows | | | | | |

**Explicit mappings take precedence over heuristics:** (a) a VRM humanoid map stored by the VRM add-on (MIT, `[V: S32]`); (b) a user-confirmed mapping saved in `armature.data["forma_rolemap"]`; (c) built-in name tables; (d) topology/geometry fallback.

### 4.3 Mapping algorithm (deterministic, with explicit uncertainty)

```
INPUT: armature (rest matrices, hierarchy, use_deform, names), optional skin weights
1. Family detection: score each family signature (prefix hits / expected-bone hits).
   family = argmax if score ≥ 0.6 else GENERIC.  (Report all scores.)
2. Candidate set: prefer deform bones (use_deform) with non-zero skin weight; for control rigs
   (Rigify/ARP) the role is assigned on DEF bones AND a parallel "control target" is resolved
   (Rigify FK controls, ARP c_*_fk) for PUSH.
3. Name pass: apply family table (or generic token regexes: hip|pelvis, spine|chest|abdomen,
   neck, head, clav|shoulder|collar, upper.?arm|arm(?!.*fore)|shldr, fore.?arm|lower.?arm|elbow,
   hand|wrist, thigh|up.?leg|upper.?leg, shin|calf|lower.?leg|knee|leg, foot|ankle, toe|ball).
   Side from tokens (.L/_l/Left/l_/^l[A-Z]); fallback side from sign of rest head X in
   armature space (character faces -Y ⇒ character-left is +X) [R-hi convention; verify via
   facing estimate in step 5].
4. Topology pass (GENERIC or to confirm): find the hips = bone whose subtree contains ≥2
   long chains reaching the lowest Z (legs) and ≥1 chain reaching highest Z (head);
   legs = the two chains from hips with lowest end Z; arms = two chains branching from the
   spine chain at 70-85% body height; head = terminal of the upward chain; for each chain,
   split by length ratios (upper/lower limb ≈ 1:1, hand/foot short) and by bend (knee bends
   forward, elbow backward) — use segment lengths, not counts (twist/segment bones collapse).
5. Geometry sanity: body height H = head_top_z - min_foot_z; check proportions
   (leg length 0.45–0.55 H, arm span ≈ H ±20%), symmetry L/R (mirror error < 5% H),
   facing estimate (toes point -Y?) → sets `facing` and flips side if needed.
6. Confidence per role c = w_name*name_match + w_topo*topology_agreement + w_geo*proportion_ok
   (w = 0.5/0.3/0.2 when names exist; 0/0.6/0.4 for GENERIC). Role is:
   MAPPED if c ≥ 0.85; AMBIGUOUS if two candidates within 0.1 or 0.5 ≤ c < 0.85; UNMAPPED otherwise.
7. Gate: PUSH refuses if any REQUIRED role is AMBIGUOUS/UNMAPPED unless the caller passes an
   explicit override map; physics PULL proceeds with degraded mode (capsules from weights only).
```

Output (`rig.map`), compact and agent-friendly:
```json
{"armature":"Hero_rig","family":{"guess":"MIXAMO","score":0.98,"others":{"UE":0.1}},
 "facing":"-Y","height_m":1.78,
 "roles":{"Hips":["mixamorig:Hips",0.99],"LeftUpperLeg":["mixamorig:LeftUpLeg",0.98], "...": []},
 "ambiguous":[{"role":"Chest","candidates":[["mixamorig:Spine1",0.62],["mixamorig:Spine2",0.58]]}],
 "unmapped":["LeftToes"], "control_targets":null, "ok_for_push":true, "ok_for_physics":true}
```

### 4.4 Prior art and licences

| Project | Licence | Use |
|---|---|---|
| Rokoko Studio Live for Blender (retargeting + bone-name presets) | **LGPL-3.0** `[V: S32]` | Can learn from and reuse with LGPL obligations; its name-alias lists are useful |
| Expy Kit (pKrime): Rigify↔UE/Mixamo name conversion, "Bind to Active Armature", constraint bake | Licence not shown on the fetched page `[V: S32]`; GPL assumed for Blender add-ons `[R]` | Learn the approach; confirm the licence before copying tables |
| `blender-animation-retargeting` (Mwni) | **No licence shown** `[V: S32]` → treat as all-rights-reserved | Learn only (its rest-pose alignment step is the classic approach) |
| VRM Add-on for Blender | **MIT** `[V: S32]` | Read its humanoid map; safe to reuse |
| VRM 1.0 humanoid spec | spec, open `[V: S30]` | Role names, parent rules, "non-humanoid bones may sit between humanoid bones" |
| Unity Mecanim HumanBodyBones | docs `[V: S31]` | Role enum cross-reference |
| Auto-Rig Pro remap presets | commercial add-on (GPL code, paid distribution) `[R]` | Do not copy; users with ARP can export a mapping we import |

---

## 5. PULL code skeleton (Python, version-guarded)

```python
# forma_bridge/pull.py — runs inside Blender (worker or add-on). GPL-3.0-or-later.
import bpy, json, hashlib, os, numpy as np
from mathutils import Matrix

V = bpy.app.version
def m16(m):  # row-major flat list
    return [m[i][j] for i in range(4) for j in range(4)]

class Bufs:
    def __init__(self, root):
        self.root = root; os.makedirs(os.path.join(root, "buffers"), exist_ok=True)
        self.files = {}; self.cur = None
    def put(self, name, arr):
        arr = np.ascontiguousarray(arr)
        path = os.path.join(self.root, "buffers", name + ".bin")
        f = self.files.setdefault(name, open(path, "wb"))
        off = f.tell(); f.write(arr.tobytes())          # little-endian on all targets
        return {"buf": name, "offset": off, "dtype": arr.dtype.str, "shape": list(arr.shape)}
    def close(self):
        for f in self.files.values(): f.close()

def unit_frame(scene):
    us = scene.unit_settings
    bu_to_m = us.scale_length if us.system in {"METRIC", "IMPERIAL"} else 1.0
    conf = 1.0 if us.system != "NONE" else 0.6
    return {"up": "+Z", "forward": "-Y", "handedness": "right", "bu_to_m": bu_to_m,
            "unit_system": us.system, "length_unit": getattr(us, "length_unit", None),
            "mass_unit": getattr(us, "mass_unit", None), "units_confidence": conf}

def pull_meshes(dg, k, bufs):
    protos, objects = {}, []
    for inst in dg.object_instances:
        ob = inst.object
        if ob.type not in {"MESH", "CURVE", "SURFACE", "META", "FONT"}:
            continue
        mw = inst.matrix_world.copy()                       # copy NOW (temporary)
        is_inst = inst.is_instance
        key = (f"inst:{ob.data.name}:{ob.data.as_pointer():x}" if is_inst
               else f"obj:{ob.original.name_full}")
        if key not in protos:
            me = ob.to_mesh()
            if me is None:
                continue
            me.calc_loop_triangles()
            nv, nt = len(me.vertices), len(me.loop_triangles)
            co = np.empty(nv * 3, np.float32); me.vertices.foreach_get("co", co)
            tri = np.empty(nt * 3, np.int32);  me.loop_triangles.foreach_get("vertices", tri)
            mi = np.empty(nt, np.int32);       me.loop_triangles.foreach_get("material_index", mi)
            ob.to_mesh_clear()
            co *= k                                          # BU -> metres (object space)
            pid = f"mesh:{len(protos)}"
            protos[key] = {"id": pid, "n_verts": nv, "n_tris": nt,
                "positions": bufs.put("geom", co.reshape(-1, 3)),
                "triangles": bufs.put("geom", tri.astype(np.uint32).reshape(-1, 3)),
                "tri_material": bufs.put("geom", mi.astype(np.uint16)),
                "sha256": hashlib.sha256(co.tobytes() + tri.tobytes()).hexdigest()}
        S = Matrix.Diagonal((k, k, k, 1.0))                  # scale translation to metres
        mw_m = S @ mw @ S.inverted()
        objects.append({"name": (ob.original.name if not is_inst else
                                 f"{inst.parent.original.name}/{ob.original.name}#{inst.persistent_id[0]}"),
                        "is_instance": is_inst,
                        "instancer": inst.parent.original.name if is_inst and inst.parent else None,
                        "matrix_world": m16(mw_m), "mesh_ref": protos[key]["id"]})
    return list(protos.values()), objects

def pull_rigid_body(scene, ob):
    rb = ob.rigid_body
    if rb is None:
        return None
    return {"type": rb.type, "enabled": rb.enabled, "kinematic": rb.kinematic, "mass_kg": rb.mass,
            "friction": rb.friction, "restitution": rb.restitution,
            "collision_shape": rb.collision_shape, "collision_margin": rb.collision_margin,
            "use_margin": rb.use_margin, "mesh_source": rb.mesh_source,
            "linear_damping": rb.linear_damping, "angular_damping": rb.angular_damping,
            "collision_collections": [i for i, b in enumerate(rb.collision_collections) if b]}

def pull_armature(ob, k):
    arm = ob.data
    out = {"object": ob.name, "data": arm.name, "pose_position": arm.pose_position, "bones": []}
    if V >= (4, 0, 0):
        out["bone_collections"] = [{"name": c.name, "bones": [b.name for b in c.bones],
                                    "visible": getattr(c, "is_visible", True)}
                                   for c in arm.collections_all]   # [R] collections_all 4.1+
    for b in arm.bones:
        pb = ob.pose.bones[b.name]
        ml = b.matrix_local.copy(); ml.translation *= k
        pm = pb.matrix.copy();      pm.translation *= k
        out["bones"].append({
            "name": b.name, "parent": b.parent.name if b.parent else None,
            "use_deform": b.use_deform, "use_connect": b.use_connect,
            "inherit_rotation": b.use_inherit_rotation, "inherit_scale": b.inherit_scale,
            "use_local_location": b.use_local_location,
            "head_m": list(b.head_local * k), "tail_m": list(b.tail_local * k),
            "length_m": b.length * k, "matrix_local": m16(ml),
            "collections": [c.name for c in getattr(b, "collections", [])],
            "pose": {"rotation_mode": pb.rotation_mode, "matrix_basis": m16(pb.matrix_basis),
                     "matrix_armature": m16(pm)},
            "constraints": [{"type": c.type, "name": c.name, "mute": c.mute,
                             "influence": c.influence,
                             "subtarget": getattr(c, "subtarget", None),
                             "chain_count": getattr(c, "chain_count", None)} for c in pb.constraints],
            "custom_props": {kk: (v if isinstance(v, (int, float, str, bool)) else str(v))
                             for kk, v in pb.items()},
        })
    return out

def pull(out_dir, detail="full"):
    scene = bpy.context.scene
    fr = unit_frame(scene); k = fr["bu_to_m"]
    dg = bpy.context.evaluated_depsgraph_get()
    bufs = Bufs(out_dir)
    meshes, objs = pull_meshes(dg, k, bufs)
    rbw = scene.rigidbody_world
    manifest = {
        "schema": "forma.scene/1",
        "source": {"blender_version": list(V), "blend_path_rel": os.path.basename(bpy.data.filepath)},
        "frame_of_reference": fr,
        "time": {"fps": scene.render.fps, "fps_base": scene.render.fps_base,
                 "frame_start": scene.frame_start, "frame_end": scene.frame_end,
                 "frame_step": scene.frame_step,
                 "frame_map": [scene.render.frame_map_old, scene.render.frame_map_new]},
        "physics": {"gravity_raw": list(scene.gravity), "use_gravity": scene.use_gravity,
                    "gravity_m_s2": [g * k for g in scene.gravity],   # [R] semantics; see 3.2
                    "rigidbody_world": None if rbw is None else {
                        "enabled": rbw.enabled, "time_scale": rbw.time_scale,
                        "substeps_per_frame": rbw.substeps_per_frame,
                        "solver_iterations": rbw.solver_iterations,
                        "collection": rbw.collection.name if rbw.collection else None,
                        "effector_gravity_weight": rbw.effector_weights.gravity,
                        "cache": {"frame_start": rbw.point_cache.frame_start,
                                  "frame_end": rbw.point_cache.frame_end,
                                  "is_baked": rbw.point_cache.is_baked}}},
        "meshes": meshes, "objects": objs,
        "armatures": [pull_armature(o, k) for o in scene.objects if o.type == "ARMATURE"],
        # cameras, lights, materials, skins, rigid bodies per object: analogous
    }
    bufs.close()
    with open(os.path.join(out_dir, "scene.json"), "w") as f:
        json.dump(manifest, f, separators=(",", ":"))
    return {"ok": True, "n_meshes": len(meshes), "n_objects": len(objs)}
```

---

## 6. PUSH (write-back)

### 6.1 Bone-space matrix math (written out)

Notation: all 4×4, column vectors, mathutils `@`, Blender internal units (BU). Convert engine metres with `/ bu_to_m` first.

- `O` = armature `obj.matrix_world` (includes the object's parents).
- `R_b` = `bone.matrix_local`: rest, **armature space**; local Y runs along the bone `[V: S33]`.
- `B_b` = `pose_bone.matrix_basis`: the animated channels (loc/rot/scale), "relative to the parent and own rest bone" `[V: S33]`.
- `P_b` = `pose_bone.matrix`: **final, after constraints and drivers**, in armature space `[V: S33]`.
- World pose `W_b = O · P_b`.

For default inheritance flags (`use_inherit_rotation=True`, `inherit_scale='FULL'`, `use_local_location=True`):

```
root bone:     P_b = R_b · B_b                              ⇒  B_b = R_b⁻¹ · P_b
child bone:    P_b = P_p · (R_p⁻¹ · R_b) · B_b              ⇒  B_b = R_b⁻¹ · R_p · P_p⁻¹ · P_b
from world:    P_b = O⁻¹ · W_b
```

For any other flag combination (Inherit Scale = None/Aligned/Average/…, Local Location off), **do not hand-roll**. Use the verified helper, which honours those options `[V: S33]`:

```python
B = pb.bone.convert_local_to_pose(P_target, pb.bone.matrix_local,
        parent_matrix=P_parent_target, parent_matrix_local=pb.parent.bone.matrix_local,
        invert=True)                      # returns matrix_basis
```

Critical detail: `P_parent_target` must be the **target** pose of the parent that we are about to write, computed top-down. It must not be `pb.parent.matrix` read from the depsgraph, which is stale until re-evaluation. This lets us solve every frame analytically, with **no `frame_set` per frame**. That works only if nothing between the bones is constrained (deform-only rigs). Otherwise use §6.4.

Decompose: `loc, quat, scale = B.decompose()`. Policies:
- Scale: force `(1,1,1)` unless the engine animates scale (it does not).
- Location: write only for the hips/root (and for bones with `use_connect=False` whose engine track has translation). Connected bones ignore location.
- Quaternion sign continuity: `if q.dot(q_prev) < 0: q.negate()`.
- Euler bones: `e = quat.to_euler(pb.rotation_mode, e_prev)` (the compat argument prevents ±180° flips).
- Axis-angle: `quat.to_axis_angle()` → `(angle, x, y, z)`.
- 5.3 adds `PoseBone.convert_rotation_mode` / `anim.rotation_mode_convert` `[V: S8]`. Do not change the user's rotation mode; write in whatever mode the bone has.

**Retarget-free by construction.** The engine's character skeleton is *built from the pulled rig* (same bones, same `R_b`). The engine therefore returns target world matrices `W_b(t)` for the user's own bones, and PUSH needs no retargeting. Retargeting is needed only for foreign motion clips, using world-space rest deltas: `W_b(t) = D_role(t) · W_b(rest)` with `D_role(t) = G_role(t) · G_role(rest)⁻¹` from the source skeleton. That is invariant to bone roll and axis conventions, provided both rest poses are aligned (A/T-pose correction is solved once per limb at rest).

Root motion policies: `root_bone` (default when role Root exists: planar translation + yaw on root, the rest on hips), `hips` (Mixamo style), or `object` (animate the armature object). Pose-bone F-curves (`pose.bones["x"].location`) and object transform F-curves live on the **same Object ID**, so one action slot carries both.

### 6.2 Fast, version-robust keyframe writing

```python
# forma_bridge/push_anim.py
import bpy
from mathutils import Matrix, Quaternion

V = bpy.app.version
SLOTTED = V >= (4, 4, 0)

def new_bridge_action(owner_id, name):
    """Create (or reuse, idempotently) an Action with one slot for owner_id."""
    act = bpy.data.actions.get(name)
    if act is None:
        act = bpy.data.actions.new(name)
    slot = None
    if SLOTTED:
        slot = next((s for s in act.slots if s.target_id_type == owner_id.id_type), None)
        if slot is None:
            slot = act.slots.new(id_type=owner_id.id_type, name=owner_id.name)   # [V] 4.4+
    act.use_fake_user = True              # never garbage-collected even if unassigned
    return act, slot

def channelbag(act, slot):
    if not SLOTTED:
        return None
    try:                                   # 5.0+ helper [V]
        from bpy_extras.anim_utils import action_ensure_channelbag_for_slot
        return action_ensure_channelbag_for_slot(act, slot)
    except ImportError:                    # 4.4/4.5 path [V: ActionKeyframeStrip.channelbag]
        layer = act.layers[0] if act.layers else act.layers.new("Layer")
        strip = layer.strips[0] if layer.strips else layer.strips.new(type='KEYFRAME')  # [R] signature
        return strip.channelbag(slot, ensure=True)

def fcurve(act, cb, path, index, group):
    if cb is not None:
        if V >= (5, 0, 0):
            return cb.fcurves.ensure(path, index=index, group_name=group)        # [V] 5.0+
        fc = cb.fcurves.find(path, index=index) or cb.fcurves.new(path, index=index)  # [V] 4.4
        if group and fc.group is None:
            g = cb.groups.get(group) or cb.groups.new(group)                     # [R] 4.4 groups API
            fc.group = g
        return fc
    fc = act.fcurves.find(path, index=index)                                     # legacy < 4.4
    return fc or act.fcurves.new(path, index=index, action_group=group)

def write_curve(fc, frames, values, interp="LINEAR"):
    """Bulk write: O(1) Python calls per curve."""
    import numpy as np
    n = len(frames)
    fc.keyframe_points.clear()
    fc.keyframe_points.add(n)                                                    # [V]
    co = np.empty(2 * n, np.float32); co[0::2] = frames; co[1::2] = values
    fc.keyframe_points.foreach_set("co", co)
    try:
        # enum foreach_set with ints is [R]; fall back to a loop (still cheap)
        ival = bpy.types.Keyframe.bl_rna.properties["interpolation"].enum_items[interp].value
        fc.keyframe_points.foreach_set("interpolation", [ival] * n)
    except Exception:
        for kp in fc.keyframe_points:
            kp.interpolation = interp
    fc.update()                                                                  # handles + sort

def solve_bases(arm_ob, targets_world, order, bu_to_m):
    """targets_world: {bone_name: [Matrix per frame]} in metres world space.
       order: bones sorted parent-before-child. Returns {bone: [matrix_basis per frame]}"""
    O_inv = arm_ob.matrix_world.inverted()
    S = Matrix.Diagonal((1 / bu_to_m,) * 3 + (1.0,))
    out, P = {}, {}
    nf = len(next(iter(targets_world.values())))
    for name in order:
        pb = arm_ob.pose.bones[name]; b = pb.bone
        if name not in targets_world:   # unanimated bone: keep rest relative to parent
            P[name] = [ (P[b.parent.name][f] @ b.parent.matrix_local.inverted() @ b.matrix_local)
                        if b.parent else b.matrix_local.copy() for f in range(nf) ]
            continue
        Ps = []; Bs = []
        for f, W in enumerate(targets_world[name]):
            Pt = O_inv @ (S @ W @ S.inverted())          # world metres -> armature BU
            if b.parent:
                Bm = b.convert_local_to_pose(Pt, b.matrix_local,
                        parent_matrix=P[b.parent.name][f],
                        parent_matrix_local=b.parent.matrix_local, invert=True)
            else:
                Bm = b.convert_local_to_pose(Pt, b.matrix_local, invert=True)
            Ps.append(Pt); Bs.append(Bm)
        P[name] = Ps; out[name] = Bs
    return out

def bases_to_curves(act, cb, arm_ob, bases, frames, write_loc_for):
    for name, mats in bases.items():
        pb = arm_ob.pose.bones[name]; mode = pb.rotation_mode
        path = f'pose.bones["{bpy.utils.escape_identifier(name)}"]'
        locs, rots = [], []; q_prev = None; e_prev = None
        for M in mats:
            l, q, _s = M.decompose()
            if q_prev is not None and q.dot(q_prev) < 0: q.negate()
            q_prev = q
            if mode == "QUATERNION": r = tuple(q)
            elif mode == "AXIS_ANGLE":
                ax, ang = q.to_axis_angle(); r = (ang, ax.x, ax.y, ax.z)
            else:
                e = q.to_euler(mode, e_prev) if e_prev else q.to_euler(mode); e_prev = e; r = tuple(e)
            locs.append(tuple(l)); rots.append(r)
        rprop = {"QUATERNION": "rotation_quaternion", "AXIS_ANGLE": "rotation_axis_angle"}.get(mode, "rotation_euler")
        for i in range(len(rots[0])):
            write_curve(fcurve(act, cb, f"{path}.{rprop}", i, name), frames, [r[i] for r in rots])
        if name in write_loc_for:
            for i in range(3):
                write_curve(fcurve(act, cb, f"{path}.location", i, name), frames, [l[i] for l in locs])
```

### 6.3 Non-destructive application (NLA) and idempotency

```python
def apply_as_nla(owner, act, slot, take_name, frame_start, mute_constraints=None):
    ad = owner.animation_data or owner.animation_data_create()
    track = next((t for t in ad.nla_tracks if t.name == "FORMA"), None) or ad.nla_tracks.new()
    track.name = "FORMA"
    for s in list(track.strips):                       # idempotent: replace same take
        if s.name == take_name:
            track.strips.remove(s)
    strip = track.strips.new(take_name, int(frame_start), act)
    if SLOTTED and slot is not None:
        strip.action_slot = slot                       # [V] NlaStrip.action_slot (current docs)
    strip.blend_type = "REPLACE"; strip.extrapolation = "NOTHING"   # NOTHING: no hold past the strip
    # Keep user's active action untouched; NLA evaluates tracks bottom->top, active action on top:
    # if the user's active action would override us, report NLA_ACTIVE_ACTION_OVERRIDES (preflight)
    return {"track": track.name, "strip": strip.name}
```

- **Action name** = `FX_<armature>_<take>_<hash8>`, where `hash8` = sha256 of (engine version, seed, motion buffer). Same inputs mean same name, so a re-push is a no-op. The action carries provenance as IDProperties: `act["forma"] = {"engine": "forma x.y", "seed": 42, "lint": {"skate_cm": 0.4, …}, "pull_id": …, "push_id": …}`.
- **Override problem:** the active action (`ad.action`) evaluates *above* the NLA stack `[V: S33 AnimData.action_blend_type/influence]`. If the user has an active action animating the same bones, our strip is invisible. Remedies, in order:
  1. Mute nothing. Report the override and offer `push.mode="solo"`: the user's active action is pushed down into an NLA strip with `track.mute=True`, and the original is stored for revert.
  2. `replace_action` mode: assign our action as the active action, after storing the previous action/slot in `owner["forma_prev"]`.
- **Undo safety in headless mode:** the worker **never overwrites the source file**. PUSH writes one of:
  - (a) `shot010.forma.v003.blend`, a full copy (`save_as_mainfile(copy=True)` `[R]`);
  - (b) a **side library** `push_v003.blend` containing only our datablocks via `bpy.data.libraries.write(path, {actions, markers-scene?, cameras}, fake_user=True)` `[V: S33]`, which the user appends (or the interactive add-on appends with one click).
  - Overwriting a `.blend` that is open in an interactive session silently loses one side's changes, because Blender does not lock files `[R]`. Preflight `FILE_OPEN_ELSEWHERE` checks for an add-on heartbeat or lock file.
- **Revert:** every push records `push_id → {created datablocks, modified properties with old values}` in `scene["forma_pushes"]`. `undo.revert(push_id)` deletes and restores those deterministically.

### 6.4 Rigs with constraints / IK / control rigs

| Rig class (from §4) | Write target | Method |
|---|---|---|
| Deform-only (Mixamo, UE, VRM, CC, Daz) | the bones themselves | §6.2 analytic solve, no frame stepping |
| Deform-only but has user IK constraints | same bones | key the **constraint influence to 0** inside *our* action (`pose.bones["shin"].constraints["IK"].influence`). It is contained in our strip and non-destructive. Report `IK_MUTED_BY_PUSH`. |
| Rigify generated | **FK controls** (`thigh_fk.L`, `shin_fk.L`, `foot_fk.L`, `upper_arm_fk.L`, `forearm_fk.L`, `hand_fk.L`, `torso`, `chest`, `hips`, `neck`, `head`, `root`) `[R names]` + key the IK/FK switch properties to FK (Rigify stores e.g. `IK_FK` on `upper_arm_parent.L`/`thigh_parent.L` `[R]`; detect by regex `ik.?fk` among pose-bone custom props) | **proxy bake** (below) |
| Auto-Rig Pro | `c_*_fk` controls + `ik_fk_switch` props `[R]` | proxy bake |
| Unknown control rig | DEF bones are constrained → controls unknown | proxy bake onto *any* bone that has keyable channels and no constraint, chosen by "which controls move DEF bone X" (a dependency probe: nudge the control, re-evaluate, check which DEF moves). Report confidence. |

**Proxy bake** (generic and robust; the Rokoko/Expy approach `[R]`):
1. `proxy = arm.copy(); proxy.data = arm.data.copy()`. Strip all constraints and drivers on the proxy. Its bones have identical rest `R_b`.
2. Write the engine motion analytically onto the proxy's **DEF** bones (§6.2). That is exact.
3. For each control `c` mapped to DEF bone `d`, compute the constant rest offset `Off = W_d,rest⁻¹ · W_c,rest`. Add a "control-proxy" bone to the proxy whose target is `W_d(t) · Off`; add it as a child of the proxy DEF bone with rest offset `Off` so it follows automatically.
4. On the user rig, add temporary `COPY_TRANSFORMS` (WORLD→WORLD) constraints from each control to its proxy bone.
5. Visual bake: `bpy_extras.anim_utils.bake_action_objects([(rig, our_action)], frames=…, bake_options=BakeOptions(only_selected=False, do_pose=True, do_object=False, do_visual_keying=True, do_constraint_clear=False, do_parents_clear=False, do_clean=False, do_location=…, do_rotation=True, do_scale=False, do_bbone=False, do_custom_props=False))`. The signature is verified for current `[V: S33]`; BakeOptions fields are `[R]`, so build the object via `inspect` / try. This steps frames (O(frames × depsgraph eval)) but honours every MCH/constraint in the rig.
6. Remove the temporary constraints and delete the proxy. Verify by re-sampling `P_d(t)` of the user's DEF bones against `W_d(t)`. Report max rotation error (deg) and position error (mm) as `fidelity`.

### 6.5 Rigid-body results, cameras, markers

- **Rigid bodies:** the engine bake becomes **object keyframes** (loc + quaternion; set `rotation_mode='QUATERNION'` only on our own temp copy; otherwise convert to the object's mode). Then, per `rb_policy`:
  - `kinematic` (default): set `rigid_body.kinematic=True`, so Blender's world follows our keys and other active bodies still collide;
  - `remove`: remove the object from the rigid-body world;
  - `disable_world`: set `scene.rigidbody_world.enabled=False`.
  Store the old values for revert. Never bake Blender's own cache. If `point_cache.is_baked` is True, warn `RB_CACHE_BAKED_CONFLICT`.
- **Cameras:** object slot for transforms plus a **second slot on the same Action for the Camera data** (lens, focus distance). This is exactly the slotted-action use case `[V: S3]`.
- **Contact events:** `scene.timeline_markers.new("L_FOOT_DOWN", frame=37)` with prefix `FX:`. Idempotent: delete `FX:*` markers of the same `push_id` first. Optionally use action pose markers (`act.pose_markers`) so the events travel with the action `[V: S33 Action.pose_markers]`.

---

## 7. Agent ↔ Blender transport

### 7.1 Options compared

| Option | Cold start | Per-call overhead | Interactive user sees result | Security | Verdict |
|---|---|---|---|---|---|
| (a) `blender -b f.blend --python s.py -- args` per call | **0.46 s M4 / 1.59 s Win** (5.2.2, factory startup, empty) `[3P: S18]`; about 1.8 s Win `[3P: S19]`; + file load (seconds to minutes with heavy GN `[V: S21]`) + first Cycles kernel load 8–9 s `[3P: S37]` / EEVEE shader compile (5.1 barbershop cold 11.7–37 s, warm 1.2–6.5 s `[V: S40]`) | full restart every call; **19.1× slower (EEVEE), 6.3× (Cycles)** for 100 thumbnails `[3P: S18]` | no (writes files) | process isolation per call | fallback for one-shot renders only |
| (b) Interactive add-on server (socket + `bpy.app.timers`) | none (already running) | ms | **yes, live** | Lab MCP and `blender-mcp` both exec arbitrary code `[V: S26, S27]`; the community server's socket has "no authentication or encryption" `[3P: S28]` | secondary: "live mode" when the user is in Blender |
| (c) `import bpy` in a long-lived Python | wheel import is about a background start `[R]` | ms | no | in-process | **Python 3.13 only for 5.3** `[V: S9]`; one `.blend` at a time; no CLI args (`--threads`, `--cycles-device`) `[V: S11]`; GPU Cycles in wheels unverified → use for CI and data only |
| (d) File-drop package + one-click import | n/a | n/a | yes, on demand | no code channel | tertiary: cloud agent with no reachable Blender |
| **(e) Persistent headless worker** (`blender -b --factory-startup --python-exit-code 1 --python forma_worker.py -- --ipc stdio`) with a JSON-lines command loop | paid **once**, plus kernel/shader warm-up once | ms + work | no (writes files / side libraries) | declarative commands only; no network listener (stdio) | **PRIMARY** |

Why `--factory-startup` for the worker:
- **User add-ons can hang a background process**: Blender Lab issue #72, where `blender -b` with normal prefs "never exits", while with `--factory-startup` it "finishes in ~1.8 s" `[3P: S19]`.
- It also gives reproducible defaults.

The price: user preferences, **including Cycles device selection**, are not loaded. Device discovery is therefore our job, on every worker start and after every file load (§9.1) `[V: S11, S25]`. Files that need add-on Python (scripted drivers, rig UI scripts) are detected by preflight. Autoexec (`-y`) is **never** enabled by default: it runs Python embedded in the `.blend` `[V: S10]`.

### 7.2 Recommended architecture

```
Agent (MCP client)  ──MCP/stdio──>  forma-mcp (Node/Rust; existing bin/forma-mcp.mjs pattern)
                                         │  in-process Forma engine (Rust)
                                         │
                                         ├──JSON-lines over stdio──> Blender worker #1 (blender -b, file A)
                                         ├──JSON-lines over stdio──> Blender worker #2 (render, GPU0) …
                                         └──(optional) localhost TCP + token ──> interactive add-on
```

- **Worker lifecycle:** one worker per open `.blend` (Blender holds one main file). Workers are pooled and reused across calls: `wm.open_mainfile` for a different file costs only the file load. Idle timeout is 10 min. Health is checked with `ping`. On crash the worker is restarted with an exponential backoff, and the failing command is returned with `error.retryable`.
- **Main-thread rule:** in the headless worker the command loop *is* the main thread (blocking read on stdin), so `bpy` is safe. In the interactive add-on, a socket thread only enqueues. A `bpy.app.timers.register(drain, first_interval=0.05, persistent=True)` callback executes on the main thread. bpy is not thread-safe `[R-hi]`. This mirrors how the existing add-ons work `[R]`.
- **Render workers are separate processes from the data worker.** One render worker per GPU, each with exactly one device enabled (§9.3). Beware **5.3 GPU contention**: a background Cycles render on the same GPU as an interactive Cycles-rendered viewport became many times slower in 5.3 beta, e.g. a first render of 67 s versus 0.3 s in 5.2 `[V: S22, issue open]`. Preflight `GPU_SHARED_WITH_VIEWPORT` warns the user (pause the viewport; 5.3 does pause viewport renders during *its own* final renders `[V: S15]`, but not those of another process).
- **Cross-machine (agent in a cloud container, Blender on the user's RTX box):** the user runs `forma-blender-runner` locally. It is the same worker plus a tiny **outbound** HTTPS long-poll/WebSocket client; no inbound ports. Jobs and results are **relocatable packages**: a zip of `manifest.json`, `buffers/`, the motion `.bin`, and the side library `.blend`, all with relative paths and sha256. Paths inside packages are never absolute; `//`-relative `.blend` paths are rewritten by `bpy.data.file_path_foreach`-style remapping (5.2 adds `EXPAND_*` flags to enumerate all files, including texture caches) `[V: S5]`. The engine can run in the cloud (pull package up, push package down) or locally.

### 7.3 Narrow declarative command set (MCP tool = CLI subcommand)

All replies are compact JSON: `{"ok":bool,"data":…,"warnings":[{code,…}],"artifacts":[{path,kind,sha256}]}`. There is no prose and no screenshots unless requested. Large data always goes in files. Typical reply is ≤ 300 tokens.

| Command | Args | Returns |
|---|---|---|
| `bridge.hello` | `{}` | blender version, python, OS, render devices (§9.1 report), capabilities flags (`slotted_actions`, `eevee_id`, `gpu_init`), worker id |
| `scene.open` | `{blend, load_ui:false, depsgraph_on_load:true}` | `{scene_names, active_scene, frame_range, fps, units, n_objects, file_sha256}` |
| `scene.summary` | `{scope:"all|selection|collection:X"}` | counts by type, characters (armatures + bound meshes), cameras, rigid bodies, warnings (cheap, no evaluated geometry) |
| `scene.pull` | `{out, detail:"summary|physics|full", frames?:[a,b], since_pull_id?}` | `{pull_id, manifest_path, n_meshes, n_tris, armatures:[…], warnings}` |
| `rig.map` | `{armature, overrides?:{role:bone}}` | §4.3 report |
| `rig.confirm_map` | `{armature, map}` | stores `forma_rolemap`; `{ok}` |
| `preflight.run` | `{preset:"proof|preview|final", frames?, checks?:[ids]}` | `{issues:[{id, severity, subject, fix_id?, msg≤80ch}], score}` (§10) |
| `preflight.fix` | `{fix_ids:[…] \| "all_safe"}` | applied fixes with old→new values (revertible push_id) |
| `motion.push` | `{armature, motion:{path, sha256}, mode:"nla|solo|replace_action", root_motion:"auto|root_bone|hips|object", ik_policy:"auto|mute_in_strip|proxy_bake", frame_start, take}` | `{push_id, action, slot, track, strip, frames, fidelity:{max_rot_deg, max_pos_mm}, warnings}` |
| `physics.push` | `{bake:{path}, rb_policy:"kinematic|remove|disable_world", objects?}` | `{push_id, n_objects, frames}` |
| `camera.push` | `{camera?, track?:{path} \| shot:{subject, size:"wide|full|medium|close|ecu", angle:"eye|low|high", lens_mm?}}` | `{push_id, camera, lens_mm, framing:{coverage, occluded:false}}` |
| `lighting.apply` | `{rig:"three_point|studio_soft|overcast|keep", subject, intensity:"auto"}` | `{push_id, lights:[…]}` |
| `events.push` | `{events:[{name, frame}], target:"scene|action"}` | `{push_id, n}` |
| `render.proof` | `{frames:"auto|1-120x4", preset:"proof", out}` | `{images:[…], contact_sheet, metrics:{exposure_ev_suggest, clipped_pct, subject_coverage, subject_occluded, black_frames}, device_used}` |
| `render.final` | `{frames:"dirty|a-b|list", preset:"final_cycles|final_eevee", out, container:"exr_seq|png_seq|mp4"}` | `{job_id}` |
| `job.status` | `{job_id}` | `{state, frames_done, eta_s, per_frame_s, device_used, errors}` |
| `save` | `{mode:"side_library|copy|in_place", path?}` | `{path, sha256}` (`in_place` refused if `FILE_OPEN_ELSEWHERE`) |
| `undo.revert` | `{push_id}` | `{reverted:[…]}` |
| `ids.stamp` | `{scope}` | number of UIDs written |

Explicitly **absent**: `exec_python`, `eval`, arbitrary operator calls, arbitrary file writes. Paths are confined to the job directory, enforced by realpath prefix checks. A debugging-only `dev.exec` exists behind an env flag that is off in release builds.

---

## 8. Interchange alternatives

| Format | Use for | Blender fidelity for armature animation | Pitfalls |
|---|---|---|---|
| **Native sidecar (ours)** | PULL/PUSH primary | exact (we write F-curves directly) | we own the code; version guards (§1) |
| **Side-library `.blend`** (`libraries.write`) | PUSH delivery | exact, Blender-native, appendable | needs same-or-newer Blender to open; forward-compat caveats (4.3 sees only the first slot `[V: S3]`) |
| **GLB/glTF** | visual proxy; engine debug; exporting results to web viewers | importer bone "Bone Dir" heuristics change bone tails/orientation (`BLENDER` mode is round-trip-safe: "Bone tips are placed on their local +Y axis (in glTF space)") `[V: S29]`; animation sampled per frame; Y-up conversion | Forma importer has no skins; influences capped at 4/8 by default; extras only object-level |
| **FBX** | user assets from Mixamo/CC/UE | importer options "Automatic Bone Orientation" / primary-secondary axis change bone axes; **unit scale 0.01** (cm) typical from Maya/UE/Mixamo → armature object scale 0.01 or 100 `[R-hi]` | never re-export FBX ourselves; preflight `OBJECT_SCALE_NOT_APPLIED` (§10) |
| **USD** (`wm.usd_export/import`) | large set dressing, studio pipelines | skeletal animation supported via UsdSkel `[R]`; option names changed in 5.0 (`import_subdivision`, `property_import_mode`) `[V: S2]` | not needed for MVP |
| **Alembic** | baked mesh caches (cloth/fluids from engine later) | no skeleton; vertex caches only `[R-hi]` | `Scene.alembic_export` removed in 5.0; operators unchanged `[V: S2]` |
| **BVH** | importing foreign mocap into the engine | Blender BVH importer creates bones from offsets; roll undefined → needs rest-delta retarget (§6.1) `[R]` | frame rate and units (cm vs inch) often wrong |

Rule: **Blender ↔ engine never goes through FBX/BVH/glTF for animation.** Those formats are entry points for *assets* only.

---

## 9. Final render efficiency on RTX

### 9.1 Device discovery (background-safe, version-guarded)

```python
GPU_ORDER = ("OPTIX", "CUDA", "HIP", "ONEAPI", "METAL")

def select_cycles_device(prefer=None, gpu_index=None, allow_cpu_mix=False):
    cp = bpy.context.preferences.addons["cycles"].preferences
    try:
        cp.refresh_devices()                 # 3.x+; get_devices() is the older form [V: S23, S24]
    except AttributeError:
        cp.get_devices()
    rep = {"tried": [], "chosen": "CPU", "devices": [], "confidence": 1.0}
    for t in ([prefer] if prefer else []) + [x for x in GPU_ORDER if x != prefer]:
        try:
            devs = [d for d in cp.get_devices_for_type(t) if d.type == t]   # [V: S24]
        except (ValueError, TypeError):
            rep["tried"].append([t, "unsupported_build"]); continue
        if not devs:
            rep["tried"].append([t, "none"]); continue
        cp.compute_device_type = t
        chosen = [devs[gpu_index]] if gpu_index is not None and gpu_index < len(devs) else devs
        for d in cp.devices:
            d.use = (d in chosen) or (allow_cpu_mix and d.type == "CPU")
        for sc in bpy.data.scenes:
            sc.cycles.device = "GPU"
            if hasattr(sc.cycles, "denoising_use_gpu"):
                sc.cycles.denoising_use_gpu = True           # see trap below [3P: S37]
        rep.update(chosen=t, devices=[d.name for d in chosen], confidence=0.9)  # 1.0 after proof
        return rep
    for sc in bpy.data.scenes:
        sc.cycles.device = "CPU"
    rep["warnings"] = ["NO_GPU_FOUND_RENDERING_ON_CPU"]
    return rep
```

- Re-apply in a `bpy.app.handlers.load_post` (persistent) handler. The scene's `cycles.device` is stored in each `.blend` `[V: S25 pattern]`.
- Do **not** call `save_userpref()`: never mutate the user's preferences silently.
- For `-a` subprocess renders, also pass `-- --cycles-device OPTIX` `[V: S10]` as belt and braces.
- **Proof of device:** render a 64×64, 1-sample frame. Then record `device_used`: the chosen type, the frame timing, and whether the render-stats line names the GPU (`--cycles-print-stats` `[V: S10]`). Only after that is `confidence=1.0`.
- EEVEE/Workbench device is the GPU backend:
  - `--gpu-backend vulkan` with `--gpu-device N` (Vulkan only) `[V: S10]`;
  - on Linux servers without a display, EGL/Vulkan headless `[V: S13, S14, S43]`;
  - on 5.2+, call `gpu.init()` in background before GPU module use `[V: S5]`;
  - **headless Windows is not supported for EEVEE**: it needs a logged-in desktop session `[3P: S41]`;
  - a log naming `llvmpipe`/Mesa means software GL; fail fast `[3P: S41]`.

### 9.2 Preset table (encoded expert defaults; `[V]` = default or behaviour verified, numbers marked "heur." are engineering heuristics to tune by test)

| Setting | `proof` (motion/framing check) | `preview` (look check) | `final_eevee` (fast final) | `final_cycles` (quality final) |
|---|---|---|---|---|
| Engine | EEVEE (`BLENDER_EEVEE` 5.0+, `BLENDER_EEVEE_NEXT` 4.2–4.5 `[V: S2]`); Workbench if no GPU context | EEVEE | EEVEE | Cycles |
| Resolution % | 25–33 % (≤ 640 px wide) heur. | 50 % | 100 % | 100 % |
| Frames | every 4th (`-j 4` `[V: S10]`) + contact frames + first/last | key/contact frames + every 2nd | dirty ranges | dirty ranges |
| Samples | `taa_render_samples` 4–8 (default 64 `[V: S33]`) | 16–32 | 64 (default) | adaptive: `samples` 256 (char close-up 512), `adaptive_threshold` 0.02 (0.01 hero) heur.; min samples 0 = auto `[V: S16]` |
| Ray tracing | off (`use_raytracing` default False `[V: S33]`) | screen-trace, half res | on, `ray_tracing_method='SCREEN'`, fast GI on (`use_fast_gi`) `[V: S33, S35]` | n/a |
| Denoise | none (EEVEE) | — | — | OIDN **GPU** (`denoising_use_gpu=True`), passes Albedo+Normal, prefilter Accurate, quality High; OptiX denoiser is a valid faster alternative on RTX `[V: S16, S37]` |
| Light sampling | — | — | — | Light tree on (default) `[V: S16]`; light threshold default |
| Path guiding | — | — | — | **off on GPU** (CPU only) `[V: S16]` |
| Seed | — | — | — | `use_animated_seed=True` for animation `[V: S16]` |
| Persistent data | n/a | — | — | `use_persistent_data=True` (default False) for animation renders `[V: S17, S33]` |
| Tile size | — | — | — | 2048 default; lower to 1024/512 only on OOM `[V: S17]` |
| Texture cache | — | — | — | 5.2+: on for texture-heavy sets (`maketx` pre-pass `[V: S15]`) |
| Simplify | on: subdiv max 1, child particles 0.2, texture limit 512 / 5.2 texture resolution 25 % `[V: S15]` | subdiv 2, texture 50 % | off | off (camera culling for big sets) |
| Motion blur | off | off | as shot spec (default off `[V: S33]`) | as shot spec |
| DoF | off | on if camera has it | camera | camera |
| Colour mgmt | AgX, look None, exposure from auto-exposure | same | same | same |
| Output | PNG 8-bit + contact sheet JPEG | PNG | EXR (half, DWAA) sequence `[R]` → encode later | EXR multilayer sequence → encode later |
| Expected cost (RTX 4090, simple scene) | ≈ 0.1 s/frame at 720p, 16 spp EEVEE `[3P: S37]` | ≈ 1 s/frame FHD | ≈ 1.2 s (64 spp) / 2.6–4.1 s with ray tracing FHD `[3P: S37]` | ≈ 1.5 s at 128 spp + OptiX denoise; 4.85 s at 512 spp + OIDN GPU FHD `[3P: S37]` |

Published reference numbers:
- OptiX vs CUDA on an RTX 4090 in 5.3: 1.04–1.16 s vs 1.36 s per FHD frame at 128 spp `[3P: S37]`. Techgage: OptiX can "more than halve render times" vs CUDA on RTX `[3P: S38]`.
- BMW27 OptiX on Blender 4.3 averages ≈ 3–4 s on RTX 4090/5090 (OpenBenchmarking) `[3P: S38]`.
- OIDN GPU denoise of the Junkshop scene takes 0.078 s on an RTX 3090 vs 1.224 s on an i9-13900K `[V: S36]`.
- **OIDN on CPU (`denoising_use_gpu=False`, observed in headless factory settings) took 5.5–11.8 s vs 1.6–2.1 s on GPU per FHD frame** `[3P: S37]`. That is the single biggest silent render-time sink.

Not available / do not promise:
- **DLSS is viewport-only** `[V: S15, S16]`.
- **Path guiding is CPU-only** `[V: S16]`.
- **Temporal denoising** for final Cycles frames is not offered by Blender's built-in denoisers (OIDN/OptiX are per-frame in the UI) `[R]`. Use an animated seed and enough samples, or post-process.
- Viewport/OpenGL render (`render.opengl`) needs a 3D View area. It is **not available in a pure `-b` worker** `[R-hi]`. The equivalent headless "playblast" is a **Workbench or EEVEE render** at proof settings.

### 9.3 Multi-GPU and splitting
- **One process per GPU**, each with a single device (`gpu_index`), with distinct frame subsets via `-f` lists or `-s/-e`. Use `render.use_overwrite=False` and `use_placeholder=True` so processes skip each other's frames, and crash/resume is free `[R]`.
- Cycles multi-GPU in a single process also works, but scales sub-linearly with mixed cards `[R]`.
- Parallel processes on **one** GPU gave 2.05× with 4 processes for tiny Cycles thumbnails, with per-frame time rising 0.39 → 0.69 s `[3P: S18]`. Useful only for tiny frames.
- First parallel start can stall 12–16 s. Metal's first use took 126 s once (kernel cache) `[3P: S18]`. Warm caches during `bridge.hello`.

### 9.4 Lint-gated rendering (how the engine avoids wasted renders)

```
motion change ─▶ engine lint (skate, penetration, floating, balance) ──fail──▶ fix motion (no render)
                              │pass
                              ▼
               preflight.run(final) ──blocking issues──▶ preflight.fix / report
                              │clean
                              ▼
               render.proof (EEVEE 25%, every 4th + contact frames, ~0.1–0.3 s/frame)
                 metrics: exposure, clipping, subject coverage & occlusion (ray casts), black frames,
                          camera-cut/pop detection, per-frame diff vs previous proof
                              │pass (or agent/VLM approves contact sheet)
                              ▼
               render.final on DIRTY ranges only:
                 dirty(f) = any bone/object/camera world-matrix delta > ε (1e-4 m / 0.01°) vs the
                            last final's input hash; dilate by motion-blur shutter (+1 frame each side)
                 per-frame cache key = sha256(motion slice, camera slice, preset, blend content hash)
```

---

## 10. Know-how as code

### 10.1 What agents and non-experts get wrong in headless Blender: deterministic preflight

Each row has a **check** computed from scene data (no render) unless marked 🔍 (needs a ≤ 0.5 s proof frame), a **fix**, and a one-line diagnostic code. Fixes marked *safe* are applied by `preflight.fix all_safe`. The others need explicit consent and are revertible via `push_id`.

| ID | Problem | Check (scene data) | Auto-fix | Safe? |
|---|---|---|---|---|
| DEV_CPU_SILENT | GPU present but render runs on CPU (factory startup/no prefs) `[V: S11, S25]` | `scene.cycles.device!='GPU'` or no `d.use` GPU device after §9.1 | run `select_cycles_device()` | safe |
| DENOISE_CPU | OIDN on CPU `[3P: S37]` | `cycles.use_denoising and not cycles.denoising_use_gpu` and GPU OIDN supported | set True | safe |
| DENOISE_OFF | final without denoise at < 1024 spp | `not use_denoising and samples<1024` | enable OIDN | safe |
| SAMPLES_ABSURD | 4096 spp default with no adaptive threshold, or 1 spp | `samples>1024 and not use_adaptive_sampling` | preset values | safe |
| NO_CAMERA | no active camera → `-a` fails | `scene.camera is None` | pick a camera named like CAM*/Camera, else create one via auto-frame | safe if one exists |
| CAM_NOT_FRAMING | subject outside frame | project subject AABB/bone heads with `world_to_camera_view` `[R-hi]`; coverage < 5 % or > 95 %, or centre outside | `camera.push shot=…` | consent |
| CAM_OCCLUDED | subject hidden behind geometry | `scene.ray_cast(dg, cam_pos, dir)` `[V: S33]` to 9 subject sample points; > 50 % blocked | report / suggest dolly | report |
| CLIP_PLANES | near clip cuts subject / far clip cuts set | `clip_start > 0.5*dist_to_nearest_subject_point` or `clip_end < farthest visible bbox` (defaults 0.1 / 1000 `[V: S33]`) | set to [0.01·d, 2·scene extent] | safe |
| COLOR_VIEW_STANDARD | "Standard" view → blown highlights; or Filmic/Raw leftovers | `view_settings.view_transform not in {AgX}` (AgX default since 4.0 `[V: S34]`) | set AgX (keep Standard if `film_transparent` comp workflow requested) | consent |
| EXPOSURE 🔍 | too dark / blown | proof EXR: subject log-avg luminance outside [0.09, 0.36] (±1 EV around 0.18) | `view_settings.exposure += log2(0.18/L)` clamped ±4 `[V: exposure def S33]` | safe |
| FILM_TRANSPARENT | transparent BG but PNG-RGB / MP4 output (alpha lost) or unintended | `film_transparent` vs format/codec alpha support | match intent | consent |
| OUTPUT_FORMAT | 5.0+: `media_type` must precede `file_format` `[V: S2]`; MP4 straight from render (no resume) | output is FFMPEG for > 50 frames | render EXR/PNG sequence, encode at end | safe |
| FRAME_RANGE | range ≠ action range / starts at 0 / `frame_map` ≠ 100:100 | compare with pushed strips; `frame_map_old!=frame_map_new` | set range to union of strips | consent |
| FPS_MISMATCH | engine fps ≠ scene fps | manifest fps vs push fps | resample motion (engine side) | safe |
| MOTION_BLUR_DEFAULT | shutter unexpectedly on/off | `render.use_motion_blur` (default off `[V: S33]`) vs shot spec | per preset | safe |
| DOF_UNFOCUSED | DoF on with no focus object / focus distance far from subject | `dof.use_dof and (focus_object is None and abs(focus_distance - d_subject) > 0.2 d)` | set focus_object=subject head bone (via empty) | safe |
| PERSISTENT_DATA | animation render without persistent data | `-a` and not `use_persistent_data` `[V: S17]` | set True (check VRAM headroom) | safe |
| SIMPLIFY_LEFT_ON | final with simplify on | `use_simplify` in final preset | off | safe |
| RES_PERCENT | 50 % left from preview | `resolution_percentage != 100` in final | 100 | safe |
| MISSING_FILES | missing textures/libraries/caches → pink/black | `bpy.data.file_path_foreach` / `os.path.exists` on images, libraries, caches (5.2 `EXPAND_*` flags `[V: S5]`); Lab MCP has the same tool `[V: S26]` | search relative dirs; `file.find_missing_files` `[R]`; else report | consent |
| ABS_PATHS | absolute paths break relocation | path not starting with `//` | `bpy.ops.file.make_paths_relative()` `[R-hi]` on the copy | safe (copy) |
| SCALE_0_01 | FBX cm import: armature/object scale 0.01 or 100 | object scale ≠ 1 on armature or skinned mesh; `scale_length` ≠ 1 | report; offer "apply scale" on a copy (affects rig constraints!) | consent |
| UNITS_SCALED_PHYSICS | rigid bodies with `scale_length≠1` | §3.2 | report; engine uses metres | report |
| ROT_MODE_MISMATCH | keys written in quaternion on Euler bones (no effect) | F-curve path vs `rotation_mode` | write in bone's mode (§6.2); 5.3 convert op `[V: S8]` | safe |
| REST_POSITION_ON | armature left in Rest Position → no animation visible | `armature.pose_position=='REST'` `[V: S33]` | set 'POSE' | safe |
| IK_FIGHTS_KEYS | IK/constraints override baked keys | pushed bone has enabled constraint with influence > 0 affecting rotation | §6.4 policies | auto via push |
| NLA_ACTIVE_OVERRIDES | active action overrides our NLA strip, or NLA muted/`use_nla=False` | `ad.action` animates same paths; `ad.use_nla` False; track muted/solo elsewhere `[V: S33]` | `push.mode=solo` | consent |
| RB_CACHE_NOT_BAKED | Blender rigid-body sim not baked → frames re-simulate per render process (wrong when frame-splitting) | `rigidbody_world.enabled and not point_cache.is_baked` | push engine bake as keyframes (§6.5) or `ptcache.bake_all` `[R]` | consent |
| RB_CACHE_BAKED_CONFLICT | Blender cache baked but engine results pushed | both present | free cache / kinematic | consent |
| MODIFIER_ORDER | Subdivision before Armature (slow, wrong weights), Armature not first deform | index of ARMATURE > index of SUBSURF/MULTIRES | report (do not reorder user stack); for proof preset rely on simplify | report |
| SUBDIV_RENDER_HIGH | render levels ≫ viewport (slow) | `levels_render ≥ 3` on large meshes | proof: simplify; final: report | report |
| SCRIPTED_DRIVERS | drivers need autoexec → static rig in headless | any `driver.type=='SCRIPTED'` with non-simple expression `[R]` | report; never auto-enable autoexec | report |
| ADDON_DEPENDENCY | file relies on add-on UI/drivers (Rigify rig UI, ARP) | `rig_id`/custom props present, add-on not enabled under factory startup | `--addons rigify` in worker args only when needed `[V: S10]` | safe |
| EEVEE_GLASS_BLACK | EEVEE refraction off → glass black `[3P: S37]` | material transmission > 0 and `use_raytrace_refraction==False` | set True on material copy | consent |
| HEADLESS_EEVEE_WINDOWS | EEVEE requested on headless Windows / Mesa llvmpipe | OS + session check; renderer string `[3P: S41]` | switch proof to Cycles low-spp or require desktop session | safe |
| GPU_SHARED_WITH_VIEWPORT | interactive Cycles viewport on same GPU (5.3 contention) `[V: S22]` | add-on heartbeat reports viewport rendered mode | ask user to pause; or use other GPU | report |
| BLACK_FRAME 🔍 | world/lights disabled, all-black proof | proof mean luminance < 1e-4 | lighting.apply studio_soft | consent |
| FILE_OPEN_ELSEWHERE | headless save would clobber interactive session | lock/heartbeat file | save as side library/copy | safe |

### 10.2 Intent-level presets (agents state intent, not settings)

**Render presets:** §9.2 (`proof`, `preview`, `final_eevee`, `final_cycles`). The preset engine also applies the matching preflight fixes.

**Auto-framing** (`camera.push shot={subject, size, angle}`):
1. Subject points: from the armature roles (head top = Head tail; feet = Foot/Toes; plus hands across all frames of the shot range, so motion stays in frame) or the mesh AABB.
2. Shot sizes, as framing target from the top of the head: `wide` (whole body ≈ 50 % of frame height, ground visible), `full` (head-to-feet ≈ 85 %), `medium` (head to hips ≈ 85 %), `close` (head + shoulders ≈ 85 %), `ecu` (face). These are cinematography conventions `[R]`.
3. Aim the camera at the subject's centre at eye height (or low/high ±15–30° pitch). Solve distance with `Object.camera_fit_coords(depsgraph, coords)` `[V: S33]` on the chosen subset, then add headroom (~5–10 % above the head) and lead room (offset toward the motion direction). Default lens 50 mm (`[V: S33]` default); 85 mm for `close`; 35 mm for `wide`.
4. Validate CAM_OCCLUDED and CLIP_PLANES; otherwise orbit ±15° in azimuth until clear. Report `framing:{coverage, occluded}`.

**Lighting rigs** (relative to subject height H and the camera direction):
- `three_point`:
  - key: area light, size 0.5H, 45° azimuth from camera, 35° elevation, distance 2H, energy auto;
  - fill: opposite side, 0.25–0.5× key, larger and softer;
  - rim: behind subject, 0.75× key, 30–60° elevation;
  - world: grey 0.02–0.05;
  - shadow-catcher floor if `film_transparent`.
  These are classic photographic ratios `[R]`.
- `studio_soft` (HDRI-less): two large areas (size 2H) plus a top area and a light-grey cyclorama world.
- `overcast`: Sun strength 1–3 with a large angle (≈ 10–20°) plus sky colour `[R]`.
- `keep`: do not touch the user's lights; only auto-exposure.
- The energy is set so the subject's key-side luminance lands near 0.18 under AgX at exposure 0, then refined by auto-exposure.

**Auto-exposure** (one proof frame):
1. Render a 256-px-wide EEVEE/Cycles 16-spp frame to EXR in scene-linear.
2. Read the pixels: 5.2+ via the `imbuf` buffer protocol `[V: S5]`; 5.3 via the `OpenEXR` module `[V: S6]`; older versions via `bpy.data.images.load(...).pixels`.
3. Mask the subject by projecting the subject AABB/capsules, or with an Object Index pass (pass names changed in 5.0: `IndexOB` → "Object Index" style `[V: S2]`).
4. `L = exp(mean(log(ε + Y)))` over the mask (log-average luminance, Reinhard-style "key" `[R]`). Set `exposure = clamp(log2(0.18 / L), -4, +4)`.
5. Check the highlights: % pixels above display white after the view transform is < 1 % (AgX rolls off, so mostly relevant to Standard).
6. Return `exposure_ev_suggest`.

---

## 11. Existing agent–Blender tools and their failure modes

| Tool | What it exposes | Failure modes our design avoids |
|---|---|---|
| **Blender Lab "MCP"** (official, Blender Foundation; v1.0.0 Apr 2026, v1.0.3 Sep 2026; requires Blender 5.1+; GPL-3.0-or-later; add-on TCP socket ⇄ stdio MCP server) `[V: S26]` | ~26 tools: `execute_blender_code` (+`_for_cli` background variant), blend-file summaries (datablocks, missing files, libraries, path info, usage guess), object summaries, screenshots of areas/windows, viewport jumps, `render_thumbnail_to_path`, `render_viewport_to_path`, API/manual doc search `[V: S26]` | Executes LLM code with "no guards" (their warning) `[V: S26]`. The CLI variant hangs when user add-ons (including MCP itself) load in background (#72) `[3P: S19]`. No physical model: a logged test had objects intersecting a pedestal, cropped by the frame edge, and an animation that "floats" `[3P: S28]`. |
| **`ahujasid/blender-mcp` → "mcp-for-blender"** (community, ~37k stars, GPL-3.0 per repo header, needs Blender 3.0+) `[V: S27]` | socket add-on + MCP server; object/material manipulation; **code execution**; viewport screenshots ("visual verification"); asset/AI-model generation integrations; premium cloud features `[V: S27]` | Arbitrary Python; the socket has no auth/encryption; telemetry on by default (opt-out) `[3P: S28]`. Verification by screenshot only: token-heavy (each image costs thousands of tokens `[R]`) and blind to physics. |
| **BlenderGPT and similar 2023-era add-ons** | prompt → generated bpy code executed in the UI `[R]` | same raw-exec problem; no scene model; brittle across API breaks (e.g. 5.0 action API removal `[V: S2]`) |

Why agents struggle (synthesis):
1. **Raw `bpy` exec**: the agent must know version-specific APIs (slotted actions, EEVEE id rename, `scene['cycles']` removal). Every API break is a fresh failure loop.
2. **No physical feedback**: nothing tells the agent a foot penetrates the floor or a body floats. Screenshots catch some issues late and expensively.
3. **Screenshot-only verification**: images are expensive in tokens, subjective, and miss sub-frame issues (skate) and off-screen issues.
4. **Silent defaults**: CPU rendering, CPU denoise, Standard view, missing camera, and so on (§10).

Our bridge answers each in turn:
- a declarative command set with version guards in one place;
- the engine lint and physics oracle as numeric feedback;
- numeric proof metrics before any image is looked at;
- preflight with automatic fixes.

---

## 12. Test plan

### 12.1 Headless, no GPU (CI: Linux container)
Matrix: Blender **4.5 LTS, 5.2 LTS, 5.3** official binaries (`-b --factory-startup --python-exit-code 1`), plus the `bpy==5.3.*` wheel on Python 3.13 for unit-level tests `[V: S9]`. 4.2 is a non-blocking job. Render engine in CI: Cycles CPU at 1–4 spp, tiny resolution. Workbench/EEVEE only where EGL/software GL is available, marked `xfail` otherwise.

Fixtures, generated by scripts so they stay licence-clean:
- (a) a procedural humanoid with **Mixamo-style** names, cm scale 0.01, Y-up FBX-like orientation;
- (b) a **Rigify** generated rig. Rigify is bundled in recent versions `[R]`; if not, the job is skipped and the gap reported;
- (c) a UE-style rig with a `root` bone;
- (d) a VRM-style rig;
- (e) a generic rig with random names, to test the topology pass;
- (f) a rig with mixed rotation modes (QUATERNION / XYZ / ZXY / AXIS_ANGLE), inherit-scale variants, `use_local_location=False`, non-uniform object scale, an armature parented to an empty, and a bone-parented prop;
- (g) a scene with rigid bodies, GN instances, collection instances, `scale_length=0.01`, and `frame_map` 100:50.

| Test | Pass criterion |
|---|---|
| Version guards | `bridge.hello` capability flags correct per version; slotted path on ≥ 4.4, legacy on 4.2 |
| PULL determinism | two pulls of the same file → identical buffer sha256 (except `pulled_at`) |
| PULL geometry | evaluated tri count equals `sum(len(loop_triangles))` from an independent depsgraph walk; GN/collection instance count equals `len(object_instances)` of mesh types |
| Units/axes | cube of 1 BU with `scale_length=0.01` → 0.01 m in manifest; world matrices metric; facing estimate −Y on fixtures; gravity raw/converted reported + warning |
| **Round trip pull→push→pull** | push the engine's identity motion (targets = current pose) → re-pull → `matrix_armature` equal within 1e-5 m / 1e-4 rad, all bones, all fixtures |
| **Keyframe fidelity** | random smooth motion (engine fixture) pushed; for every frame `frame_set(f)` and compare `O·P_b` to target: max rot error < 0.05°, pos < 0.1 mm (deform-only analytic); < 0.5° / 1 mm for proxy-bake (Rigify) |
| Rotation continuity | no quaternion sign flips (dot ≥ 0); Euler compat (no jump > 180° between frames) |
| Non-destructive | user's pre-existing action F-curves hashed before/after push: identical; NLA track "FORMA" added; active action unchanged in `nla` mode |
| Idempotency | push same motion twice → 1 action, 1 strip, same names; markers not duplicated |
| Revert | `undo.revert(push_id)` → datablock set and property values identical to pre-push snapshot |
| Side library | `libraries.write` output appended into a clean file reproduces the animation |
| Rigid body push | engine trajectories → object keys; `kinematic` policy set; re-pull matches trajectories |
| Rig mapping | each fixture: required roles MAPPED ≥ 0.85; generic fixture: topology pass recovers ≥ 13/15 required; deliberately ambiguous fixture → `ambiguous` non-empty and `ok_for_push=false` |
| Preflight | each §10.1 check has a fixture that triggers it and a fixture that doesn't; each safe fix makes the check pass and is revertible |
| Security | command schema fuzz: unknown commands rejected; paths outside job dir rejected; no `exec` reachable |
| Worker robustness | kill -9 mid-command → restart, command reported `retryable`; 1000-command soak, RSS growth < 10 % |
| Performance budgets | PULL of 2 M tris < 3 s (warm worker); push 100 bones × 1000 frames analytic < 2 s `[targets, to measure]` |
| Cold-start measurement | record worker start (empty) and file-load times per OS in CI artefacts (to compare with 0.46/1.59 s `[3P: S18]`) |

### 12.2 Needs the user's GPU machine (scripted "doctor" run, opt-in)
1. `bridge.hello`: lists OPTIX devices. A 64×64 proof confirms `device_used=OPTIX`. Then CPU vs GPU timing ratio > 3× (else `DEV_CPU_SILENT` suspicion).
2. OIDN GPU on/off timing (expect a large gap, cf. `[3P: S37]`).
3. EEVEE headless: Linux EGL/Vulkan without a display. Windows with a logged-in session (expect failure without one) `[3P: S41]`. Renderer string is not llvmpipe.
4. Warm-up costs: first vs second Cycles render (kernel load), first vs second EEVEE frame (shader cache).
5. Multi-GPU split (if more than one GPU): two processes, disjoint frames, `use_placeholder` resume test.
6. Contention test with the interactive viewport in Cycles rendered mode on 5.3 (#165281) `[V: S22]`.
7. Final preset sanity: 10-frame `final_cycles` and `final_eevee` on the user's character; output decodes; colour management AgX; exposure within ±0.5 EV of target.

---

## 13. Risks (ranked)

| # | Risk | Likelihood / impact | Mitigation |
|---|---|---|---|
| 1 | **Blender API churn every ~4 months** (5.0 removed legacy actions; 5.2 GN modifier API; 5.3 colour interop) `[V: S2, S5, S6]` | certain / medium | single compat module (`compat.py`) with capability flags; CI matrix on 4.5/5.2/5.3 + nightly alpha (5.4) job; never `scene['cycles']`-style access |
| 2 | **Control-rig write-back** (Rigify/ARP/custom) produces subtly wrong motion | high / high | proxy bake + measured fidelity report; refuse push when required roles ambiguous; show `fidelity` to the agent; user-confirmed role maps persisted |
| 3 | **Silent CPU / CPU-denoise / wrong device** on unknown machines | high / high (hours lost; cf. `[V: S25]` comment) | §9.1 discovery + proof-of-device; preflight blocking error for final renders |
| 4 | **GPU contention** with the user's interactive session (5.3 regression) `[V: S22]` | medium / medium | detect via add-on heartbeat; schedule renders when viewport idle; per-GPU workers |
| 5 | **Headless EEVEE on Windows** unsupported without a desktop session `[3P: S41]` | medium / medium | runner runs in user session (tray app), else Cycles low-spp proof |
| 6 | **Overwriting user work** (file open elsewhere, NLA/active action precedence) | medium / high | never save in place by default; side library; revert log; `FILE_OPEN_ELSEWHERE` |
| 7 | **User add-ons / scripted drivers** missing under `--factory-startup`, or hanging without it `[3P: S19]` | medium / medium | preflight `ADDON_DEPENDENCY`/`SCRIPTED_DRIVERS`; opt-in `--addons` list per file; never autoexec by default |
| 8 | Units/gravity semantics with `scale_length≠1` unverified | medium / medium | metres everywhere in the engine; explicit warning; test fixture (g) |
| 9 | Heavy files evaluate every modifier on load `[V: S21]` | medium / low | `--disable-depsgraph-on-file-load` for summary commands; persistent worker caches |
| 10 | Licensing: in-Blender code is GPL; Forma is GPL-3.0; Rokoko LGPL; Mwni unlicensed | certain / business | bridge code GPL-3.0-or-later; do not copy unlicensed tables; legal review of product↔Forma linkage |
| 11 | Name tables (§4.2) recalled, not verified | high / low (caught by tests) | fixture files per family; user-confirmed maps; topology fallback |
| 12 | Security: socket add-on reachable by other local processes | low / high | stdio for workers; add-on binds 127.0.0.1, random port, per-session token file with user-only permissions; declarative commands only |

---

## 14. Sources

Official (Blender):
- S1 Releases and support windows: https://www.blender.org/download/releases/ ; https://projects.blender.org/blender/blender-developer-docs/src/branch/main/docs/release_notes/index.md ; https://www.blender.org/releases/5-2/ ; https://projects.blender.org/blender/blender/milestone/33
- S2 5.0 Python API release notes: https://developer.blender.org/docs/release_notes/5.0/python_api/
- S3 4.4 Animation & Rigging (slotted actions): https://developer.blender.org/docs/release_notes/4.4/animation_rigging/
- S4 5.1 Python API (Python 3.13): https://developer.blender.org/docs/release_notes/5.1/python_api/
- S5 5.2 Python API (`gpu.init`, GN modifier API, imbuf, file_path_foreach): https://developer.blender.org/docs/release_notes/5.2/python_api/ ; 5.2 overview https://developer.blender.org/docs/release_notes/5.2/ ; 5.2 anim https://developer.blender.org/docs/release_notes/5.2/animation_rigging/
- S6 5.3 Python API: https://developer.blender.org/docs/release_notes/5.3/python_api/ ; 5.3 overview https://developer.blender.org/docs/release_notes/5.3/
- S7 5.2 Physics (XPBD): https://developer.blender.org/docs/release_notes/5.2/physics/
- S8 5.3 Animation & Rigging: https://developer.blender.org/docs/release_notes/5.3/animation_rigging/
- S9 `bpy` on PyPI: https://pypi.org/project/bpy/
- S10 Command-line arguments (5.3 manual): https://docs.blender.org/manual/en/latest/advanced/command_line/arguments.html
- S11 Blender as a Python module: https://docs.blender.org/api/current/info_advanced_blender_as_bpy.html
- S12 Building bpy: https://developer.blender.org/docs/handbook/building_blender/python_module/
- S13 Headless EGL (D15555 / rB3195a381): https://archive.blender.org/developer/differential/0015/0015555/index.html
- S14 Vulkan headless PR #131682: https://projects.blender.org/blender/blender/pulls/131682
- S15 Cycles release notes 5.0–5.3: https://developer.blender.org/docs/release_notes/5.0/cycles/ , …/5.1/cycles/ , …/5.2/cycles/ , …/5.3/cycles/
- S16 Cycles Sampling manual: https://docs.blender.org/manual/en/latest/render/cycles/render_settings/sampling.html
- S17 Cycles Performance manual: https://docs.blender.org/manual/en/latest/render/cycles/render_settings/performance.html
- S21 Issue #104564 (modifiers evaluated in background): https://projects.blender.org/blender/blender/issues/104564
- S22 Issue #165281 (5.3 GPU contention): https://projects.blender.org/blender/blender/issues/165281
- S23 Issue #60618 (`get_devices()` needed in background): https://projects.blender.org/blender/blender/issues/60618
- S24 Blender Open Data benchmark script (device enumeration): https://projects.blender.org/infrastructure/blender-open-data/src/branch/main/benchmark_script/info.py
- S26 Blender Lab MCP: https://projects.blender.org/lab/blender_mcp ; https://www.blender.org/lab/mcp-server/ ; https://projects.blender.org/lab/blender_mcp/src/branch/main/readme_tools.rst ; https://projects.blender.org/lab/blender_mcp/releases
- S29 glTF add-on manual: https://docs.blender.org/manual/en/latest/addons/scene_gltf2.html ; importer ops: https://docs.blender.org/api/current/bpy.ops.import_scene.html ; exporter source: https://github.com/KhronosGroup/glTF-Blender-IO/blob/master/addons/io_scene_gltf2/__init__.py
- S33 API reference pages (current = 5.3, and 4.4 where noted): ActionSlots, Action, ActionSlot, ActionKeyframeStrip (4.4 + current), ActionChannelbagFCurves (4.4 + current), AnimData, NlaStrip, Bone (`convert_local_to_pose`, `matrix_local`), PoseBone (`matrix`, `matrix_basis`), FCurveKeyframePoints, RigidBodyObject, RigidBodyWorld, UnitSettings, ID (`session_uid`), Object (`camera_fit_coords`, `convert_space`, `to_mesh`), Scene (`ray_cast`, `gravity`, `use_gravity`), SceneEEVEE, ColorManagedViewSettings, Camera, RenderSettings, Armature (`pose_position`), BlendDataLibraries (`write`), `bpy_extras.anim_utils` — all under https://docs.blender.org/api/current/ (e.g. https://docs.blender.org/api/current/bpy.types.Bone.html)
- S34 4.0 colour management (AgX default): https://developer.blender.org/docs/release_notes/4.0/color_management/
- S35 EEVEE ray tracing manual: https://docs.blender.org/manual/en/latest/render/eevee/render_settings/raytracing.html
- S36 4.1 Cycles (OIDN GPU + denoise benchmark): https://developer.blender.org/docs/release_notes/4.1/cycles/
- S39 4.2 Extensions: https://developer.blender.org/docs/release_notes/4.2/extensions/
- S40 4.5 EEVEE/Vulkan: https://developer.blender.org/docs/release_notes/4.5/eevee/ ; 5.0 EEVEE: https://developer.blender.org/docs/release_notes/5.0/eevee/ ; 5.1 EEVEE (shader compile timings): https://developer.blender.org/docs/release_notes/5.1/eevee/ ; Vulkan default PR #158803: https://projects.blender.org/blender/blender/pulls/158803
- S43 Issue #54638 (headless closed: EGL + Vulkan): https://projects.blender.org/blender/blender/issues/54638

Specs and third-party:
- S30 VRM 1.0 humanoid spec: https://github.com/vrm-c/vrm-specification/blob/master/specification/VRMC_vrm-1.0/humanoid.md
- S31 Unity HumanBodyBones: https://docs.unity3d.com/ScriptReference/HumanBodyBones.html ; humanoid ≥ 15 bones: https://docs.unity3d.com/Manual/UsingHumanoidChars.html
- S32 Licences: Rokoko (LGPL-3.0) https://github.com/Rokoko/rokoko-studio-live-blender ; Mwni retargeting (no licence shown) https://github.com/Mwni/blender-animation-retargeting ; Expy Kit https://github.com/pKrime/Expy-Kit ; VRM Add-on (MIT) https://github.com/saturday06/VRM-Addon-for-Blender
- S18 [3P] startup / batching measurements, Blender 5.2.2, Mac M4 & Windows RTX 3060: https://eight-engineering-blog.com/p998
- S19 [3P] Blender Lab MCP issue #72 (hang with user add-ons; 1.8 s factory): https://projects.blender.org/lab/blender_mcp/issues/72
- S20 [3P] headless Windows log, 4.5.9 EEVEE first frame 3.2 s vs 0.75 s: https://dev.to/onlytalk/headless-blender-on-windows-the-exact-command-line-four-failure-modes-and-what-batching-40-2f47
- S25 [3P] GPU-enable wrapper ("agent forgot … lost most of a two-hour job"): https://github.com/apekshik/anyscene/blob/HEAD/builder/blender_gpu.py
- S27 ahujasid/blender-mcp (mcp-for-blender): https://github.com/ahujasid/blender-mcp
- S28 [3P] logged Claude + Blender Lab MCP test: https://zuhuri.com/learn/stories/blender-mcp-claude-tested/
- S37 [3P] Blender 5.3 Cycles vs EEVEE on RTX 4090 (OptiX/CUDA/OIDN CPU vs GPU): https://promptowy.com/blender-cycles-vs-eevee/
- S38 [3P] Techgage OptiX vs CUDA: https://techgage.com/article/blender-3-4-performance-deep-dive-cycles-eevee-viewport/ ; OpenBenchmarking BMW27 OptiX: https://openbenchmarking.org/performance/test/pts/blender/7ab9687dd0867b21f02bd88ac62d3a59ab395951
- S41 [3P] EEVEE headless guide (cites the manual; vendor disclosure): https://irendering.net/eevee-next-headless-dilemma-cloud-render-farm-guide/
- S44 Local repo (read-only): /home/user/wrong-nebula/forma/bin/blend-bridge.mjs, crates/forma-core/src/export.rs, crates/forma-core/src/import.rs, LICENSE
