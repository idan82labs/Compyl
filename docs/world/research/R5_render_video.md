# R5 — Per-frame outputs, agent verification, shot checks, and interchange for a CPU-only engine

Date: 2026-12-05. Scope was re-weighted mid-task by the lead:
- Final frames are rendered by stock headless Blender (Cycles/EEVEE on the user's GPU). Another agent owns the bpy bridge and render presets.
- Our CPU renderer is now ONLY for agent-facing verification: contact sheets, strobes, annotated overlays, and camera-view previews that predict Blender framing 1:1. Control passes are optional.
- The user's north star is removing Blender know-how and the "render, look, tweak, re-render" loop. Section 3 covers shot checks that need no render, or one cheap proof frame.
- Conditioning video models is P2.

Evidence legend:
- **[V]** — verified from the primary source at the URL given.
- **[M]** — measured in this sandbox. 4 vCPU, no GPU, Python 3.13.18, ffmpeg 6.1.1, bpy 5.3.0 from PyPI.
- **[R]** — recalled. Not re-checked today; treat as likely but confirm before relying on it.
- **[E]** — my estimate or design inference.

Repository read (read-only):
- `/home/user/wrong-nebula/forma/crates/forma-core/src/render.rs` (1531 lines)
- `/home/user/wrong-nebula/forma/crates/forma-core/src/export.rs` (1810 lines)
- `/home/user/wrong-nebula/forma/crates/forma-core/src/instancing.rs` (the `Trs` and `to_gltf_space` parts)

I did not run cargo in the repo.

---

## 0. Executive summary

1. **The preview must be a real camera, not a studio view.** The current renderer has two limits:
   - It is orthographic only (`OrthoCam`, render.rs:490-503).
   - It auto-frames each view to the mesh extents (render.rs:616-646) and normalises depth per view (render.rs:638).
   
   Both make it useless for predicting a Blender frame. P0 is to add a perspective camera that uses Blender's camera model: `lens` mm, `sensor_width`/`sensor_height`, `sensor_fit` (AUTO/HORIZONTAL/VERTICAL), `shift_x`/`shift_y`, `clip_start`/`clip_end`, resolution and pixel aspect. It also needs scene input (many meshes, each with a per-frame transform) and world-space lights.
   
   Blender 5.3 defaults **[M]**: lens 50 mm, sensor 36×24 mm, fit AUTO, clip 0.1–1000 m, 24 fps, AgX view transform, motion blur off with shutter 0.5.
2. **Most of "render, look, tweak" can be replaced by geometry checks with no render at all.** These run on our scene state:
   - subject in frustum
   - shot size, headroom, lead room
   - occlusion fraction from an ID buffer or ray casts
   - camera inside geometry or near-plane clipping
   - focus distance vs subject, as circle of confusion in pixels
   - screen-space motion and blur length
   - 180°/30° continuity rules across cuts
   - physics plausibility (penetration, floating, foot skate)
   
   **One cheap Blender proof frame** (low-res, few samples) covers what geometry can't: exposure (black or blown), noise (two-seed difference), and flicker (luma deltas over a few sparse frames).
3. **Agent visual evidence should be a set of still images, not a video.** Use:
   - a 3×2 contact sheet with frame/time labels
   - a strobe (onion-skin) composite with trajectories and contact markers drawn on it
   - a top-down plan view with the camera frustum
   
   Evidence: image grids beat single frames for VLM video QA. GPT-4V improved by about 21 points (IG-VLM) **[V]**. VLMs remain weak on fine motion and camera motion (MotionBench, FAVOR-Bench) **[V]**. Drawn trajectories and correspondences improve MLLM spatio-temporal reasoning (MaP, Coarse Correspondences, TraceVLA) **[V]**.
4. **Interchange for v1 is a GLB with dense per-frame baked node-TRS animation.** It also carries an animated camera node and `KHR_lights_punctual`, plus a `sequence.json` holding the exact Blender camera parameters. glTF cannot express sensor fit, shift or focal-length animation, so those go in camera `extras` and in `sequence.json`. Blender's importer imports extras as custom properties **[V]**.
   
   Unreal needs skeletal meshes to play imported animation. So P1 is a "rigid skin" variant: one mesh, one joint per segment, weight 1.0.
5. **Baseline numbers [M], 4 vCPU, no GPU, ~140k-triangle scene:**
   - `import bpy`: 0.43–0.52 s.
   - Scene build: ~1.2 s.
   - Cycles CPU: 1.3–2.6 s/frame at 512² (16 spp + denoise); at 720p, 1.6 s (4 spp) and 10–12 s (16 spp + denoise).
   - Workbench through Mesa llvmpipe: 0.33 s/frame at 512² and 1.3–1.9 s at 720p.
   - EEVEE through llvmpipe: 39–93 s/frame at 512² and 67–90 s at 720p, i.e. unusable.
   - Without EGL libraries, both Workbench and EEVEE fail outright ("Couldn't open libEGL.so.1").
   - `pip install bpy` works on Python 3.13: bpy 5.1.0–5.3.0 ship only cp313 wheels, including `manylinux_2_28_x86_64` **[V/M]**.
   - Our target is 5–20 ms/frame **[E]**, about 100–400× cheaper than Blender's cheapest CPU path.

---

## 1. Current renderer and exporter: what exists and what blocks us

### 1.1 render.rs (cited path:line)

| Area | Where | Current behaviour | Why it blocks sequence / Blender-matched previews |
|---|---|---|---|
| Framebuffer | render.rs:15-31 | `thread_local!` pool holding `rgb: Vec<u8>` and `zbuf: Vec<f32>` | No object-ID, linear-depth, normal or velocity buffers. All shot checks below need an ID buffer. |
| Clear | render.rs:34-67 | Paints a fixed studio gradient; z cleared to 2.0 | Needs a configurable background and a ground plane, or no "belongs in world" cue is possible. |
| Rasteriser | render.rs:81-176 (flat), 178-295 (Gouraud), 297-417 (blend) | Pineda half-space bounding-box scan with early row exit; z is interpolated linearly in screen space | Works for perspective only if z is NDC z (affine in screen space). Gouraud colours need perspective-correct interpolation (1/w). There is no near-plane clipping, which perspective requires. |
| Lines/labels | render.rs:419-451, 453-487 | Z-tested lines; 3×5 glyph font that only has letters A–T (subset) | No digits, so frame numbers, timestamps and metres cannot be drawn. Extend the font with `0-9 : . - x m s` and a few more. |
| Camera | render.rs:490-503 | `OrthoCam { right, up, fwd }` only | Needs `PerspCam` with view and projection matrices built from Blender's parameters (§4.1). |
| Framing | render.rs:505-521, 616-646 | `project_view_bounds` plus "fit 86% of viewport" auto-scale per view | Auto-framing changes every frame (pumping) and never matches Blender. It must be bypassed when a camera is given. |
| Depth normalisation | render.rs:638 | `sz = (p·fwd − d_min)/d_span` per view | Not temporally stable. Store linear view-space depth (metres) per pixel instead. |
| Input | render.rs:525-531 | One `&PolyMesh`; triangle prep (normals, colours, feature edges) redone on every call (553-646, 688-713) | Needs a `SceneFrame { instances: [(mesh_id, Mat4)] }` with per-mesh prep cached across frames. That is the biggest per-frame saving. |
| Lighting | render.rs:650-651 | Key and fill light directions attached to the camera | Lighting shifts when the camera moves and cannot match Blender's sun. Use world-space lights from the scene. |
| Backface cull | render.rs:662-664 | Uses `cam.fwd` (the orthographic direction) | Perspective needs the per-triangle view vector `(v0 − eye)·n`. |
| AO/silhouette | render.rs:900-953 | Thresholds 0.045 and 0.0025 in per-view normalised depth | Re-express relative to linear depth, e.g. dz/z > 0.03. |
| PNG encoder | render.rs:1149-1307 | 8-bit RGB (colour type 2), fixed Huffman, Sub filter, streaming | Needs 16-bit greyscale (colour type 0, depth 16) for depth, RGBA (type 6) optionally, and an APNG writer. `write_png_chunk` (1309) and `crc32` (1525) are reusable as-is. |
| Size | render.rs:540, 817, 844 | Square output, clamped to 128–2048 | Needs W×H non-square output (16:9, 2.39:1, 9:16). |
| Layout | render.rs:816-839 | 2×2 viewport tuples plus crosshairs | Reusable pattern for contact sheets: viewports become grid cells. |

### 1.2 export.rs / instancing.rs

- **Y-up handling.** export.rs:183-192 converts with `(x,y,z) → (x,z,−y)` when `yup`. instancing.rs:151-181 converts a TRS (translation remap, scale swap, rotation `C·R·Cᵀ`). This can be reused directly to convert per-key animation TRS.
  - When `yup == false` the file is non-conforming. glTF mandates "+Y up, +Z forward, −X right", in metres **[V]**.
  - Animated export must force `yup = true`.
- **Root JSON.** export.rs:979-986 has no `animations`, `cameras` or `KHR_lights_punctual`. export.rs:494 is a single-mesh JSON string template, so extend the serde_json path (979) only.
- **Node TRS.** `emit_trs_node` (export.rs:751-776) already writes TRS rather than `matrix`. That is required, because animated nodes "MUST NOT" have `matrix` **[V]**.
- **Instancing.** The dedup and instancing strategy (`deduplicate_scene_nodes`, `EXT_mesh_gpu_instancing`, export.rs:565-1000) must treat animated nodes as ineligible. Each animated node must stay a real node so a channel can target it. Sharing the *mesh* is fine.

---

## 2. Output contract (prioritised)

### P0 — agent verification and the Blender bridge (build now)

Directory layout per take:

```
take_<id>/
  sequence.json            # manifest (schema below) — the source of truth
  scene.glb                # dense-baked animation + camera + lights (§5)
  checks.json              # shot + physics checks, per frame and per shot (§3)
  proof/                   # agent-facing stills
    sheet_cam.png          # 3x2 contact sheet from the shot camera, labelled
    strobe_cam.png         # onion-skin composite + trajectories + contact markers
    plan_top.png           # top-down ortho: trajectories, camera path + frustum per keyframe
    frame_<NNNNN>.png      # on-demand single frames (camera view), 8-bit sRGB
  (optional) preview.mp4   # only if ffmpeg found; for humans, not the agent
```

**Camera-view preview frame.**
- 8-bit sRGB PNG at "proof" resolution with the same aspect as the final render. Examples: 640×360 for 1920×1080; 480×204 for 2.39:1.
- Perspective, using exactly the projection from `sequence.json`.
- Draw a **safe-area / thirds overlay** as an option. Draw **letterbox masks** when `sensor_fit` crops.

**Contact sheet (`sheet_cam.png`).**
- Default 6 frames sampled uniformly in a 3×2 grid. IG-VLM found N=6 in a near-square grid best; square beat rows and columns **[V]** https://arxiv.org/abs/2403.18406.
- Offer 3×3 (9 frames) for longer shots.
- Each cell is about 512 px on the long edge. The whole sheet should stay at or below about 1568 px on the long edge, a typical VLM input ceiling **[R]**.
- Label every cell top-left: `f012 t0.50s` (needs digits in the font). Label top-right with the shot ID.
- Add a 1–2 px separator and a thin border colour-coded by check status (green / amber / red).

**Strobe composite (`strobe_cam.png`).**
- One camera-view image. Static scene at full opacity.
- The moving subject drawn every k frames (k chosen so 6–10 ghosts are shown). Ghost alpha ramps 0.25 → 1.0, oldest to newest.
- Optional temporal colour ramp (blue → red).
- Overlays:
  - 2D polylines of tracked joints and the centre of mass, with a tick per frame and a dot per ghost.
  - **Contact markers**: filled square where a foot is in contact; red X on collision or penetration events.
  - **Velocity arrows** at the newest pose.
- Rationale: overlaid point tracks or trajectories gave GPT-5.5 +4.2% (CLEVRER) and +8.9% (SSv2) on motion reasoning (MaP, 2026) **[V]** https://arxiv.org/abs/2608.11655. Correspondence marks gave GPT-4o gains of +6.0% on EgoSchema and +20.5% on ScanQA **[V]** https://openaccess.thecvf.com/content/CVPR2025/papers/Liu_Coarse_Correspondences_Boost_Spatial-Temporal_Reasoning_in_Multimodal_Language_Model_CVPR_2025_paper.pdf. Visual trace prompting helped VLAs **[V]** https://tracevla.github.io/.

**Plan view (`plan_top.png`).**
- Orthographic top-down with a 1 m grid and scale bar.
- Subject paths, the camera path, and the camera frustum wedge drawn at each sampled frame.
- Line of action drawn for 180° checks.
- Rationale: VLMs are weakest on camera motion. FAVOR-Bench reports camera-motion scores consistently below overall scores for all models, and MotionBench CM ≈ 0.38–0.63 **[V]** (FAVOR https://proceedings.neurips.cc/paper_files/paper/2025/file/d2a1e47f7dc635fac77fbd6e2ec799e4-Paper-Datasets_and_Benchmarks_Track.pdf; MotionBench https://openaccess.thecvf.com/content/CVPR2025/papers/Hong_MotionBench_Benchmarking_and_Improving_Fine-grained_Video_Motion_Understanding_for_Vision_CVPR_2025_paper.pdf). Make camera motion explicit in the plan view instead.

**`checks.json`.** Numeric results of §3, so the agent reads numbers first and images second.

**`scene.glb`.** See §5.

### P1 — interchange polish and optional passes

- **Depth.**
  - `depth16/NNNNN.png`: 16-bit greyscale PNG, **linear view-space distance along −Z in millimetres** (uint16; 0 means no hit; saturates at 65.535 m). Units are recorded in the manifest.
  - Alternative: `depth_scale` metres per unit (e.g. 1e-3) and an `inverse:false` flag.
- **IDs.** `id/NNNNN.png`: 8-bit palette or 16-bit greyscale instance ID, mapped in the manifest. This is the same ID buffer the shot checks use, dumped as a file.
- **Normals.** `normal/NNNNN.png`, camera-space, ScanNet/ControlNet convention.
  - ControlNet 1.1's NormalBAE says "blue is front, red is left, green is top" **[V]** https://github.com/lllyasviel/ControlNet-v1-1-nightly.
  - Encode `rgb = (n·0.5 + 0.5)·255` with n in a camera frame where +X points LEFT, +Y up, +Z toward the viewer **[E: derived from the quote]**.
  - Blender's tangent-space convention is R:+X, G:+Y, B:+Z **[V]** (glTF-Blender-IO docs). That is a different space; don't conflate them.
- **2D skeleton.** `pose/NNNNN.png` (OpenPose COCO-18 rendered à la controlnet_aux) plus `pose.json` with keypoints. Format in §6.
- **APNG** animated preview, built in (§7).
- **BVH** per articulated character, for retargeting in Blender/Unreal **[R]**: Blender imports BVH natively, with a HIERARCHY and per-frame Euler channels.
- **Rigid-skin GLB variant** for Unreal (§5.3).
- **mp4** via ffmpeg shell-out when present (§7).

### P2 — video-model conditioning (optional)

Render all control passes from exact scene state (§6):
- normalised inverse depth (8-bit RGB mp4)
- Canny-like edges from our feature edges and silhouettes
- semantic segmentation in the ADE20K palette
- exact optical flow (`.flo` and 16-bit PNG)
- DaS-style 3D tracking video
- Plücker ray maps
- per-entity 6DoF tracks (3DTrajMaster format)

Also consider USD `.usda` export.

### 2.1 `sequence.json` schema (v1)

All lengths are in metres, angles in radians unless the key says `_deg` or `_mm`, and time in seconds.

Frame `i` is at `t = i / fps` (i = 0..N−1). Blender frame = `frame_start + i`.

```jsonc
{
  "schema": "forma.sequence/1",
  "engine": {"name": "forma", "version": "0.5.0"},
  "units": {"length": "m", "time": "s", "angle": "rad"},
  "world_axes": {"up": "+Z", "forward": "+Y", "handedness": "right"},   // engine space (Z-up, like Blender)
  "gltf_axes": {"up": "+Y", "conversion": "(x,y,z)->(x,z,-y)"},           // what scene.glb contains
  "timing": {"fps": 24, "fps_base": 1.0, "frame_start": 1, "frame_count": 121,
             "sim_substeps_per_frame": 8, "time_of_frame": "t = (blender_frame - frame_start)/fps"},
  "render": {"resolution": [1920, 1080], "pixel_aspect": [1.0, 1.0],
             "proof_resolution": [640, 360],
             "view_transform": "AgX", "look": "None", "exposure_ev": 0.0,
             "motion_blur": {"enabled": false, "shutter_frames": 0.5, "position": "CENTER"}},
  "cameras": [{
    "id": "cam_main", "gltf_node": "cam_main",
    "model": "blender_persp",                 // future: "ortho"
    "static": {"sensor_fit": "AUTO", "sensor_width_mm": 36.0, "sensor_height_mm": 24.0},
    "per_frame": "cam_main.frames",           // or inline array below
    "frames": [ {
        "i": 0,
        "lens_mm": 35.0, "shift_x": 0.0, "shift_y": 0.0,
        "clip_start": 0.1, "clip_end": 200.0,
        "dof": {"enabled": false, "focus_distance": 4.2, "fstop": 2.8},
        "world_from_camera": [16 floats, column-major],   // engine Z-up world; camera looks -Z, +Y up (Blender/glTF camera convention)
        "K_px": [[fx,0,cx],[0,fy,cy],[0,0,1]],              // derived, at render.resolution, OpenCV pixel convention (origin top-left, +y down)
        "fov_x": 0.8571, "fov_y": 0.5054
    } ]
  }],
  "shots": [{"id": "S1", "camera": "cam_main", "frames": [0, 120],
             "subject": "hero", "intent": {"size": "MS", "thirds": "left", "lead": "right"}}],
  "entities": [{"id": "hero", "kind": "character", "gltf_node": "hero_root",
                "segments": ["pelvis","spine",...], "keypoints_map": "coco18"},
               {"id": "ball", "kind": "rigid", "gltf_node": "ball"}],
  "lights": [{"id":"sun","type":"directional","gltf_node":"sun","color":[1,0.96,0.9],"illuminance_lux":50000}],
  "passes": {"beauty_proof": "proof/frame_%05d.png",
             "depth16": {"path":"depth16/%05d.png","encoding":"linear_z_mm_uint16","invalid":0},
             "id": {"path":"id/%05d.png","palette":"id_palette.json"},
             "normal": {"path":"normal/%05d.png","space":"camera","encoding":"rgb=(n*0.5+0.5)*255, +X left,+Y up,+Z toward viewer"},
             "flow": {"path":"flow/%05d.flo","direction":"forward t->t+1","units":"px"}},
  "events": [{"i": 37, "type": "contact_begin", "a": "hero.foot_l", "b": "ground"}],
  "checks": "checks.json"
}
```

Three rules:
- `world_from_camera` is the **exact** matrix the preview used.
- Blender gets the same matrix after the Z-up → Y-up → Z-up round trip through glTF.
- `K_px` is derived, never authoritative. The Blender parameters are authoritative.

---

## 3. Automatic shot checks — replacing "render, look, tweak, re-render"

### 3.1 What a preview needs in order to predict the Blender frame (framing and occlusion)

All of the following must match exactly. Our side must use these values verbatim. The bpy bridge sets them from `sequence.json`, not from glTF alone.

1. **Camera transform at each frame.** Same interpolation, so bake dense keys for every frame (§5). Same axis convention: the Blender/glTF camera looks down local −Z with +Y up **[V glTF]**.
2. **Projection.** Blender's model **[R]** (the formula is standard; verify with the P0 calibration test below). With focal length `f` (mm) and image W×H px × pixel aspect:
   - Fit axis:
     - AUTO: the sensor width applies to the larger image dimension.
     - HORIZONTAL: `sensor_width` maps to the image width.
     - VERTICAL: `sensor_height` maps to the image height.
   - FOV along the fit axis: `fov = 2·atan(sensor/(2f))`. The other axis follows from the aspect ratio.
   - `shift_x`/`shift_y` are in units of the larger image dimension. They offset the principal point: `cx = W/2 − shift_x·max(W,H)`, sign to verify.
   - No lens distortion in Cycles perspective.
3. **Clip planes.** `clip_start`/`clip_end` cull geometry. Our near-plane clipping must use the same `clip_start`. Blender's camera default is 0.1 m, which matters for close-ups.
4. **Aspect and crop.** Same `resolution_x/y`, `pixel_aspect`, no border or crop. Overscan off. Render percentage 100%. Proof renders scale percentage but keep the aspect.
5. **Geometry at time t.**
   - Rigid transforms are exact.
   - Skinned characters: linear blend skinning in Blender and in glTF both match a rigid skin exactly.
   - Modifiers that change silhouette break the match: subdivision, displacement, hair, particles, volumes, geometry nodes. Flag them in `checks.json` as `preview_divergence_risk`.
6. **Visibility semantics.** Opaque surfaces match a z-buffer.
   - Alpha-clip, transmission and glass don't. Our preview treats glass as translucent (render.rs:568-574).
   - Blender's backface culling is off by default **[R]**. Our preview culls back faces unless `double_sided` (render.rs:662-664). For occlusion checks, render the ID buffer **without culling**.
7. **Frame timing.** glTF times are in seconds **[V]**. The Blender importer turns them into frames at the scene fps **[R]**, so the bridge must set `scene.render.fps`/`fps_base` and `frame_start` before import. Also store fps in `asset.extras`.
8. **Motion blur and DoF don't change framing.**
   - Motion blur shutter is centred on the frame by default **[R]**. Shutter 0.5 by default **[M]**.
   - DoF changes sharpness, not composition. §3.2 checks focus geometrically.

**P0 calibration test.** This is the acceptance gate for "1:1 framing":
1. Place 9 small spheres on a grid inside the frustum.
2. Render once in Blender with Cycles at 1 spp (Workbench where EGL exists).
3. Detect their centroids.
4. Compare with our projection.
5. Require ≤ 0.5 px RMS at 1920×1080, for each `sensor_fit` and for a non-zero shift.

This removes all [R] uncertainty in point 2.

### 3.2 Render-free checks (from scene state plus our ID buffer)

Unless marked otherwise, thresholds are **[E]** encodings of the cited rules. Tune them per show.

| # | Check | How | Default threshold | Source / rationale |
|---|---|---|---|---|
| 1 | Subject in frustum | Project the subject OBB and keypoints; compute the visible fraction of the subject's ID-buffer pixels against its unclipped projected area | fail if the centre is outside [0,1]²; warn if <95% of the subject is inside (unless intent is CU/ECU, where cropping is expected) | PhotoFlow rule m₁: subject centre must be in [0,1]² **[V]** https://arxiv.org/html/2605.23771 |
| 2 | Composition point | Screen distance d from the subject anchor (head/eyes for characters, centroid for props) to the target point (centre or a thirds intersection) | score `max(0, 1 − d/0.45)`; warn below 0.6 | PhotoFlow m₂ formula **[V]**; thirds/headroom/lookroom definitions in Lino's thesis **[V]** https://inria.hal.science/tel-01229590v1/file/main.pdf |
| 3 | Shot size | Classify by the lowest in-frame keypoint: shoulders → CU; waist → close/medium shot; knees → medium (American); feet → full; subject height < 0.3·H → long | must equal `shots[].intent.size` | Classes from Christie et al. 2008 survey §3.2 **[V]** https://people.irisa.fr/Marc.Christie/Publications/2008/CON08/870.pdf |
| 4 | Headroom | (top of head y − 0)/H, in normalised screen space | warn if <0 (head cropped) for MS and wider; warn if >0.25 for MS/CU **[E]**; eye line in [0.28, 0.40]·H from the top (upper-third line ±) **[E]** | Headroom and rule of thirds, Lino thesis **[V]** |
| 5 | Lead / look room | s = sign of the screen-x component of the subject's velocity (or of facing if it is static) | require free space on the leading side ≥ 55% of the frame width (subject x ≤ 0.45 when moving right, ≥ 0.55 when moving left) **[E]** | Lookroom, Lino thesis **[V]** |
| 6 | Occlusion of subject | Render the ID buffer at proof resolution, no culling. visible = subject-ID pixels / pixels of the subject rendered alone. Also run per-keypoint ray casts (head, hands) against the BVH | warn if visible <75%; fail if <40%; fail if the head is occluded for >N frames in an MS/CU, unless intent says "reveal" | Occlusion as a continuous percentage, and ray-cast practice: Christie 2008 §6 **[V]**. "Intentional occlusion not penalised": FilmFlow **[V]** https://arxiv.org/html/2610.30753 |
| 7 | Camera inside geometry / clipping | (a) Point-in-closed-mesh parity test for the camera position against every watertight mesh. (b) Any triangle intersecting the frustum slab [0, clip_start]. (c) Subject depth range outside [clip_start, clip_end]. (d) Visible far geometry beyond clip_end | (a) fail, (b) warn ("near-plane slicing"), (c) fail, (d) warn | FilmFlow hard check "camera–scene collision" **[V]**; CinemaTraj collision-free trajectories **[V]** https://arxiv.org/html/2607.26910 |
| 8 | Focus | Thin-lens circle of confusion. Aperture diameter A = f/N. CoC (mm, on sensor) = A·f·\|s − d\| / (d·(s − f)), with s = focus distance and d = subject eye distance. CoC_px = CoC/sensor_fit_mm·W_fit_px | when DoF is on: fail if the subject's CoC_px > 2.0 at final resolution **[E]**. Optionally warn if the background CoC is < 1 px when the intent is "shallow" | Thin-lens formula **[R]** |
| 9 | Screen speed and strobing | Per-frame screen displacement of subject keypoints (px/frame at final resolution) | warn if > 0.05·W per frame with motion blur off (judder risk) **[E]**; warn if the camera pans faster than about 1 frame-width per ~5 s at 24 fps **[R]**, the classic judder rule of thumb (`ASC` panning-speed tables) | Rule of thumb, verify with the user |
| 10 | Motion-blur sanity | blur_px = screen speed × `shutter_frames` | warn if subject blur > 0.03·W (unreadable action) or if blur is 0 while the speed is large; check that the shutter is 0.5 for a "180° shutter" | Shutter default 0.5 **[M]** |
| 11 | Horizon / roll | Camera roll relative to world up | warn if \|roll\| > 1° unless intent is "dutch" **[E]** | Toric space enforces a user roll ψ to avoid unintended canted shots **[V]** https://cinematography.inria.fr/files/2015/03/toric-space-tog-final.pdf |
| 12 | Cut continuity | Across a cut between shots with the same subjects: (a) **180° rule**: both cameras on the same side of the line of action (sign of `cross(B−A, cam−A)·up`). (b) **30° rule**: viewing-direction change ≥ 30° **or** shot size changes ≥ 1 class, else "jump cut". (c) Focus-of-interest screen positions roughly collocated | (a) fail, (b) warn, (c) warn if the subject screen centre moves > 0.33·W | Collocated focus across cuts: Christie 2008 §3.2 **[V]**; 180°/30° rules **[R]** (standard film grammar, Arijon) |
| 13 | Camera smoothness | Finite-difference camera velocity, acceleration and jerk, plus angular velocity | warn on jerk spikes > 5× the shot median **[E]**; fail on discontinuities (teleport) unless a cut is marked | — |
| 14 | Physics plausibility (no render) | From simulation state: (1) motion without force or contact, (2) rigid-body volume/scale change, (4) penetration depth, (5) floating (no support and \|v\| ≈ 0 for > 3 frames), plus foot skate: in-contact foot speed > 0.05 m/s | penetration warn > 5 mm, fail > 2 cm; skate warn > 5 cm/s **[E]** | The same law list WorldModelBench grades: Newton-1, mass conservation, fluid, impenetrability, gravity **[V]** https://arxiv.org/abs/2502.20694 |
| 15 | Character–world grounding | Contact gaps: minimum foot–ground distance per contact phase; shadow-receiver presence under the subject (a ground plane exists within 0.5 m); scale sanity (character height 1.4–2.1 m for adult humans **[E]**) | warn on a gap > 1 cm during contact; warn if there is no ground/shadow receiver in frame | Addresses the user's "doesn't belong in the world" complaint |

Cost: all of these come from the same proof-resolution ID/depth pass plus BVH ray casts. That is about 1–5 ms per checked frame **[E]**. Run checks on every frame, or every 2nd frame for long shots.

### 3.3 One-cheap-proof-frame checks (Blender proof render via the bridge)

Proof settings:
- 25% resolution (e.g. 480×270).
- Cycles at 4–8 spp plus OIDN, or EEVEE on GPU.
- Same view transform as final.
- Render 1 key frame per shot, plus 3 sparse frames for flicker.

| Check | Metric | Threshold [E] unless cited |
|---|---|---|
| Black frame | Mean display-referred luma Y′ (after AgX) | fail if mean < 0.03 or p99 < 0.08 |
| Blown highlights | Fraction of pixels with any channel ≥ 0.99 | warn > 1%; fail > 5%; fail if > 1% **inside the subject mask** (subject mask = our ID buffer, which aligns 1:1 by §3.1) |
| Subject exposure | Median subject Y′ | warn outside [0.25, 0.70]; also check subject/background contrast (median ratio < 1.15 → "subject doesn't separate") |
| Noise | Render the proof twice with different `seed` values. σ̂ = std(I₁ − I₂)/√2 per channel, over flat regions (low gradient). Without denoising, MC noise σ ∝ 1/√spp, so spp_needed = spp·(σ̂/σ_target)² | target σ < 0.01 on 0–1 display values for final (without denoiser). Report spp_needed to the render-preset agent. The 1/√N Monte Carlo law is standard **[R]**. Single-image alternative: Immerkær fast noise variance estimate **[R]** (Immerkær 1996, CVIU) |
| Flicker | For 3–4 proof frames: compare the Blender mean-luma change ΔL_B with our preview's ΔL_P over the same frames | warn if \|ΔL_B − ΔL_P\| > 0.03 (flicker not explained by content); also warn if `seed` is not animated while noise is visible **[R]** |
| Framing confirm | Compute the subject bbox from the proof (alpha or ID pass) and compare with our predicted bbox | IoU < 0.9 → our preview diverged (modifiers etc.); open a bug |

These replace a human scrubbing through a render. The agent gets numbers plus one small image.

### 3.4 Literature on automated cinematography and camera planning (what to encode)

- **Christie, Olivier & Normand 2008, "Camera Control in Computer Graphics"** (CGF) **[V]** https://people.irisa.fr/Marc.Christie/Publications/2008/CON08/870.pdf.
  - Shot classes: close-up (shoulders), close shot (waist), medium (knee), full, long.
  - Composition heuristics (Mascelli).
  - Collocated focus across cuts.
  - Occlusion as a continuous percentage; ray-cast and bounding-volume occlusion management. → checks 3, 6, 12.
- **Lino & Christie, Toric space (SCA 2012; TOG 2015)** **[V]** https://cinematography.inria.fr/files/2015/03/toric-space-tog-final.pdf.
  - A camera is (α, θ, φ) around two targets A and B, so two-subject framing becomes a 3-D search with an algebraic look-at.
  - On-screen positions are soft constraints (convex frames s_A, s_B) that reduce α to an interval.
  - Distance and vantage constraints.
  - Explicit roll ψ to avoid unintended dutch angles.
  - → Use it to **solve** framing (not just check it) for 2-character shots. Use 1-target spherical coordinates for singles.
- **Lino PhD thesis (Inria)** **[V]** https://inria.hal.science/tel-01229590v1/file/main.pdf. Definitions of headroom, lookroom and rule of thirds. → checks 2, 4, 5.
- **Cine-AI (Evin et al., CHI PLAY / PACM HCI 2022)** **[V]** https://arxiv.org/abs/2208.05701.
  - A 15-technique vocabulary (God's eye, CU, master, medium, long, free shot, quick/dolly zoom, stationary/handheld/steadicam tracking, slow-mo, cut).
  - A sequential pipeline: Positioning → Look → Tracking → FX.
  - → A good **schema for shot intent** in `shots[].intent`.
- **ChatCam (2024)** **[V]** https://doi.org/10.48550/arxiv.2409.17331. LLM plus a text→trajectory model, with "anchors" grounding trajectories on scene objects.
- **GenDoP (2025)** **[V]** https://arxiv.org/html/2504.07083. Autoregressive trajectory generation from text and RGB-D; DataDoP has 29K shots.
- **Mind-of-Director (2026)** **[V]** https://arxiv.org/abs/2603.14790. Parameterised camera template library: 12 single, 8 two-person and 1 group shot types, each a function T_k(Θ_k) with usage rules. → Mirror this as our `frame_subject(size, thirds, angle)` API.
- **CinemaTraj (ACM MM 2026)** **[V]** https://arxiv.org/html/2607.26910.
  - Atomic moves: dolly, orbit, crane, pan, tilt, zoom, arc.
  - Elevation and distance enums.
  - Scene-graph feasibility rules ("wall-adjacent forbids full orbit; ceiling-attached forbids crane").
  - Collision-optimised parametric trajectories.
- **FilmFlow (2026)** **[V]** https://arxiv.org/html/2610.30753.
  - 22 atomic operations, including Frame Subject, Screen Position Lock, Horizon Lock and Focus Follow.
  - A Critic scores renders, but **every plan first passes hard checks for camera–scene collision and execution validity**.
  - CinemaBench: 150 Blender scenes. → Same architecture as ours: hard geometric checks, then a cheap visual critic.
- **PhotoFlow (2026)** **[V]** https://arxiv.org/html/2605.23771.
  - Reviewer = 2 deterministic projection rules (m₁ in-frame/half-screen; m₂ = max(0, 1 − d/0.45)) + 4 VLM scores, weighted 0.10/0.10/0.15/0.15/0.25/0.25.
  - A 6-round render budget.
  - → Directly encodable. Note that the deterministic signals are cheap and come first.
- **VERTIGO (2026)** **[V]** https://doi.org/10.1007/978-3-032-36969-7_5. VLM scoring of Unity previews cut the character off-screen rate from 38% to nearly 0%. This is evidence that cheap previews plus an in-frame check matter most.

---

## 4. Fast CPU preview renderer — techniques and budgets

### 4.1 Required for v1 (verification only)

1. **Perspective camera, Blender parameterisation** (§3.1). Homogeneous clip-space **near-plane clipping** (Sutherland–Hodgman against w = clip_start). Store `1/w` for perspective-correct attributes and linear depth.
2. **Scene input with per-mesh cache.** Build triangle data, feature edges and normals once per mesh. Per frame, only transform vertices (one Mat4 per instance). Today all of this is rebuilt per call (render.rs:553-646, 688-713).
3. **Buffers.**
   - RGB u8
   - depth f32 (linear)
   - ID u16/u32
   - optional normal (octahedral 2×i8)
   - optional screen-velocity (2×f16/f32; free, because previous-frame transforms are known)
4. **"Belongs in the world" cues, cheapest first.**
   - (a) A **ground plane plus a 1 m grid** fading with distance.
   - (b) **Contact shadow / planar projected shadow**: project each opaque triangle onto the ground plane along the sun direction. Darken by 35–50% with a soft falloff by height above ground (a blob for small parts). Cost is about one extra raster pass of the dynamic objects. Planar projection is exact for a flat ground and very cheap **[R]** (the classic Blinn "Me and my (fake) shadow" technique).
   - (c) **Shadow map** (1024² orthographic for the sun) as the P1 general case: a depth-only pass plus a lookup per shaded pixel, with 2×2 PCF.
   - (d) The existing screen-space cavity AO and silhouettes (render.rs:900-953), rescaled to linear depth.
   - (e) **Depth fog / aerial perspective**: lerp toward the sky colour by `1 − exp(−d/d_fog)`.
   - (f) Key/fill/rim lighting in **world space**, aligned to the scene's sun and sky, so the preview's light direction matches the Blender render.
   - (g) Simple filmic tone curve (approximate AgX/Reinhard) applied to linear shading. Preview colours are not judged, but extreme contrast should look similar.
5. **Overlays.** 2D lines and polylines with alpha; digits in the font; markers.
6. **Static/dynamic split.** If the camera is static for a shot, render the static set once into colour, depth and ID. Per frame, restore those buffers by memcpy and rasterise only the dynamic objects. Shadows from static geometry are cached too, but dynamic objects' shadows still need the pass. With a moving camera this cache does not apply; fall back to the full pass.
7. **Threads.**
   - Parallelise **across frames**, not within a frame. Each worker has its own `thread_local` framebuffer (the existing `RENDER_POOL` already fits) and `std::thread::scope` with 4 workers. Contact sheets need only 6–9 frames, which is embarrassingly parallel. No dependency is needed (rayon is optional).
   - For a single 720p frame, split into horizontal bands and bin triangles by Y range. Do this only if single-frame latency matters.

### 4.2 Budgets (estimates [E])

Assumptions:
- ~1–3 ns per pixel test
- ~20–40 ns triangle setup
- 100k visible triangles after culling
- overdraw about 2

| Resolution | Raster (100k tris) | Shadow (planar or 1k² map) | AO + edges | PNG encode (existing fixed-Huffman) | Total / frame, 1 core | Effective, 4 cores (frame-parallel) |
|---|---|---|---|---|---|---|
| 512² | 3–6 ms | 1–3 ms | ~1 ms | 1–3 ms | **6–13 ms** | ~2–4 ms |
| 1280×720 | 5–10 ms | 2–4 ms | ~2–3 ms | 3–7 ms | **12–25 ms** | ~4–7 ms |
| 200k tris, 720p | 8–16 ms | 3–6 ms | 2–3 ms | 3–7 ms | **16–32 ms** | ~5–9 ms |

The module doc claims "<3 ms" for a 512² 2×2 sheet of a single mesh (render.rs:1, 825). That is consistent with the low end of these estimates for small meshes.

Validate with a micro-bench on our scene sizes. A 6-frame contact sheet should cost about **50–100 ms of CPU**, vs ≥ 1 s per frame for the cheapest Blender CPU path (§8).

---

## 5. Interchange for final rendering

### 5.1 glTF 2.0 facts we depend on [V] (https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html; I read the animation, camera, coordinate, node and skin sections, not the whole spec)

**Coordinates and nodes**
- Right-handed; "+Y as up, +Z as forward, and −X as right". Units are metres.
- Node rotation is a unit quaternion in XYZW order.
- TRS composes as T·R·S.
- A node targeted by animation: "only TRS properties MAY be present; `matrix` MUST NOT be present".

**Animation samplers**
- `input` is scalar float times in seconds, with `time[0] ≥ 0` and strictly increasing.
- The `input` accessor MUST have `min`/`max`.
- Output types:
  - translation VEC3 float
  - rotation VEC4 float, or normalised byte/short
  - scale VEC3 float
  - weights SCALAR
- Interpolation:
  - LINEAR: rotation "SHOULD" use slerp.
  - STEP.
  - CUBICSPLINE: 3× outputs (in-tangent, value, out-tangent) and ≥ 2 keys.
- Outside the input range, output is clamped.
- Samplers in one animation may have different inputs.

**Cameras**
- Local +X right, looks along −Z, +Y up.
- Perspective: `yfov` (radians, required), `aspectRatio` (optional), `znear` (required), `zfar` (optional → infinite).

**Skins**
- `joints` is required. `inverseBindMatrices` is MAT4 float, with the 4th row `[0,0,0,1]`.
- Joints need a common root.
- "Only the joint transforms are applied to the skinned mesh; the transform of the skinned mesh node MUST be ignored."
- A skinned node's primitives must have `JOINTS_0`/`WEIGHTS_0`.

**Visibility**
- Scale 0 on all axes may cull the node's subtree. That gives a cheap way to animate visibility, e.g. props appearing.

### 5.2 Blender importer facts

- Supports cameras, punctual lights and extras-as-custom-properties ("Custom properties are always imported") **[V]** glTF-Blender-IO docs (https://github.com/KhronosGroup/glTF-Blender-IO/blob/main/docs/blender_docs/scene_gltf2.rst).
- The first animation plays automatically.
- "Each animation will be imported as a single action, with multiple slots if the animation affects multiple objects" (Blender 4.4+ slotted actions). Older versions split the animation into per-object actions on NLA tracks **[V]** same doc.
  - → **Emit exactly one glTF animation per take.**
- Keyframe times are converted to frames using the scene frame rate **[R]**. The bridge must set fps before import. Dense per-frame keys at t = i/fps then land exactly on integer frames.
- Exporter notes say unsampled animation export can be wrong ("Do not sample animation can lead to wrong animation export") **[V]**. That is another argument for dense baking.

### 5.3 Unreal (Interchange)

- Has glTF/GLB "Import Into Level" and an Animations section: Import Animations, Import Bone Tracks, Animation Length, "Use 30Hz to Bake Bone Animation", Custom Bone Animation Sample Rate, Snap to Closest Frame Boundary **[V]** https://dev.epicgames.com/documentation/unreal-engine/interchange-import-reference-in-unreal-engine.
- Animation Sequences need a skeleton. Rigidly animated parts need "Convert Statics with Animated Transform to Skeletals" (5.8 naming) **[third-party, unverified]** https://propsmith.app/guides/import-glb-unreal-engine.
- A user report showed offsets when rigid node animations were imported as bone tracks (UE 5.3) **[V forum]** https://forums.unrealengine.com/t/mesh-become-offset-when-importing-with-animation/1736086.
- → For Unreal, ship the **rigid-skin variant**: one mesh, `skin.joints` = segment nodes, `JOINTS_0 = (seg,0,0,0)`, `WEIGHTS_0 = (1,0,0,0)`, IBM = inverse(global bind transform of the joint).
- Set Custom Sample Rate = our fps, not 30 Hz.
- Cameras and lights: use Level Sequence via our own Python/Editor script (out of scope v1).

### 5.4 Exact GLB animation structure (v1, P0)

**Asset and nodes**
- `asset.extras = {fps, fps_base, frame_start, frame_count, units:"m", source_up:"+Z", forma_version}`. `yup` is always true for animated export.
- Nodes:
  - `scene_root` (identity)
  - Each **rigid prop** is one node with a mesh.
  - Each **character** is `hero_root` (pelvis world transform). Child segment nodes carry **parent-relative** TRS, each with its own mesh (option A, node hierarchy), mirroring the articulation tree.
  - `cam_main` has `"camera": 0`. Its orientation is built so local −Z = the view direction and +Y = camera up. Then Y-up conversion (instancing.rs:151 logic).
  - `sun` has `extensions.KHR_lights_punctual.light = 0` (directional, `intensity` in lux) **[R units]**.
- `cameras[0].perspective`:
  - `yfov` derived per §3.1 from the **first frame**
  - `aspectRatio = W·px_aspect_x/(H·px_aspect_y)`
  - `znear = clip_start`, `zfar = clip_end`
  - `extras = {lens_mm, sensor_width_mm, sensor_height_mm, sensor_fit, shift_x, shift_y}` — the bridge applies these; they are imported as custom props.
  - Focal-length animation is not in core glTF (it would need `KHR_animation_pointer` **[R]**). It lives in `sequence.json` and the bridge keys `lens` per frame.

**Animations**
- Exactly one entry, `name = take_<id>`.
- One shared `time` accessor: SCALAR float, N values `i/fps`, with `min`/`max`.
- Per animated node:
  - `translation` (VEC3 float, N)
  - `rotation` (VEC4 float, N, normalised, **sign-continuous**: flip q_i if dot(q_i, q_{i−1}) < 0, so slerp takes the short arc)
  - `scale` only if it is ever non-unit
- Interpolation `LINEAR`.
- For camera **cuts** inside one take, either use `STEP` samplers on the camera node, or (preferred) one camera node per shot with visibility managed by the bridge's markers. `sequence.json.shots` drives the Blender markers and camera binding.

**Data layout**
- One bufferView for all animation floats (byteStride none), 4-byte aligned. Accessors per channel.
- Size: 30 nodes × 10 floats × 4 B × 240 frames ≈ 290 KB **[E]**, which is negligible.

**Bake vs sparse.** Dense bake at fps for v1: exact, robust, and it matches the simulator's output naturally. Optional P2: keyframe reduction (drop keys within ε = 0.5 mm / 0.05° of linear interpolation). Never use CUBICSPLINE for simulation data.

### 5.5 Alternatives

- **USD `.usda` (P2).** Text, easy to write. `upAxis = "Z"` and `metersPerUnit = 1` match our engine natively. Use `timeCodesPerSecond`/`framesPerSecond`, `xformOp:transform.timeSamples` or `xformOp:translate/orient` timeSamples, `UsdGeomCamera` (focalLength, horizontalAperture in mm·(1/10 scene unit) **[R]**) and UsdSkel for characters. Blender and Unreal both import USD **[R]**. It is better than glTF for camera fidelity (it has apertures and focal length) and for long takes.
- **BVH (P1).** Skeleton motion only, for retargeting onto a rigged final character.
- **Alembic (P2/avoid).** Needs a C++ library (Ogawa). Fine for baked geometry caches but not zero-dependency.
- **FBX: avoid.** Proprietary SDK; axis/unit ambiguity.

---

## 6. Survey: sim-to-video and control-conditioned video generation (P2 material)

### 6.1 Survey table

| System (year) | Conditioning inputs | Notes | URL |
|---|---|---|---|
| GPT4Motion (2023) | Blender physics → **Freestyle edge maps + normalised Z depth**; two ControlNets (Canny + depth) on SDXL | Training-free | https://arxiv.org/abs/2311.12631 **[V]** |
| MotionCraft (2024) | **Optical flow from a physics simulation** warps the noise latent of SD | Zero-shot | https://arxiv.org/abs/2405.13557 **[V]** |
| PhysGen (ECCV 2024) | Image + force/torque → rigid-body sim → image-space warping + relighting + video-diffusion refine (SDEdit-like) | | https://arxiv.org/abs/2409.18964 **[V]** |
| PhysDreamer (2024) | Material fields learned from video priors; MPM sim of 3D Gaussians | Not a control-map method | **[R]** arXiv 2404.13026 |
| PhysCtrl (NeurIPS 2025) | **3D point trajectories** from a generative physics net (550K sims) drive I2V | | https://arxiv.org/abs/2509.20358 **[V]** |
| WonderPlay (ICCV 2025) | Coarse sim → **pixel flow F (T×H×W×2) + coarse RGB render** ("bimodal control"), spatial masks | | https://arxiv.org/abs/2505.18151 **[V]** |
| Diffusion as Shader (2025) | **3D tracking video**: points coloured by first-frame camera-space XYZ normalised to [0,1]³, using **reciprocal z**, colours fixed over time, projected per frame | Directly producible from our scene | https://arxiv.org/abs/2501.03847 **[V]** |
| Go-with-the-Flow (CVPR 2025) | **Optical flow → warped noise** (real-time); camera and object motion | Needs a fine-tuned base | https://arxiv.org/abs/2501.08331 **[V]** |
| 3DTrajMaster (ICLR 2025) | Per-entity **6DoF pose sequences** [R\|T] ∈ ℝ^{3×4} per frame + entity text | | https://arxiv.org/abs/2412.07759 **[V]** |
| TrajectoryCrafter (ICCV 2025) | **Point-cloud renders** along a new camera path + source video (dual stream) | | https://arxiv.org/abs/2503.05638 **[V]** |
| GEN3C (2025) | 3D cache (colored point clouds from depth) **rendered along the user camera** + disocclusion mask | | https://arxiv.org/abs/2503.03751 **[V]** |
| CameraCtrl (2024) | **Plücker embeddings** of camera rays per pixel | | https://arxiv.org/abs/2404.02101 **[V]** |
| Cosmos-Transfer1 / 2.5 (2025) | Multi-control: **segmentation, depth, edge, blur ("vis")**; Transfer1 also shows LiDAR/HD-map. Spatiotemporal per-modality weights. Inputs are mp4. Missing controls are computed on the fly. 93-frame chunks; timing quoted for 720p 16 fps | Per-pixel weight masks | https://arxiv.org/abs/2503.14492, https://github.com/nvidia-cosmos/cosmos-transfer2.5 (docs/inference.md) **[V]** |
| VACE / Wan2.1-VACE (2025) | Control tasks: **depth, flow (FlowVis), gray, pose (body+face), scribble, layout_bbox, layout_track**; inpainting masks; reference images. Masks: white = generate; gray 127 = missing. ~81×480×832 (1.3B) / ~81×720×1280 (14B) | | https://github.com/ali-vilab/VACE, UserGuide.md **[V]** |
| Wan2.1 base | 81 frames default, `frame_num = 4n+1`, 16 fps, 480p (832×480) / 720p (1280×720) | | https://github.com/Wan-Video/Wan2.1 **[V]** |
| Wan2.1/2.2-Fun Control (VideoX-Fun) | **Canny, Depth, Pose, MLSD, trajectory**; camera-control variants. Wan2.1-Fun: 81 frames @ 16 fps, 512/768/1024. Wan2.2-Fun-5B: 121 frames @ 24 fps. CogVideoX-Fun V1.1: 49 frames @ 8 fps; V1.5: 85 frames @ 8 fps | | https://github.com/aigc-apps/VideoX-Fun **[V]** |
| LTX-2 IC-LoRA (2026) | Canny / Depth / Pose (DWPose) / Union. Reference control video at 0.5× resolution for Union ("ref0.5") | | https://huggingface.co/Lightricks/LTX-2-19b-IC-LoRA-Union-Control **[V]** |
| Wan-Animate (2025) | **Spatially aligned 2D skeleton (VitPose)** + implicit face features; relighting LoRA for replacement | | https://arxiv.org/abs/2509.14055 **[V]** |
| Champ (2024) | **SMPL-rendered depth, normal, semantic maps + DWPose skeleton** | | https://arxiv.org/abs/2403.14781 **[V]** |
| MimicMotion (2024) | DWPose skeleton with **confidence → brightness** of keypoints and limbs | | https://arxiv.org/abs/2406.19680 **[V]** |
| AnimateAnyone / UniAnimate | OpenPose/DWPose skeleton video + reference image | | **[R]** |
| Commercial: Runway Act-Two, Kling 3.0 Motion Control, Aleph/Seedance (2026) | **Driving RGB video** (a real performance), not control maps. Act-Two: 3–30 s, 24 fps output, 1280×720 etc. Kling: 3–30 s, mp4/mov, ≤ 100 MB, 340–3850 px, "real-person motion recommended" | | https://help.runwayml.com/hc/en-us/articles/42311337895827, https://kling.ai/document-api/api/video/motion-control.md, https://dev.runway.com/learn/edit-and-finish-video-api **[V]** |

**Implication.** Open models want control *maps*. Commercial products want *driving video*. For commercial use, our best artefact is a clean camera-view RGB render of a human-proportioned character (or the Blender render). Whether mannequin motion transfers well is untested **[E]**. That risk is listed in §9.

### 6.2 Exact formats (P2 encoders)

**Depth for control (8-bit).**
- Most ControlNet and video control models are trained on MiDaS / Depth-Anything outputs. Those are **relative inverse depth (disparity): near = bright**, min-max normalised per frame **[R]**. GPT4Motion used "normalized Z" from Blender **[V]**. ControlNet 1.1 is "robust … on real depth map from rendering engines" **[V]**.
- Recommended: `v = (1/z − 1/z_far)/(1/z_near − 1/z_far)`, using **per-sequence** (not per-frame) z_near/z_far from the subject's depth range (avoids flicker). Store 8-bit grey replicated to RGB.
- For metric use, store the 16-bit linear-mm PNG from P1.

**Normals.** See P1 (BAE/ScanNet colours).

**OpenPose COCO-18 as drawn by controlnet_aux [V]** (https://raw.githubusercontent.com/huggingface/controlnet_aux/master/src/controlnet_aux/open_pose/util.py):
- Keypoint order **[R]**: 0 nose, 1 neck, 2 R-shoulder, 3 R-elbow, 4 R-wrist, 5 L-shoulder, 6 L-elbow, 7 L-wrist, 8 R-hip, 9 R-knee, 10 R-ankle, 11 L-hip, 12 L-knee, 13 L-ankle, 14 R-eye, 15 L-eye, 16 R-ear, 17 L-ear. The neck is synthesised as the shoulder midpoint.
- `limbSeq` (1-indexed) **[V]**: [2,3],[2,6],[3,4],[4,5],[6,7],[7,8],[2,9],[9,10],[10,11],[2,12],[12,13],[13,14],[2,1],[1,15],[15,17],[1,16],[16,18].
- Colours (one per limb/keypoint, written directly into an RGB canvas) **[V]**: [255,0,0],[255,85,0],[255,170,0],[255,255,0],[170,255,0],[85,255,0],[0,255,0],[0,255,85],[0,255,170],[0,255,255],[0,170,255],[0,85,255],[0,0,255],[85,0,255],[170,0,255],[255,0,255],[255,0,170],[255,0,85].
- Limbs are filled ellipse polygons (`stickwidth = 4`) at **0.6× colour brightness**. Joints are filled circles, radius 4.
- Hands: 21-point HSV-coloured edges at thickness 2, keypoint dots radius 4. Face points: white, radius 3 **[V]**.
- Black background.
- BODY_25 (adds MidHip=8 and feet) is **not** what controlnet_aux draws **[R]**. Emit COCO-18.
- For MimicMotion-style confidence, scale colour by visibility; we know true occlusion from the ID buffer.

**Segmentation.** ADE20K 150-class palette (ControlNet 1.1 also accepts COCO's 182 colours) **[V for counts]**. Ship a palette table; map our semantic tags → ADE classes (person = 13 in the 1-indexed ADE list **[R]**).

**Flow.**
- Middlebury `.flo` **[R]**: float32 magic 202021.25, int32 W, int32 H, then interleaved (u,v) float32, row-major.
- Visualise with the Baker et al. colour wheel for VACE-style "flow" control **[R]**.
- Ours is exact forward flow from known transforms plus the depth test (disocclusions flagged in a mask).

**DaS tracking video.** Sample N surface points on frame 0, colour = normalise(x, y, 1/z) in frame-0 camera coordinates, then splat every frame **[V]**.

**Plücker.** Per pixel (o×d, d) with d the unit ray direction in world space; 6 channels; store float32 `.npy`-like raw, or recompute from `sequence.json` **[V concept]**.

**Frame and size conventions.**
- Wan/VACE: 81 frames @ 16 fps, 4n+1 frames, 832×480 or 1280×720 **[V]**.
- Wan2.2-5B Fun: 121 @ 24 **[V]**.
- CogVideoX-Fun: 49 @ 8 **[V]**.
- Cosmos-Transfer2.5: 93-frame chunks, 720p 16 fps cited **[V]**.
- LTX: frames 8n+1, dims divisible by 32 **[R]**.
- → Our exporter needs `--fps 16 --frames 81 --size 832x480` presets, and must resample the simulation to the model's fps.

---

## 7. Encoding with minimal dependencies

| Format | Build in? | Notes |
|---|---|---|
| PNG 8-bit RGB | **Have** (render.rs:1149) | Add colour type 0 at 16-bit (depth/ID) and type 6 (RGBA overlays). Fixed Huffman is OK for proofs. |
| APNG | **Build in (P1), ~150 LOC** | Per W3C PNG 3rd ed. **[V]** https://www.w3.org/TR/png-3/: `acTL{num_frames u32, num_plays u32}` before the first IDAT. Per frame, `fcTL{seq u32, w, h, x_off, y_off u32, delay_num u16, delay_den u16 (0 ⇒ 100), dispose_op u8 (0 NONE, 1 BACKGROUND, 2 PREVIOUS), blend_op u8 (0 SOURCE, 1 OVER)}`. Frame 0 data in IDAT, later frames in `fdAT{seq u32, zlib data}`. fcTL and fdAT share one sequence counter starting at 0, no gaps. Reuse `write_png_chunk` and `crc32`. Use delay = 1/fps (num=1, den=fps). |
| GIF | P2 | Needs median-cut or octree quantisation, LZW and frame disposal. APNG is better quality for the same effort. VLM APIs typically read only the first frame of animated images **[R]**, so the agent should get sheets, not animations. |
| mp4 (H.264) | **Shell out** to `ffmpeg` when on PATH | See the commands below. |
| 16-bit depth video | Shell out (lossless) | See the commands below. |
| EXR | P2 / avoid | Uncompressed scanline EXR (half/float) is about 300 LOC with no compression. 16-bit PNG in mm covers v1. |

**ffmpeg commands.**

H.264 for humans from raw piped RGB **[M: verified]** (output h264, yuv420p, 24/1, 24 frames):
```
ffmpeg -y -f rawvideo -pix_fmt rgb24 -s 1280x720 -framerate 24 -i - \
  -c:v libx264 -preset veryfast -crf 18 -pix_fmt yuv420p -movflags +faststart out.mp4
```

From a PNG sequence:
```
ffmpeg -y -framerate 24 -i proof/frame_%05d.png -c:v libx264 -crf 18 -pix_fmt yuv420p out.mp4
```
- yuv420p **requires even W and H**. libx264 rejected 1279×720 with "width not divisible by 2" **[M]**. Pad with `-vf pad=ceil(iw/2)*2:ceil(ih/2)*2`.

Lossless 16-bit depth from a 16-bit grey PNG sequence **[M: verified]** (output ffv1 gray16le):
```
ffmpeg -y -framerate 16 -i depth16/%05d.png -c:v ffv1 -pix_fmt gray16le depth.mkv
```

Control videos for VACE/Cosmos (8-bit visualisations) **[E]**:
```
ffmpeg -framerate 16 -i ctrl/%05d.png -c:v libx264 -crf 12 -pix_fmt yuv420p ctrl.mp4
```

Policy: PNG/APNG/`sequence.json`/GLB are built in. Video is opportunistic via ffmpeg. If ffmpeg is missing, emit PNG sequences and print the exact command.

---

## 8. Render-time baseline (Blender, CPU, no GPU)

### 8.1 Measured here [M]

Setup:
- 4 vCPU, 15 GB RAM, no GPU, Ubuntu.
- `uv pip install bpy==5.3.0` into a Python 3.13 venv: 4.7 s from cache; about 1 GB installed.
- Test scene: plane + 15 UV spheres (96×48) + 20 cylinders. 70,441 faces, about 140k triangles. 1 sun, 1 camera, PNG output.
- Script: `/tmp/claude-0/s/929233847937/scratchpad/bench/blender_bench.py`.

Results:

| Engine / config | 512×512 per frame (frames 1/2/3) | 1280×720 per frame | Fixed overhead |
|---|---|---|---|
| `import bpy` | — | — | 0.43–0.52 s |
| Scene build (factory reset + primitives) | — | — | ~1.2 s |
| Cycles CPU 16 spp, adaptive, OIDN denoise | 2.60 / 2.26 / 1.32 s | 10.6 / 12.3 / 9.9 s | first frame includes kernel/BVH warm-up |
| Workbench, no EGL libs | **fails**: "Couldn't open libEGL.so.1"; Vulkan init fails | fails | — |
| Workbench via Mesa llvmpipe (libegl1 + mesa installed) | 1.28 / 0.33 / 0.37 s | 1.89 / 1.54 / 1.31 s | — |
| Cycles CPU 4 spp, no denoise | — | 1.76 / 1.63 / 1.59 s | — |
| EEVEE via llvmpipe | 92.7 / 38.6 / 64.4 s | 67.0 / 70.0 / 90.3 s | unusable |

Note: OIDN denoising dominates at 720p, so 16 spp + denoise is about 6× slower than 4 spp without it. A proof frame should use a lower resolution (25%) rather than skipping the denoiser.

End-to-end for one proof frame (process start + import + scene build + 1 Cycles frame at 512², 16 spp): **~4–5 s**. For a 6-frame contact sheet: about 10–15 s on CPU. Our engine's target is about 0.1 s.

### 8.2 bpy on Python 3.13 [V: PyPI JSON, fetched today]

- bpy 4.2.x LTS, 4.3, 4.4, 4.5.x LTS (through 4.5.17, 2026-11-24) and 5.0.x: **cp311 only**.
- **bpy 5.1.0 (2026-03-17) and later — 5.1.x, 5.2.0–5.2.5, 5.3.0 (2026-11-10): cp313 only.** Wheels: `manylinux_2_28_x86_64`, `macosx arm64`, `win_amd64`, `win_arm64`. `requires_python ==3.13.*`.
- → `pip install bpy` on 3.13 works with 5.1+. It renders Cycles CPU headless out of the box **[M]**.
- Workbench/EEVEE need an EGL/Vulkan-capable driver. On a GPU box that is the NVIDIA EGL driver; on CPU it is Mesa llvmpipe (slow).

### 8.3 Baseline plan (to publish a fair comparison)

1. **Scenes:**
   - S1: 50k triangles (one character + ground + 5 props)
   - S2: 200k triangles
   - 120 frames, 24 fps, static and moving camera variants.
2. **Our engine:** proof frame, contact sheet (6), strobe and checks. Report ms/frame p50/p95 at 512² and 720p, 1 thread and 4 threads, PNG encode included.
3. **Blender, same scenes via `scene.glb`:**
   - (a) process start + import + 1 frame: cold, which is the agent-loop reality
   - (b) steady-state per-frame for 24 frames
   - Configs:
     - Workbench, GPU EGL
     - EEVEE, GPU
     - Cycles GPU (OptiX/CUDA) at 16 spp + OIDN
     - Cycles CPU at 4/16/64 spp
     - Workbench and EEVEE on llvmpipe (to document the no-GPU case)
   - Run each config 3×; report the median.
4. **Report:** "time to first useful evidence" (agent gets a sheet), time per iteration of a shot tweak, and the number of render iterations saved by §3 checks. Measure on a 20-task shot-fixing set: how many tasks are solved with zero Blender renders vs with one proof frame.
5. **Hardware:** record CPU model, cores, GPU, driver, Blender version and the bpy wheel tag.

---

## 9. Risks

1. **Projection mismatch with Blender.** Sensor fit and shift semantics are [R].
   - Mitigation: the §3.1 calibration test is a CI gate.
   - Store the Blender parameters as authoritative; K is derived.
2. **Modifiers and shaders that change silhouette** (subdivision, displacement, hair, alpha cut-outs, transmission) make preview occlusion and framing wrong.
   - Mitigation: flag `preview_divergence_risk`, and confirm with one proof frame (bbox IoU ≥ 0.9).
3. **Unreal rigid animation import is version-dependent.** Option naming changed in 5.8 (third-party source). There are reports of offsets.
   - Mitigation: ship the rigid-skin variant; test on UE 5.6–5.8.
4. **glTF importer fps conversion.** Wrong scene fps before import gives off-by-time keys.
   - Mitigation: the bridge sets fps first; dense keys at i/fps; also store `asset.extras.fps`.
5. **Quaternion sign flips and slerp across ±q** cause 360° spins in Blender.
   - Mitigation: enforce hemisphere continuity when baking.
6. **VLMs remain weak at fine motion** (MotionBench/FAVOR best ≈ 50–58%).
   - Mitigation: numbers-first (`checks.json`), overlays that make motion visible, and a plan view. Don't rely on a VLM to detect foot skate; compute it.
7. **Thresholds in §3 are engineering defaults [E],** not validated cinematography law.
   - Mitigation: make them per-project config; log overrides; tune on user feedback.
8. **Proof-frame exposure/noise metrics depend on the view transform and denoiser.**
   - Mitigation: always proof with the final colour management; compute noise without the denoiser (two seeds), then predict.
9. **Control-pass conventions drift between models** (depth inverse vs metric, pose BODY_25 vs COCO-18, fps 8/16/24).
   - Mitigation: P2 per-model presets with explicit encodings in the manifest.
10. **Commercial motion-transfer models want real-person driving video.** Mannequin previews may transfer poorly; untested.
11. **Rendering EEVEE/Workbench headless needs EGL.** On user GPU machines that is fine. On CI or CPU boxes, EEVEE is unusable (39–93 s/frame on llvmpipe [M]).
12. **Determinism:** frame-parallel rendering must not change output. Each frame is independent; keep all RNG seeded per frame.

---

## 10. Memory candidates (for the main session)

- (Measured today) bpy 5.1+ wheels on PyPI are cp313 only. 4.x/5.0 are cp311 only.
- (Measured today) In this sandbox, Workbench/EEVEE fail without libEGL. EEVEE on llvmpipe takes about 40–90 s/frame.
