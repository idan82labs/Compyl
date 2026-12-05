# R6 — Baseline environment & verification stack (Forma v0.4.5 + stock Blender via bpy)

Measured 2026-12-05 on a machine with 4 cores, 15 GB RAM, rustc/cargo 1.97, Python 3.13. Repo: `/home/user/wrong-nebula/forma` @ `5cecae8` (shallow, upstream `main`).
Scratch root: `/tmp/claude-0/s/929233847937/scratchpad/work/baseline/` (below written as `$B`).
Venv: `$B/venv` → `source /tmp/claude-0/s/929233847937/scratchpad/work/baseline/venv/bin/activate` (1.7 GB, includes bpy).

Every number below was measured in this session. Where something else running at the same time could have skewed a number, the note says so.

---

## 1. Build & test baseline (Forma)

| Item | Result |
|---|---|
| `cargo build --release` (cold, empty `target/`, crates downloaded from crates.io) | **27.5 s** wall, exit 0, 18 crates compiled, 0 warnings. Note: a `pybullet` source build was compiling at the same time. |
| Same, re-measured clean in a separate `CARGO_TARGET_DIR` (registry already cached, machine quiet) | **28.5 s**; output `forma` byte-identical to the first build |
| `cargo build --release -p forma-print` (after workspace build) | 9.3 s, exit 0 (crate version is 0.4.2) |
| `cargo test` (default members; includes the debug build) | **145.1 s** wall, exit 0. **182 passed / 0 failed / 0 ignored** |
| — per crate | forma-cli 5 (cli_exit_codes 1, cli_fs_guard 1, scene_materials_cli 3); forma-core 119 (unit 11, adversarial_soundness 7, boolean_seams 4, clearance_fit 5, feature_extraction 7, fuzz_features 7, fuzz_invariants 5, issue_regressions 24, kernel_tests 27, mcp_ergonomics 5, regression_fixes 8, units_export 9); forma-lang 51 (unit 7, audit_regressions 18, ergonomics_scent 4, fuzz_expressiveness 3, lang_expressiveness 10, lint_critique 2, validation 7); forma-mcp 7; doctests 0 |
| Slowest test binaries | fuzz_expressiveness 34.4 s, fuzz_invariants 21.5 s, audit_regressions 21.2 s, boolean_seams 15.5 s, kernel_tests 13.1 s |
| `cargo test -p forma-print` | 6.5 s, **85 passed / 0 failed** (lib 71, cli_and_mcp 9, library_pipeline 5) |
| `cargo clippy --workspace --all-targets` (clippy 0.1.97) | exit 0, 11.2 s, **0 warnings** (all 7 workspace crates checked) |
| Binary sizes (release) | `forma` **3,448,616 B**; `forma-mcp` **3,471,184 B**; `forma-print` **4,221,840 B**; `wasm/forma.wasm` (in the repo, not rebuilt) 1,286,891 B |
| `git status` | Clean. `/target` is ignored (`.gitignore:2:/target`). The e2e run also created the ignored folders `research/rag/__pycache__`, `research/scripts/__pycache__` and `tests/e2e/__pycache__`. |

**Flaky test (surprise):** `cargo test --release -p forma-cli --test cli_exit_codes` failed 1 of 3 times with:
`panicked at crates/forma-cli/tests/cli_exit_codes.rs:18:10: write stdin to forma: Os { code: 32, kind: BrokenPipe, message: "Broken pipe" }`.
This is a race: `forma` exits before the test finishes writing stdin. The debug-profile `cargo test` passed.

Logs: `$B/build_release.log`, `$B/build_release_cold2.log`, `$B/build_print.log`, `$B/test.log`, `$B/test_print.log`, `$B/clippy.log`.

## 2. Exercising the product

### Commands and output
- `forma spec` prints a 1,536-byte grammar card (`$B/scenes/forma_spec.txt`); topic cards are in `forma_spec_{scene,deform,curves,uv,remesh}.txt`. The CLI help is in `forma_help.txt`.
- Scene script `$B/scenes/room.forma`: a floor slab, a table (top plus 4 legs as `inst` instances), a chair (seat, backrest, 4 legs as `inst`), and a mug placed with `on(table_top)`.
  `forma eval --strict --critique --scene --out room.glb --render room.png room.forma` → exit 0. The output (`room_observation.txt`) is shown below:
  ```
  OK [9.89ms] parts=5 insts=8
  - backrest: V=8 F=6 WT=ok NM=0 B=0 g=0 vol=0.008 bbox=[...] size=[0.45,0.04,0.45]
    tags: back(1) bottom(1) front(1) left(1) right(1) top(1)
  ... (one line plus tags per part)
  instances: 8 (2 protos: cleg x4 [chair], leg x4 [table])
  diff: +backrest (vol=0.008); +floor (vol=1.600); ...
  lint[WARN|EXTREME_ASPECT]: floor: extreme aspect ratio (40.0:1 > 20.0:1)
  lint[WARN|EXTREME_ASPECT]: table_top: extreme aspect ratio (30.0:1 > 20.0:1)
  ```
  `--json` returns the keys `diff, elapsed_ms, lint, ok, parts, text, warnings` (`room_observation.json`).
- `forma lint --json` (`room_lint.json`) returns `{"clean":false,"findings":[2× EXTREME_ASPECT],"contacts":[backrest–seat FlushContact, mug–table_top FlushContact]}`. **The instanced legs do not appear in the contact analysis.**
- `forma inspect room.glb` merges the whole GLB into one mesh `room`: `WT=BAD NM=1`, `vol=1.668`, and the feature dump (planes, bores/bosses) is correct.
- Queries (`probes.forma`, `probes_observation.txt`):
  - `clearance(mug, table_top)`: `INTERSECTING (min_dist=0.0000, aabb_gap=[-0.440,-0.340,0.000])`. Parts that only touch are reported as "INTERSECTING". Lint, by contrast, calls the same pair `FlushContact`.
  - `section(table_top, 0.73)`: `loops=1 area=0.9600 perim=4.0000 ...`.
  - `features(mug)`: planes, `boss r=0.040`, `sym=XYZ`, wall thickness.
- `forma render` also prints the observation text to stdout.

### Timings (20 runs each, `date +%s%N` loop; `hyperfine` not installed; machine quiet) — `$B/scenes/timings.txt`
| Command (room.forma: 5 parts plus 8 instances) | min | median | mean | max |
|---|---|---|---|---|
| `eval --strict` (text only) | 5.1 ms | 5.6 | 8.2 | 27.3 |
| `eval --strict --critique --scene --json` | 5.1 | 5.4 | 6.9 | 10.9 |
| `eval --scene --out glb` | 5.9 | 11.9 | 11.4 | 20.1 |
| `eval --critique --scene --out glb --render png` (512 quad) | 9.5 | 20.3 | 20.1 | 28.1 |
| `render --scene` quad 512 | 8.1 | 16.2 | 17.9 | 28.1 |
| `render --scene --view iso --size 1024` | 13.0 | 20.3 | 21.2 | 32.0 |
| `inspect room.glb` | 3.5 | 3.5 | 3.5 | 3.7 |
| `lint --json` | 5.5 | 5.6 | 5.7 | 8.0 |
| `spec` | 2.2 | 2.3 | 3.3 | 11.8 |

### What the DSL can and cannot express for scene assembly (tested; see `dsl_probes.txt`)
- **Can:**
  - Absolute placement: `at=`, `move`, `align(axis,min|center|max,val)`, `align_z0`.
  - Stacking with `on(base)`, which sets bottom to top and keeps the XY centre.
  - Rotation in degrees: `rot(rx,ry,rz)` on parts and `rot=[...]` per instance.
  - `scale`.
  - Instancing: `inst(proto, at=[...], rot=[...], group=, name=)`, which exports a shared glTF mesh. The GLB exporter also merges identical or scaled meshes automatically; in the test, the legs reuse the `backrest` box mesh with a scale.
  - Hierarchy: `group("a/b")`.
  - PBR-ish materials: `mat(name,color,metallic,roughness,alpha,emissive,transmission,double_sided)`.
  - Units: `units("mm")`, `--unit`.
  - Z-up convention; the GLB is written Y-up with `forma_yup` extras.
- **Cannot:**
  - `on()` cannot be applied to an instance set (`ERR: line 3: pipe into 'on': expected mesh`).
  - There is no relative or constraint placement beyond `on`/`align`, no pivot or origin control, and no parent-relative transforms. Groups are naming and hierarchy only.
  - `keyframe`, `mass` and `camera` are all rejected: `unknown pipeline op ... accepted: add, union, cut, ..., group`.
  - `clearance` does not separate touching from penetrating.

### Renderer look (from viewing `room.png`, `room_iso.png`, and `crates/forma-core/src/render.rs`)
- **Camera:** orthographic only (`struct OrthoCam`). The default is a 2×2 contact sheet of F / R / T / ISO; `--view` selects a single preset (front|back|right|left|top|iso), and `--size` sets the pixel size. The view auto-fits to the bounding box. There are no FOV, position or target controls.
- **Lighting:** headlight-style "studio key + hemisphere fill + rim" attached to the camera (render.rs:689), plus screen-space AO and silhouette edges (`apply_ssao_and_silhouettes`).
- **Shadows:** no cast shadows.
- **Ground:** no automatic ground plane. The floor in my scene is only there because I modelled it as a slab. The background is a flat light grey-blue gradient.
- **Multi-part scenes:** they render as flat-shaded coloured solids with dark outlines and small view labels. They are readable as diagrams but not photographic.

Artifacts: `$B/scenes/{room.forma,room.glb,room.png,room_iso.png,room_observation.{txt,json},room_inspect.{txt,json},room_lint.json,probes.forma,probes_observation.txt,dsl_probes.txt,timings.txt}`.

## 3. Capability gap (grep evidence over `crates/**/*.rs`, plus CLI help and DSL errors)
| Keyword (case-insensitive regex) | Files / lines | Verdict |
|---|---|---|
| keyframe, animat, timeline | 0 / 0 | **No time or animation.** |
| physics, rigid.?body, gravity | 0 / 0 | **No physics.** |
| skeleton, armature, bone | 0 / 0 | **No rigging.** A grep for skin/joints/animations finds only unrelated uses ("zero-thickness skin", "miter joints"). |
| density, mass | 5 / 29 and 6 / 38 | Found only in **forma-print** (filament `density_g_cm3`, DFM "center of mass ... part will tip", purge mass) and in UV texel density. There is no mass or density in the modeling DSL or core. |
| camera | 1 file / 2 lines | Internal `OrthoCam` only. The CLI exposes `--view` presets and `--size`; there is no camera op (`camera()` → unknown op). |
| shadow | 2 / 5 | Variable-shadowing comments only. No shadow rendering. |
| material | 27 / 529 | PBR material parameters exported to glTF. |

The CLI help (`forma --help`) has no flags for time, frames, fps, physics or camera.

## 4. Independent verification stack (venv, Python 3.13)
| Tool | Version | Works? | How to invoke | Timing / notes |
|---|---|---|---|---|
| numpy | 2.5.5 | yes | — | |
| scipy | 1.18.1 | yes | — | |
| trimesh | 5.2.2 | yes | `python -I $B/scripts/smoke_trimesh.py room.glb` | 17 ms. Loads 13 nodes / 5 geometries (dedup). Combined mesh: volume 1.6677, COM, inertia, but `is_watertight False` because glTF splits vertices per face. After `apply_transform` + `merge_vertices`, every node is watertight with the expected volumes. The GLB is Y-up. Output: `$B/smoke_trimesh.txt` |
| matplotlib | 3.11.2 | installed | — | not exercised |
| pillow | 13.0.0 | yes | — | |
| imageio / imageio-ffmpeg | 2.38.2 / 0.8.2 | installed | — | |
| tiktoken | 0.14.0 | yes (installed later, for the e2e run) | — | the o200k_base download works through the proxy |
| **mujoco** | **4.1.0** (pulls in mujoco-studio and -wasm) | **yes, headless** | `python -I $B/scripts/smoke_mujoco.py` | 1000 steps (2 s at dt=0.002) take ~2.7 ms per scenario. Drop: rests at z=0.0999. 20° incline, μ=0.2: slides, speed 3.03 m/s at t=2 s (analytic 3.02). μ=0.6: sticks (moves 3 mm while settling, v≈0). Output: `$B/smoke_mujoco.txt` |
| mujoco offscreen `Renderer` | — | **EGL: yes** (after libEGL appeared, see Surprises), 293 ms for the first 320×240 frame. **OSMesa: no** (`'NoneType' object has no attribute 'glGetError'`, libOSMesa absent). glfw: no display. | `MUJOCO_GL=egl python -I $B/scripts/smoke_mujoco_render.py` | Before 10:10 UTC, EGL failed with `'NoneType' object has no attribute 'eglQueryString'`. Outputs: `$B/smoke_mujoco_render*.txt`, `$B/mujoco_egl.png` |
| **pybullet** | **3.2.7** (no cp313 wheel, so it was **built from sdist**, which took a few minutes) | **yes**, DIRECT mode | `python -I $B/scripts/smoke_pybullet.py` | Drop test, 1000 steps: 2.9 ms; final z=0.1. Output: `$B/smoke_pybullet.txt` |
| **bpy** | **5.3.0** (build hash 02f0899d78e3), official PyPI wheel `bpy-5.3.0-cp313-cp313-manylinux_2_28_x86_64.whl` (407 MB) | **yes, headless** | `python -I -u script.py` (plain `import bpy`) | `import bpy` process: 0.62 s wall. No 3.11 fallback was needed. bpy 5.x requires Python ==3.13.*; python3.11, python3.12 and uv are also present. |
| Blender tarball | — | reachable | `download.blender.org/release/` returns **HTTP 200**, and so do the `mirrors.ocf.berkeley.edu` and `ftp.nluug.nl` mirrors | Not downloaded; bpy was enough. |
| ffmpeg 6.1.1 | — | yes | see section 5 | |

### bpy smoke on the Forma GLB (`$B/scripts/smoke_bpy_render.py`)
- The glTF import of `room.glb` takes 0.02 s and creates 13 mesh objects with the correct names.
- **Cycles CPU** (512², 16 spp, no denoise): **1.12 s** per frame; 1.70 s for the whole process. Output `$B/bpy_out/bpy_cycles.png`: perspective view with soft sun shadows; materials came through.
- **EEVEE**: works, but slowly. It took **88.5 s** for one frame (60.3 s in the later bridge probe), using software GL through Mesa EGL (log: `EGL Error (0x3009): EGL_BAD_MATCH` ×3, then success). Output `$B/bpy_out/bpy_blender_eevee.png`.
- **Workbench** aborted the process at 10:10:25 (`Couldn't open libEGL.so.1 ... Aborted`, rc 134; log `$B/smoke_bpy_render_workbench_abort.txt`). After libEGL appeared, it works (see the bridge probe).
- **Rigid body** (`$B/scripts/smoke_bpy_rigid.py`): a cube dropped from z=1 onto a passive plane. The 60-frame bake took 0.003 s and the process 0.58 s. z: frame 1 = 1.0, frame 12 = 0.111, frame 24 = 0.101, frames 36–60 = 0.100 (at rest).

### Blender bridge round-trip probe (lead's scope change) — `$B/blender_probe/`
Scripts:
- `probe_bridge.py OUTDIR [ENGINES...]`: builds the scene, extracts data, writes keyframes, exports GLBs, bakes, lists devices and renders.
- `probe_bake_check.py N`: rigid-body bake timing with N cubes.

Outputs are in `$B/blender_probe/out/`.

- **(a) Scene build (0.32 s):**
  - floor, table (top plus 4 legs), and a crate.
  - A **20-bone humanoid armature built in code** (root, pelvis, spine, chest, neck, head, and shoulder, upper_arm, forearm, hand, thigh, shin, foot on each of the L and R sides).
  - A skinned `body` mesh: one box per bone with rigid vertex-group weights, an Armature modifier, and the armature as parent.
  - **Rigify enabled headless** (`addon_enable(module="rigify")`). `armature_human_metarig_add()` produced a 159-bone metarig.
  - Rigid bodies: crate active (5 kg, μ 0.6, convex hull); floor, top and legs passive.
- **(b) Extraction (6 ms)** → `extract.json`:
  - Per object: name, type, parent, world loc/rot/scale. For meshes: evaluated (depsgraph) vertex and triangle counts and the world bounding box. For example, the body's evaluated bbox is [-0.8,-1.364,-0.027]..[0.8,-1.14,1.75].
  - Armature: 20 bones with parent, `head_local`/`tail_local` and the 4×4 rest `matrix_local`.
  - Scene: fps 24, fps_base 1.0, METRIC, scale_length 1.0, METERS, gravity (0,0,-9.81).
  - Rigid-body world: enabled, 10 substeps per frame, 10 solver iterations, plus per-body type, mass, friction, restitution and shape.
- **(c) GLB export:**
  - `bridge_scene.glb`, 98 KB, 0.21 s: 2 skins (my rig with 20 joints, plus the Rigify metarig) and 1 animation `humanoidAction` with 61 channels.
  - `bridge_static.glb`, 10.8 KB: the static props only.
  - Export logs `ERROR Draco is not available ... libbf_intern_draco_bridge.so` and the same for MeshOptimizer. These are harmless unless you need compression.
  - **Forma `load()` results:**
    - `load("bridge_static.glb")` under `--strict` → exit 3: `invariant violation on 'm': overlapping/self-intersecting multi-shell mesh (7 components overlap; use union=true or separate instances)`. The suggested `union=true` is **not** an accepted kwarg (`valid: path, file, yup, rot, rotate, at, center, z0`).
    - The same load under `--no-strict` succeeds: `V=56 F=84 WT=ok vol=3.713 bbox=[-3,-3,-0.1]..[3,3,1.4]`. Y-up is converted to Z-up correctly, and `forma inspect` reads it too.
    - `load()` collapses all nodes into **one part**, so object identity is lost.
    - `bridge_scene.glb` loads only with `--no-strict` (NM=46, because my overlapping per-bone boxes are not manifold). Skinning and animation are ignored. **The skinned body ends up 1.2 m off** (y≈-2.4 instead of -1.2). The cause: the Blender exporter writes the skinned mesh already in armature space under the translated armature node, and a static loader that applies node transforms counts that offset twice. trimesh shows the same double offset. Glue code will have to bake skinned meshes to world space (for example via the depsgraph) before handing them to Forma.
- **(d) Keyframes:**
  - Wrote `rotation_euler` keys on pose bones `upper_arm.L` (frames 1/24/48) and `thigh.R` (frames 1/24), and object `location` keys on the rig (frames 1/48). Took 2 ms.
  - Reading them back requires Blender 5's **layered-action API** (`action.layers[].strips[].channelbag(slot).fcurves`); `action.fcurves` was empty. The read-back values match exactly: −1.2217 rad = −70°, 0.5236 rad = 30°.
  - Evaluated at frame 24: rig x = 0.484 (linear interpolation would give 0.489; Bézier easing is expected). The thigh bend is visible in the renders.
  - Caveat: the arm key was about the bone's own Y axis, so it is a twist and not visible.
- **(e) Timings:**

  | Step | Time |
  |---|---|
  | Process start plus `import bpy` | **0.62 s** |
  | Scene build | **0.32 s** |
  | Extraction | 0.006 s |
  | GLB export | 0.21 s |
  | **100-frame Bullet bake**: crate falls from z=1.2 and rests at z=0.200 by frame 20 | **0.007 s** |
  | 100-frame bake, 1 cube | 0.009 s |
  | 100-frame bake, 100 cubes | **0.45 s** |
  | **Cycles CPU frame** (512², 16 spp) | **2.24 s** (3.2 s whole process) |
  | **Workbench frame** | **0.51 s** (1.37 s whole process) |
  | **EEVEE frame** | **60.3 s** (61.2 s whole process) |
  | Whole probe without rendering | 1.13 s wall |

  `point_cache.is_baked=True` was confirmed after each bake.
- **(f) Devices:**
  - `addons['cycles'].preferences.get_devices()` → `None`.
  - `get_devices_for_type('CPU')` → `[("Intel Xeon Processor @ 2.30GHz","CPU",use=False)]`.
  - CUDA, OPTIX, HIP, ONEAPI and METAL all return `[]`; `compute_device_type='NONE'`.
  - Logs show `CUEW initialization failed`, `HIPEW initialization failed`, and `Unable to initialize a Vulkan 1.1 instance`.
  - **No GPU path.** Cycles CPU, Workbench and EEVEE work without a GPU, but only through Mesa software EGL; EEVEE is about 60 s per 512² frame.
- Renders: `frame24_cycles.png`, `frame24_blender_workbench.png`, `frame24_blender_eevee.png`, and the side-by-side `montage_engines.png`. Forma's own render of the loaded GLB is `forma_load_bridge_scene.glb.png`.

## 5. ffmpeg (6.1.1-3ubuntu5)
- Encoders available: libx264, libx264rgb, mpeg4, libxvid, libvpx (VP8), libvpx-vp9, gif, apng. **libopenh264 is absent.**
- I generated 48 PNG frames at 320×240 with ImageMagick `convert` (`$B/ffmpeg_test/frames/`). These commands all worked; ffprobe confirms 48 frames and 2.000 s for each output:
  - `ffmpeg -y -framerate 24 -i frames/f_%02d.png -c:v libx264 -pix_fmt yuv420p -crf 20 test.mp4` → 7.8 KB
  - `ffmpeg -y -framerate 24 -i frames/f_%02d.png -vf "split[a][b];[a]palettegen[p];[b][p]paletteuse" test.gif` → 18.9 KB
  - `ffmpeg -y -framerate 24 -i frames/f_%02d.png -c:v libvpx-vp9 -b:v 0 -crf 32 test.webm` → 2.8 KB

## 6. Existing bench / test harness
- **`bench/verify.py`** compares a candidate mesh against a reference using trimesh and scipy:
  - It loads GLB/OBJ/STL via `trimesh.load`, flattening Scenes. It detects Forma's Y-up GLB through `asset.extras.forma_yup` and rotates back.
  - It computes watertight, non-manifold edges, degenerate faces, Euler number, components, volume, bbox error, Chamfer (4096 samples), Hausdorff-99/max, a winding-number voxel IoU (res 20) and normal consistency.
  - The optional Blender import check shells out to `$BLENDER_BIN --background --factory-startup --python-expr ...` (default `blender` on PATH, else a macOS path). Here there is no `blender` executable, only the bpy module, so that check needs a small adapter (for example `python -c` with `import bpy`) or a tarball install.
- **`bench/README.md`** requires trimesh, scipy, numpy, tiktoken and matplotlib, plus the release binaries. The `OPENROUTER_API_KEY` LLM harnesses were not run.
- **`tests/e2e/helpers.py` / `run_e2e.py`** are an opaque-box runner for forma-print:
  - Binaries come from `FORMA_BIN`/`FORMA_MCP_BIN`/`FORMA_PRINT_BIN`, else `target/release`, else `target/debug`. If forma-print is missing, the harness runs `cargo build --release -p forma-print` itself.
  - Commands are invoked via `subprocess.run`.
  - `.forma` fixtures are verified with `forma eval --strict --json` on stdin; the check requires `ok` and every part watertight with `non_manifold_edges == 0`.
  - Hand-written PNG, 3MF, STEP and STL parsers are included. Some tests run `cargo test --release` and `cargo build --release`.
  - Flags: `--tier`, `--dry-run`, `--filter`, `--json`.
- **Results:**
  - Run 1 (no tiktoken): 211/222 passed in 53.1 s.
  - **Run 2 (venv plus tiktoken): 213 passed / 9 failed of 222, 111.7 s.**
  - The remaining failures are stale baselines, not environment problems:
    - binary size `forma size changed: 3448616 != 1818160` (BASELINE_SIZES in helpers.py)
    - `wasm/forma.wasm size=1286891` against an 800 KB budget
    - `Core forma-mcp tools/list exceeded 800 o200k tokens: 1006`
    - the `bench_efficiency.py` tests that depend on those
  - Run 1 additionally hit the flaky `cli_exit_codes` EPIPE inside `cargo test --release`.

## Surprises
1. **System libraries changed mid-session by someone else:** `dpkg.log` shows `2026-12-05 10:10:31 install libegl1` and `libegl-mesa0`. I did not run apt. Before that point, MuJoCo EGL and Blender Workbench failed (Workbench aborted the process). After it, both work. A fresh machine without these packages will reproduce the failures; the fix is `apt-get install libegl1 libegl-mesa0`. OSMesa is still absent, and the apt package lists are empty, so `apt-get update` would be needed first.
2. The `cli_exit_codes` release test is flaky (stdin EPIPE race).
3. `clearance()` calls flush-touching parts "INTERSECTING", while lint calls them FlushContact. Instances are excluded from lint contacts.
4. Forma `load()` merges a multi-object GLB into one part, rejects it under `--strict` when shells overlap, suggests a non-existent `union=true` kwarg, and double-applies the armature offset on skinned meshes.
5. The e2e "zero-bloat" baselines in `tests/e2e/helpers.py` are stale relative to the current binaries.
6. pybullet has no Python 3.13 wheel, so it compiles from source (several minutes of C++), which overlapped with the first cargo build.

## Artifact index
- Scenes and Forma outputs: `$B/scenes/` (paths listed in section 2).
- Smoke scripts: `$B/scripts/{smoke_trimesh.py, smoke_mujoco.py, smoke_mujoco_render.py, smoke_pybullet.py, smoke_bpy_render.py, smoke_bpy_rigid.py}`.
- Smoke outputs: `$B/smoke_*.txt`, `$B/bpy_out/*.png`, `$B/mujoco_egl.png`.
- Blender bridge: `$B/blender_probe/{probe_bridge.py, probe_bake_check.py}`, and `$B/blender_probe/out/` (extract.json, the GLBs, the PNGs, `probe_result_*.json`, logs, `forma_load.txt`).
- ffmpeg: `$B/ffmpeg_test/`.
- e2e logs: `$B/e2e.log`, `$B/e2e_run2.log`.
