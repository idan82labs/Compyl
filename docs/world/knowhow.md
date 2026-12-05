# Know-how as code (Track F2)

Expert Blender knowledge encoded as deterministic checks, safe fixes and intent-level
presets, so an agent states intent ("medium shot, soft light") instead of Blender settings.
Code: `blender/forma_bridge/{preflight,fixes,presets,devices,camera,lighting,render,exposure,shotcheck}.py`.
Tests: `blender/tests_knowhow/` (run `$VENV/bin/python -I blender/tests_knowhow/run_tests.py`).

## Commands

| Command | Args | Returns |
|---|---|---|
| `preflight.run` | `{preset: proof\|preview\|final\|final_cycles\|final_eevee, frames?, checks?, subject?, motion_blur?, expected_fps?}` | `{issues:[{id, severity, subject, msg<=80, fix_id?, safe, value?, limit?, fix_args?}], score, n_safe_fixes}` |
| `preflight.fix` | `{fix_ids: [..] \| "all_safe"}` (other args as `preflight.run`; last run's args are reused) | `{push_id, applied:[{fix_id, changes:[{what, old, new}]}], failed, still_open, warnings}` |
| `preflight.revert` | `{push_id}` | `{push_id, kind, reverted_ops, warnings}`; reverts any know-how push (fixes, presets, camera, lighting, exposure, device choice) |
| `preflight.pushes` | `{}` | ledger listing |
| `render.devices` | `{prefer?, gpu_index?, allow_cpu_mix?, probe?}` | found/chosen devices, probe render, `device_used`, `push_id` |
| `render.preset` | `{name}` | `{push_id, changed:[{what, old, new}], skipped:[paths absent on this version]}` |
| `camera.push` | `{shot:{subject, size: wide\|full\|medium\|close\|ecu, angle: eye\|low\|high\|deg, lens_mm?, side?}, frames?, orbit?}` | `{push_id, camera, lens_mm, distance_m, tracking, framing:{size_class, span_frac, coverage, in_frame_min, occluded, issues}, orbit_tried}` |
| `lighting.apply` | `{rig: three_point\|studio_soft\|overcast\|keep, subject, intensity: "auto"\|k, user_lights: keep\|hide}` | `{push_id, lights, world, hidden_user_lights}` |
| `shot.check` | `{camera?, subject, frames?, size?}` | `{summary, issues, worst_frames}` |
| `render.proof` | `{frames: auto\|spec, out, subject?, width<=640, samples?, apply_exposure?, seed?}` | `{images, contact_sheet, metrics:{subject_key, exposure_ev_suggest, clipped_pct, black_frames, subject_coverage, subject_occluded}, device_used, exposure_applied}` |
| `render.final` | `{frames, preset: final_cycles\|final_eevee, out, container: png_seq\|exr_seq\|mp4, budget_s?}` | job status (resumable: existing frames are skipped) |
| `job.status` | `{job_id \| out}` | `{state, frames_done, per_frame_s, eta_s, device_used, errors, outputs}` |

All changes are recorded old -> new in the scene property `forma_knowhow_pushes` (a closed
op vocabulary: `set`, `restore`, `created`, `prefs`, `prefs_device`, `rb_baked`), so they
survive save/reload and revert exactly. No command runs caller-supplied code or operators.

## Preflight catalogue

Severity: `error` = the render will be wrong or fail; `warn` = likely wrong or wasteful;
`info` = worth knowing. Fix: **safe** = applied by `all_safe`; **consent** = applied only
when the caller names the fix id; **command** = the issue names a command
(`camera.push` / `lighting.apply`, with `fix_args` where known); **report** = no automatic fix.

| ID | Catches | Detection (scene data unless marked proof) | Fix | Kind |
|---|---|---|---|---|
| DEV_CPU_SILENT | GPU present but Cycles renders on CPU (factory startup has no device prefs) | engine Cycles, discovery finds a GPU, and the effective device is CPU | §9.1 device selection | safe |
| DENOISE_CPU | OIDN denoising on CPU although a GPU exists | `use_denoising and not denoising_use_gpu` and a GPU is found | `denoising_use_gpu=True` | safe |
| DENOISE_OFF | No denoiser below 1024 spp | Cycles, `not use_denoising`, `samples < 1024` (warn for final, info otherwise) | OIDN on | safe |
| SAMPLES_ABSURD | 4096+ spp without adaptive sampling, or 1 spp | `samples > 1024 and not adaptive`, or `samples <= 1` outside proof | preset samples + adaptive threshold | safe |
| NO_CAMERA | No active camera | `scene.camera is None` | pick CAM*/Camera object; if none exists the issue names `camera.push` | safe / command |
| CAM_NOT_FRAMING | Subject outside or barely in frame | projected subject (head anchor for characters) centre outside [0,1]^2, or hull coverage < 5 % / > 95 % | `camera.push` | command |
| CAM_OCCLUDED | Subject hidden behind geometry | ray casts camera -> 24 subject points, > 50 % blocked by non-subject geometry | `camera.push` (orbit search) | command |
| CLIP_PLANES | Near clip cuts the subject / far clip cuts the set | `clip_start > 0.5 x nearest subject depth`, or `clip_end <` farthest in-view bounding-box point | start `min(0.1, 0.01 d)`, end `max(100, 2 x extent)` | safe |
| COLOR_VIEW_STANDARD | Standard/Filmic/Raw view transform (blown highlights) | `view_transform != AgX` (info only with transparent film) | AgX, look None | consent |
| FILM_TRANSPARENT | Alpha lost (JPEG, RGB PNG, movie) | `film_transparent` and format/colour mode without alpha | RGBA, or turn transparency off | consent |
| OUTPUT_FORMAT | Movie straight from render for > 50 frames (no resume) | `file_format == FFMPEG` and range > 50 | PNG sequence (encode at the end) | safe |
| FRAME_RANGE | Range misses the animation, starts at 0, or time remap on | union of action/NLA ranges vs scene range; `frame_map_old != frame_map_new` | range = union, map 100:100 | consent |
| FPS_MISMATCH | Engine motion fps != scene fps | `expected_fps` argument vs `fps/fps_base` | resample engine-side | report |
| MOTION_BLUR_DEFAULT | Motion blur on/off against the shot | proof/preview want off; final wants the `motion_blur` arg | set per preset | safe |
| DOF_UNFOCUSED | DoF focused away from the subject | DoF on and (no focus object and `|focus - d| > 0.2 d`, or thin-lens CoC of the subject > 2 px) | focus object = subject (head bone via `focus_subtarget`) | safe |
| PERSISTENT_DATA | Animation render rebuilds BVH each frame | final, Cycles, > 1 frame, `not use_persistent_data` | on | safe |
| SIMPLIFY_LEFT_ON | Simplify left on for a final | final and `use_simplify` | off | safe |
| RES_PERCENT | 50 % left from preview | final and `resolution_percentage != 100` | 100 | safe |
| MISSING_FILES | Missing images/libraries (pink/black) | used images whose file does not exist; libraries likewise | search the .blend's folder (depth 3) by file name | consent |
| ABS_PATHS | Absolute paths break relocation | used images/libraries not starting with `//` | make relative (file must be saved) | safe |
| SCALE_0_01 | FBX cm import scale | armature or skinned mesh scale != 1, or `scale_length != 1` | report (apply-scale on a copy is the bridge's call) | report |
| UNITS_SCALED_PHYSICS | Rigid bodies with scaled units | rigid-body world and `scale_length != 1` | report | report |
| ROT_MODE_MISMATCH | Keys in quaternion on Euler bones (no effect), or vice versa | keyed rotation channel vs `pose_bone.rotation_mode` | set the bone's mode to the keyed channel | safe |
| REST_POSITION_ON | Armature in Rest Position | `armature.pose_position == 'REST'` | `POSE` | safe |
| IK_FIGHTS_KEYS | Constraints override keyed rotations | keyed bone with an enabled rotation-affecting constraint, or inside an IK chain | report (bridge push policies) | report |
| NLA_ACTIVE_OVERRIDES | Active action overrides NLA, NLA off or muted | strips exist and (`use_nla` False, or an active action, or all tracks muted) | report (`motion.push mode=solo`) | report |
| RB_CACHE_NOT_BAKED | Rigid-body sim re-simulates per render process | enabled world with objects and `not point_cache.is_baked` | bake (revert frees it) | consent |
| RB_CACHE_BAKED_CONFLICT | Baked sim and keyed transforms both drive objects | baked cache and keyed active bodies | report | report |
| MODIFIER_ORDER | Subdivision before Armature | SUBSURF/MULTIRES index < ARMATURE index | report (never reorder a user stack) | report |
| SUBDIV_RENDER_HIGH | Render subdivision 3+ on large meshes | `render_levels >= 3` and > 10k base verts | report | report |
| SCRIPTED_DRIVERS | Python drivers stay static headless | SCRIPTED driver that is not a simple expression, autoexec off | report (never enable autoexec) | report |
| ADDON_DEPENDENCY | Rigify rig UI without the add-on | armature `rig_id` and Rigify not enabled | report (`--addons rigify`) | report |
| EEVEE_GLASS_BLACK | EEVEE glass renders black | EEVEE, material transmission > 0, raytraced refraction off | refraction on | consent |
| HEADLESS_EEVEE_SOFTWARE | EEVEE on software GL / headless Windows (≈ 60 s/frame here) | engine EEVEE and GPU renderer is llvmpipe/softpipe/…, or Windows background | Cycles (safe for proof/preview, consent for finals) | safe / consent |
| NO_LIGHT_SOURCES | Nothing emits light -> black frame | no visible light with energy, no emissive material, world strength ~ 0 | `lighting.apply studio_soft` | command |
| EXPOSURE (proof) | Subject too dark/bright | proof: subject log-average luminance x 2^exposure outside [0.09, 0.36] | `exposure = clamp(log2(0.18/L), ±4)`; deferred when other fixes change the shot | safe |
| EXPOSURE_OUT_OF_RANGE (proof) | Lights wildly off (> 4 EV) | needed exposure beyond ±4 EV | `lighting.apply studio_soft, user_lights: hide` | command |
| BLACK_FRAME (proof) | All-black proof | linear mean < 1e-4, or display mean < 0.03 / p99 < 0.08 that +4 EV cannot recover | `lighting.apply studio_soft` | command |
| CLIPPED_HIGHLIGHTS (proof) | > 1 % of pixels at display white | proof PNG at current exposure, any channel >= 0.99 | AgX (COLOR_VIEW_STANDARD) | consent |

Not implemented (no data for them in a headless worker): **GPU_SHARED_WITH_VIEWPORT**
(needs the interactive add-on's viewport heartbeat) and **FILE_OPEN_ELSEWHERE** (belongs to
`save.py`'s lock/heartbeat file). **UNITS / FPS** fixes are engine-side by design.

## Shot checks (`shot.check`, R5 §3.2)

Per checked frame (≤ 48 sampled): in-frame fraction of subject points, hull coverage,
composition anchor (head for characters) in frame, size class, headroom, lead room,
occlusion fraction (ray casts), camera inside closed geometry (back-face hits in ≥ 4 of 6
directions), near/far clip vs subject depth, thin-lens CoC of the subject when DoF is on
(fail > 2 px), screen speed (warn > 5 % width/frame with blur off), blur length (> 3 %),
horizon roll (> 1°). Thresholds are R5's [E] encodings. Not done: cut continuity (#12),
camera smoothness (#13), physics (#14) and grounding (#15) — other tracks own those.

## Auto-framing conventions (`camera.push`)

The span from the top of the head down to a body level must fill a share of the frame
height: **wide** whole body 50 %, **full** whole body 85 %, **medium** head to hips(+5 % H)
85 %, **close** head to chest (shoulders +12 % H) 85 %, **ecu** head to chin 85 %. Body
levels come from bones named like hips/pelvis/spine, upper_arm/shoulder, head; otherwise
proportions 0.48 / 0.18 / 0.12 of H from the top. Headroom 7 % (wide 20 %, ecu 3 %).
Lens 35 / 50 / 50 / 85 / 100 mm. Angles: eye 0°, low −18° (never below 8 % H above the
floor), high +25°. `side` names the side of the subject the camera sees (`left` = subject's
own left; facing = object −Y). A subject whose centroid moves more than 15 % of H gets a
tracking camera with location keys every frame (constant orientation, smoothed path) and
lead room (anchor at x = 0.42 moving right / 0.58 moving left). Occlusion > 10 % triggers an
orbit search (±15° steps up to ±90°); the clearest view wins. A new `FORMA_cam` is always
created; user cameras are never modified; a repeated `camera.push` replaces the previous
`FORMA_cam` push.

## Lighting rigs

Relative to subject height H and the camera azimuth; aim at 0.6 H. Energies make a 0.5-albedo
surface facing the light render ≈ 0.18 scene-linear (calibrated here: a white Lambert surface
renders P/(π² d²) under an area light of P watts at d metres, S/π under a sun of strength S).
three_point: key 45°/35°/2H/0.5H (1.0), fill −50°/15°/2.5H/H (0.4), rim 160°/45°/2H/0.5H (0.75),
grey world 0.03. studio_soft: two 2H areas at ±60°, top area, light-grey world. overcast: sun
55° elevation, 15° angle, strength ≈ 1.1, sky world. A shadow-catcher floor is added when
film is transparent. New lights live in `FORMA_lights`; user lights are only hidden on
request (`user_lights: hide`), never deleted.

## Render presets (R7 §9.2)

| | proof | preview | final_cycles | final_eevee |
|---|---|---|---|---|
| engine | EEVEE with a real GPU, else Cycles | same rule | Cycles | `BLENDER_EEVEE` (5.0+) / `_NEXT` (4.2–4.5) |
| resolution % | ≤ 640 px wide, ≤ 33 % | 50 | 100 | 100 |
| samples | Cycles 16, adaptive 0.1, OIDN / EEVEE 8 | 64, 0.05 / 32 | 256, adaptive 0.02, min 0 | 64 |
| denoise | OIDN fast | OIDN | OIDN accurate, high quality, albedo+normal, GPU when a GPU exists | — |
| other | simplify subdiv 1, particles 0.2, textures 512 / 25 %, blur off | simplify 2, 1024 / 50 % | light tree, animated seed, persistent data, simplify off, no path guiding on GPU | ray tracing (screen), fast GI, simplify off |
| colour / output | AgX look None / PNG 8 | AgX / PNG | AgX / multilayer EXR half DWAA | AgX / EXR half DWAA |

`render.proof` applies proof settings temporarily (the scene is restored exactly) and keeps
the user's view transform so proofs predict the final look.

## Device selection

OPTIX → CUDA → HIP → ONEAPI → METAL → CPU; exactly the chosen devices enabled; `cycles.device`
and GPU denoising set per scene; preferences never saved. A GPU choice is confirmed by a
64×64 1-sample Cycles render in a throw-away scene that must write an image; its log is
scanned for device errors and `has_active_device()` is checked. Honest limit: Cycles can
still fall back silently in ways neither signal shows; `device_used` reports what the
settings say will be used. None of the GPU paths has run on real hardware (tests use a
mocked device list).
