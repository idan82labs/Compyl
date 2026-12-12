# Materials and textures (track `materials`, PLAN §11.2)

Status: film/2 contract, textured core, HDRI world, `materials.bake`, Principled v2 (metal,
dielectric specular, multiscatter energy compensation) on CPU and WGSL. Coat, sheen,
transmission, subsurface, thin wall and displacement are **not** modelled; they are reported,
never silently dropped. Every number below was measured on the shared 4-core box with the
load average next to it; timings are indicative only.

## 1. Contract film/2 (`crates/forma-world/src/film.rs`)

Additive (`// CONTRACT CHANGE (materials)`): a v1 producer leaves every new field at its
default and gets exactly the v1 picture (the constant-material goldens are bit-identical on
CPU, `tests/tex_regress.rs`).

| Field | Meaning |
|---|---|
| `FrameMesh::surface: Option<Arc<MeshSurface>>` | per-corner UV sets (≥ 1), MikkTSpace tangents + bitangent sign, optional vertex colours |
| `FrameScene::images: Vec<Image>` | `{id, width, height, channels, color_space: Srgb/Linear/NonColor, alpha_premultiplied, data: Arc<U8/F32>, content_hash}` |
| `SurfaceMaterial::inputs: Option<Arc<MaterialInputs>>` | per input a constant or a `TexRef` (image, UV set, Mapping offset/scale/Z rotation, channel, extension, interpolation, affine `mul/add`); OpenPBR 1.1 names; `source: PassThrough / Baked{key, resolution}` |
| `SurfaceMaterial::how` | `Exact` only when the graph was imported without any code; else `Estimated{reason}` with `;`-separated machine codes |
| `FrameScene::environment: Option<Environment>` | equirectangular HDRI: image, strength (RGB), rotation (Blender Mapping Euler XYZ), interpolation |
| `FrameScene::render_hints: Option<RenderHints>` | the source's Cycles settings (pixel filter, per-type bounces, clamps, filter glossy, light tree) |

Tangents are Blender's own: the bridge exports `calc_tangents()` per corner (MikkTSpace as
Blender runs it) in object space; `film_build` transforms them with the object's affine
(mirrored scales flip the sign). `tests/materials_pull.rs` checks every corner of the
fixture against Blender's world-space values: max |Δtangent| ≤ 1e-4, |Δuv| ≤ 1e-6.

### Principled v2 → film/2 (OpenPBR 1.1) mapping

| Principled BSDF socket | film/2 input | Renderer |
|---|---|---|
| Base Color | `base_color` | exact (texture or constant) |
| Metallic | `base_metalness` | exact |
| Roughness | `specular_roughness` (α = r²) | exact |
| IOR | `specular_ior` | exact (constant) |
| Specular IOR Level | `specular_weight` = 2 × level | exact (constant); textured → `TEXTURED_CONSTANT_INPUT:SPECULAR_IOR_LEVEL` |
| Specular Tint | `specular_color` (dielectric tint, metal F82 tint) | exact (constant); textured → code |
| Alpha | `opacity` | exact: cut-out / stochastic transparency in camera and shadow rays |
| Normal (Normal Map node, tangent space) | `normal {tex, strength}` | exact |
| Emission Color × Strength | `emission` | exact |
| Coat Weight / Roughness / IOR / Tint | `coat_*` | carried, **not rendered** → `UNMODELLED:COAT` when weight > 0 |
| Sheen Weight / Roughness / Tint | `fuzz_*` | carried, **not rendered** → `UNMODELLED:SHEEN` when weight > 0 |
| Thin Wall | `thin_walled` | carried, not rendered |
| Subsurface, Transmission, Anisotropic, Thin Film, Diffuse Roughness | — | `UNMODELLED:<NAME>` when non-default |

Graph shapes imported exactly (pass-through, no baking): Image Texture (Flat projection,
Linear/Closest; Cubic → `TEX_INTERPOLATION_CUBIC`) optionally through Mapping (Point, Z
rotation), UV Map / Texture Coordinate UV, Separate Color (RGB), Normal Map (tangent), Math /
Mix nodes that reduce to `value·mul + add`. Anything else is a machine code naming the node.

## 2. Renderer (`crates/forma-render`)

* **Buffers**: one flat `u32` texture buffer (binding 6: material records, image headers,
  mip chains, Principled v2 tables, HDRI CDFs) and one per-triangle record buffer (binding
  7: corner UVs + octahedral tangents), shared by CPU (Rust) and GPU (WGSL); sampling is in
  software on both, so CPU/GPU agreement holds texel for texel.
* **Images**: cache by content hash (process-wide); 8-bit texels as RGBA8 words, float as
  4 × f32. Mips: sRGB decoded before filtering and re-encoded, normal maps renormalised,
  box 2×2. Roughness is **not** adjusted from normal variance (no Toksvig/LEAN), so normal
  maps are always read at level 0 (a mip of normals averages the bumps away: measured 11–15 %
  too bright on the strongest CC0 normal maps).
* **Level 0 = Cycles' lookup** (no texture cache: `frac(x − 0.5)`, wrap per extension,
  bilinear on stored values, sRGB decoded after interpolation), max |Δ| 2.4e-7 against a
  reference bilinear (`tex_sample`).
* **LOD: ray cones** (Akenine-Möller et al. 2021): camera spread angle from the pixel
  footprint, widened by roughness at glossy bounces; the UV-space footprint per triangle
  gives the level, trilinear between levels. Chosen over ray differentials because the cone
  is one float per path on both kernels. **Used by the Proof and Preview tiers only** (bias
  −1); the **Final tier reads level 0**, as Cycles does (no texture cache: the pixel filter
  averages), because at converged sample counts any prefilter is a bias against Cycles —
  CC0 corpus mean FLIP 0.0305 with ray-cone colour mips vs 0.0246 at level 0
  (`RenderSettings::texture_lod_bias`).
* **Normal mapping** with the per-corner tangent frame, Blender's Normal Map node formula,
  strength, and Cycles' shading of it: the diffuse closure uses the mapped normal as it is,
  the specular closures `ensure_valid_specular_reflection` of it, and every closure is
  weighted by `bump_shadowing_term` against the smooth normal (rejection + GGX softening of
  the diffuse, bump map correction on; `BUMP_MAP_CORRECTION_OFF` when a material turns it
  off). Found by the corpus: a strongly normal-mapped ball was 29 % too bright without it;
  **alpha**: opacity < 1 − 2⁻¹⁶ is stochastic (camera, bounce and shadow rays).
* **HDRI**: 2-D CDF importance sampling (marginal rows × conditional columns, sin θ
  weighted) with MIS against BSDF sampling; rotation = Blender Mapping Euler XYZ; strength
  RGB. Portable `atan2`/`acos` (same minimax polynomial in Rust and WGSL) keep CPU/GPU
  identical. Sun extraction not implemented.
* **Principled v2** (`shading/principled.rs`, `shaders/tex.wgsl::lobes_v2`), following Cycles
  4.x source: metal = F82-tint Fresnel; dielectric specular = generalized Schlick on the real
  dielectric Fresnel with IOR level (`F0 ·= 2·level`, η from F0) and tint; multiscatter GGX
  energy compensation `1 + Fms(1/E − 1)`; albedo layering of the specular over the diffuse
  `(1 − max(E·mult) · max(albedo))`. Albedo tables E(r, √μ) 32², E_avg(r) 32 and the
  dielectric fraction s(r, √μ, √((η−1)/(η+1))) 16³ are computed by our own stratified VNDF
  quadrature at start-up (not copied from Cycles). GGX sampling and G2 are unchanged.

## 3. `materials.bake` (fixed bridge commands)

`materials.classify` / `materials.bake` (`blender/forma_bridge/materials.py`, schema-checked
arguments `materials`, `resolution`, `max_resolution`, `samples`, `margin`, `unwrap`,
`force`; no agent code runs in Blender). Classes: **pass-through** (imports exactly),
**bakeable** (procedural nodes feeding Principled inputs: baked per input — colours and
floats through an Emission shader, normals with a tangent-space NORMAL bake; multi-material
objects are baked on an isolated temporary copy), **not bakeable** with codes
`VIEW_DEPENDENT:<input>:<nodes>` (Fresnel, Layer Weight, Light Path, AO, Bevel, …),
`SURFACE_NODE:<type>` (not one Principled BSDF, e.g. Mix Shader), `NOT_BAKEABLE:DISPLACEMENT`,
`NOT_BAKEABLE:VOLUME`. Resolution = next_pow2(on-screen pixels / √(UV fill)), clamped to
[64, max_resolution], reported per material. Cache key = sha256 of node graph + images +
mesh UVs; the bake is stored **in the .blend** (packed float images with fake user + a
`forma_bake` material record; revertable push) and in the job (`bake/<key>/`). Meshes without
UVs get Blender's Smart UV Project (`forma_bake_uv`, revertable): chosen over a `forma-core`
unwrapper because it is Blender's own, already in the bridge, and measured adequate (UV fill
0.46 on the icosphere fixture; bake matches Cycles visually, sheet below). The pull imports
bakes as `MaterialSource::Baked`, provenance `Estimated` with `BAKED:<input>@<res>`; a stale
bake (graph changed) gives `BAKE_STALE`. Findings: `MATERIAL_BAKED` (pass),
`MATERIAL_NOT_BAKEABLE` and `MATERIAL_UV_GENERATED` (warn).

Measured (`tests/materials_bake.rs`, fixture `bake_scene.blend`): 2 materials (wood: base
colour + roughness; bumpy: base colour + normal, UVs generated) baked at 128² for a 67 px
object in 3.5–8.4 s (load 4.4–10.6); cached re-bake 4–15 ms; the bake survives save + reopen
in another job directory.

## 4. Verification

### 4.1 D0 — the bias floor (one-feature scenes vs Cycles 1024 spp)

`bench/world/materials/minimal_scenes.py` + `run_bias.sh`: ten scenes from Blender's factory
settings, each with one feature, 200×150, Cycles defaults, both at 1024 spp. Cells: mean
luminance ratio ours / Cycles (no exposure matching) / FLIP with the reference's display
gain. Floor = Cycles against itself at seed 2.

| scene | floor | engine before | + Cycles hints | + Principled v2 (now) |
|---|---|---|---|---|
| plane_area | 1.0000 / .0029 | 1.0011 / .0238 | 0.9997 / .0229 | 1.0012 / .0061 |
| plane_sun | 1.0000 / .0022 | 0.9870 / .0227 | 0.9864 / .0214 | 1.0016 / .0055 |
| plane_point | 1.0000 / .0027 | 0.9988 / .0200 | 0.9983 / .0195 | 1.0012 / .0052 |
| plane_point_soft | 1.0000 / .0026 | 1.0007 / .0204 | 1.0001 / .0199 | 1.0031 / .0075 |
| plane_spot | 1.0000 / .0076 | 0.9961 / .0204 | 0.9941 / .0188 | 1.0021 / .0114 |
| world_only | 1.0000 / .0021 | 0.9964 / .0134 | 0.9957 / .0125 | 1.0011 / .0050 |
| glossy_sphere | 0.9997 / .0040 | 1.0063 / .0315 | 0.9881 / .0238 | 1.0002 / .0061 |
| metal_rough | 1.0000 / .0041 | 0.9426 / .0867 | 0.9430 / .0860 | 1.0005 / .0068 |
| corner | 0.9999 / .0093 | 1.0203 / .0252 | 0.9937 / .0164 | 0.9983 / .0122 |
| area_tinted | 1.0000 / .0030 | 1.0011 / .0242 | 0.9997 / .0233 | 1.0012 / .0061 |

Causes found, in order: (1) the engine's own integrator conventions against Cycles'
defaults — pixel filter (box 1 px vs Blackman-Harris 1.5 px), per-type bounce limits
(12/4/4), indirect clamp 10, Filter Glossy 1: now read from the scene (`RenderHints`) and
followed (corner 1.020 → 0.994, glossy sphere FLIP .0315 → .0238); Cycles rendered with the
engine's old conventions ("enginelike") lands on the old engine numbers, which isolates
them. (2) What was left (FLIP ≈ 0.02 on *every* scene, metal 5.7 % dark) was the BSDF: the
engine's Mix(Diffuse, GGX) is not Cycles' Principled v2 (no multiscatter, no F82, no albedo
layering, Fresnel at the view angle): Cycles with the engine's model gives the same 0.02.
With Principled v2 every scene is within **0.31 %** in luminance (target ≤ 0.5 %) and FLIP
0.005–0.012, 1.3–2.8× the Cycles-vs-Cycles floor: the rest is noise — at equal spp the
engine is noisier than Cycles (independent random numbers vs Cycles' Sobol-Burley
blue-noise sequence), not bias. Light units and normalisation, Russian roulette, two-sided
shading, light visibility and colour management showed no separate cause: with the two
fixes above every scene agrees within the numbers in the last column.

### 4.2 Furnace tests (`crates/forma-render/tests/tex_principled.rs`)

White furnace (constant world 1, 24×24, 256 spp, 64 bounces, centre 12×12), reflected
radiance of a white sphere; energy conservation target ≤ 1 %.

| lobe | roughness | v1 (old model) | Principled v2 |
|---|---|---|---|
| metal (base 1) | 0.1 / 0.3 / 0.5 / 0.7 / 1.0 | 1.0012 / 0.9899 / 0.9061 / 0.6936 / 0.3288 | 1.0012 / 0.9926 / 0.9997 / 1.0001 / 1.0005 |
| dielectric (base 1) | 0 / 0.2 / 0.5 / 0.8 / 1.0 | 1.0005 / — / 0.9957 / 0.9817 / 0.9715 | 1.0002 / 0.9999 / 0.9995 / 0.9998 / 0.9992 |

Worst |1 − L|: metal 0.0074, dielectric 0.0008 (pass). Coloured and mixed materials never
gain energy (0.52 / 0.79 / 0.86). F82 tint and IOR level match their closed forms. The
normal-mapped BSDF is consistent: sampled albedo 0.2702 vs integral of its evaluation 0.2682
for a 35°/50° tilted pair. Coat and sheen: not implemented, so not furnace-tested.

### 4.3 CPU / GPU agreement

`tests/tex_gpu.rs` on the software adapter (llvmpipe; **no GPU on this machine**), same bar
as T-G1 (PSNR ≥ 80 dB, ≤ 0.1 % pixels > 1e-3 relative): HDRI 109.3 dB, base colour mips
138.5, normal map 143.6, alpha 152.0, Principled v2 153.7, all features 88.2 dB; 0 pixels
over the bar in every case. Portable `atan2`/`acos` and an opacity snap keep the two
kernels' random-number decisions identical. Constant-material scenes are bit-identical to
`world/main-dev` on CPU (`tex_regress`, golden hashes).

### 4.4 Material corpus (T17) vs Cycles

Built by script, nothing binary committed: `bench/world/materials/fetch_cc0.py` (14
ambientCG 1K-JPG sets + the Poly Haven `studio_small_09` 1K HDRI, all CC0, sha256-pinned,
plain GETs, only Color / Roughness / Metalness / NormalGL / Opacity extracted),
`corpus.py` (ball grids, orthographic camera, factory Cycles settings, images packed),
`run_corpus.sh` + `corpus_cmp.py` (Cycles at two seeds, the engine through the bridge
with `studio_bench`, per-ball metrics inside the ball's circle shrunk by 1.5 px). Both
renderers 1024 spp, no denoiser, same HDRI and camera. FLIP is LDR FLIP on sRGB display
values with the Cycles image's display gain (key 0.18 over the ball pixels) on both, no
exposure matching; "floor" is Cycles against Cycles at another seed (its noise).
Contact sheets [ours | Cycles | FLIP map]: `docs/world/evidence/materials/corpus_*.png`,
numbers: `corpus_*.json`.

**X2 (mean FLIP ≤ 0.05): met.** Mean over all 62 corpus balls **0.0331** (sweep / HDRI
0.0412, sweep / area light 0.0301, 14 CC0 materials 0.0246); 0.0231 without the two
deliberately unmodelled balls (coat, sheen). Mean luminance ratio 0.985 / 0.991 / 1.002.

Worst three, with causes:

1. **sheen_unmodelled** FLIP 0.217 / 0.200, 20 % dark — sheen is not implemented (coded
   `UNMODELLED:SHEEN`, `Estimated`).
2. **coat_unmodelled** FLIP 0.185 / 0.116, 4–14 % dark — coat is not implemented
   (`UNMODELLED:COAT`).
3. **tex_normal** FLIP 0.080 / 0.063, luminance within 0.4–1.5 % — an extreme synthetic
   normal map (slopes up to 63°): the residual of Cycles' normal-map shading at grazing
   tilts that we do not reproduce exactly (before the bump-shadowing fix it was 0.268 and
   29 % bright). Next: `v2_metal_tint` 0.039, 1.3 % dark (F82 tint energy compensation
   differs slightly from Cycles' at r = 0.3).

Everything else is within 1.1–2.2× the Cycles noise floor: the engine's own noise (§6), not bias.

Bench scenes (whole frame, 160×120): `tex_scene` (pass-through textures, one unbaked
procedural, a Layer Weight and a Mix Shader material) FLIP 0.090, lum 1.062; `bake_scene`
after `materials.bake` FLIP 0.075, lum 1.080. Both are dominated by the not-bakeable
Layer Weight cube rendered with its constant fallback (2.0–2.6× too bright in its tiles);
the baked wood and the Smart-UV-unwrapped bumpy ball match (sheet:
`evidence/materials/bench_scenes.png`).

**X1 (share rendered without approximation, target ≥ 95 %): missed, 91 %.** Of 45 distinct
corpus materials (24 sweep, 14 CC0, 7 bench), 38 import exactly (pass-through), 3 are baked
(2 baked and rendered, 1 bakeable but rendered unbaked in `tex_scene`) and 4 are
approximated: coat ×1, sheen ×1 (deliberate probes of unimplemented lobes), Layer Weight →
Base Color ×1 (view dependent), Mix Shader ×1. Exact + baked = 41 / 45 = 91.1 %. Every CC0
material imports exactly (14 / 14).

Per-material tables:

#### sweep_hdri

| material | lum ours/Cycles | FLIP | FLIP Cycles seed 2 (floor) | PSNR dB |
|---|---|---|---|---|
| grey_m0_r0.1 | 0.997 | 0.0257 | 0.0152 | 38.7 |
| grey_m0_r0.4 | 0.999 | 0.0250 | 0.0159 | 38.7 |
| grey_m0_r0.8 | 1.001 | 0.0247 | 0.0155 | 38.8 |
| orange_m0_r0.1 | 1.000 | 0.0273 | 0.0170 | 40.2 |
| orange_m0_r0.4 | 1.001 | 0.0273 | 0.0145 | 40.9 |
| orange_m0_r0.8 | 1.000 | 0.0254 | 0.0137 | 41.4 |
| grey_m1_r0.1 | 0.995 | 0.0211 | 0.0183 | 39.6 |
| grey_m1_r0.4 | 1.003 | 0.0278 | 0.0214 | 37.9 |
| grey_m1_r0.8 | 0.999 | 0.0247 | 0.0156 | 39.0 |
| orange_m1_r0.1 | 0.998 | 0.0246 | 0.0206 | 41.2 |
| orange_m1_r0.4 | 1.000 | 0.0295 | 0.0227 | 39.6 |
| orange_m1_r0.8 | 1.000 | 0.0252 | 0.0151 | 42.0 |
| tex_base | 1.000 | 0.0239 | 0.0166 | 41.4 |
| tex_rough_metal | 0.999 | 0.0302 | 0.0208 | 39.4 |
| tex_normal | 1.015 | 0.0626 | 0.0194 | 33.8 |
| tex_orm | 0.996 | 0.0264 | 0.0137 | 43.1 |
| v2_metal_tint | 0.987 | 0.0394 | 0.0220 | 37.1 |
| v2_ior_level_low | 1.000 | 0.0147 | 0.0119 | 45.0 |
| v2_ior_level_high | 0.999 | 0.0166 | 0.0106 | 42.0 |
| v2_spec_tint | 0.997 | 0.0176 | 0.0104 | 43.8 |
| coat_unmodelled | 0.863 | 0.1852 | 0.0137 | 25.2 |
| sheen_unmodelled | 0.799 | 0.2172 | 0.0112 | 26.2 |
| white_diffuse | 0.996 | 0.0299 | 0.0135 | 38.6 |
| mirror_metal | 1.001 | 0.0167 | 0.0109 | 41.1 |
| **mean** | 0.985 | **0.0412** | 0.0159 | |

#### sweep_area

| material | lum ours/Cycles | FLIP | FLIP Cycles seed 2 (floor) | PSNR dB |
|---|---|---|---|---|
| grey_m0_r0.1 | 1.000 | 0.0115 | 0.0082 | 47.6 |
| grey_m0_r0.4 | 1.000 | 0.0118 | 0.0091 | 48.2 |
| grey_m0_r0.8 | 1.001 | 0.0112 | 0.0084 | 49.5 |
| orange_m0_r0.1 | 0.999 | 0.0143 | 0.0099 | 46.5 |
| orange_m0_r0.4 | 1.000 | 0.0118 | 0.0084 | 51.5 |
| orange_m0_r0.8 | 1.000 | 0.0104 | 0.0072 | 53.1 |
| grey_m1_r0.1 | 1.013 | 0.0170 | 0.0136 | 40.6 |
| grey_m1_r0.4 | 1.005 | 0.0243 | 0.0167 | 41.1 |
| grey_m1_r0.8 | 1.001 | 0.0139 | 0.0108 | 46.8 |
| orange_m1_r0.1 | 0.994 | 0.0216 | 0.0148 | 41.9 |
| orange_m1_r0.4 | 0.999 | 0.0231 | 0.0160 | 42.9 |
| orange_m1_r0.8 | 1.000 | 0.0111 | 0.0084 | 53.6 |
| tex_base | 1.000 | 0.0136 | 0.0092 | 47.9 |
| tex_rough_metal | 1.004 | 0.0190 | 0.0149 | 43.9 |
| tex_normal | 1.004 | 0.0798 | 0.0121 | 31.4 |
| tex_orm | 0.998 | 0.0196 | 0.0101 | 47.5 |
| v2_metal_tint | 0.987 | 0.0337 | 0.0160 | 39.5 |
| v2_ior_level_low | 1.001 | 0.0100 | 0.0083 | 49.4 |
| v2_ior_level_high | 1.002 | 0.0097 | 0.0070 | 51.3 |
| v2_spec_tint | 0.999 | 0.0102 | 0.0072 | 54.3 |
| coat_unmodelled | 0.962 | 0.1156 | 0.0093 | 27.3 |
| sheen_unmodelled | 0.819 | 0.1995 | 0.0076 | 25.3 |
| white_diffuse | 0.997 | 0.0153 | 0.0084 | 48.0 |
| mirror_metal | 0.987 | 0.0130 | 0.0088 | 41.9 |
| **mean** | 0.991 | **0.0301** | 0.0104 | |

#### cc0_hdri

| material | lum ours/Cycles | FLIP | FLIP Cycles seed 2 (floor) | PSNR dB |
|---|---|---|---|---|
| Bricks076C | 1.007 | 0.0298 | 0.0139 | 40.9 |
| Concrete034 | 0.999 | 0.0279 | 0.0140 | 38.2 |
| Fabric030 | 1.009 | 0.0288 | 0.0169 | 40.8 |
| Fence006 | 1.000 | 0.0143 | 0.0097 | 45.9 |
| Ground054 | 1.004 | 0.0308 | 0.0151 | 39.6 |
| Leather037 | 1.001 | 0.0274 | 0.0145 | 41.1 |
| Marble006 | 1.001 | 0.0148 | 0.0118 | 46.0 |
| Metal032 | 1.000 | 0.0202 | 0.0137 | 40.9 |
| Metal046A | 0.998 | 0.0198 | 0.0127 | 42.2 |
| PavingStones092 | 1.003 | 0.0296 | 0.0165 | 39.3 |
| Planks021 | 1.002 | 0.0291 | 0.0147 | 39.2 |
| Rock030 | 1.006 | 0.0292 | 0.0156 | 41.2 |
| Tiles074 | 0.999 | 0.0206 | 0.0138 | 41.5 |
| Wood049 | 1.001 | 0.0223 | 0.0128 | 41.9 |
| **mean** | 1.002 | **0.0246** | 0.0140 | |




## 5. Cost and memory

All timings are indicative: the machine has 4 cores shared with other jobs, so each figure
carries the load average it was measured at.

**Render overhead** (`tests/tex_cost.rs`, release, CPU, 128×96, 32 spp, 6 bounces, best of
3, at head 9f349ad, load 16.63 → 16.58):

| variant | time | vs constant |
|---|---|---|
| constant materials (film/1 path) | 227.9 ms | 1.00× |
| constant inputs, Principled v2 | 292.0 ms | 1.28× |
| textured (base, normal, alpha), v2 | 376.0 ms | 1.65× |
| textured + v2 lobes + HDRI world | 359.8 ms | 1.58× |

An earlier run before the normal-map fix (load 12.97 → 13.37) gave 156 / 212 / 288 / 295 ms
(1.36× / 1.85× / 1.89×): at this load the ratios move by ±0.3, so read them as "textures
cost well under 2×".

Constant-material scenes take the unchanged film/1 code path and stay bit-identical
(`tex_regress`).

**Texture memory, X3** (`four_map_material_texture_memory`, release,
`FORMA_TEX_COST_SIZE=4096`): raw source 128 MiB; renderer texel buffer 341.3 MiB (RGBA8
words, full mip chains: 4 × 4 B × 4096² × 4/3), mip build and pack 8.0 s at load 16.88
(5.2 s at load 13.37), process peak RSS 1125 MB (the f32 working copy of level 0 while
building mips). At 1024² the same material is 21.3 MiB of texels, 1.4 s, peak RSS 98 MB
(load 16.63). No block compression.

**Bake** (`materials.bake`, Cycles CPU bake in the bridge): 2 materials in 3.9 s (load 4.4),
4 ms when cached (sha256 of node graph, mesh and settings); the resolution is chosen from texel density on screen
(128² for a 67 px object).

**Corpus wall times** (1024 spp, full frame, indicative only):

| set | Cycles | engine (CPU) |
|---|---|---|
| sweep_hdri (24 balls) | 231 s (load 8.7) | 400 s (load 17–19) |
| cc0_hdri (14 balls) | 372 s (load 15.5) | 479 s (load 17–21) |

The engine and Cycles timings were taken at very different loads and are not a speed
comparison.

### Gates

Full table and commands: `docs/world/evidence/materials/RESULTS.md`. fmt and clippy
(`--all-targets`, with and without `gpu`) clean; `cargo test -p forma-world` 289 passed /
0 failed; `cargo test -p forma-render` debug 48 / 0; release + gpu every binary green
except the pre-existing `t_i3_noise_scaling_character` (slope −0.703, unchanged). Cycles
oracle T-I1 lum 1.0005 (cornell) / 1.0001 (character).

## 6. Limits and what remains (next slice, in order)

Limits, measured or by construction:

* **Not modelled** (coded, `Estimated`): coat (`UNMODELLED:COAT`, corpus ball 13 % dark,
  FLIP ≈ 0.19), sheen (`UNMODELLED:SHEEN`, 20 % dark, FLIP ≈ 0.22), transmission,
  subsurface, anisotropy, thin film, diffuse roughness, thin wall, displacement, volumes.
* **Not bakeable** materials (view-dependent nodes, Mix Shader) keep the v1 mapping (a
  constant fallback): the Layer Weight cube in the bench scenes is 2.0–2.6× too bright in its
  tiles and dominates their FLIP.
* **Noise**: at equal spp the engine is noisier than Cycles (independent random numbers vs
  Sobol-Burley); diffuse balls sit at FLIP ≈ 0.025 against a Cycles-vs-Cycles floor of
  0.015 at 1024 spp. A low-discrepancy sampler is the cure, not more samples.
* **Texture memory**: RGBA8 words for every 8-bit image whatever its channel count (a
  one-channel roughness map costs 4×), full mip chains kept for normal maps that are read at
  level 0, a process-wide mip cache that is never evicted, and an f32 working copy of level 0
  while building mips: a 4K four-map material peaks at 1.1 GB RSS. No block compression.
* **GPU**: verified only on the software adapter (llvmpipe). The texture buffer is one
  storage binding: a scene whose textures exceed the adapter's binding limit falls back to
  CPU with a reason (as geometry does); real-GPU speed and limits are unverified.
* **Bake**: Smart UV Project fallback (no packing control), one bake resolution per material,
  float textures packed into the .blend (file size grows by w·h·16 B per baked input).
* Cubic interpolation is read as linear (`TEX_INTERPOLATION_CUBIC`); Mapping supports Point
  type with Z rotation only; Box/Sphere/Tube projections are not imported.

Next slice, in order:

1. Coat (Principled v2 coat layer over the base, with its own normal) and sheen (Cycles'
   microfiber sheen with its albedo table) — both already carried in film/2; furnace + ball.
2. Transmission and thin wall (glass, leaves): refraction, rough dielectric BTDF, nested
   media off; then subsurface (random walk) as a separate step.
3. Low-discrepancy sampling (Sobol-Burley, as Cycles) to close the remaining noise gap.
4. Texture memory: R8/RG8 packing for one- and two-channel maps, no mips for normal maps,
   cache eviction; BC7/BC5 decode in software (X3: ≈ 90 MiB target for 4K four-map).
5. Normal-map filtering for the low tiers (Toksvig / LEAN roughness from normal variance).
6. Displacement (true or as normal-map bake) and a named-material library on top of the
   CC0 fetch path.

