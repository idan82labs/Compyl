# R13 — Materials and texture realism: markers, SOTA, and a build plan for `forma-render`

Date: 2026-12-05. Web research and file reading only. Nothing was built or run, because the host was saturated. The one exception is two read-only calls to the public Poly Haven and ambientCG APIs to count assets.

Builds on `crates/forma-world/src/film.rs`, the `forma-render` README, R8 and R12; does not repeat them. Also read: `forma-render/src/shading/bsdf.rs`, `forma-world/src/film_build/shade.rs`, `forma-world/src/world/materials.rs`, `forma-core/src/uv.rs`.

**Evidence legend.** [V] = primary source seen today (URL given). [S] = secondary source (aggregator, forum, press, search summary). [?] = unverified. [E] = my estimate or arithmetic. [M] = measured here today (API counts only).

---

## 0. Headline

1. **The realism gap today is not the integrator. It is the input.**
   - Every surface is one constant (base colour, metallic, roughness, emission) per triangle.
   - The world is a uniform colour.
   - Any node-driven input falls back to its unlinked default and is flagged `Estimated` (`shade.rs`).
   - The BSDF is Cycles' `Mix(Diffuse, Glossy)`, not Principled: no multiscatter GGX, no F82 tint (`bsdf.rs` header).
   - Most real `.blend` assets get their look from image textures, normal maps and procedural nodes, so they render as flat plastic. No lobe work compensates for that.
2. **Order of work for realism per unit of effort:**
   1. Textured base colour, roughness, metallic and normal on UVs.
   2. An HDRI environment.
   3. Principled-v2 parity (multiscatter GGX, specular level and tint, coat, sheen).
   4. Transmission.
   5. Anti-tiling and wear.
   6. Subsurface.
   7. Displacement.
3. **The know-how-free path for existing `.blend` files has two branches:**
   - **Pass through image-texture graphs as they are.** Many assets are "Image Texture → Principled", and the glTF exporter's matcher already recognises that pattern.
   - **Bake everything else inside Blender with one fixed bridge command.** Then report what could not be baked.
4. **Blender's material inefficiency is structural, not algorithmic.** Its causes:
   - Per-sample interpretation of node graphs (SVM).
   - No mip-mapping or texture cache before 5.2 LTS.
   - Per-material GLSL compiles in EEVEE.
   - A bake that is a full Cycles render behind a fragile UI-state contract (the active image node).
5. **Our edge is agent-facing:**
   - `material(oak, worn)` resolves to a CC0 scan with a physical size and a linked `PhysMaterial`.
   - Every approximation is reported, with a per-material fidelity score against Cycles.

---

## 1. Material models: what matters per unit of work

**Lineage.**
- Disney Principled became Autodesk Standard Surface and Adobe Standard Material, which merged into **OpenPBR Surface 1.1**. 1.1 is "the current version as of August 2025" [V https://arxiv.org/abs/2512.23696; html v2].
- OpenPBR uses slab layering with albedo scaling, so the substrate is weighted by (1 − E_coat).
  - Substrates: metal, dielectric, subsurface, glossy-diffuse.
  - Layers: coat, fuzz, thin-film, plus a thin-walled mode.
  - Planned: hazy specular and retroreflection [V same].
  - Rough diffuse is **EON** (energy-preserving Oren–Nayar), "chosen for inclusion in … OpenPBR" [V https://arxiv.org/abs/2410.18026].
  - The MaterialX reference graph is the normative implementation [V].
- **Blender Principled v2 (4.0)** took the same direction [V https://developer.blender.org/docs/release_notes/4.0/shading/]:
  - Sheen as microfiber (LTC, Zeltner–Burley–Chiang) on top.
  - Coat above emission, with tint and IOR.
  - Single IOR plus IOR Level, and specular tint.
  - F82 metal edge tint.
  - Subsurface reuses base colour with a scale.
  - **Multiscatter GGX by default** and energy-conserving layering.
- **Later Principled additions:**
  - Dielectric thin film in 4.2 [V https://developer.blender.org/docs/release_notes/4.2/cycles/].
  - Metallic thin film and multi-bounce random-walk SSS in 5.0 [V https://developer.blender.org/docs/release_notes/5.0/cycles/].
  - "Thin Wall" input in 5.2 [V https://developer.blender.org/docs/release_notes/5.2/rendering/].
  - Random-walk radius and anisotropy remapped to "match other renderers better" in 5.2 [V 5.2 Cycles notes].
  - Blender's MaterialX export writes Principled as **OpenPBR Surface** since 4.5 ("more closely matches than the previous Standard Surface") [V https://developer.blender.org/docs/release_notes/4.5/pipeline_assets_io/].
- **Practical conclusion [E].** Target the OpenPBR parameter set as the internal model, with Blender Principled v2 as the import dialect and glTF+KHR as the exchange subset.
- **glTF+KHR coverage.** Blender's glTF exporter (5.3 manual) writes these material extensions [V https://docs.blender.org/manual/en/5.3/addons/scene_gltf2.html]:
  - clearcoat, transmission, volume, sheen, specular, anisotropy, dispersion, ior, emissive_strength, unlit, variants.
  - KHR_texture_transform and KHR_texture_basisu.
  - Iridescence is described in the manual but absent from the export list.
  - Only **image textures** are recognised. Channels must be packed (G = roughness, B = metallic); otherwise the exporter repacks them.

| Feature | Perceived-realism gain / work [E] | Cycles | glTF | Note for us |
|---|---|---|---|---|
| Textured base colour + roughness + tangent normal map | **Highest.** Most real surfaces read as "real" through spatial variation of albedo, gloss and micro-normals | yes | core | Needs UVs, tangents, an image cache and filtering (§3) |
| Environment HDRI (not a lobe, but it is what glossy lobes reflect) | Very high for any glossy material | yes | no | Needs equirect importance sampling. Poly Haven has 1,001 HDRIs [M] |
| Multiscatter GGX / energy compensation (Kulla–Conty 2017, Turquin) | Medium. Fixes the darkening of rough metals; a blog test reports "close to 60 %" of light lost at max roughness [S https://blog.selfshadow.com/2018/05/13/multi-faceted-part-1/] | default since 4.0 | — | Precomputed E(μ) tables. Required to match Principled |
| Specular IOR level/tint, F82 tint | Medium (metals, plastics) | yes | specular | Cheap |
| Coat | Medium (varnish, car paint, lacquered wood) | yes | clearcoat | One extra GGX lobe plus albedo scaling |
| Sheen | Medium for fabrics and dust | yes (LTC microfiber) | sheen | LTC table |
| Transmission (rough dielectric, thin-walled) | High for glass and liquids; R8 already plans glass for v1.1 | yes | transmission, volume | Needs nested-dielectric bookkeeping |
| Alpha cut-out | High for foliage and fabric holes | yes | alphaMode | Any-hit test in traversal |
| Thin film | Low (niche) | yes | iridescence | Cheap once Fresnel is factored out |
| Subsurface: random walk vs diffusion | High for skin, wax, marble and leaves; low elsewhere. Random walk is what Cycles and OpenPBR use; diffusion (BSSRDF dipole) is cheaper but wrong on thin geometry | random walk (+ legacy) | volume only | Large job; defer |
| Displacement / micro-displacement | High at grazing close-ups; otherwise a normal map gets most of it | adaptive subdivision, non-experimental since 5.0 [V] | no | Delegate (§8) |
| Anisotropy | Low–medium (brushed metal, hair) | yes | anisotropy | Needs a tangent frame, which normal maps also need |

---

## 2. Getting Blender materials out faithfully and cheaply

| Path | Covers | Cost | Problems |
|---|---|---|---|
| **A. Pass-through pull.** The worker reads the graph; if every Principled input is a constant, an Image Texture (optionally through Separate Color, Normal Map or Mapping) or a vertex colour, it ships image paths, UV maps and the transform | Asset-library scans (Poly Haven, ambientCG), glTF-imported assets, most game assets | About 0. Images are read once and hashed | Must replicate colour space (sRGB vs Non-Color), Mapping, and Normal Map strength exactly. This is the same matcher the glTF exporter implements |
| **B. glTF export through the bridge** | Same as A plus KHR lobes | Seconds per scene [E]. Converts images to PNG/JPEG ("increasing export time") [V manual] | Drops all procedural nodes. Loses area lights and world (manual). Re-encodes images |
| **C. USD + MaterialX export** | OpenPBR mapping of Principled (4.5+) | Seconds [E] | Node coverage is partial: Noise "partially implemented", Color Ramp unimplemented, Light Falloff has no equivalent [S https://projects.blender.org/blender/blender/issues/112864]. Older manuals list only Diffuse, Principled, Image and UVMap [S]. We would then need a MaterialX→our-model codegen |
| **D. Bake in the bridge** (Cycles bake per Principled input via an Emission reroute; Normal bake for bump chains) | **Any procedural graph that is a function of position, UV, attributes or object info** | Per map, about one Cycles render at texel resolution: emission-only, 0 bounces, 4–16 spp → roughly 1–5 s per 1K map on 4 CPU cores plus sync [E, not measured]. Infinigen calls its bake-based exporter "slow" and too costly "for full Infinigen scenes" [V https://infinigen.cs.princeton.edu/docs/latest/ExportingToExternalFileFormats.html] | Pitfalls below |
| **E. Re-implement Cycles' node VM** | Everything, exactly | Very large: about 100 node types, OSL semantics | Not worth it (§9) |

**Bake facts and pitfalls**, from the 5.3 manual [V https://docs.blender.org/manual/en/latest/render/cycles/baking.html]:
- **Setup is UI state.** Baking "requires a mesh to have a UV map". The target is the **active Image Texture node in each material**; materials without one are silently skipped.
- **Render settings carry over.** Bake uses the render settings (samples, bounces).
- **No Metallic or Base-Color-as-data pass.** Bake types are Combined, AO, Shadow, Position, Normal, UV, Roughness, Emit, Environment, Diffuse, Glossy and Transmission. Diffuse "Color" only gives "the pass color … independent of sampling". Every other socket (metallic, coat weight, IOR level, alpha, height) needs the **Emission reroute trick**. This is what add-ons such as SimpleBake do.
- **Colour-attribute target.** It can bake to the *Active Color Attribute* instead of an image. That is a UV-less, per-corner option that is only as dense as the mesh.
- **Memory.** Selected-to-active has a CPU memory cost per source object; the manual suggests joining high-poly sources.
- **Margins.** These avoid seams under mip filtering.
- **Old regressions.** Older reports include per-mesh slowdown in scripted loops, a 3.x bake regression versus 2.93, and multi-material holes [S https://projects.blender.org/blender/blender/issues/94854].

**What cannot be baked faithfully [E, from node semantics]:**
- **View- or light-dependent nodes:** Layer Weight/Fresnel, Light Path, Camera Data, Texture Coordinate Window/Camera/Reflection, Geometry Incoming. Baking freezes them for one view.
- **Shader-level mixes of different BSDFs** (Mix Shader with a mask). These bake as a lerp of parameters; that is acceptable when both sides are Principled, and must be flagged otherwise.
- **Volumes.**
- **Shader displacement.** It can only be baked as a height or normal map. True displacement needs geometry (Cycles adaptive subdivision, non-experimental in 5.0 [V]).
- **Object-space procedurals on deforming meshes.** These must be evaluated in rest space.
- **Texel aliasing.** Procedural detail finer than a texel aliases unless spp is raised.

**Conversion tools.** No maintained general converter from Cycles graphs to a portable form was found beyond Blender's own MaterialX export [S search]. MaterialX → OSL generation exists (MaterialX ShaderGen) [S https://roblesch.github.io/blog/2022/03/16/mtlx-to-osl.html].

**Most know-how-free path for an agent [E]:**
1. Run **A**.
2. Run **D** automatically for whatever A rejects, inside one fixed worker command.
3. Cache by `sha256(node graph + mesh + settings)`.

The agent never chooses. It reads a report that lists, per material, the path taken and the residual losses.

---

## 3. Texture pipeline efficiency

**UVs.**
- Blender UVs are per-corner (per loop). The contract should carry **per-corner** UV and tangent arrays (3 per triangle). That way vertices are never split and `topology_key` semantics are unchanged [E].
- **Tangents must be MikkTSpace** to match Blender's normal maps. The worker should export them; recomputing them in Rust risks mismatches [E].
- `forma-core/src/uv.rs` already has an LSCM unwrapper with an atlas packer. It can generate UVs for meshes that have none. Blender's Smart UV Project is the fallback inside the bridge.

**UV-less options:**

| Technique | Use | Verdict |
|---|---|---|
| Triplanar / box projection | Generated or UV-less geometry (terrain, blocks, scanned meshes); library scans with known physical size | **Build.** Three lookups, no contract change beyond object-space position |
| Ptex (Burley 2008), mesh colours (Yuksel 2010), per-face textures [?] | Baking without UVs | Skip. Blender cannot author or bake them, and the tooling is thin |
| Bake to colour attribute (Blender native) [V manual] | Low-frequency colour on dense meshes | Cheap fallback; the contract needs per-corner colour |
| Hash-grid / neural textures; NTC | NTC: 6.5 GB → 970 MB BCn-equivalent scene [S https://www.tweaktown.com/news/110886/nvidia-neural-texture-compression-cuts-vram-usage-from-6-5gb-down-to-970mb/index.html]; 15–18 % frame cost in inference-on-sample [S PC Gamer] | Do not build. GPU tensor path, no CPU parity, NVIDIA SDK |
| Histogram-preserving hex-tiling (Heitz–Neyret 2018; Burley 2019; Mikkelsen 2022 JCGT) | Breaks visible repetition of tiled scans over large areas | **Build.** Cheap, and a large realism win for floors, walls and terrain [V https://jcgt.org/published/0011/03/05/paper.pdf] |

**Filtering in a path tracer.**
- **Ray cones** (Akenine-Möller et al. 2021, JCGT) pick the mip level. They include roughness-driven spread and anisotropic filtering, cost about 10 % less total frame time in a GPU path tracer, and have a public-domain implementation [V https://jcgt.org/published/0010/01/01/paper.pdf].
- **Stochastic texture filtering** (Pharr et al. 2024) needs only one texel per lookup and filters *after* shading, which is more accurate [V https://research.nvidia.com/labs/rtr/publication/pharr2024stochtex].
- **This combination fits our constraint.** CPU and GPU must be bit-exact (README T-G1), and hardware samplers differ in filter precision across vendors. So **sample in software from storage buffers on both backends**, like the BVH, with one stochastic bilinear tap at a mip chosen by the ray cone [E].
- **Cycles had no mip-maps in SVM until 5.2's texture cache** [S https://developer.blender.org/T54560; V 5.2 notes]. At our Proof tier (4 spp), mip selection is also an anti-aliasing win over Cycles.

**Compression and memory [E arithmetic]:**
- A 4096² RGBA8 map is 64 MiB, or 85 MiB with mips.
- A 4-map material (base, normal, ORM, height) is about 341 MiB uncompressed versus about 85 MiB in BC7/BC5 (1 B/texel).
- At 1K both figures shrink 16×.
- wgpu exposes `TEXTURE_COMPRESSION_BC` on desktop and ASTC on mobile. Our software-sampling design instead stores BCn **blocks** in storage buffers and decodes in WGSL and Rust identically.
- Basis Universal 2.x transcodes KTX2 (UASTC/ETC1S, and new XUASTC/ASTC-6×6 HDR modes) to BC7/BC6H/ASTC [V https://sources.debian.org/src/basis-universal/2.0.2-3/README.md]. It is useful as the on-disk format. Blender's glTF exporter can already write KTX2 [V manual].
- **Risk:** the wgpu storage-binding limit (128 MB on llvmpipe, per the README). Textures need paging across several buffers.

**Streaming.**
- Cycles 5.2 LTS adds a tile and mip **texture cache** with `.tx` files: "significantly reduces memory usage and startup time … small rendering performance impact" [V https://developer.blender.org/docs/release_notes/5.2/cycles/].
- One user measured an 86k texture at 15,773 MB without the cache versus 1,572 MB with it [S https://devtalk.blender.org/t/cycles-texture-cache-feedback/43725].
- We should copy the idea: tiled mip pyramid, ray-cone-driven residency. Do not reinvent `.tx`; we can *read* Blender's `blender_tx/` files or run OIIO `maketx`.

**Procedural vs baked.**
- In-renderer procedurals (noise, Voronoi, wood rings, brick, scratches, curvature- and AO-driven wear) cost ALU per sample, use no memory, have infinite resolution, and allow seeds and parameters, which suits **diversity for synthetic data** [E].
- Cycles evaluates the full graph per sample through the SVM interpreter. Large graphs hit "out of SVM stack space" [S https://developer.blender.org/T54560].
- **Recommendation:** a *fixed, small* library of parametric procedurals evaluated natively, with frequency clamping from the ray cone. Anything else is baked.

---

## 4. Where Blender is inefficient for materials (evidence)

| Area | Evidence |
|---|---|
| Texture memory and startup | No texture cache or mip-maps until 5.2 LTS (2026). Before that, every image is loaded in full [V 5.2 notes; S T54560]. In a user test, an 86k image used 15.8 GB versus 1.6 GB with the cache [S devtalk] |
| Per-sample node evaluation | SVM interprets the graph every sample. One GPU profile estimated about 65 % of the time in closures and about 10 % in the SVM stack [S https://developer.blender.org/T54560]. OSL was historically 25 % slower on trivial shaders, and image textures were 2× slower through OIIO [S https://lists.blender.org/pipermail/bf-cycles/2013-July/001500.html, old]. In 5.2, OSL moved onto the new texture cache, which gives GPU support but drops some `texture()` options [V] |
| Shader compilation | EEVEE: about 116 simple shaders/min on a 3600X/1660, versus UE5 about 1,100 complex/min (anecdote) [S https://devtalk.blender.org/t/blender-4-2-eevee-next-feedback/31813]. City scene 2:02 → 1:22 with parallel compile [S]. Software EGL: 5–10 s per material (R12 [S]). Cycles first-use kernel compile: R12 M1 |
| Baking | Full render per map. Fragile active-node contract. Silent skips. CPU memory per selected object. Historic regressions and script slowdowns [V manual; S issues] |
| Interchange | glTF drops procedurals. MaterialX export is partial (Color Ramp missing; Noise partial) [S] |
| Bake time | No published bake benchmark found [?] |

---

## 5. AI-native material authoring (late 2026)

| System | Output | Quality metric (as published) | Compute | Weights / licence |
|---|---|---|---|---|
| **StableMaterials** (Vecchio et al.; Adobe; listed CVPR 2026) | Text or image → tileable base, normal, height, roughness, metal; 512 → 4K refiner | CLIP 29.6 / CLIP-IQA 0.70, vs MatFuse 26.2/0.52, MatGen 28.8/0.66, Substance Sampler 24.9/0.71. The authors avoid FID for materials [V https://arxiv.org/html/2406.09293v4] | LCM 4+2 steps: 0.6 s at 512², 4.9 s at 2K, 18.6 s at 4K; 6.5–12 GB VRAM [V] | Public; licence not stated [V] |
| MatFuse (CVPR 2024) | Multi-condition PBR diffusion | CLIP-IQA, FID, user study [S] | GPU | open [?] |
| Material Palette (CVPR 2024) | Photo region → SVBRDF | qualitative [S] | GPU | open [?] |
| **CHORD** (Ubisoft, SIGGRAPH Asia 2025) | Texture image → base, normal, height, roughness, metal | qualitative in what was found [S] | GPU | Weights released, **research-only**; trained on MatSynth [S https://blog.comfy.org/p/ubisoft-open-sources-the-chord-model] |
| **Hunyuan3D-Paint 2.1** (Tencent) | Mesh + image → multi-view PBR (albedo, metallic, roughness) | CLIP-FID 24.78, CMMD 2.191, CLIP-I 0.9207, LPIPS 0.1211 (vs TexGen 28.24 / 2.448 / 0.8818 / 0.1331) [V https://raw.githubusercontent.com/Tencent-Hunyuan/Hunyuan3D-2.1/main/README.md] | 2B params; **21 GB VRAM** for texturing [V] | Tencent community licence [?] |
| **TRELLIS.2-4B** (Microsoft) | Image → mesh with base colour, metallic, roughness, alpha | — | ≥ 24 GB NVIDIA [S https://huggingface.co/microsoft/TRELLIS.2-4B] | MIT on the card [S] |
| Material Anything (CVPR 2025) | Any mesh → PBR maps (image-space generation plus UV refinement) | trained on 80K Objaverse objects [S https://arxiv.org/abs/2411.15138] | GPU | open [?] |
| **VLMaterial** (ICLR 2025 spotlight) | Image → **Blender procedural material as Python** | Real images: style loss 0.025, SWD 2.417, CLIP 0.722, **program correctness 0.870**, vs GPT-4o-mini 0.035 / 4.252 / 0.642 / 0.248; BlenderAlchemy CLIP 0.700 [V https://arxiv.org/html/2501.18623v2] | LLaVA-NeXT 8B with 40M LoRA; 2.40 s per sample (GPU); trained on 8×H100 for 3 days; dataset of 550K programs [V] | code and data open [V https://github.com/mit-gfx/VLMaterial] |
| MatAtlas, Paint3D / TEXTure / Text2Tex | Mesh texturing lineage | not verified here [?] | GPU | — |

**CPU feasibility [E].**
- **Retrieval from CC0 libraries:** milliseconds. This is the default.
- **StableMaterials-class LCM at 512²:** plausibly tens of seconds on CPU.
- **Mesh texturers (Hunyuan, TRELLIS):** GPU-only in practice (21–24 GB).
- **VLMaterial-style program synthesis:** fits our architecture best. The output is a *procedural graph*, which the bridge can bake or our native procedural set can evaluate. The 8B model runs quantised on CPU at minutes per sample [E].

**Libraries (CC0):**
- **ambientCG:** 2,047 "Material" assets [M, today `api/v2/full_json?type=Material`]. API v2 is frozen and v3 is recommended [S https://docs.ambientcg.com/api/v2/].
- **Poly Haven:** **874 textures, 1,001 HDRIs, 522 models** [M, today `api.polyhaven.com/assets`]. Every texture record carries **physical `dimensions` in mm** (874/874) and `attributes.condition` such as weathered, cracked or worn [M]. The assets are CC0, but the live API asks for a credit [S https://github.com/Poly-Haven/Public-API].
- **MatSynth:** 4,069 4K tileable materials (about 3,980 train / 89 test), mostly CC0, plus a CC-BY subset. Metadata includes category, tags and physical size when available. Also 3M+ 1K renders [V https://arxiv.org/abs/2401.06056; S HF card].
- **TexVerse:** 158,518 PBR objects in `.glb` [S https://arxiv.org/html/2508.10868v2].

**Measured BRDFs (oracles, not production):**
- MERL: 100 isotropic materials [V https://cdfg.csail.mit.edu/wojciech/brdfdatabase].
- RGL (Dupuy–Jakob 2018): spectral 360–1000 nm, isotropic and anisotropic; about 51 isotropic per SpecGen [S https://rgl.epfl.ch/pages/lab/material-database].
- UTIA: about 100 materials, RGB [S].

**Appearance ↔ physical properties:**

| Dataset / method | Link | Numbers |
|---|---|---|
| **DMS** (Apple, ECCV 2022) | Dense material labels for 46 classes; 3.2M segments in 44,560 images | Baseline pixel accuracy 0.729, mean class accuracy 0.585, mIoU 0.420 [V https://arxiv.org/abs/2207.10614]. CC-BY-NC |
| **NeRF2Physics** (CVPR 2024) | CLIP features plus an LLM material dictionary (density, friction, hardness); kernel regression | ABO-500 mass ADE 12.73 kg; PUGS 9.46 kg [S https://arxiv.org/pdf/2609.18920] |
| **PhysObjects** | 39.6K crowd-sourced and 417K automated annotations: mass, fragility, deformability, material | [S https://arxiv.org/abs/2309.02561] |
| **Pixie / PixieVerse** | 1,624 objects in 10 classes with material type, Young's modulus, Poisson ratio and density; "1.46–4.39× better" than test-time optimisation | [S https://arxiv.org/abs/2508.17437] |
| **OpenSurfaces + Friction (OSA+F)** | Human visual friction judgements; 43 and 96 walkable surfaces measured | [S https://www.martimbrandao.com/friction-from-vision/] |
| ObjectFolder Real | 100 objects with visual, acoustic and tactile data; no friction labels | [S] |
| Our `world/materials.rs` | 29 classes with density, μ, e from CRC, Marks and Engineering ToolBox, all `Estimated` | (file) |

---

## 6. How the field measures realism of synthetic data

- **Distribution distance to real photos.** FID and KID; **CMMD** (CLIP + MMD, unbiased, sample-efficient, CVPR 2024) [V https://arxiv.org/abs/2401.09603]. sKVD (patch-aligned VGG MMD) for photorealism enhancement [V https://arxiv.org/abs/2105.04619].
  - These track semantics, not physics. **SADGE** (2026) combines DINOv3 appearance with MASt3R geometry and reaches Pearson r 0.88 / Spearman 0.77 with downstream transfer over 15 dataset variants and 79k pairs [V https://arxiv.org/abs/2605.22467].
- **Downstream sim-to-real.** Hodaň et al. 2019 (physically based renders vs render-and-paste): **+24 % absolute mAP@.75 on Rutgers APC, +11 % on LineMod-Occluded** [V https://arxiv.org/abs/1902.03334].
  - BOP 2020 (350K BlenderProc PBR images): "noticeably higher" accuracy than render-and-paste; the 5th of 26 methods was trained on PBR images only [S https://arxiv.org/abs/2009.07378].
  - Counter-evidence: textures alone do not explain the gap [S Bielefeld study]. HDRI backgrounds with randomisation can beat photoreal environments [S https://arxiv.org/abs/2602.21141].
- **Perceptual studies.** Infinigen Indoors (MTurk): error frequency 0.175 vs 0.232 for ATISS [S https://arxiv.org/pdf/2406.11824].
- **Reference-renderer fidelity.** **FLIP** / HDR-FLIP; use mean pooling, not weighted median [V https://research.nvidia.com/publication/flip].
- **Material recognition on renders.** No published Kubric, BlenderProc, Infinigen or Isaac numbers were found [?]. Kubric is described by Infinigen as scattered "mostly artificial objects" [S].
- **Generator metrics.** Hunyuan CLIP-FID and CMMD, VLMaterial style loss, SWD (above).

---

## 7. Markers table

| # | Marker | Blender/Cycles baseline | SOTA value (holder) | Our target |
|---|---|---|---|---|
| T1 | Share of materials in a `.blend` corpus rendered non-`Estimated` (pass-through or baked) | Blender 100 % by definition. glTF exporter: image-only graphs. **Ours today: constant-Principled only** | — | **≥ 95 %** on Poly Haven's 522 models + Blender demo files; 100 % with an explicit residual |
| T2 | Per-material fidelity vs Cycles: mean FLIP of a shader-ball render, converged, same HDRI | 0 (it is the reference) | — (conformance) | **≤ 0.05 mean FLIP** for textured opaque; ≤ 0.08 for coat, sheen, transmission (R12 final threshold) |
| T3 | OpenPBR 1.1 parameter coverage | Principled v2 ≈ full (coat, sheen, SSS, transmission, thin film, thin wall) [V] | Arnold / Adobe renderers (full OpenPBR) [V] | v1: base, specular, coat, sheen, transmission, emission, alpha, thin-wall; v2: SSS, thin film |
| T4 | Conversion cost per procedural material (4 maps at 1K) | Infinigen's bake-export: "slow" [V, qualitative]; no benchmark [?] | — | **≤ 5 s CPU first time, ≈ 0 when cached** [E] |
| T5 | Texture memory, 4K 4-map material | ≈ 341 MiB uncompressed with mips [E]; Cycles 5.2 cache 15.8 → 1.6 GB on an 86k texture [S] | NTC ≈ 85 % below BCn [S] | **≤ 90 MiB (BC7/BC5 + mips), resident only to the ray-cone mip** |
| T6 | Time to first textured proof frame (warm process, 50 materials, 200 images) | EEVEE 5–10 s per material on software EGL (R12 [S]); Cycles: full image load before 5.2 | — | **≤ 1 s with a hot image cache; ≤ 5 s cold** [E] |
| T7 | Texture aliasing at Proof (4 spp) | No mip-maps in SVM before 5.2 [S] | Ray cones + stochastic filtering [V] | FLIP at 4 spp + OIDN within 0.02 of 1024 spp on a texture-minification scene |
| T8 | Distribution distance of renders to real photos (CMMD, KID) on a fixed scene set | Cycles render of the same scenes | Hunyuan-Paint CMMD 2.191 (texture gen; different protocol) [V] | **≤ Cycles + 5 %**; report r against SADGE-style transfer |
| T9 | Downstream: detector trained on our renders, tested on real (BOP LM-O) | BlenderProc PBR: +11 % mAP@.75 vs render-and-paste [V] | BOP 2020 PBR-only method ranked 5th of 26 [S] | **Within ±2 AR of BlenderProc data** at ≥ 10× throughput (R12) |
| T10 | Material-recognition agreement: DMS model on our renders vs intended label | No published value [?] | DMS real-image pixel accuracy 0.729 (46 classes) [V] | **≥ the accuracy DMS gets on Cycles renders of the same scenes** |
| T11 | CC0 material diversity indexed offline, with physical size | Blender bundles few materials [?] | ambientCG 2,047 + Poly Haven 874 [M] + MatSynth 4,069 [V] | **≥ 3,000 indexed; 100 % with scale; ≥ 90 % mapped to a `PhysMaterial` class** |
| T12 | Appearance ↔ physics provenance | None (physics properties are separate) | NeRF2Physics ADE 12.73 kg → PUGS 9.46 kg (ABO-500) [S] | **100 % of materials carry a physics class, a source and a confidence**; mass of known objects within ABO-style error |

---

## 8. Ranked build plan (small team)

Contract note: `film.rs` says "neither side may change this file". Each change below needs a versioned contract (`film/2`) agreed by the lead.

| # | Step | Realism gain | Size | Risk | CPU/GPU | Contract / bridge changes |
|---|---|---|---|---|---|---|
| 1 | **Textured Principled core + pass-through import.** UV and MikkTSpace tangent per corner; image cache (PNG/JPEG/EXR/TIFF, sRGB vs linear, content-hashed); maps for base colour, roughness, metallic, normal (+strength), emission, alpha; Mapping transform; ray-cone mip selection with a stochastic bilinear tap, sampled in software from storage buffers | **Largest.** Fixes most asset-library `.blend` files with zero agent effort | M (2–3 wk) | Med: CPU/GPU bit-exactness; storage-binding limits for big textures | Same code on both; RGBA8 tiled mips first | `FrameMesh.{corner_uv[k], corner_tangent, corner_color}`; `SurfaceMaterial.maps: {base, rough, metal, normal, emission, alpha}: Option<TexRef{image, channel, uv_set, transform, colorspace}>`; `FrameScene.images: Vec<ImageRef{path, sha256, size, format}>`. Worker `scene.pull` emits graph classification + image refs |
| 2 | **HDRI world** (equirect, importance-sampled, rotation, strength) | Very high for glossy and metal surfaces | S–M | Low | Shared image cache | `WorldLight::{Uniform, Equirect{image, strength, rotation}}`; pull the World node graph (Environment Texture + Background) |
| 3 | **`materials.bake` bridge command** (Emission reroute per socket; Normal for bump chains; auto UV via Smart UV Project or forma-core LSCM when missing; per-material classification; cache) | Brings procedural `.blend` materials from "viewport colour" to "baked, measured" | M | Med: bake UI-state pitfalls (§2); time on huge scenes | Blender CPU/GPU; offline | New package `forma.matbake/1` (images + sha256, UV layer, per-socket reasons, a shader-ball FLIP vs Cycles per material). Provenance `Baked{bake_id, res, spp}` |
| 4 | **Principled-v2 parity:** multiscatter GGX (E-tables), F82 tint, IOR level and specular tint, coat, sheen (LTC), EON diffuse roughness. Switch the oracle from `Mix` to the real Principled | Medium. Removes systematic bias against Cycles; unlocks T2 | M | Low | Small LUTs in storage buffers | `SurfaceMaterial.lobes: Option<Lobes{specular_level, specular_tint, coat{w,r,ior,tint,normal}, sheen{w,r,tint}, …}>` + maps |
| 5 | **Transmission and thin-wall + alpha cut-out** (rough dielectric, nested IOR, any-hit alpha) | High for glass, liquids and foliage | M | Med (caustic noise, T-I3 already fails on caustics) | Any-hit in software and ray-query paths | `transmission`, `ior`, `thin_wall`, `alpha_mode` |
| 6 | **Material library + resolver** (`material(oak, worn)`): local index of ambientCG + Poly Haven + MatSynth (tags, condition, physical size, licence); triplanar for UV-less meshes; scale from physical size | High for agent-authored worlds and data diversity | S–M | Low | Disk (4K sets about 50–150 MB each [E]; ship at 1–2K) | `TexRef.projection = {Uv, Triplanar{scale_m}}`; `MaterialSource{Library{id, licence}, Procedural{recipe, seed}, Baked{…}, Generated{model, seed}}` |
| 7 | **Anti-tiling + wear procedurals** (hex-tiling; curvature/AO/height-driven edge wear, dirt and scratch masks; seeded noise and Voronoi) | High for large surfaces and diversity | M | Low | ALU per sample, no memory | `Procedural{kind, params, seed}` layer per map |
| 8 | **Compression + streaming** (BC7/BC5/BC4 blocks decoded in software; KTX2/basisu ingest; tile residency) | None directly; enables scale | M | Med | ≈ 4× memory cut [E] | `ImageRef.format` adds a KTX2 variant |
| 9 | **Validation harness**: per-material FLIP vs Cycles; CMMD/KID vs a real photo set; DMS agreement; one BOP replication | Makes the markers real | S–M | Low | Cycles as oracle via the bridge | none |
| 10 | **Random-walk SSS** (match 5.2 RW mode) | High for skin, marble, wax and leaves only | L | High (variance, parity with Cycles' remap) | CPU first | `subsurface{w, radius, scale, aniso}` |
| 11 | **Displacement**: v1 height → bump/normal in-renderer; v2 bridge returns a displaced dense mesh (Blender adaptive subdivision or Displace modifier, object-space edge length) | Medium (close-ups) | S then M | Med (memory) | v2 is geometry, already supported | `maps.height`; v2 needs no contract change (just a denser mesh) |
| 12 | **Optional AI generators** behind a sidecar: VLMaterial-style procedural synthesis (→ step 3 or 7); StableMaterials / CHORD texture sets when a GPU exists | Diversity at the tail | M | Licence and research-only (note, do not exclude) | GPU for diffusion; CPU possible for small LLMs | `Generated{model, version, seed, prompt}` |

Steps 1–3 deliver "existing `.blend` assets look right with zero know-how". Do step 9 alongside step 1, not after.

---

## 9. Agent-facing design

**Ask in a few words.**

```
material("oak", wear="worn", finish="satin", scale_m=0.25, seed=7) -> MaterialHandle
```

**The resolver works in a fixed order and returns the first hit:**
1. **The `.blend` file's own material** (pass-through, then bake).
2. **Library match.** Match the class to Poly Haven or ambientCG categories and tags; `wear` maps to Poly Haven `attributes.condition`. Ties break deterministically by seed.
3. **Native parametric recipe**, if one exists (wood rings, brick, concrete, painted metal + wear).
4. **Generator**, only when enabled.

**The handle carries:**
- **Appearance:** OpenPBR-subset parameters and maps.
- **Physics:** a `PhysMaterial` from `world/materials.rs`, keyed by the *same class token* (`oak` → 750 kg/m³, μ 0.50, e 0.50).
- **Provenance per field.**
- **A fidelity card:**
  - FLIP of a shader ball against Cycles, for baked or pass-through materials.
  - DMS-predicted class against the intended class, for generated or library materials.

**Linking appearance and physics.**
- Keep **one class taxonomy** that both sides key on. Map the DMS-46 labels onto our 29 classes, and extend the table where DMS has more.
- **Appearance modifiers adjust physics only through declared rules.** For example, `wear=worn` on wood lowers restitution by at most 0.05. Each rule carries `Estimated{reason: "WEAR_RULE"}`; nothing is silently coupled.
- **Mismatch is surfaced.** If a material's name says "steel" but its library class is "plastic", the engine reports `CLASS_CONFLICT` and uses the declared class.

**Reporting approximations.** Reuse `Provenance` and `FrameScene.notes`, with machine codes per material and per map:
- `PASS_THROUGH`
- `BAKED:1024px:16spp:<id>`
- `VIEW_DEPENDENT_DROPPED:LAYER_WEIGHT`
- `SHADER_MIX_AS_PARAM_LERP`
- `DISPLACEMENT_AS_NORMAL`
- `LOBE_IGNORED:subsurface`
- `TEXTURE_DOWNSAMPLED:4096→1024:budget`
- `UV_GENERATED:lscm`
- `TRIPLANAR:scale=0.25m`
- `LIBRARY:polyhaven/oak_veneer_01:CC0`

One summary line per render (`materials: 41 exact, 7 baked, 2 estimated; worst FLIP 0.07 'CarPaint'`) gives the agent a number instead of a screenshot.

---

## 10. What not to build, and what to delegate

**Do not build:**
- A Cycles node VM, OSL, or MaterialX code generation (path E).
- Our own bake engine.
- Ptex or mesh colours.
- Neural texture compression or neural materials.
- Spectral or measured-BRDF rendering, beyond MERL/RGL as unit-test oracles.
- Texture painting.
- True micro-displacement tessellation before v2.
- Volumes for material purposes.
- In-tree diffusion models.
- A `.tx` format of our own.

**Delegate to Blender/Cycles through fixed bridge commands:**
- Node-graph evaluation (`materials.bake`).
- UV generation fallback (Smart UV Project).
- Displacement → dense mesh.
- MikkTSpace tangents.
- The Cycles reference render for per-material FLIP.
- Executing LLM-proposed procedural graphs, sent as declarative node JSON rather than Python, so the "no arbitrary Python" rule holds.

Optionally read Cycles 5.2 `blender_tx/` tiles instead of re-tiling.

---

## 11. Memory candidates (for the main session)

1. Poly Haven's public API returns 874 textures, 1,001 HDRIs and 522 models (2026-12-05). Every texture has physical `dimensions` in mm and `attributes.condition` tags. Source: measured here via `api.polyhaven.com/assets`.
2. The ambientCG API v2 lists 2,047 `Material` assets; v2 is frozen and v3 is recommended. Source: measured here and from the ambientCG docs.
3. Cycles 5.2 LTS ships a texture cache with `.tx` files in `blender_tx/` and `blender --command maketx`. Source: Blender 5.2 release notes.
4. `forma-render`'s BSDF is Cycles' `Mix(Diffuse, Glossy)`, not Principled (no multiscatter, no F82). `shade.rs` drops node-driven inputs to their defaults. Source: code read here.
