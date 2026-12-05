# R15: Generative 3D. How Tripo and its peers work, and what an agent-first engine should take from them

Research date: 2026-12-05. Scope: text/image-to-3D systems (commercial and research) up to late 2026, read for an agent-first Rust modelling engine (modelling language, deterministic physics, own path tracer, headless Blender bridge). The development box has 4 CPU cores and no GPU; a separate GPU machine may be available.

**Evidence legend**
- **[V]**: verified from a primary source I opened: paper, official repo or model card, official docs or API page, or the vendor's own blog or press release. Some [V] items come from full-text passages of the primary page that the search tool returned (arXiv HTML, GitHub README) rather than a full read; these are tables and paragraphs from the source itself, not summaries.
- **[R]**: recalled from memory or taken from a secondary source (news, third-party comparison pages). Treat as unverified.
- **[E]**: my own estimate (arithmetic shown). Not a measurement.
- Recommendations carry **confidence: high / medium / low**.
- "Vendor-reported" means the vendor's own benchmark. Nobody has reproduced it independently.

---

## 0. Executive summary (one page)

**What Tripo is, in plain words.** Tripo (made by VAST) is not one model. It is a chain of separately versioned models behind one API, and each step is billed as its own task:
1. **Geometry generator.** "H-series" (H3.0 → H3.1 → H3.5) is a flow/diffusion model in a learned 3D latent space. Its open ancestors are TripoSG (a rectified-flow transformer over a VecSet SDF latent) and TripoSF/SparseFlex (a sparse-voxel isosurface VAE up to 1024³). It outputs a dense triangle mesh of up to 2 M faces (5 M on H3.5 detailed) [V].
2. **Native-mesh generator.** "P-series" (P1 → P2) is a separate diffusion model that outputs artist-style low-poly meshes directly: up to 50 k triangles or 25 k native quads. P1 is the productised paper *Nexus*: vertices are generated as sparse octree voxels, then connectivity is generated as per-vertex embeddings [V].
3. **Texture model.** Multi-view diffusion, then baked to UV PBR maps (base colour, metallic, roughness, normal). There is an optional "delight" switch that removes lighting baked into the reference image [V].
4. **Post-processors**, each a separate model or endpoint: retopology (quad or triangle), Smart UV, part segmentation plus part completion, auto-rig plus retarget, stylise, format conversion [V].

Open weights exist only for the research ancestors (TripoSR, TripoSG, TripoSF VAE, TripoSplat, AniGen, all MIT). The production H/P models and the texture, rig and retopology models are proprietary [V].

**Five facts that should shape our design**
1. **Every leading system is a pipeline of typed stages: geometry → (low-poly | retopo) → UV → texture/PBR → parts → rig → physics.** Each stage is a separate, separately versioned model, and quality differs a lot between stages. Tripo, Meshy, Rodin and Hunyuan all expose this as separate endpoints with separate prices [V]. Our engine should model generation as typed stages with provenance per layer, not as one "make asset" call.
2. **The core geometry prior is a flow model over a compressed 3D latent.** The latent is either a *VecSet* (unordered set of ~512–4096 tokens; TripoSG, Hunyuan3D 2.x, CLAY) or *sparse voxels* (TRELLIS/TRELLIS.2, SparseFlex, Direct3D-S2). The raw output is a dense, unstructured triangle surface (10⁵–10⁶ faces) with no parts, no semantics and no metric scale. Clean low-poly topology now comes from a *second* family of native-mesh models. These take **3–12 s** per asset (Meshy T2, Tripo P1, MeshFlow) versus **49–1210 s** with a **29–96 %** success range for autoregressive mesh-GPTs [V, Meshy T2 report; competitor-run].
3. **Structure (parts, joints, rig, mass) is still bolted on, and it is weak.**
   - Tripo's `generate_parts` refuses texture or PBR [V].
   - The best part F-scores on hard benchmarks are ~0.69–0.79 (F1@0.05/0.1) [V].
   - Generated part assemblies are almost never physically stable: 0–2 % stable under gravity for X-Part/OmniPart/PartCrafter, against 95 % after physics-aware repair [V, SNAP3D].
   - VLM-based articulated generators predict joints, but the geometry is coarse [V].

   **The engine, not the generator, must own the structure layer**: part hierarchy, joints, collision, mass.
4. **Round-trip latent editing is real but GPU-only.** Encoders are open for TripoSG (VecSet), TRELLIS/TRELLIS.2 (mesh → O-Voxel in <10 s on one CPU, then a sparse VAE), Hunyuan3D-2.1 and SparseFlex [V]. Training-free masked edits keep unedited regions within Chamfer ≈0.005–0.018 on Edit3D-Bench (VoxHammer, VecSet-Edit, EditFlow3D) [V]. An agent can do encode → masked regenerate → decode, but every model involved needs a CUDA GPU (≥8–24 GB).
5. **For an LLM driver, code is a first-class 3D medium, and it is competitive.** Our modelling language is the right primary interface.
   - With multi-turn error feedback, frontier VLMs reach **0.97** Blender-code executability, up from 0.70 single-turn (3DCodeBench) [V].
   - A relational, agent-oriented DSL beats Llama-Mesh (raw-mesh-as-text) and roughly matches TRELLIS on CLIP and VQA (aDSL) [V].
   - Training-free VLM → DSL → deterministic sewing patterns beats trained garment models (NGL) [V].
   - LLMs emitting raw triangles score far lower (Llama-Mesh CLIP 17–23 vs TRELLIS 28–30) [V].

   Neural generators are best used as **leaf-asset priors** (a detailed prop, a texture, a reference shape), wrapped by our DSL that owns structure.

**Hardware reality for us.**
- On 4 CPU cores, only feed-forward LRM-class models (TripoSR, SF3D, SPAR3D) are realistic. They take ~1–5 min per asset [E], at quality far below the state of the art (3D Arena Elo ≈1080–1190 vs ≈1300–1430 for the leaders) [V].
- Any current flow model needs a GPU: 8 GB (TripoSG shape), 10–12 GB (Hunyuan3D-2.1 shape, Pixal3D low-VRAM), ≥24 GB (TRELLIS.2 full PBR; Hunyuan3D-2.1 shape+texture needs 29 GB) [V].
- Hosted APIs cost **$0.20–1.30 per asset** (Tripo), **~$0.30–0.70** (Meshy, credit conversion [R]), **$0.40–1.20** (Rodin via Runware) and **$0.225–0.525** (Hunyuan3D v3 on fal). Latency is **4 s–2.5 min**. Vendors keep outputs for 3–7 days [V].

**Top recommendations (details in §8)**
- Now, CPU-only: a hosted API as the generative prior (Tripo H3.1/H3.5 for hero assets, Tripo P2 or Meshy T2.5 for low-poly), plus our own Rust post-processing and validation. *Confidence: high.*
- With a 24 GB GPU: self-host TRELLIS.2 (MIT) for geometry and PBR, plus TripoSG or Hunyuan3D-2.1 VAE for VecSet round-trip editing. *Confidence: medium.*
- Do not train foundation models, build a mesh tokenizer, or have the LLM emit triangles. *Confidence: high.*

---

## 1. How Tripo works, end to end

### 1.1 Lineage (research → product)

| Year | Name | What it is | Open? | Source |
|---|---|---|---|---|
| 2024-03 | **TripoSR** (with Stability AI) | LRM-style feed-forward reconstruction. DINO ViT (512² input, 16² patches, 12 layers, 768 ch) → 16-layer 1024-ch transformer predicts a **triplane** (32×32×3 tokens upsampled to 64×64×40) → 10-layer NeRF MLP → marching cubes. **<0.5 s on A100, ~6 GB VRAM**. GSO CD 0.111 / F@0.1 0.651. Vertex colours by default; optional texture bake. | MIT, weights + code | [V] [repo](https://github.com/VAST-AI-Research/TripoSR), [report](https://arxiv.org/html/2403.02151v1) |
| 2025-01 | Tripo v2.5 (product) | "Enhanced geometry details and realistic textures"; default API version from 2025-01-23; **retired 2026-12-01** | Proprietary | [V] [changelog](https://docs.tripo3d.ai/get-started/changelog.html), [dev changelog](https://developers.tripo3d.ai/en/docs/changelog) |
| 2025-02/03 | **TripoSG** | Image → shape. **SDF VAE on a VecSet**: 20,480 surface points + normals in; 512/2048 tokens × 64 ch in training; 4096 tokens at inference by extrapolation; 8-layer encoder, 16-layer decoder; SDF + surface-normal + eikonal losses. **Rectified-flow DiT** 21 blocks, hidden 2048, ~1.5 B params (scaled to ~4 B with MoE: 8 experts, top-2, plus 1 shared). Trained on **~2 M curated Objaverse(-XL)+ShapeNet objects**, made watertight via UDF, in ~3 weeks on 160 A100s. VAE reconstruction: F-score 0.999, NC 0.958. **Textureless output**; texture comes from a separate multi-view pipeline. Thin shells are weaker under SDF. | MIT, 1.5 B model + VAE (encoder needs `torch-cluster`), **≥8 GB VRAM** | [V] [repo](https://github.com/VAST-AI-Research/TripoSG), [paper](https://arxiv.org/html/2502.06608) |
| 2025-03 | **TripoSF / SparseFlex** (ICCV 2025) | Sparse-voxel **FlexiCubes** isosurface, only near-surface voxels kept → **open surfaces, interiors, up to 1024³**. VAE: point cloud → shallow PointNet → sparse shifted-window transformer → latent; decoder with two 4× self-pruning upsamplers. "Frustum-aware sectional voxel training" lets rendering loss supervise interiors. The generator is two rectified flows (sparse structure, then SparseFlex latent) on DINOv2 features. Training data ~400 K Objaverse meshes. VAE: Toys4k CD 1.33 / F1 92.3 vs Dora 11.15 / 81.5. Training memory at 1024³ is 55–70 GB. | MIT, **VAE only** (no generator weights), ≥12 GB VRAM at 1024³ | [V] [repo](https://github.com/VAST-AI-Research/TripoSF), [paper](https://arxiv.org/html/2503.21732) |
| 2025-04 | TripoSG-scribble | CFG-distilled, 512-token model for scribble+prompt prototyping | MIT | [V] TripoSG repo |
| 2025-08/09 | **Tripo 3.0 / H3.0** | Vendor: "built on an enhanced iteration of TripoSF (SparseFlex)", "more than 20 billion parameters" across the platform. Standard mode, plus Ultra mode at up to 2 M polys. Pose, symmetry and multiview controls. The changelog says the official release fixed "double-layer surface artifacts … gaps or holes". | Proprietary | [V] [press](https://www.businesswire.com/news/home/20250820723593/en/Tripo-the-Frontrunner-of-3D-AI-Boom-Supercharges-New-Era-in-Content-Creation-with-3.0-Upgrade), [changelog](https://docs.tripo3d.ai/get-started/changelog.html) |
| 2026-02/03 | **H3.1** (`v3.1-20260211`) | High-detail; up to 1.5 M faces (2 M Ultra); ~40 s untextured / ~120 s textured | Proprietary | [V] [model page](https://developers.tripo3d.ai/en/models/v3-1) |
| 2026-03 | **P1.0** (`P1-20260311`) "Smart Mesh" | Native low-poly mesh generator; vendor claims "as little as two seconds", trained on "~50 million high-quality 3D assets". Productises **Nexus** (SIGGRAPH 2026). | Proprietary (paper published) | [V] [press](https://www.prnewswire.com/news-releases/tripo-ai-announces-50-million-in-funding-and-new-models-for-production-ready-3d-generation-302724894.html), [VAST SIGGRAPH page](https://www.tripo3d.ai/research/vast-at-siggraph-2026) |
| 2026-05 | **TripoSplat** (DeG paper) | Image → 3D Gaussians with a controllable Gaussian count; vendor user-study Elo 1137 vs TRELLIS.2 992 and Hunyuan3D-2.1 996 | MIT | [V] [page](https://www.tripo3d.ai/research/triposplat) |
| 2026-04/07 | **AniGen** | Image → shape + skeleton + skinning jointly ("S³ fields") on a TRELLIS backbone | MIT, ~23 GB of checkpoints | [V] [paper](https://arxiv.org/abs/2604.08746), [HF](https://huggingface.co/VAST-AI/AniGen/blob/main/README.md) |
| 2026-08/09 | **P2.0** (`P2-20260801`) | P1 upgrade with **native quads**: ≤50 k tri / ≤25 k quad, up to 4 face-count variants per prompt, "Mesh Edit" (select a region and regenerate it), Smart UV | Proprietary | [V] [model page](https://developers.tripo3d.ai/en/models/p2), [press](https://www.prnewswire.com/news-releases/tripo-ai-releases-latest-model-tripo-p2-0--advancing-ai-3d-generation-with-production-ready-assets-302885481.html) |
| 2026-09 | Texture `v3.5-20260815` | New texture model with `delight` and `texture_quality=fast` | Proprietary | [V] [changelog](https://developers.tripo3d.ai/en/docs/changelog) |
| 2026-10 | Retopology v3.0, Smart UV, Rigging v3.0 | Retopo 500–20 k tri / 500–10 k quad; UV re-unwrap with texture/rig remap; faster humanoid rig | Proprietary | [V] changelog |
| 2026-11 | **H3.5** (`v3.5-20261108`) | Up to 2 M faces, or **5 M** with detailed geometry; input upscaling; "preview pricing" | Proprietary | [V] [model page](https://developers.tripo3d.ai/en/models/v3-5) |

VAST also published other research that maps onto product features. I recall these as VAST work but did not open them: UniRig (auto-rigging), HoloPart (amodal part completion), SAMPart3D (part segmentation), MV-Adapter (multi-view texture), TEXGen (UV-space texture), MIDI (multi-instance scene) [R]. At SIGGRAPH 2026 VAST presented PixTex (pixel-space multi-view texturing, "integrated into our full-stack generation ecosystem") and TopoCap (video → animation on any skeleton topology, with the Mobjaverse dataset: >5,000 skeleton topologies, 2 M frames) [V, [VAST page](https://www.tripo3d.ai/research/vast-at-siggraph-2026)].

### 1.2 The stages, and what is published vs proprietary

| Stage | What it does | How (best evidence) | Published? |
|---|---|---|---|
| Input prep | Background removal; optional image "autofix"/upscale; text → image (via third-party image models, e.g. `seedream`, `banana`, `chat_image`); image → 4 views (`image-to-multiview`, `edit-multiview`) | API docs [V] | Product only |
| Geometry, H-series | Image or multiview (front/left/back/right) → dense mesh up to 2–5 M faces; `geometry_quality=detailed` ("Ultra") | Lineage TripoSG (VecSet SDF flow) → TripoSF (SparseFlex sparse-voxel VAE + two-stage flow). Vendor says 3.0 is "built on" SparseFlex [V]. Exact H3.x architecture **not published**. | Ancestors open; product closed |
| Geometry, P-series | Image/text/multiview → artist-like low-poly tri or quad mesh, 48–50 k faces | **Nexus** (SIGGRAPH 2026): (1) vertices as sparse voxels in an octree, generated coarse→fine by hierarchical diffusion; (2) topology as continuous per-vertex "Spacetime Interval" embeddings generated by a 2 B DiT, then decoded to faces globally. Paper setting: ≤20 k faces in ~60 s on one 24 GB GPU; needs a normal-orientation fix-up pass. Product: "~2 s". | Paper [V] ([arXiv 2607.13563](https://arxiv.org/abs/2607.13563)); product closed |
| Texture / PBR | Multi-view diffusion → bake to UV; maps `base_color, metallic, roughness, normal`; `delight` removes lighting baked into the reference; `texture_alignment` (image vs geometry); quality `fast/standard/detailed/extreme (8K)` | API [V]. Method **not published**; PixTex (SIGGRAPH 2026) is the closest public work [V]. | Closed |
| Low-poly / retopo | `smart_low_poly` (H-series, 500–20 k faces, "complex models may occasionally fail"); `/v3/mesh/decimate` v3.0 retopology (tri 500–20 k, quad 500–10 k, optional `smart_uv`) | API [V]. Method not published. | Closed |
| UV | `/v3/mesh/uv` Smart UV re-unwrap (≤80 k triangles in), remaps existing textures, rig and animation | API [V] | Closed |
| Parts | `generate_parts=true` at generation (untextured only); `/v3/mesh/segment` v2.0 (`v2.0-20260430`); `/v3/mesh/complete` (part completion; "Quick Cap" variant); `/v3/mesh/smartsegment` (image- or model-based) | API [V]. Related public research: SAMPart3D, HoloPart, PartCrafter (from the TripoSG backbone) [R]. | Closed |
| Rig and animation | `/v3/animations/rig-check` (free), `/rig` v2.5 and v3.0 (humanoid quality; `rig_type` incl. `others`; output specs incl. `unity`, `unreal`, `vrm`, `actorcore`), `/retarget` (preset animations) | API [V]. UniRig and AniGen are the public work [V/R]. | Closed |
| Stylise | `/v3/models/stylize`. I recall styles such as lego, voxel, voronoi, minecraft [R]; `gold` and `ancient_bronze` texture styles were added in 2025 [V] | changelog [V] | Closed |
| Refine | `/v3/models/refine` (draft → refined; legacy flow) | endpoint table [V] | Closed |
| Splats | `/v3/generation/image-to-splat` (Splat series) | changelog [V]; TripoSplat open [V] | Open variant exists |
| Convert / export | GLB default; FBX (forced when `quad=true`), OBJ, STL, USDZ etc. via `/v3/models/convert` (options include `pivot_to_center_bottom`, `scale_factor`, `flatten_bottom`, `texture_size`); `export_orientation` ±x/±y; `auto_size` (metres); import returns `normalize_scale` and `normalize_translation` | API [V] | — |

### 1.3 API surface, prices and latency (developer API, Dec 2026; 1 credit = $0.01) [V]

Sources: [pricing](https://developers.tripo3d.ai/en/pricing), [H3.1](https://developers.tripo3d.ai/en/models/v3-1), [H3.5](https://developers.tripo3d.ai/en/models/v3-5), [P2](https://developers.tripo3d.ai/en/models/p2), [image-to-model docs](https://developers.tripo3d.ai/en/docs/generation-image-to-model/standard), [changelog](https://developers.tripo3d.ai/en/docs/changelog), [billing](https://developers.tripo3d.ai/en/docs/billing).

| Task | Model | Price (USD) | Latency (vendor) | Key limits |
|---|---|---|---|---|
| Image → 3D, no texture | H3.1 / H3.5 | 0.20 / 0.30 | ~40 s | tri faces ≤1.5 M (H3.1 std), 2 M Ultra; H3.5 ≤2 M / 5 M |
| Image → 3D, standard PBR texture | H3.1 / H3.5 | 0.30 / 0.40 | ~120 s | + HD texture +0.10, 8K +0.20 |
| Text → 3D | H3.1 / H3.5 | 0.10–0.40 / 0.30–0.60 | ~40–120 s | |
| Detailed (Ultra) geometry | H3.1 / H3.5 | +0.20 / +0.15 | slower | |
| Quad output | H3.1 | +0.05 | | ≤150 k quads; forces FBX |
| Smart low-poly | H3.1 | +0.10 | | 500–20 k tri; 500–10 k quad |
| Generate parts | H3.1 / H3.5 | +0.20 / +0.30 | | **requires texture=false, pbr=false**; parts are triangle meshes |
| Native low-poly | P2 | 1.00 (no tex) to 1.30 (8K tex) | product claim "~2 s" for P1; 12 s median end-to-end measured by a competitor [V, Meshy T2 report] | tri 48–50 k; quad 48–25 k; 5 parallel tasks |
| Retexture | texture v3.5 | 0.10–0.30 | | |
| Retopology | v3.0 tri / quad | 0.35 / 0.40 | | tri 500–20 k, quad 500–10 k |
| Smart UV | | 0.20 | | ≤80 k triangles in |
| Segmentation / Part completion | v2.0 | 0.40 / 0.50 (Quick Cap 0.30) | | |
| Auto-rig / retarget | v2.5 / v3.0 | 0.25 / 0.10 per animation | | rig-check free; GLB/FBX/OBJ/STL in |
| Data retention | — | — | — | **Outputs expire after 7 days** (from 2026-12-01); `task_id` chaining fails afterwards |

Determinism: `model_seed` ("the same seed and input produce the same mesh") and `texture_seed` exist [V]. Vary only the texture by keeping `model_seed` fixed.

### 1.4 Known failure modes (evidence-weighted)

| Failure | Evidence |
|---|---|
| **Back sides / unseen regions hallucinated** | Inherent to single-image conditioning. Tripo offers multiview input and image → multiview to mitigate it [V API]. SPAR3D exists specifically "to improve the backside" [V]. |
| **Thin structures / thin shells** | TripoSG paper: SDF is worse for thin shells [V]. SparseFlex was introduced partly for open surfaces (cloth, leaves) [V]. |
| **Double-layer surfaces, gaps, holes** | Named as fixed in H3.0's official release, so they occurred in beta [V]. Sparse-voxel decoders (TRELLIS.2, SparseFlex) intentionally output open and non-manifold surfaces [V]. Hi3D reports only 17 % slice success for TRELLIS.2 meshes (vendor-reported) [R, news]. |
| **Topology** | H-series output is dense iso-surface triangles. Clean topology needs P-series, smart_low_poly or retopology. `smart_low_poly` "complex models may occasionally fail" [V]. |
| **Baked lighting** | The existence of `delight` (default **false** on implicit texture versions) shows shading from the reference image is baked into albedo by default [V]. |
| **Texture seams / blur** | Motivated PixTex ("long-standing seam misalignment and blurry artifacts" in multi-view texturing) [V]. |
| **Scale** | Outputs are normalised (unit-box) unless `auto_size=true` ("metres") [V]. There is no published accuracy for auto_size. |
| **Orientation** | `orientation`, `export_orientation` (+x default forward) parameters [V]. Expect axis conversion to our convention. |
| **Parts vs texture conflict** | `generate_parts` is incompatible with texture, PBR, quad and smart_low_poly [V]. |
| **Physics-invalid part assemblies** | Generic to part generators: interpenetration in 25–32 % of part pairs, 0–2 % stable under gravity [V, SNAP3D, §4]. |

### 1.5 Open Tripo-family weights and what they need

| Model | Licence | VRAM (official) | GPU time (official) | CPU-only? |
|---|---|---|---|---|
| TripoSR | MIT | ~6 GB | <0.5 s A100 | Yes. Repo has a CPU path (`torchmcubes` CPU fallback). **Est. ~1–3 min/asset on 4 cores** [E]. |
| TripoSG 1.5 B | MIT | ≥8 GB | not reported in paper [V] | Not practical. **Est. ≥1 h/asset** [E]: ~1.5 B params × 2 FLOP × 2048 tokens × 2 (CFG) ≈ 12 TFLOP/step × ~50 steps ≈ 0.6 PFLOP; at ~0.2 TFLOP/s achieved on 4 cores ≈ 50 min, before VAE decoding. |
| TripoSG-scribble (512 tok, CFG-distilled) | MIT | <8 GB [R] | — | Marginal. Est. ~5–15 min [E]. |
| TripoSF VAE (1024³) | MIT | ≥12 GB | — | No (sparse CUDA ops) [R] |
| TripoSplat | MIT | not checked | — | Not checked |
| AniGen | MIT | not stated; ~23 GB checkpoints | 19 s end-to-end (GPU unspecified) [V] | No (TRELLIS stack, CUDA) [R] |

---

## 2. The peers: comparison

### 2.1 Architecture and data

| System | Representation / latent | Generator | Training data | Output |
|---|---|---|---|---|
| **TripoSG** | VecSet SDF, 2048 tok × 64 ch (4096 at inference) [V] | Rectified-flow DiT 1.5 B (4 B MoE variant) [V] | ~2 M curated Objaverse-XL + ShapeNet [V] | Untextured watertight mesh |
| **TripoSF** | Sparse FlexiCubes voxels, 1024³ [V] | Two-stage rectified flow (sparse structure → latent) [V] | ~400 K Objaverse [V] | Mesh incl. open surfaces |
| **Hunyuan3D 2.0** | VecSet ShapeVAE [R] | Flow DiT 1.1 B; 2mini 0.6 B; Turbo/Fast distilled [R] | not checked | Mesh + RGB texture (Paint 2.0) |
| **Hunyuan3D 2.1** | VecSet (VAE encoder released) [V repo news] | Flow DiT 3.3 B (shape); Paint 2 B (PBR) [V] | not checked | Mesh + PBR (albedo/metallic/roughness) |
| Hunyuan3D 2.5 | "LATTICE" shape model, up to 10 B, 1024 res [R, secondary] | — | — | Hosted only |
| Hunyuan3D 3.0 / 3.1 | 1536³, "3.6 B voxels"; 3.1 up to 8 input views [R, secondary] | — | — | Hosted only (Tencent Cloud, fal) |
| Hunyuan3D-Omni | 2.1 backbone + unified control encoder: point cloud, voxel, bbox, skeleton pose [V] | Flow DiT 3.3 B [V] | — | Mesh |
| Hunyuan3D-Part | P3-SAM (native 3D promptable segmentation) + X-Part (bbox/semantic-guided part generation) [V] | — | — | Separate part meshes; open release is a "light version" [V] |
| Hunyuan3D-PolyGen | Autoregressive mesh model (BPT lineage) [R] | AR transformer | — | Hosted only |
| **TRELLIS** (MS, CVPR 2025) | **SLat**: sparse voxels (64³ [R]) with local latents from aggregated multi-view DINOv2 features [V abstract / R detail] | Two rectified flows, up to 2 B [V] | 500 K objects [V] | Decoders to 3D Gaussians, radiance field, mesh [V] |
| **TRELLIS.2** (MS, CVPR 2026) | **O-Voxel**: per active voxel, a dual vertex + 3 edge-intersection flags + split weight (shape) and 6 PBR channels (base colour 3, metallic, roughness, opacity). SC-VAE with 16× downsampling → **~9.6 K tokens for a textured 1024³ asset** [V] | 3 flow DiTs × ~1.3 B (≈4 B total), DINOv3-L conditioning [V] | ~800 K assets (Objaverse-XL, ABO, HSSD, TexVerse) [V] | Mesh + PBR incl. opacity; open, non-manifold, enclosed surfaces [V] |
| **CLAY → Rodin Gen-1** (SIGGRAPH 2024) | VecSet multi-resolution VAE [R] | 1.5 B DiT + material diffusion [R] | ~527 K Objaverse [R] | Mesh + PBR |
| **Rodin Gen-2 / 2.5** (Hyper3D) | "10 B parameter … built on the BANG architecture" [V, Runware docs]; internal latent not published | — | — | Quad or raw tri, ≤1 M (Gen-2) / ≤2 M (Gen-2.5) faces, PBR or Shaded, up to 12 K textures (HighPack), T/A-pose, bbox constraint, BANG part split (1–12 levels) [V] |
| **Meshy 6 / 7.1 / 7.5** | Not published | — | — | Dense mesh up to ~10 M faces at `4k` (2048³/4096³ "Ultra" passes), PBR up to 8K, remesh to quad or tri [V] |
| **Meshy T2 / T2.5** | **Vertex-set mesh VAE** extending SpaceMesh: unquantised coordinates; vertices + edges + winding decoded jointly [V] | Two-stage flow: voxel scaffold → per-vertex latent tokens [V] | not stated | Triangle-only artist meshes, 100–15 k (T2) / 100–30 k (T2.5) faces; T2 keeps parts separate [V] |
| **SF3D** (Stability) | Triplane (TripoSR-derived) [V] | Feed-forward | not checked | UV-unwrapped mesh, de-lit albedo, roughness and metallic params; optional tri or quad remesh [V] |
| **SPAR3D** | Point-cloud diffusion → triplane LRM [V] | Diffusion (points) + feed-forward | not checked | Mesh + materials; **editable intermediate point cloud** [V] |
| **Direct3D-S2** | Sparse SDF volume, unified sparse VAE, 1024³; Spatial Sparse Attention [V] | DiT | public datasets [V] | Mesh |
| **Pixal3D** (TencentARC, 2026) | Direct3D-S2 backbone; **pixel-aligned** back-projected DINOv2 features instead of cross-attention; native multi-view [V] | DiT (4 flows) [V via Sprint3D] | not checked | Mesh up to 1536³; textured GLB in Sprint3D pipeline |
| **Sparc3D → Hi3D v1.0** (open 2026-10) | Sparse cubes + sparse conv VAE [R] | Two flow transformers (~3.7 GB files) [R, news] | not checked | Geometry only; **refiner** of a coarse mesh to ≤1536³ [R] |
| **CraftsMan3D** | VecSet latent + normal-based refiner [R] | DiT | not checked | Mesh |
| **Step1X-3D** | Perceiver VAE → TSDF, sharp-edge sampling [V] | VAE-DiT + SD-XL-based multi-view texture [V] | **2 M** curated from >5 M [V] | Watertight mesh + texture |
| **Hi3DGen** | TRELLIS-derived, "normal bridging" [V] | Flow | — | Geometry |
| **3DTopia-XL** | PrimX primitive tokens [R] | DiT | — | PBR mesh |
| **UniLat3D** (CVPR 2026 Findings) | One latent for geometry + appearance; single stage [V] | Flow | — | 3DGS or mesh decoders [V] |
| **SAM 3D Objects** (Meta, 2025-11) | Not checked | — | Data engine with human feedback [V] | Shape + texture + **layout/pose of multiple objects in a scene**; Gaussian splat and mesh export [V] |
| **Idol** (2026-10) | Not disclosed | Diffusion (50 steps) [R] | not disclosed | Up to 1,048,576 Gaussians (.ply) [R] |

### 2.2 Practical: weights, licence, hardware, quality

| System | Open weights / licence | VRAM | Time per asset | Strengths | Failure modes / caveats | Best published numbers |
|---|---|---|---|---|---|---|
| TripoSR | Yes, MIT [V] | ~6 GB [V] | <0.5 s A100 [V] | Fast, CPU path | Blurry, vertex colour only, weak backs | GSO F@0.1 0.651 [V]; 3D Arena ~1080–1101 [V] |
| TripoSG | Yes, MIT [V] | ≥8 GB [V] | not reported | Sharp watertight SDF geometry | No texture; thin shells | Normal-FID 3.36 (own) [V]; ULIP-I 0.1225 / Uni3D-I 0.3129 (in Hunyuan table) [V]; Arena 1265 [V] |
| Hunyuan3D 2.1 | Yes, Tencent Community Licence (**excludes EU, UK, South Korea**; 1 M MAU cap; no training other models on outputs) [V licence tag / R terms] | 10 GB shape, 21 GB paint, 29 GB both [V] | not published | Best open geometry+PBR pair in 2025; texture-only mode | Heavy texture stage | ULIP-I 0.1395, Uni3D-I 0.3213 (best in own table) [V]; Paint CLIP-FID 24.78 [V]; Arena 1271–1304 [V] |
| Hunyuan3D 2.0 / 2mini | Yes, same licence [V] | 6 GB shape, 16 GB total [V] | turbo variants distilled [R] | Small, fast | Older | Arena 1284–1310 [V] |
| Hunyuan3D 3.x | No (hosted) [R] | — | — | 1536³; up to 8 views | Closed | none independent |
| TRELLIS | Yes, MIT [V] | ≥16 GB [R] | ~10–20 s [R] | Multiple decoders; local editing | 64³ structure limits detail | Arena 1302–1332; TRELLIS-3DGS 1398–1417 [V] |
| TRELLIS.2-4B | Yes, MIT (nvdiffrast/nvdiffrec separate) [V] | **≥24 GB**, Linux, CUDA [V] | 3 s / 17 s / 60 s at 512³/1024³/1536³ on H100 [V]; ~113 s end-to-end incl. post-processing, cut to ~17 s by Sprint3D [V] | PBR incl. opacity; arbitrary topology; fast mesh ↔ O-Voxel | Non-watertight output; low 3D Arena rank | Own user study 66.5 % preference [V]; ULIP-2 0.477, Uni3D 0.436 [V]; **Arena 1128–1171 (18th–20th)** [V] |
| Rodin Gen-2 / 2.5 | No | — | ~2 m 19 s typical (Runware) [V] | Quad mode, parts (BANG), T/A pose, bbox | Closed; no arena entry | none independent |
| Meshy 7.x / 6 | No | — | 75 s (7.1 mesh), 90 s (6), 40 s texture [V] | 8K PBR, 4096³ ultra | Closed; 3-day retention | Arena: Meshy-6 1346–1366, Meshy-7 1326–1334 [V] |
| Meshy T2 / T2.5 | No | — | 4 s / 15 s [V] | Native artist mesh; T2 parts | Triangles only | Own benchmark: retopo CD 0.020, 3 s, 100 % success [V, vendor] |
| SF3D | Yes, gated; Stability Community Licence [R] | 6 GB [V] | ~0.5 s [R] | UV + de-lit + material params; quad remesh; CPU path [V] | Single-view backs | Arena 1176–1186 [V] |
| SPAR3D | Yes, gated, same [R] | 10.5 GB (7 GB low-VRAM) [V] | ~1 s [R] | Editable point cloud fixes backs [V] | CPU "really slow" [V] | Arena 1113–1145 [V] |
| Direct3D-S2 | Yes, MIT [V] | not checked | not checked | 1024³ with 8 GPUs to train | — | ULIP-I 0.1134 in Hunyuan's table [V] |
| Pixal3D | Yes, MIT (third-party parts excluded; EU gate per Sprint3D note) [V/R] | ~18 GB; 10–12 GB low-VRAM [V] | 133 s released pipeline; 4.05 s with Sprint3D distillation on H200 [V] | Best input-image fidelity; native multi-view | Slicing 7 % (Hi3D's claim) [R] | Toys4K normal IoU 93.6 vs 83.3 (Hunyuan 2.1) [V]; Arena 1254–1266 [V] |
| Hi3D v1.0 (Sparc3D) | Yes, custom licence (branding; >200 k MAU needs separate licence) [R] | Validated on 96 GB H20; offload mode [R] | — | 1536³ detail; 90 % slice success (vendor) | Needs a coarse mesh first; geometry only | vendor-only [R] |
| Step1X-3D | Yes, **Apache-2.0** [V] | not checked | — | Full training code + 800 K asset UIDs [V] | — | ULIP-I 0.1183 [V] |
| Hi3DGen | Yes, MIT [V] | ~TRELLIS | — | Normal-bridged detail | — | Arena 1206 [V] |
| UniLat3D | Yes, Apache-2.0 [V] | ~TRELLIS | — | Single stage | Mesh decoder weaker | Arena mesh 1029–1109, 3DGS 1254–1280 [V] |
| 3DTopia-XL | Yes [R] | — | — | PBR primitives | Low quality | Arena 939–953 (last) [V] |
| SAM 3D Objects | Yes, SAM Licence (gated) [V] | not checked | — | Real cluttered photos, multi-object layout | Splat-first output | Arena 1268–1285 [V] |
| CraftsMan3D | Yes [R] | — | — | — | — | ULIP-I 0.1296 [V] |

### 2.3 Benchmarks and how much to trust them

- **3D Arena** (HF Space, human pairwise votes, Elo from 1200; 114 k votes on 2026-11-21) [V: [snapshot pages](https://www.benchmarkalmanac.com/benchmarks/3d-arena/), [Papers-with-Code mirror](https://paperswithcode.co/benchmark/3d-arena-iso3d-living)]. The two scrapes differ by ~20 Elo (Dec 4 vs Nov 21).
  - Top: PicGen3D 1415–1429, TRELLIS-3DGS 1398–1417, Meshy-6 1346–1366, 404_GEN 1334–1344.
  - Mid-table: Hunyuan3D-2/2.1 ≈1271–1310, TripoSG 1265.
  - TRELLIS.2-4B ≈1128–1171.
  - **Current Tripo, Rodin and Hunyuan 3.x are not entered.**
  - It judges looks in a viewer and mixes splats with meshes. It says nothing about topology, UVs or rig.
- **Point-cloud/text alignment** (ULIP-2, Uni3D) is what Hunyuan, TRELLIS.2 and Pixal3D report. The differences are tiny: Uni3D-I 0.29–0.32 across 7 models [V Hunyuan table]. These metrics barely separate models.
- **Geometry vs GT** (Toys4K, GSO: Chamfer, F-score, normal IoU) is more meaningful for single-view fidelity. Pixal3D's Toys4K table: normal-render IoU TRELLIS 79.5, TripoSG 73.5, Hunyuan3D-2.1 83.3, Direct3D-S2 74.2, Pixal3D 93.6 [V].
- **Conflict:** TRELLIS.2's own user study gives it 66.5 % preference vs Hunyuan3D-2.1 13.3 % [V], but 3D Arena ranks it far below Hunyuan3D-2.1 (1128 vs 1271) [V]. TripoSplat's study likewise ranks TRELLIS.2 ≈ Hunyuan 2.1 (992 vs 996) [V]. Treat every vendor table as advocacy.

---

## 3. Mesh as tokens and artist-like topology

**Why these models exist.** Iso-surface generators (all of §2) output dense, irregular triangles with no edge loops. Artists and engines want compact meshes (10²–10⁴ faces), edge flow that deforms well under skinning, quads, and separate parts. Mesh-native models learn topology from artist-made meshes.

### 3.1 Autoregressive ("mesh-GPT") line

| Model | Max faces | Coord. quantisation | Quads | Conditioning | Notes | Src |
|---|---|---|---|---|---|---|
| MeshGPT (2024) | ~800 | 7-bit-ish learned VQ | No | class | First mesh-GPT | [R] |
| MeshAnything v1 | 800 | 128 | No | point cloud / shape | Retopology of a dense mesh | [R] |
| MeshAnything V2 | **1,600** ("doubles") | 512 [R] | No | point cloud | Adjacent Mesh Tokenization ≈ halves sequence length | [V] [arXiv](https://arxiv.org/abs/2408.02555) |
| MeshXL | 800 | — | No | text/image/pc | 125 M–1.3 B | [R] |
| EdgeRunner (NVIDIA) | 4,000 | 512 | No | pc / image | Compact edge-traversal tokens | [R] |
| **BPT** (Tencent) | **>8 k** | block-patch | No | pc / image | Blocked & Patchified Tokenization, ~75 % shorter sequences; basis of Hunyuan PolyGen [R] | [V] [arXiv](https://arxiv.org/abs/2411.07025) |
| **Meshtron** (NVIDIA) | **64 k** | **1024** | quad-like option | point cloud | Hourglass transformer, truncated-sequence training, sliding-window inference | [V] [arXiv](https://arxiv.org/abs/2412.09548) |
| DeepMesh | tens of k [R] | — | No | pc / image | **RL (DPO) for human preference**; 28.7 % success, 636 s median in a third-party run | [V abstract] [arXiv](https://arxiv.org/abs/2503.15265) |
| LLaMA-Mesh (NVIDIA) | small (OBJ as plain text, limited by context) [R] | integer text | No | text, in an LLM | Conversational mesh gen; quality well below 3D-native (aDSL table: CLIP 17–23 vs TRELLIS 28–30) | [V] [arXiv](https://arxiv.org/abs/2411.09595) |
| QuadGPT (Tencent, 2025/26) | — | — | **Native quad + tri mixed** | point cloud | Unified tri/quad tokens + topology-aware RL (tDPO) | [V] [arXiv](https://arxiv.org/abs/2509.21420) |
| TreeMeshGPT, Mesh Silksong, FastMesh, ARMesh, VertexRegen, MeshRFT | ≤ several k | — | — | pc | Silksong 49.6 % success, 1210 s; ARMesh / VertexRegen ~15 min for 5 k faces | [V via Meshy T2 & MeshOctave tables] |

### 3.2 Non-autoregressive native-mesh line (2025–26), now the product standard

| Model | Method | Faces | Speed | Src |
|---|---|---|---|---|
| **MeshFlow** (Meta, CVPR 2026) | Mesh VAE (contrastive) + rectified-flow transformer; vertices and edges in parallel | — | "~1 second", "18× faster than the fastest AR" (paper); 94 s in Meshy's third-party pipeline | [V] [paper](https://openaccess.thecvf.com/content/CVPR2026/papers/Li_MeshFlow_Efficient_Artistic_Mesh_Generation_via_MeshVAE_and_Flow-based_Diffusion_CVPR_2026_paper.pdf) |
| **Nexus → Tripo P1/P2** | Octree vertex diffusion + "spacetime interval" topology embeddings (~|F|/2 tokens vs ~9|F| for AR) | 500–20 k (paper), 50 k tri / 25 k quad (P2) | ~60 s on 24 GB (paper); "~2 s" (product) | [V] |
| **Meshy T2** | Near-lossless vertex-set VAE + two-stage flow | 100–15 k | 3 s retopo, 6 s image→mesh | [V] [arXiv](https://arxiv.org/abs/2607.28675) |
| TaoFlowForge (2026-09) | Cascaded flow: vertices then affinity-based connectivity + normals | — | — | [V abstract] |
| MeshOctave (2026-09) | Discrete diffusion over dyadic split-and-rewire scales | — | ~90 s for 10 scales, largely independent of face count | [V abstract] |

**Head-to-head (Meshy T2 technical report: vendor-run, 115 assets, ~4 k faces)** [V, [arXiv 2607.28675](https://arxiv.org/abs/2607.28675)]

| Method | Retopo CD↓ | Non-manifold↓ | Tri→quad ratio↑ | Time (s) | Success |
|---|---|---|---|---|---|
| Meshy T2 | 0.020 | 0.14 | 70.1 % | 3 | 100 % |
| MeshAnything V2 | 0.037 | 69.6 | 75.0 % | 49 | 100 % |
| BPT | 0.061 | 39.0 | 60.9 % | 210 | 95.7 % |
| FastMesh | 0.049 | 17,235 | 17.4 % | 80 | 100 % |
| DeepMesh | 0.453 | 233 | 80.8 % | 636 | **28.7 %** |
| Mesh Silksong | 0.309 | 19,823 | 45.7 % | 1210 | **49.6 %** |

Image → mesh FD(DINOv2): Meshy T2 2312 vs **Tripo P1 2442** (12 s) vs MeshFlow 2577 [V]. Caveat: Meshy ran this and built the ground truth from its own Meshy 6 outputs.

### 3.3 Retopology used in products and tools

| Tool | Type | Notes | Src |
|---|---|---|---|
| Instant Field-Aligned Meshes (Jakob 2015) | Classical quad remesh | Used by SF3D/SPAR3D `--remesh_option quad`; CPU | [V SF3D README] |
| Botsch–Kobbelt isotropic remeshing | Classical tri remesh | SF3D `triangle` option; CPU | [V] |
| QuadriFlow | Classical quad | In Blender (Remesh → QuadriFlow) | [R] |
| Quad Remesher (Exoside) | Commercial quad | Common in artist pipelines | [R] |
| Tripo Retopology v3.0 | Neural/proprietary | tri 500–20 k, quad 500–10 k, $0.35/0.40 | [V] |
| Meshy Remesh | Proprietary | quad-dominant or tri, 100–300 k faces, 5 credits | [V] |
| Rodin Quad mode | Proprietary | presets 4 k/8 k/18 k/50 k quads; custom 1 k–200 k | [V] |
| Hunyuan3D v3 LowPoly (fal) | Proprietary | `polygon_type` triangle or quadrilateral | [V] |

---

## 4. Part-aware and structured generation

"Parts" means different things:
- **Semantic** parts (leg, seat, wheel; named and labelled).
- **Geometric** parts (connected components, convex-ish pieces, or user-boxed regions; unlabeled).
- **Amodal** parts (the hidden geometry of a part is completed, not just cut out of the surface).

| Method | Kind of part | Separate meshes? | Watertight/complete? | Hierarchy | Control | Open | Src |
|---|---|---|---|---|---|---|---|
| **PartCrafter** (NeurIPS 2025, TripoSG backbone) | Geometric, count given | Yes, jointly generated | Yes (SDF) | Flat | number of parts | Yes | [R]; metrics [V via others] |
| **PartPacker** (NeurIPS 2025) | Geometric; parts packed into **two complementary volumes** | Yes (connected components) | Yes | Flat | none | Yes | [R] |
| **OmniPart** (SIGGRAPH Asia 2025) | Semantic via 2D masks → AR bbox planning → part synthesis (TRELLIS) | Yes | Mostly | Flat | 2D masks | Yes | [R] |
| **HoloPart** (VAST) | Amodal completion of segmented surface patches | Yes | Yes (completes hidden geometry) | Flat | segmentation in | Yes | [R] |
| **BANG** (Deemos, SIGGRAPH 2025) → Rodin "Bang" API | Geometric, via "generative exploded dynamics"; 1–12 split levels; text-guided | Yes | Yes | Implicit levels | split strength, text | Product | [V API] / [R method] |
| **AutoPartGen** | Autoregressive part-by-part | Yes | Yes | Flat | — | ? | [R] |
| **PartField** (NVIDIA) | Feed-forward part **feature field**; hierarchical clustering | Labels only (segmentation) | n/a | **Hierarchical** (cluster tree) | cluster count | Yes | [R] |
| **SAMPart3D** (VAST) | Zero-shot multi-granularity segmentation via 2D distillation | Labels only | n/a | Multi-granularity | scale | Yes | [R] |
| **Find3D** | Open-vocabulary text-queried segmentation | Labels only | n/a | — | text | Yes | [R] |
| **P3-SAM + X-Part** (Hunyuan3D-Part) | P3-SAM: native 3D promptable segmentation; X-Part: bbox + semantic-feature-guided part generation | Yes | Yes | Flat | points/boxes | Yes (light version) | [V] [repo](https://github.com/Tencent-Hunyuan/Hunyuan3D-Part) |
| Tripo `generate_parts` / segment + complete | Product segmentation + completion | Yes | Completion endpoint | — | — | Closed | [V] |
| **KaiNinja** (2026-09) | TRELLIS.2 extended with a dual-volume O-Voxel; parts = connected components; **trained partly on LLM-agent-authored part data** | Yes | Non-watertight (O-Voxel) | Flat | none | ? | [V] [arXiv](https://arxiv.org/abs/2609.15659) |
| **SCULPT** (2026) | Subtractive: iteratively split one part off the whole in a structured latent | Yes | — | Sequence | image | ? | [V] [arXiv](https://arxiv.org/html/2608.13541) |
| **Seg3DParts** (2026-09) | Segmentation-grounded; 200 K-object / 1 M-part dataset | Yes | — | Flat | 2D masks | ? | [V] [arXiv](https://arxiv.org/html/2609.36918v1) |
| **FlexPart** (2026-10) | Points, boxes or masks as part conditions | Yes | — | Flat | mixed | code | [V] [arXiv](https://arxiv.org/abs/2610.31671) |
| **SNAP3D** (2026-09) | Physics-guided post-process: removes interpenetration, builds a contact graph, adds connectors | Yes | Yes | Contact graph | — | ? | [V] [arXiv](https://arxiv.org/abs/2609.13146) |

**Numbers** [V]

- KaiNinja table, 986 objects; part metrics Hungarian-matched:

  | Method | F1_W@0.05 | mIoU_P | F1_P@0.05 |
  |---|---|---|---|
  | Hunyuan3D-2.1 + X-Part | 0.814 | 0.489 | 0.597 |
  | OmniPart | 0.769 | 0.456 | 0.518 |
  | PartPacker | 0.749 | 0.449 | 0.492 |
  | AutoPartGen | 0.771 | 0.466 | 0.535 |
  | KaiNinja | 0.919 | 0.521 | 0.692 |

- **Physics (SNAP3D):**

  | Method | Stable under gravity | Falls | Interpenetrating part pairs |
  |---|---|---|---|
  | X-Part | **0 %** | 64 % | 31.8 % |
  | OmniPart | 2 % | 55 % | 30.4 % |
  | PartCrafter | 1 % | 89 % | 24.9 % |
  | SNAP3D | 95 % | 3 % | 0.5 % |

- Seg3DParts vs OmniPart on PartObjectNet part F@0.1: 0.774 vs 0.565.

**Implication.** No generator gives a labelled part *hierarchy* with joints and contacts as first-class output. Parts come out as a flat list of meshes, often interpenetrating, and fail a gravity test without repair. The engine has to supply: the hierarchy, contact and joint graph, interpenetration resolution, and a simulation check.

---

## 5. Beyond geometry: the other layers

### 5.1 PBR materials and de-lighting

| System | What it produces | Notes | Src |
|---|---|---|---|
| Tripo texture v3.5 | base colour, metallic, roughness, normal; `delight`; up to 8K | Default `delight=false` unless v3.5 is set explicitly | [V] |
| Hunyuan3D-Paint 2.1 (2 B) | albedo + metallic + roughness via multi-view PBR diffusion; texture-only on any mesh | CLIP-FID 24.78, CMMD 2.191, CLIP-I 0.9207 vs Hunyuan 2.0 26.44 / 2.318 / 0.8893; needs 21 GB | [V] |
| TRELLIS.2 material stage | base colour, metallic, roughness, **opacity** in O-Voxels; can texture a given mesh | Material reconstruction 38.9 dB PSNR / 0.033 LPIPS | [V] |
| SF3D | UV unwrap + de-lit albedo + global metallic/roughness | Feed-forward, 6 GB | [V] |
| Meshy texture models | Meshy 7 (PBR, ≤8K, 1–4 refs), N1 (2K base colour only, few seams), 6-Lite | 20–40 s | [V] |
| Rodin | PBR or "Shaded" (baked lighting) or both | — | [V] |
| MaterialMVP, Material Anything, TEXGen (UV-space diffusion), MV-Adapter (multi-view adapter), Meta 3D TextureGen / AssetGen 2, PixTex | Research PBR/texture generators | Not opened | [R]; PixTex [V mention] |

Practical point: "PBR" from these systems means glTF metallic-roughness maps. **No system outputs IOR, transmission, subsurface, anisotropy or spectral data**, except TRELLIS.2's opacity [V for TRELLIS.2 / R for absence elsewhere]. For our path tracer, everything beyond metallic-roughness must come from our own material library (picked by an LLM/VLM from part semantics).

### 5.2 Auto-rigging and skinning

AniGen table (ArticulationXL, 1 K test shapes) [V, [arXiv 2604.08746](https://arxiv.org/abs/2604.08746)]:

| Pipeline | Joint-to-joint CD↓ | Gromov–Wasserstein↓ | Skin KL↓ | Time (s) |
|---|---|---|---|---|
| TRELLIS* + UniRig | 0.205 | 0.397 | 5.90 | 146 |
| TRELLIS* + Anymate | 0.179 | 0.349 | 4.22 | 19 |
| TRELLIS* + Puppeteer | 0.245 | 0.326 | 4.14 | 36 |
| TRELLIS* + RigAnything | 0.273 | 0.383 | 6.45 | 127 |
| **AniGen** (joint generation) | **0.174** | **0.286** | **2.92** | 19 |
| *GT mesh + Anymate (upper-bound reference)* | 0.169 | 0.368 | 4.39 | — |

- UniRig (VAST + Tsinghua, SIGGRAPH 2025: AR skeleton tokens + bone–point attention skinning), RigAnything, MagicArticulate (ArticulationXL, 33 K rigged Objaverse-XL shapes), Puppeteer and Anymate are all open research [R / V dataset size].
- AniGen limitation slide: "no explicit joint limits or physical properties yet" [V].
- Products: Tripo rig v3.0 (humanoid-focused; others at v2.5) [V]; Meshy rigging covers humanoid or quadruped only, 5 credits [V].

### 5.3 Articulated objects (joints) and physical properties

PhysX-Anything table (PhysX-Mobility test set) [V, [arXiv 2511.13648](https://arxiv.org/html/2511.13648)]:

| Method | CD↓ | F-score↑ | Abs. scale error↓ | Kinematics (VLM)↑ |
|---|---|---|---|---|
| URDFormer | 48.44 | 43.81 | – | 0.31 |
| Articulate-Anything | 17.01 | 67.35 | – | 0.65 |
| PhysXGen | 14.55 | 76.3 | 43.44 | 0.71 |
| **PhysX-Anything** | 14.43 | 77.50 | **0.30** | 0.83 |

- **PhysX-3D / PhysXNet** (NeurIPS 2025): 26 K objects annotated for absolute scale, material, affordance, kinematics and function description. **PhysXGen** is a dual-branch model on a pretrained 3D structure space [V abstract; 26 K from survey].
- **PhysX-Anything** (CVPR 2026):
  - A VLM outputs a JSON tree: parts with material, density, Young's modulus and Poisson ratio, plus joint groups of type free, slide, revolute, point-rotate, rotate+slide or fixed, with axes and ranges.
  - Geometry is a coarse **32³ voxel index list** (193× token compression); a decoder refines it.
  - Exports **URDF / MJCF**.
  - Training data: 33 K assets, 47 categories.
  - Caveat: "deformable components are not stable in MuJoCo" [V repo].
- **SIMART** (2026-03): an MLLM decomposes an *existing* monolithic mesh into parts and outputs URDF with joint limits, density and friction. Uses a sparse 3D VQ-VAE with 70 % fewer tokens than dense voxels. Reported best on PartNet-Mobility and on AIGC meshes (Hunyuan 3.1 outputs) [V abstract].
- Also: URDF-Anything(+) (NeurIPS 2026), SINGAPO, ArtFormer, Infinite Mobility (procedural) [R / survey listing V]. Survey: [arXiv 2604.26509](https://arxiv.org/html/2604.26509v4).

Pattern: **VLM emits a structured spec (JSON/URDF), and the geometry decoder is secondary.** This matches our architecture: the LLM writes our modelling language, and the engine fills in physics.

### 5.4 Layered humans and garments

- **Bodies:** SMPL-X remains the parametric standard [R]. Meta **SAM 3D Body** gives single-image body mesh recovery aligned with SAM 3D Objects [V repo mention].
- **Garments as sewing patterns** (the structurally right representation for a physics engine):

  | Method | Approach | Panel IoU / Stitch acc | Simulation success | Src |
  |---|---|---|---|---|
  | GarmentCode (2023) | Parametric pattern programs + simulator | — | — | [R] |
  | ChatGarment | Fine-tuned VLM → GarmentCode JSON | IoU 0.864 | 97.9 % | [V via GarmentWeaver] |
  | AIpparel | Multimodal pattern model | IoU 0.834 | 73.9 % | [V] |
  | Design2GarmentCode | LMM → pattern-making program | IoU 0.852 | 87.1 % | [V] |
  | GarmentGPT (ICLR 2026) | Discrete pattern tokens in a VLM | Panel acc 95.6 %, stitch 81.8 % | — | [V] |
  | GarmentWeaver (2026-08) | Schema-aware structured synthesis | IoU 0.869 | 98.3 % | [V] [arXiv](https://arxiv.org/abs/2608.30550) |
  | **NGL** (2026) | **Training-free**: GPT-5 → "Natural Garment Language" DSL → deterministic sewing patterns; **multi-layer outfits** | Dress4D CD 1.75 vs ChatGarment 3.99; 0 % failure | — | [V] [arXiv](https://arxiv.org/abs/2602.20700) |

  NGL is the clearest evidence that a **well-designed DSL plus a frontier LLM beats trained specialist models**. That is the pattern our engine already follows.
- **Hair strands:** not researched in depth here (HairStep, Gaussian-hair lines) [R].

### 5.5 Scene level

- SAM 3D Objects recovers multiple objects with pose and layout from one image [V].
- Nexus scales to 20 k-face multi-object scenes in ~60 s [V].
- HunyuanWorld 1.0 (open, 2025-07) and VAST "Project Eden" (world models) exist [V mentions].
- For our engine, scenes are better composed by the agent: layout in the DSL, with generated leaf assets placed by it.

---

## 6. Latent spaces: editing, encoding, retrieval

### 6.1 What the latents look like

| Family | Concrete latent | Ordered? | Local edit possible? | Systems |
|---|---|---|---|---|
| **Triplane** | 3 × 64×64×40 feature planes → MLP | Spatial | Weak | TripoSR, SF3D, SPAR3D [V] |
| **VecSet** (3DShape2VecSet lineage) | Unordered set of N tokens (TripoSG: 2048 × 64 ch) decoded by cross-attention to query points → SDF or occupancy | Unordered, but token subsets govern regions [V, VecSet-Edit] | Yes (token selection, VecSet-Edit) | TripoSG, Hunyuan3D 2.x, CLAY, CraftsMan, Step1X-3D [V/R] |
| **Sparse structured voxels** | Active voxels at 64³ (TRELLIS) with per-voxel latents; O-Voxel at 1024³ → ~9.6 K tokens of ~32 ch [V / channel count inferred]; SparseFlex; sparse SDF (Direct3D-S2) | Spatial | **Yes, naturally masked** (VoxHammer, Nano3D, EditFlow3D) | TRELLIS, TRELLIS.2, TripoSF, Direct3D-S2, Pixal3D, UniLat3D, AniGen [V] |
| **Mesh tokens** | Discrete face/vertex sequences (AR) or per-vertex continuous latents (MeshFlow, Meshy T2, Nexus) | Sequence or set | Region regen (Tripo P2 "Mesh Edit") [V press] | §3 |
| **Primitive tokens** | PrimX (3DTopia-XL) | Set | Per-primitive | [R] |
| **VLM text/voxel-index tokens** | 32³ occupied-index runs as text (PhysX-Anything) | Sequence | Via LLM editing | [V] |

### 6.2 Encode → edit → decode (round-trip) support

| Model | Encoder released? | Round-trip quality / cost | Src |
|---|---|---|---|
| TripoSG VAE | Yes (uncomment encoder + `torch-cluster`) | CD 0.006, PSNR 31.9 on Edit3D-Bench, **~100 s** encode+decode | [V repo; VecSet-Edit table] |
| Hunyuan3D 2.1 | Yes ("VAE encoder" released 2025-06) | not checked | [V repo news] |
| TRELLIS / TRELLIS.2 | Yes. Mesh → O-Voxel **<10 s on one CPU**, O-Voxel → mesh <100 ms CUDA, then SC-VAE | Material recon 38.9 dB | [V] |
| SparseFlex VAE | Yes (point cloud → latent → 1024³ mesh) | Toys4k CD 1.33 / F1 92.3 | [V] |
| SAM 3D Objects | Encoder weights released 2026-06-01 | — | [V] |
| UniLat3D | Encoder released | — | [V] |
| Closed products (Tripo, Meshy, Rodin, Hunyuan 3.x) | No latent access; "import model" plus re-texture, re-topo and segment endpoints only. Tripo P2 "Mesh Edit" regenerates a selected region. | — | [V] |

### 6.3 Editing methods (Edit3D-Bench: 300 samples; unedited-region CD↓, masked PSNR↑) [V]

| Method | Backbone | Needs mask? | CD (unedited) | PSNR (M) | Time |
|---|---|---|---|---|---|
| VoxHammer | TRELLIS (inversion + latent/KV replacement) | 3D box | 0.012 (own) / 0.018 (VecSet-Edit's run) | 41.7 (own) / 27.1 | ~600 s |
| Nano3D (ICLR 2026) | TRELLIS + FlowEdit + Voxel/SLat-merge | **No** (optional) | 0.007 (EditFlow3D's run) | 30.5 | — |
| VecSet-Edit | TripoSG VecSet token selection | 2D mask only | 0.011 | 29.6 | ~200 s |
| Vinedresser3D | Agentic: MLLM localises the edit, then inversion-based inpainting | No | 0.018 | 28.7 | — |
| EditFlow3D (2026-08) | TRELLIS / TRELLIS.2; VLM builds the mask and guide image | Auto | **0.005** | **39.3** | — |
| InpaintSLat | Initial-noise optimisation in SLat | mask | — | — | — |
| Hunyuan3D-Omni | Control signals: bbox, skeleton pose, point cloud, voxel | n/a (conditioning) | — | — | 10 GB |

Note how much numbers move with who runs the benchmark (VoxHammer PSNR 41.7 self-reported vs 27.1 in another paper).

### 6.4 Embeddings for retrieval and similarity

- **Uni3D** (scaled 3D ViT up to ~1 B params, aligned to CLIP), **OpenShape**, **ULIP-2**, **Point-BERT** (pretraining), **Duoduo CLIP** (multi-view CLIP) are open shape–text–image embedders [R]. ULIP-2 and Uni3D are de-facto generation metrics (Hunyuan, TRELLIS.2, Pixal3D tables) [V].
- Generator latents (VecSet, SLat) are **not** good retrieval embeddings: they are high-dimensional, unordered or spatial, and not semantically aligned [R/E]. Use a CLIP-aligned 3D encoder, or simply CLIP/SigLIP on multi-view renders, which needs nothing new.
- CPU feasibility: running a CLIP/SigLIP image encoder on 4–8 renders per asset is cheap on CPU (seconds) [E]. Uni3D-scale point encoders on CPU would take seconds to tens of seconds [E].

---

## 7. Feasibility for us

### 7.1 (a) CPU-only (4 cores, shared and loaded)

| Option | Size | Expected time / asset | Quality | Verdict |
|---|---|---|---|---|
| TripoSR (MIT) | Backbone ~ViT-B + 16×1024 transformer (a few hundred M params [E]) | **~1–3 min** [E]: forward ≈ tens of GFLOP (seconds); marching cubes at 256³ = 16.8 M MLP queries × ~80 kFLOP ≈ 1.3 TFLOP ≈ 10–60 s | Arena ~1080–1101 | Draft or placeholder only |
| SF3D (gated, Stability Community Licence [R]) | TripoSR-class + UV/bake | **~1–5 min** [E]; repo says CPU auto-fallback [V] | Arena 1176–1186; UV + de-lit + materials | Best CPU option for usable textured drafts |
| SPAR3D | + point diffusion | "really slow" on CPU (official) [V]; est. 5–15 min [E] | Arena 1113–1145 | Not worth it |
| TripoSG / Hunyuan3D-2mini (distilled) | 0.6–1.5 B DiT + VecSet decoder | est. 10–60+ min [E] | Arena 1265–1310 | Impractical |
| TRELLIS / TRELLIS.2 / Pixal3D / Hi3D | Sparse CUDA kernels, flash-attn | **Not runnable** (CUDA-only dependencies) [V READMEs] | — | No |
| CPU-friendly *tools* that matter | mesh → O-Voxel (<10 s), Instant Meshes / QuadriFlow, xatlas, CoACD, meshoptimizer, manifold | seconds–minutes | — | **Yes: build the post-processing on CPU** |

### 7.2 (b) GPU tiers (official figures unless marked)

| VRAM | What fits (single asset, sequential stages) |
|---|---|
| **8 GB** | TripoSR (6), SF3D (6), SPAR3D low-VRAM (7), **TripoSG shape (≥8)**, Hunyuan3D-2 shape (6), Idol splats (7.2 peak [R]) |
| **12 GB** | + Hunyuan3D-2.1 shape (10), **Hunyuan3D-Omni (10)**, Pixal3D low-VRAM 1024³ (10–12), TripoSF VAE 1024³ (≥12), SPAR3D default (10.5) |
| **16 GB** | + Hunyuan3D-2 shape+texture (16 total), TRELLIS v1 (≥16 [R]) |
| **24 GB** | + **TRELLIS.2-4B** (≥24, full PBR), Hunyuan3D-2.1 Paint (21; shape then paint sequentially = 29 at once, so offload is needed), Pixal3D standard (~18), Nexus-class (paper: 24 GB), AniGen (est. ~16–24 [E]), VoxHammer / Nano3D / EditFlow3D (TRELLIS-based) [E] |
| 48–96 GB | Hi3D v1.0 full 1536 ladder (validated on 96 GB) [R], training or fine-tuning anything |

Speed on a 24 GB consumer GPU (e.g. RTX 4090) is roughly 2–3× slower than H100 [E; Idol's table shows 19.1 s on a 4090 vs 6.7 s on an H100, R]. So TRELLIS.2 1024³ ≈ 35–50 s + post-processing [E].

### 7.3 (c) Hosted APIs

| Provider | Price / asset | Latency | Formats | Topology / parts / rig | Retention | Src |
|---|---|---|---|---|---|---|
| **Tripo** H3.1 / H3.5 | $0.20–0.60 (+ add-ons) | ~40 s geometry, ~120 s textured | GLB, FBX, OBJ, STL, USDZ… | quad +$0.05, low-poly +$0.10, parts +$0.20/0.30, rig $0.25, retopo $0.35/0.40, segment $0.40, complete $0.50 | **7 days** | [V] |
| **Tripo** P2 | $1.00–1.30 | "~2 s" P1 claim; 12 s measured end-to-end | FBX (quad) / GLB | native quad ≤25 k | 7 days | [V] |
| **Meshy** 7.5 / 7.1 / 6 | 20–35 credits; Pro ≈ $0.02/credit → **≈$0.40–0.70** [R] | 75–90 s mesh + 40 s texture | GLB etc.; up to 8K PBR | quad remesh, rig (humanoid/quadruped) 5 cr | **3 days** | [V] [docs](https://docs.meshy.ai/en/api/pricing), [retention](https://docs.meshy.ai/api/v2/asset-retention.md) |
| **Meshy** T2 / T2.5 | 15 credits textured (≈$0.30 [R]) | 4 s / 15 s mesh | GLB | tri-only artist mesh; T2 separate parts | 3 days | [V] |
| **Rodin Gen-2 / 2.5** | 0.5 credit base (native); $0.40 std / $1.20 HighPack via Runware | ~2–8 min | GLB, FBX, OBJ, USDZ, STL | Quad or raw; BANG parts 0.5 credit; T/A pose; bbox | **7 days**; API needs Business plan | [V] [docs](https://docs.hyper3d.ai/en/api-specification/rodin-gen2), [site](https://hyper3d.ai/features/api), [Runware](https://runware.ai/docs/models/hyper3d-rodin-gen-2.md) |
| **Hunyuan3D v3** (fal) | $0.225 geometry, $0.375 textured, $0.45 LowPoly; +$0.15 each for PBR / multi-view / face count | "seconds" (unquantified) | GLB | tri or quad low-poly; 40 k–1.5 M faces | fal terms (not checked) | [V] [fal](https://fal.ai/models/fal-ai/hunyuan3d-v3/image-to-3d/llms.txt) |
| **TRELLIS.2** (fal) | $0.25 / 0.30 / 0.35 (512/1024/1536) | — | GLB | — | — | [R, search summary of fal pages] |

Data terms: all three vendors delete outputs after 3–7 days, so **we must store our own copies**. I did not verify whether uploads are used for training (Tripo, Meshy, Rodin ToS not read) → open question.

### 7.4 (d) Post-processing every generated asset needs before physics and path tracing

| Issue | What generators give | What to do (CPU, in Rust or via the Blender bridge) | Evidence |
|---|---|---|---|
| **Metric scale** | Unit-box normalised (Tripo unless `auto_size`; TRELLIS.2/Hi3D "unit radius") | Agent supplies real dimensions in the DSL, or a VLM estimates them (PhysX-Anything shows VLM scale error drops from 43.4 to 0.30); store `normalize_scale` / translation | [V] |
| **Up-axis / forward** | glTF +Y up; Tripo `export_orientation` default +x forward | Canonicalise once at import; record the transform | [V] |
| **Watertightness** | SDF/VecSet models: closed, but inner shells and double layers possible; sparse-voxel models: **open / non-manifold by design**; Hi3D claims TRELLIS.2 slices 17 % | Check closedness, manifoldness and self-intersection. Repair with winding-number / voxel remesh (Step1X-3D ships a depth-test + winding-number watertight script [V]) or manifold boolean union | [V/R] |
| **Collision proxies** | None | Convex decomposition (CoACD / V-HACD), primitive fitting for simple parts; per-part hulls | [R] |
| **Part separation** | Fused single mesh (most); flat parts (Tripo/Rodin/Meshy T2) | Connected components → part graph; segmentation API or P3-SAM/PartField; resolve interpenetration (25–32 % of part pairs interpenetrate) | [V] |
| **Mass / inertia** | None (except PhysX-* density) | Volume × density from a material assignment (LLM picks the material per part); needs watertight parts | [V for PhysX], [E] |
| **Joints** | None (except PhysX-Anything / SIMART URDF) | Agent declares joints in the DSL; optionally seed from a SIMART/PhysX-Anything-style spec | [V] |
| **Stability test** | Not checked by anyone except SNAP3D | Run our deterministic physics: settle under gravity, measure falls and shift | [V SNAP3D protocol] |
| **UVs / texture** | Generated UVs often fragmented; atlas seams | xatlas re-unwrap and rebake; Tripo Smart UV | [V Tripo] |
| **Baked lighting** | Albedo contains shading unless de-lit | Request delight (Tripo v3.5, SF3D); detect via albedo luminance variance vs normal; never feed a "Shaded" material to the path tracer | [V] |
| **Material model** | glTF metallic-roughness (+ opacity in TRELLIS.2) | Map to our BSDF; add IOR, transmission and SSS from the material library; sRGB vs linear per map; normal map convention (glTF tangent space) | [R] |
| **Face count / LODs** | 10⁵–10⁶ faces (H-series), 10³–5×10⁴ (P/T2) | QEM simplification (meshoptimizer), LOD chain; prefer native low-poly for physics proxies | [R] |
| **Provenance** | Model, version, seed available (Tripo `model_seed`, task IDs) | Store {provider, model version, seed, params, input hash, timestamp} per layer, because vendors retire versions (Tripo v2.5 retired 2026-12-01) | [V] |

---

## 8. Recommendations for an agent-first engine

### 8.1 Which generative prior at each hardware tier

| Tier | Adopt | Use it for | Confidence |
|---|---|---|---|
| **CPU-only (today)** | **Hosted API behind a provider-neutral adapter.** Primary: Tripo (best coverage of stages in one API: H3.1/H3.5 dense + PBR, P2 native quads, parts, retopo, UV, rig; $0.20–1.30; 7-day retention). Secondary: Meshy T2.5/7.5 (fastest low-poly, 4–15 s), or Hunyuan3D v3 via fal (cheapest textured, $0.375). | Leaf assets the DSL cannot model well (organic, ornate, characters), and PBR textures for DSL-built geometry | **High** |
| CPU-only, offline fallback | SF3D (or TripoSR, MIT, if licence purity matters) | Placeholder or draft only, ~1–5 min [E] | Medium |
| **8–12 GB GPU** | TripoSG (MIT, VecSet; encoder available → round-trip and VecSet-Edit) + Hunyuan3D-Omni / 2.1 shape for bbox, skeleton and point-cloud-conditioned generation (licence excludes EU/UK/KR) | Shape generation with constraints from our DSL (bbox = DSL bounds; skeleton = DSL rig) | Medium |
| **24 GB GPU** | **TRELLIS.2-4B (MIT)** for geometry + PBR (+ Sprint3D post-processing speed-up); TRELLIS-family editors (EditFlow3D / Nano3D / VoxHammer) for masked regeneration; AniGen for rigged creatures; Pixal3D when image fidelity matters | Self-hosted full pipeline, encode → edit → decode loops, texturing DSL-built meshes (TRELLIS.2 texture-from-shape) | Medium |
| Any tier | Our own DSL remains the **primary** medium. Generators are called *from* it as `generate_leaf(prompt/image, bounds, budget, style)` | — | **High** |

### 8.2 What to build around the generator

1. **Layered asset schema** (system of record). Asset → Part tree → {mesh (exact or generated), material (library ref + generated maps), collider, mass properties, joints, rig}. Each layer carries `provenance` (`authored_dsl | generated:<provider>/<model>@<version>#seed | derived:<tool>`), `confidence`, and `missing_reasons`. Same discipline as our exact vs best-effort split elsewhere. *High.*
2. **Generation-as-pipeline adapters** with typed stages (geometry, lowpoly, uv, texture, parts, rig) and a per-provider capability matrix. Example: Tripo `generate_parts` excludes texture, so run parts first, then texture per part via retexture. *High.*
3. **Rust post-processing and validation** (§7.4): canonical axis and scale, manifold/watertight check and repair, connected components → parts, interpenetration resolution, convex decomposition, mass from material density, LODs, de-light check. Plus a **gravity-settle test in our physics engine** as an acceptance gate (SNAP3D protocol: % stable, % falls, shift). *High.*
4. **Agent-visible critique loop.** Render generated assets with our path tracer from 4–6 views, then score with a VLM and with CLIP/SigLIP vs the prompt. This mirrors the evidence that multi-turn feedback lifts executability from 0.70 to 0.97 (3DCodeBench). *High.*
5. **Constraint pass-through.** Send DSL-known constraints to generators that accept them: Rodin `boundingBox` and T/A pose, Hunyuan-Omni bbox/skeleton/points, Tripo multiview views, face budgets. This keeps generated leaves consistent with agent-authored structure. *Medium.*
6. **Retrieval cache.** Store every generated asset with CLIP/SigLIP embeddings of renders (CPU-cheap) for reuse and dedup before paying for generation. *Medium.*
7. **Material library + LLM assignment.** Map part semantics to physically specified materials (density, friction, restitution, IOR, roughness) rather than trusting generated metallic/roughness for physics or optics. *High.*

### 8.3 What not to build

- **Do not train or fine-tune a 3D foundation model.** Training budgets run 160 A100s × 3 weeks (TripoSG) to 32 A100s (Nexus topology stage) on 0.4–50 M assets. Not plausible for a personal tool. *High.*
- **Do not have the LLM emit triangles or a mesh token stream** (Llama-Mesh-style). It is measurably worse than both code and 3D-native generators. *High.*
- **Do not build an autoregressive mesh tokenizer / retopology model.** Native-mesh flow models (P2, T2.5, MeshFlow) already beat AR on speed (3–12 s vs 49–1210 s) and reliability. Use classical CPU remeshers (Instant Meshes / QuadriFlow) for offline quad needs. *High.*
- **Do not rely on generator "parts" as physics bodies without the validation gate.** *High.*
- **Do not depend on vendor storage or version pinning** (3–7-day retention; model retirements). *High.*

---

## 9. Markers to beat (numbers from the literature)

| Dimension | Marker | Source |
|---|---|---|
| Image → textured mesh speed (GPU) | TRELLIS.2: 3 s / 17 s / 60 s at 512³/1024³/1536³ (H100, networks only); 16.9 s end-to-end with rebuilt post-processing; Sprint3D/Pixal3D 4.05 s (H200, 1 M faces + 4K texture) | [V] |
| Image → low-poly artist mesh | Meshy T2 6 s, Tripo P1 12 s (measured), "~2 s" (claimed); ~4 k faces | [V] |
| Retopology quality | CD 0.020, non-manifold 0.14, 70 % tri→quad, 3 s, 100 % success (Meshy T2, vendor) | [V] |
| AR mesh reliability floor | DeepMesh 28.7 %, Mesh Silksong 49.6 % success | [V] |
| Single-view geometry (Toys4K normal-render IoU) | Pixal3D 93.6; Hunyuan3D-2.1 83.3; TRELLIS 79.5 | [V] |
| Shape–image alignment | ULIP-I 0.1395 / Uni3D-I 0.3213 (Hunyuan3D-2.1 table); TRELLIS.2 ULIP-2 0.477 / Uni3D 0.436 (own protocol) | [V] |
| Human preference | 3D Arena top ≈1415–1429 Elo (PicGen3D); best open mesh ≈1300 (TRELLIS, Hunyuan3D-2) | [V] |
| Texture quality | Hunyuan3D-Paint 2.1: CLIP-FID 24.78, CMMD 2.191, CLIP-I 0.9207, LPIPS 0.1211 | [V] |
| VAE round-trip | TripoSG: F-score 0.999, NC 0.958; encode+decode CD 0.006, ~100 s | [V] |
| Local edit preservation | Unedited CD 0.005 / masked PSNR 39.3 (EditFlow3D on TRELLIS.2, Edit3D-Bench oracle mask) | [V] |
| Part decomposition | Part F1@0.05 0.692, mIoU 0.521 (KaiNinja, 986 objs); best X-Part pairing 0.597 | [V] |
| Physical validity of parts | 95 % stable, 0.5 % interpenetrating pairs (SNAP3D) vs 0–2 % stable baseline | [V] |
| Rig quality | Skin KL 2.92, GW 0.286, 19 s (AniGen); post-hoc UniRig KL 5.90, 146 s | [V] |
| Articulation + physics | Abs. scale error 0.30; kinematics VLM score 0.83 (PhysX-Anything) | [V] |
| Garments | Simulation success 98.3 % (GarmentWeaver); training-free NGL Dress4D CD 1.75, 0 % failure | [V] |
| LLM code → 3D | Executability 0.97 with multi-turn feedback (3DCodeBench, frontier models); aDSL Objaverse CLIP 29.07 vs TRELLIS 27.67, success 1.00 | [V] |
| Image → CAD program | Best image-conditioned frontier VLM IoU 0.306 (Claude Opus 4.7) vs mesh-to-CAD CADFit 0.895 (CADBench) | [V] |
| Cost | $0.10 (Tripo H3.1 text, untextured) to $1.30 (P2 8K) per asset; Meshy T2 ≈$0.30 [R conversion]; fal Hunyuan v3 $0.375 textured | [V] |

---

## 10. Open questions / unverified

1. **H-series architecture.** Tripo says 3.0 is "built on an enhanced iteration of TripoSF/SparseFlex" and quotes ">20 B parameters" for the platform. H3.1 and H3.5 internals, parameter counts and training data are unpublished. "~50 M assets" is a press figure for P1 only. [V claim / unverifiable]
2. **P1 latency:** "~2 s" (vendor) vs 12 s median end-to-end in a competitor's benchmark. Probably measured differently (network only vs end-to-end incl. queue). Unresolved.
3. **CPU timings** for TripoSR, SF3D and TripoSG on 4 cores are my FLOP estimates [E]. A 10-minute benchmark on the dev box would settle them (if the shared machine allows; not run per instructions).
4. **Hunyuan3D 2.5 / 3.0 / 3.1 specs** (LATTICE 10 B, 1536³, "3.6 B voxels", 8 views) come only from secondary pages and press [R]. No primary technical doc was opened for 3.x.
5. **Meshy USD per credit** (~$0.02 on Pro: $20 for 1,000 credits) is from search summaries of Meshy pricing pages [R]; API credit-pack prices may differ.
6. **TRELLIS.2 on fal pricing** is from a search summary [R].
7. **Licences of SF3D/SPAR3D** (Stability Community Licence, revenue cap) and **CraftsMan3D** were not opened [R]. Hunyuan's territory exclusion (EU/UK/KR) is from secondary pages plus the HF `eu_disallowed` tag [R].
8. **Data use of uploads** (are inputs or outputs used to train vendor models?) was not checked for Tripo, Meshy or Rodin.
9. **TRELLIS.2 quality conflict:** its own paper (66.5 % preference) vs 3D Arena (≈1128–1171, below TRELLIS v1) vs TripoSplat study (≈ Hunyuan 2.1). Arena vote counts for newer entries are small.
10. **Benchmarks run by competitors** (Meshy T2 report includes Tripo P1; Hi3D's slicing rates; Idol's tables) are not independently reproduced.
11. **Tripo `auto_size` accuracy**, rig success rate and segmentation accuracy: no published numbers.
12. **VAST research attributions** recalled but not opened: UniRig, HoloPart, SAMPart3D, MV-Adapter, TEXGen, MIDI [R].
13. Details recalled for the AR mesh line (MeshGPT/MeshXL/EdgeRunner face limits, DeepMesh max faces, Llama-Mesh face limit) are [R]. Meshtron 64 k, BPT 8 k and MeshAnything V2 2× are [V].
14. VRAM for AniGen, PhysX-Anything, VoxHammer, Nano3D and EditFlow3D is not stated in what I read; the 16–24 GB tier placement is an estimate [E].

---

### Key primary sources (opened)
- Tripo: [developer changelog](https://developers.tripo3d.ai/en/docs/changelog), [pricing](https://developers.tripo3d.ai/en/pricing), [image-to-model H-series](https://developers.tripo3d.ai/en/docs/generation-image-to-model/standard), [H3.5](https://developers.tripo3d.ai/en/models/v3-5), [P2](https://developers.tripo3d.ai/en/models/p2), [VAST SIGGRAPH 2026](https://www.tripo3d.ai/research/vast-at-siggraph-2026), [TripoSplat](https://www.tripo3d.ai/research/triposplat), [TripoSR](https://github.com/VAST-AI-Research/TripoSR), [TripoSG](https://github.com/VAST-AI-Research/TripoSG) / [paper](https://arxiv.org/html/2502.06608), [TripoSF](https://github.com/VAST-AI-Research/TripoSF) / [paper](https://arxiv.org/html/2503.21732), [Nexus](https://arxiv.org/abs/2607.13563), [AniGen](https://arxiv.org/abs/2604.08746)
- Peers: [Hunyuan3D-2.1](https://github.com/Tencent-Hunyuan/Hunyuan3D-2.1), [Hunyuan3D-Part](https://github.com/Tencent-Hunyuan/Hunyuan3D-Part), [Hunyuan3D-Omni](https://huggingface.co/tencent/Hunyuan3D-Omni), [TRELLIS.2](https://github.com/microsoft/TRELLIS.2) / [paper](https://arxiv.org/html/2512.14692v1), [TRELLIS](https://arxiv.org/abs/2412.01506), [SF3D](https://github.com/Stability-AI/stable-fast-3d), [SPAR3D](https://github.com/Stability-AI/stable-point-aware-3d), [Direct3D-S2](https://github.com/DreamTechAI/Direct3D-S2), [Step1X-3D](https://github.com/stepfun-ai/Step1X-3D), [Hi3DGen](https://github.com/Stable-X/Hi3DGen), [UniLat3D](https://github.com/UniLat3D/UniLat3D), [SAM 3D Objects](https://github.com/facebookresearch/sam-3d-objects), [Pixal3D](https://arxiv.org/abs/2605.10922), [Sprint3D](https://github.com/AlayaLab/sprint3d), [Meshy docs](https://docs.meshy.ai/en/api/image-to-3d), [Meshy models](https://docs.meshy.ai/api/v2/models.md), [Meshy T2](https://arxiv.org/abs/2607.28675), [Rodin Gen-2 API](https://docs.hyper3d.ai/en/api-specification/rodin-gen2)
- Mesh / parts / edit / physics / garments / code: [MeshFlow](https://openaccess.thecvf.com/content/CVPR2026/papers/Li_MeshFlow_Efficient_Artistic_Mesh_Generation_via_MeshVAE_and_Flow-based_Diffusion_CVPR_2026_paper.pdf), [Meshtron](https://arxiv.org/abs/2412.09548), [BPT](https://arxiv.org/abs/2411.07025), [QuadGPT](https://arxiv.org/abs/2509.21420), [KaiNinja](https://arxiv.org/abs/2609.15659), [SNAP3D](https://arxiv.org/abs/2609.13146), [SCULPT](https://arxiv.org/html/2608.13541), [VoxHammer](https://arxiv.org/html/2508.19247), [Nano3D](https://arxiv.org/html/2510.15019), [VecSet-Edit](https://arxiv.org/html/2602.04349), [EditFlow3D](https://arxiv.org/html/2608.03179), [PhysX-Anything](https://arxiv.org/html/2511.13648), [SIMART](https://arxiv.org/abs/2603.23386), [NGL](https://arxiv.org/abs/2602.20700), [GarmentWeaver](https://arxiv.org/abs/2608.30550), [3DCodeBench](https://arxiv.org/html/2606.01057v1), [aDSL agentic 3D](https://arxiv.org/html/2608.17975), [CADBench](https://arxiv.org/abs/2605.10873), [LL3M](https://arxiv.org/html/2508.08228)
