# R21 — Figures: which body model the engine should create people from

Research date: 2026-12-05. **[P]** = published or measured, with source and date. **[M]** =
measured on this machine by me on that date. **[I]** = my inference; treat it as a hypothesis.

## 1. Question

The engine must create a rigged, skinned, dense human from a one-line description, natively in
Rust, deterministic, with anthropometry an agent can read as numbers. The body model decides
realism, licence, how much control we have over measurable dimensions, and whether a rig is
valid by construction. Candidates: the MakeHuman asset family (as read by MPFB and Anny),
SMPL-family models, Anny itself, MetaHuman, and learned generators.

## 2. Evidence per candidate

### MakeHuman asset family (hm08 base mesh, targets, skeleton, weights)

- Licence: every asset file (`base.obj`, `.target`, `.mhskel`, weights) carries the header
  "explicitly released as CC0 in september 2020" [P, file headers at tag `v1.2.0`, read
  2026-12-05]. Code (MakeHuman, MPFB) is AGPL/GPL — we read formats, not code.
- Access [M]: the 1.2.0 asset files are served by the public git host without sign-up; the
  1.3.2 PyPI wheel ships all 1,280 targets in one `targets.npz`. The separate *system assets*
  pack (clothes, hair, skin textures, proxies) was **not reachable** from this machine: its
  repository is not public under the name the 1.2 downloader uses, and the community file
  server returned HTTP 503 (2026-12-05). This decides §8 of the brief (clothes and hair) below.
- Mesh [M]: body group 13,380 vertices and **13,378 faces, all quads** (Catmull–Clark ready);
  plus helper geometry fitted to the body — tights (2,650 quads), skirt (684), hair cap,
  eyes, teeth, tongue, eyelashes — and 124 eight-vertex "joint cubes" whose centroids define
  joint centres, so joints move with every morph.
- Rig [M]: default skeleton 163 bones including 3 phalanges × 5 fingers, metacarpals, toes
  (2–3 bones each), jaw, tongue, eyes and facial bones. Weights cover all 19,158 vertices,
  up to **8 influences** per vertex, and are **not normalised** (row sums 0.479–1.0002).
- Parameters: macro variables (gender, age 1–90 y, muscle, weight, height, proportions,
  three ethnic blends) mixed by piecewise-linear corner weights over 72 universal, 144 height
  and 108 proportion targets, plus 40 `measure-*` targets (shoulder distance, upper-arm and
  leg lengths, hip/waist/chest girths) and ~900 local shape targets [M, target list].
- Realism: hand-sculpted (by Manuel Bastioni et al.), not learned from scans; good quad
  topology with a complete face, hands and feet; skin detail comes from textures [I].

### Anny (NAVER LABS Europe)

- "Human Mesh Modeling for Anny Body", arXiv 2511.03589 (Nov 2025) [P]: a differentiable,
  scan-free body model **built on the MakeHuman assets**, phenotype parameters calibrated
  against WHO population statistics, all ages. Code Apache-2.0; MakeHuman-derived assets CC0;
  an optional SMPL-X-topology pack is non-commercial [P, PyPI `anny` 0.6.2 page, 2026-12].
- PyTorch only; the wheel (47.7 MB) bundles the MPFB2 data (base mesh, gzipped targets,
  several skeletons with weights) [M].
- Conclusion [I]: Anny validates the asset choice (a peer group chose the same data for a
  modern parametric model) but adds a Python/PyTorch runtime we must not depend on. What it
  contributes conceptually — calibration of macro parameters to population statistics — we
  replace with an explicit least-squares solve on *measured* anthropometry (§4).

### SMPL / SMPL-X / STAR

- SMPL-X: 10,475 vertices, 54 joints, learned from scans; download needs registration and the
  licence is academic, non-commercial; commercial use via a separate licence [P,
  smpl-x.is.tue.mpg.de model licence, read 2026-12-05]. STAR shares the licensing model [I].
- Shape is PCA betas — not anthropometric; triangle mesh (no quads); no clothes or hair; no
  finger phalanx weights curated for animation in Blender. Decisive? No — realism of the
  body surface is better, but the gate excludes it for an open engine. **Out.**

### MetaHuman

- Since June 2025 Epic's licence allows use of MetaHuman characters outside Unreal (CG
  Channel, 2025-06-04) [P], but a studio blog (2026-03) disputes how far that goes [P,
  conflicting]. Creation needs the Unreal Editor/Creator UI: **not headless**, not
  deterministic from parameters, no Rust path. **Out** as an engine model; usable only as a
  hand-made referee asset.

### Learned generators (text/image → avatar)

- Text-to-avatar diffusion pipelines produce textured meshes in GPU-minutes, without a rig
  valid by construction, without measurable anthropometric control, and with licences tied to
  their training data [I from R15]. Not a body model; possibly a later *detail* layer
  (wrinkles, skin micro-geometry) on top of a parametric body (next slice).

## 3. Comparison

| Criterion | MakeHuman family | Anny | SMPL-X | MetaHuman | Learned |
|---|---|---|---|---|---|
| Licence / access | CC0, no sign-up | Apache + CC0 (+NC pack) | NC, sign-up | EULA, editor | varies |
| Headless, native Rust | yes (text formats) | PyTorch | numpy/torch | no | GPU |
| Realism (surface) | good, sculpted | same mesh | best (scans) | best | variable |
| Parameter coverage | macro + 40 measures + ~900 local | macro calibrated | 10–300 betas | UI sliders | text |
| Anthropometric control | via our solve | WHO-calibrated | indirect | no | no |
| Rig | 163 bones, fingers, toes, face | several | 54 joints | full face rig | none |
| Hands / face | yes / bones + expression targets | yes | yes | best | weak |
| Clothes / hair | fitting format (`.mhclo`); pack unreachable today | no | no | yes | baked |
| Density | 13.4k quads → CC | same | 10k tris | high | variable |

## 4. Decision

**MakeHuman asset family, read natively in Rust** [confidence high]. It is the only candidate
that is open without sign-up, quad-based, already rigged to fingers and toes, and parametric in
ways that map to measurements. Concretely:

1. Fetch the CC0 files by sha256 from tag `v1.2.0` (base mesh, default skeleton and weights,
   modifier definitions, the adult macro targets and the 40 `measure-*` targets).
2. Our parameters are **measurable targets** (stature, mass, biacromial and hip breadth, crotch
   height, upper-arm length…), never raw sliders. The solver maps them to macro values and
   measure weights by damped Gauss–Newton on our own measurements of the morphed mesh, with a
   prior toward the population mean, and reports the residual.
3. Measurement definitions follow ANSUR II (2012, public 2017; 4,082 men, 1,986 women; 93
   measures) [P, Open Design Lab dataset page, read 2026-12-05]; the survey CSVs are
   fetched by sha256, never committed, and are the referee for the population test.
4. Mass = Σ segment volume × segment density (Dempster 1955 densities as tabulated by Winter
   2009); segment mass fractions and inertias are checked against de Leva (1996).
5. Weights: normalised, up to 8 influences kept (the asset's own maximum; truncation to 4 would
   be a measured loss, offered only for export).

## 5. What is missing for a photoreal person (stated now, measured later)

Strand hair (cards at best), subsurface skin with pore detail, a facial rig with expressions
and correctives, wrinkles and cloth simulation, eyes with refraction, and scan-level body
surface. The skin texture set and the clothes/hair library of the asset family could not be
fetched here (§2); slice 1 uses the fitted helper geometry (tights) as the garment and a
procedural skin material. [I]

## Sources

- MakeHuman 1.2.0 asset files (licence headers, formats), public git tag `v1.2.0`, read
  2026-12-05; PyPI `makehuman` 1.3.2 wheel, 2025-04.
- Anny: arXiv 2511.03589 (2025-11); PyPI `anny` 0.6.2; NAVER LABS Europe blog (2025).
- SMPL-X model licence, smpl-x.is.tue.mpg.de, read 2026-12-05.
- MetaHuman licence change: cgchannel.com (2025-06-04); strayspark.studio blog (2026-03).
- ANSUR II public data: openlab.psu.edu/datasets/ansur2 (public 2017), read 2026-12-05.
- de Leva P. (1996) J Biomech 29:1223–1230; Winter D.A. (2009) *Biomechanics and Motor
  Control of Human Movement*, 4th ed., Table 4.1 (Dempster 1955 densities).
- Siri W.E. (1961) body density ↔ fat fraction (used only as a plausibility check).
