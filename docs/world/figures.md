# Figures: people created by the engine (slice 1)

Status 2026-12-05. Track "figures" (brief: `docs/world/briefs/figures.md`). Every number here
comes from a command listed next to it; the full tables are in
`docs/world/evidence/figures/`. Research: `research/R21_figures.md`.

```text
world make ann : person female age=34 height=1.68m mass=62kg     # 19 tokens
ask ann                                                           # reply 295 tokens
```

## 1. Body model and why

The MakeHuman 1.2 asset family (CC0 since September 2020), **read natively in Rust**
(`crates/forma-figure`): base mesh hm08 (body 13,380 vertices, 13,378 quads), the adult
macro targets (gender, age 11–90 y, muscle, weight, height, proportions, three ethnic blends),
the 20 `measure-*` targets plus torso depth, abdomen, hip width and foot scale, the default
skeleton (163 bones: 3 phalanges × 5 fingers, toes, face) and its weights. The 343 files are
fetched by `bench/world/figures/fetch_assets.sh` from the commit tagged `v1.2.0`, each checked
by sha256; nothing third-party is committed. Why not SMPL-X (sign-up, non-commercial),
MetaHuman (not headless) or learned generators (no rig by construction, no measurable
control): R21 §3. Anny (2025) uses the same assets; we replace its calibration with an
explicit solve on measured anthropometry.

Conventions: metres, Z up, facing −Y in armature space, soles on z = 0, f64, deterministic
(same statement → identical bytes), `#![forbid(unsafe_code)]`.

## 2. The solve: measurable targets in, morph out

`FigureSpec` (one statement; `FigureSpec::parse`, canonical form `FigureSpec::statement`):
`female|male age= height= mass= build=slim|average|athletic|heavy shoulders= hips= legs=
arms= feet= vary=0..1 seed=`. Any value may be a distribution
(`height=normal(1.70m,7cm)`, `uniform(…)`), sampled with the seed. Unstated dimensions follow
ANSUR II: ln(mass) | stature, and biacromial, hip breadth, crotch height, acromion–radiale,
foot length | stature, mass (linear regressions fitted on the public files, coefficients in
`spec.rs`); `vary=1` adds the survey's residual, so populations are sampled, not typed.

Solver (`solve.rs`): damped Gauss–Newton over 10 bounded parameters (macro height, weight,
muscle; shoulder, hips, legs, arms, girth, belly, feet modifiers), residuals scaled to
1 mm / 0.2 kg / 2 mm, a prior toward the build's muscle and zero modifiers, forward-difference
Jacobian on our own measurements of the morphed mesh. The mass model is refreshed from the
fine voxel segmentation and the solve repeated when mass misses by > 0.2 %. Every residual is
reported. Where the asset's range is not enough (weight up to 1.15, other levers to ±1.3) the
targets are **extrapolated linearly and the report says `EXTRAPOLATED`**: 156 of 200 survey
figures used it (ANSUR II is a heavy population; MakeHuman's "max weight" is ≈ BMI 27–30).

## 3. Measured understanding

`measure.rs`, ANSUR II definitions where the survey has them:

| quantity | definition |
|---|---|
| stature | top of head − lowest sole vertex |
| crotch height | lowest midline vertex between 30 % and 60 % of stature |
| biacromial | between bony acromion estimates: glenohumeral centre + humeral-head radius laterally and radius + 18 mm superiorly (Iannotti 1992; Petersson & Redlund-Johnell 1984) — skin vertices move 1–2 cm with fat, bone does not |
| hip breadth | widest torso section from 4 cm below to 10 cm above the hip-joint centres |
| acromion–radiale, radiale–stylion | acromion estimate → lateral elbow skin point → radial-styloid skin point |
| chest / waist girth | convex-hull perimeter of the trunk section at nipple level / smallest between hip + 8 cm and chest |
| foot, hand length | heel to toe along the foot axis; wrist centre to fingertip along the hand axis |
| volume, mass | divergence volume; mass = Σ segment volume × Dempster density (Winter 2009 Table 4.1) − lung gas at FRC (ERS 1993) |
| segments | 6 mm voxels labelled by the dominant skin weight, cut at joint-centre planes; mass, COM and inertia per segment |
| reach | arm length shoulder centre → middle fingertip; overhead fingertip height |

The `ask` reply (`report::brief`, ≤ 300 tokens, measured 295 with o200k_base) gives heights
(eye, shoulder, hip, knee, crotch, COM), widths and girths, lengths, reach, segment masses,
and the doorway width and seat height it needs [estimated], plus rig health.

## 4. Rig validity by construction

Weights normalised, ≤ 8 influences (the asset's own maximum; nothing truncated). Bones map to
`CharacterRig` roles through the role mapper with no human step: the mapper resolves 20 of 22
roles by itself and agrees with the skeleton's construction table; it leaves the upper arms
ambiguous (MakeHuman's `shoulder01` deltoid bone sits between clavicle and upper arm), and the
adapter settles those two from the construction table through the mapper's override input
(reported as `ROLES_FROM_CONSTRUCTION`). Fixes made by construction: the asset puts the hips
joint on one skin vertex — we use the midpoint of the hip-joint centres; finger and toe joints
shallower than 1.5 mm are moved inward. The check (`rig::check_rig`) requires every joint
centre ≥ 5 mm under the skin (digits ≥ 1 mm, winding-number inside test), one root,
parents-first order, 5 three-phalanx fingers and 5 toes per side, and published joint limits
(AAOS normal ROM) on the major joints.

## 5. Deformation

Our own LBS and dual-quaternion skinning (`skin.rs`). Gates stated before measuring
(`quality.rs`): |ΔV| ≤ 10 % of the adjacent segments; self-intersection ≤ 25 mm at elbow/knee
≥ 120°, ≤ 10 mm elsewhere; twist cross-section ≥ 85 % at ±80°. Results (T35): DQS keeps volume
(worst −4.2 %) and the twist (≥ 0.938 of the rest cross-section; LBS 0.60), but **deep flexion fails the intersection
gate**: knee 140° ≈ 35 mm, hip 110° ≈ 32 mm, elbow 105–140° ≈ 21–28 mm, arm adducted to 0° ≈
33 mm. Corrective shapes or contact-aware skinning are needed (measured need; not built).

## 6. Density

Catmull–Clark (`subdiv.rs`) with weights carried by the same stencils (pruned to 8,
renormalised) and UVs face-varying linear: level 2 = 428,096 triangles, level 3 =
1,712,384 (124 ms and 585 ms to subdivide, 24.7 MB and 99.6 MB; `evidence/figures/density.md`);
posed (DQS) bounds and normals valid at every level.

## 7. In the engine and in Blender

`forma-world/src/figure`: figure → `RigDump` (bones, rest frames, sole band, skin radii) →
`map_roles` → `build_character` with the measured mass — the imported-rig path. `world make`
and `ask <name>` are wired in `surface/world.rs` and `surface/ask.rs` (two-line hooks); the
session keeps only the canonical statement.

Blender: `blender/forma_bridge/figure.py` (`figure.create`, `figure.pull`) builds mesh,
armature (head, tail, roll from the bone Z axis), vertex groups, Armature modifier (preserve
volume) and Principled materials from the `forma-figure/1` exchange file
(`export.rs`: JSON with `vertices`, `faces`, `uvs`, `face_uvs`, `face_material`,
`materials`, `bones` [name, parent, head, tail, x_axis, z_axis, deform], `weights`
{bone: [[vertex, weight]]}). Round trip (`bench/world/figures/bridge_roundtrip.py`): vertices
6.1e-8 m, weights 3.0e-8, bone heads/tails 5.7e-8 m (gates 1e-5 / 1e-6 / 1e-6).

## 8. Clothes, hair, skin

Skin: one Principled material (base colour, roughness 0.45, subsurface 0.15) through the
engine's material path and the bridge. Clothes: the asset's own `helper-tights` (2,650 quads,
morphed by every target) fitted ≥ 3 mm above the skin, weights transferred from the nearest
skin vertex; 5,486 of 13,378 body quads culled under it; poke-through 0 at rest and moderate
poses, up to 49 mm at deep knee flexion (where the skin itself intersects). Eyes: the
high-poly proxy fitted through its `.mhclo` data. **Missing**: the asset family's skin
textures, clothes library and hair — the system-asset pack was not reachable (R21 §2) — so no
hair at all, and for a photoreal person also strand hair, subsurface maps, a face rig and
expressions, wrinkles and cloth simulation.

## 9. Results (T35) and what is not met

Index: `evidence/figures/README.md`. Met: anthropometry over 200 survey figures (stature max
0.042 %, mass max 0.191 %, others max 2.35 %; gates 1 % / 3 %); population percentiles within
about 1 cm and 5 kg of ANSUR II; 0 rig defects over 200; creation 19 + 40 tokens, `ask` 295
tokens (o200k); Blender round trip (≤ 6.1e-8 m, 3.0e-8, 5.7e-8 m); checker positive and
negative controls; density ≥ 200k and ≥ 1M triangles.

**Not met / open** (numbers in the evidence):
- build time: median 101 ms, p95 203 ms, max 351 ms (gate < 200 ms; the p95 is the heavy
  figures that need a second mass-model solve);
- segment masses: upper arm 2.1× de Leva (the arm keeps the deltoid and shoulder cap; fix:
  an anatomical acromion–axilla cut), female hand 0.68×; trunk, forearm, shank, foot within
  ±30 %;
- deformation: skin self-intersection at deep flexion above the stated gates (knee 140°
  ≈ 35 mm); needs corrective shapes or contact-aware skinning;
- clothes: poke-through 0 at rest and moderate poses, up to 49 mm at deep flexion; no hair
  and no skin textures (asset pack unreachable);
- walking: the planner collapses the pelvis for some import-path characters — 20 of 40 T35
  figures on a 6 m walk, the short gate figure on the stairs, and the Mixamo-style fixture in
  both scenarios — and the motion lint does not flag it; `tests/figure_walk.rs` fails on it.
  Where the pelvis stays up, tall and heavy figures lint better than every reference rig.
  Reproduction: `cargo run --release -p forma-figure --example walk_repro`.

## 10. Next slice

Faces and expression (the asset's expression units and face bones), hands in contact
(grasp), strand or card hair, children and non-standard bodies (baby targets, limb
differences), non-human figures (the same solve over other bases), learned detail (wrinkles,
pores) over the parametric body, corrective shapes for deep flexion, and an anatomical
segment cut for the upper arm.
