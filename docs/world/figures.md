# Figures: people created by the engine (slice 2, A–F)

Status 2026-12-06. Track "figures" (brief: `docs/world/briefs/figures.md`). Every number here
comes from a command listed next to it; the tables are in `docs/world/evidence/figures/`.
Research: `research/R21_figures.md`.

```text
world make ann : person female wearing "jeans, t-shirt, sneakers" hair=short_curly   # 21 tokens
ask ann                                                                              # reply 295 tokens
```

**Gate command** (asset-dependent tests are behind the cargo feature `figure-assets`, off by
default; with it on and the assets missing they fail with one line naming the fetch script):

```text
bench/world/figures/fetch_assets.sh            # once: 450 asset files, 2 survey files, 4 growth tables, sha256-checked
cargo test -p forma-figure -p forma-world --features figure-assets
```

Asset-free unit tests (parsers, solver on a synthetic system, skinning, subdivision, exchange,
skin optics, growth LMS, grasp distances, face survey sampling) always run.

## 1. Body model and why

The MakeHuman 1.2 asset family (CC0 since September 2020), read natively in Rust
(`crates/forma-figure`, no dependency on `forma-world` or `forma-render`): base mesh hm08
(body 13,380 vertices, 13,378 quads), the macro targets (gender, age **1–90 y** with the
baby, child, young and old targets blended as the asset family does, muscle, weight, height,
proportions, three ethnic blends), 25 measurement levers, 47 head and face targets, the default
skeleton (163 bones including face bones) and weights, the high-poly eye proxy, and the teeth
and tongue helpers. Fetched by `bench/world/figures/fetch_assets.sh` from the commit tagged
`v1.2.0`, each file sha256-checked; nothing third-party is committed. Why this and not SMPL-X,
MetaHuman or learned generators: R21 §3.

Conventions: metres, Z up, facing −Y, soles on z = 0, f64, deterministic (same statement →
identical bytes), `#![forbid(unsafe_code)]`.

## 2. The statement and the solve

`FigureSpec` (`spec.rs`): `female|male age= height= mass= build=slim|average|athletic|heavy
shoulders= hips= legs= arms= feet= wearing= hair= skin= eyes= limb= vary= seed=`; any number may
be a distribution. `wearing "…"` and `hair …` also read without `=`.

**Adults** (18–90 y): unstated dimensions follow ANSUR II regressions on stature and mass,
fitted on the **training half** of the survey (even subject ids; `bench/world/figures/fit_survey.py`);
`vary=1` adds the survey residual with its **correlation** (Cholesky of the five dimensions'
residual covariance). Levenberg–Marquardt with Broyden updates over **15 bounded levers** —
height, weight, muscle, shoulders, hips, legs, arms, feet, neck height, and fat by region:
waist (and neck), belly depth, chest, thigh, calf, buttocks (volume and pelvis depth).
Seven gated targets (stature, mass, biacromial, hip breadth, crotch height, acromion–radiale,
foot length; residuals in mm/kg), **five soft girths for every adult** (chest, waist,
buttock, thigh, calf: the survey's median for this sex, stature and mass, 1.6–4.3 cm per unit,
each girth's own survey SD) and a soft **acromial height** (5 mm per unit; the survey's
regression on stature, mass, crotch height and biacromial breadth): the skin top at the
acromion's x — half the biacromial breadth — passes where the survey's does, instead of
≈ 2 cm above it (§10). It is read on the skin triangles along vertical lines through the
shoulder joint's coronal slab (±1.5 cm), not from a vertex window, which can miss every
shoulder vertex on a coarse mesh. The buttock girth is taken at the level of the buttocks'
greatest backward protrusion, as the survey's measurer places the tape.
An unstated build with a stated mass is inferred from BMI (< 18.5 slim, ≥ 30 heavy), so a
thin person's girths are judged against thin people.
The start solves height and legs together from stature and crotch height and the weight
lever from the mass (a thin or heavy person otherwise ends in a far valley where weight and
regional fat cancel). Mass is Σ segment voxel volume × Dempster density **shifted for the
person's body fat** (Deurenberg 1991 from BMI, age and sex; Siri two-compartment density) minus
lung gas: cadaver densities stand for one body composition, and a 41 % fat body is 4.5 %
lighter per litre than the reference. Leg skin that crosses the mid-sagittal plane (heavy
thighs and knees of the asset pass through each other) is flattened onto it: the legs touch,
not overlap. Extrapolated levers (weight to 1.15, regional fat to ±2) are flagged
`EXTRAPOLATED` — kept, as decided.

**Plausibility referee and refusal.** Every adult is judged on five circumferences against
the survey's own log-log regression for this sex, stature and mass, with a BMI-dependent SD
(fitted on the training half; 0.2–0.6 % of real survey people lie beyond 3 SD on any one, and
the log-log form keeps the survey's BMI extremes within 2.8 SD where a linear fit put them
4.7 SD out). A figure more than 3 SD out on any one is **refused**, with the finding:
`ERR IMPLAUSIBLE thigh circumference 41.7 cm is -4.1 SD from the survey (46.3 ± 1.1 cm) for a
male of 1.70 m and 44 kg; levers past the asset's range: thigh fat,calf fat -> state a mass
nearer the survey's range for this stature`. Neck is measured but not judged (its section is
not yet reliable).

**Stated lengths and breadths** are judged jointly before the build, conditional on stature
and sex: the stated dimensions' residuals from the survey regressions on stature, through
the inverse of their survey residual covariance (Mahalanobis distance). The statement is
refused when that distance is beyond the χ² tail of 10⁻⁴ for the number of stated dimensions
(1–5; 3.9 SD for one) — the survey's own envelope: at the plain 3 SD per dimension, real held-out
people were refused. `male height=1.75m mass=80kg legs=0.95m` (crotch height / stature
0.543, men's p95 0.506) gives `ERR IMPLAUSIBLE stated legs 0.950 m is +4.5 SD from the
survey (0.844 ± 0.023 m) for a male of 1.75 m and 80 kg; the 1 stated dimension(s) together
are 4.5 SD out, beyond every real person in the survey -> check the statement`.

**Children** (1–17 y): stature and weight from the CDC 2000 growth charts (LMS, Cole 1990;
length under 2 y), median or a correlated z-score pair with `vary` (r = 0.6 [estimated]);
`build=slim/heavy` shifts the weight z by −1/+1.5. The adult survey's other dimensions are
left free (not solved, not reported) unless stated. `growth.rs`.

**Face** (`face.rs`): five head and face dimensions solved to ANSUR II — head breadth, head
length, bizygomatic breadth, interpupillary breadth, menton–sellion length — targets drawn
from the survey's conditional mean on stature plus a residual from its own covariance
(Cholesky fitted on 4,082 men and 1,986 women): faces are population samples, correlated as the
population is. Nose, mouth, chin, brow, eye and ear shape are sampled (seeded). The face is
solved on the coarse body and its targets then morph with the body, so the fine mass solve
includes the head. Under 18 y only the sampled variety applies.

## 3. Deformation that survives deep flexion

Options researched (R21 §6): corrective blend shapes (need sculpted or learned data per
pose; none in the asset), pose-space deformation (same), implicit skinning (Vaillant et al.
2013: skin stops at the iso-surface where parts meet), collision-based post-processing (e.g.
position-based contact, Müller et al.), and learned deformers (training data and licences).
Chosen: **contact-aware skinning in the spirit of implicit skinning**, built on our own
dual-quaternion skinning and a BVH (`contact.rs`, `bvh.rs`): a skin vertex whose 1 mm offset
is inside the posed body (and was not in a crease at rest) moves half-way toward the surface it
went through, both sides meet near the middle; the displacement is smoothed over the ring,
re-settled, the lost volume returned as a bulge on the ring, and a final one-sided settle
handles the armpit.

**Local joint volume** (the verifier's finding: the contact pass alone left −21…−24 % at
elbow/knee 140° and +26…+28 % at hip/shoulder, measured on a region around the joint, which our
earlier gate on whole segments missed). After the contact pass, the skin within R = 0.6 × the
longer adjacent segment of each bent joint moves along its normals until the fan volume between
the skin and the joint centre equals rest **both within R/2 and within R** (a disc and an
annulus field, solved jointly; the contact surface held), then the contact settles once more
(`contact::restore_local_volume`). Measured with the verifier's own `deform_indep.metrics`
(unchanged; the engine's posed skin fed in through `bench/world/figures/joint_volume.py`), 6
figures (both sexes, 50–120 kg), 16 standard poses (`evidence/figures/joint_volume.md`):

| pose | shipping path dV_local (min…max) | flipped max | DQS alone dV_local | DQS flipped max | gate ±10 %, 0 flipped |
|---|---|---|---|---|---|
| elbow 140° | +4.1 … +18.8 % | 2 | −26.5 … −7.0 % | 34 | miss (4 of 6) |
| elbow 105° | −14.6 … −1.7 % | 0 | −20.2 … −5.0 % | 31 | miss (3) |
| knee 140° | −3.7 … **+36.2 %** | 9 | −16.9 … 0.0 % | 35 | miss (6; the 120 kg man +36 %) |
| knee 105° | −2.8 … +0.2 % | 0 | −12.0 … +0.8 % | 24 | met |
| hip 110° | −10.1 … +14.9 % | 1 | −18.4 … +18.2 % | 27 | miss (4) |
| hip 55° | −5.9 … +3.4 % | 0 | −8.5 … +9.8 % | 4 | met |
| shoulder 100° | −6.9 … +26.1 % | 0 | +8.0 … +29.4 % | 11 | **miss** (2) |
| shoulder 50° | −2.6 … +12.4 % | 0 | +4.5 … +15.2 % | 0 | miss (1) |
| wrist twist ±80° | 0.0 % | 0 | −1.5 … +0.8 % | 1 | met |

**Inversions (round-2 condition).** The contact pass may never leave more inverted triangles
than the plain blend. It used to (35–41 at deep bends against 22–33 for DQS): pushing two
sides apart folded thin skin. Now, after the contact pass, every quad-corner triangle whose
normal turned against its bone's rotation is pulled back toward its rigid target (shape
matching: the triangle's rest shape carried by its dominant bone's transform, half a step per
pass, up to 100 passes), with the vertices the contact pass moved held; then local volume is
restored, the contact settles once more and the repair runs again (`Deformer::repair_inversions`,
`quality.rs`). Result (table): at every pose and figure the shipping path has no more flipped
triangles than DQS (max 9 against 35), and 0 on the verifier's 140° elbow test
(`verify/dump/tests/round2.rs`). **Not met:** 0 flipped everywhere (2 at elbow 140°, 9 at knee
140° on the 120 kg man, 1 at hip 110°); local volume at shoulder 100° (+26 %, DQS +29 %) and
elbow 140° (+19 %); and the repair costs volume at the 120 kg man's knee 140° (+36 %, was
+1 % before the repair) — the trade is open. Self-penetration depth up to 33 mm (hip 110°).

Population result before this step (200 sampled figures × 22 poses, own metrics on whole
segments, `deformation_population.md`): contact 4,392 of 4,400 samples within those gates.

## 4. Segments, mass, build time

Upper arm cut by an anatomical acromion–axilla plane, every segment cut at joint-centre
planes; Dempster densities, lung gas at FRC (ERS 1993). Against de Leva (1996), mean fraction
over 200 figures (`t35.md`): head 0.98–0.99, forearm 0.82–0.95, hand (male) 1.00, shank
1.04–1.18, foot 0.82–0.96, thigh (female) 0.90 — within ±15 % or close; **misses**: upper arm
1.26–1.29 (the
acromion–axilla cut leaves the deltoid's lateral bulk on the arm; de Leva cut at the
glenohumeral joint centre with the deltoid in the trunk), male thigh 0.78 (our hip-joint plane
leaves the buttock in the trunk; de Leva's thigh includes it), trunk 1.07–1.10 (the
complement), female hand 0.69 (the asset's female hand is small for its forearm).

Build time (100 sampled survey figures in one process, `evidence/figures/build_time.md`):
**median 153 ms, p95 197 ms, max 209 ms with the solver's Jacobian columns evaluated on the
machine's 4 cores — the 200 ms p95 gate is met, by 3 ms**; on one thread p95 is 277–304 ms
(noisy machine). Other changes toward it: the face's second solve starts from the first (no
new Jacobian), the mass is corrected before the single fine voxel pass (a second voxel pass is
rare), the solver stops once the gated targets are within one unit and a step gains under 2 %,
and the digit-depth step uses the cached hand and foot triangles (28 → 5 ms). Added cost since
slice 1: three more levers (14), five soft girths for every adult, eyes and skin regions on
every build (~17 ms).

## 5. Head: hair, skin, eyes, mouth, faces, expressions

**Hair** (`hair.rs`), generated natively (the asset family's hair pack was unreachable): roots
sampled on the scalp above a hairline (recession by age for men), guide strands grown in the
scalp's tangent plane away from a parting, gravity and stiffness, helix curls, kept clear of
the head and body by a BVH; tied styles gather around the head to a tie point and hang
(ponytail) or coil (bun); a face region keeps fringes above the brows. Styles: bald, buzz,
short, short_curly, medium, bob, long, long_curly, afro, ponytail, bun; beards stubble, short,
full; brows and lashes. Colour by melanin and redness (Chiang et al. 2016, the model of
Cycles' Principled Hair BSDF); greying from 35 y. **Density and silhouette:** each scalp guide
carries child strands (2–5) offset across it and gathered toward its tip (clumps, not a cap),
always on the outside of the guide; each strand has its own lightness (±15 %); ribbons face out
of the hair mass at 1.2 × the strand radius. Scalp coverage from the front, side and back
(`evidence/figures/hair.md`): loose styles show ≤ 1.6 % of the facing scalp (gate 2 %), afro
3.0 %, tied styles 17–18 % at the front hairline — misses. Engine: ribbons; Blender: Curves with the
melanin hair shader. `evidence/figures/hair.md`: 220–15,220 strands, 15–900 ms per style,
≤ 0.08 % of scalp and beard points inside the body.

**Skin** (`dermis.rs`): albedo from chromophores — epidermal melanin (Jacques 1998/2013
absorption), dermal blood (oxy/deoxy-haemoglobin, Prahl), bloodless baseline and Mie +
Rayleigh scattering (Jacques), dipole diffuse reflectance (Jensen et al. 2001) under a flat
4 % stratum-corneum term — the one calibrated value, chosen so seven named tones span the ITA
categories (`evidence/figures/skin.md`: ITA 65.9° → −37.4°, L* 68.9 → 36.6). Subsurface
mean free path per channel from the same optics (2.05 / 0.62 / 0.34 mm). Twelve regions
(face, cheeks, nose, lips, palms, soles, nails, elbows, knees, lid margins, scalp, body) scale
melanin and blood and set roughness; palms and soles carry 0.3 of the dorsal melanin. Maps
baked in UV space at a stated size (2048² default, 0.9 mm per texel): albedo with mottling,
roughness, and a height map for bump with pores (0.7 mm cells on the face, 1.2 mm elsewhere).
Our renderer has no textures: it gets one material per region; Blender gets the maps.

**Eyes, teeth, tongue** (`features.rs`): the eye proxy's eyeball and cornea shells; iris,
limbus and pupil by radial distance from the eye bone's axis around the asset's iris dish;
cornea transmissive (IOR 1.376); iris colour by name or sampled from skin melanin; a wet
material on the lid margins. Teeth and tongue from the base mesh's helpers, bound to head and
jaw.

**Faces** (`evidence/figures/faces.md`, 200 figures): mean error interpupillary 0.05 mm,
menton–sellion 0.22 mm, head length 0.27 mm, head breadth 1.19 mm, bizygomatic 2.46 mm;
maxima 2.5–11.8 mm in the population's tails, where a face lever reaches its ±1 asset range
(face levers are not extrapolated) — and **the cheek-bones target moves the front of the
cheek, not the zygomatic arch, so bizygomatic breadth follows head breadth**. No two faces
alike: the closest of 19,900 pairs differs by 1.45 mm RMS over the head.

**Expressions** (`face.rs`): neutral, smile, frown, surprise, blink, jaw open, and gaze
(yaw ±35°, pitch ±25°), as skin-landmark displacements turned into face-bone rotations (each
bone's travel divided by its peak skin weight); the blink angle is solved per face so the
upper lid margin meets the lower; jaw ≤ 28°. Measured on 20 faces
(`evidence/figures/expressions.md`): smile mouth corners 6.2–7.8 mm, brow raise 4.9–5.8 mm,
frown −2.9 to −3.5 mm, blink lid gap 0.3–2.0 mm, jaw open lips +34 to +39 mm, gaze within
0.1°. Critique: the smile pulls the upper lip more than it lifts the corners (the asset's
`levator05` drives the lip); frown is subtle.

## 6. Garments

`garment.rs`: t-shirt, long-sleeve shirt, trousers, jeans, shorts, skirt, dress, jacket,
shoes, sneakers, socks, underwear. Each is an offset shell over the solved body (skin + smooth
normal × (ease + fabric thickness + layer gap)), layered (inner garments raise the shell for
outer ones), sized from the body, with a **hang**: along each limb and on the trunk below the
armpits a garment's distance from the axis may shrink downward only at a fabric slope, so
trousers bridge the knee, shirts drape from the chest, nothing follows the waist like a second
skin; hems smoothed along their loops. Weights transferred 1:1 from the attached skin vertex;
skin under a garment is hidden only where the garment covers it (ray check, two hem rings
kept); mass from area × areal density (+ soles). Clothed by default
(underwear, socks, t-shirt, trousers, sneakers); **nudity is the explicit opt-in
`wearing=none`**.

**Bridging.** Garments were offset shells that followed the chest wall, the cleavage, the
navel and the grooves between muscles. Now: tops hang from the bust and shoulder blades (trunk
fit 1); offsets ride on skin normals smoothed over ~3 cm (in a crease they point out of it,
not across); each garment section wraps the convex hull of the body section under it (1 cm
sections, horizontal on the trunk from the hip joints to the armpits, normal to the axis on the
limbs; the sleeve root, within 13 cm of the shoulder, is a concave seam by nature and is left);
a Taubin pass stands in for bending (removes relief finer than a few centimetres without
shrinking the ease); then the garment's own sections are wrapped onto their own hulls, the tents
rounded, and shallow dents filled; underwear bridges the gluteal cleft. Gate: the deepest
point of a garment inside its own section hull ≤ 3 mm (`garment::hollow_depth`): all 12
outfits ≤ 0.5 mm — met; poke-through 0 cases over 3 mm. Still visible
(`sheet_garments_bridging.jpg`): soft tents over the nipples, shoes that read as toe socks,
trouser legs slightly full at the knee.

Poke-through (visible skin through the outfit, 3 bodies × 4 outfits × 22 poses with contact
skinning, `evidence/figures/outfits.md`): **0 of 264 cases above 3 mm** (gate 3 mm). Garment
masses: t-shirt 101–163 g, jeans 398–469 g, jacket 306–546 g, sneakers 816–856 g a pair.

**Interface for the cloth track** (`garment::Drape`, also in the `forma-figure/2` exchange
under each garment part's `drape`):

| field | meaning |
|---|---|
| `kind`, `fabric {name, solver, areal_density kg/m², thickness m}`, `mass` kg | what it is; `solver` is the nearest fabric in `forma-soft`'s KES table (cotton, denim, silk, wool, canvas), for stiffness and damping (stated stand-ins) |
| `warp[q]` | per quad, the lengthwise grain as a unit vector in the quad's plane (limb axis on sleeves and legs, vertical on the trunk and skirt): the pattern u axis when the solver unfolds each rest triangle |
| rest mesh | the garment part's `vertices` and quad `faces` (the rest shape on the solved body) |
| `attach[i]` | `[body_vertex, offset_m]` — vertex i rides on that skin vertex along its **current** smoothed normal (skin normals averaged ten times over the one-ring, recomputed on the posed skin; `garment::smooth_normals`), or `null`: free (the skirt) |
| `pins` | vertices to pin when simulating (waistband, collar/shoulders) |
| `hems` | open boundary loops (vertex lists) |
| `seams` | side-seam edges (vertex pairs) |
| weights | per-bone skin weights for a kinematic first guess |

A simulator takes the rest mesh, pins and seams, the posed body as a collider, and may use
`attach` as a skinning-driven target or a soft constraint; `garment::pose()` is our
kinematic reference.

## 7. Range of people

Evidence: `evidence/figures/range.md`, picture `sheet_range.png`.

- **Children 1–17 y**: stature and weight from the CDC 2000 growth charts (§2); the asset's
  baby, child and young targets give the proportions. All 20 sampled ages/sexes match the CDC
  medians (worst solved residual 0.42 %), 0 rig defects.
- **Very thin and very heavy adults**: regional fat levers (waist, belly, chest, thigh, calf,
  buttocks) with the survey's girths as soft targets for every adult, body-fat-dependent
  density, and the plausibility referee (§2). Held-out real people: our girths against each
  person's own (`evidence/figures/plausibility.md`). Extremes grid (both sexes, 1.41–2.00 m,
  BMI 15–50): bodies more than 3 SD out are refused with the finding instead of being emitted;
  the rest are within 3 SD.
- **Elderly posture** (`posture.rs`): thoracic kyphosis 26° + 0.33°/y after 30 (Fon et al. 1980
  [estimated fit]) as a stance pose (exported as `stance`): at 70–88 y height −15 to −34 mm,
  head forward 78–121 mm, gaze within 4° of level.
- **Limb difference** (`limb.rs`, `limb=below_elbow_left|right|above_knee_left|right`): skin
  beyond the cut folded onto a rounded stump (all indices stay valid), body re-voxelised;
  below-elbow removes 1.0 kg, above-knee 7.1 kg (de Leva ≈ 1.2 / 8.5 kg); bones beyond kept
  for the engine's roles and reported absent; 0 defects.
- **Non-human biped** (`creature.rs`, `forma-world/src/figure/creature.rs`): a procedural
  ratite (digitigrade legs, wings in the arm roles, long neck), height and mass solved
  (2.100 m, 105.0 kg), through the same imported-rig path: all 20 roles accepted. **The walk
  planner does not walk it** (pelvis to 31 % of rest, the clip diverges): the planner assumes
  plantigrade human gait; reported to the motion owner.

## 8. Grasp

`grasp.rs`: the hand closes on a cylinder, box or sphere held against the palm (palm normal
from the hand's chirality; object frame right-handed with the cylinder axis across the palm;
the object lifted until the opened hand is clear). Each finger then closes along one path —
coupled MCP : PIP : DIP = 1 : 1 : 0.7 to the MCP limit, then the distal joints, within AAOS
limits — as far as its dual-quaternion-skinned skin stays ≥ 0.3 mm outside the object. Result
(`evidence/figures/grasp.md`, 3 figures × 2 hands × 4 objects): penetration ≤ 1.66 mm (gate
2 mm); bottle and box held by all five chains, handle by three or four, sphere by three.

**Interface for the motion planner** (`grasp::Grasp`, data only; `src/motion` is not edited):
`shape`, `side`, `object_rot`/`object_pos` (armature space at rest), `object_in_wrist` (the
object's frame relative to the wrist bone's rest frame — attach the object to the wrist bone
with this), `fingers` (bone name → rotation delta, the hand pose), `contacts` (bone, point,
outward normal, gap), `penetration`, `touching` (thumb … little). A planner reaches so that the
wrist frame brings `object_in_wrist` onto the object, then blends the hand to `fingers`.

## 9. In the engine and in Blender

`forma-world/src/figure`: figure → `RigDump` → `map_roles` → `build_character` (imported-rig
path); `world make` builds the whole person (garments, hair, skin, eyes, mouth) and replies
in one line (53 tokens): `MADE ann person female 30y 1.632m 67.7kg … wears underwear t-shirt
jeans sneakers; hair short_curly; 567ms -> ask ann`.

**Every figure has eyes by default** (eyeballs, corneas, iris coloured by name or sampled
from the skin), and its skin is split into the twelve regions (lips, nails, palms, soles,
lid margins … each its own material); the body exchange `forma-figure/1` carries the eyes as a
part, the region materials, and the figure's own brows and lashes as `hair` — nobody is
exported eyeless or as one plastic colour. The asset's toes are one lump with shallow grooves:
the skin shared by two adjacent toes is pulled down toward the sole by up to 5 mm, so the toes
read as separate.

Exchange `forma-figure/2` (`export.rs`, CLI `forma-figure person <dir> <name> <map_size>
"<statement>"`): format `/1` (body, skeleton, weights, eyes, brows) plus region materials, the baked maps,
hidden-skin faces, `parts` (eyes, mouth, garments with `drape`), `hair` (strands, groups,
melanin, redness, radii, the head bone), `poses` (each expression and two gazes as bone
rotations in Blender's pose-bone frame, with skinned check vertices), and the face report.
Blender (`blender/forma_bridge/figure.py`, fixed commands, no code executed): region
materials with image textures and bump, a render-only mask for hidden skin, skinned parts,
Curves hair with the Principled Hair BSDF (melanin), expression keyframes with named markers;
`figure.sample` reads the deformed mesh at a frame. Person round trip
(`bench/world/figures/person_roundtrip.py`): rest vertices 6.1e-8 m; all eight pose frames
within **4.4e-7 m** of the engine (gate 1e-4).

## 10. Results and what is not met

**Solver residuals vs independent measurements.** The anthropometry gates (stature 1 %, others
3 %) are the solver's residuals on its own ruler. The independent results are separate:

- **Held-out real people** (250 ANSUR II rows, odd subject ids, every dimension stated; the
  regressions are fitted on the even ids): 0 misses, 0 refused (the joint refusal of stated
  dimensions included), 0 rig defects; residual maxima stature 0.05 %, mass 0.37 %, others
  ≤ 0.33 % (`survey_rows.md`). The verifier's `survey_rows.rs` and `round2.rs` tests pass.
- **The verifier's ruler** (`verify/measure_indep.py`, unchanged) on 50 of them
  (`referee_holdout.md`): stature ≤ 0.07 %, crotch height median −0.07 % (one row 3.6 %), hip
  breadth −0.10 % (max 0.8 %), foot −0.57 %; biacromial (30° point) −0.02 % median, but women
  +10…+12 % — open, for the verifier to rule (`shoulder_landmarks.md`: on women's rounded
  shoulder the 30°-normal point is not determined). Buttock girth on the verifier's
  `measure_more.py` (at the most posterior buttock point, as the solver now takes it): women
  −0.4 %, men −1.2 % median (women were −5.0 % when the solver took it at a fixed height).
- **Acromial height** (skin top at x = biacromial / 2 against the person's acromial height,
  `shape_truth.md`): +0.4 % median both sexes (p05 −1.3 %, p95 +2.3 %, max 4.3 %); it was about
  +2.4 cm (women) and +1.9 cm (men) before it became a soft target.
- **Unstated girths** vs each held-out person's own (`plausibility.md`): chest +2.0 %, waist
  +2.8 %, buttock −1.0 %, thigh +3.8 %, calf +2.3 % median.
- **Shape the solver never sees** (`shape_truth.md`, `shape_sheet.md`): bideltoid breadth
  (standing, arms down) −1.0 % (women) and −4.5 % (men) median against each person's own;
  shoulder/hip, bideltoid/hip and leg-length ratios of sampled figures at the survey's 21st–57th
  percentile. Sitting height is not claimed: the verifier ruled our +4.5…+5.9 % a measurement
  artefact (the seated figure's buttocks are not compressed by the seat); it is listed in
  `shape_truth.md` for reference only.

Met: the above; children 1–17 at the CDC medians; plausibility referee and refusal; contact
skinning; local joint volume at knee, hip, wrist; garments 0 poke-through at rest poses; hair,
skin, eyes, faces, expressions; grasp ≤ 1.66 mm; person exchange to Blender 4.4e-7 m;
statement 21 tokens.

Not met / open: local volume at elbow 140°, shoulder 100° and (after the inversion repair)
the heaviest knee at 140°; 1–9 flipped triangles left at deep bends, never more than DQS
(§3); women's shoulder landmark (above); **no walking claim** — `tests/figure_walk.rs` fails and is left as it is, the planner
collapses the pelvis for some imported figures (`evidence/figures/walk.md`; reported to the
motion owner); the ratite is not walked; upper arm and thigh segment masses against de Leva
(§4); face maxima in the tails (§5); clothes still read as close-fitting shells (§6, next).

## 11. Pictures and critique (F)

Sheets in `evidence/figures/` (engine path tracer, CPU, 2× panel size): `sheet_dressed.png`
(six people, front and three-quarter), `sheet_heads.png`, `sheet_faces.png` (six skin tones,
front and back), `sheet_expressions.png` (two faces × eight poses), `sheet_hair.png` (11 styles,
front and back), `sheet_grasp.png`, `sheet_range.png` (children, thin, very heavy, elderly,
limb difference, ratite). Honest critique: people now read as dressed individuals with hair
and faces rather than mannequins, but not as photographs. Skin looks glossy and rubbery in
our renderer (no subsurface scattering and no textures there; Blender gets the maps). Hair
ribbons read as straw at close range and partings show a light stripe. Beards are blocks.
The lip region still runs slightly toward the chin on some faces. The smile pulls the lip
more than it lifts the corners. A loose t-shirt hem leaves a dark band over the waistband
that reads as a hole at this resolution. Garments are kinematic shells (no folds until the
cloth track simulates them). The ratite is capsules.

## 12. Next

Cloth simulation on the `Drape` interface (cloth track); a planner that walks non-plantigrade
legs (motion track); upper-arm and thigh cuts on de Leva's planes; build time back under
200 ms (a faster fine voxel pass); textures in our renderer (render track).
