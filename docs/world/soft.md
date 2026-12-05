# Soft objects: cloth, rope, soft props

Cloth, rope and soft props run in the deterministic world engine. They use the pinned
library's soft bodies (`rapier3d-f64 = 0.36.1`, `dynamics::soft_body`) and share each step
with the rigid bodies: contacts and attachments act both ways. Every answer the engine gives
about a soft object (findings and queries) carries `Provenance::Simulated { seed, solver }`
and the solver label, e.g.
`rapier3d-f64@0.36.1/soft preview dt=1/240 sub=4 n=68 h=0.030m edge=7301Hz bend=0.0Hz skin=5.0mm self=false`.

Code: `crates/forma-world/src/world/soft.rs` (spec), `world/soft_materials.rs` (material table),
`sim/soft.rs` (engine), `sim/soft_lint.rs` (findings and queries), `film_build/soft.rs` (render
meshes). Tests: `crates/forma-world/tests/soft_*.rs`. Evidence and cost harness:
`docs/world/evidence/soft/`.

## Model

| object | particles | internal constraints | collision |
|---|---|---|---|
| Cloth (`ClothSpec`: rect, disc, mesh, `over_body`) | mesh vertices, lumped mass = ⅓ adjacent area × areal density (total exact) | edge springs `k_e = 0.8·Y·(A₁+A₂)/|e|²`, dihedral bending `k_θ = c·B·|e|²/(A₁+A₂)` with `c` calibrated so a uniform bend stores `½Bκ²·area` | triangles, skin `max(t/2, edge/10)`, optional self-collision |
| Rope (`RopeSpec`: polyline, `between` = catenary) | every segment, `ρ_L·s` | tension-only edges `k = EA/s`; **no bending** | segment "wire", skin = rope radius |
| Soft prop (`SoftPropSpec`: closed mesh) | tetrahedral cover of the mesh, masses rescaled to `ρ·V_mesh` | corotational FEM (E, ν) | boundary faces of the cover |

Material → solver: the library takes, per constraint family, a natural frequency and a damping
ratio normalized by effective mass. We map a physical stiffness to `f = √(k·w)/2π`. Fabric and
rope frequencies are 10²–10³ times the substep rate, so stretch is saturated (rigid up to
solver convergence). Internal damping uses the library's `deformation_damping`, which damps
toward the best-fit rigid motion and conserves momentum.

Pins: to the world, or to a rigid body by name (two-way attachment). The soft colliders do not
collide with the body they are attached to (collision-group exclusion), otherwise contact fights
the attachment.

Air: cloth normal-pressure drag (`C_n = 1.17`) and rope cross-flow drag (`C_d = 1.2`) against
`WorldRules::wind`. No lift. Gravity is the engine's.

Solver effort:
- Cloth gets 20 Gauss–Seidel sweeps per substep (3 is the library default and leaves a 2.5 mm
  contact buzz on a sphere apex; 10 does not cure it).
- Anything carrying a load `m_load` (attached or resting dynamic bodies) gets
  `max(base, ⌈(m_load/m_soft)/10⌉ ≤ 200)` sweeps. Measured: residual stretch under a load
  scales with the mass ratio divided by the sweeps.

Sleep:
- An object sleeps when its fastest particle stays slow for 0.5 s (the rigid threshold).
- Or, by a bounded-motion test: every particle's path over four 0.5 s windows fits in 2 mm and
  the peak speed is not growing.
- Dynamic bodies touching an awake soft object are kept awake with it.
- A soft object and the dynamic bodies attached to it sleep and wake as one group, chains
  included. Without this, the evidence render's sign fell out of its ropes once they slept
  (fixed; regression test `soft_sleep`).
- Rest windows survive a sleep shorter than one window. The rigid engine wakes a body once to
  confirm its rest, and that one step must not restart 2 s of rest evidence.

Checkpoint and restore cover the engine and the soft state. An empty soft scene is
bit-identical to the rigid `simulate`.

Findings (`sim::soft_lint::RunWatch`, codes):

| code | severity | meaning |
|---|---|---|
| `SOFT_PENETRATION` | error | particle or face centroid inside a collider by more than 0.1 mm |
| `SOFT_SELF_INTERSECT` | error | cloth edges through its own triangles (grid + edge–triangle test) |
| `SOFT_OVERSTRETCH` | warn/error | edge strain past the material's working range; "tears" past break strain; "resolution too low" when the strain is numerical (edge force < k·ε) |
| `SOFT_NOT_SETTLED` | warn | still moving at the end of the run |
| `SOFT_FALLING` | error | unheld object fell 0.1 m below its start without support |
| `SOFT_PIN_BODY` / spec checks | error | pin to a missing body, empty or degenerate spec (`SoftScene::check`) |

Queries: `touches(object, body)`, `max_sag`, `is_settled`, `max_strain`, `penetration`,
`min_distance`, `self_intersections`. Each returns `SoftAnswer { value, how, solver }`.

## Parameter table (sources in `world/soft_materials.rs`)

All values are `Estimated`, with a reason code: `KES_SAMPLE` (one measured fabric stands for
the class), `KES_RANGE`, `CATALOGUE`, `HANDBOOK`, `ASSUMED`. The only `Exact` number is the
unit conversion 1 gf·cm²/cm = 9.80665e-5 N·m.

| material | density | stretch | bending | thickness | drape coeff. range | key sources |
|---|---|---|---|---|---|---|
| cotton | 0.13 kg/m² | 1.1e4 N/m | 0.04 gf·cm²/cm | 0.6 mm | 0.30–0.63 | Varghese & Thilagavathi (KES T1); fibre2fashion 5963; AJER review; Žunič Lojen 2007 |
| denim | 0.42 kg/m² | 2.0e4 (assumed) | 0.6 (assumed, scaled) | 1.0 mm (assumed) | 0.85–0.95 | Taştan Özkan 2025 (Sci. Rep.) |
| silk | 0.06 kg/m² | 6.0e3 (assumed) | 0.015 | 0.15 mm (assumed) | 0.20–0.45 (assumed) | KES ranges; Singh 2021 |
| wool | 0.20 kg/m² | 8.0e3 (assumed) | 0.08 | 0.9 mm (assumed) | 0.31–0.50 | Eryürük 2015; Singh 2021; Žunič Lojen 2007 |
| polyester | 0.12 kg/m² | 1.5e4 (assumed) | 0.075 | 0.3 mm (assumed) | 0.30–0.60 (assumed) | Singh 2021 |
| nylon rope 10 mm | 0.064 kg/m | EA 6.0e4 N | not modelled | 10 mm | — | rope catalogue (≈20 kN at 30–40 %) |
| hemp rope 10 mm | 0.075 kg/m | EA 7.0e4 N | not modelled | 10 mm | — | rope catalogue (≈8 kN at 10–12 %) |
| rubber | 1100 kg/m³ | E 1.5 MPa, ν 0.45 | — | — | — | Engineering ToolBox |
| foam | 30 kg/m³ | E 50 kPa, ν 0.3 | — | — | — | Engineering ToolBox |

Friction comes from the rigid table's `fabric`/`rubber`/`foam` entries (KES MIU is against a
steel probe). Damping ratios and internal damping (1/s) are `ASSUMED` for every material: they
were not measured.

Fidelity: Proof / Preview / Final.
- Cloth edge: 4 / 2.5 / 1.5 cm (cap 2.5k / 8k / 25k vertices).
- Rope segment: 5 / 3 / 2 cm.
- Prop cell: 5 / 3 / 2 cm.
- dt 1/240 s with 4 substeps (the engine profile).

## Verification (release build, seed 7; tolerances fixed in the tests before the runs)

| test | case | analytic | measured | tolerance | result |
|---|---|---|---|---|---|
| soft_rope | hanging rope, both ends pinned (Preview) | catenary sag 0.53088 m, end tension 0.74998 N | 0.53075 (−0.024 %), 0.74995 (−0.003 %) | 1 % | pass |
| soft_rope | rope pendulum, 1 kg bob | period 2.02577 s (physical pendulum incl. rope mass) | 2.03068 (+0.242 %) | 1 % | pass |
| soft_rope | 2 kg hung on a rope from a body | attachment 19.6133 N, top 19.98105 N | −0.162 %, −0.216 % | 1 % | pass |
| soft_swing | hanging rope, first swing mode (n = 34) | discrete chain 1.66908 s (continuum `J₀` 1.66865) | 1.67046 (+0.083 %) | 1.5 % | pass |
| soft_swing | hanging cloth strip 6×16 | discrete 1.29423 s | 1.29378 (−0.035 %) | 1.5 % | pass |
| soft_conserve | free flight of cloth / rope / prop | momentum exact, energy non-increasing | Δp ≈ 1e-14; ΔE −8.6e-3 / −1.27e-2 / −2.1e-3 | Δp 1e-9, ΔE ≤ 1e-4 | pass |
| soft_conserve | masses | ρ·A, ρ_L·L, ρ·V | exact (1e-12); prop cover 1.022 × mesh volume | 1e-12 | pass |
| soft_drape | Cusick, cotton (30 cm on an 18 cm disc, Final) | drape coefficient 0.30–0.63 (literature) | 0.532, asleep at 2.43 s, 0 mm penetration | range | pass |
| soft_drape | 1 m cloth on a sphere (Preview) | no penetration, sleeps within 6 s | 0 mm, asleep at 5.51 s; lint reports `SOFT_SELF_INTERSECT` 2 | 0.1 mm, 6 s | pass |
| soft_drape | 0.7 m cloth on a 0.3 m cube (Preview) | no penetration, sleeps within 6 s | 0 mm; **not asleep** (`SOFT_NOT_SETTLED` 0.105 m/s) | 6 s | **FAIL** |
| soft_coupling | box on cloth held at the corners, 0.1/0.3/1 kg (Proof, 3 s) | sag grows with mass, box at rest, no slide, no penetration | 0.1 kg: 0.0388 m, at rest; 0.3 kg: 0.0516 m, **speed 0.24 m/s at 3 s** | rest 9.8e-3 m/s | **FAIL** |
| soft_self | fold drop | 0 crossing pairs with self-collision | 0 (positive control without: 53) | 0 | pass |
| soft_kinematic | cloth on an accelerating tray | no penetration or tunnelling, cloth stays on | 0 mm, 0 crossings, 289/289 on | exact | pass |
| soft_sleep | sign on two ropes, weight on a third (Proof) | group asleep by 4 s and holds; a kick wakes every rope; nothing drops | drift 0.001 mm, asleep by 4 s (first at 2.01 s, confirmed at ≈ 4.0 s), all ropes woke, drop 0.01 mm | 5 mm, 4 s, 2 cm | pass |
| soft_determinism | repeat, 1 vs 4 threads, checkpoint/restore, empty scene = rigid | bit-identical | identical hashes | bit | pass |
| soft_api | tablecloth over a table: spec → simulate → findings and queries (Proof, 4 s) | touches table, not floor, sag 0.15–0.4, settled | true, false, 0.279 m, **not settled** (`SOFT_NOT_SETTLED` 0.085 m/s) | — | **FAIL** |
| soft_api | lost cloth, bad pin | `SOFT_FALLING`, `SOFT_PIN_BODY` | both reported | — | pass |

The three failures are all "comes to rest within the stated budget".
- Box drape: more effort does not reach the 6 s budget. It never slept within the probe's
  run at 20/40 sweeps × 4/8 substeps; at 80 sweeps it slept at 9.5 s (4 substeps) and 8.4 s
  (8 substeps).
- Hammock 1 kg: settles by about 5.5 s.
- The budgets were not changed.

## Cost

Release build, single-threaded engine, wall-clock ms per 24 fps output frame. Marker F3:
20k vertices ≈ 40 ms/frame.

Harness: `docs/world/evidence/soft/harness` (`soft-harness cost [cloth|rope|all]`). Cloth is a
1.2 m square at Final fidelity, dropped 0.4 m onto a 0.35 m sphere on the ground. It is timed
over t = 0.5–1.5 s, while it wraps the sphere. Rope is a Final-fidelity hemp rope pinned at both
ends with a 1 m/s sideways kick, timed over 1 s.

| case | particles | self-collision | ms/frame | load avg 1/5/15 before → after | vs F3 (20k ≈ 40 ms) |
|---|---|---|---|---|---|
| cloth on a ball | 5,184 | off | 1,336 | 14.97 14.49 13.13 → 15.81 14.75 13.26 | 33× slower with ¼ the vertices |
| cloth on a ball | 5,184 | on | 2,839 | 15.74 14.86 13.36 → 14.97 14.84 13.47 | — |
| cloth on a ball | 10,201 | off | 2,964 | 14.96 14.82 13.53 → 14.86 14.84 13.63 | — |
| cloth on a ball | 10,201 | on | 9,755 | 14.72 14.69 13.76 → 10.95 13.61 13.60 | — |
| cloth on a ball | 20,164 | off | 6,188 | 9.90 12.50 13.19 → 6.11 10.29 12.29 | **155× over F3** |
| cloth on a ball | 20,164 | on | **not finished**: still running after ≈ 2,750 s for ≤ 36 frames (≥ ≈ 75,000 ms/frame); the run hit the 1 h job limit | ≈ 14–17 during the run | **≥ 1,900× over F3** |
| rope, swinging | 101 (100 segments) | — | 1.34 | 14.47 12.45 13.50 | — |
| rope, swinging | 1,001 (1,000 segments) | — | 8.77 | 14.47 12.45 13.50 | — |

The machine was shared and loaded (load average about 10–16 on 4 cores), so these timings
overstate the cost on an idle core by up to about 3–4×. Even so, cloth misses F3 by two orders
of magnitude.

Likely cost drivers (not isolated by a profiler):
- The 20 cloth sweeps per substep, at 4 substeps of 1/240 s: 80 sweeps per 1/240 s over every
  constraint.
- With self-collision on, the self-contact cost grows faster than linearly: 2.1× the
  self-collision-off time at 5k vertices, 3.3× at 10k.

Ropes are cheap.

Cloth at Preview fidelity (2.5 cm edge, ≤ 8k vertices) is what film previews use; the
evidence renders below took the times recorded in their JSON notes.

## Evidence renders

`docs/world/evidence/soft/*.png` are 2×2 contact sheets: forma-render, Preview tier, seed 7,
four frames read left to right, then top to bottom. Each `*.json` next to a sheet records the
frame times, solver label, sleep time, findings and load. Rigid bodies are drawn from their
colliders; soft meshes come from `film_build::soft::append`. Regenerate with
`soft-harness render <dir>`.

| sheet | scene | frames (s) | sim time | outcome and findings |
|---|---|---|---|---|
| `tablecloth.png` | 1.6×1.2 m cotton cloth (`over_body`, 3,185 particles, self-collision) on a 1.2×0.8 m table; two plates and two cups dropped onto it | 0, 0.33, 1.0, 4.0 | 488 s at load ≈ 6 | Drapes over all four sides; plates and cups stay on it. `SOFT_SELF_INTERSECT` 6 pairs (corner folds); `SOFT_NOT_SETTLED` 0.056 m/s at 4 s (no sleep) |
| `hanging_sign.png` | 3 kg sign on two hemp ropes from a beam, 2 kg weight on a nylon rope below | 0, 0.25, 0.75, 3.0 | 0.4 s | Holds; all three ropes and both bodies asleep at 2.51 s; no findings. The first render, before the group-sleep fix, dropped the sign at about 2 s |
| `flag_in_wind.png` | 0.9×0.6 m polyester flag pinned on its pole edge, wind (6, 1, 0) m/s, air 1.225 kg/m³ | 0, 0.5, 1.5, 3.0 | 12.9 s | Flies and flaps. `SOFT_SELF_INTERSECT` 8 pairs, `SOFT_OVERSTRETCH` 5.7 % (working limit 3 %; at the pinned edge), `SOFT_NOT_SETTLED` 4.2 m/s (expected in wind) |

Two runs of the renderer gave bit-identical PNGs.

## Limits (what is unfit)

1. **Residual compliance under load.** The library solves stiff constraints with velocity-level
   PGS. Effective stiffness is normalized by effective mass, so a heavy load on a light cloth
   stretches it by solver error, not by material: 1.5–3 % strain under a 1 kg box against
   < 0.3 % for real cotton. Hammock sag is dominated by this error. More sweeps help linearly
   (the 200-sweep cap is reached at a mass ratio of 2000).
   Smallest fix: an own XPBD (or projective-dynamics) cloth/rope solver with long-range tethers,
   in `sim/soft*.rs`, behind the same spec. Not started.
2. **Settling is slow.** A draped cloth buzzes in contact. The bounded-motion sleep test
   catches most cases, but see the three failing budgets above.
3. **Rope bending is not modelled.** The library's rope bending is a distance constraint across
   two segments, with no stiffness at small angles. Ropes are perfectly flexible: right for
   catenaries, wrong for cables.
4. **Prop cover is oversize.** The tetrahedral cover holds 1.022× (Proof) to 1.175× (Preview)
   the mesh volume. Mass is rescaled to the mesh; the collision surface is the cover's.
5. **Self-intersection.** With self-collision on, the lint still reports crossings:
   - 2 pairs on the sphere drape;
   - 6 pairs on the tablecloth's corner folds;
   - 8 pairs on the flag.

   Only the fold-drop test has 0. The library's self-collision appears to be particle against
   triangle within the skin, so an edge crossing an edge can likely slip through (not
   confirmed). This is the main visual risk on close-ups.
6. **Cloth needs bending to hold on curved supports.** Without bending (probe) a cloth fell
   through a sphere.
7. **Collision groups.** Attachment exclusion uses 16 group bits; objects 16 apart share a bit
   (only matters if both attach to different bodies that touch the other).
8. **Assumed parameters.** Internal damping (1/s), damping ratios, and several fabric
   stretches and thicknesses are assumed, not measured.
9. **Library FEM solver (`fem` feature).** Tried for ropes and rejected: period halved, zero
   edge impulses, 10× slower. Not enabled.
10. **Findings in wind.** `SOFT_NOT_SETTLED` fires for a flag in steady wind, where motion is
    expected. Contract change proposed: no rest finding when `wind ≠ 0` (or a `steady`
    flag on the spec).
11. **Overstretch at pins.** The flag's 5.7 % strain is concentrated on edges next to the
    pinned column. This is solver compliance under the wind load (see 1), not fabric stretch.
12. **Stale attachment and edge impulses while asleep.** Queries read them only from awake
    objects, or say so.
