# Assemblies — slice 1 (mech track)

What exists after the first slice of `docs/world/ASSEMBLIES.md`: the `Assembly` contract, the
kinematic solver with mobility analysis, the range-of-motion sweep, the text form with `ask`
answers, the first standard parts, the `assembly.push` bridge command and the dry run of the
inline-four trial. Every number below was measured on the shared 4-core box (load average
≈ 20 during the runs) in debug builds unless marked otherwise.

## 1. The contract (`crates/forma-world/src/assembly/mod.rs`, schema `forma.assembly/1`)

```
Assembly { name, parts[Part], instances[Instance], connectors (per instance, extra),
           mates[Mate], couplings[Coupling], drives[Drive], members[Member], expects[Expect],
           ground, frames [f0,f1], fps, params, param_lists }
Part     { name, source (generator + params: the mesh is derived, shared by instances),
           material, finish, look, connectors[Connector {name, origin, axis, ref_dir}] }
Mate     { name, kind: fixed|revolute|prismatic|cylindrical|screw(lead)|ball|universal|
           planar|pin_slot, a: INST.CONN, b: INST.CONN, limits, initial }
Coupling gear(za:zb, internal, carrier) | rack | screw | belt/chain | linear(k) |
         cam(profile from the lobe mesh, flat|roller follower) | geneva(n)
Drive    { coord (mate or coupling coordinate), Constant{start, per_frame} | Profile }
Member   spring (deforms between two seats) | chain (links generated per frame)
```

A connector is a frame: origin, `axis` (local z), `ref_dir` (local x). A mate's joint
coordinates are the motion of `b`'s frame relative to `a`'s. Right-handed, Z up, metres,
radians. `Assembly::content_hash` covers the data and every mesh hash; serde round-trips it.

## 2. Text form (`assembly/text.rs`)

One statement per line; lengths in mm unless a unit is written, angles in degrees. Names
refer to connectors the standard parts already carry, so the agent picks names, not
coordinates.

```
assembly NAME   frames 1 97 [fps 24]   ground INST
param bore=80 stroke=86 firing_order=1,3,4,2
part INST = GENERATOR k=v … [finish NAME] [at x,y,z] [turn x|y|z DEG]
mate A.CONN to B.CONN KIND [lead L] [limits LO..HI] [init V] [as NAME]
couple A to B gear [ZA:ZB] [internal] [carrier C] | chain|belt R1:R2 | rack R | screw L | geneva N
cam FOLLOWER on CAM.SECTION face FOLLOWER.CONN [roller R]
drive X at V deg/frame|mm/frame [from V]
spring INST from A.CONN to B.CONN          chain NAME on W1, W2 [pitch P]
fasten A to B with N x M10x40 bolt on GLOB
pattern k = 1..4 [phase=[0,180,180,0]] … end
expect X travel 86mm | expect A : B = 1 : 2 | expect clear [0.2mm] | expect M opens 110deg | expect dof 1
```

Errors name the line, the construct and the fix (`line 7 (mate): no connector 'pin_5' on
crankshaft → connectors of crankshaft: main, pin_1 … pin_4, front, rear`). Expectations are
checked on every build and fail with the measured value.

**The inline four** (`bench/world/modeling/assemblies/engine_i4.asm`): 64 lines, 2,540
characters ≈ 635 tokens (characters / 4), for 170 bodies (chain links included) and 71 mates
after patterns. Worst `part` line 15 tokens (budget 30), worst `mate` line 14 (budget 60); a
pattern block costs the same for 4 or 400 repeats. Replies (`engine_text_and_reply_tokens`):

| call | tokens |
|---|---|
| `world assemble` (header + findings, without sweep lines) | 30 |
| `ask assembly dof` | 40 |
| `ask assembly moves camshaft` | 60 |
| `ask assembly ratio camshaft crankshaft` | 12 |
| `ask assembly travel piston_1` | 7 |
| `ask assembly timing` (8 valves) | 155 |
| `ask assembly torque rpm 3000` | 37 |
| `ask assembly findings` | 30 |

## 3. Solver and mobility (`assembly/kin.rs`, `assembly/la.rs`)

* **Reduced coordinates.** The mate graph is split into a spanning forest rooted at the
  ground (Kruskal, mates named by couplings/drives first, then fewest freedoms); bodies are
  placed by forward kinematics; the remaining mates close loops as position-level
  constraint rows; couplings and cams are scalar rows (Wittenburg, *Dynamics of Multibody
  Systems*, 2008, ch. 5; Nikravesh, *Computer-Aided Analysis of Mechanical Systems*, 1988).
* **Solve.** Gauss–Newton with the minimum-norm step from a truncated SVD and step halving,
  per independent block; Jacobian columns from the joints' world twists. Converged at
  ≤ 1e-12 m/rad; a residual above 1e-9 is a finding naming the mate and the gap.
* **Mobility.** Rank of the scaled constraint Jacobian, singular-value tolerance 1e-8:
  dof = coordinates − rank; redundant rows named by greedy independence. Redundant is told
  from locked by a finite-motion probe: step along each null direction and re-solve; a
  mechanism that cannot re-close (shaky, infinitesimally mobile) is reported locked
  (Gogu, *Mobility of mechanisms: a critical review*, Mech. Mach. Theory 40, 2005, for why
  Grübler–Kutzbach counts fail on Bennett and parallel-hinge cases).
* **Motion by continuation.** Drives set per frame, free coordinates predicted by linear
  extrapolation of the last two frames and corrected; this holds the branch through dead
  centres. Small singular values flag possible branch points; a frame that cannot close is
  bisected to locate the drive limit.
* **Drive torque** (`ask … torque [rpm N]`): power balance τ·ω = d/dt(Σ ½mv² + ½ωᵀIω + mgz)
  on the solved poses with mass properties from the meshes (signed tetrahedra × material
  density). No friction, no spring forces.

## 4. Range-of-motion sweep (`assembly/sweep.rs`)

Static and fastened pairs are judged once; threaded fastener pairs are skipped. Broad phase
per interval: swept boxes grown by the chord-bulge bound (|Δp| + R·|Δθ|)/4. Narrow phase:
deepest vertex of one mesh inside the other (parry point projection on the oriented mesh),
else the exact mesh–mesh distance. Between frames: conservative advancement — when the end
clearance does not exceed the most any point can move, the interval is subdivided until no
point moves more than 0.1 mm per substep, with poses re-solved at fractional frames.

The bisection bound is the smallest of three valid bounds on how far the pair's distance
can change — both bodies' own travel, B's travel in A's frame, A's travel in B's frame — so
parts that move together (neighbouring chain links) are not subdivided for motion they share;
poses at fractional frames are solved once for all pairs. Together these cut T23c's
evaluations from 40,245 to 33,503 (interference) and 13,586 to 6,844 (near misses) with
identical results.

**Guarantee:** an interference deeper than the 0.1 mm step that exists anywhere in the
motion is found, given motion that is smooth inside a substep. **Limit found in this slice:**
the inside test relies on the oriented-mesh pseudo-normal; on parts that are unions of
overlapping closed shells, coincident coplanar faces made it report false depths. Parts
now separate their shells by a few micrometres (`mesh::separate_shells`); the independent
checker (`check_assembly.py`, parity rays) is the referee for the engine (§7).

## 5. Standard parts (`assembly/parts.rs`, `assembly/engine.rs`)

Each is a generator with a tolerance parameter (chordal error; the same part spans 10²–10⁵
triangles), rounded edges by default, connectors on it and mass from mesh × material.

| generator | standard / notes | connectors |
|---|---|---|
| hex_bolt, hex_nut, washer | ISO 4017 / 4032 / 7089, M3–M24 | seat, tip / top |
| spur_gear | involute, module/teeth, internal ring option | bore, face |
| sprocket, chain_link | ISO 606 (08B: 9.525 mm pitch); chain generated per frame around N sprockets; seat arc + tangent flanks | bore; a, b |
| ball_bearing | ISO 15, 62xx | bore |
| spring | compression, closed ground ends, deforms between its seats per frame | seat, top |
| shaft | stepped, optional keyway | axis, end |
| piston, piston_ring | ring grooves, pin bosses, wrist pin | pin, axis, crown |
| valve, bucket, retainer | poppet valve with keeper groove; bucket tappet | tip, keeper, seat, face |
| camshaft_i | lobes from lift/duration/centre angle; cam profile read back from the mesh | axis, lobe_*, front |
| crankshaft_i, con_rod, flywheel | throws with counterweights, firing order | main, pin_k, front, rear; big, small |
| block_i, head_i, oil_pan_i, main_cap, cam_saddle | cutaway inline-four archetype | deck, bore_k, crank, cap_k, valve_*, spring_*, bolt_* |
| link, plate, disc, pin | test mechanisms | a, b, mid; axis |

Not delivered: timing pulley + toothed belt as meshes (the belt coupling exists).

## 6. Bridge: `assembly.push` (`bridge/assembly.rs`, `blender/forma_bridge/assembly.py`)

Package `forma.asmbake/1`: `asm.json` + one aligned little-endian buffer (`asm.bin`,
sha256-checked): unique meshes (f32 positions, i32 triangles), materials (finish name or
null + Principled colour/metallic/roughness), objects (mesh, material, track), and tracks
`[K,F,3]` location, `[K,F,4]` rotation (sign-continuous quaternions), `[K,F,3]` scale.

* **Instances** share one mesh datablock per part; one object per moving body under one root
  empty; static bodies are merged into one object per material.
* **Transforms** are written in bulk: F-curves via `keyframe_points.foreach_set`, linear
  interpolation; a constant channel gets one key.
* **Deforming members** (springs) are carried as a per-frame local z scale on one object —
  the spring is a helix between two seats, so an axial scale is exact for the coil pitch and
  costs 3 floats per frame instead of a per-frame mesh (wire section flattens by the same
  factor; visible only at extreme compression). The checker reports it as `NOT_RIGID` WARN.
* Outputs: `.blend` (save_copy) and `.glb` (one scene animation, sampled, so importers that
  play the first animation play everything). Re-push of the same package is idempotent.

Push cost (`assembly_bridge::push_cost_by_size`, synthetic: 8 unique meshes, every instance
turning, 97 frames; load average 19–23; seconds inside Blender, glTF export included in the
total):

| instances | triangles | package MB | push s (load / meshes / keys) | .blend MB (s) | .glb MB (s) |
|---|---|---|---|---|---|
| 100 | 1.0 M | 1.8 | 1.5 (0.10 / 0.08 / 0.04) | 6.5 (0.04) | 1.2 (1.3) |
| 100 | 5.0 M | 7.6 | 4.2 (0.14 / 0.41 / 0.04) | 22.2 (0.10) | 5.3 (3.5) |
| 1,000 | 1.0 M | 4.1 | 9.9 (0.13 / 0.01 / 0.64) | 21.4 (0.30) | 2.0 (8.8) |
| 1,000 | 5.0 M | 4.7 | 10.4 (0.18 / 0.04 / 0.60) | 23.0 (0.20) | 2.4 (9.3) |
| 5,000 | 1.0 M | 19.9 | 51.7 (0.30 / 0.01 / 9.6) | 102.8 (1.6) | 9.7 (39.9) |
| 5,000 | 5.0 M | 20.0 | 60.3 (0.66 / 0.01 / 8.5) | 103.2 (1.5) | 9.7 (49.4) |

Shared meshes make triangle count nearly free; cost follows the number of animated objects
(keys) and, above all, the glTF exporter's per-object sampling (≈ 80 % of the total at 5,000).
The inline four (170 bodies → 151 objects: 147 moving, 4 statics merged per material; 18
unique meshes, 299,512 triangles of which 121,796 unique) pushes in 1.3–1.9 s; .blend 12.4 MB,
.glb 3.7 MB, package 2.7 MB.

## 7. Dry run of the trial (inline four)

Built from the text form only, baked, pushed, checked with the unmodified checker:

```
CHECK parts 151 (moving 147) joints 42 triangles 299512 (unique 121796)  FAIL 0 WARN 8
```
on both `engine.blend` and `engine.glb`; the 8 WARN are the springs' `NOT_RIGID`.
`ENGINE crank_total_deg=720 piston strokes 86 mm (law error ≤ 2.8e-5 mm) cam_ratio=0.5,
intake/exhaust gaps 180° in firing order 1-3-4-2, lobe separation 225°`. Reports and contact
sheet: `docs/world/evidence/assemblies/` (`engine_contact_sheet.jpg`: hero and front at frames
1, 13, 25, 37, 49, 73 = crank 0–540°, fixed studio, 1280×720, 96 spp; 74 min of render on a
shared core; bounding box 502 × 232 × 526 mm).

**What still separates the images from a manufacturer's display cutaway:** one flat colour per
material and no section colouring (display models paint cut faces red/yellow and the moving
parts in contrasting colours); slab-sided block, head and pan with no ribs, bosses, coolant
jackets, oil galleries or casting texture; no intake/exhaust ports or manifolds, injectors,
spark plugs, head cover, timing cover, chain guides or tensioner, oil pump, water pump or
ancillaries; fasteners show only as head-bolt tops; no stand or labels; the parts are
dimensionally plausible but not a real engine's drawings.

## 8. Tests (tolerances fixed before the runs)

| test | result |
|---|---|
| T23 slider-crank (centred, offset) | worst 9.7e-13 m (tol 1e-6) |
| T23 four-bar crank-rocker coupler curve | 4.4e-13 m |
| T23 four-bar double-rocker limits | limit 1.499306894 rad vs closed form 1.499306877 (1.8e-8 rad; the finding names the mate and gap) |
| T23 gear trains simple / compound | ratio error 4.9e-15 / 4.7e-16 (tol 1e-9) |
| T23 planetary (Willis), 3 fixings | ≤ 1.9e-14 |
| T23 rack-pinion / screw | 3.3e-16 m / 1.1e-16 m |
| T23 Geneva n=4, n=6 | index law 1.5e-14 rad; dwell 0.75 / 0.667; pin-in-slot vs coupling 1.5e-11 rad |
| T23 scissor lift (3 stages) | 5.0e-15 m, dof 1 with 6 redundant rows |
| T23 cam flat / roller follower vs lobe geometry | 1.0e-17 m / 6.7e-7 m |
| T23 Hooke joint ripple | 1.0e-12 rad |
| T23 drive torque vs closed form (slider-crank, gravity crank) | 1.2e-4 / 1.3e-5 of peak at 0.5°/frame (tol 1e-3); at 7.5°/frame 2.6e-2 / 2.9e-3 (printed) |
| T23 determinism | identical bytes of solved motion |
| T23 solve cost 10 / 100 / 1,000 mates (radial slider-crank, 49 frames) | 0.4–0.9 / 4.8–7.9 / 33–39 ms per frame, load average 19–21 |
| T23b mobility | 38 mechanisms, 0 misses |
| T23c interference 0.05–5 mm (40 cases) | detected 40/40, false alarms 0, depth error 8e-14 mm, crank-angle error 3.2e-6° |
| T23c near misses 0.2–2 mm (40 cases) | false alarms 0, clearance error 1e-13 mm |

## 9. Mapping the model track's relations onto mates

`on A.socket` / `at X facing …` → `fixed` at the two sockets; `joint a~b = hinge(axis, lo..hi)`
→ `revolute` with limits; `slide` → `prismatic`; `coaxial` → `cylindrical` (with `flush`:
`revolute`); `flush` alone → `planar`; ball socket → `ball`; `spaced`/`equal`/`sym` and
repeats → `pattern` (layout, not mates). Sockets should keep the connector frame convention
(origin, axis = local z, ref = local x) so relations translate one-to-one.

## 10. Limits

* Kinematics only: no forces in the solve, no friction, springs do not push, chain is a
  kinematic proxy (rollers carried along the arc-pitch path).
* Drive torque differentiates the solved poses twice: at the engine's 7.5° per frame the
  error is up to 2.6 % of peak (slider-crank harmonics); sample finer for torque.
* The sweep's inside test is reliable on single-shell or shell-separated meshes only.
* **Sweep cost on the full engine is not acceptable yet.** T23c's seeded engines sweep in
  about 3 min (debug), but the full inline four (170 bodies, ~300 moving pairs in permanent
  bearing-clearance contact) did not finish in 100 min in a debug build at load ≈ 23, and
  was stopped after 50 min in release. The cause is measured (stack samples): parry mesh–mesh
  distance and point projection at every substep, and a travel bound that uses each body's
  radius about its origin (a rod turning on the crank pin is bounded by its full 170 mm
  length). `engine_sweep` therefore dominates `cargo test -p forma-world`; the rest of the
  suite (311 tests) passes in 45 min. The engine's clearance verdict comes from the
  independent checker (0 FAIL) instead. Fix in the next slice: bound travel by the radius of
  the part of B within reach of A (vertices near A's box), skip clearance distance when a
  cheaper lower bound already exceeds the report distance, and the parity inside test.

## 11. Next slice

1. Sweep cost: local travel bound, cheap clearance lower bound, parity inside test (§10).
2. Instancing and LOD in our own renderer (the "dense" track) on the same package.
3. Figures onto the character rig (hands on handles as mates).
4. URDF / MJCF export of the mate tree; dynamics through `idyn`.
5. Timing pulley + toothed belt meshes; belt member per frame.
