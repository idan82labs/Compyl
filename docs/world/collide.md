# forma-collide: the collision layer of the dynamics core (stage S4)

`crates/forma-collide` finds contacts for `forma-dyn` in MuJoCo 4.1's conventions, so the
two engines can be compared contact by contact. MuJoCo is the oracle only: it is never a
dependency. Measured tables, commands and the load at measurement time are in
`bench/world/collide/RESULTS.md`; this page explains what the numbers mean.

## 1. What it is

| Item | API |
|---|---|
| Build from a model (reads OBJ/STL/MSH meshes, computes hulls) | `Collider::new(&Model, CollideOptions)` |
| Build with given hulls (e.g. another engine's vertices) | `Collider::with_hulls` |
| Poses | `update(&Data)`, `set_body_poses`, `set_geom_poses` |
| One collision pass, MuJoCo order, no allocation after warm-up | `collide(&mut Vec<Contact>)` |
| Candidate pairs: every pair the filters allow / those surviving the bounds at a pose | `candidate_pairs_all()`, `candidate_pairs()` |
| One pair through MuJoCo's collision table | `collider::narrow_shapes` |
| Signed distance and closest points of two geoms / two bodies ("how much clearance?") | `geom_distance`, `body_distance` |
| Ray casts (geoms, shapes) | `ray`, `query::ray_shape` |
| Time of impact (conservative advancement) | `query::time_of_impact` |
| Convex distance with a certified error bound | `convex::query`, `convex::query_cutoff` |
| Solver interface | `forma_dyn::contact::ContactSource` (the dynamics core owns it and `Contact`; implemented by `Collider`, re-exported here) |
| Shapes | plane, sphere, capsule, ellipsoid, cylinder, box, convex hull; `HeightField` and `SignedDistance` are specified traits, not implemented (collisions with them fail loudly) |

`#![forbid(unsafe_code)]`, f64 throughout, no fused multiply-add, `libm` for transcendental
functions: the same input gives identical bytes (tested).

## 2. Conventions (MuJoCo 4.1)

* **Geom order and normal.** The two geoms of a contact are ordered by type (plane < sphere <
  capsule < ellipsoid < cylinder < box < mesh), equal types in generation order. The normal is
  the first row of `frame` and points from `geom[0]` to `geom[1]`.
* **Frame.** `frame` rows are normal, tangent 1, tangent 2, completed by MuJoCo's
  `mju_makeFrame` from the normal and the collider's tangent hint (capsule–plane contacts use
  the capsule axis as hint).
* **Position and distance.** `pos` is midway between the two surfaces along the normal;
  `dist` is negative when penetrating.
* **Margins.** A dynamic pair's margin is `margin₁ + margin₂` and its gap `gap₁ + gap₂`
  (sums, not maxima); explicit pairs use the pair's own. Colliders generate contacts with
  `dist ≤ margin + gap`; `includemargin = margin`; `exclude = dist ≥ includemargin`.
* **Mesh geoms** are collided as the convex hull of the file's vertices × `scale`, in the
  pose written in the MJCF (forma-dyn's contract). MuJoCo re-centres meshes; world contacts
  are the same.

## 3. Filtering, exactly as `mj_collision`

Bodies are first welded: a body without joints belongs to its parent's weld group. A dynamic
geom pair needs, in this order:

1. different weld groups, and not both weld groups without degrees of freedom;
2. `filterparent` (on by default): neither weld group is the other's weld parent — unless one
   of them is the world (the world exception);
3. no `<exclude>` on the body pair;
4. `(contype₁ & conaffinity₂) | (contype₂ & conaffinity₁) ≠ 0`;
5. a collision function exists for the types (plane–plane has none);
6. no explicit `<pair>` on the same two geoms (the explicit pair wins; it is collided instead,
   whatever the filters say, even on an excluded body pair).

Explicit pairs are processed first for each body signature, as MuJoCo merges them. The
geometric filters that follow (bounding spheres, oriented boxes, the sweep) are conservative
and never change the contact set. Gate: the candidate set equals MuJoCo's on 11 robot models
and 200 random scenes (9,866 pairs; 48 scenes with `filterparent` disabled), measured with an
oracle that inflates every margin and shape so that MuJoCo's own geometric filters cannot hide a
pair.

## 4. Broadphase and midphase

Sweep and prune over one proxy per moving body (static geometry gets one proxy per geom;
unbounded geoms — planes — pair with everything, as MuJoCo's "always colliding" bodies),
on the axis of largest spread of box centres, with an insertion sort from the previous pass
(O(n) for coherent motion) and boxes copied in sweep order. Then, per geom pair: MuJoCo's
bounding-sphere test, the world boxes, and an oriented-box separating-axis test (15 axes) of
the shapes' local bounds, all inflated by the pair's margin. Output is sorted by body
signature, so the order of contacts is MuJoCo's processing order and is deterministic.

## 5. Narrowphase

**Analytic and box colliders** — plane–sphere/capsule/cylinder/box, sphere–sphere/capsule/
cylinder/box, capsule–capsule (two points when the axes are within 0.006° of parallel),
capsule–box (up to two points) and box–box (separating axes, then a clipped face manifold of up
to 8 points, or one edge–edge contact) — transcribe MuJoCo 4.1's `engine_collision_primitive.c`
and `engine_collision_box.c` (Apache-2.0, credited in the source) operation for operation. On
12 pair types × 1,000 random poses, counts, positions, frames and distances are
**bit-identical** to MuJoCo — box–box **only with `CollideOptions::box_face_override = true`**
and the reference manifold mode (`CollideOptions::reference()`; by default box–box differs on
91 of 1,000 fresh poses in count, per the independent verification) — and plane–ellipsoid (MuJoCo's `mjc_PlaneConvex`) agrees to
7.1e-14. One intentional difference, an option: MuJoCo's box–box prefers a face axis over a
nearly parallel edge axis within 5 %, which keeps the face manifold but reports a depth up to
5 % deeper than the minimal translation (1.0e-2 m on 10⁴ random poses of 0.05–0.8 m boxes);
by default we take the axis of least penetration, so the deepest point is the exact
separating-axis depth (1.1e-15 m), and `CollideOptions::box_face_override = true` restores
MuJoCo's choice bit for bit (50 of 1,000 gate poses differ by default, by up to 3.2e-3 m).

**Convex pairs** (every other cell of MuJoCo's table: ellipsoids, cylinders except against a
plane or sphere, meshes):

* **GJK** with the signed-volume subalgorithm (Montanari, Petrinic and Barbieri, *ACM TOG*
  36(3), 2017) for separated pairs; spheres and capsules are reduced to their centre point /
  axis segment and inflated afterwards (exact). It stops when its certified lower bound
  `v·w/|v|` and upper bound `|v|` agree within `tol` (default 1e-12 m), or — in the collision
  pass — as soon as the lower bound proves the distance exceeds the margin.
* **EPA** (van den Bergen 2001) for penetration, started from a tetrahedron, a bipyramid on a
  triangle or a hexahedron around a segment (as MuJoCo's `polytope2/3/4`), growing the visible
  region by breadth-first search over a dense edge table, with a face priority queue. The
  closest-face distance is a lower bound on the depth (the polytope is the hull of true support
  points) and the support distance along its normal an upper bound; the result reports the
  certified gap. A monotonicity guard keeps the best certified iterate if rounding degrades the
  polytope.
* **Normals** of separated pairs come from the Minkowski-difference face when GJK ends on one
  (edge–edge, vertex–face): a cross product, well conditioned at small distances, unlike the
  closest-point difference.
* **Manifolds** follow MuJoCo's `mjc_multicontact`: if a face of each shape is anti-parallel
  within 5.1° (`mjFACE_TOL`), the incident polygon is clipped by the reference polygon's side
  planes (cylinders as MuJoCo's 16-gon), kept within the margin and reduced to the
  maximal-area quadrilateral (`hull4`); if an edge (capsule axis, cylinder side line, box/mesh
  edge) is parallel to a face within `mjEDGE_TOL`, the edge is clipped (two points).
  Difference, stated: MuJoCo recovers the features from the vertex indices of its own EPA
  simplex; here they are recovered geometrically (polygons whose planes contain the witness
  points within 1e-9 × size). Where the two choices differ the manifolds differ.
* **Plane–mesh** is MuJoCo's `mjc_PlaneConvex`: the deepest support vertex plus the other
  vertices of its most anti-aligned hull polygon, pruned to four.
* **Mesh hulls**: deterministic quickhull (points within 1e-10 × extent of the hull are
  treated as inside), coplanar triangles merged into polygons within 0.01 rad (MuJoCo's polygon
  tolerance); supports by hill climbing seeded from 26 precomputed extreme vertices. Our hulls
  match the hull of MuJoCo's processed vertices to 2e-8 m in support function (MuJoCo stores
  vertices in float32).

## 5b. Patch manifolds (default: `ManifoldMode::Auto`; general: `ManifoldMode::Patch`)

**Default since slice 2 (`4983fac`): `ManifoldMode::Auto`** — closed-form patches
(`src/exact.rs`) for box, capsule, cylinder and convex mesh on a plane and for box–box and
box–mesh; MuJoCo's manifold for every other pair. `CollideOptions::reference()` restores
MuJoCo's manifolds everywhere (the MuJoCo-matching gates use it). Polytope cases are exact
(vertices below the plane and edge crossings; vertices of the intersection polytope with their
local overlap); capsule and cylinder on a plane give the patch's support points along 16
world-fixed directions, each in closed form (a concave 1-D maximisation for the capsule; for
the cylinder the best of the caps' support points, their chords on the plane and the side's
elliptic cross-section). Gates (RESULTS, S2-B2): wrench 0 poses beyond 5 % on all six types,
shallow and deep; coherence 0 flicker steps. **Cost gate (≤ 2× the reference) met for
plane–box** (0.94–0.97×) and, run-dependent, plane–mesh (1.25–2.7×); box–mesh 2.1–2.3×,
box–box 4.4–7.2×, plane–capsule/cylinder 10–23× (references of 11–25 ns; 0.14–0.37 µs
absolute); whole passes +10–20 % on primitive robots, 2.1–3.0× on the mesh robots' random
configurations.

The general construction below applies to any pair (`ManifoldMode::Patch`) and is Auto's
fallback where a closed form does not apply.

MuJoCo's manifolds — reproduced exactly by `ManifoldMode::Reference` — are one
point for smooth contacts and features (vertices, clipped faces) for polytopes. Under rigid
contact, normal forces at a point set produce exactly the centres of pressure inside its convex
hull, so a one-point manifold cannot carry the tilting moments the real patch carries: in our
wrench gate (RESULTS, S2-B) MuJoCo's manifolds miss the 5 % gate on ~97 % of penetrating poses.

`patch::patch_manifold` (`src/patch.rs`) keeps the reference points that lie in the patch and
adds 16 points on the patch boundary. The patch is the projection of the intersection of the
two solids onto the contact plane: the set where the overlap length of the line along the
normal is positive, a super-level set of a concave function, so every ray from an interior
point crosses its boundary once. Construction:

1. an interior start: the reference manifold's centroid, else the deepest contact, else steps
   from a contact towards each shape's centre (a solid lies in its tangent cone at a vertex);
2. three placement passes of 8 rays (1e-6 relative): from the start, then from the area
   centroid of the previous ray polygon; from the third pass on the rays are `C^(1/2) e_j`
   with `C` the second moment of the previous boundary points, i.e. uniform in coordinates where
   the patch is round, so the tips of sliver patches are reached;
3. a final pass of 16 rays to 1e-7 relative. Roots by false position with the Illinois
   modification where both lines meet their solids, bisection where one misses; line
   intervals from ray casts started on each shape's bounding sphere (starting far away loses
   digits in the ray quadratics).

Each point sits midway between the surfaces on its line (taken 1e-3 of the way back from the
rim, where a line can leave a solid through a side face); its `dist` is minus the overlap half
way back to the centre. Everything is a continuous function of the pose (no eigenvector or
feature choice), which is what the temporal-coherence gate checks: 0 flicker steps on resting
and sliding three-box stacks over 10⁴ noisy steps. Cost: 25–125 µs per penetrating pair
(≈ 2,000 ray casts) against 0.1–5 µs for the reference manifold, so it is for pairs whose
moments matter (feet, grasps, stacking); the closed forms above replace it by default where
they exist. At most 8 + 16 points per pair (`MAX_CONTACT_PAIR` = 24;
MuJoCo's bound is 50); no allocation per pass (tested over 24 moving poses, every pass
counted).

## 6. Accuracy of the convex solver against the reference

The reference's convex solver (`nativeccd`, `ccd_tolerance` = 1e-6) is graded against two
referees we built, independent of both engines:

* **an exact point distance** for sphere pairs (Eberly's robust bisection for ellipsoids;
  triangle planes and closest points for hulls);
* **a 30-digit referee** (mpmath): the signed distance of two convex sets is the maximum over
  unit `n` of `min_b n·b − max_a n·a`, evaluated with closed-form support functions,
  multi-started from 2,000 directions plus the separating-axis candidates of polytopes, refined
  by pattern search. Any value it returns is a certified lower bound.

And every answer of ours carries a **two-sided certificate**: the support separation along our
own normal (a lower bound) and our EPA polytope or GJK `|v|` (an upper bound). Over 14 convex
pair types × 1,000 poses the certificate width is ≤ 2e-9 m (most ≤ 1e-10; polytope pairs
≤ 4e-14), so ours is never less accurate than the reference; the reference is outside 1e-6 m
of our certified interval on many poses (worst: ellipsoid–ellipsoid 0.39 m on shapes 100 m
across). That is MuJoCo's iteration cap, not its algorithm: at its default
`ccd_iterations = 35` its EPA stops early; with 100 iterations the worst case is off by 4.4e-6 m
and with 1,000 by 4.9e-7 m, inside its 1e-6 tolerance (`worst_case.py`). The certificate
widths above are on random poses; degenerate poses whose minimal translation is not unique
(a capsule coaxial in a cylinder: a circle of directions) leave EPA's lower bound slow to
converge and the certificate wide (5.2e-5 m there), though it still contains the truth. Against
MuJoCo's own `mj_geomDistance`, polytope pairs agree to 1e-14.

## 7. The parameter-mixing rule of MuJoCo 4.1, measured

On 1,996 random two-sphere contacts (1,022 at equal priority; both `solmix` rules; standard and
direct `solref`; all three `fricmix` rules) ours equals MuJoCo bit for bit:

* different `priority`: the higher one supplies `condim`, `friction`, `solref`, `solimp`;
* equal priority: `condim` = max; `solref` and `solimp` by `opt.solmix` — *average* (default):
  arithmetic mean when both `solref` are standard, element-wise minimum otherwise, `solimp`
  arithmetic mean; *series*: series-spring combination of stiffness and damping ratio, harmonic
  mean of `d0`, `dwidth`; friction by `opt.fricmix` — *max* (default), *geometric*, *min*;
* friction expanded to `[s, s, t, r, r]`, each at least `mjMINMU = 1e-5`;
* margins and gaps add; `includemargin = margin`; `exclude = dist ≥ includemargin`.

The geom attribute `solmix` is gone in 4.1 (forma-dyn rejects it); the *option* `solmix`
exists. forma-dyn does not carry `opt.solmix`, `opt.fricmix` or the `filterparent` and
`multiccd` disable flags (it rejects the first two and ignores the flags), so they live in
`CollideOptions`. Proposed `forma-dyn` diff: §10.

## 8. Speed

Release build, one thread, best of 7, MuJoCo through its C API (`timing.c`), same
configurations and geom poses (full table in RESULTS). We are faster on the humanoid (4.8 vs
5.4 µs) and H1 (6.0 vs 6.5 µs) scenes and 1.2–1.9× slower on G1, Go2, ANYmal, Panda and Spot;
2.0–2.2× slower on 10³ and 10⁴ mixed primitives. Where the time goes: GJK and EPA on curved
surfaces (ellipsoids, cylinder sides) and on mesh–mesh self-collision pairs converge linearly
and we converge to 1e-12 m, not 1e-6; and our sweep and prune costs ~12 ms at 10⁴ bodies
against MuJoCo's 2.5 ms broadphase. What would close it: Nesterov-accelerated GJK (Montaut et al.,
RSS 2022) for curved shapes, an analytic closed form for cylinder–box and ellipsoid–plane-like
pairs, a uniform grid or BVH broadphase for large scenes, and SIMD for the box tests.

Slice 2 (RESULTS, S2-A): EPA with face adjacency, cube-map-seeded mesh supports and a fast
mode certified to 1e-9 m (`CollideOptions::fast()`). Accurate / fast against MuJoCo: humanoid
0.94 / 0.94, H1 1.08 / 0.91, Spot 1.06 / 1.08, Panda 1.18 / 1.25, G1 1.24 / 1.20, Go2
1.40 / 1.25, ANYmal 1.44 / 1.26, 10³ and 10⁴ primitives 2.1–2.5 / 1.7–1.9. Parity is not met
on five of seven robots.

Slice 2, speed items each measured on its own (RESULTS, S2-A): a uniform-grid broadphase
(Teschner et al., VMV 2003) from 4,096 boxes (10⁴ bodies: 41.0 → 36.7 ms per pass; slower at
10³, hence the threshold); Nesterov-accelerated GJK (Montaut et al., RSS 2022) measured no gain
(penetrating pairs are EPA-bound) and is an option, off; per-pair caching across steps (Cameron,
ICRA 1997) not implemented (separated pairs already take 2.3–2.9 GJK iterations; EPA's
certificate does not carry over between steps); no certified closed form for cylinder–box
penetration. At the reference's own tolerance (1e-6) we remain 1.24–1.55× MuJoCo on ANYmal,
Go2 and G1: EPA per-iteration cost and our gather, not the tolerance.

## 8b. Beyond the reference (slice 2)

* **Continuous collision**: `query::time_of_impact` (conservative advancement) — 10⁴ bullets
  at 300 m/s through a 1 mm sheet, none missed (RESULTS, S2-C).
* **Height fields** (`hfield.rs`): `HeightField` trait (grid elevations, MuJoCo's `size`
  convention) with a default cell → two triangular prisms; `GridHeightField` implements it.
  A convex shape collides with the prisms under its bounds through the convex solver; a
  penetrating prism whose minimal translation leaves through an internal side wall takes the
  depth through its top face instead. Deepest `MAX_CONTACT_PAIR` contacts kept.
* **Signed-distance fields** (`sdf.rs`): `SignedDistance` trait; a convex shape against a
  field minimises `φ` over the shape (conditional gradient on the support function, then
  projected gradient with exact projections; 15 starts; distinct local minima become
  contacts). Plane–SDF and SDF–SDF fail loudly.
* **Non-convex triangle meshes** (`trimesh.rs`): AABB tree; exact point distance (closed form
  per triangle), winding-number inside test, convex-shape distance and contacts (convex solver
  per triangle, `Shape::Poly`), mesh–mesh distance by simultaneous tree descent. For static
  geometry; not wired as a geom type (the dynamics model has no non-convex mesh geom).
* **Convex decomposition** (`decompose.rs`): recursive box splits with exact triangle
  clipping plus inside box corners, so the union of hulls contains the solid; a certified
  bound of how far the hulls bulge out (octree branch and bound on the 1-Lipschitz
  distance). The hulls are ordinary `Shape::Convex` geoms.
* **Batches** (`batch.rs`): many environments of one model, one collider per thread,
  bit-identical results for any thread count.

## 9. What the contact solver should know

* **Manifolds** are already reduced as MuJoCo reduces them: ≤ 8 points box–box, ≤ 4 for face
  pairs, ≤ 2 for edges. Every point of a manifold carries its own distance.
* **Persistent ids**: `Contact::key = (geom1, geom2, slot)`; slot 0 is the deepest or first
  point. Slots are stable while the manifold's topology is (same features); a feature change
  renumbers them — match by position within a few millimetres when warm starting across one.
* **Margins and gaps**: contacts in the gap band are generated with `exclude = true`
  (inactive); the solver should keep them for warm starts and ignore them for forces.
* **Ordering** is MuJoCo's processing order (body signature, explicit pairs first), so a
  solver comparing with MuJoCo row by row can rely on it after matching geoms.
* **Accuracy**: every convex distance carries a certified interval (`err`) that contains the
  truth (fuzzed, RESULTS); on random poses it is ≤ 2e-9 m wide, on degenerate symmetric
  poses it can be wider (5.2e-5 m for a coaxial capsule in a cylinder). Analytic pairs are
  exact to rounding.

## 9b. Interface note for the dynamics owner

How the solver consumes contacts (`source.rs`, `contact.rs`):

```rust
let mut col = Collider::new(&model, CollideOptions::default())?; // once; reads mesh files
let mut contacts = Vec::new();                                   // reused every step
// each step, after forward kinematics (Data::xpos, xquat, xmat):
col.contacts(&model, &data, &mut contacts)?;  // forma_dyn::contact::ContactSource; clears; DynError
```

* No allocation per call after warm-up (tested in both manifold modes over 24 moving poses
  whose sweep axis changes, every pass counted); deterministic order
  (MuJoCo's: body-pair signature, explicit pairs merged as `mj_collision` does).
* `Contact`: `geom = [g1, g2]` (MuJoCo order), `pos` (world, midway between the surfaces),
  `frame` (row 0 the normal from g1 to g2, rows 1–2 tangents; `mju_makeFrame`), `dist`
  (negative = penetration), `includemargin` (= margin − gap: the constraint is active for
  `dist < includemargin`), `dim` (condim), `friction[5]`, `solref`, `solreffriction`,
  `solimp` (mixed as MuJoCo 4.1 mixes them), `exclude` (in the gap band: no force, keep for
  warm start), `pair` (explicit pair index), `key`.
* **Warm-start data per pair**: `key = (geom1, geom2, slot)`, slot = index within the pair's
  manifold. Reference mode: slots are stable while the manifold keeps its features; a feature
  change renumbers them — match the previous step's impulses by key, falling back to nearest
  position within the pair (a few mm). Patch mode, for a penetrating pair whose patch was resolved:
  the pair's last `PATCH_POINTS` (16) contacts are the patch-boundary points in a fixed angular order; match those by their index counted
  from the end of the pair's run, the reference points before them by position. The
  collision layer keeps no solver state; its own per-pair caches (mesh support hints) are
  internal and need nothing from the solver.
* Options the collider needs from the model (`filterparent`, `multiccd`, `solmix`,
  `fricmix`) are passed in `CollideOptions` until the proposed `Model` fields (§10) land.
* Batches: `Batch::new(&collider, threads)`, then `batch.collide(&geom_xpos, &geom_xmat,
  &mut per_env_contacts)` with poses environment-major (`e * ngeom + g`).

## 10. Limits and what is not done

* Height fields and SDFs are implemented (§8b) but not verified against the reference:
  forma-dyn's loader rejects `hfield` and `sdf` geoms, so no model reaches the pair gates;
  their gates are closed forms. SDF queries cost ~0.3 ms; plane–SDF and SDF–SDF fail loudly.
* Patch manifolds cost 25–125 µs per penetrating pair (opt-in).
* `maxhullvert` (reduced hulls) fails loudly.
* Convex manifolds can choose different features from MuJoCo near the 5.1° alignment
  thresholds and then differ in point count and placement (deepest point and solver distance
  agree as stated in §6).
* The two normal misses of the 1e-12 gate seen in slice 1 (capsule–box 3.3e-12, box–box
  1.1e-12) were the harness's double-precision closed form: a 40-digit referee
  (`bench/world/collide/normal_referee.py`) puts ours at 5.2e-16 and 7.8e-17.
* Speed targets are not met on mesh- and cylinder-heavy robots (§8).
* Time of impact: conservative advancement bounds the approach speed by `|Δv| + |ω₁|r₁ +
  |ω₂|r₂` (never tunnels; slower than speculative contacts for grazing motion).

Proposed change to `crates/forma-dyn` (read-only for this track), so models carry the options
the collision layer needs:

```diff
--- a/crates/forma-dyn/src/model.rs
+++ b/crates/forma-dyn/src/model.rs
@@ pub struct Disable {
     /// MuJoCo's `solref[0] ≥ 2·timestep` safety clamp (soft mode only).
     pub refsafe: bool,
+    /// MuJoCo's `filterparent` flag: parent–child contact filtering (collision layer).
+    pub filterparent: bool,
+    /// MuJoCo's `multiccd` flag: multi-point convex manifolds (collision layer).
+    pub multiccd: bool,
 }
@@ pub struct Options {
+    /// MuJoCo's `opt.solmix` (0 average, 1 series) and `opt.fricmix` (0 max, 1 geometric,
+    /// 2 min): contact parameter mixing at equal priority.
+    pub solmix: u8,
+    pub fricmix: u8,
--- a/crates/forma-dyn/src/mjcf.rs
+++ b/crates/forma-dyn/src/mjcf.rs
@@ fn read_option
-            "sleep_tolerance",
+            "sleep_tolerance",
+            "solmix",
+            "fricmix",
         ])?;
+        opt.solmix = match a.map.get("solmix").map(String::as_str) {
+            None | Some("average") => 0,
+            Some("series") => 1,
+            Some(o) => return Err(err(el, &format!("solmix '{o}'"))),
+        };
+        opt.fricmix = match a.map.get("fricmix").map(String::as_str) {
+            None | Some("max") => 0,
+            Some("geometric") => 1,
+            Some("min") => 2,
+            Some(o) => return Err(err(el, &format!("fricmix '{o}'"))),
+        };
@@ flags
-                    "filterparent" | "midphase" | "warmstart" | "sensor" | "nativeccd"
-                    | "island" | "autoreset" | "energy" | "override" | "multiccd" | "fwdinv"
+                    "filterparent" => d.filterparent = off,
+                    "multiccd" => d.multiccd = off,
+                    "midphase" | "warmstart" | "sensor" | "nativeccd"
+                    | "island" | "autoreset" | "energy" | "override" | "fwdinv"
                     | "invdiscrete" => {
```

With it, `CollideOptions` would be built from `Model::opt` instead of by the caller.
