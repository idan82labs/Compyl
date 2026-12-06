# soft2: our own cloth, rope and soft-body solver (`crates/forma-soft`)

Status of this slice, said plainly: the crate exists, is deterministic, generic over f64/f32,
has a WGSL path checked against its f32 shadow, and meets the rope gates and part of the cloth
gates. It does **not** meet the speed marker (20× over at 20k vertices with self-collision),
the rest gate, the cantilever gate, or the zero-penetration invariant at 20k vertices; the
heavy-box-on-held-cloth coupling is unstable over long runs. Every number below comes from a
command in this document, run on this machine (4 cores of an Intel Xeon, no GPU; load noted
where it mattered). Nothing has run on real GPU hardware.

## 1. Method choice (Step 0)

Candidates: XPBD with small steps (Macklin et al. 2019), vertex block descent (VBD, Chen et
al. 2024; AVBD 2025), projective dynamics, implicit Euler with a preconditioned solver. PD and
Newton–PCG were set aside without a prototype: both need a global linear solve per iteration
(a Cholesky refactor or a multigrid hierarchy each time contacts change), which ports poorly to
compute shaders (R20 §5) and to our determinism rule without a lot of machinery. The two
GPU-native candidates, XPBD and VBD, were prototyped on the same energies (orthotropic
strain membrane, quadratic isometric bending) and measured
(`cargo run --release -p forma-soft --example step0`, output in
`bench/world/soft2/results/step0.txt`; measured before the later solver changes below).

**A — accuracy per unit of work.** A 0.6 m sheet pinned at two corners swings for 0.5 s
(31 × 31 vertices, no damping, one thread). Reference: XPBD at 2,000 substeps; VBD at 200 × 30
(the two references differ by 8.3 mm RMS — wrinkling makes this test chaotic at that level).

| method, budget | ms/frame | RMS error (cotton) | max strain (cotton; reference 0.72 %) |
|---|---|---|---|
| XPBD 20 substeps | 4.6 | 0.186 m | 243 % |
| XPBD 80 substeps | 18.0 | 0.025 m | 28 % |
| XPBD + long-range tethers, 5 substeps | 1.3 | 0.048 m | 175 % |
| XPBD + tethers, 20 substeps | 4.9 | 0.027 m | 36 % |
| XPBD + tethers, 160 substeps | 37.2 | 0.040 m* | 2.4 % |
| VBD 5 × 10 | 14.9 | 0.54 m | 282 % |
| VBD 5 × 40 | 59.5 | 0.38 m | 55 % |
| VBD 10 × 20 | 62.7 | 0.34 m | 29 % |

\*tethers converge to a slightly different motion than the untethered reference.
Denim and the rubber sheet give the same ordering (file above).

**B — cost, 20k-vertex sphere drape, no self-collision.** XPBD (20 substeps) 61.4 ms/frame on
4 threads, 130 ms on 1; VBD 2 × 10: 123 / 210 ms; VBD 5 × 10: 334 / 611 ms (19 vertex colours).

**Other criteria.** *Momentum*: XPBD corrections along translation- and rotation-invariant
gradients are zero-sum; VBD's per-vertex Newton steps are not, so momentum holds only at
convergence. *Hard and unilateral constraints* (tethers, contacts, pins, long-range limits):
native in XPBD, penalty-like in VBD (AVBD adds them). *Parallel structure*: both colour; XPBD
needs element colours (8 membrane, 18 hinge, ~50 distance colours at 20k), VBD 19 vertex
colours. *Determinism*: both bitwise with colouring. *Compute shaders*: both map one thread
per element/vertex; XPBD kernels are smaller.

**Decision: XPBD with small steps**, frozen-direction linearised constraints, graph-coloured
Gauss–Seidel, long-range limits and tethers, a direct solve for rope chains. The measurement
that decides: at every budget we could afford, XPBD+tethers is several times more accurate
per millisecond than VBD here, and VBD was 2–5× slower per frame at 20k.

**What Step 0 also showed — the method's real limit.** Every local iterative method moves load
information about one element per sweep. Cotton's in-plane wave speed is ≈ 270 m/s; at 20
substeps per 1/30 s frame the solver's is ≈ 6 m/s on a 31-row sheet. Two consequences,
measured and still true of the delivered solver:

1. *Dynamic overstretch.* 20k sphere drape, cotton, strain at 2 s: median 2.3 %, p99 30 % at
   20 substeps (with long-range limits; 5 % / 75 % without); 0.8 % / 12 % at 40; 0.3 % / 4.4 %
   at 80 (`--example strain`). Physical cotton under drape loads: ≈ 0.01 %.
2. *Static bias.* With λ reset each substep and one sweep, the fixed point of a substep is not
   the equilibrium: a 41-row rubber strip hangs +188 % too long at 40 × 1, +13.4 % at 40 × 4,
   −0.32 % at 40 × 8, +0.135 % at 40 × 16, +345 % at 10 × 8 (`--example strip`). Static
   answers therefore need converged substeps, stated per gate below. Warm-starting λ across
   substeps removes the bias exactly on small meshes (+0.003 % at 41 rows, 40 × 4) but is
   unstable for stiff ropes and fine cotton, so it is off by default.

The PLAN's GPU target (100k vertices × 80 iterations ≤ 16 ms) is the budget this method
needs; on 4 CPU cores it is out of reach.

## 2. Model and parameters

| element | constraint(s) | compliance | notes |
|---|---|---|---|
| membrane (triangle) | warp `‖F₀‖−1`, weft `‖F₁‖−1`, shear `n₀·n₁` | 1/(k·A) | orthotropic, ν = 0, exact 1-D response at any strain |
| bending (hinge) | `‖Σ Kᵢ xᵢ‖` (Bergou 2006 quadratic) | (A₀+A₁)/B | constant fixed by a cylinder test: k = B/(A₀+A₁) (`tests/derivation.rs`; Bergou's 3/(A₀+A₁) is 3× the plate energy) |
| rope | chain of links, solved **directly** (tridiagonal, Deul & Bender 2014) + three-point bending | L/EA, 1/(EI·l) | attached rigid bodies welded into the solve |
| rod with twist | Cosserat stretch–shear and bend–twist (Kugelstadt & Schömer 2016) | 1/(EA·l), l/(4EI), l/(4GJ) | quaternion per segment |
| solid (tet) | six Green-strain components (St. Venant–Kirchhoff) + det F − 1 | 1/(2μV), 1/(4μV), 1/(λV) | all zero at rest; the stable neo-Hookean pair was linearly unstable at 1/600 s (prestressed constraint, measured), replaced |
| pins / tethers / long-range limits | kinematic particles; unilateral `‖xᵢ−xⱼ‖ ≤ (1+ε)·geodesic` | 0 | ε = strain at 50 N/m (cotton 0.6 %) |
| wind and drag | per-triangle pressure + skin drag, Cₙ = 1.2 (flat plate, Hoerner), C_t = 0.02 (est.) | — | air 1.204 kg/m³ |
| contact | obstacles (analytic SDFs, triangle meshes with pseudonormals), rigid bodies, self (VT + EE with CCD) | 0 | Coulomb static/kinetic in position form |

Frozen directions: every correction direction is taken at the substep start and the value is
linearised along it, so each projection is linear (stable at any rotation per substep) and
conserves linear and angular momentum exactly (`xpbd.rs`). Exceptions, measured: hinges use
the current direction when it differs from the frozen one by > 18° (a curvature vector swings
through zero on a taut rope; a stale one acts explicitly and diverged), and rope links use the
current direction when their transverse wave is not resolved by the step (√(T/μ)·h > L/2);
both trade exact angular momentum for stability.

Materials (`material.rs`, conversions in code): cotton, denim, silk, wool, polyester and canvas
from KES-F measurements in HAPTEX deliverable D3.1 (Tampere University of Technology / MIRALab,
Tables 2–5, 7: EMT → secant stretch stiffness at 500 gf/cm, G → shear, B → bending rigidity,
MIU → kinetic friction, 2HB → bending damping ratio); canvas is the deliverable's jute
hessian. Static friction = 1.2 × MIU is estimated. Ropes: polyester double braid (Langman
Hamilton data sheet; Cortland friction), nylon 3-strand (Marlow; Donaghys weights), manila as
`hemp_rope` (Langman; Donaghys); rope EI/GJ estimated. Rubber and foam solids take the engine
table's values. Names match `world/soft_materials.rs` (cotton, denim, silk, wool, polyester,
nylon_rope, hemp_rope, rubber, foam) plus canvas and rubber_sheet.

## 3. Gates (tolerances fixed before the measurement unless marked)

Commands: `cargo test --release -p forma-soft --features gpu --no-fail-fast` asserts every
suite gate at its original tolerance; the unmet ones **fail** there with their number. The
full per-gate table, including every gate change since the first commit, is
`docs/world/soft2_gates.md`.

| gate | setting | tolerance | measured | result |
|---|---|---|---|---|
| catenary sag, flexible chain, 3 resolutions | direct chain solve, 40 substeps, settle damping | ≤ 0.1 % | +0.0126 / +0.0031 / +0.0008 % at 64 / 128 / 256 links; order 2.00 | **met** |
| rope pendulum period (10 kg bob, nylon, 5°) | 80 substeps | ≤ 0.3 % | +0.0010 % vs exact compound pendulum incl. rope mass and static stretch | **met** |
| hanging strip static stretch, rubber sheet | 80 × 16, settle damping | ≤ 0.5 % | +0.024 / +0.003 / +0.001 % (3×11, 5×21, 9×41) | **met** |
| resolution independence (same strip) | same | band ≤ 0.5 % | 0.023 % | **met** |
| hanging strip, cotton | 80 × 16 | ≤ 0.5 % | +0.085 / +0.003 % at 11 / 21 rows; **+111.8 %** at 41 rows (−0.94 % at 320 × 16, −1.30 % at 640 × 4) | **not met** (41 rows) |
| cantilever vs beam theory (δ/L ≈ 4 %) | 80 × 16, settle damping | ≤ 3 % | cotton +1,635 … +2,191 %, denim +1,545 … +2,181 % (n = 8–32); +87 % at 64 iterations on a 30× larger strip | **not met** (4th-order operator: Gauss–Seidel does not converge at any affordable budget) |
| Cusick drape, cotton | 40 × 4, self-collision | DC in 0.30–0.63 (engine table's cited range) | 0.386; 0 self-intersections | met |
| linear momentum, no contact | default | ≤ 1e-12 rel. | cloth 4.2e-13, rope 4.9e-13, tet solid 2.0e-12 | met for cloth, rope; **not** for the solid |
| angular momentum, no contact | default | ≤ 1e-12 rel. | solid 8.2e-12; cloth 5.9e-10, rope 8.0e-8 (direction guards) | **not met** (exact, 1.8e-13 / 3.0e-13, only with the guards off, which diverges on taut ropes) |
| coupled linear momentum (ball into cloth, zero g) | default | ≤ 1e-12 rel. | 1.76e-12 (angular 1.2e-3) | **not met** (rounding level) |
| energy never increasing | hanging cotton, 20 substeps | no rise > 1e-9 J | largest one-frame rise 0.83 J (with tethers: 0.12 J at 20 substeps, 0.012 J at 80, 1.5e-5 J at 320) | **not met** at real-time budgets (spurious stretch energy) |
| determinism | sphere drape with self-collision | bitwise | identical hashes at 1, 2, 4 threads, f64 and f32 | **met** |
| zero penetration | sphere drape 41², every substep of 60 frames | 0 | 0 crossings, 0 obstacle penetrations (`--example debug_self`) | met at 1.7k vertices |
| zero penetration | sphere drape 141² (20k), frame 60 | 0 | **81** edge–triangle crossings, 0 obstacle penetrations | **not met** at 20k |
| layering: five-sheet stack | 31² sheets, 4 s | 0 crossings, stable | **1,082** crossings (Blender: 10,003) | **not met** |

## 4. Coupling and rest

Rigid side is a trait (`coupling::RigidSide`: poses, generalised inverse masses, position-level
impulses per substep); `RigidSet` is the reference implementation. Contacts and attachments
exchange equal and opposite impulses each substep; ropes weld attached bodies into their
direct solve; a taut tether removes a particle's mobility along it in contacts (local Schur
complement), so a heavy body on held cloth loads the pins.

| scene (41² cloth / 41-link rope) | result |
|---|---|
| rope lifts a 1 kg box at 0.2 m/s | lifts; rope speed 0.2000 m/s at 4 s (the pull speed) |
| hanging sign, 2 kg on two ropes | holds; rope length 0.5000 m; swing decays |
| cloth dragged by a kinematic bar | follows at 0.500 m/s; 24 ms/frame; 0 penetrations |
| 0.3 kg box dropped on cloth held at corners | caught by the tethers, but jitters and **diverges after ≈ 9 s** (68 m/s); not acceptable |

Rest (`--example rest`; at rest = all particles and bodies < 1 mm/s), **not met**:

| scene | stated | measured |
|---|---|---|
| cloth on a box (49²) | 6 s | 1.7 mm/s at 12 s; ≤ 5 mm/s over the next 10 s; falls asleep; a poke did not register as waking |
| box on held cloth (41²) | 3 s | diverges (above) |
| tablecloth (73 × 57) | 4 s | 6–8 cm/s at 10–20 s; never asleep; wakes when poked |

Sleeping is energy-based (an object sleeps when ½ΣmV² stays below ½M(0.2 mm/s)² for 0.5 s and
no dynamic body touching or attached to it is faster) — it is a tolerance, not a derivation.
The residual motion is the unconverged stretch of §1 working against friction.

## 5. Speed (this machine: 4 cores, no GPU)

| case | ms per 1/30 s frame |
|---|---|
| 20k sphere drape, self-collision, 4 / 2 / 1 threads | 806 / 1,223 / 2,154 (marker 40) |
| 20k sphere drape, no self-collision, 4 threads | 98 |
| 100k sphere drape, no self / with self (first frames) | 212 / ≈ 1,000 |

Profile at 20k with self-collision (4 threads): self-contact passes 67 %, broad phase 18 %,
bending 6.5 %, membranes 2.8 %, obstacles 2.4 %, prediction 1.2 %. Thread scaling 1→2→4:
1.76×, 2.67×. Main costs: the continuous-collision fail-safe passes (up to 64 per substep) and
the swept-box broad phase every 4 substeps. The marker is missed by 20×.

## 6. GPU

`--features gpu`: WGSL kernels (`gpu/soft.wgsl`) for prediction, membranes, hinges, distance
limits, analytic obstacles with friction and velocities, through wgpu 31 (the renderer's
layer), one dispatch per colour, 2-D grids (≤ 65,535 groups per dimension), 13 bindings.
Self-collision, ropes, coupling and wind stay on the CPU in this slice.

Checked on the software Vulkan adapter (lavapipe) against the f32 CPU shadow
(`cargo test --release -p forma-soft --features gpu --test gpu_shadow`): **bit-identical for
the first three frames** (no contact yet); from first contact friction's static/kinetic switch
amplifies last-bit differences at the same rate as f32-vs-f64 on the CPU (GPU vs f32: RMS
3.6 mm after 10 frames on the current commit, 1.6 mm when first measured; f32 vs f64: 6.8 mm). The tolerance stated before the run (RMS ≤ 0.1 mm
at 10 frames) **failed**; a second criterion set after seeing the data (device divergence ≤
precision divergence every frame) also **failed** once (frame 5: 0.129 mm vs 0.093 mm). The test
asserts the pre-stated tolerance (and fails) plus the pre-contact bit-identity.

Real-GPU timing is out of reach here. One command for the owner's machine:

    cargo run --release -p forma-soft --features gpu --bin soft2-bench -- gpu --n 317 --frames 60

(100k vertices; prints adapter, ms/frame and vertex-substeps/s.) On lavapipe: 149 ms (20k) and
465 ms (100k) per frame — CPU emulation, not a GPU number. R20 §5 context: VBD on an RTX 4090
≈ 1.8 × 10⁹ vertex-iterations/s.

## 7. Baselines

`bench/world/soft2/run_baselines.sh` runs our solver and Blender 5.3's cloth (bpy, Cotton
preset unchanged, quality 5 and 15, self-collision on) on the same scenes and scores both with
the same referee (`--example referee`: edge–triangle crossings, vertices inside the scene's
obstacles, frame-to-frame speed). Raw output: `bench/world/soft2/results/baselines.txt`
(4 cores, load 2–4 during the runs). Worst over all frames, final speed at the last frame:

| scene (vertices, frames) | ours: ms/frame · crossings · inside obstacles · final speed | Blender q5: ms/frame · crossings · inside · final speed |
|---|---|---|
| sphere drape (3,721, 120) | 213 · 17 · 0 · 0.31 m/s | 78 · 804 · 240 · 0.22 m/s |
| box drape (3,721, 180) | 58 · 12 · 1 · 0.011 m/s | 62 · 0 · 806 · 0.11 m/s (cloth fell through the box) |
| tablecloth (4,161, 120) | 57 · 0 · 0 · 0.26 m/s | 52 · 158 · 78 · 0.65 m/s |
| flag in wind (651, 120) | 15 · 0 · 0 · 0.06 m/s | 6.4 · 0 · 0 · 0.0008 m/s (Blender's wind field barely moves the preset's heavy cloth: not comparable) |
| five-sheet stack (4,805, 120) | **2,285** · **1,082** · 0 · 0.056 m/s | 29 · 10,003 · 1,232 · 0.12 m/s |
| sphere drape 20k (19,881, 30) | 935 · 65 · 0 | q5: 487 · 53,565 · 7,397; q15: 1,262 · 8,747 · 106 |
| sphere drape 20k, no self-collision | 93 · (2,409: no self-collision) · 0 | — |

Read plainly: on penetration we are far better than Blender's default everywhere, but not at
zero (sphere drape, box drape at 3.7k, the stack, 20k); on time we are 2–3× slower than
Blender quality 5 except on the box drape and tablecloth, and the stack is 80× slower (the
fail-safe passes). Published context (R20 §5): VBD on an RTX 4090 ≈ 1.8 × 10⁹
vertex-iterations/s; ours on 4 CPU cores: 4.3 × 10⁶ vertex-substeps/s without self-collision,
4.3 × 10⁵ with it.

Pictures (`docs/world/evidence/soft2/`, top row ours, bottom row Blender, Cycles CPU renders of
the same OBJ frames, `bench/world/soft2/render_compare.py`): `drape_sphere.png`,
`drape_box.png`, `tablecloth.png`, `flag.png`, `stack.png`; ours only: `hanging_sign.png`,
`box_on_held_cloth.png` (Blender's cloth does not couple two ways with rigid bodies, so it has
no equivalent run).

## 8. Moving the engine's soft spec onto this crate (proposed follow-up, not done here)

1. `sim/soft.rs`: replace the library soft bodies with a `forma_soft::SoftWorld<f64>` built
   from `SoftScene` — `ClothSpec` (rect/disc/mesh, `over_body`) → `ClothMesh` + `add_cloth`;
   `RopeSpec` → `add_rope` (or `add_rod` when twist matters); `SoftPropSpec` → tetrahedralise
   (the existing cover) → `add_solid`; `Pin::world` → `pin`; `Pin::body` → `SoftWorld::attach`.
2. Implement `coupling::RigidSide` for the engine's rigid simulator (pose, generalised inverse
   mass, impulse at a point per substep) and drive substeps from `SoftSim::step`; gravity from
   `WorldRules::gravity`.
3. Materials: map `SoftMaterial` rows to `material::Fabric`/`Rope`/`Solid` by name (names
   already match); provenance labels as today, plus the solver label from `Params`.
4. Lints and queries (`sim/soft_lint.rs`) unchanged; `metrics.rs` gives the same
   penetration/self-intersection counts.
5. The three tests marked as measured gaps (`soft_drape` box, `soft_coupling` 0.3 kg box,
   `soft_api` tablecloth settle) would **still fail** on this crate today (§4): this slice does
   not close them.

## 9. What would close the gaps

- Convergence (stretch, statics, rest, energy): a global component per substep — a coarse-grid
  correction or a direct solve of the linearised membrane system (the rope case shows the
  effect: exact statics at the same budget) — or the GPU budget of PLAN §14 (80 sweeps).
- Bending statics (cantilever): the same, more so (4th-order operator).
- Self-collision cost: fewer fail-safe passes (impact zones instead of repeated Jacobi), broad
  phase incremental between substeps; 20k crossings: per-pair CCD with a time of impact
  instead of end-of-substep projection.
- Heavy rigid on light cloth: solve contact, tethers and the body jointly (a small Schur system
  per body) instead of Gauss–Seidel exchanges at 4,000:1 mass ratios.

## 10. Slice 2: global solve, momentum, coupling, self-collision, GPU (2026-12-06)

Gate-by-gate numbers are in `docs/world/soft2_gates.md`. This section explains the method behind them.

### 10.1 Choosing the solver by measured error against time

Two static gates, both on this machine, single-threaded (`--example solver_compare`):

| case | solver | wall | error |
|---|---|---|---|
| cotton strip, 9 × 41 | XPBD, 80 substeps × 16 iterations | 8.36 s | +111.8 % |
| cotton strip, 9 × 41 | Newton, 1 substep | 0.31 s | +0.001 % |
| cotton cantilever, n = 16 | XPBD, 80 × 16 | 1.73 s | +2,090 % |
| cotton cantilever, n = 16 | Newton, 4 substeps | 0.24 s | −2.18 % |

**Chosen:** backward Euler as the minimisation of the incremental potential, solved by Newton's method. The details:
- **Line search:** Armijo, in difference form, so that rounding of the two energy totals does not decide it.
- **Hessians:** Gauss–Newton element Hessians. A projected exact membrane Hessian is available, but on the drape it measured the same iteration count at about 7× the assembly cost.
- **Linear solve:** sparse supernodal LLᵀ with an AMD ordering, run sequentially, so results are identical at any thread count.
- **Momentum:** the closed-system projection below.

XPBD stays as the labelled preview mode.

Not measured against Newton on these gates: VBD (our prototype from step 0) and projective dynamics / ADMM. The comparison for them rests on the literature (§10.6).

The Newton solve converges in 1 iteration per step at a static state. On the falling drape it converges linearly at a ratio of ½ per iteration (a near-singular Hessian in the buckling directions), so the velocity tolerance is 1e-9 m/s for the static gates and 1e-5 m/s for the dynamic drape. At 1e-5 m/s that is about 14 iterations per solve and about 1 s per frame for the 2,791-vertex drape.

### 10.2 Bending: the hinge energy is inconsistent; plate triangles replace it

A direct linear solve of the hinge bending energy alone (no dynamics, no membrane) puts the cantilever tip at +57 / +43 / +34 % (n = 8 / 16 / 32). It tends to about +25–30 %, not to zero. The energy of smooth shapes is right (cylinder, saddle and dome match a ν = 0 plate; twist is 2× stiff), but the equilibrium exploits a zigzag curvature mode along the strip. This is an operator-consistency failure, not a solver failure.

The global solve therefore uses **rotation-free plate triangles** (basic plate triangle, Oñate & Zárate, IJNME 2000 [unverified]):
- **Curvature:** constant per triangle, S = Σᵢ θᵢ|eᵢ|/(2A) tᵢtᵢᵀ, from the three edge dihedral angles.
- **Plate:** orthotropic ν = 0, with Huber's twist term 2D66 = √(D11·D22).
- **Clamped edges:** an edge next to a fully pinned triangle counts its jump twice. There the mid-edge slope is the rigid side's slope (Morley's mid-edge condition), not the average.

Gradients are checked against finite differences.

Cantilever result: −3.43 / −2.18 / −1.27 % at n = 8 / 16 / 32, shrinking. The remaining error is first order and comes from the diagonal-edge jumps of the linear interpolant. A Morley element with mid-edge rotation unknowns would remove it.

### 10.3 Momentum by construction

At the end of each substep of a closed system (no pins, no obstacle or ground contact, no kinematic body, no air or settle damping), the velocities are corrected by the least-kinetic-metric rigid field δv = a + b × (xₙ − o). The correction makes P and L equal Pₙ + hMg and Lₙ about the centre of mass o.

Since xₙ₊₁ = xₙ + h vₙ₊₁, Lₙ₊₁ = Σ (xₙ − o) × m vₙ₊₁ (+ body spins). So these six linear conditions on vₙ₊₁ conserve both quantities to rounding, whatever the elastic solver did. Backward Euler alone loses L by h Σ m vₙ₊₁ × vₙ per step, and the first-order rigid rotation loses more.

Internal forces conserve P and L in the continuum, so the correction removes integration and rounding error only. Rigid bodies take part through `RigidSide::momentum_state` and `RigidSide::adjust_velocity`.

### 10.4 Rigid coupling

Exchanging contact impulses every substep fails for a heavy body on light cloth, with either cloth solver: the box falls through.

**Joint solve.** `NewtonSolver::solve_joint` (`Params::joint_rigid`) makes each dynamic body six unknowns of the same Newton system:
- **Inertia:** translational and rotational.
- **Contact:** an incremental-potential-contact log barrier on every nearby particle's distance to the body surface, with exact gradients in the particle, translation and rotation. Fixed and sleeping particles still support the body.
- **Linear solve:** block elimination. The cloth factor is solved for 6B + 1 right-hand sides, then the bodies' dense Schur complement.
- **Line search:** rejects any step with a distance ≤ 0.

**What made it hold.** It held the box only once the tethers and cloth–obstacle contact moved into the same solve as well (`NewtonOptions::{obstacles, limits}`):
- tethers become one-sided springs;
- obstacle contact gets a barrier and a lagged smooth-Coulomb friction (the incremental-potential-contact form).

Before that, the XPBD passes after the solve broke feasibility every substep, and the box bounced off.

**Box on held cloth (cotton, 0.3 kg box).** The box rests on the cloth at z = 1.0029 m, at rest by about 4.5 s (3.96 mm/s at 3 s; 1.4e-13 m/s at 13 s), cloth asleep. A 0.5 m/s poke of one vertex does not raise any speed above 1 mm/s within a frame (the implicit solve absorbs it).

**Mass ratios, 60 s** (`--example mass_ratio`, energy = cloth + box): see `soft2_gates.md` B2. Not in the joint contact yet: friction between body and cloth (the body slides freely on the cloth).

**What `crates/forma-dyn` would need to provide** for an articulated body in the joint solve:
- body world poses and spatial velocities (it has `body_velocity`);
- point Jacobians and the generalised mass matrix, or the operational-space inverse inertia at a contact point (`jac::point_kin` is a start);
- an external wrench or impulse input per body;
- a predict / correct / finish split of `step`, matching `RigidSide::begin_substep`, `apply_correction` and `end_substep`.

### 10.5 Self-collision: a guaranteed last resort

After the final obstacle pass of each substep, every broad-phase candidate pair is tested in two ways: for a crossing during the substep, and for a static edge–triangle intersection between features incident to the pair at the end state. The particles of a failing pair are put back to their start-of-substep positions, and the test repeats.

This terminates, because a fully reverted pair cannot fail and the fully reverted state is the previous, valid one.

Measured: 0 crossings on the 41² drape after every substep, on the 20k drape every frame, and on the five-sheet stack. The cost is high and reverted particles stick (the tablecloth needs about 35k reverts in 4 s). The interactive answer is a method guaranteed by construction at lower cost (§10.6), on the GPU.

### 10.6 Literature (tags: [opened] full text read; [abstract]; [unverified] from memory)

**Implicit solvers:**
- Baraff & Witkin 1998 [opened]: one Newton step per frame, 50–100 CG iterations at 6k nodes.
- IPC (Li et al. 2020) and codimensional IPC (Li, Kaufman, Jiang 2021) [opened]:
  - projected Newton with CHOLMOD and a CCD-bounded line search;
  - intersection-free at every iterate;
  - third-party CPU timings of 1.85–2.23 min/frame at 103–224k elements.

**Preconditioners:**
- Smoothed-aggregation multigrid (Tamstorf, Jones, McCormick 2015) [opened]: 0.39× block-Jacobi PCG at 961 vertices, 2.2× at 90k, 9–11.6× at 1M.
- GPU multilevel additive Schwarz (Wu, Wang, Wang 2022) [opened]:
  - about 4× Jacobi-PCG;
  - 25.9 ms at 76k vertices on an RTX 3080.

**VBD (Chen, Liu, Yang, Yuksel 2024)** [opened]:
- Newton is far superior per iteration.
- 230k vertices in 15 ms on an RTX 4090.
- Poor convergence at stiffness ratios of 1:10,000.
- Contact is not guaranteed penetration-free.

**Position-based and projective methods:**
- Projective dynamics [opened]: linear convergence, implicit damping.
- XPBD [opened]: "artificial compliance" at low iteration counts.
- Small Steps [opened]: only an O(Δt) error remains.

**Bending against measurement:**
- Clyde, Teran, Tamstorf 2017 [opened]: tensile fits within 0.8–5.1 %, but cantilever angles of 23.7–54.6° against a 41.5° target.
- Feng et al. 2022 [opened]: 0.7–2.6 mm drape error with nonlinear dihedral bending.

**Penetration-free self-contact:**
- Tight Inclusion CCD [opened]: 0 false negatives at about 0.75 µs per query.
- Offset geometric contact (Chen et al. 2025) [project page]: 246k vertices over 50 layers at 6.3 ms per step on an RTX 4090.
- GPU repulsion (Wu et al. 2020) [opened]: 56k vertices at 38–72 FPS.

**Mass-ratio coupling:** no paper I opened reports Newton-type stability across rigid–cloth mass ratios of 100:1 to 10,000:1.

### 10.7 GPU

The WGSL now uses CPU-ordered dot and cross products, and division and square root corrected to the correctly rounded result:
- error-free two-product and two-sum transforms;
- an exact sign test at the midpoint between neighbouring floats;
- the `exact_math` override.

Bit-identity with the f32 CPU shadow now holds for 69 substeps (it was 65). Then a 1-ulp difference appears in a near-zero coordinate before contact, and friction amplifies it to 3.9 mm RMS at 10 frames. Cause not isolated. Candidate: subnormal flush-to-zero on the software adapter, which the CPU shadow cannot mimic without unsafe code.

The owner's benchmark command is unchanged (§6).

### 10.8 Garments on a moving skinned body: the interface (`forma_soft::garment`)

What the clothed-people builder provides, and what it gets back:

| need | interface | notes |
|---|---|---|
| body as a moving collider | `SkinnedBody::new(name, tris, rest_positions, mu_k)`, then `set_frame(positions, dt)` once per frame, before `SoftWorld::step` | Positions are interpolated linearly to every substep end. Contact is a barrier inside the global solve, against the body's closest triangle (BVH, signed by pseudonormals; the body mesh must be closed). Friction is relative to the surface velocity interpolated from the vertex velocities. |
| garment rest shape and seams | `ClothMesh` with `tri_uv` (each triangle's pattern coordinates): panels sewn by welding vertices, so a tube (skirt, sleeve, shirt) is one mesh and bends across its seams | `garment::tube_garment` builds frustum and cylinder tubes. XPBD hinges need per-vertex coordinates, so these meshes require the global solve (`Solver::Newton`). |
| attachment to the body | `SoftWorld::body_attach: Vec<BodyAttach { particle, body, vertex, offset }>`, with the particle pinned in the builder | Each substep, the particle is scripted to reach the body vertex plus the offset (waistband, shoulder line). |
| layered garments | one cloth object per garment; layers meet through self-collision (and the freeze fail-safe) | |
| sleeping when the body is still | automatic: while any skinned vertex moves faster than 0.1 mm/s, the garments are kept awake; otherwise the usual energy-based sleep applies | |
| what comes back | `model.positions()` per frame; `SkinnedBody::signed_distance` for checks | |

The test scene is `--example walking_figure` (a capsule figure walking for 3 s, then standing, wearing a skirt and a loose shirt). Its measured numbers are in `soft2_gates.md` (gate E1).

What the clothed-people builder should send:
- a closed body mesh per character, with per-frame vertex positions;
- garment patterns as triangle meshes with per-triangle pattern coordinates (or per-vertex coordinates for open panels);
- the attachment vertices.

### 10.9 Evidence (2× sheets; settings stated)

The settings are matched where the two solvers allow it:
- same meshes (61² vertices), same scene sizes, frame rate 30;
- Blender cloth: the "Cotton" preset unchanged, quality 5 solver steps per frame, collision and self-collision distance 1 mm (runs from slice 1);
- ours: the global solve, 4 substeps per frame, barrier distance 1 mm, velocity tolerance 1e-5 m/s;
- Cycles: 32 samples at 960 × 720 per cell.

**`drape_sphere_newton.png`** (top: ours; bottom: Blender; t = 0, 0.5, 1.5, 4 s)
- **Ours:** the cloth wraps the sphere with smooth, broad folds, and our referee counts 0 crossings and 0 obstacle penetrations in every frame.
  - Weaknesses: a few long, very straight vertical creases on the sides look artificial (not diagnosed: reverted particles or lagged friction holding a fold). The cloth is still sliding at 4 s (0.37 m/s).
  - Cost: 11.7 s per frame on 4 loaded cores.
- **Blender:** the sphere's top shows through the cloth (interpenetration), and the folds are crumpled and noisy.

**`drape_box_newton.png`** (t = 0, 0.5, 1.5, 6 s)
- **Ours:** the cloth hangs over the box with four corner folds.
  - A thin grey line shows along the box's top edges. Contact acts on cloth vertices only, so a cloth triangle can cut through the box's sharp edge between its vertices. Edge–triangle contact against obstacles is missing.
  - Still moving at 2.8 cm/s at 6 s (rest gate R1 not met).
  - Cost: 8.9 s per frame.
- **Blender:** at quality 5 the cloth falls through the box and lies on the ground around it (806 obstacle penetrations by our referee in slice 1).

**`walking_figure.png`** (ours only; t = 0, 1.5, 3, 8 s)
- The skirt swings with the legs and folds over them. It stays outside the body (deepest penetration 0.00 mm) with 0 crossings.
- The shirt barely moves: wool at this resolution is stiff, and nothing pulls on its hem. It looks like a rigid tube.
- Both garments share one colour, so the layering is hard to read.
- The hem is still swinging 5 s after the figure stops.

### 10.10 Checked against `garment::Drape` (figures.md §6) and what differs

| Drape field | how forma-soft takes it | difference, and the adapter needed |
|---|---|---|
| rest mesh (`vertices`, quad `faces`, on the solved body) | `ClothMesh` with per-triangle pattern coordinates `tri_uv`, initial `pos` | Drape's rest shape is 3D, not flat. Adapter: split quads into triangles and unfold each rest triangle isometrically into its own 2D frame to get `tri_uv`; rest dihedrals come from the 3D rest (already supported by the plate triangles). Drape gives no warp direction, so anisotropic fabrics need a convention (for example warp along the limb or trunk axis). |
| `attach[i] = [body_vertex, offset_m]` along the smoothed skin normal | `BodyAttach { particle, body, vertex, offset }` | Ours is a fixed world vector, which is wrong once the body rotates. To do: the offset along the body vertex's current normal. |
| `pins` | `SceneBuilder::pin` plus `BodyAttach` | same |
| `seams` (vertex pairs) | welded vertices (one mesh) | Adapter: merge each seam pair at load, then rebuild `tri_uv` from the rest triangles. |
| `hems`, `weights` | not used | Weights could seed the first guess (garment::pose); not needed for the solve. |
| posed body as collider | `SkinnedBody::set_frame` per frame (closed mesh) | Drape bodies are skinned meshes, so this matches. A non-closed body mesh needs unsigned-distance contact (to do). |
| `fabric {name, areal_density, thickness}` | `Fabric` (full KES set) | Drape carries only density and thickness, so stiffness and damping must come from a fabric table keyed by name. |

### 10.11 Dependencies

- `faer` `=0.24.4`: pure-Rust sparse supernodal LLᵀ with an AMD ordering, used only through its sequential mode (`Par::Seq`), so results do not depend on the thread count.
- `dyn-stack` `0.13`: the workspace buffers faer's low-level API needs.

Both were accepted by the lead (2026-12-06). Default features are off except `std`, `sparse-linalg` (faer) and `alloc` (dyn-stack).

## 11. Slice 3: contact convergence and energy at impact (2026-12-06)

### 11.1 Why the solve converges slowly in contact (diagnosis)

Every number here is from `soft2-bench drape_sphere --n 41 --newton` (4 substeps per frame at
30 fps, tol 1e-5 m/s), traced with `NEWTON_TRACE=from:to`. It prints, per iteration, the
line-search α, the contact step bound, the step in velocity units, the decrement ∇E·p, the
active obstacle contacts, and the particle with the largest step.

At the first contact solve (solve 14, 9 active contacts), every step is full (α = 1, no cuts,
step bound 1), yet the step shrinks only linearly, from 1.2e-1 m/s to 1.4e-4 m/s after 50
iterations. Changes that left this unchanged (the iteration-49 step stayed at 1–5e-5 m/s, or
the solve still ended at 48–50 iterations):
- friction off;
- friction ε_v ×10 and ×100;
- self-contact out;
- barrier stiffness κ ×0.01, ×100 and ×10⁴;
- d̂ = 1e-4;
- adding the obstacle curvature term κB'∇²φ, projected or not;
- bending removed.

Two changes helped only partly:
- d̂ = 1e-2: 25 iterations;
- stretch limits off: faster at first, then a plateau at about 4e-5 m/s.

The cause is the **membrane Hessian in compression**. The Gauss–Newton Hessian, and the
per-element PSD projection of the exact one, drop the negative curvature of compressed elements.
With the exact, unprojected membrane Hessian the same solve converges quadratically in 13
iterations. This is the failure Longva et al. 2023 ("Pitfalls of projection: a study of
Newton-type solvers for incremental potentials", arXiv 2311.14526 [opened]) describe:
projected Newton loses Newton's rate, and its shortened steps make a step-length criterion
misleading.

Once the cloth folds, the exact system is genuinely indefinite: compressed elements buckle,
since the negative curvature k·c/|f| ≈ 10 N/m is far above m/h² ≈ 1.4 N/m. So exact Newton
cannot be used throughout. Implemented as `MembraneHessian`:
- `Exact`: project on demand, the paper's Algorithm 1 (exact, then 4 projected iterations after
  a failed factorisation; project after a cut step).
- `Kinetic`: Kinetic Newton, the paper's Algorithm 2 (inertia regularised as M/(βh)²).
- An acceleration-residual stopping test `accel_tol`, max |∇E_i|/m_i in m/s² (the paper's §8.3).

Variants measured worse and removed:
- absolute-value eigenvalue filtering: 50 iterations every contact solve;
- an inertia-bounded projection: linear, rate about 0.95.

| 41² sphere drape | iterations / solve | mean ms / frame | unconverged solves |
|---|---|---|---|
| 6 frames, Gauss–Newton, acceleration tol 0.01 | 20.4 | 1,625 | 6 / 24 |
| 6 frames, project on demand | 15.1 | 2,147 | 3 / 24 |
| 6 frames, Kinetic Newton | 18.8 | 1,599 | 5 / 24 |
| 20 frames, Gauss–Newton, self-contact out, acceleration tol 1 m/s² | 28.7 | 2,291 | 14 / 80 |
| 20 frames, project on demand, same | 28.6 | 4,268 | 11 / 80 |
| 20 frames, Kinetic Newton, same | 38.6 | 3,585 | 48 / 80 (392 particles frozen) |
| box on held cloth 41², 60 frames, Gauss–Newton | 12.9 | 1,089 | 1 / 240 |
| box on held cloth 41², 60 frames, project on demand | 12.8 | 1,095 | 2 / 240 |

**Target (≤ 5–8 iterations per substep in sustained contact): not met.** Project on demand saves
iterations at first contact but costs more per iteration, so Gauss–Newton stays the default.
The 6-frame and box rows were measured before the convergence-measure fix below.

### 11.2 Two defects found on the way

1. **Convergence measured on the cut step.** The stopping test compared α·p, not the Newton
   direction p, against `tol·h`. A step shortened by the contact step bound read as converged.
   From frame 11 of the drape (self-contact pairs present), every solve stopped after 1
   iteration with an acceleration residual of 3e7 → 7e9 m/s². Fixed: ‖p‖∞/h, as in IPC.
2. **Self-contact pairs that start inside their thickness.** The broad phase bounds motion from
   the start-of-substep velocities. The solve can move further, so a pair missing from the list
   can fold inside its thickness unseen; seen at the free corner (vertex 41 over triangle
   0-1-42, 0.09 mm against 0.61 mm). Its barrier is then infinite at every trial point, the line
   search fails, and the cloth stays where it is. This is also why the **10,000:1 box falls
   through** when self-contact is on (box z = −27 m at 3 s, at 7e0412f and now). The B2 row's
   "stable at every ratio" was measured before self-contact moved into the solve (78be4c3).
   Changes:
   - Such pairs now get a reduced thickness for that solve (`self_thinned`), which keeps the
     distance above zero.
   - A per-particle displacement budget with the matching step bound (`self_budget`) was built
     and measured worse (62k pairs, 67/80 unconverged), so it is off.

   **Open:** with self-contact inside the solve, the drape's acceleration residual still grows to
   about 1e9 m/s² once the cloth folds, and the freeze guard fires (2,109 particles in 20 frames).
   Without it (self-contact projected after the solve) the residual stays at about 0.2 m/s², with
   0 freezes and 0 crossings at frame 20.

### 11.3 Energy at impact (box on held cloth)

`--example mass_ratio` now prints the change of each term over the worst frame: cloth kinetic,
gravity and elastic, box kinetic and gravity, and the contact potential stored in the barriers
(`NewtonStats::contact_energy`).

The large rises came from the **accounting**. Hard stretch limits are one-sided springs
(k = 1e5) inside the solve, but `SoftWorld::energy` skipped them. At 10,000:1 the worst frame
(0.37 s) showed box kinetic +796 J and box gravity +346 J while the counted elastic energy fell
by 78 J: energy released from the unlisted limit springs. With the limit springs counted
(self-contact out, Gauss–Newton, 3 s):

| ratio | before (largest one-frame rise) | after |
|---|---|---|
| 1:1 | 1.45e-7 J (60 s) | not re-run yet |
| 100:1 | 4.04 J at 0.27 s | 2.2e-5 J at 2.17 s (with the contact potential: 8.9e-5 J) |
| 10,000:1 | 1,064 J at 0.37 s | 0 J |

Gate: ≤ 1e-9 J. Still not met at 100:1.
