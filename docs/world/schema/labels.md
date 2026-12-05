# Physical labels — `forma.labels/1`

Per-sample physical labels of a character clip: generalised state, joint torques, contact
points and forces, COM, ZMP, each with units, reference frame and provenance. Written by
`forma_world::idyn::labels::Labels::write` (`crates/forma-world/src/idyn/labels.rs`) from the
articulated inverse dynamics of `idyn` (fidelity level **L2**, `docs/world/PLAN.md` §9.1).
The matching MuJoCo model is `idyn::mjcf::export` (same bodies, same coordinate layout).

## Layout

```
<dir>/<stem>.npz    flat arrays (uncompressed zip of .npy, numpy.load reads it)
<dir>/<stem>.json   manifest
<dir>/<stem>.xml    (optional, written by the caller) MJCF of the same model
```

```python
import json, numpy as np
man = json.load(open("walk.json")); z = np.load("walk.npz")
tau = z["joint_torque"]          # [T, nb-1, 3]  N·m, child joint axes
```

## Rows and time

Rows are the samples of the motion lint's internal track: the clip is upsampled by an integer
`k = ceil(120 / fps)` (manifest `k`, `rate = k·fps`), so **clip frame `f` is row `f·k`** and
row `s` is at `time[s] = s / rate` seconds from `frames[0]`. Between clip frames the pose is
the lint's Catmull–Rom / slerp-pyramid interpolation.

## Differentiation (manifest `differentiation`)

The same scheme as the lint, so labels and lint agree:

* q: base pose = world pose of the base joint (Hips); ball joint = rotation relative to its
  rest frame (`rest_localᵀ · R_parentᵀ · R_child`).
* q̇: base linear velocity by central differences; angular velocities by the lint's quaternion
  central difference, expressed in the child's axes.
* q̈: base linear acceleration by the second central difference (the lint's COM scheme); angular
  accelerations by central differences of the local angular velocities.
* Imported clips (no contact spans, no phases): base position and angular velocities are first
  smoothed with Savitzky–Golay (9, 3), as in the lint.
* End samples use one-sided differences (first two/last two rows are less accurate).

## Coordinate conventions (MuJoCo-compatible)

* World: right-handed, Z up unless gravity says otherwise (`gravity` in the manifest is the
  world's `WorldRules::gravity`), metres, kilograms, seconds, radians.
* Quaternions are `w x y z`.
* `qpos` = `[x y z qw qx qy qz]` of the free base (world position and `world_from_base`), then
  `[qw qx qy qz]` per ball joint in `bodies[1..]` order. Names: manifest `qpos_names`.
* `qvel`/`qacc` = `[v_world (3), ω_base_local (3)]`, then `ω_local (3)` per ball joint (relative
  angular velocity of the child w.r.t. its parent, in child axes). Names: `dof_names`.
* Generalised forces use the same layout: base `[F_world at base origin, moment about base
  origin in base axes]`, ball joints: the moment the parent applies to the child about the
  joint centre, in child axes.
* `bodies` are in depth-first order (MuJoCo's order for the exported MJCF); body `i` is the
  skeleton joint named `bodies[i].name`.

## Arrays

T = rows, nq/nv from the manifest, nb = bodies, nc = skeleton contact points, nl = judged
anatomical directions. Provenance tags: `exact` (follows from the clip's own keys and the
skeleton), `estimated` with a reason code (see below).

| name | shape | unit | frame | provenance |
|---|---|---|---|---|
| `time` | [T] | s | from `frames[0]` | exact |
| `clip_frame` | [T] | frame | `s / k` | exact |
| `qpos` | [T, nq] | m, quaternion | MuJoCo qpos layout | exact |
| `qvel` | [T, nv] | m/s, rad/s | MuJoCo qvel layout | estimated `FD_CUBIC` / `FD_SG9` |
| `qacc` | [T, nv] | m/s², rad/s² | MuJoCo qvel layout | estimated `FD_*` |
| `body_pos` | [T, nb, 3] | m | world, joint centre | exact |
| `body_quat` | [T, nb, 4] | wxyz | `world_from_body` | exact |
| `body_linvel` | [T, nb, 3] | m/s | world, joint centre | estimated `FD_*` |
| `body_angvel` | [T, nb, 3] | rad/s | world | estimated `FD_*` |
| `qfrc` | [T, nv] | N, N·m | MuJoCo layout | estimated (dynamics) |
| `joint_torque` | [T, nb−1, 3] | N·m | child joint axes | estimated (dynamics) |
| `joint_torque_anat` | [T, nl] | N·m | anatomical axis of the proximal segment, sign per manifest | estimated (dynamics) |
| `joint_power` | [T, nb−1] | W | `τ · ω_rel` | estimated (dynamics) |
| `base_residual` | [T, 6] | N, N·m | free-joint layout | estimated (dynamics) |
| `residual_wrench_com` | [T, 6] | N, N·m | world; moment about the COM | estimated (dynamics) |
| `contact_active` | [T, nc] | 0/1 | per skeleton contact point | exact (declared spans) / estimated `AUTO_CONTACTS` |
| `contact_pos` | [T, nc, 3] | m | world | exact |
| `contact_normal` | [T, nc, 3] | unit | world, NaN when inactive | exact (scene geometry) |
| `contact_force` | [T, nc, 3] | N | world, force on the body, 0 when inactive | estimated (dynamics) |
| `com`, `com_vel`, `com_acc` | [T, 3] | m, m/s, m/s² | world | exact / estimated `FD_*` |
| `zmp` | [T, 3] | m | world, NaN when undefined | estimated (dynamics) |
| `cop` | [T, 3] | m | world, NaN when undefined | estimated (dynamics) |

Identities that hold to round-off and that a consumer may check:

* `qfrc[:, 6:] == joint_torque.reshape(T, -1)`, `qfrc[:, :6] == base_residual`;
* `qfrc == qfrc_inverse(qpos, qvel, qacc) − Jᵀ·contact_force` in MuJoCo with the exported MJCF
  (verified by `bench/world/dynamics/referee.py clip`, max relative error ≈ 2e-15);
* `Σ contact_force + residual_wrench_com[:, :3] == mass·(com_acc − gravity)`.

## Semantics and limits

* **Contacts.** Who is in contact is the lint's labelling (declared `ContactSpan`s, else
  auto-labelled: ≤ 5 mm above a static surface and ≤ 0.1 m/s tangential). A point is active at
  a row if it is in contact at either bounding clip frame. Normal and friction come from the
  surface under the point (default μ 0.6 without one).
* **Forces.** `min_{λ≥0} ‖Gλ − w_req‖² + ε‖λ‖²` over 8-sided friction pyramids inscribed in
  the Coulomb cones (ε = 1e-6 in body-weight units), solved to convergence: the residual is
  minimised first, then the norm of the pyramid-generator weights. The split of load between
  simultaneous contacts is therefore the minimum-norm one — one admissible answer, not the
  measured one (`MIN_NORM_FORCES`). Normal forces are never pulling.
* **Residual.** `base_residual` is the wrench no contact could supply ("hand of god"). Non-zero
  residual means the clip is not dynamically consistent at that row (lint M7 judges it).
* **ZMP** is the zero-moment point of the *required* wrench on the plane of the active contacts,
  defined only for coplanar contacts (normals within 5°, 1 cm) under a normal load > 0.1 BW;
  **CoP** is the centre of pressure of the distributed forces under the same conditions. They
  coincide when the residual is zero.
* **Anatomical torques.** `joint_torque_anat[:, i]` is the joint moment projected on an
  anatomical axis of the proximal segment (rest pose; arms measured from the anatomical
  position), positive = `joint_torque_anat[i].positive` in the manifest (e.g. hip extension,
  knee flexion, ankle plantarflexion), with the limits used by lint M10.

## Provenance reason codes

| code | meaning |
|---|---|
| `RNEA` | floating-base recursive Newton–Euler (verified against MuJoCo `mj_inverse`) |
| `DELEVA_GYRATION` | segment inertia from de Leva (1996) radii of gyration × bone length |
| `CYLINDER_SEGMENT` | segment inertia of a solid cylinder about the bone (no table entry) |
| `HELPER_MASS` | a massless joint given `1e-6·M` so the model is simulable; its ball joint also gets an armature `1e-6·M·H²` |
| `FD_CUBIC` | finite differences on the cubic-interpolated planned track |
| `FD_SG9` | Savitzky–Golay (9, 3) smoothing, then finite differences (imported motion) |
| `MIN_NORM_FORCES` | minimum-norm contact-force distribution (not unique physically) |
| `AUTO_CONTACTS` | contacts found from geometry, not declared by the planner |

Masses and COMs carry the character's own provenance (`mass_provenance`, e.g.
`ANTHROPOMETRIC_TABLE` for the mannequin).

## Manifest keys

`schema`, `level` (`L2`), `character`, `clip {fps, frame_start, frames, seed}`, `rate`, `k`,
`rows`, `gravity`, `mass` (model, including helper masses), `skeleton_mass`, `height`,
`body_weight` (m·|g|), `differentiation`, `dynamics_provenance`, `mass_provenance`,
`inertia_model`, `model_notes` (`PRUNED:n`, `HELPER_MASS:…`, `HELPER_ARMATURE:…`,
`BASE_ANCESTORS_FOLDED:n`, `LOC_IGNORED:…`), `bodies[] {name, role, parent, joint, mass,
inertia_provenance}`, `qpos_names`, `dof_names`, `contact_names`, `contacts_auto_labelled`,
`joint_torque_anat[] {joint, positive, negative, limit_positive, limit_negative, provenance}`,
`torque_limit_source`, `world_bodies`, `arrays[] {name, shape, dtype, unit, frame, provenance,
doc}`, `arrays_file`.
