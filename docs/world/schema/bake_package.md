# Bake package — `forma.bake/1`

Verified motion handed from the engine to Blender. Written by
`forma_world::bridge::bake::write_bake` (`crates/forma-world/src/bridge/bake.rs`), read
by the worker (`blender/forma_bridge/bakeio.py`) for `motion.push`, `physics.push` and
`events.push`. Design background: `docs/world/research/R7_blender_bridge.md` §6.

## Layout

```
<pkg>/bake.json   manifest (JSON)
<pkg>/keys.bin    all arrays (little-endian, 8-byte aligned)
```

* **Relocatable**: the manifest names buffers by plain file name only (no `/`, `\`, `..`);
  copy the directory anywhere inside the worker's job directory (or a read root).
* **Sealed**: `buffers[]` carries `bytes` and `sha256`; readers refuse any mismatch,
  out-of-bounds reference, unknown dtype, wrong shape or non-finite value.
* **Identity**: the worker uses `sha256(bake.json)` (plus the push arguments) as the push
  id, so pushing the same package twice is a no-op that returns the first result.
  `write_bake` is deterministic (same package → same bytes) and writes `keys.bin` before
  `bake.json`, each via a temp file + rename.

## `bake.json`

```json
{
  "schema": "forma.bake/1",
  "fps": 24.0,
  "frame_start": 1,
  "provenance": {"engine": "forma-world 0.1.0", "seed": 42,
                 "lint": {"worst": "warn", "fails": 0, "warns": 1, "codes": ["M1_SKATE"]}},
  "buffers": [{"name": "keys.bin", "bytes": 12345, "sha256": "…"}],
  "armatures": [{
    "object": "Armature", "take": "walk",
    "bones": ["Hips", "Spine", "…"],
    "frames":   {"buf": "keys.bin", "offset": 0,   "dtype": "<i4", "shape": [F]},
    "rotation": {"buf": "keys.bin", "offset": 96,  "dtype": "<f8", "shape": [F, B, 4]},
    "location": {"buf": "keys.bin", "offset": …,   "dtype": "<f8", "shape": [F, B, 3]},
    "root":     {"buf": "keys.bin", "offset": …,   "dtype": "<f8", "shape": [F, 4, 4]},
    "rest_fingerprint": "0123456789abcdef"
  }],
  "objects": {
    "names": ["crate", "ball"],
    "frames":   {"buf": "keys.bin", "offset": …, "dtype": "<i4", "shape": [F]},
    "matrices": {"buf": "keys.bin", "offset": …, "dtype": "<f8", "shape": [F, N, 4, 4]}
  },
  "events": [{"name": "impact", "frame": 17, "subject": "crate"}]
}
```

| field | meaning |
|---|---|
| `fps` | frames per second the keys were computed at (`FPS_MISMATCH` warning if the scene differs; frames are used as-is) |
| `frame_start` | smallest frame in the package (informational) |
| `provenance.engine` | free-form `name version` |
| `provenance.seed` | master seed of the run that produced the keys |
| `provenance.lint` | summary of the motion-lint report (`LintSummary::from_report`), or `null` |
| `armatures[].object` | armature object name in the scene |
| `armatures[].take` | take name; part of the Action / NLA strip name |
| `armatures[].bones` | unique bone names; bones not listed keep their rest pose (ancestors of keyed bones are keyed at rest) |
| `frames` | host-timeline frames, `<i4`, strictly increasing (gaps allowed) |
| `rotation` | `[F,B,4]` unit quaternions **w, x, y, z**: the bone's rotation in its own rest frame (`PoseFrame::rot`). Readers renormalise; `| |q| − 1 | > 1e-3` is refused |
| `location` | `[F,B,3]` metres in the bone's rest frame, armature-space metres (`PoseFrame::loc`) |
| `root` | optional `[F,4,4]` row-major rigid `world_from_armature` in metres (root motion; `PoseFrame::root`); absent = the armature object is not keyed |
| `rest_fingerprint` | optional; from the pull (`armatures[].rest_fingerprint`). The push refuses with `REST_CHANGED` if the armature's rest pose no longer matches |
| `objects.matrices` | `[F,N,4,4]` row-major rigid `world_from_local` in metres; the object's own scale in Blender is kept |
| `events` | markers; `events.push` creates `FX:<name>` timeline markers |

Conventions: Z up, metres, seconds, row-major matrices; matrices must be rigid
(orthonormal to 1e-5, det > 0, bottom row `0 0 0 1`).

FK convention (shared contract, `Skeleton::fk`): `world_j = world_parent · rest_local_j ·
T(loc_j) · R(rot_j)`. For bones with Blender's default flags (inherit rotation, full scale
inheritance, local location) the values are written straight into the pose-bone
channels (`location / armature_unit_m`, rotation converted to the bone's rotation mode
with continuity). Other flags are solved per frame with `Bone.convert_local_to_pose` so the
evaluated armature-space pose matches the FK result.

## Rust API

```rust
write_bake(dir: &Path, pkg: &BakePackage) -> Result<BakeInfo>   // manifest sha256, buffers
read_bake(path: &Path) -> Result<BakePackage>                   // same checks as the worker
ArmatureKeys::from_clip(object, take, &Skeleton, &MotionClip, with_root, rest_fingerprint)
ObjectTracks::from_trajectory(&Trajectory, frame_start)
LintSummary::from_report(&Report)
```

In memory quaternions are glam (`x, y, z, w`); the file order is `w, x, y, z`.

## What a push does with it

`motion.push` writes one new Action per armature (hashed name `FX_<object>_<take>_<h8>`,
slotted on Blender ≥ 4.4) on a new or reused `FORMA*` NLA track, never touching the user's
actions, F-curves or tracks; every created datablock and changed setting is recorded in a
scene-level revert log (`undo.revert`). Control rigs are routed through a constraint-free
proxy armature that the user's Armature modifiers are retargeted to (recorded and
reverted), or refused with `CONTROL_RIG_UNSUPPORTED`. The result reports read-back
fidelity `{max_rot_deg, max_pos_mm}` of the evaluated pose against the package.
`physics.push` keys objects the same way and sets the rigid-body policy (`kinematic`
default, `remove`, `disable_world`, `keep`).
