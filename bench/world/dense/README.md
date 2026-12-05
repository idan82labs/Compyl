# T36 — dense scenes: ours (flat, two-level, two-level + LOD) against Cycles CPU

Three seeded scenes (`src/scenes.rs`, also used by `crates/forma-render/tests/dense_*.rs`):

| scene | what | instances | moving | unique triangles | instanced triangles |
|---|---|---|---|---|---|
| `machine` | 6×6 gear stacks (gear, shaft, 8 bolts, 8 washers, 8 nuts each) on a plate, 400 frame bolts | 1,337 | 936 | 3,532 | 952,332 |
| `warehouse` | 20 racks × 5 shelves × 20 open bins × 50 threaded bolts (4 variants of ≈10⁴ triangles), 1,000 crates on a conveyor | 103,021 | 1,000 | 41,846 | 1,041,734,162 |
| `street` | 600 m street, two rows of unique buildings (framed, mullioned windows, railed balconies), 300 instanced cars | 378 | 300 | 10,471,394 | 10,592,174 |

## Run

```bash
cd bench/world/dense && cargo build --release            # standalone crate (own workspace)
export FORMA_BLENDER_PY=/path/to/venv/bin/python           # a Python with `pip install bpy`
mkdir -p /scratch/t36 && cd /scratch/t36                   # outside the repository
/path/to/repo/bench/world/dense/run.sh /scratch/t36        # all three scenes, sequential
$FORMA_BLENDER_PY /path/to/repo/bench/world/dense/report.py /scratch/t36 /path/to/repo/docs/world/evidence/dense
```

* `dense-bench export <scene> <dir>` writes the scene once: the unique meshes in the format of
  `crates/forma-render/src/export.rs` (so `tools/cycles_ref.py` builds the same materials,
  lights, world and camera that its tests validate against our renderer), `instances.bin`,
  `anim.bin` (100 frames of the moving instances), `params.txt`, `dense.json`.
* `dense-bench ours <dir> --mode flat|two|lod` and `cycles_dense.py <dir>` load that export and
  measure the same things, one process per run (peak memory = the process high-water mark).
* Cycles is configured as `cycles_ref.py` configures it (CPU, no adaptive sampling, no denoising,
  no clamping, box filter, same bounces), with **instancing on**: repeated static meshes are
  Geometry-Nodes instances driven by a per-point 4×4 matrix attribute (one BVH per mesh in
  Cycles), moving parts are objects sharing the mesh datablock, and persistent data is on for
  the animation. Scene equivalence is checked by instance and triangle counts from Blender's
  evaluated depsgraph and by a moving-part silhouette comparison.

## Metrics

* **load**: export files → renderer scene; **build**: acceleration structures (Cycles: first
  1-spp render minus one sample = sync + BVH); **TTFP**: process start → first 1-spp image.
* **noise**: RMS of (A − B)/√2 over two seeds at 16 spp, relative to the mean pixel value.
  **Time to equal noise**: to reach Cycles' noise at 16 spp, `build + spp·(noise/target)²·ms_per_spp`.
* **animation**: 100 frames moving the moving parts, 1 spp each; per-frame wall time including
  the acceleration update (ours: TLAS rebuild; flat: one-BVH refit; Cycles: matrices pushed
  from Python, depsgraph, sync, BVH update, render).
* LOD (`--lod-eval`): PSNR against a 64-spp full-detail reference for full detail and LOD at
  16 spp (the loss), object-id silhouette disagreement, level switches during the animation,
  and the ratio of the LOD sequence's frame-to-frame change to the full-detail sequence's.

Results, pictures and the analysis: `docs/world/evidence/dense/` and `docs/world/dense.md`.
