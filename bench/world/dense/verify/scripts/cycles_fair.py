"""Fairness probe for the T36 Cycles side (claim 6). Run with a Python that has bpy, from a
scratch directory outside the repository:

  cycles_fair.py <export_dir> <out_prefix> [--threads 4] [--frames 20] [--ref-spp 1024]
                 [--principled]

Reuses bench/world/dense/cycles_dense.py to build the identical Blender scene, then measures
separately what cycles_dense.py measures together:
  * import_bpy_s: `import bpy` alone (inside cycles_dense's TTFP);
  * render-only times (bpy.ops.render.render without writing a file) for 1 spp and 16 spp;
  * the per-frame animation cost split into: setting matrices from Python, render-only,
    and the EXR write + load + pixel read-back that cycles_dense.py times with every frame;
  * the effective Cycles settings that matter for speed (BVH, light tree, tiles, threads...);
  * a converged reference image at --ref-spp and two 16-spp images (seeds 1, 2) as PFM, for
    the bias / equal-noise comparison against forma-render (`compare_t36.py`).
Prints one JSON line.
"""
import json
import os
import sys
import time

T0 = time.time()
import bpy  # noqa: E402

T_IMPORT = time.time() - T0
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
import cycles_dense as cd  # noqa: E402


def arg(name, default=None, cast=str):
    if name in sys.argv:
        return cast(sys.argv[sys.argv.index(name) + 1])
    return default


def render_only():
    t = time.time()
    bpy.ops.render.render(write_still=False)
    return time.time() - t


def main():
    export_dir, out = sys.argv[1], sys.argv[2]
    threads = arg("--threads", 4, int)
    frames = arg("--frames", 20, int)
    ref_spp = arg("--ref-spp", 1024, int)
    row = {"import_bpy_s": T_IMPORT, "loadavg_start": open("/proc/loadavg").read().split()[0]}
    if "--principled" in sys.argv:
        import cycles_ref as cr

        orig = cr.build
        cr.build = lambda meta, raw, principled=False: orig(meta, raw, principled=True)
        row["materials"] = "principled"
    else:
        row["materials"] = "math-node Fresnel mix (as cycles_dense.py)"
    t = time.time()
    sc, W, H, dense, holders, statics, movers, anim = cd.build(export_dir)
    bpy.context.view_layer.update()
    row["load_s"] = time.time() - t
    cd.settings(sc, 1, 4, 1, threads)
    cy = sc.cycles
    eff = {}
    for k in [
        "device", "samples", "use_adaptive_sampling", "use_denoising", "max_bounces",
        "use_light_tree", "light_sampling_threshold", "sample_clamp_direct",
        "sample_clamp_indirect", "blur_glossy", "caustics_reflective", "caustics_refractive",
        "debug_bvh_type", "debug_use_spatial_splits", "debug_use_compact_bvh",
        "debug_use_hair_bvh", "use_auto_tile", "tile_size", "sampling_pattern",
        "use_layer_samples", "texture_limit_render", "use_guiding",
    ]:
        if hasattr(cy, k):
            v = getattr(cy, k)
            eff[k] = v if isinstance(v, (int, float, str, bool)) else str(v)
    eff["threads_mode"] = sc.render.threads_mode
    eff["threads"] = sc.render.threads
    eff["use_persistent_data"] = sc.render.use_persistent_data
    eff["resolution"] = [sc.render.resolution_x, sc.render.resolution_y,
                         sc.render.resolution_percentage]
    row["effective"] = eff
    row["first_1spp_render_only_s"] = render_only()
    row["second_1spp_render_only_s"] = render_only()
    cd.settings(sc, 16, 4, 1, threads)
    row["spp16_render_only_s"] = [render_only(), render_only()]
    # Read-back cost of one frame as cycles_dense.render() does it (write EXR, load, pixels).
    tmp = os.path.join(os.getcwd(), f"fair_{os.getpid()}.exr")
    cd.settings(sc, 1, 4, 3, threads)
    t = time.time()
    cd.render(sc, tmp, W, H)
    full = time.time() - t
    ro = render_only()
    row["one_frame_cycles_dense_render_s"] = full
    row["one_frame_render_only_s"] = ro
    # Animation, split.
    set_s, ren_s = [], []
    for f in range(min(frames, len(anim))):
        t = time.time()
        for k, ob in enumerate(movers):
            ob.matrix_world = cd.matrix(anim[f, k])
        set_s.append(time.time() - t)
        ren_s.append(render_only())
    if set_s:
        row["anim_frames"] = len(set_s)
        row["anim_set_matrices_ms_mean"] = 1e3 * sum(set_s) / len(set_s)
        row["anim_render_only_ms_mean"] = 1e3 * sum(ren_s) / len(ren_s)
    # Images for the bias / equal-noise comparison (not timed).
    for f in range(len(movers)):
        movers[f].matrix_world = cd.matrix(anim[0, f]) if len(anim) else movers[f].matrix_world
    for seed in (1, 2):
        cd.settings(sc, 16, 4, seed, threads)
        _, px = cd.render(sc, tmp, W, H)
        cd.cr.write_pfm(f"{out}_cyc16_s{seed}.pfm", px[:, :, :3])
    cd.settings(sc, ref_spp, 4, 7, threads)
    t = time.time()
    _, px = cd.render(sc, tmp, W, H)
    row["ref_spp"] = ref_spp
    row["ref_render_s"] = time.time() - t
    cd.cr.write_pfm(f"{out}_cycref.pfm", px[:, :, :3])
    row["peak_rss_mb"] = cd.vmhwm_mb()
    print(json.dumps(row))


if __name__ == "__main__":
    main()
