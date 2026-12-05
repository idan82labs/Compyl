# SPDX-License-Identifier: GPL-3.0-or-later
"""Blender references for the forma-studio tests and benchmarks (run as a script with a
bpy Python or ``blender -b --python``; never through the bridge worker).

    python studio_ref.py REQUEST.json

Request: ``{"job": ..., "blend": path, ...}``. Jobs:

``silhouette {blend, frame, subject, out, samples?}``
    Cycles render at the scene's resolution where every visible mesh except the subject
    armature's skinned meshes is a holdout, transparent film, pixel filter 0.01 px. Writes
    ``out`` as raw little-endian float32 alpha (width*height, top row first) and
    ``out.json`` with the size.
``cycles {blend, frame, out, samples, denoise?, threads?, percentage?, seed?}``
    The scene as it is, Cycles CPU, fixed samples (no adaptive sampling, no time limit),
    scene-linear OpenEXR (RGB, float32) at ``out``; ``out.json`` holds the render time.
``curve {blend, frame, out_dir, samples: [..], denoise: [false, true], reps, percentage?}``
    The ``cycles`` render for every sample count and denoise setting, ``reps`` times each
    in one process (scene loaded once); ``out_dir/cycles_<spp>_<dn|raw>.exr`` and
    ``out_dir/cycles_curve.json`` with every render time and the load average.
``configs {blend, frame, out_dir, runs: [{tag, samples, adaptive?, denoise?, guiding?,
light_tree?}], reps, percentage?}``
    Cycles as configured per run: ``adaptive`` = noise threshold (adaptive sampling on,
    ``samples`` the maximum), ``denoise`` = OIDN with albedo + normal guides and the
    Accurate prefilter, ``guiding`` = CPU path guiding, ``light_tree``. One process; writes
    ``out_dir/cycles_<tag>.exr`` and ``out_dir/cycles_configs.json``.
``phases {blend, frame, out_dir, spawn_t, samples, width, denoise}``
    Where a single-frame Blender render spends its time: interpreter start (from
    ``spawn_t``), ``import bpy``, .blend load, first render (scene sync + BVH + render) and a
    second render with Persistent Data (render only); ``out_dir/phases.json``.
``clip {blend, frames: [a, b], out_dir, samples, percentage, persistent}``
    Per-frame Cycles time over a frame range (fixed samples, no denoiser), with or
    without Persistent Data; ``out_dir/clip_<persistent>.json``.
``estimated {blend, out, material}``
    Saves a copy of the scene where a Noise Texture drives the material's Base Color (the
    engine estimates such materials).
"""

import json
import os
import struct
import sys
import time

T_SCRIPT = time.time()
import bpy  # noqa: E402

T_BPY = time.time()


def _open(path, frame=None):
    bpy.ops.wm.open_mainfile(filepath=path)
    sc = bpy.context.scene
    if frame is not None:
        sc.frame_set(int(frame))
    return sc


def _subject_meshes(sc, subject):
    out = []
    for ob in sc.objects:
        if ob.type != "MESH":
            continue
        if ob.parent is not None and ob.parent.name == subject:
            out.append(ob)
            continue
        for md in ob.modifiers:
            if md.type == "ARMATURE" and md.object is not None and md.object.name == subject:
                out.append(ob)
                break
    return out


def _cycles(sc, samples, seed=0, threads=0):
    sc.render.engine = "CYCLES"
    cy = sc.cycles
    cy.device = "CPU"
    cy.samples = int(samples)
    cy.use_adaptive_sampling = False
    cy.time_limit = 0.0
    cy.seed = int(seed)
    cy.use_animated_seed = False
    sc.render.threads_mode = "FIXED" if threads else "AUTO"
    if threads:
        sc.render.threads = int(threads)


def silhouette(req):
    sc = _open(req["blend"], req.get("frame"))
    subj = {ob.name for ob in _subject_meshes(sc, req["subject"])}
    if not subj:
        raise SystemExit(f"no skinned mesh for {req['subject']}")
    for ob in sc.objects:
        if ob.type == "MESH" and ob.name not in subj:
            ob.is_holdout = True
    _cycles(sc, req.get("samples", 16))
    sc.cycles.use_denoising = False
    sc.cycles.max_bounces = 0
    sc.cycles.filter_width = 0.01
    sc.render.film_transparent = True
    sc.render.resolution_percentage = 100
    sc.render.image_settings.file_format = "OPEN_EXR"
    sc.render.image_settings.color_mode = "RGBA"
    sc.render.image_settings.color_depth = "32"
    tmp = req["out"] + ".exr"
    sc.render.filepath = tmp
    bpy.ops.render.render(write_still=True)
    img = bpy.data.images.load(tmp)
    w, h = img.size
    px = list(img.pixels)
    rows = []
    for y in range(h - 1, -1, -1):  # Blender stores bottom row first
        base = y * w * 4
        rows.extend(px[base + 3:base + w * 4:4])
    with open(req["out"], "wb") as f:
        f.write(struct.pack(f"<{w * h}f", *rows))
    os.remove(tmp)
    with open(req["out"] + ".json", "w") as f:
        json.dump({"width": w, "height": h, "subject_meshes": sorted(subj)}, f)


def cycles(req):
    sc = _open(req["blend"], req.get("frame"))
    _cycles(sc, req["samples"], req.get("seed", 0), req.get("threads", 0))
    sc.cycles.use_denoising = bool(req.get("denoise", False))
    if req.get("denoise"):
        sc.cycles.denoiser = "OPENIMAGEDENOISE"
    sc.render.resolution_percentage = int(req.get("percentage", 100))
    sc.render.image_settings.file_format = "OPEN_EXR"
    sc.render.image_settings.color_mode = "RGB"
    sc.render.image_settings.color_depth = "32"
    sc.render.filepath = req["out"]
    t0 = time.perf_counter()
    bpy.ops.render.render(write_still=True)
    dt = time.perf_counter() - t0
    r = sc.render
    with open(req["out"] + ".json", "w") as f:
        json.dump({"seconds": dt, "samples": req["samples"],
                   "resolution": [r.resolution_x * r.resolution_percentage // 100,
                                  r.resolution_y * r.resolution_percentage // 100],
                   "denoise": bool(req.get("denoise", False))}, f)


def curve(req):
    sc = _open(req["blend"], req.get("frame"))
    _cycles(sc, 1, req.get("seed", 0), req.get("threads", 0))
    sc.render.resolution_percentage = int(req.get("percentage", 100))
    sc.render.image_settings.file_format = "OPEN_EXR"
    sc.render.image_settings.color_mode = "RGB"
    sc.render.image_settings.color_depth = "32"
    os.makedirs(req["out_dir"], exist_ok=True)
    rows = []
    for dn in req.get("denoise", [False]):
        sc.cycles.use_denoising = bool(dn)
        if dn:
            sc.cycles.denoiser = "OPENIMAGEDENOISE"
        for spp in req["samples"]:
            sc.cycles.samples = int(spp)
            times, loads = [], []
            path = os.path.join(req["out_dir"], f"cycles_{spp}_{'dn' if dn else 'raw'}.exr")
            for _ in range(int(req.get("reps", 1))):
                loads.append(os.getloadavg()[0])
                sc.render.filepath = path
                t0 = time.perf_counter()
                bpy.ops.render.render(write_still=True)
                times.append(time.perf_counter() - t0)
            rows.append({"spp": spp, "denoise": bool(dn), "seconds": times, "load": loads,
                         "exr": path})
            print("cycles", spp, "dn" if dn else "raw", [round(t, 2) for t in times],
                  file=sys.stderr, flush=True)
    r = sc.render
    with open(os.path.join(req["out_dir"], "cycles_curve.json"), "w") as f:
        json.dump({"rows": rows, "threads": r.threads,
                   "resolution": [r.resolution_x * r.resolution_percentage // 100,
                                  r.resolution_y * r.resolution_percentage // 100]}, f, indent=1)


def _exr_out(sc, pct):
    sc.render.resolution_percentage = int(pct)
    sc.render.image_settings.file_format = "OPEN_EXR"
    sc.render.image_settings.color_mode = "RGB"
    sc.render.image_settings.color_depth = "32"


def configs(req):
    sc = _open(req["blend"], req.get("frame"))
    _cycles(sc, 1, req.get("seed", 0), req.get("threads", 0))
    _exr_out(sc, req.get("percentage", 100))
    cy = sc.cycles
    os.makedirs(req["out_dir"], exist_ok=True)
    rows = []
    for run in req["runs"]:
        cy.samples = int(run["samples"])
        thr = run.get("adaptive")
        cy.use_adaptive_sampling = thr is not None
        if thr is not None:
            cy.adaptive_threshold = float(thr)
            cy.adaptive_min_samples = 0
        cy.use_light_tree = bool(run.get("light_tree", True))
        cy.use_guiding = bool(run.get("guiding", False))
        cy.use_denoising = bool(run.get("denoise", False))
        if cy.use_denoising:
            cy.denoiser = "OPENIMAGEDENOISE"
            cy.denoising_input_passes = "RGB_ALBEDO_NORMAL"
            cy.denoising_prefilter = "ACCURATE"
        path = os.path.join(req["out_dir"], f"cycles_{run['tag']}.exr")
        sc.render.filepath = path
        times, loads = [], []
        for _ in range(int(req.get("reps", 1))):
            loads.append(os.getloadavg()[0])
            t0 = time.perf_counter()
            bpy.ops.render.render(write_still=True)
            times.append(time.perf_counter() - t0)
        rows.append(dict(run, seconds=times, load=loads, exr=path))
        print("cycles", run["tag"], [round(t, 2) for t in times], file=sys.stderr, flush=True)
    with open(os.path.join(req["out_dir"], "cycles_configs.json"), "w") as f:
        json.dump({"rows": rows}, f, indent=1)


def phases(req):
    t_load0 = time.time()
    sc = _open(req["blend"], req.get("frame"))
    t_load = time.time() - t_load0
    _cycles(sc, req["samples"])
    cy = sc.cycles
    cy.use_adaptive_sampling = True
    cy.adaptive_threshold = 0.1
    cy.use_denoising = bool(req.get("denoise", True))
    r = sc.render
    r.resolution_percentage = max(1, min(100, round(100 * req["width"] / r.resolution_x)))
    _exr_out(sc, r.resolution_percentage)
    r.filepath = os.path.join(req["out_dir"], "phase.exr")
    r.use_persistent_data = True
    t0 = time.perf_counter()
    bpy.ops.render.render(write_still=True)
    t1 = time.perf_counter() - t0
    t0 = time.perf_counter()
    bpy.ops.render.render(write_still=True)
    t2 = time.perf_counter() - t0
    out = {"interpreter_start_s": T_SCRIPT - float(req["spawn_t"]),
           "import_bpy_s": T_BPY - T_SCRIPT, "blend_load_s": t_load,
           "first_render_s": t1, "persistent_render_s": t2,
           "sync_bvh_s_est": max(0.0, t1 - t2), "samples": req["samples"],
           "resolution": [r.resolution_x * r.resolution_percentage // 100,
                          r.resolution_y * r.resolution_percentage // 100],
           "load": os.getloadavg()[0]}
    os.makedirs(req["out_dir"], exist_ok=True)
    with open(os.path.join(req["out_dir"], "phases.json"), "w") as f:
        json.dump(out, f, indent=1)


def clip(req):
    sc = _open(req["blend"])
    _cycles(sc, req["samples"])
    sc.cycles.use_denoising = False
    _exr_out(sc, req.get("percentage", 100))
    sc.render.use_persistent_data = bool(req["persistent"])
    a, b = req["frames"]
    times = []
    for f in range(a, b + 1):
        sc.frame_set(f)
        sc.render.filepath = os.path.join(req["out_dir"], f"clip_{f:04d}.exr")
        t0 = time.perf_counter()
        bpy.ops.render.render(write_still=True)
        times.append(time.perf_counter() - t0)
    os.makedirs(req["out_dir"], exist_ok=True)
    with open(os.path.join(req["out_dir"], f"clip_{int(bool(req['persistent']))}.json"), "w") as f:
        json.dump({"per_frame_s": times, "persistent": bool(req["persistent"]),
                   "samples": req["samples"], "load": os.getloadavg()[0]}, f, indent=1)


def estimated(req):
    _open(req["blend"])
    m = bpy.data.materials[req["material"]]
    m.use_nodes = True
    nt = m.node_tree
    bsdf = next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")
    noise = nt.nodes.new("ShaderNodeTexNoise")
    nt.links.new(noise.outputs["Color"], bsdf.inputs["Base Color"])
    bpy.ops.wm.save_as_mainfile(filepath=req["out"], compress=False)


JOBS = {"silhouette": silhouette, "cycles": cycles, "curve": curve, "configs": configs,
        "phases": phases, "clip": clip, "estimated": estimated}


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    with open(argv[0]) as f:
        req = json.load(f)
    JOBS[req["job"]](req)


if __name__ == "__main__":
    main()
