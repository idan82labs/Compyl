"""T36 Cycles side: load a dense-bench export in Blender with instancing on, render with Cycles
CPU, and measure what `dense-bench ours` measures on the same export.

usage (a Python with bpy, run from a scratch directory outside the repository):
  cycles_dense.py <export_dir> <out.jsonl> [--spp N] [--bounces B] [--frames F]
                  [--anim-spp K] [--img prefix] [--threads T]

Scene construction (reusing crates/forma-render/tools/cycles_ref.py for materials, lights,
world and camera, which are validated against our renderer):
  * one mesh datablock per unique mesh;
  * static instances: a mesh with one instance stays one object at its matrix; a mesh with
    more becomes a point cloud whose per-point 4x4 matrix attribute drives Geometry Nodes
    "Instance on Points" + "Set Instance Transform" (Cycles instancing: one BVH per mesh);
  * moving instances: one object per instance sharing the mesh datablock; per frame their
    matrices are set from anim.bin and the frame re-rendered with persistent data.

Measured (one JSON line), all render timings render-only (bpy.ops.render.render without
writing a file, the image stays in memory as ours does): load_ms (files -> Blender scene),
ttfp_ms (after the Python imports -> first 1-spp image in memory; `import bpy` is reported
separately as import_ms and not counted), first_render_ms, ms_per_spp (warm), noise_rel at
--spp from two seeds (same metric as ours; the images are read back untimed), per-frame
animation times (setting the matrices + render-only), peak RSS (VmHWM), instance and triangle
counts from the evaluated depsgraph, the moving-part coverage mask for the silhouette check,
and with --ref-spp R a converged image (<img>_ref.pfm, seed 7) for the bias comparison.
"""
import json
import os
import sys
import time

T_START = time.time()

import bpy  # noqa: E402
import numpy as np  # noqa: E402
from mathutils import Matrix  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "crates", "forma-render", "tools"))
import cycles_ref as cr  # noqa: E402

# Time to first pixel starts here: Python start-up and `import bpy` (≈ 0.4 s) are not the
# renderer's work, and ours is a native binary with nothing comparable to import.
NO_GN = "--no-gn" in sys.argv
T0 = time.time()
IMPORT_MS = (T0 - T_START) * 1e3


def arg(name, default=None, cast=str):
    if name in sys.argv:
        return cast(sys.argv[sys.argv.index(name) + 1])
    return default


def vmhwm_mb():
    for line in open("/proc/self/status"):
        if line.startswith("VmHWM"):
            return int(line.split()[1]) / 1024.0
    return None


def loadavg():
    return float(open("/proc/loadavg").read().split()[0])


def mat4(m12):
    m = np.eye(4, dtype=np.float32)
    m[:3, :4] = np.asarray(m12, dtype=np.float32).reshape(3, 4)
    return m


def matrix(m12):
    # Row-major; a nested list assigned to an RNA matrix would be read column-major.
    return Matrix(mat4(m12).tolist())


def build(export_dir):
    meta, raw = cr.load(export_dir)
    dense = json.load(open(os.path.join(export_dir, "dense.json")))
    sc, W, H = cr.build(meta, raw)
    ib = np.fromfile(os.path.join(export_dir, "instances.bin"), dtype="<u4")
    n = ib.size // 14
    ib = ib.reshape(n, 14)
    inst_mesh = ib[:, 0].astype(np.int64)
    inst_obj = ib[:, 1]
    inst_m = ib[:, 2:14].view("<f4").reshape(n, 3, 4)
    moving = np.array(dense["moving"], dtype=np.int64)
    is_moving = np.zeros(n, dtype=bool)
    is_moving[moving] = True
    # cycles_ref names mesh k's object "<name>_<k>" and links it at the origin.
    src = {}
    for k, mm in enumerate(meta["meshes"]):
        src[k] = bpy.data.objects[f"{mm['name']}_{k}"]
    holders = []
    statics = []
    for k, ob in src.items():
        sel = np.nonzero((inst_mesh == k) & ~is_moving)[0]
        if NO_GN and sel.size > 1:
            # Diagnostic: one linked-duplicate object per instance instead of Geometry Nodes.
            ob.hide_render = True
            ob.hide_viewport = True
            for i in sel:
                d = bpy.data.objects.new(f"st{i}", ob.data)
                d.matrix_world = matrix(inst_m[i])
                d.pass_index = int(inst_obj[i])
                sc.collection.objects.link(d)
                statics.append(d)
            continue
        if sel.size == 1:
            i = sel[0]
            ob.matrix_world = matrix(inst_m[i])
            ob.pass_index = int(inst_obj[i])
            statics.append(ob)
            continue
        # The source object provides geometry only.
        ob.hide_render = True
        ob.hide_viewport = True
        if sel.size == 0:
            continue
        pts = bpy.data.meshes.new(f"pts{k}")
        pts.vertices.add(int(sel.size))
        pts.vertices.foreach_set("co", inst_m[sel][:, :, 3].astype(np.float32).ravel())
        mats = np.stack([mat4(m) for m in inst_m[sel]])
        at = pts.attributes.new("xf", "FLOAT4X4", "POINT")
        at.data.foreach_set("value", mats.transpose(0, 2, 1).ravel())
        holder = bpy.data.objects.new(f"inst{k}", pts)
        sc.collection.objects.link(holder)
        mod = holder.modifiers.new("instances", "NODES")
        ng = bpy.data.node_groups.new(f"inst{k}", "GeometryNodeTree")
        ng.interface.new_socket("Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
        ng.interface.new_socket("Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
        gi = ng.nodes.new("NodeGroupInput")
        go = ng.nodes.new("NodeGroupOutput")
        iop = ng.nodes.new("GeometryNodeInstanceOnPoints")
        oi = ng.nodes.new("GeometryNodeObjectInfo")
        oi.inputs["Object"].default_value = ob
        sit = ng.nodes.new("GeometryNodeSetInstanceTransform")
        na = ng.nodes.new("GeometryNodeInputNamedAttribute")
        na.data_type = "FLOAT4X4"
        na.inputs["Name"].default_value = "xf"
        ng.links.new(gi.outputs[0], iop.inputs["Points"])
        ng.links.new(oi.outputs["Geometry"], iop.inputs["Instance"])
        ng.links.new(iop.outputs[0], sit.inputs["Instances"])
        ng.links.new(na.outputs["Attribute"], sit.inputs["Transform"])
        ng.links.new(sit.outputs[0], go.inputs[0])
        mod.node_group = ng
        holders.append(holder)
    movers = []
    for i in moving:
        k = int(inst_mesh[i])
        ob = bpy.data.objects.new(f"mv{i}", src[k].data)
        ob.matrix_world = matrix(inst_m[i])
        ob.pass_index = int(inst_obj[i])
        sc.collection.objects.link(ob)
        movers.append(ob)
    frames = dense["frames"]
    anim = np.fromfile(os.path.join(export_dir, "anim.bin"), dtype="<f4")
    anim = anim.reshape(frames, len(moving), 3, 4) if len(moving) else anim
    return sc, W, H, dense, holders, statics, movers, anim


def settings(sc, spp, bounces, seed, threads):
    sc.render.engine = "CYCLES"
    cy = sc.cycles
    cy.device = "CPU"
    cy.samples = spp
    cy.use_adaptive_sampling = False
    cy.use_denoising = False
    cy.seed = seed
    cy.max_bounces = bounces
    cy.diffuse_bounces = bounces
    cy.glossy_bounces = bounces
    cy.transmission_bounces = bounces
    cy.transparent_max_bounces = 8
    cy.blur_glossy = 0.0
    cy.sample_clamp_direct = 0.0
    cy.sample_clamp_indirect = 0.0
    cy.light_sampling_threshold = 0.0
    cy.caustics_reflective = True
    cy.caustics_refractive = True
    cy.pixel_filter_type = "BOX"
    cy.filter_width = 1.0
    sc.render.use_persistent_data = True
    if threads:
        sc.render.threads_mode = "FIXED"
        sc.render.threads = threads
    sc.view_settings.view_transform = "Standard"
    sc.view_settings.look = "None"
    sc.render.image_settings.file_format = "OPEN_EXR"
    sc.render.image_settings.color_depth = "32"
    sc.render.image_settings.color_mode = "RGBA"


def render_only(sc):
    """Render into memory (no file); returns seconds."""
    t = time.time()
    bpy.ops.render.render(write_still=False)
    return time.time() - t


def render(sc, path, W, H):
    """Render, write an EXR and read the pixels back (images only; never timed)."""
    sc.render.filepath = path
    t = time.time()
    bpy.ops.render.render(write_still=True)
    dt = time.time() - t
    img = bpy.data.images.load(path)
    px = np.array(img.pixels[:], dtype=np.float32).reshape(H, W, 4)
    bpy.data.images.remove(img)
    os.remove(path)
    return dt, px


def noise(a, b):
    a = a[:, :, :3].astype(np.float64)
    b = b[:, :, :3].astype(np.float64)
    return float(np.sqrt(np.mean((a - b) ** 2 / 2.0)) / max(np.mean(0.5 * (a + b)), 1e-12))


def counts(sc):
    """Mesh instances and triangles in the evaluated scene (the point-cloud holders and the
    geometry-only sources excluded)."""
    dg = bpy.context.evaluated_depsgraph_get()
    inst = 0
    tris = 0
    for oi in dg.object_instances:
        ob = oi.object
        if ob.type != "MESH":
            continue
        if not oi.is_instance:
            orig = ob.original
            if orig.name.startswith("inst") or orig.hide_render:
                continue
        inst += 1
        tris += len(ob.data.polygons)
    return inst, tris


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    sys.argv = [sys.argv[0]] + argv
    export_dir, out = argv[0], argv[1]
    spp = arg("--spp", 16, int)
    bounces = arg("--bounces", 4, int)
    nframes = arg("--frames", 100, int)
    anim_spp = arg("--anim-spp", 1, int)
    img = arg("--img", None)
    threads = arg("--threads", 0, int)
    row = {"renderer": "cycles", "blender": bpy.app.version_string, "loadavg_start": loadavg()}
    t = time.time()
    sc, W, H, dense, holders, statics, movers, anim = build(export_dir)
    bpy.context.view_layer.update()
    row["load_ms"] = (time.time() - t) * 1e3
    row["instances_expected"] = dense["instances"]
    row["instanced_triangles_expected"] = dense["instanced_triangles"]
    tmp = os.path.join(os.getcwd(), f"cyc_{os.getpid()}.exr")
    row["import_ms"] = IMPORT_MS
    settings(sc, 1, bounces, 1, threads)
    dt = render_only(sc)
    row["ttfp_ms"] = (time.time() - T0) * 1e3
    row["first_render_ms"] = dt * 1e3
    settings(sc, spp, bounces, 1, threads)
    ta = render_only(sc)
    settings(sc, spp, bounces, 2, threads)
    tb = render_only(sc)
    row["spp"] = spp
    row["bounces"] = bounces
    row["render_ms"] = ta * 1e3
    row["ms_per_spp"] = 0.5 * (ta + tb) * 1e3 / spp
    # Images for the noise metric, untimed (same seeds as the timed renders).
    settings(sc, spp, bounces, 1, threads)
    _, a = render(sc, tmp, W, H)
    settings(sc, spp, bounces, 2, threads)
    _, b = render(sc, tmp, W, H)
    row["noise_rel"] = noise(a, b)
    if img:
        cr.write_pfm(img + ".pfm", a[:, :, :3])
    ref_spp = arg("--ref-spp", 0, int)
    if img and ref_spp:
        settings(sc, ref_spp, bounces, 7, threads)
        t = time.time()
        _, ref = render(sc, tmp, W, H)
        row["ref_spp"] = ref_spp
        row["ref_render_ms"] = (time.time() - t) * 1e3
        cr.write_pfm(img + "_ref.pfm", ref[:, :, :3])
    # Counts from the evaluated scene (instances and triangles Cycles renders).
    ci, ct = counts(sc)
    row["instances_counted"] = ci
    row["instanced_triangles_counted"] = ct
    # Animation: move the moving parts, re-render with persistent data (into memory).
    times = []
    settings(sc, anim_spp, bounces, 3, threads)
    for f in range(min(nframes, len(anim))):
        t = time.time()
        for k, ob in enumerate(movers):
            ob.matrix_world = matrix(anim[f, k])
        render_only(sc)
        times.append((time.time() - t) * 1e3)
    if times:
        st = sorted(times)
        row["anim_frames"] = len(times)
        row["anim_spp"] = anim_spp
        row["anim_frame_ms_mean"] = sum(times) / len(times)
        row["anim_frame_ms_median"] = st[len(st) // 2]
    # Moving-part coverage mask (frame 0): everything else held out, transparent film.
    if img:
        for k, ob in enumerate(movers):
            ob.matrix_world = matrix(anim[0, k]) if len(anim) else ob.matrix_world
        for ob in sc.objects:
            if ob.type == "MESH" and ob not in movers:
                ob.is_holdout = True
        sc.render.film_transparent = True
        settings(sc, 16, 0, 1, threads)
        _, m = render(sc, tmp, W, H)
        cr.write_pfm(img + "_mask.pfm", np.repeat(m[:, :, 3:4], 3, axis=2))
    row["peak_rss_mb"] = vmhwm_mb()
    row["loadavg_end"] = loadavg()
    row["threads"] = sc.render.threads
    line = json.dumps(row)
    print(line)
    with open(out, "a") as f:
        f.write(line + "\n")


if __name__ == "__main__":
    main()
