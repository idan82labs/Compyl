"""Rebuild a forma-render export (scene.json + scene.bin) in Blender and render it with Cycles.

This is the test oracle and the evidence generator. It is run with a Python that has `bpy`
(Blender as a module) — tests find it through FORMA_BLENDER_PY.

usage:
  cycles_ref.py render <export_dir> <out.pfm> [--spp N] [--seed S] [--bounces B]
                [--time-limit SECONDS] [--denoise] [--principled]
  cycles_ref.py project <export_dir> <points.json>     (prints JSON [[px, py, depth], ...])

Materials: by default the exact equivalent of forma-render's model
  Mix(metallic, Mix(Fresnel(1.5), Diffuse(base), Glossy GGX(white)), Glossy GGX(base)) + Emission
with the Fresnel term built from math nodes on |N·I| (Cycles' Fresnel node would switch to
1/IOR on back faces). `--principled` uses a Principled BSDF instead (to measure how far the
model is from Blender's default shader).
Lights: point/spot lights use true spheres (`use_soft_falloff = False`), area spread 180°.
Prints one JSON line with timings.
"""
import json
import math
import struct
import sys
import time

import bpy
import numpy as np
from mathutils import Matrix, Vector

MIN_ALPHA = 1e-3  # forma-render clamps alpha = roughness^2 to this


def arg(name, default=None, cast=str):
    if name in sys.argv:
        return cast(sys.argv[sys.argv.index(name) + 1])
    return default


def load(export_dir):
    meta = json.load(open(export_dir + "/scene.json"))
    raw = open(export_dir + "/scene.bin", "rb").read()
    return meta, raw


def fresnel_nodes(nt):
    """Float socket F = fresnel_dielectric(|N.I|, 1.5) using math nodes."""
    geo = nt.nodes.new("ShaderNodeNewGeometry")
    dot = nt.nodes.new("ShaderNodeVectorMath")
    dot.operation = "DOT_PRODUCT"
    nt.links.new(geo.outputs["Normal"], dot.inputs[0])
    nt.links.new(geo.outputs["Incoming"], dot.inputs[1])

    def m(op, a, b=None):
        n = nt.nodes.new("ShaderNodeMath")
        n.operation = op
        for i, x in enumerate((a, b)):
            if x is None:
                continue
            if isinstance(x, (int, float)):
                n.inputs[i].default_value = x
            else:
                nt.links.new(x, n.inputs[i])
        return n.outputs[0]

    c = m("ABSOLUTE", dot.outputs["Value"])
    g = m("SQRT", m("ADD", m("MULTIPLY", c, c), 1.5 * 1.5 - 1.0))
    a = m("DIVIDE", m("SUBTRACT", g, c), m("ADD", g, c))
    b = m("DIVIDE", m("SUBTRACT", m("MULTIPLY", c, m("ADD", g, c)), 1.0),
          m("ADD", m("MULTIPLY", c, m("SUBTRACT", g, c)), 1.0))
    return m("MULTIPLY", m("MULTIPLY", 0.5, m("MULTIPLY", a, a)), m("ADD", 1.0, m("MULTIPLY", b, b)))


def make_material(i, m, principled):
    mat = bpy.data.materials.new(f"m{i}_{m['name']}")
    mat.use_nodes = True
    nt = mat.node_tree
    for n in list(nt.nodes):
        nt.nodes.remove(n)
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    base = m["base"]
    rough = math.sqrt(max(m["roughness"] ** 2, MIN_ALPHA))
    em = m["emission"]
    if principled:
        p = nt.nodes.new("ShaderNodeBsdfPrincipled")
        p.inputs["Base Color"].default_value = (*base, 1)
        p.inputs["Metallic"].default_value = m["metallic"]
        p.inputs["Roughness"].default_value = m["roughness"]
        if max(em) > 0:
            s = max(em)
            p.inputs["Emission Color"].default_value = (em[0] / s, em[1] / s, em[2] / s, 1)
            p.inputs["Emission Strength"].default_value = s
        nt.links.new(p.outputs[0], out.inputs["Surface"])
    else:
        dif = nt.nodes.new("ShaderNodeBsdfDiffuse")
        dif.inputs["Color"].default_value = (*base, 1)
        dif.inputs["Roughness"].default_value = 0.0
        spec = nt.nodes.new("ShaderNodeBsdfGlossy")
        spec.distribution = "GGX"
        spec.inputs["Color"].default_value = (1, 1, 1, 1)
        spec.inputs["Roughness"].default_value = rough
        metal = nt.nodes.new("ShaderNodeBsdfGlossy")
        metal.distribution = "GGX"
        metal.inputs["Color"].default_value = (*base, 1)
        metal.inputs["Roughness"].default_value = rough
        mix1 = nt.nodes.new("ShaderNodeMixShader")
        nt.links.new(fresnel_nodes(nt), mix1.inputs["Fac"])
        nt.links.new(dif.outputs[0], mix1.inputs[1])
        nt.links.new(spec.outputs[0], mix1.inputs[2])
        mix2 = nt.nodes.new("ShaderNodeMixShader")
        mix2.inputs["Fac"].default_value = m["metallic"]
        nt.links.new(mix1.outputs[0], mix2.inputs[1])
        nt.links.new(metal.outputs[0], mix2.inputs[2])
        surf = mix2.outputs[0]
        if max(em) > 0:
            e = nt.nodes.new("ShaderNodeEmission")
            s = max(em)
            e.inputs["Color"].default_value = (em[0] / s, em[1] / s, em[2] / s, 1)
            e.inputs["Strength"].default_value = s
            add = nt.nodes.new("ShaderNodeAddShader")
            nt.links.new(surf, add.inputs[0])
            nt.links.new(e.outputs[0], add.inputs[1])
            surf = add.outputs[0]
        nt.links.new(surf, out.inputs["Surface"])
    try:
        mat.cycles.emission_sampling = "BOTH"
    except Exception:
        pass
    return mat


def color_energy(rgb):
    s = max(rgb)
    return (tuple(c / s for c in rgb) if s > 0 else (1, 1, 1)), s


def build(meta, raw, principled=False):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    mats = [make_material(i, m, principled) for i, m in enumerate(meta["materials"])]
    for k, mm in enumerate(meta["meshes"]):
        nv, nt_ = mm["nverts"], mm["ntris"]
        verts = np.frombuffer(raw, dtype="<f4", count=nv * 3, offset=mm["pos_off"])
        tris = np.frombuffer(raw, dtype="<u4", count=nt_ * 3, offset=mm["tri_off"])
        tmat = np.frombuffer(raw, dtype="<u4", count=nt_, offset=mm["mat_off"])
        me = bpy.data.meshes.new(f"mesh{k}")
        me.vertices.add(nv)
        me.vertices.foreach_set("co", verts)
        me.loops.add(nt_ * 3)
        me.loops.foreach_set("vertex_index", tris.astype(np.int32))
        me.polygons.add(nt_)
        me.polygons.foreach_set("loop_start", np.arange(nt_, dtype=np.int32) * 3)
        me.update(calc_edges=True)
        me.validate(verbose=False)
        for m in mats:
            me.materials.append(m)
        me.polygons.foreach_set("material_index", tmat.astype(np.int32))
        smooth = mm["nrm_off"] is not None
        # Faces made with polygons.add() default to smooth in Blender 4.1+: set it explicitly.
        me.polygons.foreach_set("use_smooth", np.full(nt_, smooth, dtype=bool))
        if smooth:
            n = np.frombuffer(raw, dtype="<f4", count=nv * 3, offset=mm["nrm_off"]).reshape(nv, 3)
            me.normals_split_custom_set_from_vertices([tuple(x) for x in n])
        me.update()
        ob = bpy.data.objects.new(f"{mm['name']}_{k}", me)
        ob.pass_index = mm["object_id"]
        sc.collection.objects.link(ob)
    world = bpy.data.worlds.new("w")
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]
    w = meta["world"]
    bg.inputs["Color"].default_value = (w[0], w[1], w[2], 1)
    bg.inputs["Strength"].default_value = 1.0
    sc.world = world
    for k, l in enumerate(meta["lights"]):
        t = l["type"]
        if t == "sun":
            ld = bpy.data.lights.new(f"l{k}", "SUN")
            ld.color, ld.energy = color_energy(l["irradiance"])
            ld.angle = l["angle"]
            ob = bpy.data.objects.new(f"l{k}", ld)
            ob.rotation_mode = "QUATERNION"
            ob.rotation_quaternion = Vector(l["direction"]).normalized().to_track_quat("Z", "Y")
        else:
            ld = bpy.data.lights.new(f"l{k}", {"point": "POINT", "spot": "SPOT", "area": "AREA"}[t])
            ld.color, ld.energy = color_energy(l["power"])
            if t in ("point", "spot"):
                ld.shadow_soft_size = l["radius"]
                ld.use_soft_falloff = False
            if t == "spot":
                ld.spot_size = l["cone"]
                ld.spot_blend = l["blend"]
            if t == "area":
                ld.shape = "ELLIPSE" if l["ellipse"] else "RECTANGLE"
                ld.size, ld.size_y = l["size"]
                ld.spread = math.pi
            ob = bpy.data.objects.new(f"l{k}", ld)
            if t == "point":
                ob.location = Vector(l["position"])
            else:
                ob.matrix_world = Matrix(l["matrix"])
        sc.collection.objects.link(ob)
    c = meta["camera"]
    cd = bpy.data.cameras.new("cam")
    cd.type = "ORTHO" if c["type"] == "ortho" else "PERSP"
    if c["ortho_scale"] is not None:
        cd.ortho_scale = c["ortho_scale"]
    cd.lens = c["lens"]
    cd.sensor_width = c["sensor_w"]
    cd.sensor_height = c["sensor_h"]
    cd.sensor_fit = c["fit"]
    cd.shift_x, cd.shift_y = c["shift"]
    cd.clip_start, cd.clip_end = c["clip"]
    co = bpy.data.objects.new("cam", cd)
    co.matrix_world = Matrix(c["matrix"])
    sc.collection.objects.link(co)
    sc.camera = co
    W, H = c["resolution"]
    sc.render.resolution_x, sc.render.resolution_y = W, H
    sc.render.resolution_percentage = 100
    pa = c["pixel_aspect"]
    sc.render.pixel_aspect_x, sc.render.pixel_aspect_y = (pa, 1.0) if pa >= 1 else (1.0, 1.0 / pa)
    bpy.context.view_layer.update()
    return sc, W, H


def write_pfm(path, px):
    """px: H x W x 3 float32, bottom row first (Blender order) == PFM order."""
    h, w, _ = px.shape
    with open(path, "wb") as f:
        f.write(f"PF\n{w} {h}\n-1.0\n".encode())
        f.write(np.ascontiguousarray(px, dtype="<f4").tobytes())


def render(export_dir, out):
    t_start = time.time()
    meta, raw = load(export_dir)
    sc, W, H = build(meta, raw, principled="--principled" in sys.argv)
    spp = arg("--spp", 256, int)
    seed = arg("--seed", 1, int)
    bounces = arg("--bounces", 16, int)
    tlim = arg("--time-limit", None, float)
    denoise = "--denoise" in sys.argv
    sc.render.engine = "CYCLES"
    cy = sc.cycles
    cy.device = "CPU"
    cy.samples = spp
    if tlim is not None:
        cy.time_limit = tlim
    cy.use_adaptive_sampling = False
    cy.use_denoising = denoise
    if denoise:
        cy.denoiser = "OPENIMAGEDENOISE"
        cy.denoising_input_passes = "RGB_ALBEDO_NORMAL"
        cy.denoising_prefilter = "ACCURATE"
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
    sc.view_settings.view_transform = "Standard"
    sc.view_settings.look = "None"
    sc.view_settings.exposure = 0.0
    sc.view_settings.gamma = 1.0
    sc.render.image_settings.file_format = "OPEN_EXR"
    sc.render.image_settings.color_depth = "32"
    sc.render.image_settings.color_mode = "RGB"
    sc.render.filepath = out + ".exr"
    t_setup = time.time() - t_start
    t0 = time.time()
    bpy.ops.render.render(write_still=True)
    t_render = time.time() - t0
    img = bpy.data.images.load(out + ".exr")
    px = np.array(img.pixels[:], dtype=np.float32).reshape(H, W, 4)[:, :, :3]
    write_pfm(out, px)
    import os
    os.remove(out + ".exr")
    print(json.dumps({"engine": "cycles_cpu", "w": W, "h": H, "spp": spp, "seed": seed,
                      "bounces": bounces, "time_limit": tlim, "denoise": denoise,
                      "principled": "--principled" in sys.argv,
                      "setup_s": round(t_setup, 3), "render_s": round(t_render, 3),
                      "threads": sc.render.threads, "blender": bpy.app.version_string,
                      "loadavg_1m": float(open("/proc/loadavg").read().split()[0])}))


def project(export_dir, points_path):
    from bpy_extras.object_utils import world_to_camera_view
    meta, raw = load(export_dir)
    sc, W, H = build(meta, raw)
    pts = json.load(open(points_path))
    res = []
    for p in pts:
        v = world_to_camera_view(sc, sc.camera, Vector(p))
        res.append([v.x * W, (1.0 - v.y) * H, v.z])
    print(json.dumps(res))


if __name__ == "__main__":
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    sys.argv = [sys.argv[0]] + argv
    if argv[0] == "render":
        render(argv[1], argv[2])
    elif argv[0] == "project":
        project(argv[1], argv[2])
    else:
        sys.exit(__doc__)
