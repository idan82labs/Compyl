"""Rebuild a spike scene from <stem>.bin/.json in bpy and render it with Cycles CPU.

usage: python cycles_render.py <stem> <w> <h> <spp> <seed> <out_stem> [denoise]
Writes <out_stem>.npy (linear float32 HxWx3, top row first) and <out_stem>.png (Standard view),
and prints one JSON line with timings.
"""
import json, sys, time
import numpy as np
import bpy
from mathutils import Matrix, Vector

stem, W, H, SPP, SEED, OUT = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]), int(sys.argv[5]), sys.argv[6]
DENOISE = len(sys.argv) > 7 and sys.argv[7] == "denoise"
t_start = time.time()
meta = json.load(open(stem + ".json"))
raw = open(stem + ".bin", "rb").read()
nv, nt = meta["nverts"], meta["ntris"]
verts = np.frombuffer(raw, dtype="<f4", count=nv * 3).reshape(nv, 3)
tris = np.frombuffer(raw, dtype="<u4", count=nt * 3, offset=nv * 12).reshape(nt, 3)
tmat = np.frombuffer(raw, dtype="<u4", count=nt, offset=nv * 12 + nt * 12)

bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
mesh = bpy.data.meshes.new("spike")
mesh.vertices.add(nv)
mesh.vertices.foreach_set("co", verts.ravel())
mesh.loops.add(nt * 3)
mesh.loops.foreach_set("vertex_index", tris.astype(np.int32).ravel())
mesh.polygons.add(nt)
mesh.polygons.foreach_set("loop_start", (np.arange(nt, dtype=np.int32) * 3))
mesh.update(calc_edges=True)
mesh.validate(verbose=False)
for i, m in enumerate(meta["materials"]):
    mat = bpy.data.materials.new(f"m{i}")
    mat.use_nodes = True
    nt_ = mat.node_tree
    for n in list(nt_.nodes):
        nt_.nodes.remove(n)
    out = nt_.nodes.new("ShaderNodeOutputMaterial")
    c = m["color"]
    if m["type"] == "diffuse":
        b = nt_.nodes.new("ShaderNodeBsdfDiffuse")
        b.inputs["Color"].default_value = (c[0], c[1], c[2], 1)
        b.inputs["Roughness"].default_value = 0.0
    elif m["type"] == "glossy":
        b = nt_.nodes.new("ShaderNodeBsdfGlossy")
        b.distribution = "GGX"
        b.inputs["Color"].default_value = (c[0], c[1], c[2], 1)
        b.inputs["Roughness"].default_value = m["roughness"]
    else:
        b = nt_.nodes.new("ShaderNodeEmission")
        s = max(c)
        b.inputs["Color"].default_value = (c[0] / s, c[1] / s, c[2] / s, 1)
        b.inputs["Strength"].default_value = s
    nt_.links.new(b.outputs[0], out.inputs["Surface"])
    mesh.materials.append(mat)
mesh.polygons.foreach_set("material_index", tmat.astype(np.int32))
# Faces created with polygons.add() are smooth-shaded in Blender 4.1+; the spike is flat-shaded.
mesh.polygons.foreach_set("use_smooth", np.zeros(nt, dtype=bool))
mesh.update()
obj = bpy.data.objects.new("spike", mesh)
sc.collection.objects.link(obj)

world = bpy.data.worlds.new("w")
world.use_nodes = True
bg = world.node_tree.nodes["Background"]
e = meta["env"]
bg.inputs["Color"].default_value = (e[0], e[1], e[2], 1)
bg.inputs["Strength"].default_value = 1.0
sc.world = world
if meta["sun"]:
    s = meta["sun"]
    ld = bpy.data.lights.new("sun", "SUN")
    m = max(s["irradiance"])
    ld.color = tuple(x / m for x in s["irradiance"])
    ld.energy = m
    ld.angle = s["angle"]
    lo = bpy.data.objects.new("sun", ld)
    lo.rotation_mode = "QUATERNION"
    lo.rotation_quaternion = Vector(s["dir"]).to_track_quat("Z", "Y")
    sc.collection.objects.link(lo)

cm = meta["camera"]
cd = bpy.data.cameras.new("cam")
cd.lens = cm["lens"]
cd.sensor_width = cm["sensor_w"]
cd.sensor_height = cm["sensor_h"]
cd.sensor_fit = "AUTO"
cd.clip_start = 0.01
cd.clip_end = 1000
co = bpy.data.objects.new("cam", cd)
r, u, f, p = Vector(cm["right"]), Vector(cm["up"]), Vector(cm["fwd"]), Vector(cm["pos"])
M = Matrix.Identity(4)
for i in range(3):
    M[i][0], M[i][1], M[i][2], M[i][3] = r[i], u[i], -f[i], p[i]
co.matrix_world = M
sc.collection.objects.link(co)
sc.camera = co

sc.render.engine = "CYCLES"
cy = sc.cycles
cy.device = "CPU"
cy.samples = SPP
cy.use_adaptive_sampling = False
cy.use_denoising = DENOISE
if DENOISE:
    cy.denoiser = "OPENIMAGEDENOISE"
    cy.denoising_input_passes = "RGB_ALBEDO_NORMAL"
    cy.denoising_prefilter = "ACCURATE"
cy.seed = SEED
import os
MB = int(os.environ.get("MAXBOUNCES", "16"))
cy.max_bounces = MB
cy.diffuse_bounces = MB
cy.glossy_bounces = MB
cy.transmission_bounces = 16
cy.transparent_max_bounces = 8
cy.blur_glossy = 0.0
cy.sample_clamp_direct = 0.0
cy.sample_clamp_indirect = 0.0
cy.light_sampling_threshold = 0.0
cy.caustics_reflective = True
cy.caustics_refractive = True
cy.pixel_filter_type = "BOX"
cy.filter_width = 1.0
sc.render.resolution_x, sc.render.resolution_y = W, H
sc.render.resolution_percentage = 100
sc.view_settings.view_transform = "Standard"
sc.view_settings.look = "None"
sc.view_settings.exposure = 0.0
sc.view_settings.gamma = 1.0
sc.render.image_settings.file_format = "OPEN_EXR"
sc.render.image_settings.color_depth = "32"
sc.render.image_settings.color_mode = "RGB"
sc.render.filepath = OUT + ".exr"
t_setup = time.time() - t_start
t0 = time.time()
bpy.ops.render.render(write_still=True)
t_render = time.time() - t0
img = bpy.data.images.load(OUT + ".exr")
px = np.array(img.pixels[:], dtype=np.float32).reshape(H, W, 4)[::-1, :, :3]
np.save(OUT + ".npy", np.ascontiguousarray(px))
from PIL import Image
srgb = np.where(px <= 0.0031308, 12.92 * px, 1.055 * np.power(np.clip(px, 0.0031308, None), 1 / 2.4) - 0.055)
Image.fromarray((np.clip(srgb, 0, 1) * 255 + 0.5).astype(np.uint8)).save(OUT + ".png")
print(json.dumps({"engine": "cycles_cpu", "scene": stem.split("/")[-1], "w": W, "h": H, "spp": SPP, "seed": SEED,
                  "denoise": DENOISE, "setup_s": round(t_setup, 3), "render_s": round(t_render, 3),
                  "threads": sc.render.threads, "blender": bpy.app.version_string}))
