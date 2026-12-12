# SPDX-License-Identifier: GPL-3.0-or-later
"""Material test corpus (deliverable 6, T17): material-ball grids built by script.

    $FORMA_BLENDER_PY -I corpus.py OUT_DIR CC0_CACHE [--cell 72]

CC0_CACHE is the directory filled by ``fetch_cc0.py``. Writes, each with ``<name>.json``
(the ball list with its pixel circle, for per-material metrics):

* ``sweep_hdri.blend`` / ``sweep_area.blend``: 24 balls, 6 x 4 — roughness {0.1, 0.4, 0.8}
  x metallic {0, 1} x base {grey, orange}; four textured balls (image base colour, image
  roughness on a metal, normal map, base + ORM); Principled v2 balls (F82 metal tint,
  specular IOR level 0.25 and 1.0, specular tint), coat and sheen (not modelled: reported),
  a white rough diffuse and a near-mirror metal. Lit by the CC0 HDRI (strength 1), or by one
  area light with a black world.
* ``cc0_hdri.blend``: the 14 ambientCG materials (Color sRGB, Roughness, Metalness, NormalGL
  through a Normal Map node, Opacity -> Alpha), one ball each, UVs scaled 2 x 1 through a
  Mapping node (square texels on a UV sphere), under the HDRI.

Orthographic camera, Blender factory Cycles settings (the engine follows them through the
render hints), smooth UV spheres (64 x 32). Every image is packed into the .blend.
"""
import json
import math
import os
import sys

import numpy as np

import bpy
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Vector

CC0 = [
    "Bricks076C", "Concrete034", "Fabric030", "Fence006", "Ground054", "Leather037",
    "Marble006", "Metal032", "Metal046A", "PavingStones092", "Planks021", "Rock030",
    "Tiles074", "Wood049",
]


def reset(cols, rows, cell):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.render.resolution_x, sc.render.resolution_y = cols * cell, rows * cell
    sc.render.resolution_percentage = 100
    w = bpy.data.worlds.new("World")
    w.use_nodes = True
    sc.world = w
    bpy.ops.object.camera_add(location=(0, -20, 0), rotation=(math.pi / 2, 0, 0))
    cam = bpy.context.active_object
    cam.data.type = "ORTHO"
    cam.data.ortho_scale = float(max(cols, rows))
    sc.camera = cam
    return sc


def hdri_world(path, strength=1.0):
    nt = bpy.context.scene.world.node_tree
    bg = nt.nodes["Background"]
    bg.inputs["Strength"].default_value = strength
    env = nt.nodes.new("ShaderNodeTexEnvironment")
    env.image = bpy.data.images.load(path)
    nt.links.new(env.outputs["Color"], bg.inputs["Color"])


def area_light():
    nt = bpy.context.scene.world.node_tree
    nt.nodes["Background"].inputs["Color"].default_value = (0, 0, 0, 1)
    nt.nodes["Background"].inputs["Strength"].default_value = 0.0
    bpy.ops.object.light_add(type="AREA", location=(-3.0, -8.0, 5.0))
    lt = bpy.context.active_object
    lt.data.energy = 4000.0
    lt.data.size = 3.0
    d = Vector((0, 0, 0)) - lt.location
    lt.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()


def principled(name):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    return m, m.node_tree, m.node_tree.nodes["Principled BSDF"]


def tex(nt, img, scale=None):
    t = nt.nodes.new("ShaderNodeTexImage")
    t.image = img
    t.interpolation = "Linear"
    if scale is not None:
        mp = nt.nodes.new("ShaderNodeMapping")
        mp.inputs["Scale"].default_value = (scale[0], scale[1], 1.0)
        tc = nt.nodes.new("ShaderNodeTexCoord")
        nt.links.new(tc.outputs["UV"], mp.inputs["Vector"])
        nt.links.new(mp.outputs["Vector"], t.inputs["Vector"])
    return t


def gen_image(name, arr, colorspace, out_dir):
    h, w, c = arr.shape
    img = bpy.data.images.new(name, w, h, alpha=False)
    rgba = np.ones((h, w, 4), np.float32)
    rgba[..., :c] = arr
    img.pixels.foreach_set(rgba.ravel())
    path = os.path.join(out_dir, "textures", name + ".png")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    img.filepath_raw = path
    img.file_format = "PNG"
    img.save()
    bpy.data.images.remove(img)
    img = bpy.data.images.load(path)
    img.colorspace_settings.name = colorspace
    img.pack()
    return img


def sweep_images(out_dir):
    n = 256
    y, x = np.mgrid[0:n, 0:n] / n
    chk = (((x * 16).astype(int) + (y * 8).astype(int)) % 2).astype(np.float32)
    base = np.stack([0.1 + 0.75 * chk, 0.15 + 0.45 * chk, 0.4 - 0.25 * chk], -1)
    stripes = (0.15 + 0.7 * (0.5 + 0.5 * np.sin(2 * math.pi * 6 * y)))[..., None].repeat(3, -1)
    k = 8
    dhx = 0.04 * 2 * math.pi * k * np.cos(2 * math.pi * k * x) * np.sin(2 * math.pi * k * y)
    dhy = 0.04 * 2 * math.pi * k * np.sin(2 * math.pi * k * x) * np.cos(2 * math.pi * k * y)
    nrm = np.stack([-dhx, -dhy, np.ones_like(x)], -1)
    nrm /= np.linalg.norm(nrm, axis=-1, keepdims=True)
    albedo = np.stack([0.5 + 0.4 * np.sin(6 * x), 0.4 + 0.3 * y, 0.3 + 0.2 * np.cos(9 * y)], -1)
    orm = np.stack([np.ones_like(x), 0.15 + 0.7 * x, (y > 0.5).astype(np.float32)], -1)
    return {
        "base": gen_image("sweep_base", base, "sRGB", out_dir),
        "stripes": gen_image("sweep_rough", stripes, "Non-Color", out_dir),
        "normal": gen_image("sweep_normal", nrm * 0.5 + 0.5, "Non-Color", out_dir),
        "albedo": gen_image("sweep_albedo", albedo, "sRGB", out_dir),
        "orm": gen_image("sweep_orm", orm, "Non-Color", out_dir),
    }


def sweep_materials(imgs):
    out = []
    grey, orange = (0.8, 0.8, 0.8), (0.8, 0.3, 0.1)
    for metal in (0.0, 1.0):
        for bname, base in (("grey", grey), ("orange", orange)):
            for r in (0.1, 0.4, 0.8):
                m, nt, p = principled(f"{bname}_m{int(metal)}_r{r}")
                p.inputs["Base Color"].default_value = (*base, 1)
                p.inputs["Metallic"].default_value = metal
                p.inputs["Roughness"].default_value = r
                out.append(m)
    s = (2.0, 1.0)
    m, nt, p = principled("tex_base")
    nt.links.new(tex(nt, imgs["base"], s).outputs["Color"], p.inputs["Base Color"])
    p.inputs["Roughness"].default_value = 0.4
    out.append(m)
    m, nt, p = principled("tex_rough_metal")
    p.inputs["Base Color"].default_value = (0.9, 0.6, 0.3, 1)
    p.inputs["Metallic"].default_value = 1.0
    nt.links.new(tex(nt, imgs["stripes"], s).outputs["Color"], p.inputs["Roughness"])
    out.append(m)
    m, nt, p = principled("tex_normal")
    p.inputs["Base Color"].default_value = (0.6, 0.6, 0.65, 1)
    p.inputs["Roughness"].default_value = 0.3
    nm = nt.nodes.new("ShaderNodeNormalMap")
    nt.links.new(tex(nt, imgs["normal"], s).outputs["Color"], nm.inputs["Color"])
    nt.links.new(nm.outputs["Normal"], p.inputs["Normal"])
    out.append(m)
    m, nt, p = principled("tex_orm")
    nt.links.new(tex(nt, imgs["albedo"], s).outputs["Color"], p.inputs["Base Color"])
    sep = nt.nodes.new("ShaderNodeSeparateColor")
    nt.links.new(tex(nt, imgs["orm"], s).outputs["Color"], sep.inputs["Color"])
    nt.links.new(sep.outputs["Green"], p.inputs["Roughness"])
    nt.links.new(sep.outputs["Blue"], p.inputs["Metallic"])
    out.append(m)

    def const(name, **kw):
        m, nt, p = principled(name)
        for k, v in kw.items():
            key = k.replace("_", " ").title().replace("Ior", "IOR")
            p.inputs[key].default_value = (*v, 1) if isinstance(v, tuple) else v
        out.append(m)

    const("v2_metal_tint", base_color=(0.95, 0.9, 0.85), metallic=1.0, roughness=0.3,
          specular_tint=(0.6, 0.8, 1.0))
    const("v2_ior_level_low", base_color=(0.05, 0.05, 0.05), roughness=0.2,
          specular_ior_level=0.25)
    const("v2_ior_level_high", base_color=(0.05, 0.1, 0.3), roughness=0.2,
          specular_ior_level=1.0)
    const("v2_spec_tint", base_color=(0.2, 0.2, 0.2), roughness=0.25,
          specular_tint=(1.0, 0.5, 0.2))
    const("coat_unmodelled", base_color=(0.7, 0.1, 0.1), roughness=0.5, coat_weight=1.0)
    const("sheen_unmodelled", base_color=(0.1, 0.2, 0.6), roughness=0.6, sheen_weight=1.0)
    const("white_diffuse", base_color=(0.9, 0.9, 0.9), roughness=1.0)
    const("mirror_metal", base_color=(0.95, 0.95, 0.95), metallic=1.0, roughness=0.02)
    return out


def cc0_materials(cache):
    out = []
    for mid in CC0:
        d = os.path.join(cache, mid)
        m, nt, p = principled(mid)

        def img(kind, cs):
            path = os.path.join(d, kind + ".jpg")
            if not os.path.exists(path):
                return None
            i = bpy.data.images.load(path)
            i.colorspace_settings.name = cs
            return i

        s = (2.0, 1.0)
        nt.links.new(tex(nt, img("Color", "sRGB"), s).outputs["Color"], p.inputs["Base Color"])
        nt.links.new(tex(nt, img("Roughness", "Non-Color"), s).outputs["Color"],
                     p.inputs["Roughness"])
        mt = img("Metalness", "Non-Color")
        if mt is not None:
            nt.links.new(tex(nt, mt, s).outputs["Color"], p.inputs["Metallic"])
        nm = nt.nodes.new("ShaderNodeNormalMap")
        nt.links.new(tex(nt, img("NormalGL", "Non-Color"), s).outputs["Color"],
                     nm.inputs["Color"])
        nt.links.new(nm.outputs["Normal"], p.inputs["Normal"])
        op = img("Opacity", "Non-Color")
        if op is not None:
            nt.links.new(tex(nt, op, s).outputs["Color"], p.inputs["Alpha"])
        out.append(m)
    return out


def balls(sc, mats, cols, rows, cell):
    """One smooth UV sphere per material on a cols x rows grid; returns the pixel circles."""
    cam = sc.camera
    w, h = sc.render.resolution_x, sc.render.resolution_y
    out = []
    for i, m in enumerate(mats):
        cx = (i % cols) - (cols - 1) / 2
        cz = (rows - 1) / 2 - (i // cols)
        bpy.ops.mesh.primitive_uv_sphere_add(radius=0.42, location=(cx, 0, cz),
                                             segments=64, ring_count=32)
        bpy.ops.object.shade_smooth()
        o = bpy.context.active_object
        o.name = m.name
        o.rotation_euler = (0, 0, math.radians(-30))
        o.data.materials.append(m)
        c = world_to_camera_view(sc, cam, Vector((cx, 0, cz)))
        e = world_to_camera_view(sc, cam, Vector((cx + 0.42, 0, cz)))
        out.append({"material": m.name, "x": c.x * w, "y": (1 - c.y) * h,
                    "r": (e.x - c.x) * w})
    return out


def save(out_dir, name, layout):
    # Self-contained: the bridge copies the .blend into a job directory, where relative
    # image paths would no longer resolve.
    for img in bpy.data.images:
        if img.source == "FILE" and not img.packed_file:
            img.pack()
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out_dir, name + ".blend"))
    with open(os.path.join(out_dir, name + ".json"), "w") as f:
        json.dump({"balls": layout}, f, indent=1)


def main():
    args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    cell = 72
    if "--cell" in args:
        cell = int(args[args.index("--cell") + 1])
        args = args[: args.index("--cell")]
    out_dir, cache = os.path.abspath(args[-2]), os.path.abspath(args[-1])
    os.makedirs(out_dir, exist_ok=True)
    hdr = os.path.join(cache, "studio_small_09_1k.hdr")
    for light in ("hdri", "area"):
        sc = reset(6, 4, cell)
        mats = sweep_materials(sweep_images(out_dir))
        if light == "hdri":
            hdri_world(hdr)
        else:
            area_light()
        save(out_dir, f"sweep_{light}", balls(sc, mats, 6, 4, cell))
    sc = reset(5, 3, cell + 24)
    hdri_world(hdr)
    save(out_dir, "cc0_hdri", balls(sc, cc0_materials(cache), 5, 3, cell + 24))


main()
