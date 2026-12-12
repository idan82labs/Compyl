# SPDX-License-Identifier: GPL-3.0-or-later
"""Textured test fixture for the materials track, built by script (no binary assets
committed). Images are generated with numpy and packed into the .blend.

    FORMA_BLENDER_PY=... $FORMA_BLENDER_PY -I fixtures_tex.py OUT_DIR

Writes OUT_DIR/tex_scene.blend (and OUT_DIR/bake_scene.blend, see ``bake_scene``):

* ``floor``  checker (sRGB PNG) through Mapping (offset, scale, z rotation) -> Base Color
* ``ball``   smooth UV sphere: albedo (sRGB) -> Base Color; ORM (Non-Color) -> Separate
             Color: G -> Roughness, B -> Metallic; normal map (Non-Color) -> Normal Map
             (strength 0.8); a point-domain colour attribute
* ``crate``  cube, rotated, non-uniform and mirrored scale, same material as ``ball``
* ``noisy``  Noise Texture -> Roughness (bakeable)
* ``fresnel`` Layer Weight -> Mix -> Base Color (not bakeable: view dependent)
* ``mixer``  Mix Shader of Diffuse and Glossy (not bakeable: not one Principled BSDF)
* world: equirect float EXR (64x32) -> Mapping (z rotation 0.7) -> Background (strength 1.5)
* Cycles: diffuse 3 / glossy 5 bounces, clamp indirect 5, filter glossy 0.5, Gaussian 2 px.
"""
import math
import os
import sys

import numpy as np

import bpy


def image(name, arr, fmt, colorspace, out_dir, is_float=False):
    h, w, c = arr.shape
    img = bpy.data.images.new(name, w, h, alpha=(c == 4), float_buffer=is_float)
    rgba = np.ones((h, w, 4), np.float32)
    rgba[..., :c] = arr
    img.pixels.foreach_set(rgba.ravel())
    ext = {"PNG": ".png", "OPEN_EXR": ".exr"}[fmt]
    path = os.path.join(out_dir, "textures", name + ext)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    img.filepath_raw = path
    img.file_format = fmt
    img.save()
    bpy.data.images.remove(img)
    img = bpy.data.images.load(path)
    img.colorspace_settings.name = colorspace
    img.pack()
    return img


def textures(out_dir):
    n = 128
    y, x = np.mgrid[0:n, 0:n] / n
    checker = (((x * 8).astype(int) + (y * 8).astype(int)) % 2).astype(np.float32)
    chk = np.stack([0.15 + 0.7 * checker, 0.2 + 0.5 * checker, 0.25 + 0.1 * checker], -1)
    albedo = np.stack([0.5 + 0.4 * np.sin(6 * x), 0.4 + 0.3 * y, 0.3 + 0.2 * np.cos(9 * y)], -1)
    orm = np.stack([np.ones_like(x), 0.2 + 0.7 * x, (y > 0.5).astype(np.float32)], -1)
    # Tangent-space normal map: bumps from a height field h = 0.05 sin(2πkx) sin(2πky).
    k = 4
    dhx = 0.05 * 2 * math.pi * k * np.cos(2 * math.pi * k * x) * np.sin(2 * math.pi * k * y)
    dhy = 0.05 * 2 * math.pi * k * np.sin(2 * math.pi * k * x) * np.cos(2 * math.pi * k * y)
    nrm = np.stack([-dhx, -dhy, np.ones_like(x)], -1)
    nrm /= np.linalg.norm(nrm, axis=-1, keepdims=True)
    nrm = nrm * 0.5 + 0.5
    imgs = {
        "checker": image("checker", chk.astype(np.float32), "PNG", "sRGB", out_dir),
        "albedo": image("albedo", albedo.astype(np.float32), "PNG", "sRGB", out_dir),
        "orm": image("orm", orm.astype(np.float32), "PNG", "Non-Color", out_dir),
        "normal": image("normal", nrm.astype(np.float32), "PNG", "Non-Color", out_dir),
    }
    # Equirect sky: row 0 = bottom. Ground dark, sky gradient, a small bright sun.
    H, W = 32, 64
    g = np.mgrid[0:H, 0:W] + 0.5
    v, u = g[0] / H, g[1] / W
    theta = math.pi * (1 - v)  # 0 at +Z
    phi = -2 * math.pi * (u - 0.5)  # Cycles: u = (atan2(y, x) - pi) / -2pi
    sky = np.stack([0.3 + 0.5 * np.cos(theta).clip(0), 0.4 + 0.5 * np.cos(theta).clip(0),
                    0.6 + 0.6 * np.cos(theta).clip(0)], -1)
    sky[theta > math.pi / 2] = [0.1, 0.08, 0.06]
    sd = np.array([math.cos(0.6) * math.cos(1.0), math.cos(0.6) * math.sin(1.0), math.sin(0.6)])
    d = np.stack([np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), np.cos(theta)], -1)
    sky[(d @ sd) > math.cos(0.12)] = [40.0, 36.0, 30.0]
    imgs["env"] = image("env", sky.astype(np.float32), "OPEN_EXR", "Linear Rec.709", out_dir,
                        is_float=True)
    return imgs


def principled(name):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    p = nt.nodes["Principled BSDF"]
    return m, nt, p


def tex_node(nt, img, interp="Linear"):
    t = nt.nodes.new("ShaderNodeTexImage")
    t.image = img
    t.interpolation = interp
    return t


def materials(imgs):
    out = {}
    m, nt, p = principled("checker_mat")
    t = tex_node(nt, imgs["checker"])
    mp = nt.nodes.new("ShaderNodeMapping")
    mp.inputs["Location"].default_value = (0.1, 0.2, 0.0)
    mp.inputs["Rotation"].default_value = (0.0, 0.0, 0.3)
    mp.inputs["Scale"].default_value = (4.0, 4.0, 1.0)
    tc = nt.nodes.new("ShaderNodeTexCoord")
    nt.links.new(tc.outputs["UV"], mp.inputs["Vector"])
    nt.links.new(mp.outputs["Vector"], t.inputs["Vector"])
    nt.links.new(t.outputs["Color"], p.inputs["Base Color"])
    p.inputs["Roughness"].default_value = 0.6
    out["checker"] = m

    m, nt, p = principled("pbr_mat")
    nt.links.new(tex_node(nt, imgs["albedo"]).outputs["Color"], p.inputs["Base Color"])
    sep = nt.nodes.new("ShaderNodeSeparateColor")
    nt.links.new(tex_node(nt, imgs["orm"]).outputs["Color"], sep.inputs["Color"])
    nt.links.new(sep.outputs["Green"], p.inputs["Roughness"])
    nt.links.new(sep.outputs["Blue"], p.inputs["Metallic"])
    nm = nt.nodes.new("ShaderNodeNormalMap")
    nm.inputs["Strength"].default_value = 0.8
    nt.links.new(tex_node(nt, imgs["normal"]).outputs["Color"], nm.inputs["Color"])
    nt.links.new(nm.outputs["Normal"], p.inputs["Normal"])
    out["pbr"] = m

    m, nt, p = principled("noise_mat")
    nz = nt.nodes.new("ShaderNodeTexNoise")
    nt.links.new(nz.outputs["Fac"], p.inputs["Roughness"])
    out["noise"] = m

    m, nt, p = principled("fresnel_mat")
    lw = nt.nodes.new("ShaderNodeLayerWeight")
    mix = nt.nodes.new("ShaderNodeMix")
    mix.data_type = "RGBA"
    mix.inputs[6].default_value = (0.8, 0.1, 0.1, 1)
    mix.inputs[7].default_value = (0.1, 0.1, 0.8, 1)
    nt.links.new(lw.outputs["Facing"], mix.inputs["Factor"])
    nt.links.new(mix.outputs[2], p.inputs["Base Color"])
    out["fresnel"] = m

    m = bpy.data.materials.new("mixshader_mat")
    m.use_nodes = True
    nt = m.node_tree
    for n in list(nt.nodes):
        nt.nodes.remove(n)
    o = nt.nodes.new("ShaderNodeOutputMaterial")
    a = nt.nodes.new("ShaderNodeBsdfDiffuse")
    b = nt.nodes.new("ShaderNodeBsdfGlossy")
    mx = nt.nodes.new("ShaderNodeMixShader")
    nt.links.new(a.outputs[0], mx.inputs[1])
    nt.links.new(b.outputs[0], mx.inputs[2])
    nt.links.new(mx.outputs[0], o.inputs["Surface"])
    out["mixshader"] = m
    return out


def world(imgs):
    w = bpy.data.worlds.new("World")
    bpy.context.scene.world = w
    w.use_nodes = True
    nt = w.node_tree
    bg = nt.nodes["Background"]
    bg.inputs["Strength"].default_value = 1.5
    env = nt.nodes.new("ShaderNodeTexEnvironment")
    env.image = imgs["env"]
    mp = nt.nodes.new("ShaderNodeMapping")
    mp.inputs["Rotation"].default_value = (0.0, 0.0, 0.7)
    tc = nt.nodes.new("ShaderNodeTexCoord")
    nt.links.new(tc.outputs["Generated"], mp.inputs["Vector"])
    nt.links.new(mp.outputs["Vector"], env.inputs["Vector"])
    nt.links.new(env.outputs["Color"], bg.inputs["Color"])


def obj(op, name, mat, **kw):
    op(**kw)
    o = bpy.context.active_object
    o.name = name
    o.data.materials.append(mat)
    return o


def main():
    out_dir = sys.argv[-1]
    os.makedirs(out_dir, exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.render.resolution_x, sc.render.resolution_y = 160, 120
    cy = sc.cycles
    cy.diffuse_bounces, cy.glossy_bounces = 3, 5
    cy.sample_clamp_indirect = 5.0
    cy.blur_glossy = 0.5
    cy.pixel_filter_type = "GAUSSIAN"
    cy.filter_width = 2.0
    imgs = textures(out_dir)
    mats = materials(imgs)
    world(imgs)
    obj(bpy.ops.mesh.primitive_plane_add, "floor", mats["checker"], size=6.0)
    b = obj(bpy.ops.mesh.primitive_uv_sphere_add, "ball", mats["pbr"], radius=0.6,
            location=(0, 0, 0.6), segments=24, ring_count=12)
    bpy.ops.object.shade_smooth()
    ca = b.data.color_attributes.new("tint", "FLOAT_COLOR", "POINT")
    for i, d in enumerate(ca.data):
        d.color = (0.5 + 0.5 * math.sin(i), 0.5, 0.25 + 0.001 * i, 1.0)
    b.data.color_attributes.render_color_index = 0
    c = obj(bpy.ops.mesh.primitive_cube_add, "crate", mats["pbr"], size=0.5,
            location=(1.3, 0.4, 0.4), rotation=(0.3, 0.2, 0.9))
    c.scale = (-1.0, 2.0, 0.5)
    obj(bpy.ops.mesh.primitive_cube_add, "noisy", mats["noise"], size=0.4,
        location=(-1.2, 0.5, 0.2))
    obj(bpy.ops.mesh.primitive_cube_add, "fresnel", mats["fresnel"], size=0.4,
        location=(-1.2, -0.6, 0.2))
    obj(bpy.ops.mesh.primitive_cube_add, "mixer", mats["mixshader"], size=0.4,
        location=(0.2, -1.4, 0.2))
    bpy.ops.object.light_add(type="AREA", location=(1.0, -1.0, 3.0))
    bpy.context.active_object.data.energy = 200
    bpy.ops.object.camera_add(location=(0, -4.5, 2.4))
    cam = bpy.context.active_object
    cam.rotation_euler = (math.radians(65), 0, 0)
    sc.camera = cam
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out_dir, "tex_scene.blend"))
    bake_scene(out_dir)


def procedural_materials():
    """Two procedural-node materials for the bake path (D4/D6)."""
    out = {}
    # Wood-like: noise -> colour ramp -> base colour, noise -> map range -> roughness.
    m, nt, p = principled("wood_mat")
    nz = nt.nodes.new("ShaderNodeTexNoise")
    nz.inputs["Scale"].default_value = 6.0
    nz.inputs["Detail"].default_value = 4.0
    tc = nt.nodes.new("ShaderNodeTexCoord")
    nt.links.new(tc.outputs["UV"], nz.inputs["Vector"])
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].color = (0.25, 0.12, 0.05, 1)
    ramp.color_ramp.elements[1].color = (0.75, 0.5, 0.3, 1)
    nt.links.new(nz.outputs["Fac"], ramp.inputs["Fac"])
    nt.links.new(ramp.outputs["Color"], p.inputs["Base Color"])
    mr = nt.nodes.new("ShaderNodeMapRange")
    mr.inputs["To Min"].default_value = 0.3
    mr.inputs["To Max"].default_value = 0.8
    nt.links.new(nz.outputs["Fac"], mr.inputs["Value"])
    nt.links.new(mr.outputs["Result"], p.inputs["Roughness"])
    out["wood"] = m
    # Bumpy: Voronoi -> base colour (object coordinates), noise -> Bump -> Normal.
    m, nt, p = principled("bumpy_mat")
    vo = nt.nodes.new("ShaderNodeTexVoronoi")
    vo.inputs["Scale"].default_value = 4.0
    tc = nt.nodes.new("ShaderNodeTexCoord")
    nt.links.new(tc.outputs["Object"], vo.inputs["Vector"])
    nt.links.new(vo.outputs["Color"], p.inputs["Base Color"])
    nz = nt.nodes.new("ShaderNodeTexNoise")
    nz.inputs["Scale"].default_value = 10.0
    nt.links.new(tc.outputs["Object"], nz.inputs["Vector"])
    bump = nt.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.4
    nt.links.new(nz.outputs["Fac"], bump.inputs["Height"])
    nt.links.new(bump.outputs["Normal"], p.inputs["Normal"])
    p.inputs["Roughness"].default_value = 0.35
    out["bumpy"] = m
    return out


def bake_scene(out_dir):
    """bake_scene.blend: ``wood`` (UV sphere, has UVs), ``blob`` (ico sphere without UVs:
    exercises the Smart UV Project fallback), ``fresnel`` (not bakeable), HDRI world."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.render.resolution_x, sc.render.resolution_y = 160, 120
    imgs = textures(out_dir)
    mats = materials(imgs)
    mats.update(procedural_materials())
    world(imgs)
    obj(bpy.ops.mesh.primitive_plane_add, "floor", mats["checker"], size=6.0)
    obj(bpy.ops.mesh.primitive_uv_sphere_add, "wood", mats["wood"], radius=0.5,
        location=(-0.7, 0, 0.5), segments=32, ring_count=16)
    bpy.ops.object.shade_smooth()
    obj(bpy.ops.mesh.primitive_ico_sphere_add, "blob", mats["bumpy"], radius=0.5,
        location=(0.7, 0, 0.5), subdivisions=3)
    bpy.ops.object.shade_smooth()
    blob = bpy.data.objects["blob"]
    while len(blob.data.uv_layers):
        blob.data.uv_layers.remove(blob.data.uv_layers[0])
    obj(bpy.ops.mesh.primitive_cube_add, "fresnel", mats["fresnel"], size=0.4,
        location=(0.0, -1.0, 0.2))
    bpy.ops.object.camera_add(location=(0, -4.0, 1.8))
    cam = bpy.context.active_object
    cam.rotation_euler = (math.radians(72), 0, 0)
    sc.camera = cam
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out_dir, "bake_scene.blend"))


main()
