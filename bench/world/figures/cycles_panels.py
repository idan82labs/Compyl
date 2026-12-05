#!/usr/bin/env python3
"""Cycles referee renders of the sampled people (figures evidence, contact sheet).

    <python-with-bpy> cycles_panels.py <samples_dir> <out_dir> [samples]

Loads samples_dir/person_<i>.obj (i = 0..7, metres, Z up, facing -Y, as exported by the
engine), gives them the engine's skin material (Principled BSDF: base colour, roughness,
subsurface), lights them like the engine panels (two suns plus a uniform world) and renders
front and side views with Cycles on the CPU. Run from a scratch directory.
"""
import os
import sys

import bpy
from mathutils import Vector

SKIN = (0.78, 0.57, 0.47)


def lin(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def setup(spp):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = spp
    sc.cycles.use_denoising = True
    sc.render.resolution_x, sc.render.resolution_y = 240, 400
    sc.view_settings.view_transform = "Standard"
    world = bpy.data.worlds.new("w")
    sc.world = world
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs[0].default_value = (0.35, 0.37, 0.42, 1.0)
    for d, e, ang in (((0.45, -0.75, 0.62), 2.6, 0.1), ((-0.7, -0.2, 0.4), 0.62, 0.3)):
        sun = bpy.data.lights.new("sun", "SUN")
        sun.energy = e
        sun.angle = ang
        o = bpy.data.objects.new("sun", sun)
        sc.collection.objects.link(o)
        o.rotation_euler = Vector(d).to_track_quat("Z", "Y").to_euler()
    bpy.ops.mesh.primitive_plane_add(size=6.0)
    fl = bpy.context.active_object
    m = bpy.data.materials.new("floor")
    m.use_nodes = True
    m.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.26, 0.26, 0.26, 1)
    m.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = 0.8
    fl.data.materials.append(m)
    cam = bpy.data.cameras.new("cam")
    cam.lens = 70.0
    co = bpy.data.objects.new("cam", cam)
    sc.collection.objects.link(co)
    sc.camera = co
    return co


def skin_material():
    m = bpy.data.materials.new("skin")
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (lin(SKIN[0]), lin(SKIN[1]), lin(SKIN[2]), 1)
    b.inputs["Roughness"].default_value = 0.45
    b.inputs["Subsurface Weight"].default_value = 0.15
    b.inputs["Subsurface Radius"].default_value = (1.0, 0.35, 0.2)
    b.inputs["Subsurface Scale"].default_value = 0.01
    return m


def main():
    src, out = sys.argv[1], sys.argv[2]
    spp = int(sys.argv[3]) if len(sys.argv) > 3 else 32
    os.makedirs(out, exist_ok=True)
    for i in range(8):
        cam = setup(spp)
        bpy.ops.wm.obj_import(filepath=os.path.join(src, f"person_{i}.obj"), forward_axis="Y", up_axis="Z")
        body = [o for o in bpy.context.scene.objects if o.type == "MESH" and o.name != "Plane"][0]
        body.data.materials.append(skin_material())
        for p in body.data.polygons:
            p.use_smooth = True
        h = max((body.matrix_world @ v.co).z for v in body.data.vertices)
        tgt = Vector((0.0, 0.0, 0.5 * h))
        for view, eye in (("front", Vector((0.0, -6.0, 0.55 * h))), ("side", Vector((6.0, 0.0, 0.55 * h)))):
            cam.location = eye
            cam.rotation_euler = (tgt - eye).to_track_quat("-Z", "Y").to_euler()
            bpy.context.scene.render.filepath = os.path.join(out, f"cycles_person_{i}_{view}.png")
            bpy.ops.render.render(write_still=True)
        print("rendered person", i)


if __name__ == "__main__":
    main()
