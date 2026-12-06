# SPDX-License-Identifier: GPL-3.0-or-later
"""One-feature .blend scenes for bisecting renderer bias against Cycles (deliverable 0).

    python -I minimal_scenes.py OUT_DIR [--size 200x150]

Every scene starts from Blender's factory settings (so Cycles keeps its defaults: Blackman-
Harris 1.5 px, 12/4/4 bounces, clamp indirect 10, filter glossy 1, light tree), uses default
Principled BSDFs with the stated base colour / metallic / roughness, and a 50 mm camera.
Scenes: plane_area, plane_sun, plane_point, plane_point_soft, plane_spot, world_only,
glossy_sphere, metal_rough, corner, area_tinted.
"""
import math
import os
import sys

import bpy
from mathutils import Vector


def reset(w, h):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.render.resolution_x, sc.render.resolution_y = w, h
    sc.render.resolution_percentage = 100
    world = bpy.data.worlds.new("World")
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs["Color"].default_value = (0, 0, 0, 1)
    world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.0
    sc.world = world
    return sc


def world(rgb, strength=1.0):
    bg = bpy.context.scene.world.node_tree.nodes["Background"]
    bg.inputs["Color"].default_value = (*rgb, 1)
    bg.inputs["Strength"].default_value = strength


def mat(name, base=(0.8, 0.8, 0.8), metallic=0.0, rough=0.5):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    p = m.node_tree.nodes["Principled BSDF"]
    p.inputs["Base Color"].default_value = (*base, 1)
    p.inputs["Metallic"].default_value = metallic
    p.inputs["Roughness"].default_value = rough
    return m


def link(ob):
    bpy.context.scene.collection.objects.link(ob)
    return ob


def plane(name, size, loc=(0, 0, 0), rot=(0, 0, 0), m=None):
    me = bpy.data.meshes.new(name)
    s = size / 2
    me.from_pydata([(-s, -s, 0), (s, -s, 0), (s, s, 0), (-s, s, 0)], [], [(0, 1, 2, 3)])
    me.update()
    ob = link(bpy.data.objects.new(name, me))
    ob.location, ob.rotation_euler = loc, rot
    if m:
        me.materials.append(m)
    return ob


def sphere(name, r, loc, m, seg=48, rings=24):
    import bmesh
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=seg, v_segments=rings, radius=r)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    for p in me.polygons:
        p.use_smooth = True
    me.materials.append(m)
    ob = link(bpy.data.objects.new(name, me))
    ob.location = loc
    return ob


def light(kind, name, loc, energy, rot=(0, 0, 0), color=(1, 1, 1), **kw):
    d = bpy.data.lights.new(name, kind)
    d.energy = energy
    d.color = color
    for k, v in kw.items():
        setattr(d, k, v)
    ob = link(bpy.data.objects.new(name, d))
    ob.location, ob.rotation_euler = loc, rot
    return ob


def camera(eye, target):
    cd = bpy.data.cameras.new("Camera")
    cd.lens = 50
    ob = link(bpy.data.objects.new("Camera", cd))
    ob.location = eye
    ob.rotation_mode = "QUATERNION"
    ob.rotation_quaternion = (Vector(target) - Vector(eye)).to_track_quat("-Z", "Y")
    bpy.context.scene.camera = ob


def build(name):
    floor = mat("floor", (0.8, 0.8, 0.8), 0.0, 0.5)
    if name in ("plane_area", "plane_sun", "plane_point", "plane_point_soft", "plane_spot",
                "area_tinted"):
        plane("floor", 6.0, m=floor)
        sphere("ball", 0.5, (0, 0, 0.5), mat("ball", (0.6, 0.3, 0.2), 0.0, 0.4))
        camera((0, -5.5, 3.2), (0, 0, 0.3))
        if name == "plane_area":
            light("AREA", "key", (0.5, -0.5, 2.5), 300, shape="RECTANGLE", size=1.0, size_y=0.6)
        elif name == "area_tinted":
            light("AREA", "key", (0.5, -0.5, 2.5), 300, color=(1.0, 0.95, 0.88),
                  shape="RECTANGLE", size=1.0, size_y=0.6)
        elif name == "plane_sun":
            light("SUN", "sun", (0, 0, 5), 3.0, rot=(0.6, 0.2, 0.4), angle=0.1)
        elif name == "plane_point":
            l = light("POINT", "pt", (1.2, -1.0, 2.0), 600, shadow_soft_size=0.1)
            l.data.use_soft_falloff = False
        elif name == "plane_point_soft":
            light("POINT", "pt", (1.2, -1.0, 2.0), 600, shadow_soft_size=0.1)
        elif name == "plane_spot":
            light("SPOT", "spot", (1.5, -1.5, 3.0), 1000, rot=(0.6, 0.0, 0.75),
                  shadow_soft_size=0.1, spot_size=math.radians(50), spot_blend=0.3)
    elif name == "world_only":
        plane("floor", 6.0, m=floor)
        sphere("ball", 0.5, (0, 0, 0.5), mat("ball", (0.6, 0.3, 0.2), 0.0, 0.4))
        camera((0, -5.5, 3.2), (0, 0, 0.3))
        world((0.5, 0.6, 0.7), 1.0)
    elif name == "glossy_sphere":
        plane("floor", 6.0, m=floor)
        sphere("ball", 0.6, (0, 0, 0.6), mat("chrome", (0.9, 0.9, 0.9), 1.0, 0.2))
        camera((0, -5.0, 2.5), (0, 0, 0.5))
        world((0.3, 0.35, 0.4), 1.0)
        light("AREA", "key", (1.5, -1.0, 3.0), 400, rot=(0.3, 0.4, 0), shape="SQUARE", size=1.0)
    elif name == "metal_rough":
        plane("floor", 6.0, m=floor)
        sphere("ball", 0.6, (0, 0, 0.6), mat("gold", (1.0, 0.77, 0.34), 1.0, 0.7))
        camera((0, -5.0, 2.5), (0, 0, 0.5))
        world((0.3, 0.35, 0.4), 1.0)
        light("AREA", "key", (1.5, -1.0, 3.0), 400, rot=(0.3, 0.4, 0), shape="SQUARE", size=1.0)
    elif name == "corner":
        wall = mat("wall", (0.8, 0.8, 0.8), 0.0, 0.5)
        plane("floor", 4.0, (0, 0, 0), m=wall)
        plane("back", 4.0, (0, 2, 2), (math.pi / 2, 0, 0), m=wall)
        plane("left", 4.0, (-2, 0, 2), (0, math.pi / 2, 0), m=wall)
        plane("ceiling", 4.0, (0, 0, 4), (math.pi, 0, 0), m=wall)
        light("AREA", "key", (0.3, 0.6, 3.9), 300, shape="RECTANGLE", size=1.0, size_y=0.5)
        camera((1.6, -4.5, 1.8), (-0.3, 0.8, 1.4))
    else:
        raise SystemExit(f"unknown scene {name}")


SCENES = ["plane_area", "plane_sun", "plane_point", "plane_point_soft", "plane_spot", "world_only",
          "glossy_sphere", "metal_rough", "corner", "area_tinted"]


def main():
    out = sys.argv[1]
    w, h = 200, 150
    if "--size" in sys.argv:
        w, h = map(int, sys.argv[sys.argv.index("--size") + 1].split("x"))
    for name in SCENES:
        reset(w, h)
        build(name)
        d = os.path.join(out, name)
        os.makedirs(d, exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=os.path.join(d, "scene.blend"), compress=False)
        print("wrote", name)


if __name__ == "__main__":
    main()
