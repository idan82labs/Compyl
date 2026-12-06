"""Renders the image arm's views of the T30 world with Blender (Cycles on the CPU, 16 samples,
a sun and a grey sky; no GPU is needed):
four orthographic views of the whole world (top, front, right, isometric) and the two
perspective cameras of the questions, 1024 x 1024 px each.

usage (Python with the `bpy` module; run from a scratch directory, not the repository):
    python render_views.py PKG/t30/world.json PKG/t30/questions.json OUT_DIR

The world is the plain export (schema forma.graph-export/1): every thing is the box
box_min..box_max of its part, at `position` (base centre) with `scale`; colours are per name
stem so the same kind looks the same everywhere. Nothing is labelled: the arm sees what an
agent with screenshots would see.
"""
import hashlib
import json
import math
import sys

import bpy
from mathutils import Vector


def colour(stem):
    h = hashlib.sha256(stem.encode()).digest()
    return (0.25 + 0.6 * h[0] / 255, 0.25 + 0.6 * h[1] / 255, 0.25 + 0.6 * h[2] / 255, 1.0)


def stem_of(name):
    t = name.rstrip("0123456789")
    if t == name or not t:
        return name
    return t.rstrip("_.-")


def build(world):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    parts = {}
    for n in world["nodes"]:
        if "box_min" in n:
            parts[n["path"]] = (n["box_min"], n["box_max"])
    mats = {}
    lo = [1e9] * 3
    hi = [-1e9] * 3
    for n in world["nodes"]:
        if n.get("library") or "position" not in n:
            continue
        key = n.get("part", n["path"])
        if key not in parts:
            continue
        (x0, y0, z0), (x1, y1, z1) = parts[key]
        s = n.get("scale", 1.0)
        p = n["position"]
        me = bpy.data.meshes.new(n["path"])
        v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
             (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
        f = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
        me.from_pydata([(a * s, b * s, c * s) for a, b, c in v], [], f)
        me.update()
        ob = bpy.data.objects.new(n["path"], me)
        ob.location = p
        st = stem_of(n["path"].rsplit("/", 1)[-1])
        if st not in mats:
            m = bpy.data.materials.new(st)
            m.use_nodes = True
            m.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = colour(st)
            m.diffuse_color = colour(st)
            mats[st] = m
        me.materials.append(mats[st])
        scene.collection.objects.link(ob)
        for k in range(3):
            lo[k] = min(lo[k], p[k] + (x0, y0, z0)[k] * s)
            hi[k] = max(hi[k], p[k] + (x1, y1, z1)[k] * s)
    return scene, Vector(lo), Vector(hi)


def camera(scene, name, loc, look, ortho=None, lens=50.0):
    cd = bpy.data.cameras.new(name)
    if ortho:
        cd.type = "ORTHO"
        cd.ortho_scale = ortho
    else:
        cd.lens = lens
    cd.sensor_width = 36.0
    cd.clip_end = 1000.0
    ob = bpy.data.objects.new(name, cd)
    scene.collection.objects.link(ob)
    ob.location = loc
    d = Vector(look) - Vector(loc)
    ob.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
    return ob


def main(world_path, questions_path, out):
    world = json.load(open(world_path))
    qs = json.load(open(questions_path))
    scene, lo, hi = build(world)
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 16
    scene.cycles.use_denoising = True
    w = bpy.data.worlds.new("sky")
    w.use_nodes = True
    w.node_tree.nodes["Background"].inputs["Color"].default_value = (0.6, 0.62, 0.65, 1.0)
    w.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.6
    scene.world = w
    sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
    sun.data.energy = 3.0
    sun.rotation_euler = (0.6, 0.2, 0.8)
    scene.collection.objects.link(sun)
    scene.render.resolution_x = 1024
    scene.render.resolution_y = 1024
    scene.render.image_settings.file_format = "PNG"
    c = (lo + hi) / 2
    size = max(hi - lo) * 1.05
    far = size * 2
    views = [
        ("ortho_top", (c.x, c.y, hi.z + far), c),
        ("ortho_front", (c.x, lo.y - far, c.z), c),
        ("ortho_right", (hi.x + far, c.y, c.z), c),
        ("ortho_iso", (c.x + far, c.y - far, c.z + far), c),
    ]
    for name, loc, look in views:
        scene.camera = camera(scene, name, loc, look, ortho=size)
        scene.render.filepath = f"{out}/{name}.png"
        bpy.ops.render.render(write_still=True)
    for cam in qs["cameras"]:
        # The questions' cameras are 1920x1080 at the stated lens; the view is rendered square
        # at 1024 px with the same horizontal field of view.
        scene.camera = camera(scene, cam["name"], cam["eye"], cam["target"], lens=cam["lens_mm"])
        # A light at the camera (interiors are shaded by the floor above).
        flash = bpy.data.objects.new(cam["name"] + "_light", bpy.data.lights.new(cam["name"] + "_light", "POINT"))
        flash.data.energy = 1500.0
        flash.location = cam["eye"]
        scene.collection.objects.link(flash)
        scene.render.filepath = f"{out}/{cam['name']}.png"
        bpy.ops.render.render(write_still=True)
        bpy.data.objects.remove(flash)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], sys.argv[3])
