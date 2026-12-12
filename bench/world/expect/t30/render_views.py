"""Renders the image arm's views of the T30 world with Blender (Cycles on the CPU, 16 samples,
a sun and a grey sky; no GPU is needed):
four orthographic views of the whole world (top, front, right, isometric, 1024 x 1024 px), a
labelled top view of every apartment and of the workshop the questions name (1024 x 1024 px),
and the two perspective cameras of the questions at their own 16:9 aspect (1280 x 720 px).

Fairness: every thing a question names carries a text label (the last two parts of its path)
in every view, and `key.json` maps each label to its full path, so the image arm can match
names to pixels.

usage (Python with the `bpy` module; run from a scratch directory, not the repository):
    python render_views.py PKG/t30/world.json PKG/t30/questions.json OUT_DIR

The world is the plain export (schema forma.graph-export/1): every thing is the box
box_min..box_max of its part, at `position` (base centre) with `scale`; colours are per name
stem so the same kind looks the same everywhere. Only the things the
questions name are labelled.
"""
import hashlib
import json
import math
import re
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


def bounds_of(prefix):
    """World bounds of the objects whose path is `prefix` or below it."""
    lo, hi = [1e9] * 3, [-1e9] * 3
    for ob in bpy.data.objects:
        if ob.type != "MESH" or not (ob.name == prefix or ob.name.startswith(prefix + "/")):
            continue
        for v in ob.bound_box:
            w = ob.matrix_world @ Vector(v)
            for k in range(3):
                lo[k] = min(lo[k], w[k])
                hi[k] = max(hi[k], w[k])
    return (Vector(lo), Vector(hi)) if lo[0] < 1e8 else None


def labels(scene, qs):
    """A text label above every thing the questions name; returns label -> full path."""
    named = set()
    for q in qs["questions"]:
        for w in re.findall(r"[A-Za-z0-9_./]+/[A-Za-z0-9_.]+", q["question"]):
            named.add(w.rstrip(".?"))
    key = {}
    texts = []
    for path in sorted(named):
        b = bounds_of(path)
        if b is None:
            continue
        lo, hi = b
        label = "/".join(path.split("/")[-2:])
        key[label] = path
        cu = bpy.data.curves.new("label_" + path, "FONT")
        cu.body = label
        cu.align_x = "CENTER"
        cu.size = 0.18
        ob = bpy.data.objects.new("label_" + path, cu)
        ob.location = ((lo.x + hi.x) / 2, (lo.y + hi.y) / 2, hi.z + 0.05)
        m = bpy.data.materials.new("label_" + path)
        m.use_nodes = True
        em = m.node_tree.nodes.new("ShaderNodeEmission")
        em.inputs["Color"].default_value = (1.0, 1.0, 0.1, 1.0)
        em.inputs["Strength"].default_value = 4.0
        m.node_tree.links.new(em.outputs[0], m.node_tree.nodes["Material Output"].inputs[0])
        cu.materials.append(m)
        scene.collection.objects.link(ob)
        texts.append(ob)
    return key, texts


def face(texts, cam):
    """Labels turned to face the camera."""
    for t in texts:
        t.constraints.clear()
        c = t.constraints.new("TRACK_TO")
        c.target = cam
        c.track_axis = "TRACK_Z"
        c.up_axis = "UP_Y"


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
    scene.render.image_settings.file_format = "PNG"
    key, texts = labels(scene, qs)
    json.dump(key, open(f"{out}/key.json", "w"), indent=1, sort_keys=True)
    c = (lo + hi) / 2
    size = max(hi - lo) * 1.05
    far = size * 2
    views = [
        ("ortho_top", (c.x, c.y, hi.z + far), c, size),
        ("ortho_front", (c.x, lo.y - far, c.z), c, size),
        ("ortho_right", (hi.x + far, c.y, c.z), c, size),
        ("ortho_iso", (c.x + far, c.y - far, c.z + far), c, size),
    ]
    # A top view per apartment and for the workshop the questions name (one floor each: the
    # floors above are hidden by rendering only this unit's objects' height band).
    units = set()
    for q in qs["questions"]:
        m = re.search(r"(building_\d+/floor_\d+/apt_\d+)", q["question"])
        if m:
            units.add(m.group(1))
        if "workshop/" in q["question"]:
            units.add("workshop")
    for u in sorted(units):
        b = bounds_of(u)
        if b is None:
            continue
        ulo, uhi = b
        uc = (ulo + uhi) / 2
        us = max(uhi.x - ulo.x, uhi.y - ulo.y) * 1.1
        views.append(("top_" + u.replace("/", "_"), (uc.x, uc.y, uhi.z + 0.3), uc, us))
    for name, loc, look, osize in views:
        cam = camera(scene, name, loc, look, ortho=osize)
        if name.startswith("top_"):
            # Clip at the unit's ceiling: the camera sits just above it.
            cam.data.clip_start = 0.05
        face(texts, cam)
        scene.camera = cam
        scene.render.resolution_x = 1024
        scene.render.resolution_y = 1024
        scene.render.filepath = f"{out}/{name}.png"
        bpy.ops.render.render(write_still=True)
    for cam in qs["cameras"]:
        # The questions' cameras: their own 16:9 aspect (1920x1080 scaled to 1280x720) at the
        # stated lens and a 36 mm sensor width.
        res = cam.get("resolution", [1920, 1080])
        scene.render.resolution_x = 1280
        scene.render.resolution_y = round(1280 * res[1] / res[0])
        scene.camera = camera(scene, cam["name"], cam["eye"], cam["target"], lens=cam["lens_mm"])
        face(texts, scene.camera)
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
