"""Blender id-buffer referee for the view queries: every thing gets a flat emission colour
that encodes its index (16 levels per channel, sRGB-exact in an 8-bit PNG with the Standard
view transform), Cycles renders one sample per pixel with a 0.01-pixel box filter (the pixel
centre), and the decoded image gives each thing's share of the frame.

usage (Python with `bpy`; run from a scratch directory):
    python view_blender.py WORLD.json QUESTIONS.json WIDTH HEIGHT OUT.json

Cameras come from QUESTIONS.json ("cameras": eye, target, lens_mm, sensor_mm); the frame is
WIDTH x HEIGHT with Blender's sensor fit, like the engine's FilmCamera.
"""
import json
import sys

import bpy
from mathutils import Vector


def lin(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def main(world_path, q_path, w, h, out):
    world = json.load(open(world_path))
    qs = json.load(open(q_path))
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    parts = {n["path"]: (n["box_min"], n["box_max"]) for n in world["nodes"] if "box_min" in n}
    names = []
    for n in world["nodes"]:
        if n.get("library") or "position" not in n:
            continue
        key = n.get("part", n["path"])
        if key not in parts:
            continue
        i = len(names) + 1
        names.append(n["path"])
        (x0, y0, z0), (x1, y1, z1) = parts[key]
        s = n.get("scale", 1.0)
        me = bpy.data.meshes.new(n["path"])
        v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
             (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
        f = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
        me.from_pydata([(a * s, b * s, c * s) for a, b, c in v], [], f)
        me.update()
        m = bpy.data.materials.new(f"id{i}")
        m.use_nodes = True
        nt = m.node_tree
        for nd in list(nt.nodes):
            nt.nodes.remove(nd)
        em = nt.nodes.new("ShaderNodeEmission")
        o = nt.nodes.new("ShaderNodeOutputMaterial")
        rgb = (i % 16, (i // 16) % 16, i // 256)
        em.inputs["Color"].default_value = (lin(rgb[0] * 17 / 255), lin(rgb[1] * 17 / 255), lin(rgb[2] * 17 / 255), 1.0)
        em.inputs["Strength"].default_value = 1.0
        nt.links.new(em.outputs[0], o.inputs[0])
        me.materials.append(m)
        ob = bpy.data.objects.new(n["path"], me)
        ob.location = n["position"]
        scene.collection.objects.link(ob)
    wd = bpy.data.worlds.new("black")
    wd.use_nodes = True
    wd.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.0
    scene.world = wd
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 1
    scene.cycles.use_denoising = False
    scene.cycles.pixel_filter_type = "BOX"
    scene.cycles.filter_width = 0.01
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"
    scene.render.resolution_x = w
    scene.render.resolution_y = h
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_depth = "8"
    res = {}
    for cam in qs["cameras"]:
        cd = bpy.data.cameras.new(cam["name"])
        cd.lens = cam["lens_mm"]
        cd.sensor_width = cam.get("sensor_mm", 36.0)
        cd.sensor_height = cd.sensor_width * 2.0 / 3.0
        cd.clip_start = 0.01
        cd.clip_end = 1000.0
        ob = bpy.data.objects.new(cam["name"], cd)
        scene.collection.objects.link(ob)
        ob.location = cam["eye"]
        d = Vector(cam["target"]) - Vector(cam["eye"])
        ob.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
        scene.camera = ob
        path = f"{cam['name']}_ids.png"
        scene.render.filepath = path
        bpy.ops.render.render(write_still=True)
        img = bpy.data.images.load(bpy.path.abspath("//") + path if False else path)
        px = list(img.pixels)
        counts = {}
        total = w * h
        for k in range(total):
            r, g, b = (round(px[4 * k + j] * 255 / 17) for j in range(3))
            i = r + 16 * g + 256 * b
            key = names[i - 1] if 0 < i <= len(names) else "background"
            counts[key] = counts.get(key, 0) + 1
        res[cam["name"]] = {k: v / total for k, v in counts.items()}
    json.dump(res, open(out, "w"), indent=1)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), sys.argv[5])
