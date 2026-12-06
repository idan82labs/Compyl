# SPDX-License-Identifier: GPL-3.0-or-later
"""Fixed commands that turn a kernel-built model into a product shot.

``model.build {parts: [...], save?: str}``
    Starts from an empty scene (metres, Z up), creates one mesh object per part from a
    binary file written by ``forma-world`` (little-endian: u32 vertex count, u32 triangle
    count, f32 xyz per vertex in metres, u32 × 3 per triangle), shades it smooth with sharp
    edges above ``smooth_deg``, gives it its finish (``finishes.build``) or a flat colour,
    and builds the fixed product studio: the cyclorama, key/fill/rim/top area lights,
    world colour, 85 mm camera, Cycles with AgX — the same rig and numbers as
    ``bench/world/modeling/studio_shot.py``. Saves the scene to ``save`` (job directory).

``model.render {view, out, spp?, res?}``
    Points the studio camera at the model from a named view (hero, front, right, back,
    left, top, low; depth of field on hero only, as the studio script does) and renders a
    still PNG to ``out`` (job directory).

Arguments are numbers, names and job-directory paths; nothing is evaluated as code.
"""

import math
import os
import struct
import time

import bpy
from mathutils import Vector

from . import finishes
from .core import CTX, BridgeError, check_args

VIEWS = {"hero": (-35, 16), "front": (0, 4), "right": (90, 4), "back": (180, 4), "left": (-90, 4),
         "top": (-35, 62), "low": (-25, -4)}
_STATE = {}


def _read_mesh(path):
    with open(path, "rb") as fh:
        data = fh.read()
    if len(data) < 8:
        raise BridgeError("BAD_MESH", f"{os.path.basename(path)}: too short")
    nv, nt = struct.unpack_from("<II", data, 0)
    need = 8 + nv * 12 + nt * 12
    if len(data) != need or nv > 5_000_000 or nt > 10_000_000:
        raise BridgeError("BAD_MESH", f"{os.path.basename(path)}: size does not match its counts")
    vs = struct.unpack_from(f"<{nv * 3}f", data, 8)
    ts = struct.unpack_from(f"<{nt * 3}I", data, 8 + nv * 12)
    if nt and max(ts) >= nv:
        raise BridgeError("BAD_MESH", f"{os.path.basename(path)}: triangle index out of range")
    verts = [vs[i:i + 3] for i in range(0, len(vs), 3)]
    tris = [ts[i:i + 3] for i in range(0, len(ts), 3)]
    return verts, tris


def _bounds(objs):
    lo = Vector((1e9,) * 3)
    hi = Vector((-1e9,) * 3)
    for o in objs:
        for v in o.data.vertices:
            w = o.matrix_world @ v.co
            lo = Vector(map(min, lo, w))
            hi = Vector(map(max, hi, w))
    return lo, hi


def _studio(scene, lo, hi):
    c = (lo + hi) / 2
    R = max((hi - lo).length / 2, 1e-4)
    prof = [(-10 * R, 0.0)]
    y0, r = 3.0 * R, 3.0 * R
    for i in range(0, 17):
        t = math.pi / 2 * i / 16
        prof.append((y0 + r * math.sin(t), r - r * math.cos(t)))
    prof.append((y0 + r, 14 * R))
    vs, fs = [], []
    for (y, z) in prof:
        vs += [(-16 * R, y, z), (16 * R, y, z)]
    for i in range(len(prof) - 1):
        fs.append((2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2))
    me = bpy.data.meshes.new("studio_backdrop")
    me.from_pydata(vs, [], fs)
    for f in me.polygons:
        f.use_smooth = True
    ob = bpy.data.objects.new("studio_backdrop", me)
    scene.collection.objects.link(ob)
    ob.location = (c.x, c.y, lo.z)
    mat = bpy.data.materials.new("studio_backdrop")
    mat.use_nodes = True
    b = mat.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (0.62, 0.61, 0.60, 1)
    b.inputs["Roughness"].default_value = 0.55
    me.materials.append(mat)

    def area(name, pos, size_m, watts_per_m2, color=(1, 1, 1)):
        L = bpy.data.lights.new(name, "AREA")
        L.shape = "RECTANGLE"
        L.size = size_m[0]
        L.size_y = size_m[1]
        d = (Vector(pos) - c).length
        L.energy = watts_per_m2 * d * d
        L.color = color
        o = bpy.data.objects.new(name, L)
        scene.collection.objects.link(o)
        o.location = pos
        o.rotation_euler = (c - Vector(pos)).to_track_quat("-Z", "Y").to_euler()

    area("key", c + Vector((-4.5 * R, -4.0 * R, 5.0 * R)), (5 * R, 5 * R), 9.0, (1.0, 0.97, 0.93))
    area("fill", c + Vector((5.5 * R, -3.0 * R, 1.5 * R)), (6 * R, 6 * R), 2.0, (0.93, 0.96, 1.0))
    area("rim", c + Vector((2.5 * R, 4.5 * R, 4.5 * R)), (3 * R, 3 * R), 6.0)
    area("top", c + Vector((0.0, 0.0, 7.0 * R)), (8 * R, 8 * R), 1.0)
    w = bpy.data.worlds.new("studio")
    w.use_nodes = True
    bg = w.node_tree.nodes["Background"]
    bg.inputs[0].default_value = (0.75, 0.78, 0.82, 1)
    bg.inputs[1].default_value = 0.25
    scene.world = w
    cam_d = bpy.data.cameras.new("studio_cam")
    cam_d.lens = 85
    cam_d.sensor_width = 36
    cam = bpy.data.objects.new("studio_cam", cam_d)
    scene.collection.objects.link(cam)
    scene.camera = cam
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.02
    scene.cycles.use_denoising = True
    scene.render.image_settings.file_format = "PNG"
    scene.render.film_transparent = False
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "None"
    scene["forma_model_bounds"] = [*lo, *hi]


def cmd_build(args):
    check_args(args, required={"parts": "list"}, optional={"save": "str"})
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0
    objs = []
    for p in args["parts"]:
        if not isinstance(p, dict):
            raise BridgeError("BAD_ARGS", "each part must be an object")
        check_args(p, required={"name": "str", "mesh": "str", "smooth_deg": "num"},
                   optional={"finish": "dict", "knobs": "dict", "seed": "int", "color": "list"})
        path = CTX.jail.read_path(p["mesh"], "mesh")
        verts, tris = _read_mesh(path)
        me = bpy.data.meshes.new(p["name"])
        me.from_pydata(verts, [], tris)
        me.validate(clean_customdata=False)
        for f in me.polygons:
            f.use_smooth = True
        me.set_sharp_from_angle(angle=math.radians(float(p["smooth_deg"])))
        ob = bpy.data.objects.new(p["name"], me)
        scene.collection.objects.link(ob)
        color = p.get("color")
        if color is not None and (len(color) != 3 or not all(isinstance(x, (int, float)) for x in color)):
            raise BridgeError("BAD_ARGS", "color must be [r, g, b]")
        if p.get("finish") is not None:
            f = p["finish"]
            finishes.check_finish(f)
            knobs = p.get("knobs") or {}
            for k, v in knobs.items():
                if not isinstance(v, (int, float)) or not 0.0 <= float(v) <= 1.0:
                    raise BridgeError("BAD_ARGS", f"knob {k} must be a number in 0..1")
            extent = (tuple(min(v[i] for v in verts) for i in range(3)), tuple(max(v[i] for v in verts) for i in range(3)))
            mat = finishes.build(f"{p['name']}:{f['name']}", f, knobs, int(p.get("seed", 1)), color, extent)
        else:
            mat = bpy.data.materials.new(p["name"] + ":flat")
            mat.use_nodes = True
            mat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (*(color or (0.6, 0.6, 0.62)), 1)
        me.materials.append(mat)
        objs.append(ob)
    if not objs:
        raise BridgeError("BAD_ARGS", "no parts")
    lo, hi = _bounds(objs)
    _studio(scene, lo, hi)
    out = {"objects": len(objs), "bounds_m": [list(lo), list(hi)]}
    if args.get("save"):
        path = CTX.jail.write_path(args["save"], "save")
        bpy.ops.wm.save_as_mainfile(filepath=path, check_existing=False)
        out["saved"] = args["save"]
    return out


def cmd_render(args):
    check_args(args, required={"view": tuple(VIEWS), "out": "str"}, optional={"spp": "int", "res": "list"})
    scene = bpy.context.scene
    if scene.camera is None or "forma_model_bounds" not in scene:
        raise BridgeError("NO_MODEL", "run model.build first")
    b = list(scene["forma_model_bounds"])
    lo, hi = Vector(b[:3]), Vector(b[3:])
    c = (lo + hi) / 2
    R = max((hi - lo).length / 2, 1e-4)
    W, H = args.get("res", [1280, 720])
    if not (16 <= int(W) <= 1280 and 16 <= int(H) <= 720):
        raise BridgeError("BAD_ARGS", "res must be within 16..1280 x 16..720")
    spp = int(args.get("spp", 192))
    if not 1 <= spp <= 4096:
        raise BridgeError("BAD_ARGS", "spp must be 1..4096")
    scene.cycles.samples = spp
    scene.render.resolution_x = int(W)
    scene.render.resolution_y = int(H)
    scene.render.resolution_percentage = 100
    cam = scene.camera
    cam_d = cam.data
    az, el = VIEWS[args["view"]]
    az, el = math.radians(az), math.radians(el)
    back = bpy.data.objects.get("studio_backdrop")
    if back is not None:
        back.rotation_euler = (0.0, 0.0, az if abs(az) > math.pi / 4 else 0.0)
    fov = 2 * math.atan(min(36, 36 * int(H) / int(W)) / 2 / cam_d.lens)
    d = R / math.sin(fov / 2) * 1.12
    dirv = Vector((math.sin(az) * math.cos(el), -math.cos(az) * math.cos(el), math.sin(el)))
    cam.location = c + dirv * d
    cam.rotation_euler = (-dirv).to_track_quat("-Z", "Y").to_euler()
    cam_d.dof.use_dof = args["view"] == "hero"
    cam_d.dof.focus_distance = d - 0.35 * R
    cam_d.dof.aperture_fstop = 11
    cam_d.clip_start = d * 0.01
    cam_d.clip_end = d * 100
    out = CTX.jail.write_path(args["out"], "out")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    scene.render.filepath = out
    t = time.time()
    bpy.ops.render.render(write_still=True)
    return {"out": args["out"], "seconds": round(time.time() - t, 2), "spp": spp, "res": [int(W), int(H)]}


COMMANDS = {"model.build": cmd_build, "model.render": cmd_render}
