# SPDX-License-Identifier: GPL-3.0-or-later
"""Blender-side oracle for the film (snapshot) tests: what Blender itself evaluates.

    python test_film.py REQUEST.json

Run with a Python that has ``bpy`` (FORMA_BLENDER_PY) or inside Blender after ``--``.
The request names a .blend and a job; results go to ``out_dir``. Jobs:

``poses``     set an armature to given poses (root + per-bone location/quaternion, every
              other bone at identity), evaluate the depsgraph and write, per pose, the
              evaluated world positions and vertex normals of the named meshes and the
              armature-space bone matrices; optionally render a flat Workbench silhouette
              of those meshes through given cameras (raw alpha bytes + PNG).
``frames``    for given frames: evaluated world positions of every renderable mesh object
              (instances included), camera ``world_to_camera_view`` of probe points, and
              light/world values as Blender reports them.
``diff``      compose mask difference images (Blender vs ours) as PNG.

Nothing here is imported by the bridge worker; it only reads Blender state."""

import json
import os
import sys

import numpy as np

import bpy  # noqa: I001
from mathutils import Matrix, Quaternion, Vector


def np44(M):
    return np.array([list(r) for r in M], dtype=np.float64)


def set_camera(sc, cam_ob, c, k):
    """Camera params (metres) -> Blender camera + render settings."""
    M = Matrix([c["matrix_world"][i * 4:(i + 1) * 4] for i in range(4)])
    M[0][3] /= k
    M[1][3] /= k
    M[2][3] /= k
    cam_ob.matrix_world = M
    cd = cam_ob.data
    cd.type = c["type"]
    cd.lens = c["lens_mm"]
    cd.sensor_width, cd.sensor_height = c["sensor_mm"]
    cd.sensor_fit = c["fit"]
    cd.shift_x, cd.shift_y = c["shift"]
    cd.clip_start, cd.clip_end = c["clip_m"][0] / k, c["clip_m"][1] / k
    if c["type"] == "ORTHO":
        cd.ortho_scale = c["ortho_scale_m"] / k
    r = sc.render
    r.resolution_x, r.resolution_y = c["resolution"]
    r.resolution_percentage = 100
    r.pixel_aspect_x, r.pixel_aspect_y = c["pixel_aspect"]
    sc.camera = cam_ob


def workbench_flat(sc, aa):
    sc.render.engine = 'BLENDER_WORKBENCH'
    sh = sc.display.shading
    sh.light = 'FLAT'
    sh.color_type = 'OBJECT'
    sh.show_shadows = False
    sh.show_cavity = False
    sh.show_object_outline = False
    sh.show_specular_highlight = False
    sc.display.render_aa = aa
    sc.render.film_transparent = True
    sc.render.dither_intensity = 0.0
    sc.view_settings.view_transform = 'Standard'
    sc.view_settings.look = 'None'
    sc.render.image_settings.file_format = 'PNG'
    sc.render.image_settings.color_mode = 'RGBA'
    sc.render.image_settings.color_depth = '8'
    sc.render.use_compositing = False
    sc.render.use_sequencer = False


def render_alpha(sc, path):
    """Render to PNG and return the alpha channel as uint8 [H, W] (top row first)."""
    sc.render.filepath = path
    bpy.ops.render.render(write_still=True)
    img = bpy.data.images.load(path, check_existing=False)
    w, h = img.size
    px = np.empty(w * h * 4, np.float32)
    img.pixels.foreach_get(px)
    bpy.data.images.remove(img)
    a = px.reshape(h, w, 4)[::-1, :, 3]
    return np.round(a * 255.0).astype(np.uint8)


def job_poses(req):
    bpy.ops.wm.open_mainfile(filepath=req["blend"])
    sc = bpy.context.scene
    k = req["bu_to_m"]
    unit = req["armature_unit_m"]
    rig = bpy.data.objects[req["armature"]]
    meshes = [bpy.data.objects[n] for n in req["meshes"]]
    if req.get("flatten_bbones"):
        for b in rig.data.bones:
            b.bbone_segments = 1
    if req.get("mute_constraints"):
        for pb in rig.pose.bones:
            for c in pb.constraints:
                c.mute = True
    if rig.animation_data is not None:
        rig.animation_data.action = None
        for tr in rig.animation_data.nla_tracks:
            tr.mute = True
    t0, r0, s0 = rig.matrix_world.decompose()
    order = req["bone_order"]
    out = req["out_dir"]
    os.makedirs(out, exist_ok=True)
    cams = req.get("cameras") or []
    cam_ob = None
    if cams:
        cd = bpy.data.cameras.new("FILM_TEST_CAM")
        cam_ob = bpy.data.objects.new("FILM_TEST_CAM", cd)
        sc.collection.objects.link(cam_ob)
        workbench_flat(sc, req.get("aa", "OFF"))
        keep = {m.name for m in meshes}
        for ob in sc.objects:
            if ob.type in {"MESH", "CURVE", "SURFACE", "META", "FONT"} and ob.name not in keep:
                ob.hide_render = True
        for m in meshes:
            m.color = (1.0, 1.0, 1.0, 1.0)
    index = {"poses": []}
    for i, p in enumerate(req["poses"]):
        if p.get("root") is not None:
            t = Vector(p["root"]["t_m"]) / k
            q = Quaternion(p["root"]["q_wxyz"])
            rig.matrix_world = (Matrix.Translation(t) @ q.to_matrix().to_4x4()
                                @ Matrix.Diagonal((*s0, 1.0)))
        else:
            rig.matrix_world = Matrix.LocRotScale(t0, r0, s0)
        for pb in rig.pose.bones:
            pb.rotation_mode = 'QUATERNION'
            b = p["bones"].get(pb.name)
            pb.rotation_quaternion = Quaternion(b["q_wxyz"]) if b else Quaternion()
            pb.location = Vector(b["loc_m"]) / unit if b else Vector()
            pb.scale = (1.0, 1.0, 1.0)
        dg = bpy.context.evaluated_depsgraph_get()
        dg.update()
        entry = {"meshes": {}, "renders": []}
        for ob in meshes:
            oe = ob.evaluated_get(dg)
            me = oe.to_mesh()
            n = len(me.vertices)
            co = np.empty(n * 3, np.float32)
            me.vertices.foreach_get("co", co)
            nn = np.empty(n * 3, np.float32)
            me.vertex_normals.foreach_get("vector", nn)
            oe.to_mesh_clear()
            M = np44(oe.matrix_world)
            w = (co.reshape(-1, 3).astype(np.float64) @ M[:3, :3].T + M[:3, 3]) * k
            R = M[:3, :3]
            nw = nn.reshape(-1, 3).astype(np.float64) @ np.linalg.inv(R)
            nw /= np.maximum(np.linalg.norm(nw, axis=1, keepdims=True), 1e-30)
            fp = os.path.join(out, f"p{i}_{ob.name}.pos.f64")
            fn = os.path.join(out, f"p{i}_{ob.name}.nrm.f64")
            w.astype("<f8").tofile(fp)
            nw.astype("<f8").tofile(fn)
            entry["meshes"][ob.name] = {"positions": fp, "normals": fn, "n": n}
        B = np.zeros((len(order), 4, 4))
        for bi, name in enumerate(order):
            Mb = np44(rig.pose.bones[name].matrix)
            Mb[:3, 3] *= unit
            B[bi] = Mb
        fb = os.path.join(out, f"p{i}_bones.f64")
        B.astype("<f8").tofile(fb)
        entry["bones"] = fb
        for j, c in enumerate(cams):
            set_camera(sc, cam_ob, c, k)
            png = os.path.join(out, f"p{i}_c{j}.png")
            a = render_alpha(sc, png)
            fa = os.path.join(out, f"p{i}_c{j}.alpha")
            a.tofile(fa)
            entry["renders"].append({"png": png, "alpha": fa, "w": a.shape[1], "h": a.shape[0]})
        index["poses"].append(entry)
    with open(os.path.join(out, "index.json"), "w") as f:
        json.dump(index, f, indent=1)


def renders(ob):
    """Does ``ob`` render? Bottom-up: not hidden, and at least one of its collections is
    linked to the scene with no render-disabled collection on the way up."""
    if ob.hide_render:
        return False
    root = bpy.context.scene.collection
    parents = {}
    stack = [root]
    while stack:
        c = stack.pop()
        for ch in c.children:
            parents.setdefault(ch.name, []).append(c)
            stack.append(ch)

    def up(c):
        if c.hide_render:
            return False
        if c == root:
            return True
        return any(up(p) for p in parents.get(c.name, []))
    return any(up(c) for c in ob.users_collection)


def job_frames(req):
    bpy.ops.wm.open_mainfile(filepath=req["blend"])
    sc = bpy.context.scene
    k = req["bu_to_m"]
    out = req["out_dir"]
    os.makedirs(out, exist_ok=True)
    probe = [Vector(p) / k for p in req.get("probe_points_m", [])]
    from bpy_extras.object_utils import world_to_camera_view
    index = {"frames": []}
    for f in req["frames"]:
        sc.frame_set(f)
        dg = bpy.context.evaluated_depsgraph_get()
        entry = {"frame": f, "objects": {}, "camera": None}
        for inst in dg.object_instances:
            ob = inst.object
            if ob.type != "MESH":
                continue
            if not renders(inst.parent.original if inst.is_instance else ob.original):
                continue
            if inst.is_instance:
                par = inst.parent.original.name if inst.parent else None
                pid = [int(x) for x in inst.persistent_id if x != 0x7fffffff]
                name = f"{par}/{ob.original.name}#{'.'.join(str(x) for x in pid)}"
            else:
                name = ob.original.name
            me = ob.to_mesh()
            n = len(me.vertices)
            co = np.empty(n * 3, np.float32)
            me.vertices.foreach_get("co", co)
            ob.to_mesh_clear()
            M = np44(inst.matrix_world)
            w = (co.reshape(-1, 3).astype(np.float64) @ M[:3, :3].T + M[:3, 3]) * k
            fp = os.path.join(out, f"f{f}_{len(entry['objects'])}.pos.f64")
            w.astype("<f8").tofile(fp)
            entry["objects"][name] = {"positions": fp, "n": n}
        cam = sc.camera
        if cam is not None:
            W = sc.render.resolution_x * sc.render.resolution_percentage / 100.0
            H = sc.render.resolution_y * sc.render.resolution_percentage / 100.0
            px = []
            for p in probe:
                v = world_to_camera_view(sc, cam, p)
                px.append([v.x * W, (1.0 - v.y) * H, v.z * k])
            entry["camera"] = {"object": cam.name, "lens": cam.data.lens, "probe_px": px}
        lights = {}
        for ob in sc.objects:
            if ob.type == "LIGHT":
                L = ob.data
                M = ob.matrix_world
                d = {"type": L.type, "energy": L.energy, "color": list(L.color),
                     "exposure": getattr(L, "exposure", 0.0),
                     "renders": renders(ob),
                     "location_m": [x * k for x in M.translation],
                     "z_axis": list(M.to_3x3().normalized().col[2]),
                     "scale": list(M.to_scale()),
                     "radius_m": getattr(L, "shadow_soft_size", 0.0) * k,
                     "tint": (list(L.temperature_color) if getattr(L, "use_temperature", False)
                              else [1.0, 1.0, 1.0])}
                if L.type == "SUN":
                    d["angle"] = L.angle
                if L.type == "SPOT":
                    d["spot_size"] = L.spot_size
                    d["spot_blend"] = L.spot_blend
                if L.type == "AREA":
                    d["shape"] = L.shape
                    d["size_m"] = [L.size * k, L.size_y * k]
                    d["normalize"] = getattr(L, "normalize", True)
                lights[ob.name] = d
        entry["lights"] = lights
        wd = sc.world
        if wd is not None and wd.node_tree is not None:
            bg = next((n for n in wd.node_tree.nodes if n.type == "BACKGROUND"), None)
            if bg is not None:
                c = bg.inputs["Color"].default_value
                st = bg.inputs["Strength"].default_value
                entry["world_radiance"] = [c[0] * st, c[1] * st, c[2] * st]
        index["frames"].append(entry)
    with open(os.path.join(out, "index.json"), "w") as f:
        json.dump(index, f, indent=1)


def job_diff(req):
    """Mask difference images: white both, red Blender only, cyan ours only."""
    for d in req["pairs"]:
        w, h = d["w"], d["h"]
        a = np.fromfile(d["blender"], np.uint8).reshape(h, w) >= 128
        b = np.fromfile(d["ours"], np.uint8).reshape(h, w) > 0
        rgb = np.zeros((h, w, 4), np.float32)
        rgb[..., 3] = 1.0
        rgb[a & b] = (0.85, 0.85, 0.85, 1.0)
        rgb[a & ~b] = (1.0, 0.1, 0.1, 1.0)
        rgb[~a & b] = (0.1, 0.9, 1.0, 1.0)
        img = bpy.data.images.new("diff", w, h, alpha=True)
        img.pixels.foreach_set(rgb[::-1].ravel())
        img.filepath_raw = d["png"]
        img.file_format = 'PNG'
        img.save()
        bpy.data.images.remove(img)


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    with open(argv[0]) as f:
        req = json.load(f)
    {"poses": job_poses, "frames": job_frames, "diff": job_diff}[req["job"]](req)


if __name__ == "__main__":
    main()
