# SPDX-License-Identifier: GPL-3.0-or-later
"""Materials track: classify materials and bake procedural Principled inputs to textures.

Fixed commands (no code is ever taken from a request):

``materials.classify``  {"materials"?: [names]}
    Per material: ``class`` (pass_through / bakeable / not_bakeable), machine codes, the
    OpenPBR inputs a bake would produce, and the mesh objects that use it.

``materials.bake``  {"materials"?: [names], "resolution"?: int, "max_resolution"?: int,
                     "samples"?: int, "margin"?: int, "unwrap"?: "smart_project"|"none",
                     "force"?: bool}
    For every *bakeable* material (all used ones by default) bakes each input the pull
    cannot import exactly (``bake_inputs``: procedural colour/float chains, bump/normal
    chains) to a float texture in Cycles: a temporary copy of the material routes the
    input through an Emission shader (``EMIT`` bake; float inputs pass a Math node so the
    colour→float conversion is Blender's own), the normal through a tangent-space
    ``NORMAL`` bake. The texture is laid out in the render UV map of the first object
    (by name) using the material; a mesh without UVs gets one from Smart UV Project
    (``unwrap``; recorded as a revertable push). Resolution: given, or chosen from the
    texel density on screen — ``next_pow2(screen_px / sqrt(uv_fill))`` clamped to
    ``[64, max_resolution]`` — and reported with its inputs.

    Results are cached in ``<job>/bake/<key>/`` with ``key`` = sha256 of the node graph
    (images by content), the evaluated mesh, resolution, samples and margin;
    ``<job>/bake/index.json`` maps materials to their textures and is what the next
    ``scene.pull`` reads (the pull re-checks graph and mesh digests: ``BAKE_STALE``
    otherwise). Materials that cannot be baked are listed with their codes and a
    ``NOT_BAKEABLE`` warning each.

Texture files use the pull's image format (``surface.ImageTable``): raw little-endian
``f32`` texels, row 0 at the bottom, interleaved channels.
"""

import hashlib
import json
import math
import os

import numpy as np

import bpy

from . import revert, surface
from .core import CTX, BridgeError, check_args

BAKE_VERSION = 1
SOCKETS = {key: (sock, kind) for sock, key, kind in surface.PRINCIPLED}
UV_NAME = "forma_bake_uv"


def _uv_layer_undo(o):
    me = bpy.data.meshes.get(o["mesh"])
    lay = me.uv_layers.get(o["layer"]) if me else None
    if lay is not None:
        me.uv_layers.remove(lay)
        me.update()
        return True
    return False


revert.EXTRA_UNDO["uv_layer_created"] = _uv_layer_undo


def _users(sc):
    """material name -> mesh objects (by name) of the scene that render it."""
    out = {}
    for ob in sorted(sc.objects, key=lambda o: o.name):
        if ob.type != "MESH" or ob.hide_render:
            continue
        for slot in ob.material_slots:
            if slot.material is not None:
                out.setdefault(slot.material.name, [])
                if ob not in out[slot.material.name]:
                    out[slot.material.name].append(ob)
    return out


def _classify(mat):
    g = surface.material_graph(mat, surface.ScanImages())
    return {"class": g["class"], "codes": g["codes"], "bake_inputs": g["bake_inputs"]}


def cmd_classify(args):
    check_args(args, optional={"materials": "strlist"})
    sc = bpy.context.scene
    users = _users(sc)
    names = args.get("materials") or sorted(users)
    out = {}
    for n in names:
        m = bpy.data.materials.get(n)
        if m is None:
            raise BridgeError("NOT_FOUND", f"no material {n!r}")
        c = _classify(m)
        c["objects"] = [o.name for o in users.get(n, [])]
        out[n] = c
    return {"materials": out}


# --------------------------------------------------------------------------------------
# Resolution from texel density on screen
# --------------------------------------------------------------------------------------


def _uv_fill(me):
    """Total area of the render UV map's triangles (fraction of the unit square)."""
    ri = surface._render_uv_index(me)
    if ri < 0 or not len(me.loop_triangles):
        return 0.0
    uv = np.empty(len(me.loops) * 2, np.float32)
    me.uv_layers[ri].uv.foreach_get("vector", uv)
    uv = uv.reshape(-1, 2)
    tri = np.empty(len(me.loop_triangles) * 3, np.int32)
    me.loop_triangles.foreach_get("loops", tri)
    a, b, c = uv[tri[0::3]], uv[tri[1::3]], uv[tri[2::3]]
    cr = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
    return float(min(1.0, 0.5 * np.abs(cr).sum()))


def _screen_px(ob, sc):
    """Largest extent of the object's bounding box on the render, in pixels."""
    from bpy_extras.object_utils import world_to_camera_view
    cam = sc.camera
    if cam is None:
        return None
    pct = sc.render.resolution_percentage / 100.0
    rx, ry = sc.render.resolution_x * pct, sc.render.resolution_y * pct
    mw = ob.matrix_world
    pts = [world_to_camera_view(sc, cam, mw @ _vec(c)) for c in ob.bound_box]
    front = [p for p in pts if p.z > 0]
    if not front:
        return 0.0
    xs = [min(max(p.x, 0.0), 1.0) for p in front]
    ys = [min(max(p.y, 0.0), 1.0) for p in front]
    return max((max(xs) - min(xs)) * rx, (max(ys) - min(ys)) * ry)


def _vec(c):
    from mathutils import Vector
    return Vector(tuple(c))


def _choose_resolution(ob, sc, max_res):
    dg = bpy.context.evaluated_depsgraph_get()
    ev = ob.evaluated_get(dg)
    me = ev.to_mesh()
    try:
        me.calc_loop_triangles()
        fill = _uv_fill(me)
    finally:
        ev.to_mesh_clear()
    px = _screen_px(ob, sc)
    why = {"screen_px": None if px is None else round(px, 1), "uv_fill": round(fill, 4)}
    if px is None:
        res = min(1024, max_res)
        why["rule"] = "no scene camera: 1024"
    else:
        need = px / math.sqrt(max(fill, 1e-3))
        res = 64
        while res < need and res < max_res:
            res *= 2
        res = min(res, max_res)
        why["rule"] = "next_pow2(screen_px / sqrt(uv_fill)) in [64, max_resolution]"
    why["texels_per_pixel"] = (round(res * math.sqrt(max(fill, 1e-6)) / px, 3)
                               if px else None)
    return res, why


# --------------------------------------------------------------------------------------
# UV fallback
# --------------------------------------------------------------------------------------


def _select_only(ob):
    vl = bpy.context.view_layer
    for o in vl.objects:
        if o.select_get():
            o.select_set(False)
    ob.select_set(True)
    vl.objects.active = ob


def _ensure_uv(ob, unwrap, rec):
    me = ob.data
    if len(me.uv_layers):
        return False
    if unwrap != "smart_project":
        raise BridgeError("NO_UV", f"object {ob.name!r} has no UV map and unwrap is 'none'")
    if me.users > 1:
        CTX.warn("UV_GENERATED_SHARED_MESH", f"mesh {me.name!r} is shared by {me.users} users")
    lay = me.uv_layers.new(name=UV_NAME)
    me.uv_layers.active = lay
    lay.active_render = True
    rec.op("uv_layer_created", mesh=me.name, layer=lay.name)
    _select_only(ob)
    bpy.ops.object.mode_set(mode="EDIT")
    try:
        bpy.ops.mesh.select_all(action="SELECT")
        bpy.ops.uv.smart_project(angle_limit=math.radians(66.0), island_margin=0.02,
                                 area_weight=0.0, scale_to_bounds=False)
    finally:
        bpy.ops.object.mode_set(mode="OBJECT")
    return True


# --------------------------------------------------------------------------------------
# Baking
# --------------------------------------------------------------------------------------


def _principled(tree):
    return surface._output_surface(tree, "OUTPUT_MATERIAL")


def _active_output(tree):
    outs = [n for n in tree.nodes if n.type == "OUTPUT_MATERIAL"]
    act = [n for n in outs if getattr(n, "is_active_output", False)] or outs
    return sorted(act, key=lambda n: n.name)[0]


def _isolated_copy(ob, mat):
    """A temporary copy of ``ob`` keeping only the faces that use ``mat`` (bakes write
    every face of the object into the image)."""
    import bmesh
    tmp = ob.copy()
    tmp.data = ob.data.copy()
    bpy.context.scene.collection.objects.link(tmp)
    keep = {i for i, s in enumerate(ob.material_slots) if s.material == mat}
    bm = bmesh.new()
    bm.from_mesh(tmp.data)
    bmesh.ops.delete(bm, geom=[f for f in bm.faces if f.material_index not in keep],
                     context="FACES")
    bm.to_mesh(tmp.data)
    bm.free()
    return tmp


def _bake_one(ob, mat, key, res, samples, margin, uv_name):
    """Bake input ``key`` of ``mat`` on ``ob``: (h, w, c) float32 array, row 0 at bottom."""
    sock_name, kind = SOCKETS.get(key, ("Normal", "normal"))
    img = bpy.data.images.new("forma_bake_tmp", res, res, alpha=False, float_buffer=True)
    img.colorspace_settings.name = "Non-Color"
    mc = mat.copy()
    tmp = None
    saved = []
    try:
        nt = mc.node_tree
        p = _principled(nt)
        tn = nt.nodes.new("ShaderNodeTexImage")
        tn.image = img
        for n in nt.nodes:
            n.select = False
        tn.select = True
        nt.nodes.active = tn
        if kind == "normal":
            bake_type = "NORMAL"
        else:
            lk = p.inputs[sock_name].links[0]
            src = lk.from_socket
            if kind == "float":
                m = nt.nodes.new("ShaderNodeMath")
                m.operation = "ADD"
                m.inputs[1].default_value = 0.0
                nt.links.new(src, m.inputs[0])
                src = m.outputs[0]
            em = nt.nodes.new("ShaderNodeEmission")
            em.inputs["Strength"].default_value = 1.0
            nt.links.new(src, em.inputs["Color"])
            nt.links.new(em.outputs[0], _active_output(nt).inputs["Surface"])
            bake_type = "EMIT"
        target = ob
        if len({s.material for s in ob.material_slots}) > 1:
            target = tmp = _isolated_copy(ob, mat)
        for s in target.material_slots:
            if s.material == mat:
                saved.append(s)
                s.material = mc
        _select_only(target)
        bpy.ops.object.bake(type=bake_type, margin=margin, margin_type="EXTEND",
                            use_clear=True, uv_layer=uv_name, target="IMAGE_TEXTURES",
                            normal_space="TANGENT", use_selected_to_active=False)
        px = np.empty(res * res * 4, np.float32)
        img.pixels.foreach_get(px)
        px = px.reshape(res, res, 4)
        return px[..., :1] if kind == "float" else px[..., :3]
    finally:
        for s in saved:
            s.material = mat
        if tmp is not None:
            me = tmp.data
            bpy.data.objects.remove(tmp, do_unlink=True)
            bpy.data.meshes.remove(me)
        bpy.data.materials.remove(mc)
        bpy.data.images.remove(img)


def _write_texture(arr, folder, key, mat_name, cs):
    h, w, c = arr.shape
    raw = np.ascontiguousarray(arr, dtype="<f4").tobytes()
    head = json.dumps([w, h, c, cs, "f32", "NONE"], separators=(",", ":"))
    sha = hashlib.sha256(head.encode() + raw).hexdigest()
    path = os.path.join(folder, key + ".bin")
    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
        f.write(raw)
    os.replace(tmp, path)
    return {"id": f"bake:{mat_name}:{key}", "width": w, "height": h, "channels": c,
            "color_space": cs, "dtype": "f32", "sha256": sha, "bytes": len(raw),
            "file": CTX.jail.rel(path)}


def _cycles_settings(sc, samples):
    cy = sc.cycles
    old = {"engine": sc.render.engine, "samples": cy.samples, "device": cy.device,
           "use_denoising": cy.use_denoising}
    sc.render.engine = "CYCLES"
    cy.samples = samples
    cy.device = "CPU"
    cy.use_denoising = False
    return old


def _restore_cycles(sc, old):
    sc.render.engine = old["engine"]
    sc.cycles.samples = old["samples"]
    sc.cycles.device = old["device"]
    sc.cycles.use_denoising = old["use_denoising"]


PROP = "forma_bake"


def _new_record(names):
    push_id = "bake_" + hashlib.sha256(
        (bpy.data.filepath + "|" + "|".join(names)).encode()).hexdigest()[:12]
    return push_id, revert.Record(push_id, "materials.bake", {"materials": names})


def _stored_entry(mat):
    """The bake recorded in the material (custom property ``forma_bake``) when its packed
    images are all present, else None."""
    raw = mat.get(PROP)
    if not raw:
        return None
    try:
        e = json.loads(str(raw))
    except ValueError:
        return None
    if not all(bpy.data.images.get(t.get("image", "")) is not None
               for t in e.get("inputs", {}).values()):
        return None
    return e


def _store_in_file(mat, entry, root, rec):
    """Make the bake part of the .blend: one packed float image per input (named
    ``forma_bake:<key>:<input>``) and the entry as the material's ``forma_bake`` property,
    so any later pull of this file (or a saved copy) imports it. Both are revert ops."""
    for k, t in entry["inputs"].items():
        name = f"forma_bake:{entry['key']}:{k}"
        img = bpy.data.images.get(name)
        if img is None:
            with open(os.path.join(root, t["file"]), "rb") as f:
                arr = np.frombuffer(f.read(), "<f4").reshape(t["height"], t["width"],
                                                              t["channels"])
            rgba = np.ones((t["height"], t["width"], 4), np.float32)
            rgba[..., :3] = arr if t["channels"] == 3 else arr[..., :1]
            img = bpy.data.images.new(name, t["width"], t["height"], alpha=False,
                                      float_buffer=True)
            img.colorspace_settings.name = ("Linear Rec.709" if t["color_space"] == "linear"
                                            else "Non-Color")
            img.pixels.foreach_set(rgba.ravel())
            img.pack()
            # Referenced only by the property: keep it through save (orphans are dropped).
            img.use_fake_user = True
            rec.created("images", img.name)
        t["image"] = img.name
    old = mat.get(PROP)
    rec.op("idprop", coll="materials", name=mat.name, key=PROP, existed=old is not None,
           old=str(old) if old is not None else None)
    mat[PROP] = json.dumps(entry, sort_keys=True)


def _load_index(path):
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            idx = json.load(f)
        if isinstance(idx, dict) and idx.get("version") == BAKE_VERSION:
            return idx
    return {"version": BAKE_VERSION, "materials": {}}


def cmd_bake(args):
    check_args(args, optional={"materials": "strlist", "resolution": "int",
                               "max_resolution": "int", "samples": "int", "margin": "int",
                               "unwrap": ("smart_project", "none"), "force": "bool"})
    sc = bpy.context.scene
    max_res = int(args.get("max_resolution", 2048))
    samples = int(args.get("samples", 16))
    margin = int(args.get("margin", 8))
    unwrap = args.get("unwrap", "smart_project")
    force = bool(args.get("force", False))
    fixed = args.get("resolution")
    for k, v, lo, hi in (("max_resolution", max_res, 16, 8192), ("samples", samples, 1, 4096),
                         ("margin", margin, 0, 64),
                         ("resolution", fixed if fixed is not None else 64, 16, 8192)):
        if not lo <= v <= hi:
            raise BridgeError("BAD_ARGS", f"argument '{k}' must be in [{lo}, {hi}]")
    users = _users(sc)
    names = args.get("materials") or sorted(users)
    root = CTX.jail.root
    bake_dir = CTX.jail.write_path("bake")
    os.makedirs(bake_dir, exist_ok=True)
    index_path = os.path.join(bake_dir, "index.json")
    index = _load_index(index_path)
    push_id = None
    rec = None
    report = {"baked": [], "cached": [], "not_bakeable": [], "pass_through": [],
              "unused": []}
    old = _cycles_settings(sc, samples)
    try:
        for n in names:
            mat = bpy.data.materials.get(n)
            if mat is None:
                raise BridgeError("NOT_FOUND", f"no material {n!r}")
            c = _classify(mat)
            if c["class"] == "pass_through":
                report["pass_through"].append(n)
                continue
            if c["class"] == "not_bakeable":
                report["not_bakeable"].append({"material": n, "codes": c["codes"]})
                CTX.warn("NOT_BAKEABLE", material=n, codes=c["codes"])
                continue
            obs = users.get(n, [])
            if not obs:
                report["unused"].append(n)
                continue
            ob = obs[0]
            codes = []
            if len({o.data.name for o in obs}) > 1:
                codes.append(f"BAKE_SHARED:{len(obs)}")
            if rec is None:
                push_id, rec = _new_record(names)
            uv_generated = _ensure_uv(ob, unwrap, rec)
            if uv_generated:
                codes.append("UV_GENERATED:SMART_PROJECT")
                CTX.warn("UV_GENERATED", object=ob.name, layer=UV_NAME)
            if fixed is not None:
                res, why = int(fixed), {"rule": "given"}
            else:
                res, why = _choose_resolution(ob, sc, max_res)
            graph = surface.graph_digest(mat.node_tree)
            mesh = surface.mesh_digest(ob)
            key = hashlib.sha256(json.dumps(
                [BAKE_VERSION, graph, mesh, res, samples, margin, sorted(c["bake_inputs"])])
                .encode()).hexdigest()[:24]
            folder = os.path.join(bake_dir, key)
            meta_path = os.path.join(folder, "meta.json")
            me = ob.data
            ri = surface._render_uv_index(me)
            uv_name = me.uv_layers[ri].name
            entry = None
            stored = _stored_entry(mat)
            in_file = (not force and stored is not None and stored.get("key") == key)
            if in_file:
                entry = stored
            elif not force and os.path.exists(meta_path):
                with open(meta_path, encoding="utf-8") as f:
                    entry = json.load(f)
                if not all(os.path.exists(os.path.join(root, t["file"]))
                           for t in entry["inputs"].values()):
                    entry = None
            hit = entry is not None
            if entry is None:
                os.makedirs(folder, exist_ok=True)
                inputs = {}
                for k in c["bake_inputs"]:
                    arr = _bake_one(ob, mat, k, res, samples, margin, uv_name)
                    cs = "linear" if SOCKETS.get(k, ("", "normal"))[1] == "rgb" else "non_color"
                    inputs[k] = _write_texture(arr, folder, k, n, cs)
                entry = {"key": key, "graph": graph, "mesh": mesh, "object": ob.name,
                         "resolution": res, "resolution_reason": why, "samples": samples,
                         "margin": margin, "uv_map": "", "uv_name": uv_name,
                         "inputs": inputs, "codes": codes}
                with open(meta_path + ".tmp", "w", encoding="utf-8") as f:
                    json.dump(entry, f, indent=1, sort_keys=True)
                os.replace(meta_path + ".tmp", meta_path)
            if not in_file:
                if rec is None:
                    push_id, rec = _new_record(names)
                _store_in_file(mat, entry, root, rec)
            index["materials"][n] = entry
            row = {"material": n, "object": ob.name, "key": key, "resolution": res,
                   "resolution_reason": entry.get("resolution_reason", why),
                   "inputs": sorted(entry["inputs"]), "uv_generated": uv_generated,
                   "codes": entry["codes"]}
            report["cached" if hit else "baked"].append(row)
            for t in entry["inputs"].values():
                p = os.path.join(root, t["file"])
                if os.path.exists(p):
                    CTX.artifact(p, "bake_texture")
    finally:
        _restore_cycles(sc, old)
    if rec is not None and rec.ops:
        rec.commit()
    else:
        push_id = None
    with open(index_path + ".tmp", "w", encoding="utf-8") as f:
        json.dump(index, f, indent=1, sort_keys=True)
    os.replace(index_path + ".tmp", index_path)
    report["index"] = CTX.jail.rel(index_path)
    report["push_id"] = push_id
    report["samples"] = samples
    return report


COMMANDS = {"materials.classify": cmd_classify, "materials.bake": cmd_bake}
