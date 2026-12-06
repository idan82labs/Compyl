# SPDX-License-Identifier: GPL-3.0-or-later
"""assembly.push: a solved, baked assembly (schema ``forma.asmbake/1``) as Blender objects.

* one mesh datablock per unique part mesh, shared by every object of that part;
* one object per moving body (its own action: location / quaternion / scale keyed at
  every frame with ``foreach_set``, LINEAR), static bodies merged per material upstream;
* deforming springs are carried as a per-frame scale along their own axis (one key per
  frame on ``scale[2]``): exact for a close-wound helix compressed axially at this level of
  detail, and orders of magnitude lighter than per-frame meshes or shape keys;
* materials: Principled BSDF from the package (a named finish is recorded on the material
  for the finish library to replace);
* no constraints, no drivers, no modifiers: the motion was solved before it got here.

Everything created is recorded for ``undo.revert``. Optional outputs inside the job
directory: ``blend`` (a copy of the current file) and ``glb`` (glTF binary with node
animation, scene range, one animation for all nodes). ``empty_scene`` starts from an empty
scene and is refused when a file was opened (it would discard it)."""

import hashlib
import json
import math
import os
import time

import numpy as np

import bpy

from . import compat, revert
from .core import CTX, BridgeError, check_args
from .pull import unit_frame

SCHEMA = "forma.asmbake/1"
MAX_BYTES = 2 * 1024 ** 3
_DTYPES = {"<f4", "<f8", "<i4"}


def _bad(msg, **kw):
    return BridgeError("ASM_PACKAGE_INVALID", msg, **kw)


def _load(path):
    mpath = os.path.join(path, "asm.json") if os.path.isdir(path) else path
    if not os.path.isfile(mpath):
        raise BridgeError("NOT_FOUND", "asm.json not found", path=CTX.jail.rel(mpath))
    pdir = os.path.dirname(mpath)
    raw = open(mpath, "rb").read()
    try:
        m = json.loads(raw)
    except ValueError as e:
        raise _bad(f"asm.json is not valid JSON: {e}")
    if not isinstance(m, dict) or m.get("schema") != SCHEMA:
        raise _bad(f"schema must be {SCHEMA!r}")
    bufs = {}
    for b in m.get("buffers") or []:
        name = b.get("name")
        if not isinstance(name, str) or not name or os.path.basename(name) != name \
                or name in (".", ".."):
            raise _bad("buffer names must be plain file names", name=name)
        real = os.path.realpath(os.path.join(pdir, name))
        if os.path.dirname(real) != os.path.realpath(pdir):
            raise _bad("buffer escapes the package directory", name=name)
        CTX.jail.read_path(real, "buffer")
        size = os.path.getsize(real)
        if size != b.get("bytes") or size > MAX_BYTES:
            raise _bad("buffer size mismatch", name=name)
        data = open(real, "rb").read()
        if hashlib.sha256(data).hexdigest() != b.get("sha256"):
            raise _bad("buffer sha256 mismatch", name=name)
        bufs[name] = data

    def arr(ref, what, tail=None):
        if not isinstance(ref, dict):
            raise _bad(f"{what} must be an array reference")
        data = bufs.get(ref.get("buf"))
        if data is None:
            raise _bad(f"{what} names an unknown buffer")
        dt, shape, off = ref.get("dtype"), ref.get("shape"), ref.get("offset", 0)
        if dt not in _DTYPES:
            raise _bad(f"{what}: bad dtype")
        if not isinstance(shape, list) or not shape or \
                not all(isinstance(x, int) and not isinstance(x, bool) and x >= 0 for x in shape):
            raise _bad(f"{what}: bad shape")
        n = int(np.prod(shape))
        nbytes = n * np.dtype(dt).itemsize
        if not isinstance(off, int) or off < 0 or off + nbytes > len(data):
            raise _bad(f"{what}: reference out of bounds")
        a = np.frombuffer(data, dtype=np.dtype(dt), count=n, offset=off).reshape(shape)
        if a.dtype.kind == "f" and not np.all(np.isfinite(a)):
            raise _bad(f"{what}: non-finite values")
        if tail is not None and tuple(shape[1:]) != tuple(tail):
            raise _bad(f"{what}: expected trailing shape {tail}", shape=shape)
        return a

    meshes = []
    for i, e in enumerate(m.get("meshes") or []):
        pos = arr(e.get("positions"), f"meshes[{i}].positions", (3,))
        tri = arr(e.get("triangles"), f"meshes[{i}].triangles", (3,))
        if tri.size and (tri.min() < 0 or tri.max() >= len(pos)):
            raise _bad(f"meshes[{i}]: triangle index out of range")
        meshes.append((str(e.get("name") or f"mesh{i}"), pos, tri))
    mats = []
    for i, e in enumerate(m.get("materials") or []):
        col = e.get("color")
        if not (isinstance(col, list) and len(col) == 3 and
                all(isinstance(x, (int, float)) and math.isfinite(x) for x in col)):
            raise _bad(f"materials[{i}].color must be 3 numbers")
        mats.append(e)
    tr = m.get("tracks") or {}
    frames = arr(tr.get("frames"), "tracks.frames")
    if frames.ndim != 1 or (len(frames) > 1 and np.any(np.diff(frames) <= 0)):
        raise _bad("tracks.frames must be strictly increasing")
    nf = len(frames)
    loc = arr(tr.get("location"), "tracks.location", (nf, 3))
    rot = arr(tr.get("rotation"), "tracks.rotation", (nf, 4))
    scl = arr(tr.get("scale"), "tracks.scale", (nf, 3))
    if not (len(loc) == len(rot) == len(scl)):
        raise _bad("tracks: object count mismatch")
    objs, seen = [], set()
    for i, o in enumerate(m.get("objects") or []):
        name = o.get("name")
        if not isinstance(name, str) or not name or name in seen:
            raise _bad(f"objects[{i}].name must be a unique string")
        seen.add(name)
        mi, ma, t = o.get("mesh"), o.get("material"), o.get("track")
        if not (isinstance(mi, int) and 0 <= mi < len(meshes)):
            raise _bad(f"objects[{i}].mesh out of range")
        if not (isinstance(ma, int) and 0 <= ma < len(mats)):
            raise _bad(f"objects[{i}].material out of range")
        if t is not None and not (isinstance(t, int) and 0 <= t < len(loc)):
            raise _bad(f"objects[{i}].track out of range")
        objs.append((name, mi, ma, t))
    fps = m.get("fps")
    if not isinstance(fps, (int, float)) or not fps > 0:
        raise _bad("fps must be positive")
    return {"sha256": hashlib.sha256(raw).hexdigest(), "name": str(m.get("name") or "assembly"),
            "fps": float(fps), "meshes": meshes, "materials": mats, "objects": objs,
            "frames": frames.astype(np.float64), "loc": loc, "rot": rot, "scale": scl}


def _mesh(name, pos, tri, inv_k):
    me = bpy.data.meshes.new(name)
    nv, nt = len(pos), len(tri)
    me.vertices.add(nv)
    me.vertices.foreach_set("co", (pos.astype(np.float64) * inv_k).astype(np.float32).ravel())
    me.loops.add(3 * nt)
    me.loops.foreach_set("vertex_index", tri.astype(np.int32).ravel())
    me.polygons.add(nt)
    me.polygons.foreach_set("loop_start", np.arange(0, 3 * nt, 3, dtype=np.int32))
    me.polygons.foreach_set("loop_total", np.full(nt, 3, np.int32))
    me.update(calc_edges=True)
    # Smooth shading split at creases (30 degrees): fillets and cylinders read round, edges
    # stay crisp; no modifier is involved.
    if hasattr(me, "set_sharp_from_angle"):
        me.shade_smooth()
        me.set_sharp_from_angle(angle=math.radians(30.0))
    return me


def _material(rec, e, h8):
    name = f"FX_{e['name']}_{h8}"[:63]
    if bpy.data.materials.get(name) is not None:
        raise BridgeError("NAME_CONFLICT", f"material {name!r} already exists")
    mat = bpy.data.materials.new(name)
    rec.created("materials", mat.name)
    mat.use_nodes = True
    bsdf = next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
    c = [float(x) for x in e["color"]]
    if bsdf is not None:
        bsdf.inputs["Base Color"].default_value = (c[0], c[1], c[2], 1.0)
        bsdf.inputs["Metallic"].default_value = float(e.get("metallic", 0.0))
        bsdf.inputs["Roughness"].default_value = float(e.get("roughness", 0.5))
    mat.diffuse_color = (c[0], c[1], c[2], 1.0)
    if e.get("finish"):
        mat["forma_finish"] = str(e["finish"])
    return mat


def _channel(act, cb, path, cols, frames, group):
    for i in range(cols.shape[1]):
        col = cols[:, i]
        fc = compat.ensure_fcurve(act, cb, path, i, group)
        if np.all(col == col[0]):
            compat.write_keys(fc, frames[:1], col[:1])
        else:
            compat.write_keys(fc, frames, col)


def cmd_assembly_push(args):
    check_args(args, required={"package": "str"},
               optional={"collection": "str", "empty_scene": "bool", "set_frames": "bool",
                         "blend": "str", "glb": "str"})
    t0 = time.time()
    pkg_path = CTX.jail.read_path(args["package"], "package")
    if args.get("empty_scene"):
        if CTX.blend_path:
            raise BridgeError("REFUSED", "empty_scene would discard the opened file",
                              fix="push into the opened file, or start a fresh worker")
        bpy.ops.wm.read_factory_settings(use_empty=True)
    P = _load(pkg_path)
    t_load = time.time() - t0
    push_id = "as_" + hashlib.sha256((P["sha256"] + json.dumps(
        {k: v for k, v in args.items() if k not in ("blend", "glb")}, sort_keys=True)
    ).encode()).hexdigest()[:12]
    h8 = push_id[3:11]
    sc = bpy.context.scene
    old = revert.find_push(push_id)
    rec = None
    if old is not None:
        data = dict(old["meta"])
        data["idempotent"] = True
    else:
        k = unit_frame(sc)["bu_to_m"]
        inv_k = 1.0 / k
        cname = args.get("collection") or f"FORMA_asm_{P['name']}_{h8}"[:63]
        if bpy.data.collections.get(cname) is not None:
            raise BridgeError("NAME_CONFLICT", f"collection {cname!r} already exists")
        rec = revert.Record(push_id, "assembly.push", {})
        try:
            coll = bpy.data.collections.new(cname)
            sc.collection.children.link(coll)
            rec.created("collections", coll.name)
            t1 = time.time()
            meshes = []
            for (name, pos, tri) in P["meshes"]:
                me = _mesh(f"FX_{name}_{h8}"[:63], pos, tri, inv_k)
                rec.created("meshes", me.name)
                meshes.append(me)
            mats = [_material(rec, e, h8) for e in P["materials"]]
            for mi, me in enumerate(meshes):
                users = [o for o in P["objects"] if o[1] == mi]
                if users:
                    me.materials.append(mats[users[0][2]])
            t_mesh = time.time() - t1
            t1 = time.time()
            root = bpy.data.objects.new(f"{P['name']}_root"[:63], None)
            coll.objects.link(root)
            rec.created("objects", root.name)
            frames = P["frames"]
            names, keyed = [], 0
            for (name, mi, ma, t) in P["objects"]:
                if bpy.data.objects.get(name) is not None:
                    raise BridgeError("NAME_CONFLICT", f"object {name!r} already exists")
                ob = bpy.data.objects.new(name, meshes[mi])
                coll.objects.link(ob)
                rec.created("objects", ob.name)
                if ob.name != name:
                    raise BridgeError("NAME_CONFLICT", f"object {name!r} could not keep its name")
                ob.parent = root
                if meshes[mi].materials and meshes[mi].materials[0] != mats[ma]:
                    ob.material_slots[0].link = "OBJECT"
                    ob.material_slots[0].material = mats[ma]
                ob.rotation_mode = "QUATERNION"
                names.append(ob.name)
                if t is None:
                    continue
                loc = P["loc"][t].astype(np.float64) * inv_k
                q = P["rot"][t].astype(np.float64)
                s = P["scale"][t].astype(np.float64)
                ob.location = loc[0]
                ob.rotation_quaternion = q[0]
                ob.scale = s[0]
                act, slot = compat.new_action(f"FX_{name}_{h8}"[:63], ob)
                rec.created("actions", act.name)
                act["forma"] = json.dumps({"push_id": push_id, "object": name})
                ad = ob.animation_data_create()
                ad.action = act
                if slot is not None and hasattr(ad, "action_slot"):
                    ad.action_slot = slot
                cb = compat.channelbag(act, slot)
                _channel(act, cb, "location", loc, frames, "Object Transforms")
                _channel(act, cb, "rotation_quaternion", q, frames, "Object Transforms")
                if not np.all(s == 1.0):
                    _channel(act, cb, "scale", s, frames, "Object Transforms")
                keyed += 1
            t_keys = time.time() - t1
            if args.get("set_frames", bool(args.get("empty_scene"))):
                rec.op("frame_range", old=[sc.frame_start, sc.frame_end])
                sc.frame_start, sc.frame_end = int(frames[0]), int(frames[-1])
                sc.render.fps = int(round(P["fps"]))
                sc.render.fps_base = sc.render.fps / P["fps"]
            data = {"push_id": push_id, "collection": coll.name, "package_sha256": P["sha256"],
                    "objects": len(names), "moving": keyed, "meshes": len(meshes),
                    "materials": len(mats),
                    "triangles": int(sum(len(P["meshes"][o[1]][2]) for o in P["objects"])),
                    "triangles_unique": int(sum(len(x[2]) for x in P["meshes"])),
                    "frames": [int(frames[0]), int(frames[-1])],
                    "seconds": {"load": round(t_load, 3), "meshes": round(t_mesh, 3),
                                "keys": round(t_keys, 3)},
                    "idempotent": False}
        except BaseException:
            revert.rollback(rec)
            raise
        rec.meta = dict(data)
        rec.commit()
    out = {}
    if args.get("blend"):
        p = CTX.jail.write_path(args["blend"], "blend")
        if not p.lower().endswith(".blend"):
            raise BridgeError("BAD_ARGS", "blend must end in .blend")
        if CTX.blend_path and os.path.realpath(p) == os.path.realpath(CTX.blend_path):
            raise BridgeError("REFUSED_IN_PLACE", "blend is the opened file")
        os.makedirs(os.path.dirname(p), exist_ok=True)
        t1 = time.time()
        compat.save_copy(p)
        out["blend"] = {"path": CTX.jail.rel(p), "bytes": os.path.getsize(p),
                        "seconds": round(time.time() - t1, 3)}
        CTX.artifact(p, "blend")
    if args.get("glb"):
        p = CTX.jail.write_path(args["glb"], "glb")
        if not p.lower().endswith(".glb"):
            raise BridgeError("BAD_ARGS", "glb must end in .glb")
        os.makedirs(os.path.dirname(p), exist_ok=True)
        t1 = time.time()
        _export_glb(p)
        out["glb"] = {"path": CTX.jail.rel(p), "bytes": os.path.getsize(p),
                      "seconds": round(time.time() - t1, 3)}
        CTX.artifact(p, "glb")
    data = dict(data)
    data.update(out)
    data["seconds_total"] = round(time.time() - t0, 3)
    return data


def _export_glb(path):
    sc = bpy.context.scene
    kw = dict(filepath=path, export_format="GLB", export_animations=True,
              export_frame_range=True, export_force_sampling=True, export_apply=False,
              export_cameras=False, export_lights=False, export_extras=False)
    props = bpy.ops.export_scene.gltf.get_rna_type().properties.keys()
    if "export_animation_mode" in props:
        kw["export_animation_mode"] = "SCENE"
    if "export_anim_scene_split_object" in props:
        # one glTF animation for the whole scene: importers play the first animation only
        kw["export_anim_scene_split_object"] = False
    if "export_optimize_animation_size" in props:
        kw["export_optimize_animation_size"] = False
    if "export_def_bones" in props:
        kw["export_def_bones"] = False
    kw = {k: v for k, v in kw.items() if k == "filepath" or k in props}
    old = sc.frame_current
    try:
        bpy.ops.export_scene.gltf(**kw)
    except RuntimeError as e:
        raise BridgeError("EXPORT_FAILED", f"glTF export failed: {e}"[:300])
    finally:
        sc.frame_set(old)


COMMANDS = {"assembly.push": cmd_assembly_push}
