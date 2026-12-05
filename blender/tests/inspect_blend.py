# SPDX-License-Identifier: GPL-3.0-or-later
"""Independent test-side inspection of a .blend, in a fresh Blender process.

    python inspect_blend.py FILE.blend REQUEST.json OUT.json
    blender -b --factory-startup --python inspect_blend.py -- FILE.blend REQUEST.json OUT.json

REQUEST: {"fingerprint": true, "eval": {...}, "append_eval": {...}}. This script is test
tooling (it is not reachable from the worker)."""

import hashlib
import json
import sys

import bpy  # noqa: I001
import numpy as np


def iter_fcurves(act):
    if hasattr(act, "layers"):
        for layer in act.layers:
            for strip in layer.strips:
                for cb in getattr(strip, "channelbags", []):
                    for fc in cb.fcurves:
                        yield (cb.slot.identifier if cb.slot else None), fc
        return
    for fc in act.fcurves:
        yield None, fc


def fcurve_hash(fc):
    n = len(fc.keyframe_points)
    co = np.zeros(2 * n, np.float32)
    fc.keyframe_points.foreach_get("co", co)
    hl = np.zeros(2 * n, np.float32)
    hr = np.zeros(2 * n, np.float32)
    fc.keyframe_points.foreach_get("handle_left", hl)
    fc.keyframe_points.foreach_get("handle_right", hr)
    ip = "".join(k.interpolation[0] for k in fc.keyframe_points)
    h = hashlib.sha256(co.tobytes() + hl.tobytes() + hr.tobytes() + ip.encode()
                       + f"{fc.data_path}|{fc.array_index}|{fc.mute}|{fc.extrapolation}".encode())
    return h.hexdigest()


def is_ours(name):
    return name.startswith("FX_") or name.startswith("FORMA")


def fingerprint():
    out = {"actions": {}, "anim": {}, "datablocks": {}, "rigid": {}, "modifiers": {},
           "markers": [], "scene_props": sorted(bpy.context.scene.keys())}
    for a in sorted(bpy.data.actions, key=lambda a: a.name):
        if is_ours(a.name):
            continue
        out["actions"][a.name] = sorted(f"{s}|{fcurve_hash(fc)}" for s, fc in iter_fcurves(a))
    for ob in sorted(bpy.data.objects, key=lambda o: o.name):
        ad = ob.animation_data
        if ad is not None:
            tracks = []
            for tr in ad.nla_tracks:
                if is_ours(tr.name):
                    continue
                tracks.append([tr.name, tr.mute, tr.is_solo, tr.lock,
                               [[s.name, s.action.name if s.action else None,
                                 getattr(s, "action_slot", None) and s.action_slot.identifier,
                                 s.frame_start, s.frame_end, s.blend_type, s.influence, s.mute,
                                 s.extrapolation, s.repeat, s.scale] for s in tr.strips]])
            out["anim"][ob.name] = {"action": ad.action.name if ad.action else None,
                                    "slot": getattr(ad, "action_slot", None)
                                    and ad.action_slot.identifier,
                                    "use_nla": ad.use_nla, "blend": ad.action_blend_type,
                                    "influence": ad.action_influence, "tracks": tracks,
                                    "drivers": len(ad.drivers)}
        if ob.rigid_body:
            rb = ob.rigid_body
            out["rigid"][ob.name] = [rb.type, rb.kinematic, rb.mass, rb.friction, rb.enabled]
        out["modifiers"][ob.name] = [[m.name, m.type, getattr(m, "object", None) and m.object.name]
                                     for m in ob.modifiers]
    for coll in ("actions", "objects", "armatures", "meshes", "materials", "collections",
                 "cameras", "lights", "images", "node_groups"):
        out["datablocks"][coll] = sorted(i.name for i in getattr(bpy.data, coll))
    out["markers"] = sorted([m.name, m.frame] for m in bpy.context.scene.timeline_markers)
    rbw = bpy.context.scene.rigidbody_world
    out["rbw"] = None if rbw is None else [rbw.enabled, sorted(o.name for o in rbw.collection.objects)
                                           if rbw.collection else None]
    return out


def evaluate(req):
    sc = bpy.context.scene
    frames = req["frames"]
    res = {"bones": {}, "objects": {}, "verts": {}}
    ob = bpy.data.objects.get(req.get("armature")) if req.get("armature") else None
    bones = req.get("bones") or ([b.name for b in ob.data.bones] if ob else [])
    for f in frames:
        sc.frame_set(f)
        if ob is not None:
            for n in bones:
                res["bones"].setdefault(n, []).append([list(r) for r in ob.pose.bones[n].matrix])
        for n in req.get("objects", []):
            res["objects"].setdefault(n, []).append([list(r) for r in bpy.data.objects[n].matrix_world])
        for n in req.get("meshes", []):
            mo = bpy.data.objects[n]
            dg = bpy.context.evaluated_depsgraph_get()
            me = mo.evaluated_get(dg).to_mesh()
            co = np.zeros(len(me.vertices) * 3, np.float32)
            me.vertices.foreach_get("co", co)
            mo.evaluated_get(dg).to_mesh_clear()
            M = np.array(mo.matrix_world)
            P = co.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3]
            res["verts"].setdefault(n, []).append(P.tolist())
    return res


def append_eval(req):
    """Append actions from a side library into this (original) file, apply as the sidecar
    says, then evaluate."""
    side = json.load(open(req["sidecar"]))
    with bpy.data.libraries.load(req["library"], link=False) as (src, dst):
        dst.actions = [n for n in src.actions]
    for a in side["apply"]:
        if "action" not in a:
            continue
        ob = bpy.data.objects[a["object"]]
        act = bpy.data.actions[a["action"]]
        ad = ob.animation_data or ob.animation_data_create()
        tr = ad.nla_tracks.new()
        tr.name = "FORMA"
        st = tr.strips.new(a["strip"], int(a["frame_start"]), act)
        if a.get("slot") and hasattr(st, "action_slot"):
            st.action_slot = next(s for s in act.slots if s.identifier == a["slot"])
        st.extrapolation = "NOTHING"
        if a.get("solo"):
            tr.is_solo = True
    return evaluate(req)


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    blend, req_path, out_path = argv
    bpy.ops.wm.open_mainfile(filepath=blend, load_ui=False, use_scripts=False)
    req = json.load(open(req_path))
    out = {}
    if req.get("fingerprint"):
        out["fingerprint"] = fingerprint()
    if req.get("eval"):
        out["eval"] = evaluate(req["eval"])
    if req.get("dump_action"):
        act = bpy.data.actions[req["dump_action"]]
        groups = {}
        for _s, fc in iter_fcurves(act):
            n = len(fc.keyframe_points)
            co = np.zeros(2 * n, np.float32)
            fc.keyframe_points.foreach_get("co", co)
            groups.setdefault(fc.data_path, {})[fc.array_index] = co[1::2].tolist()
        out["dump_action"] = {}
        for path, idx in groups.items():
            n = max(len(v) for v in idx.values())
            cols = [idx[i] if len(idx[i]) == n else idx[i] * n for i in sorted(idx)]
            out["dump_action"][path] = np.array(cols).T.tolist()
    if req.get("append_eval"):
        out["append_eval"] = append_eval(req["append_eval"])
    with open(out_path, "w") as f:
        json.dump(out, f)


if __name__ == "__main__":
    main()
