# SPDX-License-Identifier: GPL-3.0-or-later
"""motion.push and events.push (R7 section 6).

Bone keys in a bake package are the pose-bone channels of the engine's contract
(skeleton.rs): per bone a rotation and a location in the bone's rest frame, so that

    P_b = P_parent * (R_parent^-1 R_b) * T(loc) * R(rot)      (armature space)

For bones with Blender's default inheritance flags that *is* ``matrix_basis``; for other
flags the target ``P_b`` is converted with ``Bone.convert_local_to_pose(..., invert=True)``.
Every ancestor of a keyed bone is keyed too (at rest when the package does not list it),
so the pushed pose does not depend on any other animation.

Routes:
* ``direct``        nothing in the keyed chain is constrained or driven: write the keys.
* ``mute_in_strip`` constraints in the chain: also key their influence to 0 inside our
                    action (contained in our strip; the user's constraints are untouched).
* ``proxy_modifier`` control rigs (Rigify, Auto-Rig Pro): a constraint-free copy of the
                    armature carries the keys exactly and every Armature modifier that used
                    the rig is pointed at the copy (recorded for revert).
* refusal ``CONTROL_RIG_UNSUPPORTED`` when the chosen route cannot hold the motion.

After every push the evaluated armature-space bone matrices are read back over the pushed
frames and compared with the targets: ``fidelity = {max_rot_deg, max_pos_mm}``.
"""

import hashlib
import json
import re
import time

import numpy as np

import bpy
from mathutils import Matrix

from . import animwrite, bakeio, revert
from .core import CTX, BridgeError, check_args
from .pull import armature_scale, bones_parent_first, detect_family, unit_frame
from .pull import rest_fingerprint as pull_rest_fingerprint
from .xform import mat3_to_quat, normalize_rot, np44, rot_angle_deg, trs

_TRANSFORM_PROPS = ("location", "rotation_quaternion", "rotation_euler", "rotation_axis_angle",
                    "scale")


def _canon(args):
    return json.dumps(args, sort_keys=True, separators=(",", ":"))


def rest_fingerprint(ob):
    """Fingerprint of the armature's rest pose (see ``pull.rest_fingerprint``)."""
    return pull_rest_fingerprint(ob, unit_frame(bpy.context.scene)["bu_to_m"])


def _active_constraints(pb):
    return [c for c in pb.constraints if not c.mute and c.influence > 0.0
            and getattr(c, "enabled", True)]


def _drivers(ob):
    out = {}
    for holder in (ob, ob.data):
        ad = holder.animation_data
        if ad is None:
            continue
        for d in ad.drivers:
            m = re.match(r'pose\.bones\["(.+?)"\]\.(.+)$', d.data_path)
            if m and not d.mute:
                out.setdefault(m.group(1), set()).add(m.group(2))
    return out


def _chain(ob, keyed):
    bones = ob.data.bones
    chain = set()
    for n in keyed:
        b = bones[n]
        while b is not None and b.name not in chain:
            chain.add(b.name)
            b = b.parent
    return [b.name for b in bones_parent_first(ob.data) if b.name in chain]


def _default_flags(bone):
    return bone.use_inherit_rotation and bone.inherit_scale == "FULL" and bone.use_local_location


def solve(ob, e, s, frames_n):
    """Targets P[name] [F,4,4] (armature units) and bases (loc, quat, scale) per chain bone."""
    keyed = {n: i for i, n in enumerate(e.bones)}
    chain = _chain(ob, e.bones)
    bones = ob.data.bones
    ML = {n: np44(bones[n].matrix_local) for n in chain}
    eye = np.broadcast_to(np.eye(4), (frames_n, 4, 4))
    K, P, bases = {}, {}, {}
    for n in chain:
        if n in keyed:
            i = keyed[n]
            K[n] = trs(e.loc[:, i] / s, e.rot[:, i])
        else:
            K[n] = eye
        b = bones[n]
        if b.parent is None:
            P[n] = ML[n] @ K[n]
        else:
            pn = b.parent.name
            P[n] = P[pn] @ (np.linalg.inv(ML[pn]) @ ML[n]) @ K[n]
    for n in chain:
        b = bones[n]
        if _default_flags(b):
            if n in keyed:
                i = keyed[n]
                bases[n] = (e.loc[:, i] / s, e.rot[:, i], np.ones((frames_n, 3)))
            else:
                bases[n] = (np.zeros((frames_n, 3)), np.tile([1.0, 0, 0, 0], (frames_n, 1)),
                            np.ones((frames_n, 3)))
            continue
        locs, quats, scales = [], [], []
        mlb = b.matrix_local
        for f in range(frames_n):
            Pt = Matrix(P[n][f].tolist())
            if b.parent is not None:
                B = b.convert_local_to_pose(Pt, mlb, parent_matrix=Matrix(P[b.parent.name][f].tolist()),
                                            parent_matrix_local=b.parent.matrix_local, invert=True)
            else:
                B = b.convert_local_to_pose(Pt, mlb, invert=True)
            loc, q, sc = B.decompose()
            locs.append(tuple(loc))
            quats.append(tuple(q))
            scales.append(tuple(sc))
        bases[n] = (np.array(locs), np.array(quats), np.array(scales))
    return chain, P, bases


def read_back(target_ob, chain, P, frames, s):
    """Evaluate the scene at every pushed frame; compare pose-bone matrices with targets."""
    sc = bpy.context.scene
    f_orig = sc.frame_current
    got = np.zeros((len(frames), len(chain), 4, 4))
    try:
        for fi, f in enumerate(frames):
            sc.frame_set(int(f))
            for bi, n in enumerate(chain):
                got[fi, bi] = np44(target_ob.pose.bones[n].matrix)
    finally:
        sc.frame_set(f_orig)
    want = np.stack([P[n] for n in chain], axis=1)
    pos = np.linalg.norm(got[..., :3, 3] - want[..., :3, 3], axis=-1) * s * 1000.0
    rot = rot_angle_deg(normalize_rot(got), normalize_rot(want))
    wf, wb = np.unravel_index(int(np.argmax(rot)), rot.shape)
    pf, pb_ = np.unravel_index(int(np.argmax(pos)), pos.shape)
    return {"max_rot_deg": float(rot.max()), "max_pos_mm": float(pos.max()),
            "mean_rot_deg": float(rot.mean()), "mean_pos_mm": float(pos.mean()),
            "worst_rot": {"bone": chain[wb], "frame": int(frames[wf])},
            "worst_pos": {"bone": chain[pb_], "frame": int(frames[pf])},
            "n_bones": len(chain), "n_frames": len(frames), "space": "armature"}


def _make_proxy(rec, ob, h8, root_motion):
    name = animwrite.safe_name("proxy", ob.name, h8=h8)
    animwrite.ensure_new_name("objects", name)
    animwrite.ensure_new_name("armatures", name)
    proxy = ob.copy()
    proxy.data = ob.data.copy()
    proxy.name = name
    proxy.data.name = name
    rec.created("objects", proxy.name)
    rec.created("armatures", proxy.data.name)
    proxy.animation_data_clear()
    proxy.data.animation_data_clear()
    for pb in proxy.pose.bones:
        for c in list(pb.constraints):
            pb.constraints.remove(c)
    for c in list(proxy.constraints):
        proxy.constraints.remove(c)
    if not root_motion:
        con = proxy.constraints.new("COPY_TRANSFORMS")
        con.target = ob
        con.name = "FORMA follow rig"
    for k in list(proxy.keys()):
        del proxy[k]
    proxy["forma_proxy_of"] = ob.name
    sc = bpy.context.scene
    coll = bpy.data.collections.get("FORMA")
    if coll is None:
        coll = bpy.data.collections.new("FORMA")
        sc.collection.children.link(coll)
        rec.container("collection", name=coll.name)
    coll.objects.link(proxy)
    # Point every Armature modifier that used the rig at the proxy.
    moved = []
    for o in sorted(sc.objects, key=lambda x: x.name):
        for md in o.modifiers:
            if md.type == "ARMATURE" and md.object == ob:
                rec.op("modifier_object", object=o.name, modifier=md.name, old=ob.name)
                md.object = proxy
                moved.append(f"{o.name}/{md.name}")
    if not moved:
        CTX.warn("PROXY_DEFORMS_NOTHING", "no Armature modifier used this rig", subject=ob.name)
    bone_children = sorted(o.name for o in sc.objects
                           if o.parent == ob and o.parent_type == "BONE")
    if bone_children:
        CTX.warn("BONE_PARENTED_OBJECTS_FOLLOW_RIG", "objects parented to rig bones still follow "
                 "the control rig, not the pushed motion", objects=bone_children[:20])
    return proxy, moved


def push_armature(rec, push_id, pkg, e, args):
    sc = bpy.context.scene
    k = unit_frame(sc)["bu_to_m"]
    ob = bpy.data.objects.get(e.object)
    if ob is None or ob.type != "ARMATURE":
        raise BridgeError("NOT_FOUND", f"armature object {e.object!r} not found")
    asc = armature_scale(ob, k)
    if not asc["uniform_scale"] or asc["mirrored"]:
        raise BridgeError("ARMATURE_NONUNIFORM_SCALE", "pushing onto an armature with "
                          "non-uniform or mirrored object scale is not supported",
                          subject=ob.name, scale=asc["object_scale"],
                          fix="apply the object scale on a copy of the rig")
    s = asc["armature_unit_m"]
    missing = [n for n in e.bones if n not in ob.data.bones]
    if missing:
        raise BridgeError("BAKE_INVALID", "bones not in the armature", missing=missing[:20])
    if e.rest_fingerprint and e.rest_fingerprint != rest_fingerprint(ob):
        raise BridgeError("REST_CHANGED", "the armature's rest pose changed since the pull "
                          "this motion was planned on", subject=ob.name,
                          fix="pull again and re-plan")
    off = int(args.get("frame_offset", 0))
    frames = [f + off for f in e.frames]
    nf = len(frames)
    chain, P, bases = solve(ob, e, s, nf)

    # Route selection.
    driven = _drivers(ob)
    constrained = {n: [c.name for c in _active_constraints(ob.pose.bones[n])] for n in chain}
    constrained = {n: c for n, c in constrained.items() if c}
    driven_tf = {n: sorted(v) for n, v in driven.items() if n in chain
                 and any(p in _TRANSFORM_PROPS for p in v)}
    driven_infl = {n: sorted(v) for n, v in driven.items() if n in constrained
                   and any(p.startswith("constraints[") for p in v)}
    fam = detect_family(ob)
    policy = args.get("control_rig", "auto")
    if not constrained and not driven_tf:
        route = "direct"
    elif policy == "refuse":
        raise BridgeError("CONTROL_RIG_UNSUPPORTED", "keyed bones are constrained or driven and "
                          "control_rig='refuse'", constrained=sorted(constrained)[:20])
    elif policy == "auto":
        route = "proxy_modifier" if (fam["control_rig"] or driven_tf or driven_infl) \
            else "mute_in_strip"
    else:
        route = policy
    if route == "mute_in_strip" and (driven_tf or driven_infl):
        raise BridgeError("CONTROL_RIG_UNSUPPORTED", "drivers on the keyed chain (transforms or "
                          "constraint influences) would override keys written in the strip",
                          driven_transforms=dict(list(driven_tf.items())[:10]),
                          driven_influences=dict(list(driven_infl.items())[:10]),
                          fix="use control_rig='proxy_modifier'")
    if e.root is not None and ob.parent is not None:
        raise BridgeError("UNSUPPORTED", "root motion on a parented armature is not supported",
                          subject=ob.name)

    h8 = hashlib.sha256((push_id + "|" + ob.name).encode()).hexdigest()[:8]
    take = args.get("take") or e.take
    target = ob
    moved = []
    if route == "proxy_modifier":
        target, moved = _make_proxy(rec, ob, h8, e.root is not None)
    act_name = animwrite.safe_name(ob.name, take, h8=h8)
    meta = json.dumps({"push_id": push_id, "engine": pkg.provenance.get("engine"),
                       "seed": pkg.provenance.get("seed"), "bake_sha256": pkg.sha256,
                       "route": route, "take": take, "armature": ob.name})
    act, slot = animwrite.new_action(rec, act_name, target, meta)
    cb = animwrite.compat.channelbag(act, slot)
    n_curves = 0
    for n in chain:
        b = target.data.bones[n]
        pb = target.pose.bones[n]
        loc, q, scl = bases[n]
        prefix = f'pose.bones["{bpy.utils.escape_identifier(n)}"].'
        if b.use_connect and b.parent is not None:
            if np.abs(loc).max() * s > 1e-6:
                CTX.warn("LOC_ON_CONNECTED_BONE", "connected bones ignore location keys",
                         bone=n, max_m=float(np.abs(loc).max() * s))
            loc = None
        n_curves += animwrite.write_transform(act, cb, prefix, pb.rotation_mode, frames,
                                              loc=loc, q=q, scale=scl, group=n)
        if route == "mute_in_strip":
            for cname in constrained.get(n, []):
                path = prefix + f'constraints["{bpy.utils.escape_identifier(cname)}"].influence'
                n_curves += animwrite.write_channel(act, cb, path, np.zeros((nf, 1)), frames, n)
    if route == "mute_in_strip" and constrained:
        CTX.warn("CONSTRAINTS_MUTED_IN_STRIP", "constraint influences on the keyed chain are "
                 "keyed to 0 inside the FORMA strip only", bones=sorted(constrained)[:20])
    if e.root is not None:
        W = np.array(e.root, dtype=np.float64)
        loc = W[:, :3, 3] / k
        quats = np.array([mat3_to_quat(R) for R in W[:, :3, :3]])
        scl = np.tile(np.array(target.scale, dtype=np.float64), (nf, 1))
        n_curves += animwrite.write_transform(act, cb, "", target.rotation_mode, frames,
                                              loc=loc, q=quats, scale=scl, group="Object")
    nla = animwrite.place_strip(rec, target, act, slot, take, frames, args.get("mode", "auto"))
    res = {"armature": ob.name, "route": route, "action": act.name,
           "slot": slot.identifier if slot is not None else None, "target_object": target.name,
           "frames": [frames[0], frames[-1]], "n_frames": nf, "n_keyed_bones": len(e.bones),
           "n_chain_bones": len(chain), "n_fcurves": n_curves, "family": fam["guess"]}
    res.update(nla)
    if moved:
        res["retargeted_modifiers"] = moved
    if args.get("verify", True):
        t0 = time.perf_counter()
        res["fidelity"] = read_back(target, chain, P, frames, s)
        res["verify_s"] = round(time.perf_counter() - t0, 4)
    return res


def cmd_motion_push(args):
    check_args(args, required={"bake": "str"},
               optional={"armatures": "strlist", "mode": ("auto", "nla", "solo"),
                         "control_rig": ("auto", "proxy_modifier", "mute_in_strip", "refuse"),
                         "frame_offset": "int", "verify": "bool", "take": "str"})
    t0 = time.perf_counter()
    pkg = bakeio.load(CTX.jail.read_path(args["bake"], "bake"))
    entries = pkg.armatures
    if args.get("armatures"):
        entries = [e for e in entries if e.object in args["armatures"]]
    if not entries:
        raise BridgeError("BAKE_INVALID", "the package has no armature keys to push")
    sc = bpy.context.scene
    fps = sc.render.fps / sc.render.fps_base
    if abs(fps - pkg.fps) > 1e-6:
        CTX.warn("FPS_MISMATCH", "package fps differs from the scene fps; frames are used as-is",
                 package_fps=pkg.fps, scene_fps=fps)
    key_args = {k: v for k, v in args.items() if k not in ("verify", "bake")}
    push_id = "mp_" + hashlib.sha256((pkg.sha256 + _canon(key_args)).encode()).hexdigest()[:12]
    old = revert.find_push(push_id)
    if old is not None:
        missing = [o["name"] for o in old["ops"] if o["op"] == "created"
                   and getattr(bpy.data, o["coll"]).get(o["name"]) is None]
        if missing:
            raise BridgeError("STALE_PUSH", "an earlier identical push was partly removed",
                              push_id=push_id, missing=missing, fix="undo.revert it first")
        out = dict(old["meta"])
        out["idempotent"] = True
        return out
    rec = revert.Record(push_id, "motion.push", {})
    try:
        results = [push_armature(rec, push_id, pkg, e, args) for e in entries]
    except BaseException:
        revert.rollback(rec)
        raise
    data = {"push_id": push_id, "bake_sha256": pkg.sha256, "results": results,
            "idempotent": False}
    rec.meta = dict(data)
    rec.commit()
    data["push_s"] = round(time.perf_counter() - t0, 4)
    return data


def cmd_events_push(args):
    check_args(args, optional={"events": "list", "bake": "str", "prefix": "str"})
    evs = list(args.get("events") or [])
    if args.get("bake"):
        evs += bakeio.load(CTX.jail.read_path(args["bake"], "bake")).events
    clean = []
    for i, ev in enumerate(evs):
        if not isinstance(ev, dict) or not isinstance(ev.get("name"), str) \
                or not isinstance(ev.get("frame"), int) or isinstance(ev.get("frame"), bool):
            raise BridgeError("BAD_ARGS", f"events[{i}] needs a string name and integer frame")
        clean.append((ev["name"][:50], int(ev["frame"])))
    if not clean:
        raise BridgeError("BAD_ARGS", "no events given")
    prefix = args.get("prefix", "FX:")
    push_id = "ev_" + hashlib.sha256(_canon([prefix, sorted(clean)]).encode()).hexdigest()[:12]
    if revert.find_push(push_id) is not None:
        return {"push_id": push_id, "n": len(clean), "idempotent": True}
    rec = revert.Record(push_id, "events.push", {"n": len(clean)})
    sc = bpy.context.scene
    made = []
    for name, frame in sorted(clean, key=lambda t: (t[1], t[0])):
        m = sc.timeline_markers.new(prefix + name, frame=frame)
        made.append([m.name, frame])
    rec.op("markers_created", markers=made)
    rec.commit()
    return {"push_id": push_id, "n": len(made), "idempotent": False}


COMMANDS = {"motion.push": cmd_motion_push, "events.push": cmd_events_push}
