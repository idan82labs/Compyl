# SPDX-License-Identifier: GPL-3.0-or-later
"""transform.set, transform.snapshot and scene.frame_range: fixed, recorded edits.

* ``transform.set {object, matrix, keep_children?, policy?, verify?}`` sets an object's
  world transform. ``matrix`` is a row-major 4x4 rigid ``world_from_local`` in metres; the
  object's own scale is kept. The new pose is written into the object's own channels
  (location, rotation in its rotation mode, scale) through its parent, so nothing new is
  created. ``keep_children`` keeps direct children where they are (their
  ``matrix_parent_inverse`` absorbs the move). Objects with animation on a transform
  channel are refused (``ANIMATED_TRANSFORM``) unless ``policy`` says how to resolve it:

  - ``override``: also hold the new pose on a ``FORMA`` NLA strip over the scene range
    (the user's animation stays underneath and comes back on revert);
  - ``offset``: shift the whole animation by the move through ``delta_location``
    (translation only; a rotation change is refused).

* ``transform.snapshot {objects?, armatures?, label?}`` changes nothing: it records the
  transform channels of objects and the pose channels of armatures, so reverting the
  snapshot restores them exactly. Pushes evaluate frames (read-back) and leave animated
  channels at evaluated values; snapshot before, revert after, and the file is as before.

* ``scene.frame_range {start, end}`` sets the scene frame range.

Every change is recorded in the bridge revert log (``undo.revert``) with old values as
plain numbers; the undo handlers are registered with ``revert.EXTRA_UNDO`` (a closed op
vocabulary, data only). No command runs caller-supplied code."""

import hashlib
import json

import numpy as np

import bpy
from mathutils import Matrix

from . import animwrite, compat, revert
from .core import CTX, BridgeError, check_args
from .pull import unit_frame
from .xform import decompose, np44, rot_angle_deg

_TF_PATHS = ("location", "rotation_euler", "rotation_quaternion", "rotation_axis_angle",
             "scale", "delta_location", "delta_rotation_euler", "delta_rotation_quaternion",
             "delta_scale")


# --------------------------------------------------------------------------------------
# Channel snapshots (exact: Blender stores float32 and Python floats hold them exactly)
# --------------------------------------------------------------------------------------

def _chan(holder):
    return {"location": [float(x) for x in holder.location],
            "rotation_mode": str(holder.rotation_mode),
            "rotation_quaternion": [float(x) for x in holder.rotation_quaternion],
            "rotation_euler": [float(x) for x in holder.rotation_euler],
            "rotation_axis_angle": [float(x) for x in holder.rotation_axis_angle],
            "scale": [float(x) for x in holder.scale]}


def _set_chan(holder, d):
    holder.rotation_mode = d["rotation_mode"]
    holder.location = d["location"]
    holder.rotation_quaternion = d["rotation_quaternion"]
    holder.rotation_euler = d["rotation_euler"]
    holder.rotation_axis_angle = d["rotation_axis_angle"]
    holder.scale = d["scale"]


def _obj(name):
    ob = bpy.data.objects.get(name)
    if ob is None:
        CTX.warn("REVERT_SUBJECT_MISSING", f"object {name!r} no longer exists")
    return ob


def _undo_obj_transform(o):
    ob = _obj(o["object"])
    if ob is not None:
        _set_chan(ob, o["old"])
    return True


def _undo_parent_inverse(o):
    ob = _obj(o["object"])
    if ob is not None:
        m = o["old"]
        ob.matrix_parent_inverse = Matrix([m[0:4], m[4:8], m[8:12], m[12:16]])
    return True


def _undo_delta_location(o):
    ob = _obj(o["object"])
    if ob is not None:
        ob.delta_location = o["old"]
    return True


def _undo_pose_channels(o):
    ob = _obj(o["object"])
    if ob is None or ob.pose is None:
        return True
    for name, d in o["bones"].items():
        pb = ob.pose.bones.get(name)
        if pb is None:
            CTX.warn("REVERT_SUBJECT_MISSING", f"bone {name!r} no longer exists",
                     object=o["object"])
            continue
        _set_chan(pb, d)
    return True


def _undo_frame_range(o):
    sc = bpy.context.scene
    a, b = int(o["old"][0]), int(o["old"][1])
    if a > sc.frame_end:
        sc.frame_end = b
        sc.frame_start = a
    else:
        sc.frame_start = a
        sc.frame_end = b
    return True


revert.EXTRA_UNDO.update({
    "obj_transform": _undo_obj_transform,
    "parent_inverse": _undo_parent_inverse,
    "delta_location": _undo_delta_location,
    "pose_channels": _undo_pose_channels,
    "frame_range": _undo_frame_range,
})


# --------------------------------------------------------------------------------------
# Helpers
# --------------------------------------------------------------------------------------

def _has_deltas(ob):
    return (any(abs(x) > 0 for x in ob.delta_location)
            or any(abs(x) > 0 for x in ob.delta_rotation_euler)
            or any(abs(x - y) > 0 for x, y in zip(ob.delta_rotation_quaternion, (1, 0, 0, 0)))
            or any(abs(x - 1) > 0 for x in ob.delta_scale))


def animated_channels(ob):
    """Transform channels of ``ob`` driven by its active action, unmuted NLA strips or
    drivers, as sorted ``source:path`` strings."""
    out = set()
    ad = ob.animation_data
    if ad is None:
        return []
    if ad.action is not None:
        for _s, fc in compat.iter_action_fcurves(ad.action):
            if fc.data_path in _TF_PATHS:
                out.add("action:" + fc.data_path)
    if ad.use_nla:
        for tr in ad.nla_tracks:
            if tr.mute:
                continue
            for st in tr.strips:
                if st.mute or st.action is None:
                    continue
                for _s, fc in compat.iter_action_fcurves(st.action):
                    if fc.data_path in _TF_PATHS:
                        out.add(f"nla:{tr.name}:{fc.data_path}")
    for d in ad.drivers:
        if d.data_path in _TF_PATHS and not d.mute:
            out.add("driver:" + d.data_path)
    return sorted(out)


def _matrix_arg(m, what):
    if not isinstance(m, list) or len(m) != 16 or not all(
            isinstance(x, (int, float)) and not isinstance(x, bool) for x in m):
        raise BridgeError("BAD_ARGS", f"{what} must be 16 numbers (row-major 4x4)")
    W = np.array(m, dtype=np.float64).reshape(4, 4)
    if not np.all(np.isfinite(W)):
        raise BridgeError("BAD_ARGS", f"{what} has non-finite values")
    R = W[:3, :3]
    if (np.abs(R.T @ R - np.eye(3)).max() > 1e-5 or np.linalg.det(R) <= 0
            or np.abs(W[3] - [0, 0, 0, 1]).max() > 1e-9):
        raise BridgeError("BAD_ARGS", f"{what} must be rigid (orthonormal, det > 0, last row "
                          "0 0 0 1)")
    return W


def _parent_world(ob):
    if ob.parent is None:
        return np.eye(4)
    if ob.parent_type != "OBJECT":
        raise BridgeError("UNSUPPORTED", f"parent type {ob.parent_type} is not supported",
                          subject=ob.name)
    return np44(ob.parent.matrix_world) @ np44(ob.matrix_parent_inverse)


def _write_basis(ob, B):
    """Write the 4x4 basis ``B`` (Blender units) into the object's own channels."""
    loc, q, sc = Matrix(B.tolist()).decompose()
    mode = ob.rotation_mode
    ob.location = loc
    if mode == "QUATERNION":
        if ob.rotation_quaternion.dot(q) < 0:
            q = -q
        ob.rotation_quaternion = q
    elif mode == "AXIS_ANGLE":
        ax, ang = q.to_axis_angle()
        ob.rotation_axis_angle = (ang, ax[0], ax[1], ax[2])
    else:
        ob.rotation_euler = q.to_euler(mode, ob.rotation_euler)
    ob.scale = sc


def _error(ob, W, k):
    got = np44(ob.matrix_world)
    _t, R, _s = decompose(got)
    return {"pos_mm": float(np.linalg.norm(got[:3, 3] * k - W[:3, 3]) * 1000.0),
            "rot_deg": float(rot_angle_deg(R, W[:3, :3]))}


def _canon(x):
    return json.dumps(x, sort_keys=True, separators=(",", ":"))


# --------------------------------------------------------------------------------------
# Commands
# --------------------------------------------------------------------------------------

def cmd_set(args):
    check_args(args, required={"object": "str", "matrix": "list"},
               optional={"keep_children": "bool", "policy": ("refuse", "override", "offset"),
                         "verify": "bool"})
    sc = bpy.context.scene
    name = args["object"]
    ob = sc.objects.get(name)
    if ob is None:
        raise BridgeError("NOT_FOUND", f"object {name!r} not in the scene")
    W = _matrix_arg(args["matrix"], "matrix")
    k = unit_frame(sc)["bu_to_m"]
    policy = args.get("policy", "refuse")
    keep = bool(args.get("keep_children", False))
    animated = animated_channels(ob)
    if animated and policy == "refuse":
        raise BridgeError("ANIMATED_TRANSFORM", "the object's transform is animated; a new "
                          "rest pose would not show", subject=name, channels=animated[:10],
                          fix="policy 'override' (hold on a FORMA strip) or 'offset' (shift "
                          "the animation)")
    if _has_deltas(ob) and policy != "offset":
        raise BridgeError("UNSUPPORTED", "objects with delta transforms are not supported",
                          subject=name)
    if len(ob.constraints):
        CTX.warn("OBJECT_CONSTRAINTS_PRESENT", "object constraints act on top of the new pose",
                 subject=name)
    Mw = np44(ob.matrix_world)
    _t, R0, sw = decompose(Mw)
    Wbu = W.copy()
    Wbu[:3, 3] /= k
    Wbu[:3, :3] = Wbu[:3, :3] * sw[None, :]
    P = _parent_world(ob)
    B = np.linalg.inv(P) @ Wbu
    before = _error(ob, W, k)
    if before["pos_mm"] < 1e-6 and before["rot_deg"] < 1e-7 and not animated:
        return {"push_id": None, "object": name, "changed": False, "error": before}
    old = _chan(ob)
    key = {"object": name, "matrix": [round(float(x), 9) for x in W.flatten()],
           "keep_children": keep, "policy": policy, "old": old,
           "old_delta": [float(x) for x in ob.delta_location]}
    push_id = "tf_" + hashlib.sha256(_canon(key).encode()).hexdigest()[:12]
    prev = revert.find_push(push_id)
    if prev is not None:
        out = dict(prev["meta"])
        out["idempotent"] = True
        return out
    rec = revert.Record(push_id, "transform.set", {})
    children = sorted((c for c in ob.children if c.parent_type == "OBJECT"),
                      key=lambda c: c.name)
    child_world = {c.name: np44(c.matrix_world) for c in children}
    try:
        if policy == "offset":
            if float(rot_angle_deg(R0, W[:3, :3])) > 1e-6:
                raise BridgeError("UNSUPPORTED", "policy 'offset' moves only; this request "
                                  "also rotates the object", subject=name,
                                  fix="policy 'override'")
            d_local = np.linalg.inv(P[:3, :3]) @ (Wbu[:3, 3] - Mw[:3, 3])
            rec.op("delta_location", object=name, old=[float(x) for x in ob.delta_location])
            ob.delta_location = [float(a + b) for a, b in zip(ob.delta_location, d_local)]
        else:
            rec.op("obj_transform", object=name, old=old)
            _write_basis(ob, B)
        bpy.context.view_layer.update()
        if policy == "override":
            f0, f1 = int(sc.frame_start), int(max(sc.frame_end, sc.frame_start))
            frames = [f0] if f1 == f0 else [f0, f1]
            nf = len(frames)
            h8 = hashlib.sha256((push_id + "|" + name).encode()).hexdigest()[:8]
            act, slot = animwrite.new_action(rec, animwrite.safe_name(name, "hold", h8=h8), ob,
                                             _canon({"push_id": push_id, "kind": "hold"}))
            cb = compat.channelbag(act, slot)
            basis = Matrix(B.tolist())
            animwrite.write_transform(
                act, cb, "", ob.rotation_mode, frames,
                loc=np.tile(np.array(basis.to_translation(), dtype=np.float64), (nf, 1)),
                q=np.tile(np.array(basis.to_quaternion(), dtype=np.float64), (nf, 1)),
                scale=np.tile(np.array(basis.to_scale(), dtype=np.float64), (nf, 1)),
                group="Object Transforms")
            # Constant channels get one key; a manual range makes the strip span the scene.
            act.use_frame_range = True
            act.frame_start, act.frame_end = float(f0), float(max(f1, f0 + 1))
            animwrite.place_strip(rec, ob, act, slot, "hold", [f0, max(f1, f0 + 1)], "auto")
            sc.frame_set(sc.frame_current)
        moved_children = []
        if keep:
            Pn = np44(ob.matrix_world)
            for c in children:
                rec.op("parent_inverse", object=c.name,
                       old=[float(c.matrix_parent_inverse[i][j]) for i in range(4)
                            for j in range(4)])
                mpi = np.linalg.inv(Pn) @ child_world[c.name] @ np.linalg.inv(
                    np44(c.matrix_basis))
                c.matrix_parent_inverse = Matrix(mpi.tolist())
            bpy.context.view_layer.update()
        else:
            moved_children = [c.name for c in children]
        data = {"push_id": push_id, "object": name, "changed": True, "policy": policy,
                "keep_children": keep, "children_moved": moved_children,
                "animated_channels": animated, "idempotent": False}
        if args.get("verify", True):
            data["error"] = _error(ob, W, k)
            if keep:
                worst = 0.0
                for c in children:
                    d = np44(c.matrix_world)[:3, 3] - child_world[c.name][:3, 3]
                    worst = max(worst, float(np.linalg.norm(d) * k * 1000.0))
                data["children_max_pos_mm"] = worst
    except BaseException:
        revert.rollback(rec)
        raise
    rec.meta = dict(data)
    rec.commit()
    return data


def cmd_snapshot(args):
    check_args(args, optional={"objects": "strlist", "armatures": "strlist", "label": "str"})
    sc = bpy.context.scene
    objs = sorted(set(args.get("objects") or []))
    arms = sorted(set(args.get("armatures") or []))
    missing = [n for n in objs + arms if n not in sc.objects]
    if missing:
        raise BridgeError("NOT_FOUND", "objects not in the scene", missing=missing[:20])
    ops = [{"op": "obj_transform", "object": n, "old": _chan(sc.objects[n])} for n in objs]
    for n in arms:
        ob = sc.objects[n]
        if ob.type != "ARMATURE":
            raise BridgeError("BAD_ARGS", f"{n!r} is not an armature")
        ops.append({"op": "pose_channels", "object": n,
                    "bones": {pb.name: _chan(pb) for pb in ob.pose.bones}})
    key = {"label": args.get("label", ""), "ops": ops,
           "after": [p["push_id"] for p in revert.load_log()["pushes"]]}
    push_id = "ss_" + hashlib.sha256(_canon(key).encode()).hexdigest()[:12]
    out = {"push_id": push_id, "n_objects": len(objs), "n_armatures": len(arms)}
    if revert.find_push(push_id) is not None:
        out["idempotent"] = True
        return out
    rec = revert.Record(push_id, "transform.snapshot", {"label": args.get("label", "")})
    rec.ops = ops
    rec.commit()
    out["idempotent"] = False
    return out


def cmd_frame_range(args):
    check_args(args, required={"start": "int", "end": "int"})
    sc = bpy.context.scene
    a, b = int(args["start"]), int(args["end"])
    if b < a:
        raise BridgeError("BAD_ARGS", "end must be >= start")
    old = [int(sc.frame_start), int(sc.frame_end)]
    if old == [a, b]:
        return {"push_id": None, "changed": False, "old": old, "new": old}
    key = {"old": old, "new": [a, b], "after": [p["push_id"] for p in revert.load_log()["pushes"]]}
    push_id = "fr_" + hashlib.sha256(_canon(key).encode()).hexdigest()[:12]
    rec = revert.Record(push_id, "scene.frame_range", {})
    rec.op("frame_range", old=old)
    _undo_frame_range({"old": [a, b]})
    rec.meta = {"push_id": push_id, "old": old, "new": [a, b], "changed": True}
    rec.commit()
    return dict(rec.meta)


COMMANDS = {"transform.set": cmd_set, "transform.snapshot": cmd_snapshot,
            "scene.frame_range": cmd_frame_range}
