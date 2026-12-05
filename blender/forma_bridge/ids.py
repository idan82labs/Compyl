# SPDX-License-Identifier: GPL-3.0-or-later
"""Stable identities for re-sync (R7 section 3.5).

Order of trust: the ``forma_uid`` custom property (only ever written by an explicit
``ids.stamp`` or a push, never by a pull), then ``name_full``, then a geometric fingerprint
that survives renames. ``session_uid`` is per-process only and is not exported."""

import hashlib
import uuid

import bpy

from . import revert
from .core import BridgeError, check_args

UID_KEY = "forma_uid"
_NS = uuid.UUID("6f6f726d-612d-776f-726c-642d62726467")


def _r(x, q=1e-4):
    return round(float(x) / q) * q


def object_fingerprint(ob):
    parts = [ob.type, ob.data.name if ob.data else "", ob.parent.name if ob.parent else ""]
    if ob.type == "MESH" and ob.data:
        me = ob.data
        parts += [str(len(me.vertices)), str(len(me.polygons))]
        if len(me.vertices):
            xs = [v.co for v in me.vertices]
            lo = [min(c[i] for c in xs) for i in range(3)]
            hi = [max(c[i] for c in xs) for i in range(3)]
            parts += [f"{_r(v):.4f}" for v in lo + hi]
    elif ob.type == "ARMATURE" and ob.data:
        parts.append(str(len(ob.data.bones)))
        parts += sorted(b.name for b in ob.data.bones)[:64]
    return hashlib.sha1("|".join(parts).encode()).hexdigest()[:16]


def bone_fingerprint(bone, k=1.0):
    h, t = bone.head_local, bone.tail_local
    vals = [f"{_r(c * k):.4f}" for c in (h.x, h.y, h.z, t.x, t.y, t.z)]
    return hashlib.sha1("|".join([bone.parent.name if bone.parent else ""] + vals)
                        .encode()).hexdigest()[:16]


def id_entry(idb):
    uid = idb.get(UID_KEY) if hasattr(idb, "get") else None
    return {"uid": str(uid) if uid else None,
            "uid_source": "custom_prop" if uid else "fingerprint",
            "fingerprint": object_fingerprint(idb) if isinstance(idb, bpy.types.Object) else None}


def cmd_stamp(args):
    check_args(args, optional={"scope": ("objects", "armatures", "all")})
    scope = args.get("scope", "objects")
    sc = bpy.context.scene
    obs = sorted(sc.objects, key=lambda o: o.name)
    if scope == "armatures":
        obs = [o for o in obs if o.type == "ARMATURE"]
    targets = [("objects", o) for o in obs]
    if scope == "all":
        targets += [("actions", a) for a in sorted(bpy.data.actions, key=lambda a: a.name)]
    todo = [(c, o) for c, o in targets if UID_KEY not in o]
    seed = bpy.data.filepath or "unsaved"
    push_id = "ids_" + hashlib.sha256(
        ("|".join([seed, scope] + [f"{c}:{o.name_full}" for c, o in todo])).encode()
    ).hexdigest()[:12]
    if not todo:
        return {"push_id": None, "stamped": 0, "already": len(targets)}
    rec = revert.Record(push_id, "ids.stamp", {"scope": scope})
    for coll, o in todo:
        o[UID_KEY] = str(uuid.uuid5(_NS, f"{seed}|{coll}|{o.name_full}"))
        rec.op("idprop", coll=coll, name=o.name, key=UID_KEY, existed=False, old=None)
    rec.commit()
    return {"push_id": push_id, "stamped": len(todo), "already": len(targets) - len(todo)}


def cmd_lookup(args):
    check_args(args, required={"uid": "str"})
    for o in bpy.data.objects:
        if str(o.get(UID_KEY, "")) == args["uid"]:
            return {"object": o.name}
    raise BridgeError("NOT_FOUND", "no object carries that forma_uid")


COMMANDS = {"ids.stamp": cmd_stamp, "ids.lookup": cmd_lookup}
