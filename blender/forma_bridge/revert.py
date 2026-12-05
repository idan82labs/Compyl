# SPDX-License-Identifier: GPL-3.0-or-later
"""Revert log. Every push records what it created and every property it changed (with the
old value) in the scene custom property ``forma_pushes`` (a JSON string), so
``undo.revert(push_id)`` restores the prior state deterministically, also after the file
was saved and reopened.

Ops form a closed vocabulary: the log is data, never code. Shared containers (the
``FORMA`` NLA tracks, the ``FORMA`` collection, animation data we had to create) are kept
in a separate list and removed by a sweep once they are empty.
"""

import json

import bpy

from .core import CTX, BridgeError, check_args

LOG_KEY = "forma_pushes"
# CONTRACT CHANGE (G2): other modules register undo handlers for their own ops here
# (``transform.py``: obj_transform, parent_inverse, delta_location, pose_channels,
# frame_range). Handlers take the recorded op dict and return whether something was undone.
EXTRA_UNDO = {}
_ID_COLLECTIONS = ("actions", "objects", "armatures", "meshes", "materials", "collections",
                   "images", "cameras", "lights", "textures", "node_groups", "curves")


def _scene():
    return bpy.context.scene


def load_log():
    raw = _scene().get(LOG_KEY)
    if not raw:
        return {"version": 1, "pushes": [], "containers": []}
    try:
        log = json.loads(str(raw))
    except ValueError:
        raise BridgeError("REVERT_LOG_CORRUPT", "scene revert log is not valid JSON")
    log.setdefault("pushes", [])
    log.setdefault("containers", [])
    return log


def save_log(log):
    sc = _scene()
    if not log["pushes"] and not log["containers"]:
        if LOG_KEY in sc:
            del sc[LOG_KEY]
        return
    sc[LOG_KEY] = json.dumps(log, separators=(",", ":"), sort_keys=True)


def find_push(push_id):
    for p in load_log()["pushes"]:
        if p["push_id"] == push_id:
            return p
    return None


class Record:
    """Collects the ops of one push. Nothing is persisted until ``commit``."""

    def __init__(self, push_id, kind, meta=None):
        self.push_id = push_id
        self.kind = kind
        self.meta = dict(meta or {})
        self.ops = []
        self.containers = []

    def created(self, coll, name):
        if coll not in _ID_COLLECTIONS:
            raise ValueError(coll)
        self.ops.append({"op": "created", "coll": coll, "name": name})

    def op(self, op, **fields):
        d = {"op": op}
        d.update(fields)
        self.ops.append(d)

    def container(self, kind, **fields):
        d = {"kind": kind}
        d.update(fields)
        self.containers.append(d)

    def commit(self):
        log = load_log()
        log["pushes"] = [p for p in log["pushes"] if p["push_id"] != self.push_id]
        log["pushes"].append({"push_id": self.push_id, "kind": self.kind, "meta": self.meta,
                              "ops": self.ops})
        for c in self.containers:
            if c not in log["containers"]:
                log["containers"].append(c)
        save_log(log)


# --------------------------------------------------------------------------------------
# Undo
# --------------------------------------------------------------------------------------

def _obj(name):
    ob = bpy.data.objects.get(name)
    if ob is None:
        CTX.warn("REVERT_SUBJECT_MISSING", f"object {name!r} no longer exists")
    return ob


def _remove_id(coll, name):
    c = getattr(bpy.data, coll)
    idb = c.get(name)
    if idb is None:
        return False
    if coll == "objects":
        c.remove(idb, do_unlink=True)
    else:
        c.remove(idb)
    return True


def _undo_op(o):
    kind = o["op"]
    if kind == "created":
        return _remove_id(o["coll"], o["name"])
    if kind == "nla_strip_created":
        ob = _obj(o["object"])
        ad = ob.animation_data if ob else None
        tr = ad.nla_tracks.get(o["track"]) if ad else None
        st = tr.strips.get(o["strip"]) if tr else None
        if st is not None:
            tr.strips.remove(st)
            return True
        return False
    if kind == "track_solo":
        ob = _obj(o["object"])
        ad = ob.animation_data if ob else None
        tr = ad.nla_tracks.get(o["track"]) if ad else None
        if tr is not None:
            tr.is_solo = o["old"]
        return True
    if kind == "use_nla":
        ob = _obj(o["object"])
        if ob and ob.animation_data:
            ob.animation_data.use_nla = o["old"]
        return True
    if kind == "rb_kinematic":
        ob = _obj(o["object"])
        if ob and ob.rigid_body:
            ob.rigid_body.kinematic = o["old"]
        return True
    if kind == "rb_unlinked":
        ob = _obj(o["object"])
        coll = bpy.data.collections.get(o["collection"])
        if ob and coll and ob.name not in coll.objects:
            coll.objects.link(ob)
        return True
    if kind == "rbw_enabled":
        rbw = _scene().rigidbody_world
        if rbw:
            rbw.enabled = o["old"]
        return True
    if kind == "modifier_object":
        ob = _obj(o["object"])
        md = ob.modifiers.get(o["modifier"]) if ob else None
        if md is not None:
            md.object = bpy.data.objects.get(o["old"]) if o["old"] else None
        return True
    if kind == "markers_created":
        sc = _scene()
        for name, frame in o["markers"]:
            for m in list(sc.timeline_markers):
                if m.name == name and m.frame == frame:
                    sc.timeline_markers.remove(m)
                    break
        return True
    if kind == "idprop":
        coll = getattr(bpy.data, o["coll"]) if o["coll"] in _ID_COLLECTIONS else None
        idb = coll.get(o["name"]) if coll else None
        if idb is not None:
            if o.get("existed"):
                idb[o["key"]] = o["old"]
            elif o["key"] in idb:
                del idb[o["key"]]
        return True
    if kind == "object_linked":
        coll = bpy.data.collections.get(o["collection"])
        ob = bpy.data.objects.get(o["object"])
        if coll and ob and ob.name in coll.objects:
            coll.objects.unlink(ob)
        return True
    handler = EXTRA_UNDO.get(kind)
    if handler is not None:
        return handler(o)
    raise BridgeError("REVERT_LOG_CORRUPT", f"unknown revert op {kind!r}")


def sweep_containers(log):
    """Remove FORMA containers that no push uses any more."""
    keep = []
    for c in reversed(log["containers"]):
        removed = False
        if c["kind"] == "nla_track":
            ob = bpy.data.objects.get(c["object"])
            ad = ob.animation_data if ob else None
            tr = ad.nla_tracks.get(c["track"]) if ad else None
            if tr is None:
                removed = True
            elif len(tr.strips) == 0:
                if tr.is_solo:
                    tr.is_solo = False
                ad.nla_tracks.remove(tr)
                removed = True
        elif c["kind"] == "anim_data":
            ob = bpy.data.objects.get(c["object"])
            ad = ob.animation_data if ob else None
            if ad is None:
                removed = True
            elif (len(ad.nla_tracks) == 0 and ad.action is None and len(ad.drivers) == 0):
                ob.animation_data_clear()
                removed = True
        elif c["kind"] == "collection":
            coll = bpy.data.collections.get(c["name"])
            if coll is None:
                removed = True
            elif len(coll.objects) == 0 and len(coll.children) == 0:
                bpy.data.collections.remove(coll)
                removed = True
        if not removed:
            keep.append(c)
    log["containers"] = list(reversed(keep))


def _sync_view_layers():
    """Removing objects leaves stale (None) view-layer entries until the layers resync."""
    for sc in bpy.data.scenes:
        for vl in sc.view_layers:
            vl.update()


def rollback(rec):
    """Undo a push that failed half-way (its record was never committed)."""
    for o in reversed(rec.ops):
        try:
            _undo_op(o)
        except Exception:  # best effort; report but keep going
            CTX.warn("ROLLBACK_STEP_FAILED", op=o.get("op"))
    log = load_log()
    for c in rec.containers:
        if c not in log["containers"]:
            log["containers"].append(c)
    sweep_containers(log)
    save_log(log)
    _sync_view_layers()


def revert(push_id):
    log = load_log()
    rec = next((p for p in log["pushes"] if p["push_id"] == push_id), None)
    if rec is None:
        raise BridgeError("NOT_FOUND", f"no push {push_id!r} in this scene's revert log",
                          known=[p["push_id"] for p in log["pushes"]])
    later = log["pushes"][log["pushes"].index(rec) + 1:]
    if later:
        CTX.warn("REVERT_OUT_OF_ORDER", "later pushes exist; reverting restores this push's "
                 "recorded values", later=[p["push_id"] for p in later])
    n = 0
    for o in reversed(rec["ops"]):
        if _undo_op(o):
            n += 1
    log["pushes"] = [p for p in log["pushes"] if p["push_id"] != push_id]
    sweep_containers(log)
    save_log(log)
    _sync_view_layers()
    return {"reverted": push_id, "kind": rec["kind"], "ops_undone": n,
            "remaining_pushes": [p["push_id"] for p in log["pushes"]]}


def cmd_revert(args):
    check_args(args, required={"push_id": "str"})
    return revert(args["push_id"])


def cmd_list(args):
    check_args(args)
    log = load_log()
    return {"pushes": [{"push_id": p["push_id"], "kind": p["kind"], "meta": p["meta"]}
                       for p in log["pushes"]]}


COMMANDS = {"undo.revert": cmd_revert, "undo.list": cmd_list}
