# SPDX-License-Identifier: GPL-3.0-or-later
"""save: never overwrite the user's file unless explicitly asked.

* ``copy`` (default target ``<stem>.forma.vNNN.blend`` in the job directory): a full copy
  of the current state; the opened file stays the "current" file.
* ``side_library``: a ``.blend`` with only our datablocks (``bpy.data.libraries.write``),
  plus ``<path>.json`` describing how each pushed action is applied (object, slot, track,
  frame), so the user or a later add-on can append it into the original file.
* ``in_place``: only with ``allow_in_place: true``; Blender keeps a ``.blend1`` backup."""

import json
import os

import bpy

from . import compat, revert
from .core import CTX, BridgeError, check_args, sha256_file


def _default_copy_path():
    stem = os.path.splitext(os.path.basename(bpy.data.filepath or "untitled.blend"))[0]
    for n in range(1, 1000):
        p = os.path.join(CTX.jail.root, f"{stem}.forma.v{n:03d}.blend")
        if not os.path.exists(p):
            return p
    raise BridgeError("SAVE_FAILED", "no free copy file name")


def _target(args, default):
    p = CTX.jail.write_path(args["path"], "path") if args.get("path") else default()
    if not p.lower().endswith(".blend"):
        raise BridgeError("BAD_ARGS", "path must end in .blend")
    if CTX.blend_path and os.path.realpath(p) == os.path.realpath(CTX.blend_path):
        raise BridgeError("REFUSED_IN_PLACE", "path is the opened file; use mode 'in_place' "
                          "with allow_in_place")
    if os.path.exists(p) and not args.get("overwrite", False):
        raise BridgeError("EXISTS", "target exists; pass overwrite: true", path=CTX.jail.rel(p))
    os.makedirs(os.path.dirname(p), exist_ok=True)
    return p


def _side_library(args):
    log = revert.load_log()
    want = set(args.get("pushes") or [p["push_id"] for p in log["pushes"]])
    unknown = want - {p["push_id"] for p in log["pushes"]}
    if unknown:
        raise BridgeError("NOT_FOUND", "unknown push ids", push_ids=sorted(unknown))
    ids = []
    apply = []
    for p in log["pushes"]:
        if p["push_id"] not in want:
            continue
        for o in p["ops"]:
            if o["op"] == "created" and o["coll"] in ("actions", "objects", "collections"):
                idb = getattr(bpy.data, o["coll"]).get(o["name"])
                if idb is not None:
                    ids.append(idb)
            if o["op"] == "nla_strip_created":
                ob = bpy.data.objects.get(o["object"])
                tr = ob.animation_data.nla_tracks.get(o["track"]) if ob and ob.animation_data else None
                st = tr.strips.get(o["strip"]) if tr else None
                if st is not None:
                    apply.append({"push_id": p["push_id"], "object": o["object"],
                                  "action": st.action.name if st.action else None,
                                  "slot": compat.strip_slot_identifier(st),
                                  "track": tr.name, "strip": st.name,
                                  "frame_start": float(st.frame_start),
                                  "blend_type": st.blend_type, "solo": bool(tr.is_solo)})
            if o["op"] == "modifier_object":
                apply.append({"push_id": p["push_id"], "retarget_modifier": o["modifier"],
                              "object": o["object"], "from": o["old"]})
    if not ids:
        raise BridgeError("NOTHING_TO_SAVE", "no pushed datablocks to write")
    if any(isinstance(i, bpy.types.Object) and i.type == "ARMATURE" for i in ids):
        CTX.warn("SIDE_LIBRARY_PROXY", "proxy armatures reference the control rig; appending "
                 "them also needs the retarget steps listed in the sidecar")
    return ids, apply


def cmd_save(args):
    check_args(args, required={"mode": ("copy", "side_library", "in_place")},
               optional={"path": "str", "allow_in_place": "bool", "pushes": "strlist",
                         "overwrite": "bool"})
    mode = args["mode"]
    if mode == "in_place":
        if not args.get("allow_in_place", False):
            raise BridgeError("REFUSED_IN_PLACE", "in-place save needs allow_in_place: true",
                              fix="use mode 'copy' or 'side_library'")
        if not CTX.blend_path:
            raise BridgeError("NO_FILE", "no file was opened with scene.open")
        p = CTX.jail.write_path(CTX.blend_path, "opened file")
        compat.save_in_place(p)
    elif mode == "copy":
        p = _target(args, _default_copy_path)
        compat.save_copy(p)
    else:
        def default():
            stem = os.path.splitext(os.path.basename(bpy.data.filepath or "untitled"))[0]
            n = 1
            while os.path.exists(os.path.join(CTX.jail.root, f"{stem}.forma_lib.v{n:03d}.blend")):
                n += 1
            return os.path.join(CTX.jail.root, f"{stem}.forma_lib.v{n:03d}.blend")
        p = _target(args, default)
        ids, apply = _side_library(args)
        compat.libraries_write(p, ids)
        side = p + ".json"
        with open(side, "w") as f:
            json.dump({"schema": "forma.side_library/1", "library": os.path.basename(p),
                       "datablocks": sorted(f"{type(i).__name__}:{i.name}" for i in ids),
                       "apply": apply}, f, indent=1, sort_keys=True)
        CTX.artifact(side, "side_library_manifest")
    art = CTX.artifact(p, "blend_" + mode)
    return {"mode": mode, "path": art["path"], "sha256": art["sha256"],
            "bytes": os.path.getsize(p)}


COMMANDS = {"save": cmd_save}
