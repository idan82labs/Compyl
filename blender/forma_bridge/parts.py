# SPDX-License-Identifier: GPL-3.0-or-later
"""parts.push: import a GLB of new parts (e.g. modelled in Forma) as new objects.

The parts land in a new collection ``FORMA_parts_<hash>``; glTF metres are converted to
scene units (``1 / scale_length``) on the top-level objects' transforms (the importer runs
with ``scale_length`` 1, because importer versions differ in whether they apply it). Every datablock the importer created is recorded, so
``undo.revert`` removes exactly those. Re-pushing the same GLB with the same arguments is
a no-op."""

import hashlib
import json

import bpy
from mathutils import Matrix

from . import compat, revert
from .core import CTX, BridgeError, check_args, sha256_file
from .pull import unit_frame

_COLLS = ("objects", "meshes", "materials", "images", "collections", "actions", "armatures",
          "cameras", "lights", "textures", "node_groups")


def _snapshot():
    return {c: {i.name for i in getattr(bpy.data, c)} for c in _COLLS}


def cmd_parts_push(args):
    check_args(args, required={"glb": "str"}, optional={"collection": "str"})
    path = CTX.jail.read_path(args["glb"], "glb")
    if not path.lower().endswith((".glb", ".gltf")):
        raise BridgeError("BAD_ARGS", "glb must be a .glb or .gltf file")
    sha = sha256_file(path)
    push_id = "pt_" + hashlib.sha256((sha + json.dumps(args, sort_keys=True)).encode()
                                     ).hexdigest()[:12]
    old = revert.find_push(push_id)
    if old is not None:
        out = dict(old["meta"])
        out["idempotent"] = True
        return out
    sc = bpy.context.scene
    k = unit_frame(sc)["bu_to_m"]
    cname = args.get("collection") or f"FORMA_parts_{push_id[3:11]}"
    if bpy.data.collections.get(cname) is not None:
        raise BridgeError("NAME_CONFLICT", f"collection {cname!r} already exists")
    rec = revert.Record(push_id, "parts.push", {})
    before = _snapshot()
    try:
        # Some importer versions convert to scene units themselves, others do not: import
        # with scale_length 1 (restored right after) and apply the unit scale here.
        us = sc.unit_settings
        old_scale = us.scale_length
        try:
            us.scale_length = 1.0
            compat.import_gltf(path)
        except RuntimeError as e:
            raise BridgeError("IMPORT_FAILED", f"glTF import failed: {e}"[:300])
        finally:
            us.scale_length = old_scale
        after = _snapshot()
        created = {c: sorted(after[c] - before[c]) for c in _COLLS}
        for c in _COLLS:
            for n in created[c]:
                rec.created(c, n)
        coll = bpy.data.collections.new(cname)
        sc.collection.children.link(coll)
        rec.created("collections", coll.name)
        new_objs = [bpy.data.objects[n] for n in created["objects"]]
        S = Matrix.Scale(1.0 / k, 4) if k != 1.0 else None
        for ob in new_objs:
            for c in list(ob.users_collection):
                c.objects.unlink(ob)
            coll.objects.link(ob)
        for ob in new_objs:
            if S is not None and (ob.parent is None or ob.parent.name not in created["objects"]):
                ob.matrix_world = S @ ob.matrix_world
        data = {"push_id": push_id, "collection": coll.name, "glb_sha256": sha,
                "objects": [o.name for o in new_objs],
                "created": {c: v for c, v in created.items() if v}, "idempotent": False}
    except BaseException:
        revert.rollback(rec)
        raise
    rec.meta = dict(data)
    rec.commit()
    return data


COMMANDS = {"parts.push": cmd_parts_push}
