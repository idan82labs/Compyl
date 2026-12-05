# SPDX-License-Identifier: GPL-3.0-or-later
"""physics.push: rigid-body trajectories from a bake package become object keyframes.

Each object gets a new hashed Action on a ``FORMA`` NLA track (same non-destructive rules
as motion.push). Package matrices are rigid ``world_from_local`` poses in metres; the
object's own scale is kept. Rigid bodies are then made to follow the keys per
``rb_policy``:

* ``kinematic`` (default): ``rigid_body.kinematic = True`` (Blender's "Animated").
* ``remove``: unlink the object from the rigid-body world collection.
* ``disable_world``: ``scene.rigidbody_world.enabled = False``.
* ``keep``: change nothing (warns when an active body would fight the keys).

Every change is recorded for ``undo.revert``. The evaluated world matrices are read back
over the pushed frames: ``fidelity = {max_rot_deg, max_pos_mm}``."""

import hashlib
import json
import time

import numpy as np

import bpy

from . import animwrite, bakeio, revert
from .core import CTX, BridgeError, check_args
from .pull import unit_frame
from .xform import decompose, mat3_to_quat, normalize_rot, np44, rot_angle_deg


def _has_deltas(ob):
    return (any(abs(x) > 0 for x in ob.delta_location)
            or any(abs(x) > 0 for x in ob.delta_rotation_euler)
            or any(abs(x - y) > 0 for x, y in zip(ob.delta_rotation_quaternion, (1, 0, 0, 0)))
            or any(abs(x - 1) > 0 for x in ob.delta_scale))


def _is_animated(ob):
    ad = ob.animation_data
    return bool(ad and (ad.action or len(ad.nla_tracks) or len(ad.drivers)))


def cmd_physics_push(args):
    check_args(args, required={"bake": "str"},
               optional={"rb_policy": ("kinematic", "remove", "disable_world", "keep"),
                         "objects": "strlist", "mode": ("auto", "nla", "solo"),
                         "frame_offset": "int", "verify": "bool", "take": "str"})
    t0 = time.perf_counter()
    pkg = bakeio.load(CTX.jail.read_path(args["bake"], "bake"))
    tr = pkg.objects
    if tr is None:
        raise BridgeError("BAKE_INVALID", "the package has no object trajectories")
    names = tr.names if not args.get("objects") else [n for n in tr.names if n in args["objects"]]
    sc = bpy.context.scene
    missing = [n for n in names if n not in sc.objects]
    if missing:
        raise BridgeError("NOT_FOUND", "objects not in the scene", missing=missing[:20])
    key_args = {k: v for k, v in args.items() if k not in ("verify", "bake")}
    push_id = "pp_" + hashlib.sha256((pkg.sha256 + json.dumps(key_args, sort_keys=True))
                                     .encode()).hexdigest()[:12]
    old = revert.find_push(push_id)
    if old is not None:
        out = dict(old["meta"])
        out["idempotent"] = True
        return out
    k = unit_frame(sc)["bu_to_m"]
    off = int(args.get("frame_offset", 0))
    frames = [f + off for f in tr.frames]
    nf = len(frames)
    policy = args.get("rb_policy", "kinematic")
    rbw = sc.rigidbody_world
    rec = revert.Record(push_id, "physics.push", {})
    results = []
    targets = {}
    try:
        if rbw is not None and rbw.point_cache.is_baked:
            CTX.warn("RB_CACHE_BAKED_CONFLICT", "the rigid-body cache is baked; free it so the "
                     "pushed keys are what renders")
        if policy == "disable_world" and rbw is not None and rbw.enabled:
            rec.op("rbw_enabled", old=True)
            rbw.enabled = False
        for name in names:
            ob = sc.objects[name]
            i = tr.names.index(name)
            if _has_deltas(ob):
                raise BridgeError("UNSUPPORTED", "objects with delta transforms are not supported",
                                  subject=name)
            if len(ob.constraints):
                CTX.warn("OBJECT_CONSTRAINTS_PRESENT", "object constraints act on top of the "
                         "pushed keys", subject=name)
            W = np.array(tr.matrices[:, i], dtype=np.float64)  # [F,4,4] metres, rigid
            _t, _R, sw = decompose(np44(ob.matrix_world))
            Wbu = W.copy()
            Wbu[:, :3, 3] /= k
            Wbu[:, :3, :3] = Wbu[:, :3, :3] * sw[None, None, :]
            if ob.parent is not None:
                if _is_animated(ob.parent):
                    CTX.warn("PARENT_ANIMATED", "parent is animated; keys assume its current "
                             "pose", subject=name)
                Pw = np44(ob.parent.matrix_world) @ np44(ob.matrix_parent_inverse)
                if ob.parent_type == "BONE":
                    raise BridgeError("UNSUPPORTED", "bone-parented objects are not supported",
                                      subject=name)
                Wbu = np.linalg.inv(Pw) @ Wbu
            locs, quats, scls = [], [], []
            for M in Wbu:
                t, R, s = decompose(M)
                locs.append(t)
                quats.append(mat3_to_quat(R))
                scls.append(s)
            h8 = hashlib.sha256((push_id + "|" + name).encode()).hexdigest()[:8]
            take = args.get("take") or "physics"
            act, slot = animwrite.new_action(rec, animwrite.safe_name(name, take, h8=h8), ob,
                                             json.dumps({"push_id": push_id,
                                                         "bake_sha256": pkg.sha256,
                                                         "engine": pkg.provenance.get("engine"),
                                                         "seed": pkg.provenance.get("seed")}))
            cb = animwrite.compat.channelbag(act, slot)
            n = animwrite.write_transform(act, cb, "", ob.rotation_mode, frames,
                                          loc=np.array(locs), q=np.array(quats),
                                          scale=np.array(scls), group="Object Transforms")
            nla = animwrite.place_strip(rec, ob, act, slot, take, frames,
                                        args.get("mode", "auto"))
            rb = ob.rigid_body
            rb_info = None
            if rb is not None:
                rb_info = {"type": rb.type, "kinematic_before": bool(rb.kinematic)}
                if policy == "kinematic" and not rb.kinematic:
                    rec.op("rb_kinematic", object=name, old=False)
                    rb.kinematic = True
                elif policy == "remove" and rbw is not None and rbw.collection is not None \
                        and name in rbw.collection.objects:
                    rec.op("rb_unlinked", object=name, collection=rbw.collection.name)
                    rbw.collection.objects.unlink(ob)
                elif policy == "keep" and rb.type == "ACTIVE" and not rb.kinematic:
                    CTX.warn("RB_ACTIVE_FIGHTS_KEYS", "active rigid body is not kinematic; the "
                             "simulation overrides the keys", subject=name)
            res = {"object": name, "action": act.name, "n_fcurves": n, "rigid_body": rb_info}
            res.update(nla)
            results.append(res)
            targets[name] = W
        data = {"push_id": push_id, "bake_sha256": pkg.sha256, "rb_policy": policy,
                "frames": [frames[0], frames[-1]], "n_objects": len(results),
                "results": results, "idempotent": False}
        if args.get("verify", True):
            data["fidelity"] = _read_back(sc, names, targets, frames, k)
    except BaseException:
        revert.rollback(rec)
        raise
    rec.meta = dict(data)
    rec.commit()
    data["push_s"] = round(time.perf_counter() - t0, 4)
    return data


def _read_back(sc, names, targets, frames, k):
    f_orig = sc.frame_current
    got = np.zeros((len(frames), len(names), 4, 4))
    try:
        for fi, f in enumerate(frames):
            sc.frame_set(int(f))
            for oi, n in enumerate(names):
                got[fi, oi] = np44(sc.objects[n].matrix_world)
    finally:
        sc.frame_set(f_orig)
    want = np.stack([targets[n] for n in names], axis=1)
    pos = np.linalg.norm(got[..., :3, 3] * k - want[..., :3, 3], axis=-1) * 1000.0
    rot = rot_angle_deg(normalize_rot(got), normalize_rot(want))
    return {"max_rot_deg": float(rot.max()), "max_pos_mm": float(pos.max()),
            "n_objects": len(names), "n_frames": len(frames), "space": "world"}


COMMANDS = {"physics.push": cmd_physics_push}
