# SPDX-License-Identifier: GPL-3.0-or-later
"""Shared write path for motion.push and physics.push: a new hashed Action, bulk F-curve
writes in each channel's own rotation mode, and a strip on a ``FORMA`` NLA track.

Nothing here touches the user's actions, strips or tracks. All created datablocks and every
changed flag go into the push's revert record."""

import re

import numpy as np

import bpy
from mathutils import Quaternion

from . import compat
from .core import CTX, BridgeError
from .xform import quat_continuity

TRACK = "FORMA"


def safe_name(*parts, h8):
    """Datablock names are limited to 63 bytes: keep the hash, shorten the rest."""
    base = "_".join(re.sub(r"[^\w.\-:]", "_", p)[:22] for p in parts if p)
    return f"FX_{base}_{h8}"[:63]


def ensure_new_name(coll, name):
    if getattr(bpy.data, coll).get(name) is not None:
        raise BridgeError("NAME_CONFLICT", f"a datablock named {name!r} already exists but is "
                          "not in this file's revert log", fix="rename or remove it, then retry")


def new_action(rec, name, owner, meta):
    ensure_new_name("actions", name)
    act, slot = compat.new_action(name, owner)
    rec.created("actions", act.name)
    act["forma"] = meta
    return act, slot


def rotation_channels(mode, q):
    """q[F,4] (continuous signs) -> (rna property, values[F,n]) in the channel's own mode."""
    if mode == "QUATERNION":
        return "rotation_quaternion", q
    if mode == "AXIS_ANGLE":
        out = np.zeros((len(q), 4))
        prev_axis = np.array([0.0, 1.0, 0.0])
        for f, qq in enumerate(q):
            w = float(np.clip(qq[0], -1.0, 1.0))
            ang = 2.0 * np.arccos(w)
            s = np.sqrt(max(0.0, 1.0 - w * w))
            axis = qq[1:] / s if s > 1e-9 else prev_axis
            prev_axis = axis
            out[f] = (ang, axis[0], axis[1], axis[2])
        return "rotation_axis_angle", out
    out = np.zeros((len(q), 3))
    prev = None
    for f, qq in enumerate(q):
        e = Quaternion(qq).to_euler(mode, prev) if prev is not None else \
            Quaternion(qq).to_euler(mode)
        prev = e
        out[f] = tuple(e)
    return "rotation_euler", out


def write_channel(act, cb, path, values, frames, group):
    """values[F, n]; constant channels get a single key."""
    values = np.asarray(values, dtype=np.float64)
    fr = np.asarray(frames, dtype=np.float64)
    n = 0
    for i in range(values.shape[1]):
        col = values[:, i]
        fc = compat.ensure_fcurve(act, cb, path, i, group)
        if np.all(col == col[0]):
            compat.write_keys(fc, fr[:1], col[:1])
        else:
            compat.write_keys(fc, fr, col)
        n += 1
    return n


def write_transform(act, cb, prefix, rotation_mode, frames, loc=None, q=None, scale=None,
                    group=None):
    """Write location/rotation/scale channels under ``prefix`` ('' for objects or
    'pose.bones["x"].'). q is [F,4] (w,x,y,z)."""
    n = 0
    if loc is not None:
        n += write_channel(act, cb, prefix + "location", loc, frames, group)
    if q is not None:
        q = quat_continuity(q)
        prop, vals = rotation_channels(rotation_mode, q)
        n += write_channel(act, cb, prefix + prop, vals, frames, group)
    if scale is not None:
        n += write_channel(act, cb, prefix + "scale", scale, frames, group)
    return n


def keyed_paths(act):
    return {(fc.data_path, fc.array_index) for _s, fc in compat.iter_action_fcurves(act)}


def _active_action_paths(ad):
    act = ad.action
    if act is None:
        return set()
    ident = compat.active_slot_identifier(ad)
    out = set()
    for s, fc in compat.iter_action_fcurves(act):
        if ident is None or s is None or s == ident:
            out.add(fc.data_path)
    return out


def place_strip(rec, owner, act, slot, strip_name, frames, mode):
    """Put ``act`` on a FORMA track of ``owner`` without touching other tracks.

    mode 'nla': never solo; 'solo': always solo our track; 'auto': solo only when the
    user's active action animates a channel we key (it would override our strip)."""
    ad = owner.animation_data
    if ad is None:
        ad = owner.animation_data_create()
        rec.container("anim_data", object=owner.name)
    f0, f1 = int(frames[0]), int(frames[-1])
    track = None
    top = ad.nla_tracks[-1] if len(ad.nla_tracks) else None
    # Only the topmost track may be reused, and only if it is ours and has room, so our
    # strip always evaluates above every user track.
    if top is not None and (top.name == TRACK or top.name.startswith(TRACK + ".")):
        if all(s.frame_end < f0 or s.frame_start > max(f1, f0 + 1) for s in top.strips):
            track = top
    if track is None:
        track = ad.nla_tracks.new()
        track.name = TRACK
        rec.container("nla_track", object=owner.name, track=track.name)
    strip = compat.new_strip(track, strip_name, f0, act, slot)
    strip.blend_type = "REPLACE"
    strip.extrapolation = "NOTHING"
    strip.influence = 1.0
    rec.op("nla_strip_created", object=owner.name, track=track.name, strip=strip.name)
    if not ad.use_nla:
        rec.op("use_nla", object=owner.name, old=False)
        ad.use_nla = True
    ours = {p for p, _i in keyed_paths(act)}
    overridden = sorted(ours & _active_action_paths(ad))
    solo = mode == "solo" or (mode == "auto" and bool(overridden))
    if solo and not track.is_solo:
        rec.op("track_solo", object=owner.name, track=track.name, old=False)
        track.is_solo = True
    if overridden and not solo:
        CTX.warn("NLA_ACTIVE_ACTION_OVERRIDES", "the active action animates channels this "
                 "push keys and evaluates above the NLA; use mode='solo' or 'auto'",
                 subject=owner.name, channels=overridden[:10])
    if solo:
        CTX.warn("FORMA_TRACK_SOLO", "the FORMA track is solo: the active action and other "
                 "NLA tracks of this object are not evaluated", subject=owner.name)
    return {"track": track.name, "strip": strip.name, "solo": bool(track.is_solo),
            "frame_start": float(strip.frame_start), "frame_end": float(strip.frame_end)}
