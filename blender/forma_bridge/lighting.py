# SPDX-License-Identifier: GPL-3.0-or-later
"""Lighting rigs (R7 §10.2): ``lighting.apply {rig, subject, intensity:"auto"|k, user_lights?}``.

Rigs are placed relative to the subject height H and the active camera direction. New
lights live in a ``FORMA_lights`` collection; a ``FORMA_world`` world is created and
assigned (the user's world is kept, not edited). User lights are never deleted; with
``user_lights:"hide"`` they are hidden in renders, recorded for revert.

Energies are set so that a diffuse surface of albedo 0.5 facing the key light renders
near 0.18 scene-linear at exposure 0 (calibrated against Cycles here: a white Lambert
surface renders P/(pi^2 d^2) under an area light of power P at distance d, S/pi under a sun
of strength S). Auto-exposure on a proof frame then refines the result.
"""

import math

import bpy
import numpy as np
from mathutils import Vector

from . import shotcheck
from .fixes import KnowhowError, Push, latest_push, revert

RIGS = ("three_point", "studio_soft", "overcast", "keep")
TARGET = 0.18
ALBEDO = 0.5

# (name, azimuth from camera deg, elevation deg, distance xH, size xH, irradiance share)
_LAYOUT = {
    "three_point": [
        ("key", 45, 35, 2.0, 0.5, 1.0),
        ("fill", -50, 15, 2.5, 1.0, 0.4),
        ("rim", 160, 45, 2.0, 0.5, 0.75),
    ],
    "studio_soft": [
        ("soft_a", 60, 30, 2.5, 2.0, 0.55),
        ("soft_b", -60, 30, 2.5, 2.0, 0.45),
        ("top", 0, 90, 2.0, 2.0, 0.3),
    ],
}
_WORLD = {
    "three_point": ((0.5, 0.5, 0.5), 0.06),
    "studio_soft": ((0.8, 0.8, 0.8), 0.1),
    "overcast": ((0.6, 0.7, 0.85), 0.25),
}


# --------------------------------------------------------------------------------------
# compat helpers (version-dependent access; move to compat.py at merge)
# --------------------------------------------------------------------------------------


def _new_world(name, color, strength):
    w = bpy.data.worlds.new(name)
    try:
        w.use_nodes = True  # deprecated (always on) in newer versions
    except (AttributeError, TypeError):
        pass
    nt = getattr(w, "node_tree", None)
    bg = None
    if nt is not None:
        bg = next((n for n in nt.nodes if n.type == "BACKGROUND"), None)
        if bg is None:
            bg = nt.nodes.new("ShaderNodeBackground")
            out = next((n for n in nt.nodes if n.type == "OUTPUT_WORLD"), None) or nt.nodes.new(
                "ShaderNodeOutputWorld"
            )
            nt.links.new(bg.outputs[0], out.inputs[0])
    if bg is not None:
        bg.inputs[0].default_value = (color[0], color[1], color[2], 1.0)
        bg.inputs[1].default_value = strength
    w.color = tuple(c * strength for c in color)
    return w


def _set_shadow_catcher(ob):
    if hasattr(ob, "is_shadow_catcher"):  # Cycles, 3.0+
        ob.is_shadow_catcher = True


def _sun_angle(ld, rad):
    if hasattr(ld, "angle"):
        ld.angle = rad


# --------------------------------------------------------------------------------------


def _aim(ob, target):
    d = Vector(target) - ob.location
    ob.rotation_mode = "QUATERNION"
    ob.rotation_quaternion = d.to_track_quat("-Z", "Y")


def _camera_azimuth(scene, centre, subj):
    cam = scene.camera
    if cam is not None:
        v = np.array(cam.matrix_world.translation) - centre
    else:
        ob = subj.armature or subj.objects[0]
        f = ob.matrix_world.to_3x3() @ Vector((0, -1, 0))
        v = np.array(f)
    return math.atan2(v[1], v[0])


def apply_rig(args):
    scene = bpy.context.scene
    rig = args.get("rig", "three_point")
    if rig not in RIGS:
        raise KnowhowError("BAD_ARGS", f"rig must be one of {', '.join(RIGS)}")
    if rig == "keep":
        return {
            "push_id": None,
            "rig": "keep",
            "lights": [o.name for o in scene.objects if o.type == "LIGHT"],
            "note": "user lights untouched; run render.proof apply_exposure:true",
        }
    spec = args.get("subject") or shotcheck.auto_subject(scene)
    if not spec:
        raise KnowhowError("SUBJECT_REQUIRED", "subject is required")
    subj = shotcheck.Subject(spec)
    k = args.get("intensity", "auto")
    mult = 1.0 if k in (None, "auto") else float(k)
    warnings = []

    replaced = None
    prev = latest_push("lighting", scene)
    if (
        prev is not None
        and args.get("replace_previous", True)
        and bpy.data.collections.get(prev["meta"].get("collection", "")) is not None
    ):
        _d, w = revert(prev["push_id"], scene)
        replaced = prev["push_id"]
        warnings += w

    mid = (scene.frame_start + scene.frame_end) // 2
    f0 = scene.frame_current
    pts = shotcheck.subject_points(subj, scene, mid, cap=400)
    scene.frame_set(f0)
    top, bot = float(pts[:, 2].max()), float(pts[:, 2].min())
    H = max(top - bot, 0.05)
    centre = pts.mean(axis=0)
    target = np.array([centre[0], centre[1], bot + 0.6 * H])
    az0 = _camera_azimuth(scene, centre, subj)

    push = Push("lighting", {"rig": rig, "subject": spec})
    coll = bpy.data.collections.new("FORMA_lights")
    scene.collection.children.link(coll)
    push.created(coll)
    push.meta["collection"] = coll.name
    made = []

    def add_light(name, kind):
        ld = bpy.data.lights.new(f"FORMA_{name}", kind)
        ob = bpy.data.objects.new(f"FORMA_{name}", ld)
        coll.objects.link(ob)
        push.created(ob)
        push.created(ld)
        made.append(ob)
        return ob, ld

    if rig in _LAYOUT:
        for name, az, el, dist, size, share in _LAYOUT[rig]:
            ob, ld = add_light(name, "AREA")
            d = dist * H
            a, e = az0 + math.radians(az), math.radians(el)
            if el >= 89:
                pos = np.array([target[0], target[1], top + d])
            else:
                pos = target + d * np.array(
                    [math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)]
                )
            ob.location = Vector(pos.tolist())
            _aim(ob, target)
            ld.size = size * H
            r = float(np.linalg.norm(pos - target))
            # pixel(white) = P / (pi^2 r^2)  ->  P = share * TARGET/ALBEDO * pi^2 r^2
            ld.energy = mult * share * (TARGET / ALBEDO) * math.pi**2 * r * r
    else:  # overcast
        ob, ld = add_light("sun", "SUN")
        a, e = az0 + math.radians(30), math.radians(55)
        ob.location = Vector(
            (
                target
                + 3
                * H
                * np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
            ).tolist()
        )
        _aim(ob, target)
        _sun_angle(ld, math.radians(15))
        # pixel(white) = S cos(theta) / pi on a surface at ~45 deg to the sun
        ld.energy = mult * 0.12 / ALBEDO * math.pi / 0.7

    col, strength = _WORLD[rig]
    world = _new_world("FORMA_world", col, strength * mult)
    push.created(world)
    push.set(scene, "world", world)

    if scene.render.film_transparent:
        me = bpy.data.meshes.new("FORMA_shadow_catcher")
        s = 5 * H
        me.from_pydata([(-s, -s, 0), (s, -s, 0), (s, s, 0), (-s, s, 0)], [], [(0, 1, 2, 3)])
        sc_ob = bpy.data.objects.new("FORMA_shadow_catcher", me)
        sc_ob.location = (centre[0], centre[1], bot)
        coll.objects.link(sc_ob)
        _set_shadow_catcher(sc_ob)
        push.created(sc_ob)
        push.created(me)

    hidden = []
    if args.get("user_lights", "keep") == "hide":
        for ob in scene.objects:
            if ob.type == "LIGHT" and ob not in made and not ob.hide_render:
                push.set(ob, "hide_render", True)
                hidden.append(ob.name)
    elif any(o.type == "LIGHT" and o not in made and not o.hide_render for o in scene.objects):
        warnings.append(
            {
                "code": "USER_LIGHTS_KEPT",
                "msg": "user lights still on; add user_lights:'hide' to isolate rig",
            }
        )

    pid = push.commit()
    return {
        "push_id": pid,
        "rig": rig,
        "replaced": replaced,
        "subject_height_m": round(H, 3),
        "lights": [
            {
                "name": o.name,
                "type": o.data.type,
                "energy": round(o.data.energy, 2),
                "size": round(getattr(o.data, "size", 0.0), 3),
                "location": [round(c, 3) for c in o.location],
            }
            for o in made
        ],
        "world": world.name,
        "hidden_user_lights": hidden,
        "warnings": warnings,
    }


COMMANDS = {"lighting.apply": apply_rig}
