# SPDX-License-Identifier: GPL-3.0-or-later
"""scene.open / scene.summary / scene.pull.

``scene.pull`` writes ``<out>/scene.json`` plus ``<out>/buffers/*.bin`` following
docs/world/schema/scene_manifest.md (schema ``forma.scene/1``): Blender-native Z-up, all
lengths in metres, matrices row-major (column-vector convention). The output is a pure
function of the file contents and the arguments: two pulls of the same file are
byte-identical (there are no timestamps or random ids in it).
"""

import hashlib
import json
import math
import os
import platform
import re
import time

import numpy as np

import bpy

from . import compat, ids, surface
from .core import CTX, BridgeError, check_args, custom_props, sha256_file
from .xform import decompose, m16, mat3_to_quat, np44

SCHEMA = "forma.scene/1"
MESH_TYPES = {"MESH", "CURVE", "SURFACE", "META", "FONT", "CURVES", "POINTCLOUD"}
SOLE_BAND_M = 0.008
CAPSULE_WEIGHT = 0.5
CAPSULE_PCT = 80.0
MAX_INFLUENCES = 8


# --------------------------------------------------------------------------------------
# Buffers
# --------------------------------------------------------------------------------------

class Buffers:
    """Raw little-endian arrays in ``buffers/<name>.bin``; every array starts 8-aligned."""

    def __init__(self, root):
        self.dir = os.path.join(root, "buffers")
        os.makedirs(self.dir, exist_ok=True)
        for f in os.listdir(self.dir):
            if f.endswith(".bin"):
                os.remove(os.path.join(self.dir, f))
        self.data = {}

    def put(self, name, arr, dtype):
        arr = np.ascontiguousarray(np.asarray(arr).astype(np.dtype(dtype).newbyteorder("<")))
        buf = self.data.setdefault(name, bytearray())
        pad = (-len(buf)) % 8
        buf.extend(b"\0" * pad)
        off = len(buf)
        buf.extend(arr.tobytes())
        return {"buf": name + ".bin", "offset": off, "dtype": arr.dtype.str,
                "shape": list(arr.shape)}

    def close(self):
        out = []
        for name in sorted(self.data):
            path = os.path.join(self.dir, name + ".bin")
            b = bytes(self.data[name])
            with open(path, "wb") as f:
                f.write(b)
            out.append({"name": name + ".bin", "bytes": len(b),
                        "sha256": hashlib.sha256(b).hexdigest()})
        return out


# --------------------------------------------------------------------------------------
# Scene-level facts
# --------------------------------------------------------------------------------------

def unit_frame(scene):
    us = scene.unit_settings
    k = float(us.scale_length) if us.system in {"METRIC", "IMPERIAL"} else 1.0
    return {"up": "+Z", "forward": "-Y", "handedness": "right", "bu_to_m": k,
            "unit_system": us.system, "length_unit": getattr(us, "length_unit", None),
            "mass_unit": getattr(us, "mass_unit", None),
            "units_confidence": 1.0 if us.system != "NONE" else 0.6}


def time_info(scene):
    r = scene.render
    return {"fps": float(r.fps) / float(r.fps_base), "fps_raw": int(r.fps),
            "fps_base": float(r.fps_base), "frame_start": int(scene.frame_start),
            "frame_end": int(scene.frame_end), "frame_step": int(scene.frame_step),
            "frame_current": int(scene.frame_current),
            "frame_map": [int(r.frame_map_old), int(r.frame_map_new)]}


def physics_info(scene, k):
    g = [float(x) for x in scene.gravity]
    rbw = scene.rigidbody_world
    out = {"gravity_raw": g, "gravity_m_s2": [x * k for x in g],
           "use_gravity": bool(scene.use_gravity), "rigidbody_world": None}
    if rbw is not None:
        pc = rbw.point_cache
        out["rigidbody_world"] = {
            "enabled": bool(rbw.enabled), "collection": rbw.collection.name if rbw.collection else None,
            "time_scale": float(rbw.time_scale),
            "substeps_per_frame": int(getattr(rbw, "substeps_per_frame", 0)),
            "solver_iterations": int(rbw.solver_iterations),
            "use_split_impulse": bool(rbw.use_split_impulse),
            "effector_gravity_weight": float(rbw.effector_weights.gravity),
            "cache": {"frame_start": int(pc.frame_start), "frame_end": int(pc.frame_end),
                      "is_baked": bool(pc.is_baked)}}
    return out


def rigid_body(ob):
    rb = ob.rigid_body
    if rb is None:
        return None
    return {"type": rb.type, "enabled": bool(rb.enabled), "kinematic": bool(rb.kinematic),
            "mass_kg": float(rb.mass), "friction": float(rb.friction),
            "restitution": float(rb.restitution), "collision_shape": rb.collision_shape,
            "collision_margin": float(rb.collision_margin), "use_margin": bool(rb.use_margin),
            "mesh_source": rb.mesh_source, "linear_damping": float(rb.linear_damping),
            "angular_damping": float(rb.angular_damping),
            "collision_collections": [i for i, b in enumerate(rb.collision_collections) if b]}


def scaled_matrix(M, k):
    out = m16(M)
    out[3] *= k
    out[7] *= k
    out[11] *= k
    return out


# --------------------------------------------------------------------------------------
# Rig family detection (hint only; role mapping is another module's job)
# --------------------------------------------------------------------------------------

_MIXAMO = ["Hips", "Spine", "Spine1", "Neck", "Head", "LeftShoulder", "LeftArm", "LeftForeArm",
           "LeftHand", "RightShoulder", "RightArm", "RightForeArm", "RightHand", "LeftUpLeg",
           "LeftLeg", "LeftFoot", "RightUpLeg", "RightLeg", "RightFoot"]
_UE = ["pelvis", "spine_01", "neck_01", "head", "clavicle_l", "upperarm_l", "lowerarm_l",
       "hand_l", "thigh_l", "calf_l", "foot_l", "ball_l"]


def detect_family(ob):
    names = [b.name for b in ob.data.bones]
    stripped = {re.sub(r"^mixamorig\d*:", "", n) for n in names}
    nset = set(names)
    scores = {}
    scores["MIXAMO"] = sum(1 for n in _MIXAMO if n in stripped) / len(_MIXAMO)
    if any(n.startswith("mixamorig") for n in names):
        scores["MIXAMO"] = min(1.0, scores["MIXAMO"] + 0.2)
    pre = {p: any(n.startswith(p) for n in names) for p in ("DEF-", "ORG-", "MCH-")}
    rig_id = "rig_id" in ob.data.keys()
    scores["RIGIFY_GENERATED"] = (0.4 * rig_id + 0.2 * sum(pre.values())) if names else 0.0
    rt = sum(1 for pb in ob.pose.bones if getattr(pb, "rigify_type", ""))
    meta_names = {"spine", "spine.001", "thigh.L", "shin.L", "upper_arm.L", "forearm.L"}
    scores["RIGIFY_METARIG"] = (0.5 * (rt > 0) + 0.5 * len(meta_names & nset) / len(meta_names)
                                if not pre["DEF-"] else 0.0)
    scores["AUTO_RIG_PRO"] = (0.5 * ("c_traj" in nset) + 0.5 * ("c_root_master.x" in nset))
    scores["UNREAL"] = sum(1 for n in _UE if n in nset) / len(_UE)
    scores["VROID"] = 1.0 if any(n.startswith("J_Bip_") for n in names) else 0.0
    scores["CHARACTER_CREATOR"] = 1.0 if any(n.startswith("CC_Base_") for n in names) else 0.0
    scores["DAZ_GENESIS8"] = 1.0 if {"lShldrBend", "abdomenLower"} <= nset else 0.0
    best = max(sorted(scores), key=lambda f: scores[f])
    guess = best if scores[best] >= 0.6 else "GENERIC"
    return {"guess": guess, "score": round(scores[best], 4),
            "scores": {k: round(v, 4) for k, v in sorted(scores.items())},
            "control_rig": guess in ("RIGIFY_GENERATED", "AUTO_RIG_PRO")}


# --------------------------------------------------------------------------------------
# Armatures
# --------------------------------------------------------------------------------------

def armature_scale(ob, k):
    """Metres per armature unit, the rigid world pose, and scale diagnostics."""
    t, R, s = decompose(np44(ob.matrix_world))
    sa = np.abs(s)
    uniform = bool(sa.max() - sa.min() <= 1e-5 * max(sa.max(), 1e-12))
    unit = k * (float(np.cbrt(abs(np.prod(s)))) if not uniform else float(sa.mean()))
    return {"armature_unit_m": unit, "object_scale": [float(x) for x in s],
            "uniform_scale": uniform, "mirrored": bool(np.prod(s) < 0),
            "world_rigid": {"location_m": [float(x) * k for x in t],
                            "rotation_wxyz": [float(x) for x in mat3_to_quat(R)]}}


def bones_parent_first(arm):
    roots = sorted([b for b in arm.bones if b.parent is None], key=lambda b: b.name)
    out = []
    stack = list(reversed(roots))
    while stack:
        b = stack.pop()
        out.append(b)
        stack.extend(sorted(b.children, key=lambda c: c.name, reverse=True))
    return out


def _constraint(c):
    d = {"type": c.type, "name": c.name, "mute": bool(c.mute),
         "influence": float(c.influence)}
    for attr in ("target", "pole_target"):
        t = getattr(c, attr, None)
        if t is not None:
            d[attr] = t.name
    for attr in ("subtarget", "pole_subtarget"):
        v = getattr(c, attr, None)
        if v:
            d[attr] = v
    for attr in ("chain_count", "pole_angle", "use_tail", "use_stretch", "iterations"):
        v = getattr(c, attr, None)
        if v is not None:
            d[attr] = float(v) if isinstance(v, float) else v
    return d


def _driven_bones(ob):
    out = {}
    for holder in (ob, ob.data):
        ad = holder.animation_data
        if ad is None:
            continue
        for d in ad.drivers:
            m = re.match(r'pose\.bones\["(.+?)"\]\.(.+)$', d.data_path)
            if m:
                out.setdefault(m.group(1), set()).add(m.group(2))
    return out


def animation_info(holder):
    ad = holder.animation_data
    if ad is None:
        return None
    tracks = []
    for tr in ad.nla_tracks:
        tracks.append({"name": tr.name, "mute": bool(tr.mute), "is_solo": bool(tr.is_solo),
                       "strips": [{"name": s.name, "action": s.action.name if s.action else None,
                                   "slot": compat.strip_slot_identifier(s),
                                   "frame_start": float(s.frame_start),
                                   "frame_end": float(s.frame_end),
                                   "blend_type": s.blend_type, "influence": float(s.influence),
                                   "mute": bool(s.mute), "extrapolation": s.extrapolation}
                                  for s in tr.strips]})
    return {"active_action": ad.action.name if ad.action else None,
            "active_slot": compat.active_slot_identifier(ad), "use_nla": bool(ad.use_nla),
            "action_blend_type": ad.action_blend_type,
            "action_influence": float(ad.action_influence), "nla_tracks": tracks,
            "n_drivers": len(ad.drivers)}


def rest_fingerprint(ob, k):
    """Fingerprint of the armature's rest pose (bone names, parents, rest matrices in
    armature metres). Bake packages echo it so a push refuses a changed rest pose."""
    s = armature_scale(ob, k)["armature_unit_m"]
    parts = [ids.bone_fingerprint(b, s) + b.name for b in bones_parent_first(ob.data)]
    return hashlib.sha256("|".join(parts).encode()).hexdigest()[:16]


def pull_armature(ob, k, skins_by_arm, warnings):
    arm = ob.data
    sc = armature_scale(ob, k)
    s = sc["armature_unit_m"]
    if not sc["uniform_scale"]:
        warnings.append({"code": "ARMATURE_NONUNIFORM_SCALE", "subject": ob.name,
                         "scale": sc["object_scale"]})
    if sc["mirrored"]:
        warnings.append({"code": "ARMATURE_MIRRORED", "subject": ob.name})
    driven = _driven_bones(ob)
    skin = _skin_stats(ob, s, skins_by_arm.get(ob.name, []))
    out = {"object": ob.name, "data": arm.name, "uid": ids.id_entry(ob)["uid"],
           "pose_position": arm.pose_position, "rig_family": detect_family(ob),
           "rest_fingerprint": rest_fingerprint(ob, k),
           "matrix_world": scaled_matrix(ob.matrix_world, k),
           "armature_unit_m": s, "object_scale": sc["object_scale"],
           "uniform_scale": sc["uniform_scale"], "world_rigid": sc["world_rigid"],
           "parent": ob.parent.name if ob.parent else None,
           "bone_collections": compat.bone_collections(arm), "bones": [],
           "sole_points": skin["sole_points"], "sole": skin["sole"],
           "skins": [e["id"] for e in skins_by_arm.get(ob.name, [])],
           "animation": animation_info(ob)}
    for b in bones_parent_first(arm):
        pb = ob.pose.bones[b.name]
        basis = np44(pb.matrix_basis)
        bl, bR, bs = decompose(basis)
        ml = scaled_matrix(b.matrix_local, s)
        out["bones"].append({
            "name": b.name, "parent": b.parent.name if b.parent else None,
            "children": sorted(c.name for c in b.children),
            "use_deform": bool(b.use_deform), "use_connect": bool(b.use_connect),
            "inherit_rotation": bool(b.use_inherit_rotation), "inherit_scale": b.inherit_scale,
            "use_local_location": bool(b.use_local_location),
            "head_m": [float(x) * s for x in b.head_local],
            "tail_m": [float(x) * s for x in b.tail_local],
            "length_m": float(b.length) * s,
            "matrix_local": ml,
            "collections": compat.bone_collection_names(b),
            "fingerprint": ids.bone_fingerprint(b, s),
            "bbone_segments": int(b.bbone_segments),
            "pose": {"rotation_mode": pb.rotation_mode,
                     "matrix_basis": scaled_matrix(pb.matrix_basis, s),
                     "loc_m": [float(x) * s for x in bl],
                     "rot_wxyz": [float(x) for x in mat3_to_quat(bR)],
                     "scale": [float(x) for x in bs],
                     "matrix_armature": scaled_matrix(pb.matrix, s),
                     "locks": {"loc": list(pb.lock_location), "rot": list(pb.lock_rotation),
                               "scale": list(pb.lock_scale)}},
            "constraints": [_constraint(c) for c in pb.constraints],
            "driven_channels": sorted(driven.get(b.name, ())),
            "custom_props": custom_props(pb),
            "capsule": skin["capsules"].get(b.name),
        })
    return out


# --------------------------------------------------------------------------------------
# Skins
# --------------------------------------------------------------------------------------

def armature_modifiers(ob):
    out = []
    for i, md in enumerate(ob.modifiers):
        if md.type == "ARMATURE" and md.object is not None:
            out.append((i, md))
    return out


_TOPO_MODS = {"MIRROR", "SUBSURF", "MULTIRES", "NODES", "ARRAY", "SOLIDIFY", "BEVEL",
              "DECIMATE", "REMESH", "TRIANGULATE", "WELD", "SCREW", "BOOLEAN",
              "EDGE_SPLIT", "SKIN", "WIREFRAME", "MASK", "BUILD"}


def pull_skin(ob, idx, md, k, bufs, warnings):
    arm_ob = md.object
    me = ob.data
    s = armature_scale(arm_ob, k)["armature_unit_m"]
    deform = {b.name for b in arm_ob.data.bones if b.use_deform}
    groups = [vg.name for vg in ob.vertex_groups]
    gmap = {}
    joint_names = []
    for gi, gname in enumerate(groups):
        if gname in deform:
            gmap[gi] = len(joint_names)
            joint_names.append(gname)
    n = len(me.vertices)
    infl = []
    max_seen = 0
    for v in me.vertices:
        lst = [(gmap[g.group], float(g.weight)) for g in v.groups
               if g.group in gmap and g.weight > 0.0]
        lst.sort(key=lambda t: (-t[1], t[0]))
        max_seen = max(max_seen, len(lst))
        infl.append(lst)
    kmax = max(1, min(MAX_INFLUENCES, max_seen))
    if max_seen > MAX_INFLUENCES:
        warnings.append({"code": "SKIN_INFLUENCES_TRUNCATED", "subject": ob.name,
                         "max_influences": max_seen, "kept": MAX_INFLUENCES})
    ji = np.full((n, kmax), -1, np.int16)
    jw = np.zeros((n, kmax), np.float32)
    unweighted = 0
    for vi, lst in enumerate(infl):
        lst = lst[:kmax]
        tot = sum(w for _, w in lst)
        if tot <= 0:
            unweighted += 1
            continue
        for c, (j, w) in enumerate(lst):
            ji[vi, c] = j
            jw[vi, c] = w / tot
    if unweighted:
        warnings.append({"code": "SKIN_UNWEIGHTED_VERTS", "subject": ob.name, "count": unweighted})
    co = np.empty(n * 3, np.float32)
    me.vertices.foreach_get("co", co)
    co = co.reshape(-1, 3).astype(np.float64)
    M = np.linalg.inv(np44(arm_ob.matrix_world)) @ np44(ob.matrix_world)
    rest = (co @ M[:3, :3].T + M[:3, 3]) * s
    me.calc_loop_triangles()
    tri = np.empty(len(me.loop_triangles) * 3, np.int32)
    me.loop_triangles.foreach_get("vertices", tri)
    tmi = np.empty(len(me.loop_triangles), np.int32)
    me.loop_triangles.foreach_get("material_index", tmi)
    tsm = np.empty(len(me.loop_triangles), bool)
    me.loop_triangles.foreach_get("use_smooth", tsm)
    before = [m.type for m in ob.modifiers[:idx] if m.show_render]
    after = [m.type for m in ob.modifiers[idx + 1:] if m.show_render]
    topo = [t for t in before if t in _TOPO_MODS]
    if topo:
        warnings.append({"code": "SKIN_TOPOLOGY_CHANGED_BEFORE_ARMATURE", "subject": ob.name,
                         "modifiers": topo})
    entry = {"id": f"skin:{ob.name}", "mesh_object": ob.name, "armature": arm_ob.name,
             "modifier": md.name, "modifier_index": idx, "modifiers_before": before,
             "use_vertex_groups": bool(md.use_vertex_groups),
             "use_bone_envelopes": bool(md.use_bone_envelopes),
             "preserve_volume": bool(md.use_deform_preserve_volume),
             "joint_names": joint_names, "max_influences": kmax, "n_verts": n,
             "n_tris": int(len(tri) // 3),
             "space": "armature", "units": "m", "topology": "original_mesh",
             "weight_topology_matches_eval": not topo,
             "rest_positions": bufs.put("skin", rest, "<f4"),
             "triangles": bufs.put("skin", tri.reshape(-1, 3), "<u4"),
             "joint_index": bufs.put("skin", ji, "<i2"),
             "joint_weight": bufs.put("skin", jw, "<f4"),
             "tri_material": bufs.put("skin", tmi.astype(np.uint16), "<u2"),
             "tri_smooth": bufs.put("skin", tsm.astype(np.uint16), "<u2"),
             "modifiers_after": after, "n_sharp_edges": _n_sharp_edges(me),
             "shape_keys": len(me.shape_keys.key_blocks) if me.shape_keys else 0}
    return entry, {"rest": rest, "ji": ji, "jw": jw, "joint_names": joint_names}


def _hull2d(pts):
    """Monotone-chain convex hull of [N,2]; returns indices CCW from the lowest-x point."""
    order = sorted(range(len(pts)), key=lambda i: (pts[i][0], pts[i][1]))
    if len(order) <= 2:
        return order

    def cross(o, a, b):
        return ((pts[a][0] - pts[o][0]) * (pts[b][1] - pts[o][1])
                - (pts[a][1] - pts[o][1]) * (pts[b][0] - pts[o][0]))
    lower, upper = [], []
    for i in order:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], i) <= 0:
            lower.pop()
        lower.append(i)
    for i in reversed(order):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], i) <= 0:
            upper.pop()
        upper.append(i)
    return lower[:-1] + upper[:-1]


def _skin_stats(arm_ob, s, skins):
    """Per-bone capsules and sole points from all skins bound to this armature."""
    res = {"capsules": {}, "sole_points": [], "sole": None}
    if not skins:
        return res
    rest = np.concatenate([e["_data"]["rest"] for e in skins])
    dom = []
    domw = []
    for e in skins:
        d = e["_data"]
        names = d["joint_names"]
        jw = d["jw"]
        ji = d["ji"]
        best = np.argmax(jw, axis=1) if jw.shape[1] else np.zeros(len(jw), int)
        bi = ji[np.arange(len(ji)), best] if len(ji) else np.zeros(0, int)
        bw = jw[np.arange(len(jw)), best] if len(jw) else np.zeros(0)
        dom += [names[i] if i >= 0 else None for i in bi]
        domw += [float(w) for w in bw]
    dom = np.array(dom, dtype=object)
    domw = np.array(domw)
    # Capsules along each deform bone's local +Y.
    for b in arm_ob.data.bones:
        if not b.use_deform:
            continue
        sel = (dom == b.name) & (domw >= CAPSULE_WEIGHT)
        if int(sel.sum()) < 4:
            continue
        ML = np44(b.matrix_local)
        R = ML[:3, :3]
        head = ML[:3, 3] * s
        p = (rest[sel] - head) @ R
        radial = np.sqrt(p[:, 0] ** 2 + p[:, 2] ** 2)
        r = float(np.percentile(radial, CAPSULE_PCT))
        y0, y1 = float(p[:, 1].min()), float(p[:, 1].max())
        length = max(0.0, y1 - y0)
        vol = math.pi * r * r * length + 4.0 / 3.0 * math.pi * r ** 3
        res["capsules"][b.name] = {
            "radius_m": r, "length_m": length, "y_range_m": [y0, y1], "axis": "Y",
            "volume_m3": vol, "n_verts": int(sel.sum()), "weight_threshold": CAPSULE_WEIGHT,
            "radius_percentile": CAPSULE_PCT,
            "fit_rms_m": float(np.sqrt(np.mean((radial - r) ** 2))),
            "provenance": "estimated:capsule_fit"}
    # Sole band: lowest skinned vertices along the world "up" (opposite gravity).
    sc = bpy.context.scene
    g = np.array(sc.gravity, dtype=np.float64)
    up_w = -g / np.linalg.norm(g) if sc.use_gravity and np.linalg.norm(g) > 1e-12 else np.array([0, 0, 1.0])
    _t, Rw, _s = decompose(np44(arm_ob.matrix_world))
    up_a = Rw.T @ up_w
    h = rest @ up_a
    hmin = float(h.min())
    band = h <= hmin + SOLE_BAND_M
    e1 = np.cross(up_a, [1.0, 0, 0])
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.cross(up_a, [0, 1.0, 0])
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(up_a, e1)
    pts = []
    for name in sorted({n for n in dom[band] if n}):
        idx = np.where(band & (dom == name))[0]
        P = rest[idx]
        uv = np.stack([P @ e1, P @ e2], axis=1)
        hull = _hull2d([(round(float(a), 9), round(float(b), 9)) for a, b in uv])
        for i in hull:
            pts.append({"bone": name, "point_m": [float(x) for x in P[i]]})
    res["sole_points"] = pts
    res["sole"] = {"height_m": hmin, "band_m": SOLE_BAND_M,
                   "up_armature": [float(x) for x in up_a], "n_band_verts": int(band.sum())}
    return res


# --------------------------------------------------------------------------------------
# Meshes
# --------------------------------------------------------------------------------------

def _n_sharp_edges(me):
    """Edges marked sharp (they split smooth shading; the snapshot does not split them)."""
    a = me.attributes.get("sharp_edge")
    if a is None or a.domain != "EDGE" or a.data_type != "BOOLEAN" or not len(me.edges):
        return 0
    v = np.empty(len(me.edges), bool)
    a.data.foreach_get("value", v)
    return int(v.sum())


class MeshTable:
    """Evaluated meshes, deduplicated by content. Ids are assigned in ``finalize`` in the
    sorted order of the first object that uses each mesh, so the output does not depend on
    depsgraph iteration order."""

    def __init__(self, bufs, k):
        self.bufs = bufs
        self.k = k
        self.data = {}
        self.entries = []
        self.ids = {}
        self.attrs = {}  # film/2 per-corner attributes (surface.py), by content key
        self.corners = True

    def add(self, ob_eval, source):
        """Extract now (instance objects are temporary); returns a content key or None."""
        try:
            me = ob_eval.to_mesh()
        except RuntimeError:
            return None
        if me is None:
            return None
        try:
            me.calc_loop_triangles()
            nv, nt = len(me.vertices), len(me.loop_triangles)
            co = np.empty(nv * 3, np.float32)
            me.vertices.foreach_get("co", co)
            tri = np.empty(nt * 3, np.int32)
            me.loop_triangles.foreach_get("vertices", tri)
            mi = np.empty(nt, np.int32)
            me.loop_triangles.foreach_get("material_index", mi)
            sm = np.empty(nt, bool)
            me.loop_triangles.foreach_get("use_smooth", sm)
            n_sharp = _n_sharp_edges(me)
            custom = bool(getattr(me, "has_custom_normals", False))
            attrs = surface.corner_attrs(me) if self.corners else None
        finally:
            ob_eval.to_mesh_clear()
        co = (co.astype(np.float64) * self.k).astype(np.float32).reshape(-1, 3)
        tri = tri.astype(np.uint32).reshape(-1, 3)
        mi = mi.astype(np.uint16)
        sm = sm.astype(np.uint16)
        h = hashlib.sha256(co.tobytes() + tri.tobytes() + mi.tobytes()
                           + source.encode()).hexdigest()
        key = h if attrs is None else h + ":" + surface.attrs_digest(attrs).hex()[:16]
        self.data.setdefault(key, (source, co, tri, mi, sm, n_sharp, custom))
        self.attrs.setdefault(key, attrs)
        return key

    def finalize(self, users):
        """users: list of (object_name, content_key) in sorted object order."""
        for _name, h in users:
            if h is None or h in self.ids:
                continue
            source, co, tri, mi, sm, n_sharp, custom = self.data[h]
            mid = f"mesh:{len(self.entries)}"
            nv, nt = len(co), len(tri)
            lo = co.min(axis=0).tolist() if nv else [0.0, 0.0, 0.0]
            hi = co.max(axis=0).tolist() if nv else [0.0, 0.0, 0.0]
            self.entries.append({
                "id": mid, "source": source, "n_verts": nv, "n_tris": nt,
                "positions": self.bufs.put("geom", co, "<f4"),
                "triangles": self.bufs.put("geom", tri, "<u4"),
                "tri_material": self.bufs.put("geom", mi, "<u2"),
                "tri_smooth": self.bufs.put("geom", sm, "<u2"),
                "n_sharp_edges": n_sharp, "custom_normals": custom,
                "space": "object", "units": "m",
                "aabb_m": [[float(x) for x in lo], [float(x) for x in hi]],
                "sha256": h.split(":")[0]})
            if self.attrs.get(h) is not None:
                self.entries[-1]["corners"] = surface.put_corners(self.bufs, self.attrs[h])
            self.ids[h] = mid

    def ref(self, h):
        return self.ids.get(h) if h else None


def material_entry(mat):
    col = list(mat.diffuse_color)
    src = "viewport_color"
    metallic = float(getattr(mat, "metallic", 0.0))
    rough = float(getattr(mat, "roughness", 0.5))
    if mat.node_tree is not None:
        for nd in sorted(mat.node_tree.nodes, key=lambda n: n.name):
            if nd.type == "BSDF_PRINCIPLED":
                bc = nd.inputs.get("Base Color")
                if bc is not None:
                    col = list(bc.default_value)
                    src = "principled_input" if not bc.is_linked else "principled_linked_default"
                m = nd.inputs.get("Metallic")
                r = nd.inputs.get("Roughness")
                metallic = float(m.default_value) if m is not None else metallic
                rough = float(r.default_value) if r is not None else rough
                break
    out = {"name": mat.name, "base_color_linear": [float(x) for x in col],
           "base_color_source": src, "metallic": metallic, "roughness": rough,
           "custom_props": custom_props(mat)}
    out.update(material_shading(mat))
    return out


def _socket_value(sock, default):
    if sock is None:
        return default
    v = sock.default_value
    try:
        return [float(x) for x in v]
    except TypeError:
        return float(v)


def _output_surface(tree, kind):
    """The node feeding the active output's Surface socket, or None."""
    outs = [n for n in tree.nodes if n.type == kind]
    act = [n for n in outs if getattr(n, "is_active_output", False)] or outs
    act = sorted(act, key=lambda n: (getattr(n, "target", "ALL") not in ("ALL", "CYCLES"),
                                      n.name))
    if not act:
        return None
    sock = act[0].inputs.get("Surface")
    if sock is None or not sock.is_linked:
        return None
    return sock.links[0].from_node


# Principled inputs outside the renderer subset, reported so approximations can be flagged.
_LOBES = ("Subsurface Weight", "Coat Weight", "Sheen Weight", "Transmission Weight",
          "Specular IOR Level", "Anisotropic", "Thin Film Thickness", "IOR")


def material_shading(mat):
    """What the renderer snapshot needs beyond base colour: the surface shader feeding the
    output, emission (colour x strength, linear), alpha, and which inputs are driven by
    other nodes (textures etc., which the snapshot does not evaluate)."""
    out = {"surface_node": None, "emission_linear": [0.0, 0.0, 0.0], "alpha": 1.0,
           "transmission": 0.0, "linked_inputs": [], "node_types": []}
    tree = mat.node_tree
    if tree is None or not getattr(mat, "use_nodes", True):
        out["surface_node"] = "NONE"
        return out
    out["node_types"] = sorted({n.type for n in tree.nodes})
    sn = _output_surface(tree, "OUTPUT_MATERIAL")
    if sn is None:
        return out
    out["surface_node"] = sn.type
    out["linked_inputs"] = sorted(i.name for i in sn.inputs if i.is_linked)
    if sn.type == "BSDF_PRINCIPLED":
        ec = _socket_value(sn.inputs.get("Emission Color"), [0.0, 0.0, 0.0, 1.0])
        es = _socket_value(sn.inputs.get("Emission Strength"), 0.0)
        out["emission_linear"] = [float(c) * es for c in ec[:3]]
        out["alpha"] = _socket_value(sn.inputs.get("Alpha"), 1.0)
        out["transmission"] = _socket_value(sn.inputs.get("Transmission Weight"), 0.0)
        out["lobes"] = {n: float(_socket_value(sn.inputs.get(n), 0.0)) for n in _LOBES
                        if sn.inputs.get(n) is not None}
    elif sn.type == "EMISSION":
        ec = _socket_value(sn.inputs.get("Color"), [1.0, 1.0, 1.0, 1.0])
        es = _socket_value(sn.inputs.get("Strength"), 1.0)
        out["emission_linear"] = [float(c) * es for c in ec[:3]]
        out["surface_color"] = [float(c) for c in ec[:3]]
    elif sn.type in ("BSDF_DIFFUSE", "BSDF_GLOSSY", "BSDF_METALLIC"):
        c = _socket_value(sn.inputs.get("Color") or sn.inputs.get("Base Color"),
                          [0.8, 0.8, 0.8, 1.0])
        out["surface_color"] = [float(x) for x in c[:3]]
        r = sn.inputs.get("Roughness")
        out["surface_roughness"] = float(r.default_value) if r is not None else 0.5
    return out


def render_visible_map(scene):
    """Object name -> renders: not ``hide_render`` and reachable through at least one
    collection path from the scene collection with no collection disabled for rendering."""
    ok = set()

    def walk(coll, hidden):
        hidden = hidden or bool(coll.hide_render)
        if not hidden:
            for ob in coll.objects:
                ok.add(ob.name)
        for ch in coll.children:
            walk(ch, hidden)
    walk(scene.collection, False)
    return {ob.name: (ob.name in ok) and not ob.hide_render for ob in scene.objects}


def world_entry(scene):
    """Scene world: viewport colour and the Background node feeding the world output."""
    w = scene.world
    if w is None:
        return None
    out = {"name": w.name, "color": [float(x) for x in w.color], "surface_node": None,
           "background_color": None, "background_strength": None, "linked_inputs": [],
           "node_types": []}
    tree = w.node_tree
    if tree is None or not getattr(w, "use_nodes", True):
        out["surface_node"] = "NONE"
        return out
    out["node_types"] = sorted({n.type for n in tree.nodes})
    sn = _output_surface(tree, "OUTPUT_WORLD")
    if sn is None:
        return out
    out["surface_node"] = sn.type
    out["linked_inputs"] = sorted(i.name for i in sn.inputs if i.is_linked)
    if sn.type == "BACKGROUND":
        out["background_color"] = [float(x) for x in _socket_value(sn.inputs.get("Color"),
                                                                   [0, 0, 0, 1])[:3]]
        out["background_strength"] = _socket_value(sn.inputs.get("Strength"), 1.0)
    return out


# --------------------------------------------------------------------------------------
# Cameras and lights
# --------------------------------------------------------------------------------------

def camera_entry(ob, scene, k):
    c = ob.data
    r = scene.render
    dof = c.dof
    return {"object": ob.name, "data": c.name, "is_scene_camera": scene.camera == ob,
            "type": c.type, "lens_mm": float(c.lens), "lens_unit": c.lens_unit,
            "angle_rad": float(c.angle), "angle_x_rad": float(c.angle_x),
            "angle_y_rad": float(c.angle_y),
            "sensor_width_mm": float(c.sensor_width), "sensor_height_mm": float(c.sensor_height),
            "sensor_fit": c.sensor_fit, "shift": [float(c.shift_x), float(c.shift_y)],
            "clip_m": [float(c.clip_start) * k, float(c.clip_end) * k],
            "ortho_scale_m": float(c.ortho_scale) * k,
            "dof": {"use": bool(dof.use_dof),
                    "focus_object": dof.focus_object.name if dof.focus_object else None,
                    "focus_distance_m": float(dof.focus_distance) * k,
                    "fstop": float(dof.aperture_fstop)},
            "resolution": [int(r.resolution_x), int(r.resolution_y)],
            "resolution_percentage": int(r.resolution_percentage),
            "pixel_aspect": [float(r.pixel_aspect_x), float(r.pixel_aspect_y)],
            "matrix_world": scaled_matrix(ob.matrix_world, k), "samples_ref": None}


def light_entry(ob, k):
    li = ob.data
    out = {"object": ob.name, "data": li.name, "type": li.type,
           "color": [float(x) for x in li.color], "energy": float(li.energy),
           "energy_unit": "W" if li.type != "SUN" else "W/m2",
           "use_shadow": bool(li.use_shadow),
           "shadow_soft_size_m": float(getattr(li, "shadow_soft_size", 0.0)) * k,
           "matrix_world": scaled_matrix(ob.matrix_world, k),
           "exposure": float(getattr(li, "exposure", 0.0)),
           "normalize": bool(getattr(li, "normalize", True)),
           "use_temperature": bool(getattr(li, "use_temperature", False)),
           "temperature_color": [float(x) for x in getattr(li, "temperature_color",
                                                           (1.0, 1.0, 1.0))],
           "use_soft_falloff": bool(getattr(li, "use_soft_falloff", True)),
           "visible_render": not ob.hide_render}
    if li.type == "AREA":
        out.update({"shape": li.shape, "size_m": float(li.size) * k,
                    "size_y_m": float(li.size_y) * k,
                    "spread_rad": float(getattr(li, "spread", math.pi))})
    if li.type == "SPOT":
        out.update({"spot_size_rad": float(li.spot_size), "spot_blend": float(li.spot_blend),
                    "use_square": bool(getattr(li, "use_square", False))})
    if li.type == "SUN":
        out.update({"angle_rad": float(li.angle)})
    return out


# --------------------------------------------------------------------------------------
# Sampling over frames
# --------------------------------------------------------------------------------------

def _is_animated(ob, seen=None):
    seen = seen or set()
    if ob.name in seen:
        return False
    seen.add(ob.name)
    ad = ob.animation_data
    if ad and (ad.action or len(ad.nla_tracks) or len(ad.drivers)):
        return True
    if ob.rigid_body and ob.rigid_body.type == "ACTIVE":
        return True
    if len(ob.constraints):
        return True
    if ob.parent is not None:
        return _is_animated(ob.parent, seen)
    return False


def sample_frames(scene, frames, objects, cameras, armatures, k, bufs):
    if not frames:
        return []
    f_orig = scene.frame_current
    obj_mats = np.zeros((len(frames), len(objects), 4, 4))
    cam_mats = np.zeros((len(frames), len(cameras), 4, 4))
    cam_lens = np.zeros((len(frames), len(cameras)))
    arm_mats = [np.zeros((len(frames), len(a.data.bones), 4, 4)) for a in armatures]
    arm_order = [[b.name for b in bones_parent_first(a.data)] for a in armatures]
    arm_unit = [armature_scale(a, k)["armature_unit_m"] for a in armatures]
    S = np.diag([k, k, k, 1.0])
    Si = np.diag([1 / k, 1 / k, 1 / k, 1.0])
    try:
        for fi, f in enumerate(frames):
            scene.frame_set(int(f))
            for oi, ob in enumerate(objects):
                obj_mats[fi, oi] = S @ np44(ob.matrix_world) @ Si
            for ci, ob in enumerate(cameras):
                cam_mats[fi, ci] = S @ np44(ob.matrix_world) @ Si
                cam_lens[fi, ci] = ob.data.lens
            for ai, ob in enumerate(armatures):
                s = arm_unit[ai]
                for bi, name in enumerate(arm_order[ai]):
                    M = np44(ob.pose.bones[name].matrix)
                    M[:3, 3] *= s
                    arm_mats[ai][fi, bi] = M
    finally:
        scene.frame_set(f_orig)
    out = []
    fr = np.asarray(frames, np.int32)
    if objects:
        out.append({"id": "objects", "kind": "object_matrix_world", "frames": [int(frames[0]), int(frames[-1])],
                    "frame_list": bufs.put("samples", fr, "<i4"),
                    "names": [o.name for o in objects],
                    "data": bufs.put("samples", obj_mats, "<f8")})
    for ci, ob in enumerate(cameras):
        out.append({"id": f"cam:{ob.name}", "kind": "camera", "object": ob.name,
                    "frames": [int(frames[0]), int(frames[-1])],
                    "frame_list": bufs.put("samples", fr, "<i4"),
                    "matrix_world": bufs.put("samples", cam_mats[:, ci], "<f8"),
                    "lens_mm": bufs.put("samples", cam_lens[:, ci], "<f8")})
    for ai, ob in enumerate(armatures):
        out.append({"id": f"pose:{ob.name}", "kind": "bone_matrix_armature", "object": ob.name,
                    "frames": [int(frames[0]), int(frames[-1])],
                    "frame_list": bufs.put("samples", fr, "<i4"), "bones": arm_order[ai],
                    "data": bufs.put("samples", arm_mats[ai], "<f8")})
    return out


# --------------------------------------------------------------------------------------
# Commands
# --------------------------------------------------------------------------------------

def _blend_info():
    p = bpy.data.filepath
    return {"blend_path_rel": os.path.basename(p) if p else None,
            "blend_sha256": sha256_file(p) if p and os.path.exists(p) else None,
            "blend_dirty": bool(bpy.data.is_dirty)}


def cmd_open(args):
    check_args(args, required={"blend": "str"}, optional={"load_ui": "bool"})
    path = CTX.jail.read_path(args["blend"], "blend")
    if not path.lower().endswith(".blend"):
        raise BridgeError("BAD_ARGS", "blend must be a .blend file")
    t0 = time.perf_counter()
    compat.open_mainfile(path)
    CTX.blend_path = path
    CTX.state = {}
    sc = bpy.context.scene
    return {"scene_names": sorted(s.name for s in bpy.data.scenes), "active_scene": sc.name,
            "frame_range": [sc.frame_start, sc.frame_end], "fps": time_info(sc)["fps"],
            "units": unit_frame(sc), "n_objects": len(sc.objects),
            "file_sha256": sha256_file(path), "load_s": round(time.perf_counter() - t0, 4)}


def cmd_summary(args):
    check_args(args)
    sc = bpy.context.scene
    fr = unit_frame(sc)
    counts = {}
    for ob in sc.objects:
        counts[ob.type] = counts.get(ob.type, 0) + 1
    chars = []
    for ob in sorted(sc.objects, key=lambda o: o.name):
        if ob.type != "ARMATURE":
            continue
        bound = sorted(o.name for o in sc.objects if o.type == "MESH"
                       and any(md.object == ob for _, md in armature_modifiers(o)))
        fam = detect_family(ob)
        chars.append({"armature": ob.name, "bones": len(ob.data.bones),
                      "deform_bones": sum(1 for b in ob.data.bones if b.use_deform),
                      "meshes": bound, "family": fam["guess"], "family_score": fam["score"],
                      "control_rig": fam["control_rig"],
                      "pose_position": ob.data.pose_position,
                      "object_scale": [round(float(x), 6) for x in ob.matrix_world.to_scale()],
                      "animation": animation_info(ob)})
        if ob.data.pose_position == "REST":
            CTX.warn("REST_POSITION_ON", subject=ob.name)
    rbs = sorted(o.name for o in sc.objects if o.rigid_body)
    if fr["bu_to_m"] != 1.0 and rbs:
        CTX.warn("UNITS_SCALED_PHYSICS", "scale_length != 1 with rigid bodies; gravity is "
                 "reported raw and in m/s2", bu_to_m=fr["bu_to_m"])
    if sc.camera is None:
        CTX.warn("NO_CAMERA", "scene has no active camera")
    from .revert import load_log
    return {"scene": sc.name, "blend": _blend_info(), "units": fr, "time": time_info(sc),
            "counts": dict(sorted(counts.items())), "characters": chars,
            "cameras": sorted(o.name for o in sc.objects if o.type == "CAMERA"),
            "scene_camera": sc.camera.name if sc.camera else None,
            "lights": sorted(o.name for o in sc.objects if o.type == "LIGHT"),
            "rigid_bodies": rbs, "physics": physics_info(sc, fr["bu_to_m"]),
            "pushes": [p["push_id"] for p in load_log()["pushes"]]}


def cmd_pull(args):
    check_args(args, required={"out": "str"},
               optional={"detail": ("full", "physics"), "samples": "dict",
                         "cameras_per_frame": "bool"})
    t0 = time.perf_counter()
    out_dir = CTX.jail.write_path(args["out"], "out")
    os.makedirs(out_dir, exist_ok=True)
    detail = args.get("detail", "full")
    samp = args.get("samples", {}) or {}
    check_args(samp, optional={"frames": "any", "objects": "any", "armatures": "bool"})
    sc = bpy.context.scene
    fr = unit_frame(sc)
    k = fr["bu_to_m"]
    warnings = []
    bufs = Buffers(out_dir)
    if fr["unit_system"] == "NONE":
        warnings.append({"code": "UNITS_NONE", "subject": "scene",
                         "message": "unit system NONE: assuming 1 BU = 1 m"})
    if sc.render.frame_map_old != sc.render.frame_map_new:
        warnings.append({"code": "FRAME_MAP_REMAPPED", "subject": "scene",
                         "frame_map": [sc.render.frame_map_old, sc.render.frame_map_new]})
    vl = bpy.context.view_layer
    in_vl = {o.name for o in vl.objects if o is not None}
    objs_sorted = sorted(sc.objects, key=lambda o: o.name)

    # Skin bindings (original mesh data) first; they feed the armature capsule stats.
    skins, skins_by_arm, skinned_objs = [], {}, set()
    if detail == "full":
        for ob in objs_sorted:
            if ob.type != "MESH":
                continue
            mods = armature_modifiers(ob)
            for idx, md in mods[:1]:
                entry, data = pull_skin(ob, idx, md, k, bufs, warnings)
                entry_pub = dict(entry)
                skins.append(entry_pub)
                e2 = dict(entry_pub)
                e2["_data"] = data
                skins_by_arm.setdefault(md.object.name, []).append(e2)
                skinned_objs.add(ob.name)
            if len(mods) > 1:
                warnings.append({"code": "SKIN_MULTIPLE_ARMATURES", "subject": ob.name,
                                 "used": mods[0][1].object.name})
            if (ob.parent and ob.parent.type == "ARMATURE" and ob.parent_type == "ARMATURE"
                    and not mods):
                warnings.append({"code": "ARMATURE_PARENT_DEFORM", "subject": ob.name})
    else:
        for ob in objs_sorted:
            if ob.type == "MESH" and armature_modifiers(ob):
                skinned_objs.add(ob.name)

    meshes = MeshTable(bufs, k)
    meshes.corners = detail == "full"
    dg = bpy.context.evaluated_depsgraph_get()
    mesh_ref = {}
    for ob in objs_sorted:
        if ob.type in MESH_TYPES and ob.name in in_vl and ob.name not in skinned_objs:
            mesh_ref[ob.name] = meshes.add(ob.evaluated_get(dg), "evaluated")
    # Skinned meshes are captured in the armature rest pose (bind pose).
    rest_arms = sorted({md.object.name for o in objs_sorted if o.name in skinned_objs
                        for _, md in armature_modifiers(o)})
    saved = {}
    try:
        for an in rest_arms:
            a = bpy.data.objects[an].data
            saved[an] = a.pose_position
            a.pose_position = "REST"
        if rest_arms:
            dg.update()
        for ob in objs_sorted:
            if ob.name in skinned_objs and ob.name in in_vl:
                mesh_ref[ob.name] = meshes.add(ob.evaluated_get(dg), "evaluated_rest")
    finally:
        for an, pp in saved.items():
            bpy.data.objects[an].data.pose_position = pp
        if saved:
            dg.update()

    objects = []
    renders = render_visible_map(sc)
    hidden = [ob.name for ob in objs_sorted if ob.name not in in_vl]
    if hidden:
        warnings.append({"code": "OBJECT_NOT_IN_VIEW_LAYER", "subject": "scene",
                         "count": len(hidden), "objects": hidden[:20]})
    for ob in objs_sorted:
        mods = armature_modifiers(ob)
        e = {"name": ob.name, "name_full": ob.name_full, "type": ob.type,
             "data": ob.data.name if ob.data else None,
             "parent": ob.parent.name if ob.parent else None, "parent_type": ob.parent_type,
             "parent_bone": ob.parent_bone or None,
             "matrix_world": scaled_matrix(ob.matrix_world, k),
             "visible_render": not ob.hide_render, "visible_viewport": not ob.hide_viewport,
             "visible_render_effective": renders.get(ob.name, False),
             "in_view_layer": ob.name in in_vl,
             "collections": sorted(c.name for c in ob.users_collection),
             "is_instance": False, "instancer": None, "mesh_ref": mesh_ref.get(ob.name),
             "material_slots": [s.material.name if s.material else None
                                for s in ob.material_slots],
             "rigid_body": rigid_body(ob),
             "armature_binding": None, "uid": ids.id_entry(ob)["uid"],
             "fingerprint": ids.object_fingerprint(ob),
             "animated": _is_animated(ob),
             "custom_props": custom_props(ob)}
        if mods:
            idx, md = mods[0]
            e["armature_binding"] = {"armature": md.object.name, "modifier": md.name,
                                     "modifier_index": idx,
                                     "skin_ref": f"skin:{ob.name}" if detail == "full" else None}
        if ob.type == "MESH" and ob.data.shape_keys:
            e["shape_keys"] = {"count": len(ob.data.shape_keys.key_blocks),
                               "animated": bool(ob.data.shape_keys.animation_data)}
        sims = [m.type for m in ob.modifiers if m.type in {"CLOTH", "SOFT_BODY", "FLUID",
                                                            "PARTICLE_SYSTEM", "DYNAMIC_PAINT"}]
        if sims:
            warnings.append({"code": "UNSUPPORTED_SIM", "subject": ob.name, "modifiers": sims})
        objects.append(e)

    # Instances (collection instances, geometry-nodes instances).
    inst_entries = []
    proto_cache = {}
    for inst in dg.object_instances:
        if not inst.is_instance:
            continue
        ob = inst.object
        if ob.type not in MESH_TYPES:
            continue
        par = inst.parent.original.name if inst.parent else None
        pid = [int(x) for x in inst.persistent_id if x != 0x7fffffff]
        name = f"{par}/{ob.original.name}#{'.'.join(str(x) for x in pid)}"
        mw = inst.matrix_world.copy()
        dkey = (ob.original.name_full, ob.data.name if ob.data else "", ob.data.as_pointer())
        if dkey not in proto_cache:
            proto_cache[dkey] = meshes.add(ob, "evaluated_instance")
        inst_entries.append((name, ob.type, ob.data.name if ob.data else None, par, mw,
                             proto_cache[dkey],
                             [sl.material.name if sl.material else None
                              for sl in ob.original.material_slots]))
    for name, otype, dname, par, mw, h, slots in sorted(inst_entries, key=lambda t: t[0]):
        objects.append({"name": name, "name_full": name, "type": otype,
                        "data": dname, "parent": None,
                        "parent_type": None, "parent_bone": None,
                        "matrix_world": scaled_matrix(mw, k), "visible_render": True,
                        "visible_render_effective": renders.get(par, True),
                        "visible_viewport": True, "in_view_layer": True,
                        "collections": [], "is_instance": True, "instancer": par,
                        "mesh_ref": h, "material_slots": slots,
                        "rigid_body": None, "armature_binding": None, "uid": None,
                        "fingerprint": None, "animated": False, "custom_props": {}})

    meshes.finalize([(o["name"], o["mesh_ref"]) for o in objects])
    for o in objects:
        o["mesh_ref"] = meshes.ref(o["mesh_ref"])

    mats = set()
    for ob in objs_sorted:
        for s in ob.material_slots:
            if s.material:
                mats.add(s.material.name)
    for o in objects:  # instance prototypes may live outside the scene
        mats.update(n for n in o["material_slots"] if n and n in bpy.data.materials)
    materials = [material_entry(bpy.data.materials[n]) for n in sorted(mats)]

    armatures = [ob for ob in objs_sorted if ob.type == "ARMATURE"]
    arm_entries = [pull_armature(ob, k, skins_by_arm, warnings) for ob in armatures]
    cams = [ob for ob in objs_sorted if ob.type == "CAMERA"]
    cam_entries = [camera_entry(ob, sc, k) for ob in cams]
    light_entries = [light_entry(ob, k) for ob in objs_sorted if ob.type == "LIGHT"]
    for le in light_entries:
        le["visible_render"] = renders.get(le["object"], False)

    rbs = [o for o in objs_sorted if o.rigid_body]
    if k != 1.0 and rbs:
        warnings.append({"code": "UNITS_SCALED_PHYSICS", "subject": "scene", "bu_to_m": k,
                         "message": "scale_length != 1 with rigid bodies; gravity_m_s2 = raw * bu_to_m"})
    for ob in armatures:
        for holder in (ob, ob.data):
            ad = holder.animation_data
            if ad and any(d.driver.type == "SCRIPTED" and not d.driver.is_simple_expression
                          for d in ad.drivers):
                warnings.append({"code": "SCRIPTED_DRIVERS", "subject": ob.name})
                break

    # Sampling over frames.
    frames_arg = samp.get("frames", "scene")
    if frames_arg == "scene":
        frames = list(range(sc.frame_start, sc.frame_end + 1, max(1, sc.frame_step)))
    elif frames_arg in ("current", None):
        frames = [sc.frame_current]
    elif (isinstance(frames_arg, list) and len(frames_arg) == 2
          and all(isinstance(x, int) and not isinstance(x, bool) for x in frames_arg)
          and frames_arg[0] <= frames_arg[1]):
        frames = list(range(frames_arg[0], frames_arg[1] + 1))
    else:
        raise BridgeError("BAD_ARGS", "samples.frames must be 'scene', 'current' or [a, b]")
    if len(frames) > 100000:
        raise BridgeError("BAD_ARGS", "too many sample frames")
    sel = samp.get("objects", "animated")
    if sel == "animated":
        s_objs = [o for o in objs_sorted if o.type not in ("CAMERA",) and _is_animated(o)]
    elif sel == "all":
        s_objs = [o for o in objs_sorted if o.type != "CAMERA"]
    elif sel == "none":
        s_objs = []
    elif isinstance(sel, list) and all(isinstance(x, str) for x in sel):
        missing = [n for n in sel if n not in sc.objects]
        if missing:
            raise BridgeError("NOT_FOUND", "samples.objects names not in scene", missing=missing)
        s_objs = [sc.objects[n] for n in sorted(sel)]
    else:
        raise BridgeError("BAD_ARGS", "samples.objects must be 'animated', 'all', 'none' or a list")
    s_cams = cams if args.get("cameras_per_frame", True) else []
    s_arms = armatures if samp.get("armatures", False) else []
    samples = sample_frames(sc, frames if (s_objs or s_cams or s_arms) else [], s_objs, s_cams,
                            s_arms, k, bufs)
    for c in cam_entries:
        c["samples_ref"] = f"cam:{c['object']}" if s_cams else None

    manifest = {
        "schema": SCHEMA,
        "source": dict(_blend_info(), blender_version=list(bpy.app.version),
                       python=platform.python_version(), worker="forma-bridge",
                       frame=int(sc.frame_current), scene=sc.name, detail=detail,
                       depsgraph_mode="VIEWPORT"),
        "frame_of_reference": fr,
        "time": time_info(sc),
        "physics": physics_info(sc, k),
        "objects": objects,
        "meshes": meshes.entries,
        "materials": materials,
        "cameras": cam_entries,
        "lights": light_entries,
        "world": world_entry(sc),
        "surface": (surface.section(sc, out_dir, [bpy.data.materials[n] for n in sorted(mats)])
                    if detail == "full" else None),
        "armatures": arm_entries,
        "skins": skins,
        "samples": samples,
        "warnings": warnings,
    }
    manifest["buffers"] = bufs.close()
    body = json.dumps(manifest, separators=(",", ":"), allow_nan=False)
    pull_id = "pull_" + hashlib.sha256(body.encode()).hexdigest()[:16]
    manifest["source"]["pull_id"] = pull_id
    path = os.path.join(out_dir, "scene.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(manifest, f, separators=(",", ":"), allow_nan=False)
    CTX.artifact(path, "scene_manifest")
    for w in warnings:
        CTX.warn(**{k2: v for k2, v in w.items()})
    return {"pull_id": pull_id, "manifest_path": CTX.jail.rel(path),
            "n_objects": len(objects), "n_meshes": len(meshes.entries),
            "n_tris": int(sum(m["n_tris"] for m in meshes.entries)),
            "armatures": [{"object": a["object"], "bones": len(a["bones"]),
                           "family": a["rig_family"]["guess"]} for a in arm_entries],
            "cameras": [c["object"] for c in cam_entries], "n_samples_frames": len(frames)
            if samples else 0, "pull_s": round(time.perf_counter() - t0, 4)}


COMMANDS = {"scene.open": cmd_open, "scene.summary": cmd_summary, "scene.pull": cmd_pull}
