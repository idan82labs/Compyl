"""Rig access for the naive baselines: role guessing, canonical retarget model, FK, foot IK, keyer.

Runs inside bpy. Deliberately independent of the verifier's truth file: the baseline guesses bone
roles from names (and, failing that, from topology), as an agent listing `armature.pose.bones` would.
"""
import math
import re

import bpy
import mathutils
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from baselines.clip import between

ROLE_PARENT = {"pelvis": None, "spine": "pelvis", "chest": "spine", "neck": "chest", "head": "neck"}
for _s in "LR":
    ROLE_PARENT.update({
        f"shoulder.{_s}": "chest", f"upper_arm.{_s}": f"shoulder.{_s}", f"forearm.{_s}": f"upper_arm.{_s}",
        f"hand.{_s}": f"forearm.{_s}", f"thigh.{_s}": "pelvis", f"shin.{_s}": f"thigh.{_s}",
        f"foot.{_s}": f"shin.{_s}", f"toe.{_s}": f"foot.{_s}",
    })
ROLES = list(ROLE_PARENT)


def _depth(role):
    d = 0
    while ROLE_PARENT[role]:
        role = ROLE_PARENT[role]
        d += 1
    return d


ORDER = sorted(ROLES, key=_depth)
CANON_DIR = {}
for _s, _sx in (("L", 1.0), ("R", -1.0)):
    for _r in ("upper_arm", "forearm", "hand"):
        CANON_DIR[f"{_r}.{_s}"] = (_sx, 0.0, 0.0)
    for _r in ("thigh", "shin"):
        CANON_DIR[f"{_r}.{_s}"] = (0.0, 0.0, -1.0)

# ----------------------------------------------------------------------------------- role guessing
RIGIFY_FK = {"pelvis": "torso", "chest": "chest", "neck": "neck", "head": "head"}
RIGIFY_DEF = {"pelvis": "DEF-spine", "spine": "DEF-spine.001", "chest": "DEF-spine.003", "neck": "DEF-spine.004",
              "head": "DEF-spine.006"}
for _s in "LR":
    RIGIFY_FK.update({f"shoulder.{_s}": f"shoulder.{_s}", f"upper_arm.{_s}": f"upper_arm_fk.{_s}",
                      f"forearm.{_s}": f"forearm_fk.{_s}", f"hand.{_s}": f"hand_fk.{_s}",
                      f"thigh.{_s}": f"thigh_fk.{_s}", f"shin.{_s}": f"shin_fk.{_s}", f"foot.{_s}": f"foot_fk.{_s}",
                      f"toe.{_s}": f"toe_fk.{_s}"})
    RIGIFY_DEF.update({f"{r}.{_s}": f"DEF-{r}.{_s}" for r in ("shoulder", "upper_arm", "forearm", "hand", "thigh",
                                                              "shin", "foot", "toe")})

_SKIP = re.compile(r"twist|ik|pole|end$|nub|mch|org|tweak|wgt|target|roll|parent|helper|socket|ctrl", re.I)
_PAT = [  # order matters (UpLeg before Leg, ForeArm before Arm)
    ("thigh", r"upleg|thigh|upperleg"), ("shin", r"leg$|calf|shin|lowerleg|knee"),
    ("toe", r"toe|ball"), ("foot", r"foot|ankle"),
    ("shoulder", r"shoulder|clavicle|collar"), ("forearm", r"forearm|lowerarm|elbow"),
    ("upper_arm", r"upperarm|upper_arm|arm$|uparm"), ("hand", r"hand$|hand_[lr]$|hand\.[lr]$|wrist"),
    ("head", r"^head$|:head$|head$"), ("neck", r"neck"), ("pelvis", r"hips$|pelvis$|^hip$"),
]


def _side(name):
    n = name.split(":")[-1]
    if re.search(r"(^|[._\- ])l($|[._\- ])|left|\.l$|_l$", n, re.I):
        return "L"
    if re.search(r"(^|[._\- ])r($|[._\- ])|right|\.r$|_r$", n, re.I):
        return "R"
    return None


def guess_by_name(arm):
    bones = arm.data.bones
    m = {}
    spine_chain = []
    for b in bones:
        n = b.name.split(":")[-1]
        if _SKIP.search(n):
            continue
        if re.search(r"spine|chest", n, re.I):
            spine_chain.append(b)
            continue
        for role, pat in _PAT:
            if re.search(pat, n, re.I):
                side = _side(n) if role not in ("head", "neck", "pelvis") else None
                key = role if side is None else f"{role}.{side}"
                if role not in ("head", "neck", "pelvis") and side is None:
                    break
                m.setdefault(key, b.name)
                break
    if spine_chain:
        spine_chain.sort(key=lambda b: len(b.parent_recursive))
        m["spine"] = spine_chain[0].name
        if len(spine_chain) > 1:
            m["chest"] = spine_chain[-1].name
    return m


def guess_by_topology(arm):
    """Fallback for meaningless names: branch structure + rest positions (+X = character's left)."""
    bones = arm.data.bones
    roots = [b for b in bones if b.parent is None]
    pelvis = None
    stack = list(roots)
    while stack:
        b = stack.pop(0)
        if len(b.children) >= 3:
            pelvis = b
            break
        stack.extend(b.children)
    if pelvis is None:
        return {}
    m = {"pelvis": pelvis.name}

    def chain(b, n):
        out = [b]
        while len(out) < n and len(out[-1].children) >= 1:
            out.append(sorted(out[-1].children, key=lambda c: -len(c.children_recursive))[0])
        return out

    up = [c for c in pelvis.children if c.tail_local.z > c.head_local.z + 0.01]
    down = [c for c in pelvis.children if c.tail_local.z < c.head_local.z - 0.01]
    for leg in down[:2]:
        side = "L" if leg.tail_local.x > 0 else "R"
        for role, bb in zip(("thigh", "shin", "foot", "toe"), chain(leg, 4)):
            m[f"{role}.{side}"] = bb.name
    if up:
        spine = [up[0]]
        while len(spine[-1].children) == 1:
            spine.append(spine[-1].children[0])
        chest = spine[-1]
        m["spine"] = spine[0].name
        m["chest"] = chest.name
        for c in chest.children:
            if abs(c.tail_local.x) < 0.02 and c.tail_local.z > c.head_local.z:
                nk = chain(c, 2)
                m["neck"] = nk[0].name
                m["head"] = nk[-1].name
            else:
                side = "L" if c.tail_local.x > 0 else "R"
                for role, bb in zip(("shoulder", "upper_arm", "forearm", "hand"), chain(c, 4)):
                    m[f"{role}.{side}"] = bb.name
    return m


def guess_roles(arm, mode="B0"):
    names = set(arm.data.bones.keys())
    if "torso" in names and "thigh_fk.L" in names:
        return (dict(RIGIFY_DEF) if mode == "B0DEF" else dict(RIGIFY_FK)), "rigify"
    m = guess_by_name(arm)
    if len(m) >= len(ROLES):
        return m, "names"
    t = guess_by_topology(arm)
    return t, "topology"


# ----------------------------------------------------------------------------------- canonical model
class CanonRig:
    """Retarget model: canonical (T-pose, -Y facing) joint rotations -> armature-space bone matrices."""

    def __init__(self, arm, rolemap):
        self.arm = arm
        self.map = {r: b for r, b in rolemap.items() if b in arm.data.bones}
        ab = arm.data.bones
        self.Rrest = {r: np.array(ab[b].matrix_local.to_3x3()) for r, b in self.map.items()}
        self.head = {r: np.array(ab[b].head_local) for r, b in self.map.items()}
        tail = {r: np.array(ab[b].tail_local) for r, b in self.map.items()}
        child = {}
        for r in ROLES:
            p = ROLE_PARENT[r]
            if p and r in self.map and p in self.map and p not in child:
                if not (p == "chest" and r != "neck") and not (p == "pelvis" and r != "spine"):
                    child[p] = r
        self.align = {}
        for r in self.map:
            if r in CANON_DIR:
                d = (self.head[child[r]] - self.head[r]) if r in child else (tail[r] - self.head[r])
                self.align[r] = between(d, CANON_DIR[r]).as_matrix()
            else:
                self.align[r] = np.eye(3)
        # canonical rest joint positions (arms/legs straightened to the canonical directions)
        self.c = {}
        for r in ORDER:
            if r not in self.map:
                continue
            p = self._mapped_parent(r)
            if p is None:
                self.c[r] = self.head[r].copy()
            else:
                self.c[r] = self.c[p] + self.align[p] @ (self.head[r] - self.head[p])
        self.midhip_c = (self.c["thigh.L"] + self.c["thigh.R"]) / 2
        self.rest_midhip = (self.head["thigh.L"] + self.head["thigh.R"]) / 2
        self.len_thigh = float(np.linalg.norm(self.c["shin.L"] - self.c["thigh.L"]))
        self.len_shin = float(np.linalg.norm(self.c["foot.L"] - self.c["shin.L"]))
        self.ankle_h = float(self.c["foot.L"][2])

    def _mapped_parent(self, r):
        p = ROLE_PARENT[r]
        while p is not None and p not in self.map:
            p = ROLE_PARENT[p]
        return p

    def fk(self, root, yaw, Q):
        """root: mid-hip position (armature space), yaw: heading about Z (armature space),
        Q: role -> local scipy Rotation. Returns (A abs rotation 3x3 per role, p head position per role)."""
        A, p = {}, {}
        I = np.eye(3)
        for r in ORDER:
            q = Q.get(r)
            qm = q.as_matrix() if q is not None else I
            par = ROLE_PARENT[r]
            if par is None:
                A[r] = Rot.from_euler("z", yaw).as_matrix() @ qm
                p[r] = np.asarray(root, float) + A[r] @ (self.c[r] - self.midhip_c)
                continue
            A[r] = A[par] @ qm
            if r in self.map:
                mp = self._mapped_parent(r)
                p[r] = p[mp] + A[mp] @ (self.c[r] - self.c[mp])
        return A, p

    def targets(self, A, p):
        """Armature-space 4x4 bone matrices for every mapped role."""
        T = {}
        for r in self.map:
            M = np.eye(4)
            M[:3, :3] = A[r] @ self.align[r] @ self.Rrest[r]
            M[:3, 3] = p[r]
            T[r] = M
        return T

    def two_bone_ik(self, A, p, side, target):
        """Move the leg so the ankle reaches `target` (armature space); knee stays in its current plane."""
        h = p[f"thigh.{side}"]
        k0 = p[f"shin.{side}"]
        l1, l2 = self.len_thigh, self.len_shin
        v = target - h
        d = float(np.linalg.norm(v))
        u = v / max(d, 1e-9)
        d = min(max(d, abs(l1 - l2) + 1e-4), l1 + l2 - 1e-4)
        w = (k0 - h) - np.dot(k0 - h, u) * u
        if np.linalg.norm(w) < 1e-6:
            w = A["pelvis"] @ np.array([0.0, -1.0, 0.0])
            w = w - np.dot(w, u) * u
        w /= np.linalg.norm(w)
        a = (l1 * l1 - l2 * l2 + d * d) / (2 * d)
        hh = math.sqrt(max(l1 * l1 - a * a, 0.0))
        k = h + a * u + hh * w
        ank = h + d * u
        R1 = between(k0 - h, k - h).as_matrix()
        th, sh = f"thigh.{side}", f"shin.{side}"
        A[th] = R1 @ A[th]
        old_shin = R1 @ (p[f"foot.{side}"] - k0)
        R2 = between(old_shin, ank - k).as_matrix()
        A[sh] = R2 @ R1 @ A[sh]
        p[sh] = k
        foot = f"foot.{side}"
        p[foot] = ank
        if f"toe.{side}" in p:
            p[f"toe.{side}"] = ank + A[foot] @ (self.c[f"toe.{side}"] - self.c[foot])
        return float(np.linalg.norm(ank - target))


# ----------------------------------------------------------------------------------- keyer
def bake_targets(arm, canon, frames, extra_props=None):
    """Write per-frame armature-space targets as keys. frames: list of {role: 4x4}.

    Phase 1 poses the rig level by level (anatomical depth), letting Blender resolve constraint-driven
    parents, and reads back matrix_basis. Phase 2 writes LINEAR keys in bulk (layered-action API)."""
    sc = bpy.context.scene
    if arm.animation_data and arm.animation_data.action:
        arm.animation_data.action = None
    levels = {}
    for r in canon.map:
        levels.setdefault(_depth(r), []).append(r)
    lv = [levels[k] for k in sorted(levels)]
    pbs = {r: arm.pose.bones[b] for r, b in canon.map.items()}
    for pb in pbs.values():
        pb.rotation_mode = "QUATERNION"
    n = len(frames)
    loc = {r: np.zeros((n, 3)) for r in pbs}
    rot = {r: np.zeros((n, 4)) for r in pbs}
    for i, T in enumerate(frames):
        for level in lv:
            for r in level:
                pbs[r].matrix = mathutils.Matrix(T[r].tolist())
            bpy.context.view_layer.update()
        for r, pb in pbs.items():
            l_, q_, _s = pb.matrix_basis.decompose()
            loc[r][i] = l_
            q = np.array(q_)
            if i and np.dot(q, rot[r][i - 1]) < 0:
                q = -q
            rot[r][i] = q
    f0 = sc.frame_start
    for r, pb in pbs.items():
        pb.location = loc[r][0]
        pb.rotation_quaternion = rot[r][0]
        pb.keyframe_insert("location", frame=f0)
        pb.keyframe_insert("rotation_quaternion", frame=f0)
    _bulk(arm, {(f'pose.bones["{canon.map[r]}"].location', j): loc[r][:, j] for r in pbs for j in range(3)}, f0)
    _bulk(arm, {(f'pose.bones["{canon.map[r]}"].rotation_quaternion', j): rot[r][:, j] for r in pbs for j in range(4)}, f0)
    return loc, rot


def _bulk(obj, channels, f0):
    from common.bpyutil import fcurves_of
    fcs = {(fc.data_path, fc.array_index): fc for fc in fcurves_of(obj)}
    for key, vals in channels.items():
        fc = fcs[key]
        fc.keyframe_points.clear()
        n = len(vals)
        fc.keyframe_points.add(n)
        co = np.empty(2 * n)
        co[0::2] = f0 + np.arange(n)
        co[1::2] = vals
        fc.keyframe_points.foreach_set("co", co)
        fc.keyframe_points.foreach_set("interpolation", [1] * n)  # LINEAR
        fc.update()


def key_object_matrices(obj, mats, f0):
    """Key an object's world transform per frame (location + quaternion), LINEAR."""
    obj.rotation_mode = "QUATERNION"
    n = len(mats)
    L = np.zeros((n, 3))
    Qa = np.zeros((n, 4))
    for i, M in enumerate(mats):
        l_, q_, _s = mathutils.Matrix(M.tolist()).decompose()
        L[i] = l_
        q = np.array(q_)
        if i and np.dot(q, Qa[i - 1]) < 0:
            q = -q
        Qa[i] = q
    obj.location = L[0]
    obj.rotation_quaternion = Qa[0]
    obj.keyframe_insert("location", frame=f0)
    obj.keyframe_insert("rotation_quaternion", frame=f0)
    _bulk(obj, {("location", j): L[:, j] for j in range(3)}, f0)
    _bulk(obj, {("rotation_quaternion", j): Qa[:, j] for j in range(4)}, f0)
