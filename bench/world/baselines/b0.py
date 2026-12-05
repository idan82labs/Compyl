"""B0 planner (R3 §6, implemented as written) -- pure numpy; produces per-frame canonical poses.

B0 rules (R3 §6):
  1. Root translated linearly between waypoints at constant height (the start height; terrain ignored),
     constant speed (default walking speed 1.35 m/s; no speed is given by the task).
  2. Looping in-place canned walk (0.70 m step, 1.07 s stride) time-scaled so that a whole number of
     cycles spans each walk segment (loops cleanly); stride length is not adapted.
  3. Action poses (sit, reach, crouch, landing, push, grab) placed at target transforms and eased
     (cubic ease-in/out, i.e. Blender's default Bezier between two keys) -- including jump apexes.
  4. No IK, no contact enforcement, no physics.
  5. Carried props parented to the hand at grasp; pushed props translated in lockstep with the root.
  6. Gravity value ignored.
B0 reads only task.json (object origins, bounding boxes and the goal), never the scene meshes.
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from baselines import clip

SPEED = 1.35          # default walking speed (R3 §1.2.2 auto speed on Earth)
BLEND_S = 0.25        # pose cross-fade at segment boundaries
SIT_HIP_ABOVE_SEAT = 0.10
REACH_STANDOFF = 0.30
PUSH_STANDOFF = 0.60
PUSH_SPEED = 0.6
CARRY_STANDOFF = 0.45
PLACE_STANDOFF = 0.40
SHOULDER_HALF = 0.17  # reference skeleton


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_of(d):
    return math.atan2(d[0], -d[1])


def qslerp(q0, q1, w):
    out = {}
    for r in set(q0) | set(q1):
        a = q0.get(r, clip.I)
        b = q1.get(r, clip.I)
        out[r] = a * Rot.from_rotvec(w * (a.inv() * b).as_rotvec())
    return out


class Plan:
    """Sequence of segments. Each segment maps local time tau -> state dict(xy, z, yaw, Q, tags)."""

    def __init__(self, fps, rest_mh, z0):
        self.fps = fps
        self.rest = rest_mh      # rest mid-hip height above the rig origin (armature space)
        self.z0 = z0             # B0 constant reference height (start support height)
        self.segs = []
        self.state = None

    def z_ratio(self, r, base=None):
        return (self.z0 if base is None else base) + r * self.rest

    def add(self, dur, fn, tags=None):
        self.segs.append((dur, fn, tags or {}))
        self.state = fn(dur)
        return self.state

    def last(self):
        return self.state

    def idle(self, dur, xy, yaw, base=None):
        Q, r = clip.idle_pose()
        z = self.z_ratio(r, base)
        gz = self.z0 if base is None else base
        return self.add(dur, lambda t: dict(xy=np.array(xy, float), z=z, yaw=yaw, Q=Q, ground=gz, loco=True))

    def turn(self, dur, xy, yaw0, yaw1, base=None):
        Q, r = clip.idle_pose()
        z = self.z_ratio(r, base)
        d = wrap(yaw1 - yaw0)
        if abs(abs(d) - math.pi) < 1e-6:
            d = math.pi
        gz = self.z0 if base is None else base
        return self.add(dur, lambda t: dict(xy=np.array(xy, float), z=z, yaw=yaw0 + d * clip.smoothstep(t / dur), Q=Q, ground=gz, loco=True))

    def walk(self, pts, speed=SPEED, upper=None, tags=None, base=None):
        pts = [np.array(p[:2], float) for p in pts]
        seg = [pts[i + 1] - pts[i] for i in range(len(pts) - 1)]
        lens = [float(np.linalg.norm(s)) for s in seg]
        L = sum(lens)
        T = L / speed
        n = max(1, round(T / clip.STRIDE_S))
        yaws = [yaw_of(s) for s in seg]
        cum = np.concatenate([[0.0], np.cumsum(lens)])

        def fn(t):
            dist = min(speed * t, L)
            i = min(int(np.searchsorted(cum, dist, side="right") - 1), len(seg) - 1)
            xy = pts[i] + seg[i] / max(lens[i], 1e-9) * (dist - cum[i])
            yaw = yaws[i]
            for k in range(1, len(seg)):  # ease heading over +-0.2 s around each corner
                tc = cum[k] / speed
                if abs(t - tc) < 0.2:
                    a, b = yaws[k - 1], yaws[k]
                    yaw = a + wrap(b - a) * clip.smoothstep((t - tc + 0.2) / 0.4)
                elif t >= tc + 0.2:
                    yaw = yaws[k]
            Q, r, (dx, dy) = clip.walk_pose(n * t / T)
            k = self.rest / clip.REF["hip_h"]          # clip offsets are authored on the reference skeleton
            left = np.array([math.cos(yaw), math.sin(yaw)])
            fwd = np.array([math.sin(yaw), -math.cos(yaw)])
            xy = xy + k * (dx * left + dy * fwd)
            if upper:
                Q = dict(Q)
                Q.update(upper)
            return dict(xy=xy, z=self.z_ratio(r, base), yaw=yaw, Q=Q, ground=self.z0 if base is None else base, loco=True)
        return self.add(T, fn, tags)

    def keys(self, keys, tags=None):
        """keys: [(t, xy, z, yaw, Q[, ground])] with t relative to the segment start; cubic ease between keys.

        ground = the support height the key is authored against (default: the B0 start height);
        None marks an airborne interval (from that key to the next). Only B1 reads it.
        """
        ts = [k[0] for k in keys]
        gr = [k[5] if len(k) > 5 else self.z0 for k in keys]

        def fn(t):
            if t <= ts[0]:
                k = keys[0]
                return dict(xy=np.array(k[1], float), z=k[2], yaw=k[3], Q=k[4], ground=gr[0])
            for i in range(len(keys) - 1):
                if t <= ts[i + 1]:
                    a, b = keys[i], keys[i + 1]
                    w = clip.smoothstep((t - a[0]) / (b[0] - a[0]))
                    return dict(xy=(1 - w) * np.array(a[1], float) + w * np.array(b[1], float),
                                z=(1 - w) * a[2] + w * b[2], yaw=a[3] + wrap(b[3] - a[3]) * w, Q=qslerp(a[4], b[4], w),
                                ground=gr[i])
            k = keys[-1]
            return dict(xy=np.array(k[1], float), z=k[2], yaw=k[3], Q=k[4], ground=gr[-1])
        return self.add(ts[-1], fn, tags)

    def sample(self):
        """Per-frame states with BLEND_S pose cross-fades at segment boundaries."""
        total = sum(d for d, _, _ in self.segs)
        nf = int(math.floor(total * self.fps + 1e-9)) + 1
        bounds = np.concatenate([[0.0], np.cumsum([d for d, _, _ in self.segs])])
        out = []
        for f in range(nf):
            t = f / self.fps
            i = min(int(np.searchsorted(bounds, t, side="right") - 1), len(self.segs) - 1)
            dur, fn, tags = self.segs[i]
            tau = t - bounds[i]
            st = dict(fn(tau))
            if i > 0 and tau < BLEND_S:
                prev = self.segs[i - 1][1](self.segs[i - 1][0])
                w = clip.smoothstep(tau / BLEND_S)
                st["Q"] = qslerp(prev["Q"], st["Q"], w)
                st["z"] = (1 - w) * prev["z"] + w * st["z"]
            st["t"] = t
            st["seg"] = i
            st["tags"] = tags
            out.append(st)
        return out


def plan(task, rest_mh):
    """Return (frames, prop_rules). prop_rules describe B0 prop handling for the runner."""
    st = task["character"]["start"]
    x0 = np.array(st["position"][:2], float)
    z0 = float(st["position"][2])
    yaw0 = float(st["heading_rad"])
    P = Plan(task["world"]["fps"], rest_mh, z0)
    g = task["goal"]
    objs = task["objects"]
    scen = task["scenario"]
    props = {}
    fwd0 = np.array([math.sin(yaw0), -math.cos(yaw0)])
    if g["type"] == "walk_to":
        P.idle(0.5, x0, yaw0)
        pts = [x0] + [np.array(w[:2]) for w in g.get("waypoints", [])]
        if np.linalg.norm(pts[-1] - np.array(g["position"][:2])) > 1e-6:
            pts.append(np.array(g["position"][:2]))
        s = P.walk(pts)
        P.idle(0.4 if "final_heading_rad" in g else 1.0, s["xy"], s["yaw"])
        if "final_heading_rad" in g:
            P.turn(1.0, s["xy"], s["yaw"], g["final_heading_rad"])
            P.idle(0.8, s["xy"], g["final_heading_rad"])
    elif g["type"] == "sit_then_stand":
        P.idle(0.6, x0, yaw0)
        Qi, _ = clip.idle_pose()
        seat = np.array(g["seat_point"], float)
        zs = seat[2] + SIT_HIP_ABOVE_SEAT
        zst = z0 + rest_mh
        P.keys([(0.0, x0, zst, yaw0, Qi), (1.4, seat[:2], zs, yaw0, clip.sit_pose()), (2.6, seat[:2], zs, yaw0, clip.sit_pose()),
                (4.0, x0, zst, yaw0, Qi), (4.8, x0, zst, yaw0, Qi)])
    elif g["type"] == "touch":
        cup = np.array(g["target_point"], float)
        tb = objs["table"]["bbox_world"]
        stand = np.array([cup[0] + SHOULDER_HALF, tb[1][1] + REACH_STANDOFF])
        P.idle(0.5, x0, yaw0)
        s = P.walk([x0, stand])
        P.idle(0.3, s["xy"], s["yaw"])
        Qi, _ = clip.idle_pose()
        Qr, rr = clip.reach_pose("R")
        z = z0 + rest_mh
        P.keys([(0.0, stand, z, s["yaw"], Qi), (1.0, stand, z0 + rr * rest_mh, s["yaw"], Qr),
                (2.0, stand, z0 + rr * rest_mh, s["yaw"], Qr), (3.0, stand, z, s["yaw"], Qi), (3.5, stand, z, s["yaw"], Qi)])
    elif g["type"] in ("jump_down", "jump_up"):
        land = np.array(g["position"], float)
        z1 = land[2]
        Qi, _ = clip.idle_pose()
        Qc, rc = clip.crouch_pose(1.0)
        Qe, re_ = clip.extend_pose()
        Qt, _ = clip.tuck_pose()
        mid = (x0 + land[:2]) / 2
        apex = max(z0, z1) + rest_mh + 0.30
        P.keys([(0.0, x0, z0 + rest_mh, yaw0, Qi), (0.5, x0, z0 + rest_mh, yaw0, Qi), (1.0, x0, z0 + rc * rest_mh, yaw0, Qc),
                (1.25, x0, z0 + re_ * rest_mh, yaw0, Qe, None), (1.55, mid, apex, yaw0, Qt, None),
                (1.85, land[:2], z1 + rc * rest_mh, yaw0, Qc, z1),
                (2.5, land[:2], z1 + rest_mh, yaw0, Qi, z1), (3.2, land[:2], z1 + rest_mh, yaw0, Qi, z1)])
    elif g["type"] == "push":
        cb = objs["crate"]["bbox_world"]
        cx = (cb[0][0] + cb[1][0]) / 2
        stand = np.array([cx, cb[1][1] + PUSH_STANDOFF])
        disp = np.array(g["displacement"][:2], float)
        P.idle(0.5, x0, yaw0)
        s = P.walk([x0, stand])
        Qi, _ = clip.idle_pose()
        Qp = dict(Qi)
        Qp.update(clip.push_upper())
        z = z0 + rest_mh
        P.keys([(0.0, stand, z, s["yaw"], Qi), (0.6, stand, z, s["yaw"], Qp)])
        P.walk([stand, stand + disp], speed=PUSH_SPEED, upper=clip.push_upper(), tags={"push": stand.tolist()})
        P.keys([(0.0, stand + disp, z, s["yaw"], Qp), (0.6, stand + disp, z, s["yaw"], Qi), (1.4, stand + disp, z, s["yaw"], Qi)])
        props["crate"] = {"rule": "lockstep", "tag": "push"}
    elif g["type"] == "carry":
        bb = objs[g["object"]]["bbox_world"]
        bx = (bb[0][0] + bb[1][0]) / 2
        stand = np.array([bx, bb[1][1] + CARRY_STANDOFF])
        tb = objs[g["place_on"]]["bbox_world"]
        tx = (tb[0][0] + tb[1][0]) / 2
        place = np.array([tx, tb[1][1] + PLACE_STANDOFF])
        P.idle(0.5, x0, yaw0)
        s = P.walk([x0, stand])
        Qi, _ = clip.idle_pose()
        Qg, rg = clip.grab_pose()
        Qc = dict(Qi)
        Qc.update(clip.carry_upper())
        z = z0 + rest_mh
        P.keys([(0.0, stand, z, s["yaw"], Qi), (0.8, stand, z0 + rg * rest_mh, s["yaw"], Qg)])
        P.keys([(0.0, stand, z0 + rg * rest_mh, s["yaw"], Qg), (0.7, stand, z, s["yaw"], Qc)], tags={"attach": g["object"]})
        P.walk([stand, place], upper=clip.carry_upper(), tags={"attach": g["object"]})
        P.keys([(0.0, place, z, s["yaw"], Qc), (0.8, place, z0 + rg * rest_mh, s["yaw"], Qg)], tags={"attach": g["object"]})
        P.keys([(0.0, place, z0 + rg * rest_mh, s["yaw"], Qg), (0.8, place, z, s["yaw"], Qi), (1.3, place, z, s["yaw"], Qi)])
        props[g["object"]] = {"rule": "parent_right_hand", "tag": "attach"}
    else:
        raise KeyError(g["type"])
    _ = (scen, fwd0)
    return P.sample(), props


def hold(task, rest_mh, dur=3.0):
    """Null control (not a baseline): stand still in the idle pose at the start for `dur` seconds.

    Physically trivial motion; used to show the verifier can PASS the physical metrics (only the
    task metric is expected to fail)."""
    st = task["character"]["start"]
    P = Plan(task["world"]["fps"], rest_mh, float(st["position"][2]))
    P.idle(dur, np.array(st["position"][:2], float), float(st["heading_rad"]))
    return P.sample(), {}


def clip_control(task, rest_mh, cycles=4):
    """Control (not a baseline): the canned walk at its own natural speed for a whole number of cycles
    along the start heading, so there is no stride/speed mismatch. Isolates what the canned clip itself
    scores (clip quality) from what B0's rules add (mismatch, terrain, gravity)."""
    st = task["character"]["start"]
    x0 = np.array(st["position"][:2], float)
    yaw0 = float(st["heading_rad"])
    P = Plan(task["world"]["fps"], rest_mh, float(st["position"][2]))
    k = rest_mh / clip.REF["hip_h"]
    stride = 2 * clip.STEP_M * k
    fwd = np.array([math.sin(yaw0), -math.cos(yaw0)])
    P.idle(0.5, x0, yaw0)
    s = P.walk([x0, x0 + fwd * stride * cycles], speed=stride / clip.STRIDE_S)
    P.idle(1.0, s["xy"], s["yaw"])
    return P.sample(), {}
