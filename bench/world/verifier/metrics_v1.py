"""FROZEN judge v1 (wb-verifier 1.0), kept unchanged so v1 results stay reproducible; the live judge is metrics.py.

World-Bench T4 motion metrics (R3 §4), computed from evaluated Blender data (see extract.py).

Everything here is numpy. Formulas are documented per metric in README.md; thresholds are those of
R3 §4 unless marked [verifier choice]. Conventions: u = -g/|g| (declared task gravity), BW = M_body*|g|,
"tangential" = projection onto the plane orthogonal to u.
"""
import math

import numpy as np
from scipy.spatial import ConvexHull

from verifier.geometry import SceneGeom

H_CONTACT = 0.005      # m, R3 §4 contact height (CLoSD)
V_PLANT = 0.10         # m/s, R3 §4 contact tangential speed
MIN_PHASE_S = 0.10     # s, [verifier choice] minimum duration of a ground-contact phase for skate
KRAM = [(0.1, 1.13), (0.2, 0.83), (0.4, 0.56), (0.5, 0.56), (0.6, 0.53), (0.8, 0.49), (1.0, 0.45)]  # R3 §1.2.2
ORDER = {"PASS": 0, "N/A": 0, "WARN": 1, "FAIL": 2}


def runs(mask):
    out, start = [], None
    for i, m in enumerate(mask):
        if m and start is None:
            start = i
        if not m and start is not None:
            out.append((start, i - 1))
            start = None
    if start is not None:
        out.append((start, len(mask) - 1))
    return out


def tangential(v, u):
    return v - np.einsum("...k,k->...", v, u)[..., None] * u


def central_acc(x, dt):
    a = np.full_like(x, np.nan)
    a[1:-1] = (x[2:] - 2 * x[1:-1] + x[:-2]) / (dt * dt)
    return a


def central_vel(x, dt):
    v = np.empty_like(x)
    v[1:-1] = (x[2:] - x[:-2]) / (2 * dt)
    v[0] = (x[1] - x[0]) / dt
    v[-1] = (x[-1] - x[-2]) / dt
    return v


def rot_angle(R):
    c = (np.trace(R, axis1=-2, axis2=-1) - 1) / 2
    return np.arccos(np.clip(c, -1, 1))


def kram_fr_tr(g_ratio):
    xs = [k[0] for k in KRAM]
    ys = [k[1] for k in KRAM]
    return float(np.interp(g_ratio, xs, ys))


def metric(mid, name, verdict, value, limit, unit, frames=None, message="", **details):
    return {"id": mid, "name": name, "verdict": verdict, "value": value, "limit": limit, "unit": unit,
            "worst_frames": frames, "message": message, "details": details}


def _r(x, n=4):
    if x is None or (isinstance(x, float) and not math.isfinite(x)):
        return None if x is None else str(x)
    return round(float(x), n)


class Ctx:
    def __init__(self, X, truth, task):
        self.X, self.truth, self.task = X, truth, task
        self.frames = X["frames"]
        self.T = len(self.frames)
        self.fps = float(X["fps"])
        self.dt = 1.0 / self.fps
        gv = np.array(task["world"]["gravity"], float)
        self.gv = gv
        self.g = float(np.linalg.norm(gv))
        self.u = -gv / self.g
        a = np.array([1.0, 0, 0]) if abs(self.u[0]) < 0.9 else np.array([0, 1.0, 0])
        self.e1 = a - np.dot(a, self.u) * self.u
        self.e1 /= np.linalg.norm(self.e1)
        self.e2 = np.cross(self.u, self.e1)
        self.V = X["verts"]
        self.geom = SceneGeom()
        for name, s in X["geom_src"].items():
            self.geom.add(name, s["verts"], s["faces"], s["mats"])
        objs = task.get("objects", {})
        self.props = sorted(set(self.geom.names(static=False)) | {n for n, o in objs.items() if o.get("role") == "prop"
                                                                  and n in self.geom.objects})
        self.static = [n for n in self.geom.names(static=True) if n not in self.props]
        self.M = float(X["seg_mass"].sum())
        self.BW = self.M * self.g
        self.sole = {s: np.array(truth["sole_vertices"][s]["all"]) for s in "LR"}
        self.sole_all = np.concatenate([self.sole["L"], self.sole["R"]])
        self.hand = {s: np.array(truth["hand_vertices"][s]) for s in "LR"}
        self.hand_all = np.concatenate([self.hand["L"], self.hand["R"]])
        self.seat = np.array(truth["seat_vertices"])
        self._compute()

    def f(self, i):
        return int(self.frames[i])

    def fr(self, a, b):
        return [self.f(a), self.f(b)]

    def _compute(self):
        T, V, u = self.T, self.V, self.u
        nv = V.shape[1]
        self.gap_static = np.zeros((T, nv))
        self.gap_prop = {p: np.zeros((T, nv)) for p in self.props}
        self.sole_h = np.zeros((T, len(self.sole_all)))
        self.sole_obj = np.empty((T, len(self.sole_all)), dtype=object)
        allnames = self.static + self.props
        for t in range(T):
            self.gap_static[t] = self.geom.signed_gap(V[t], t, self.static) if self.static else np.inf
            for p in self.props:
                self.gap_prop[p][t] = self.geom.signed_gap(V[t], t, [p])
            S = V[t, self.sole_all]
            d, who, names = self.geom.ray_down(S, t, u, allnames)
            gs = np.minimum(self.gap_static[t, self.sole_all],
                            np.min([self.gap_prop[p][t, self.sole_all] for p in self.props], axis=0) if self.props else np.inf)
            self.sole_h[t] = np.where(gs < 0, gs, d)
            self.sole_obj[t] = [names[w] if w >= 0 else None for w in who]
        self.gap_any = self.gap_static.copy()
        for p in self.props:
            self.gap_any = np.minimum(self.gap_any, self.gap_prop[p])
        self.contact_any = (self.gap_any <= H_CONTACT).any(axis=1)
        self.flight = ~self.contact_any
        self.depth = np.maximum(0.0, -self.gap_any)
        # CoM and segment kinematics
        self.seg = self.X["seg_com"]
        self.m = self.X["seg_mass"]
        self.com = (self.seg * self.m[None, :, None]).sum(axis=1) / self.M
        self.seg_acc = central_acc(self.seg, self.dt)
        self.com_acc = central_acc(self.com, self.dt)
        # flight phases (no body vertex within 5 mm of anything)
        self.flights = [r for r in runs(self.flight)]
        self.impact = np.zeros(T, bool)
        for a, b in self.flights:
            for k in (a - 1, a, b, b + 1):
                for j in (k - 1, k, k + 1):
                    if 0 <= j < T:
                        self.impact[j] = True
        self._props()

    def _props(self):
        """Prop interaction forces (R3 §5.2 step 3): carried -> m(g - a) at the hands; pushed/sliding ->
        m*a_h + mu*m*g*v_hat (horizontal) at the hands. Uses task-declared mass and friction."""
        T = self.T
        self.F_prop = np.zeros((T, 3))      # force exerted ON the body by props
        self.N_prop_pt = np.zeros((T, 3))   # application point
        self.prop_state = {}
        objs = self.task.get("objects", {})
        for p in self.props:
            mass = float(objs.get(p, {}).get("mass_kg", 0.0))
            mu = float(objs.get(p, {}).get("friction", 0.5))
            c = np.array([self.geom.centroid_world(p, t) for t in range(T)])
            acc = central_acc(c, self.dt)
            vel = central_vel(c, self.dt)
            sup = np.zeros(T)
            for t in range(T):
                Pw = self.geom.verts_world(p, t)
                g_in = self.geom.signed_gap(Pw, t, self.static) if self.static else np.full(len(Pw), np.inf)
                d, _, _ = self.geom.ray_down(Pw, t, self.u, self.static)
                sup[t] = float(np.min(np.where(g_in < 0, g_in, d)))
            hand_gap = self.gap_prop[p][:, self.hand_all].min(axis=1)
            body_gap = self.gap_prop[p].min(axis=1)
            disp = np.r_[0.0, np.linalg.norm(np.diff(c, axis=0), axis=1)]
            Rm = self.geom.objects[p]["mats"][:, :3, :3]
            rot = np.r_[0.0, rot_angle(np.einsum("tij,tkj->tik", Rm[1:], Rm[:-1]))]
            moving = (disp > 1e-3) | (rot > math.radians(0.5))
            supported = sup <= H_CONTACT
            touching = body_gap <= 0.01
            self.prop_state[p] = dict(centroid=c, sup=sup, hand_gap=hand_gap, body_gap=body_gap, moving=moving,
                                      supported=supported, touching=touching, mass=mass, mu=mu)
            if mass <= 0:
                continue
            for t in range(1, T - 1):
                if not touching[t]:
                    continue
                if not supported[t]:
                    F = mass * (self.gv - acc[t])
                else:
                    vh = tangential(vel[t], self.u)
                    sp = np.linalg.norm(vh)
                    fh = tangential(mass * acc[t], self.u)
                    if sp > 0.01:
                        fh = fh + mu * mass * self.g * vh / sp
                    F = -fh
                near = np.where(self.gap_prop[p][t] <= 0.02)[0]
                pt = self.V[t, near].mean(axis=0) if len(near) else c[t]
                # accumulate (single prop in practice)
                self.N_prop_pt[t] = pt
                self.F_prop[t] += F


# ------------------------------------------------------------------------------------------- metrics
def m1_skate(C):
    u = C.u
    minlen = max(2, int(math.ceil(MIN_PHASE_S * C.fps)))
    P = C.V[:, C.sole_all]                      # (T, ns, 3)
    vel = tangential(central_vel(P, C.dt), u)
    spd = np.linalg.norm(vel, axis=2)
    near = C.sole_h <= H_CONTACT
    planted = near & (spd <= V_PLANT)
    state = np.zeros(near.shape, np.int8)
    worst = (0.0, None, None)
    steps, D_all = [], []
    strict_steps = []
    for j in range(P.shape[1]):
        for a, b in runs(near[:, j]):
            if b - a + 1 < minlen:
                continue
            state[a:b + 1, j] = np.where(spd[a:b + 1, j] <= V_PLANT, 1, 2)
            d = np.linalg.norm(tangential(np.diff(P[a:b + 1, j], axis=0), u), axis=1)
            steps.append(d)
            D = float(np.linalg.norm(tangential(P[b, j] - P[a, j], u)))
            D_all.append(D)
            if D > worst[0]:
                worst = (D, a, b)
        for a, b in runs(planted[:, j]):
            if b > a:
                strict_steps.append(np.linalg.norm(tangential(np.diff(P[a:b + 1, j], axis=0), u), axis=1))
    if not steps:
        return metric("M1_skate", "Foot skate", "N/A", None, None, "m", message="no ground-contact phase >= 100 ms",
                      ), state
    allsteps = np.concatenate(steps)
    mean_mm30 = float(allsteps.mean() * 1000 * C.fps / 30.0)
    Dmax = worst[0]
    strict_mean = float(np.concatenate(strict_steps).mean() * 1000 * C.fps / 30.0) if strict_steps else 0.0
    if Dmax > 0.02:
        v = "FAIL"
    elif Dmax > 0.01 or mean_mm30 > 0.5:
        v = "WARN"
    else:
        v = "PASS"
    return metric("M1_skate", "Foot skate", v, _r(Dmax), 0.01, "m (max per-contact-phase drift)",
                  C.fr(worst[1], worst[2]) if worst[1] is not None else None,
                  f"max contact-phase drift {Dmax * 100:.1f} cm, mean {mean_mm30:.2f} mm/frame@30fps",
                  mean_mm_per_frame_30fps=_r(mean_mm30, 3), phases=len(D_all),
                  phases_over_2cm=int(sum(d > 0.02 for d in D_all)),
                  r3_strict_label_mean_mm_per_frame_30fps=_r(strict_mean, 3),
                  sliding_fraction_of_contact_frames=_r(float((state == 2).sum() / max(1, (state > 0).sum())), 3)), state


def m2_penetration(C):
    dmax_t = C.depth.max(axis=1)
    pct_t = (C.depth > 0.001).mean(axis=1) * 100
    i = int(np.argmax(dmax_t))
    dmax = float(dmax_t[i])
    pct = float(pct_t.max())
    bad = runs(dmax_t > 0.02)
    worst = max(bad, key=lambda r: dmax_t[r[0]:r[1] + 1].max()) if bad else (i, i)
    if dmax > 0.02 or pct > 1.0:
        v = "FAIL"
    elif dmax > 0.005:
        v = "WARN"
    else:
        v = "PASS"
    # which parts / objects
    parts = {}
    for pinfo in C.truth["parts"]:
        dv = C.depth[i, pinfo["vertices"]].max()
        if dv > 0.005:
            parts[pinfo["part"]] = _r(dv, 3)
    _, who, names = C.geom.signed_gap(C.V[i], i, return_obj=True)
    objs = sorted({names[w] for w, d in zip(who, C.depth[i]) if d > 0.005 and w >= 0})
    return metric("M2_penetration", "Scene penetration", v, _r(dmax), 0.005, "m (max depth)", C.fr(*worst),
                  f"max depth {dmax * 100:.1f} cm at frame {C.f(i)}, up to {pct:.1f}% of body vertices inside",
                  max_pct_vertices_inside=_r(pct, 2), mean_max_depth_m=_r(float(dmax_t.mean())),
                  frames_over_2cm=int((dmax_t > 0.02).sum()), parts_at_worst=parts, objects_at_worst=objs)


def ballistic_residual(C):
    e = np.full(C.T, np.nan)
    acc = C.com_acc
    ok = ~np.isnan(acc[:, 0])
    e[ok] = np.linalg.norm(acc[ok] - C.gv, axis=1) / C.g
    return e


def m4_ballistic(C, e):
    vals, worst = [], (0.0, None, None)
    for a, b in C.flights:
        idx = [t for t in range(a + 1, b) if not np.isnan(e[t])]   # interior flight frames
        if not idx:
            continue
        mx = float(np.max(e[idx]))
        vals += list(e[idx])
        if mx > worst[0]:
            worst = (mx, a, b)
    if not vals:
        return metric("M4_ballistic", "Ballistic consistency", "N/A", None, 0.05, "BW",
                      message="no flight phase with interior frames")
    mx = worst[0]
    v = "PASS" if mx <= 0.05 else "WARN" if mx <= 0.20 else "FAIL"
    return metric("M4_ballistic", "Ballistic consistency", v, _r(mx), 0.05, "BW (|M(c''-g)|/BW, max over flight)",
                  C.fr(worst[1], worst[2]),
                  f"no-contact CoM acceleration departs from g by {mx * 100:.0f}% BW",
                  mean=_r(float(np.mean(vals))), flight_frames=int(sum(b - a + 1 for a, b in C.flights)),
                  flight_phases=[C.fr(a, b) for a, b in C.flights])


def m3_float(C, e):
    minlen = 50e-3
    worst_gap, worst_fr, nonball = 0.0, None, []
    for a, b in C.flights:
        seg = e[a:b + 1]
        seg = seg[~np.isnan(seg)]
        ball = len(seg) > 0 and float(np.mean(seg)) <= 0.20
        if ball:
            continue
        names = C.static + C.props
        gap = max(float(C.geom.signed_gap(C.V[t], t, names, margin=np.inf).min()) for t in range(a, b + 1))
        dur = (b - a + 1) * C.dt
        nonball.append((a, b, dur, gap))
        if gap > worst_gap:
            worst_gap, worst_fr = gap, (a, b)
    if not nonball:
        return metric("M3_float", "Float (non-ballistic whole-body)", "PASS", 0.0, 0.005, "m", None,
                      "no non-ballistic whole-body float")
    long_ = [x for x in nonball if x[2] > minlen]
    v = "FAIL" if (long_ or worst_gap > 0.03) else ("WARN" if worst_gap > 0.005 else "PASS")
    tot = sum(x[2] for x in nonball)
    return metric("M3_float", "Float (non-ballistic whole-body)", v, _r(worst_gap), 0.005, "m (max gap)",
                  C.fr(*worst_fr) if worst_fr else C.fr(nonball[0][0], nonball[0][1]),
                  f"body floats up to {worst_gap * 100:.1f} cm without ballistic motion for {tot:.2f} s",
                  phases=[[C.f(a), C.f(b), _r(d, 3), _r(gp)] for a, b, d, gp in nonball][:20], total_s=_r(tot, 3))


def dynamics(C):
    """Ground reaction (normal part) and multi-body point-mass ZMP with support-polygon margin."""
    T, u, e1, e2 = C.T, C.u, C.e1, C.e2
    Fg = np.full((T, 3), np.nan)
    zmp = np.full((T, 2), np.nan)
    margin = np.full(T, np.nan)
    multilevel = np.zeros(T, bool)
    poly = [None] * T
    for t in range(1, T - 1):
        if not C.contact_any[t]:
            continue
        acc = C.seg_acc[t]
        f_i = C.m[:, None] * (acc - C.gv)                      # (Ns,3)
        F = f_i.sum(axis=0) - C.F_prop[t]
        Fg[t] = F
        cpts = C.V[t, (C.gap_static[t] <= H_CONTACT)]
        if len(cpts) == 0:
            continue
        hts = cpts @ u
        zg = float(hts.min())
        multilevel[t] = (hts.max() - zg) > 0.02
        o = zg * u
        Nm = np.cross(C.seg[t] - o, f_i).sum(axis=0)
        if C.F_prop[t].any():
            Nm -= np.cross(C.N_prop_pt[t] - o, C.F_prop[t])
        Fu = float(F @ u)
        if Fu <= 1e-9:
            continue
        # p - o = a e1 + b e2 ;  N . e1 = (p-o)x F . e1, N . e2 = ...
        # (a e1 + b e2) x F = a (e1 x F) + b (e2 x F); solve 2x2 on the e1,e2 components
        A2 = np.array([[np.cross(e1, F) @ e1, np.cross(e2, F) @ e1], [np.cross(e1, F) @ e2, np.cross(e2, F) @ e2]])
        rhs = np.array([Nm @ e1, Nm @ e2])
        try:
            ab = np.linalg.solve(A2, rhs)
        except np.linalg.LinAlgError:
            continue
        zmp[t] = ab
        pts2 = np.stack([cpts @ e1, cpts @ e2], axis=1)
        margin[t] = signed_margin(ab, pts2)
        poly[t] = pts2
    return Fg, zmp, margin, multilevel, poly


def signed_margin(p, pts):
    """Signed distance from p to the convex hull of pts (positive inside)."""
    pts = np.unique(np.round(pts, 6), axis=0)
    if len(pts) >= 3:
        try:
            h = ConvexHull(pts)
            d = pts[h.vertices]
            eq = h.equations
            s = (eq[:, :2] @ p + eq[:, 2])
            if (s <= 0).all():
                return float(-s.max())
            best = np.inf
            for i in range(len(d)):
                a, b = d[i], d[(i + 1) % len(d)]
                best = min(best, _seg_dist(p, a, b))
            return -best
        except Exception:
            pass
    if len(pts) == 1:
        return -float(np.linalg.norm(p - pts[0]))
    best = np.inf
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            best = min(best, _seg_dist(p, pts[i], pts[j]))
    return -best


def _seg_dist(p, a, b):
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0, 1)
    return float(np.linalg.norm(a + t * ab - p))


def m5_zmp(C, margin, multilevel):
    ok = ~np.isnan(margin) & ~C.impact
    if not ok.any():
        return metric("M5_zmp", "ZMP support margin", "N/A", None, 0.01, "m", message="no evaluable contact frame")
    mm = np.where(ok, margin, np.inf)
    i = int(np.argmin(mm))
    worst = float(mm[i])
    n50 = max(2, int(math.ceil(0.05 * C.fps)))
    long_bad = [r for r in runs(ok & (margin < -0.02)) if r[1] - r[0] + 1 >= n50]
    if worst < -0.05 or long_bad:
        v = "FAIL"
    elif worst < 0.01:
        v = "WARN"
    else:
        v = "PASS"
    bad = runs(ok & (margin < -0.02))
    fr = max(bad, key=lambda r: r[1] - r[0]) if bad else (i, i)
    return metric("M5_zmp", "ZMP support margin", v, _r(worst), 0.01, "m (min signed margin, + inside)", C.fr(*fr),
                  f"ZMP {abs(worst) * 100:.1f} cm {'outside' if worst < 0 else 'inside'} the support polygon at frame {C.f(i)}",
                  frames_outside_2cm=int((ok & (margin < -0.02)).sum()), evaluated_frames=int(ok.sum()),
                  multilevel_frames=int((multilevel & ok).sum()),
                  note="point-mass segments (rotational inertia neglected); multi-level contacts use the lowest "
                       "contact plane and the hull of all contacts [approximation]")


def m7u_unilateral(C, Fg):
    ok = C.contact_any.copy()
    ok[0] = ok[-1] = False
    ok &= ~C.impact
    fu = Fg @ C.u
    bad = ok & (fu <= 0)
    if not ok.any():
        return metric("M7u_unilateral", "Ground must pull (unilaterality)", "N/A", None, 0.0, "BW")
    i = int(np.nanargmin(np.where(ok, fu, np.inf)))
    v = "FAIL" if bad.any() else "PASS"
    r = runs(bad)
    return metric("M7u_unilateral", "Ground must pull (unilaterality)", v, _r(float(fu[i] / C.BW)), 0.0,
                  "BW (min normal reaction in contact)", C.fr(*max(r, key=lambda x: x[1] - x[0])) if r else C.fr(i, i),
                  f"{int(bad.sum())} contact frames need a pulling ground" if bad.any() else "normal reaction always pushes",
                  n_frames=int(bad.sum()))


def m8_grf(C, Fg):
    ok = C.contact_any.copy()
    ok[0] = ok[-1] = False
    fu = (Fg @ C.u) / C.BW
    landing = np.zeros(C.T, bool)
    for a, b in C.flights:
        if (b - a + 1) * C.dt >= 0.1:
            landing[b + 1:min(C.T, b + 1 + int(0.4 * C.fps))] = True
    if not ok.any():
        return metric("M8_grf", "Peak ground reaction", "N/A", None, None, "BW")
    vals = np.where(ok, fu, -np.inf)
    i = int(np.argmax(vals))
    pk = float(vals[i])
    lim = 4.5 if landing[i] else 1.6
    v = "FAIL" if pk > 6.0 else ("WARN" if pk > lim else "PASS")
    lw = float(np.max(np.where(ok & ~landing, fu, -np.inf))) if (ok & ~landing).any() else None
    ll = float(np.max(np.where(ok & landing, fu, -np.inf))) if (ok & landing).any() else None
    return metric("M8_grf", "Peak ground reaction", v, _r(pk, 3), lim, "BW", C.fr(i, i),
                  f"peak normal reaction {pk:.2f} BW ({'landing' if landing[i] else 'walk/stand'} phase, limit {lim})",
                  peak_non_landing_BW=_r(lw, 3), peak_landing_BW=_r(ll, 3))


def m11_pops(C):
    X = C.X
    names = X["role_names"]
    R = X["role_mats"][:, :, :3, :3]
    P = X["role_mats"][:, :, :3, 3]
    parent = {"pelvis": None, "spine": "pelvis", "chest": "spine", "neck": "chest", "head": "neck"}
    for s in "LR":
        parent.update({f"shoulder.{s}": "chest", f"upper_arm.{s}": f"shoulder.{s}", f"forearm.{s}": f"upper_arm.{s}",
                       f"hand.{s}": f"forearm.{s}", f"thigh.{s}": "pelvis", f"shin.{s}": f"thigh.{s}",
                       f"foot.{s}": f"shin.{s}", f"toe.{s}": f"foot.{s}"})
    k = {n: i for i, n in enumerate(names)}
    win = max(3, int(0.5 * C.fps))
    worst = (0.0, None, None, "")
    spikes = []
    for n in names:
        i = k[n]
        if parent.get(n) in k:
            Rr = np.einsum("tji,tjk->tik", R[:, k[parent[n]]], R[:, i])
        else:
            Rr = R[:, i]
        w = rot_angle(np.einsum("tji,tjk->tik", Rr[:-1], Rr[1:])) * C.fps   # (T-1,)
        med = np.array([np.median(w[max(0, t - win):t + win + 1]) for t in range(len(w))])
        for t in range(len(w)):
            if C.impact[t] or C.impact[t + 1]:
                continue
            spike = w[t] > max(6 * med[t], 8.0)
            if spike or w[t] > 25.0:
                spikes.append((n, t + 1, float(w[t])))   # reported at the frame the jump arrives
            if w[t] > worst[0]:
                worst = (float(w[t]), t, t + 1, n)
    # root / effector discontinuity: |dv| per frame normalised to 30 fps (= 15 m/s^2)
    dv_lim = 15.0 / C.fps
    disc = []
    for n in ("pelvis", "hand.L", "hand.R"):
        if n not in k:
            continue
        v = np.diff(P[:, k[n]], axis=0) * C.fps
        dv = np.linalg.norm(np.diff(v, axis=0), axis=1)
        for t in range(len(dv)):
            if C.impact[t + 1]:
                continue
            if dv[t] > dv_lim:
                disc.append((n, t + 1, float(dv[t] * 30.0 / C.fps)))
    v = "FAIL" if (spikes or disc) else "PASS"
    msg = []
    if spikes:
        s = max(spikes, key=lambda x: x[2])
        msg.append(f"{len(spikes)} joint-velocity spikes (worst {s[0]} {s[2]:.1f} rad/s at frame {C.f(s[1])})")
    if disc:
        d = max(disc, key=lambda x: x[2])
        msg.append(f"{len(disc)} velocity discontinuities (worst {d[0]} {d[2]:.2f} m/s per frame@30fps at frame {C.f(d[1])})")
    wf = None
    if spikes or disc:
        ts = [s[1] for s in spikes] + [d[1] for d in disc]
        wf = [C.f(min(ts)), C.f(min(max(ts) + 1, C.T - 1))]
    return metric("M11_pops", "Joint velocity spikes / pops", v, _r(worst[0], 2), 25.0, "rad/s (max joint angular velocity)",
                  wf, "; ".join(msg) or f"max joint angular velocity {worst[0]:.1f} rad/s ({worst[3]})",
                  spikes=len(spikes), discontinuities=len(disc),
                  first_events=[[n, C.f(t), _r(x, 2)] for n, t, x in (sorted(spikes, key=lambda s: s[1]) + sorted(disc, key=lambda s: s[1]))[:12]])


def _pelvis_pos(C):
    k = C.X["role_names"].index("pelvis")
    return C.X["role_mats"][:, k, :3, 3]


def m14_gait(C):
    pel = _pelvis_pos(C)
    vh = np.linalg.norm(tangential(central_vel(pel, C.dt), C.u), axis=1)
    k = max(1, int(0.5 * C.fps))
    sm = np.convolve(vh, np.ones(k) / k, mode="same")
    loco = sm > 0.3
    Hb = (C.V[0] @ C.u).max() - (C.V[0] @ C.u).min()
    units_ok = 0.5 <= Hb <= 2.5
    if not loco.any():
        v = "N/A" if units_ok else "FAIL"
        return metric("M14_gait_gravity", "Gait vs gravity (Froude)", v, None, None, "Fr",
                      message=f"no locomotion; body height {Hb:.2f} m", body_height_m=_r(Hb, 3))
    L = float(C.truth["rest"]["leg_length_m"])
    vm = float(vh[loco].mean())
    Fr = vm * vm / (C.g * L)
    g_ratio = C.g / 9.81
    fr_tr = kram_fr_tr(g_ratio)
    fl = [r for r in C.flights if loco[r[0]:r[1] + 1].any() and (r[1] - r[0] + 1) >= 2]
    gait = "walk" if not fl else "run/skip (flight phases)"
    if not units_ok:
        v = "FAIL"
    elif gait == "walk" and Fr > 1.0:
        v = "FAIL"
    elif gait == "walk" and Fr > fr_tr:
        v = "WARN"
    else:
        v = "PASS"
    return metric("M14_gait_gravity", "Gait vs gravity (Froude)", v, _r(Fr, 3), 1.0 if gait == "walk" else None, "Fr = v^2/(gL)",
                  None, f"{gait} at {vm:.2f} m/s under g={C.g:.2f}: Fr={Fr:.2f} (walk-run transition Fr_tr={fr_tr:.2f}, "
                  f"inverted-pendulum walking impossible above 1)",
                  mean_speed_mps=_r(vm, 3), leg_length_m=_r(L, 3), fr_transition=_r(fr_tr, 3), gait=gait,
                  locomotion_s=_r(loco.sum() * C.dt, 2), body_height_m=_r(Hb, 3))


def feet_support(C, t):
    """Per foot: (min sole height, object under that vertex)."""
    out = {}
    n = len(C.sole["L"])
    for s, sl in (("L", slice(0, n)), ("R", slice(n, None))):
        h = C.sole_h[t, sl]
        j = int(np.argmin(h))
        out[s] = (float(h[j]), C.sole_obj[t, sl][j])
    return out


def standing_on(C, t, support):
    """Both feet within +-2 cm of `support` and not embedded: the sole lifted 1 cm must be outside every object
    (a sole lying on the underside of a block, e.g. the floor-level face of a stair landing, is not standing on it)."""
    fs = feet_support(C, t)
    ok = all(-0.02 <= h <= 0.02 and o == support for h, o in fs.values())
    if ok:
        lifted = C.V[t, C.sole_all] + 0.01 * C.u
        if (C.geom.signed_gap(lifted, t, C.static + C.props) < -0.005).any():
            ok = False
            fs = {s: (h, f"{o} (embedded)") for s, (h, o) in fs.items()}
    return ok, fs


def heading_from_feet(C, t):
    d = np.zeros(3)
    for s in "LR":
        sv = C.truth["sole_vertices"][s]
        heel = C.V[t, sv["heel"]].mean(axis=0)
        toe = C.V[t, sv["toe"]].mean(axis=0)
        d += toe - heel
    d = tangential(d, C.u)
    return d / max(np.linalg.norm(d), 1e-9)


def m13_task(C):
    g = C.task["goal"]
    typ = g["type"]
    pel = _pelvis_pos(C)
    last = C.T - 1
    tol = float(g.get("tolerance_m", 0.25))
    det = {}

    def grade(x, p, f):
        return "PASS" if x <= p else ("WARN" if x <= f else "FAIL")
    if typ in ("walk_to", "jump_down", "jump_up"):
        goal = np.array(g["position"], float)
        d = float(np.linalg.norm(tangential(pel[last] - goal, C.u)))
        v = grade(d, tol, 2 * tol)
        sup = g.get("support", "floor")
        ok, fs = standing_on(C, last, sup)
        det["final_pelvis_to_goal_m"] = _r(d, 3)
        det["feet_at_end"] = {s: [_r(h, 3), o] for s, (h, o) in fs.items()}
        if not ok:
            v = "FAIL"
        msgs = [f"final pelvis {d:.2f} m from goal", "standing on '%s'" % sup if ok else
                "feet not on '%s' at the end (%s)" % (sup, ", ".join(f"{s}: {o} {h * 100:+.1f} cm" for s, (h, o) in fs.items()))]
        for k, wp in enumerate(g.get("waypoints", [])[:-1] if "waypoints" in g else []):
            dw = float(np.min(np.linalg.norm(tangential(pel - np.array(wp), C.u), axis=1)))
            det[f"waypoint_{k}_min_dist_m"] = _r(dw, 3)
            if dw > 0.3:
                v = "FAIL"
                msgs.append(f"missed waypoint {k} by {dw:.2f} m")
        if "final_heading_rad" in g:
            hd = heading_from_feet(C, last)
            yaw = math.atan2(hd[0], -hd[1])
            err = abs((yaw - g["final_heading_rad"] + math.pi) % (2 * math.pi) - math.pi)
            det["final_heading_err_rad"] = _r(err, 3)
            if err > g.get("heading_tolerance_rad", 0.35):
                v = "FAIL"
                msgs.append(f"final heading off by {math.degrees(err):.0f} deg")
        if typ == "jump_down":
            ok0, _ = standing_on(C, 0, g["from_object"])
            det["started_on_box"] = ok0
        return metric("M13_task", "Task achievement", v, _r(d, 3), tol, "m", [C.f(last), C.f(last)], "; ".join(msgs), **det)
    if typ == "sit_then_stand":
        seat = np.array(g["seat_point"], float)
        w, dpt = g["seat_size_m"]
        S = C.V[:, C.seat]
        rel = S - seat
        inside = (np.abs(rel @ C.e1) <= w / 2 + 0.02) & (np.abs(rel @ C.e2) <= dpt / 2 + 0.02)
        gap = np.where(inside, rel @ C.u, np.inf).min(axis=1)       # seat-contact vertex height above seat
        hold = max(1, int(round(g.get("min_hold_s", 1.0) * C.fps)))
        best, bi = np.inf, None
        for t in range(0, C.T - hold + 1):
            m = float(np.max(np.abs(gap[t:t + hold])))
            if m < best:
                best, bi = m, t
        v = grade(best, 0.03, 0.05)
        ok, fs = standing_on(C, last, g.get("support", "floor"))
        hip_rest = C.truth["rest"]["hip_height_m"]
        floor_h = 0.0
        stand_h = float(pel[last] @ C.u) - floor_h
        standing = ok and stand_h >= 0.85 * hip_rest
        if not standing:
            v = "FAIL"
        msg = (f"best {hold * C.dt:.1f} s sitting window: pelvis-seat gap within +-{best * 100:.1f} cm" if math.isfinite(best)
               else "pelvis never over the seat") + ("; stands up at the end" if standing else "; not standing at the end")
        return metric("M13_task", "Task achievement", v, _r(best, 3), 0.03, "m (pelvis-to-seat, best hold window)",
                      C.fr(bi, bi + hold - 1) if bi is not None else None, msg,
                      final_pelvis_height_m=_r(stand_h, 3), standing_at_end=standing,
                      feet_at_end={s: [_r(h, 3), o] for s, (h, o) in fs.items()})
    if typ == "touch":
        side = "R" if "right" in g.get("effector", "right") else "L"
        obj = g["object"]
        d = np.array([C.geom.signed_gap(C.V[t, C.hand[side]], t, [obj], margin=np.inf).min() for t in range(C.T)])
        i = int(np.argmin(d))
        dm = max(0.0, float(d[i]))
        v = grade(dm, 0.02, 0.05)
        return metric("M13_task", "Task achievement", v, _r(dm, 3), 0.02, "m (closest hand-to-object gap)", C.fr(i, i),
                      f"closest {('right' if side == 'R' else 'left')} hand gap to '{obj}' {dm * 100:.1f} cm at frame {C.f(i)}"
                      + (f" (hand penetrates {-float(d[i]) * 100:.1f} cm)" if d[i] < 0 else ""), signed_gap_m=_r(float(d[i])))
    if typ == "push":
        st = C.prop_state[g["object"]]
        disp = st["centroid"][last] - st["centroid"][0]
        err = float(np.linalg.norm(disp - np.array(g["displacement"])))
        v = grade(err, tol, 2 * tol)
        return metric("M13_task", "Task achievement", v, _r(err, 3), tol, "m (crate displacement error)", [C.f(last)] * 2,
                      f"crate moved {np.linalg.norm(disp):.2f} m, error {err:.2f} m", displacement=[_r(x, 3) for x in disp])
    if typ == "carry":
        obj = g["object"]
        st = C.prop_state[obj]
        c = st["centroid"][last]
        Pw = C.geom.verts_world(obj, last)
        d, who, names = C.geom.ray_down(Pw, last, C.u, C.static)
        gin = C.geom.signed_gap(Pw, last, C.static)
        h = np.where(gin < 0, gin, d)
        j = int(np.argmin(h))
        under = names[who[j]] if who[j] >= 0 else None
        pp = np.array(g["place_point"], float)
        dxy = float(np.linalg.norm(tangential(c - pp, C.u)))
        rest = not st["moving"][-3:].any()
        v = grade(dxy, tol, 2 * tol)
        if not (under == g["place_on"] and -0.005 <= h[j] <= H_CONTACT and rest):
            v = "FAIL"
        return metric("M13_task", "Task achievement", v, _r(dxy, 3), tol, "m (box to place point)", [C.f(last)] * 2,
                      f"box ends {dxy:.2f} m from the place point, lowest point {h[j] * 100:+.1f} cm above '{under}', "
                      f"{'at rest' if rest else 'moving'}", support_object=under, bottom_gap_m=_r(float(h[j])),
                      lifted=bool((~st["supported"]).any()))
    return metric("M13_task", "Task achievement", "N/A", None, None, "", message=f"unknown goal type {typ}")


def m15_props(C):
    objs = C.task.get("objects", {})
    declared = [n for n in C.props if objs.get(n, {}).get("role") == "prop" or not C.geom.objects[n]["static"]]
    if not declared:
        return metric("M15_props", "Prop consistency", "N/A", None, None, "")
    fails, warns, det = [], [], {}
    worst = None
    for p in declared:
        st = C.prop_state[p]
        mv, sup, touch = st["moving"], st["supported"], st["touching"]
        hand_near = st["hand_gap"] <= 0.01
        # (a) moves with no contact with the body (not checked for free flight: props here never fly)
        tele = mv & ~(st["body_gap"] <= 0.01)
        tele[0] = False
        # (b) at rest without support (sustained >= 3 frames)
        rest = ~mv
        unsup = runs(rest & ~sup & ~touch)
        unsup = [r for r in unsup if r[1] - r[0] + 1 >= 3]
        # (c) carried (unsupported, moving) while the hands are more than 1 cm away
        carried_sep = mv & ~sup & ~hand_near
        carried_sep[0] = False
        # (d) prop-scene interpenetration
        pen = 0.0
        for t in range(0, C.T, max(1, C.T // 60)):
            Pw = C.geom.verts_world(p, t)
            gin = C.geom.signed_gap(Pw, t, C.static) if C.static else np.array([np.inf])
            pen = max(pen, float(max(0.0, -gin.min())))
        det[p] = {"moving_frames": int(mv.sum()), "teleport_frames": int(tele.sum()),
                  "unsupported_rest_frames": int(sum(b - a + 1 for a, b in unsup)),
                  "carried_separation_frames": int(carried_sep.sum()),
                  "max_hand_gap_while_carried_m": _r(float(st["hand_gap"][mv & ~sup].max())) if (mv & ~sup).any() else None,
                  "max_prop_scene_penetration_m": _r(pen), "final_support_gap_m": _r(float(st["sup"][-1]))}
        for name, mask in (("moves without body contact", tele), ("carried without hand contact", carried_sep)):
            r = runs(mask)
            if r:
                fails.append(f"{p}: {name} for {int(mask.sum())} frames")
                worst = worst or C.fr(*r[0])
        if unsup:
            fails.append(f"{p}: rests unsupported ({st['sup'][unsup[0][0]] * 100:.1f} cm above support) for "
                         f"{det[p]['unsupported_rest_frames']} frames")
            worst = worst or C.fr(*unsup[0])
        if pen > 0.005:
            warns.append(f"{p}: penetrates the scene by {pen * 100:.1f} cm")
    v = "FAIL" if fails else ("WARN" if warns else "PASS")
    return metric("M15_props", "Prop consistency", v, len(fails), 0, "violations", worst, "; ".join(fails + warns) or "props consistent",
                  props=det)


def evaluate(X, truth, task):
    C = Ctx(X, truth, task)
    e = ballistic_residual(C)
    m1, sole_state = m1_skate(C)
    Fg, zmp, margin, multilevel, _poly = dynamics(C)
    ms = [m1, m2_penetration(C), m3_float(C, e), m4_ballistic(C, e), m5_zmp(C, margin, multilevel),
          m7u_unilateral(C, Fg), m8_grf(C, Fg), m11_pops(C), m13_task(C), m14_gait(C), m15_props(C)]
    overlay = {
        "frames": C.frames, "sole_pts": C.V[:, C.sole_all].astype(np.float32), "sole_state": sole_state,
        "pen_mask": (C.depth > 0.005), "com": C.com.astype(np.float32),
        "zmp_margin": margin.astype(np.float32), "flight": C.flight,
    }
    series = {"com": C.com, "ballistic_residual": e, "grf_BW": (Fg @ C.u) / C.BW, "zmp_margin": margin,
              "max_depth": C.depth.max(axis=1), "contact_any": C.contact_any}
    info = {"fps": C.fps, "frames": [C.f(0), C.f(C.T - 1)], "gravity": C.gv.tolist(), "body_mass_kg": C.M,
            "static_objects": C.static, "props": C.props, "hull_approx_objects": C.geom.hull_approx(),
            "scene_gravity_matches_task": bool(np.allclose(np.array(X["scene_gravity"]), C.gv, atol=1e-3))}
    return ms, overlay, series, info


def verdict(ms, key=None):
    app = [m for m in ms if m["verdict"] != "N/A" and (key is None or m["id"] in key or m["id"] == "M13_task")]
    worst = max((ORDER[m["verdict"]] for m in app), default=0)
    score = 1.0
    for m in app:
        score *= {"PASS": 1.0, "WARN": 0.9, "FAIL": 0.5}[m["verdict"]]
    return ["PASS", "WARN", "FAIL"][worst], round(score, 4)
