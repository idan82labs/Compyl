"""World-Bench T4 motion metrics (R3 §4), computed from evaluated Blender data (see extract.py). Judge v2.

Everything here is numpy/scipy. Formulas are documented per metric in README.md; thresholds are those of R3 §4
unless marked [verifier choice]. Conventions: u = -g/|g| (declared task gravity), BW = M_body*|g|,
"tangential" = projection onto the plane orthogonal to u. Every change from judge v1 is listed in
bench/world/CHANGELOG.md with its evidence.

Profiles. `planned` (default; what the benchmark uses) judges noise-free authored/planned motion. `captured`
(`--source captured`) judges recorded motion and widens only the limits where the real-motion control showed that
measurement error, not the motion, exceeds them (each allowance is listed in PROFILES with its basis).
"""
import math

import numpy as np
from scipy.signal import butter, filtfilt
from scipy.spatial import ConvexHull

from verifier.geometry import SceneGeom

JUDGE_VERSION = "2.0"

# ---- contact model (v2) ------------------------------------------------------------------------------------
H_CONTACT = 0.005      # m, R3 §4 contact height (CLoSD): a point within 5 mm of a surface is "near"
H_ON = 0.005           # m, a foot enters contact when its lowest sole point is within 5 mm ...
H_OFF = 0.015          # m, ... and leaves it only above 15 mm (hysteresis 10 mm) [verifier choice]
V_ON = 0.5             # m/s, ... and only while its slowest near-ground sole point moves <= 0.5 m/s [verifier choice]
H_SUP = 0.02           # m, sole points of a foot in contact that count as support (ZMP polygon) [verifier choice]
V_PLANT = 0.10         # m/s, R3 §4 contact tangential speed ("down and slow")
MIN_PHASE_S = 0.10     # s, [verifier choice] minimum duration of a ground-contact phase for skate
# ---- differentiation (v2) -----------------------------------------------------------------------------------
FC_HZ = 6.0            # Hz, -3 dB bandwidth of the zero-lag low-pass applied before differentiating positions:
#                        2nd-order Butterworth run forward and backward (4th order, zero phase), design cutoff
#                        corrected by 0.802 so the two-pass -3 dB point is FC_HZ (Winter, Biomechanics and Motor
#                        Control of Human Movement, 4th ed. 2009, §3.4.4.3-4: 6 Hz from residual analysis of gait).
T_EDGE_S = 0.10        # s, frames this close to a flight boundary are "impact" frames (take-off / landing) [verifier choice]
FN_MIN_BW = 0.25       # ZMP judged only where the normal reaction is >= 25% BW (ZMP undefined as F_n -> 0)
# ---- pops (v2) ----------------------------------------------------------------------------------------------
POP_DEG = 12.0         # deg, joint rotation within one frame not explained by the joint's 6 Hz motion (see m11).
#                        Real motion exceeds the v2 draft 6 deg: max 11.4 deg (foot, early swing), p99.9 <= 6.8 deg,
#                        over all joints but toe/hand (n = 28,179 joint-frames, 20 CMU clips @24 fps, foot-ground
#                        transitions, flight edges and clip ends excluded). Toe/hand: capture noise (see captured).
STEP_MPS = 0.35        # m/s, pelvis/hand velocity change within one frame not explained by its 6 Hz motion
#                        (unchanged: real pelvis max 0.338, p99.9 0.272 m/s, n = 1,765 frames, same clips)
W_MAX = 25.0           # rad/s, R3 §4 absolute joint angular velocity bound (on the 6 Hz motion)
KRAM = [(0.1, 1.13), (0.2, 0.83), (0.4, 0.56), (0.5, 0.56), (0.6, 0.53), (0.8, 0.49), (1.0, 0.45)]  # R3 §1.2.2
ORDER = {"PASS": 0, "N/A": 0, "WARN": 1, "FAIL": 2}

# Limits per profile. `planned` = R3 §4 (+ v2 changes justified by physical human data); `captured` adds noise
# allowances for recorded motion (bench/world/controls/RESULTS.md, "captured profile").
PROFILES = {
    "planned": {
        "M1_pass": 0.01, "M1_warn": 0.02, "M1_mean_mm30": 0.5,
        "M2_pass": 0.005, "M2_warn": 0.02, "M2_pct": 1.0, "M2_foot_allow": 0.0,
        "M3_pass": 0.005, "M3_warn": 0.03, "M3_nonball": 0.20,
        "M4_pass": 0.05, "M4_warn": 0.20,
        "M5_pass": 0.01, "M5_warn": -0.02,
        "M8_walk": 1.6, "M8_run": 3.0, "M8_land": 4.5, "M8_fail": 6.0,
        "H_OFF": H_OFF, "H_SUP": H_SUP, "M11_skip": (),
    },
}
PROFILES["captured"] = dict(PROFILES["planned"])
PROFILES["captured"].update({
    # M11: the CMU toe and hand rotations rest on one or two markers each; their one-frame residuals (p99.9 12.5 /
    # 19.2 deg, max 19.8 / 24.7 deg, hand velocity steps up to 2.45 m/s) are capture noise -> not judged on captured
    # motion (the planned profile judges them).
    "M11_skip": ("toe", "hand"),
    # estimator allowance: the marker-derived rigid sole of a slow (stance) foot sits up to 19.4 mm above the fitted
    # floor (p99 18.7 mm, n = 79 stance phases, 20 CMU clips @24 fps) -> contact is kept up to 25 mm, and sole
    # points up to 25 mm count as support (same evidence)
    "H_OFF": 0.025, "H_SUP": 0.025,
    # Noise allowances measured on the CALIBRATION half of the control clips (controls/judge_v2.py --stages noise ->
    # controls/results/noise_v2.json; 11 clips, 3 with judged flights), captured-profile estimators, value = the
    # calibration maximum rounded up (0.5 cm / 0.05); warn band kept as wide as in `planned`. Judged on the TEST half.
    #   M1: planted drift max 4.74 cm (16_21), pivot mean max 2.40 mm/frame@30 -> 5 / 6 cm, 2.5 mm/frame
    "M1_pass": 0.05, "M1_warn": 0.06, "M1_mean_mm30": 2.5,
    #   M2: foot/toe below the fitted floor max 3.08 cm (140_07; rigid box sole vs. a soft rolling foot) -> 3.5 cm
    #       of foot depth is not counted (other parts unchanged)
    "M2_foot_allow": 0.035,
    #   M4: flight residual max 0.178 g, mean max 0.137 g (16_35; mass model vs. subject) -> 0.20 / 0.35, and a
    #       flight is non-ballistic for M3 above a mean residual of 0.20 + 0.15
    "M4_pass": 0.20, "M4_warn": 0.35, "M3_nonball": 0.35,
    #   M5: sustained margin min -2.74 cm (08_04) -> PASS >= -3 cm, WARN >= -6 cm (planned band width 3 cm)
    "M5_pass": -0.03, "M5_warn": -0.06,
})


def lowpass(x, fps, fc=FC_HZ):
    """Zero-lag Butterworth low-pass along axis 0 (see FC_HZ). Returns x unchanged when it cannot be applied."""
    x = np.asarray(x, float)
    fd = fc / 0.802
    wn = fd / (fps / 2.0)
    if len(x) < 8 or wn >= 0.99:
        return x.copy()
    b, a = butter(2, wn)
    return filtfilt(b, a, x, axis=0, padtype="odd", padlen=min(len(x) - 1, 3 * max(len(a), len(b))))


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


def rotvec(R):
    """Rotation vectors of (...,3,3) rotation matrices."""
    th = rot_angle(R)
    w = np.stack([R[..., 2, 1] - R[..., 1, 2], R[..., 0, 2] - R[..., 2, 0], R[..., 1, 0] - R[..., 0, 1]], -1)
    s = np.sin(th)
    k = np.where(s > 1e-9, th / (2 * np.where(s > 1e-9, s, 1.0)), 0.5)
    return w * k[..., None]


def hysteresis(on_cond, off_cond, init=False):
    """Two-threshold state: turns on when on_cond holds, off when off_cond holds, otherwise keeps its state (init at
    the first frame)."""
    st = np.zeros(len(on_cond), bool)
    cur = bool(init)
    for t in range(len(on_cond)):
        cur = (not off_cond[t]) if cur else bool(on_cond[t])
        st[t] = cur
    return st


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
    def __init__(self, X, truth, task, profile="planned"):
        self.X, self.truth, self.task = X, truth, task
        self.profile = profile
        self.L = PROFILES[profile]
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
        self.nL = len(self.sole["L"])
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
        self.depth = np.maximum(0.0, -self.gap_any)
        # ---- sole kinematics (6 Hz) and per-foot contact with hysteresis on height and speed
        Ps = V[:, self.sole_all]
        self.sole_spd = np.linalg.norm(tangential(central_vel(lowpass(Ps, self.fps), self.dt), u), axis=2)
        raw_spd = np.linalg.norm(tangential(central_vel(Ps, self.dt), u), axis=2)
        h_off = self.L["H_OFF"]
        self.foot_contact = {}
        for s, sl in (("L", slice(0, self.nL)), ("R", slice(self.nL, None))):
            h = self.sole_h[:, sl]
            hmin = h.min(axis=1)
            vmin = np.where(h <= h_off, raw_spd[:, sl], np.inf).min(axis=1)
            on = (hmin <= 0.0) | ((hmin <= H_ON) & (vmin <= V_ON))
            off = (hmin > h_off) | ((hmin > H_ON) & (vmin > V_ON))
            # a foot that starts the clip inside the hysteresis band and slow is in contact
            self.foot_contact[s] = hysteresis(on, off, init=bool(not off[0] and vmin[0] <= V_ON))
        nonsole = np.ones(nv, bool)
        nonsole[self.sole_all] = False
        self.nonsole = nonsole
        other = (self.gap_any[:, nonsole] <= H_CONTACT).any(axis=1)
        self.contact_any = self.foot_contact["L"] | self.foot_contact["R"] | other
        self.flight = ~self.contact_any
        # CoM and segment kinematics: positions low-passed (FC_HZ) before central differences
        self.seg = self.X["seg_com"]
        self.m = self.X["seg_mass"]
        self.com = (self.seg * self.m[None, :, None]).sum(axis=1) / self.M
        self.seg_lp = lowpass(self.seg, self.fps)
        self.com_lp = (self.seg_lp * self.m[None, :, None]).sum(axis=1) / self.M
        self.seg_acc = central_acc(self.seg_lp, self.dt)
        self.com_acc = central_acc(self.com_lp, self.dt)
        self.flights = runs(self.flight)
        ne = max(1, int(round(T_EDGE_S * self.fps)))
        self.impact = np.zeros(T, bool)
        for a, b in self.flights:
            self.impact[max(0, a - ne):min(T, a + ne)] = True
            self.impact[max(0, b - ne + 1):min(T, b + ne + 1)] = True
        # foot-ground transition windows: within T_EDGE_S of each foot-contact onset (heel strike / foot slap) or end
        # (toe-off): impacts and release are real > 6 Hz events of the leg, not pops
        self.strike = {}
        for s_ in "LR":
            w = np.zeros(T, bool)
            for a, b in runs(self.foot_contact[s_]):
                if a > 0:
                    w[max(0, a - ne):min(T, a + ne)] = True
                if b < T - 1:
                    w[max(0, b - ne + 1):min(T, b + ne + 1)] = True
            self.strike[s_] = w
        # zero-lag filter end effects: the first and last T_EDGE_S of the clip carry no reliable 6 Hz trend
        self.ends = np.zeros(T, bool)
        self.ends[:ne] = True
        self.ends[T - ne:] = True
        self.n_edge = ne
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
            c_lp = lowpass(c, self.fps)
            acc = central_acc(c_lp, self.dt)
            vel = central_vel(c_lp, self.dt)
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
                self.N_prop_pt[t] = pt
                self.F_prop[t] += F


# ------------------------------------------------------------------------------------------- metrics
def held_chain(Pf, dn, s, e, u):
    """Planted drift of one foot over frames s..e. dn[t, k]: sole point k within H_SUP of the ground. Greedy chain of
    held points: from s, hold the down point that stays down longest; when it lifts, hand over to the point (down at
    that frame) that stays down longest from there; and so on. Drift = sum of the held points' net tangential
    displacements over their hold intervals. A foot that rolls heel -> ball -> toe keeps each held point fixed (drift
    ~0); a foot whose every down point moves accumulates the slide. Net displacements per hold, not per frame, so
    frame noise does not accumulate."""
    D, t, hold = 0.0, s, []
    while t < e:
        cand = np.where(dn[t])[0]
        if not len(cand):
            t += 1
            continue
        best, bend = None, t
        for k in cand:
            stop = t
            while stop + 1 <= e and dn[stop + 1, k]:
                stop += 1
            if stop > bend or best is None:
                best, bend = k, stop
        if bend == t:
            t += 1
            continue
        D += float(np.linalg.norm(tangential(Pf[bend, best] - Pf[t, best], u)))
        hold.append((t, bend, int(best)))
        t = bend
    return D, hold


def m1_skate(C):
    """Foot skate, judged per foot-contact phase on the whole sole. A foot-contact phase (hysteresis state, >= 0.1 s)
    is PLANTED from the first to the last frame at which its pivot is slow: pivot speed = the lowest 6 Hz speed among
    the foot's sole points within H_SUP of the ground, slow = <= V_PLANT (onset rule: the phase starts when the foot is
    down and slow). Drift = held_chain(): the summed net tangential displacement of the chain of held sole points
    (heel -> ball -> toe) over that interval; a rolling or pivoting foot keeps each held point fixed, a sliding foot
    does not. A contact phase whose pivot is never slow slides throughout
    (whole phase counts), unless it is cut by the start or end of the clip (truncated: not judged, reported)."""
    u, L = C.u, C.L
    minlen = max(2, int(math.ceil(MIN_PHASE_S * C.fps)))
    P = C.V[:, C.sole_all]
    spd = C.sole_spd
    state = np.zeros(spd.shape, np.int8)
    worst = (0.0, None, None)
    steps, D_all, truncated = [], [], 0
    for s_, sl in (("L", slice(0, C.nL)), ("R", slice(C.nL, None))):
        h = C.sole_h[:, sl]
        v = spd[:, sl]
        Pf = P[:, sl]
        pv = np.where(h <= L["H_SUP"], v, np.inf).min(axis=1)
        for a, b in runs(C.foot_contact[s_]):
            if b - a + 1 < minlen:
                continue
            slow = np.where(pv[a:b + 1] <= V_PLANT)[0]
            if len(slow):
                s, e = a + slow[0], a + slow[-1]
            elif a == 0 or b == C.T - 1:
                truncated += 1
                continue
            else:
                s, e = a, b
            if e - s + 1 < minlen:
                continue
            dn = h <= L["H_SUP"]
            D, _hold = held_chain(Pf, dn, s, e, u)
            D_all.append(D)
            seg = tangential(np.diff(Pf[s:e + 1], axis=0), u)
            down = dn[s:e] & dn[s + 1:e + 1]
            stp = np.where(down, np.linalg.norm(seg, axis=2), np.inf).min(axis=1)
            steps.append(stp[np.isfinite(stp)])
            state[s:e + 1, sl] = np.where(dn[s:e + 1], np.where(v[s:e + 1] <= V_PLANT, 1, 2), 0)
            if D > worst[0] or worst[1] is None:
                worst = (D, s, e)
    if not D_all:
        return metric("M1_skate", "Foot skate", "N/A", None, None, "m",
                      message="no judged foot-contact phase >= 100 ms" + (f" ({truncated} truncated by the clip ends)" if truncated else ""),
                      truncated_phases=truncated), state
    allsteps = np.concatenate(steps) if steps else np.zeros(1)
    mean_mm30 = float(allsteps.mean() * 1000 * C.fps / 30.0) if len(allsteps) else 0.0
    Dmax = worst[0]
    if Dmax > L["M1_warn"]:
        v = "FAIL"
    elif Dmax > L["M1_pass"] or mean_mm30 > L["M1_mean_mm30"]:
        v = "WARN"
    else:
        v = "PASS"
    return metric("M1_skate", "Foot skate", v, _r(Dmax), L["M1_pass"], "m (max per-phase drift of the best-held sole point)",
                  C.fr(worst[1], worst[2]) if worst[1] is not None else None,
                  f"max planted-phase drift {Dmax * 100:.1f} cm (held sole points), pivot mean {mean_mm30:.2f} mm/frame@30fps",
                  mean_mm_per_frame_30fps=_r(mean_mm30, 3), phases=len(D_all), truncated_phases=truncated,
                  phases_over_2cm=int(sum(d > 0.02 for d in D_all)),
                  sliding_fraction_of_contact_frames=_r(float((state == 2).sum() / max(1, (state > 0).sum())), 3)), state


def m2_penetration(C):
    L = C.L
    depth = C.depth
    if L["M2_foot_allow"] > 0:
        foot = np.zeros(depth.shape[1], bool)
        for pinfo in C.truth["parts"]:
            if pinfo["role"].split(".")[0] in ("foot", "toe"):
                foot[pinfo["vertices"]] = True
        depth = depth.copy()
        depth[:, foot] = np.maximum(0.0, depth[:, foot] - L["M2_foot_allow"])
    dmax_t = depth.max(axis=1)
    pct_t = (depth > 0.001).mean(axis=1) * 100
    i = int(np.argmax(dmax_t))
    dmax = float(dmax_t[i])
    pct = float(pct_t.max())
    bad = runs(dmax_t > 0.02)
    worst = max(bad, key=lambda r: dmax_t[r[0]:r[1] + 1].max()) if bad else (i, i)
    if dmax > L["M2_warn"] or pct > L["M2_pct"]:
        v = "FAIL"
    elif dmax > L["M2_pass"]:
        v = "WARN"
    else:
        v = "PASS"
    # which parts / objects
    parts = {}
    for pinfo in C.truth["parts"]:
        dv = depth[i, pinfo["vertices"]].max()
        if dv > 0.005:
            parts[pinfo["part"]] = _r(dv, 3)
    _, who, names = C.geom.signed_gap(C.V[i], i, return_obj=True)
    objs = sorted({names[w] for w, d in zip(who, depth[i]) if d > 0.005 and w >= 0})
    return metric("M2_penetration", "Scene penetration", v, _r(dmax), L["M2_pass"], "m (max depth)", C.fr(*worst),
                  f"max depth {dmax * 100:.1f} cm at frame {C.f(i)}, up to {pct:.1f}% of body vertices inside",
                  max_pct_vertices_inside=_r(pct, 2), mean_max_depth_m=_r(float(dmax_t.mean())),
                  frames_over_2cm=int((dmax_t > 0.02).sum()), parts_at_worst=parts, objects_at_worst=objs,
                  foot_allowance_m=L["M2_foot_allow"])



def flight_fit(C):
    """Ballistic residual per flight frame. Interior frames = flight frames minus the first and the last (take-off and
    landing happen between those and the neighbouring contact frames). The CoM acceleration at an interior frame is
    the curvature of a least-squares quadratic fitted to the raw CoM over the interior frames within +-0.1 s of it
    (only flight data enter the fit, so no contact force leaks in; a ballistic parabola is recovered exactly).
    Flights with fewer than 3 interior frames are not judged (reported)."""
    e = np.full(C.T, np.nan)
    hw = max(2, int(round(0.1 * C.fps)))
    judged, short = [], []
    for a, b in C.flights:
        idx = np.arange(a + 1, b)
        if len(idx) < 3:
            short.append((a, b))
            continue
        judged.append((a, b))
        for t in idx:
            w = idx[np.abs(idx - t) <= hw]
            if len(w) < 3:
                w = idx
            tt = (w - t) * C.dt
            A = np.stack([np.ones_like(tt), tt, 0.5 * tt * tt], 1)
            coef, *_ = np.linalg.lstsq(A, C.com[w], rcond=None)
            e[t] = float(np.linalg.norm(coef[2] - C.gv) / C.g)
    return e, judged, short


def m4_ballistic(C, fit):
    e, judged, short = fit
    L = C.L
    vals, worst = [], (0.0, None, None)
    for a, b in judged:
        seg = e[a + 1:b]
        seg = seg[~np.isnan(seg)]
        if not len(seg):
            continue
        vals += list(seg)
        if seg.max() > worst[0]:
            worst = (float(seg.max()), a, b)
    nshort = len(short)
    if not vals:
        msg = "no flight phase" if not nshort else f"{nshort} flight(s) shorter than 3 interior frames: not judged"
        return metric("M4_ballistic", "Ballistic consistency", "N/A", None, L["M4_pass"], "BW", message=msg,
                      unjudged_short_flights=nshort)
    mx = worst[0]
    v = "PASS" if mx <= L["M4_pass"] else "WARN" if mx <= L["M4_warn"] else "FAIL"
    return metric("M4_ballistic", "Ballistic consistency", v, _r(mx), L["M4_pass"], "BW (|M(c''-g)|/BW, max over flight)",
                  C.fr(worst[1], worst[2]),
                  f"no-contact CoM acceleration departs from g by {mx * 100:.0f}% BW"
                  + (f" ({nshort} short flight(s) not judged)" if nshort else ""),
                  mean=_r(float(np.mean(vals))), median=_r(float(np.median(vals))),
                  flight_frames=int(sum(b - a + 1 for a, b in C.flights)),
                  flight_phases=[C.fr(a, b) for a, b in C.flights], unjudged_short_flights=nshort)


def m3_float(C, fit):
    """Whole-body float: a judged flight whose CoM is not ballistic (mean residual > 20%), reported with the largest
    body-to-scene gap during it. Short flights (< 3 interior frames) carry no ballistic evidence and are not judged."""
    e, judged, _short = fit
    L = C.L
    worst_gap, worst_fr, nonball = 0.0, None, []
    names = C.static + C.props
    for a, b in judged:
        seg = e[a + 1:b]
        seg = seg[~np.isnan(seg)]
        if len(seg) and float(np.mean(seg)) <= L["M3_nonball"]:
            continue
        gap = max(float(C.geom.signed_gap(C.V[t], t, names, margin=np.inf).min()) for t in range(a, b + 1))
        dur = (b - a + 1) * C.dt
        nonball.append((a, b, dur, gap))
        if gap > worst_gap:
            worst_gap, worst_fr = gap, (a, b)
    if not nonball:
        return metric("M3_float", "Float (non-ballistic whole-body)", "PASS", 0.0, L["M3_pass"], "m", None,
                      "no non-ballistic whole-body float")
    long_ = [x for x in nonball if x[2] > 0.05]
    v = "FAIL" if (long_ or worst_gap > L["M3_warn"]) else ("WARN" if worst_gap > L["M3_pass"] else "PASS")
    tot = sum(x[2] for x in nonball)
    return metric("M3_float", "Float (non-ballistic whole-body)", v, _r(worst_gap), L["M3_pass"], "m (max gap)",
                  C.fr(*worst_fr) if worst_fr else C.fr(nonball[0][0], nonball[0][1]),
                  f"body floats up to {worst_gap * 100:.1f} cm without ballistic motion for {tot:.2f} s",
                  phases=[[C.f(a), C.f(b), _r(d, 3), _r(gp)] for a, b, d, gp in nonball][:20], total_s=_r(tot, 3))


def support_points(C, t):
    """Support set at frame t: every sole point of a foot in contact that is within H_SUP of the ground (the whole
    loaded sole, not only the points inside the 5 mm band), plus any other body point within 5 mm of a static
    surface (hands, seat)."""
    pts = []
    for s, sl in (("L", slice(0, C.nL)), ("R", slice(C.nL, None))):
        if C.foot_contact[s][t]:
            idx = C.sole_all[sl][C.sole_h[t, sl] <= C.L["H_SUP"]]
            pts.append(C.V[t, idx])
    ns = C.nonsole & (C.gap_static[t] <= H_CONTACT)
    if ns.any():
        pts.append(C.V[t, ns])
    return np.concatenate(pts) if pts else np.zeros((0, 3))


def dynamics(C):
    """Ground reaction (normal part) and multi-body point-mass ZMP with support-polygon margin (6 Hz kinematics)."""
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
        f_i = C.m[:, None] * (acc - C.gv)
        F = f_i.sum(axis=0) - C.F_prop[t]
        Fg[t] = F
        cpts = support_points(C, t)
        if len(cpts) == 0:
            continue
        hts = cpts @ u
        zg = float(hts.min())
        multilevel[t] = (hts.max() - zg) > 0.05
        o = zg * u
        Nm = np.cross(C.seg_lp[t] - o, f_i).sum(axis=0)
        if C.F_prop[t].any():
            Nm -= np.cross(C.N_prop_pt[t] - o, C.F_prop[t])
        Fu = float(F @ u)
        if Fu < FN_MIN_BW * C.BW:
            continue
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
    L = C.L
    ok = ~np.isnan(margin) & ~C.impact & ~C.strike["L"] & ~C.strike["R"] & ~C.ends
    if not ok.any():
        return metric("M5_zmp", "ZMP support margin", "N/A", None, L["M5_pass"], "m", message="no evaluable contact frame")
    # time resolution of 6 Hz kinematics: 1 / (2 FC_HZ) = 83 ms. A margin is judged as the worst value SUSTAINED over
    # that window (the running max over n_res frames, all of them judged); a single-frame excursion of a 6 Hz-filtered
    # quantity is below the estimator's resolution.
    n_res = max(1, int(round(C.fps / (2.0 * FC_HZ))))
    sus = np.full(C.T, np.inf)
    for t in range(C.T - n_res + 1):
        if ok[t:t + n_res].all():
            sus[t] = float(np.max(margin[t:t + n_res]))
    if not np.isfinite(sus).any():
        return metric("M5_zmp", "ZMP support margin", "N/A", None, L["M5_pass"], "m",
                      message=f"no {n_res}-frame window of evaluable contact frames")
    i = int(np.argmin(sus))
    worst = float(sus[i])
    if worst < L["M5_warn"]:
        v = "FAIL"
    elif worst < L["M5_pass"]:
        v = "WARN"
    else:
        v = "PASS"
    bad = runs(ok & (margin < -0.02))
    fr = max(bad, key=lambda r: r[1] - r[0]) if bad else (i, i)
    return metric("M5_zmp", "ZMP support margin", v, _r(worst), L["M5_pass"],
                  f"m (min signed margin sustained over {n_res} frames, + inside)", C.fr(*fr),
                  f"ZMP {abs(worst) * 100:.1f} cm {'outside' if worst < 0 else 'inside'} the support polygon over frames "
                  f"{C.f(i)}-{C.f(i + n_res - 1)}",
                  single_frame_min=_r(float(np.min(np.where(ok, margin, np.inf)))), resolution_frames=n_res,
                  frames_outside_2cm=int((ok & (margin < -0.02)).sum()), evaluated_frames=int(ok.sum()),
                  multilevel_frames=int((multilevel & ok).sum()),
                  note="6 Hz kinematics; point-mass segments (rotational inertia neglected); support = whole loaded "
                       f"sole (<= {C.L['H_SUP'] * 100:.1f} cm) of each foot in contact; frames with F_n < {FN_MIN_BW:.2f} BW, "
                       f"within {T_EDGE_S:.2f} s of a flight edge or a foot-contact change, or of the clip ends, "
                       "are not judged")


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


def is_run(C):
    """Locomotion with >= 2 flight phases while the pelvis moves > 1 m/s (running gait)."""
    pel = _pelvis_pos(C)
    vh = np.linalg.norm(tangential(central_vel(lowpass(pel, C.fps), C.dt), C.u), axis=1)
    fl = [r for r in C.flights if r[1] - r[0] + 1 >= 2 and vh[r[0]:r[1] + 1].mean() > 1.0]
    return len(fl) >= 2


def m8_grf(C, Fg):
    L = C.L
    ok = C.contact_any.copy()
    ok[0] = ok[-1] = False
    fu = (Fg @ C.u) / C.BW
    landing = np.zeros(C.T, bool)
    for a, b in C.flights:
        if (b - a + 1) * C.dt >= 0.1:
            landing[b + 1:min(C.T, b + 1 + int(0.4 * C.fps))] = True
    if not ok.any():
        return metric("M8_grf", "Peak ground reaction", "N/A", None, None, "BW")
    run = is_run(C)
    base = L["M8_run"] if run else L["M8_walk"]
    vals = np.where(ok, fu, -np.inf)
    i = int(np.argmax(vals))
    pk = float(vals[i])
    lim = L["M8_land"] if landing[i] else base
    v = "FAIL" if pk > L["M8_fail"] else ("WARN" if pk > lim else "PASS")
    lw = float(np.max(np.where(ok & ~landing, fu, -np.inf))) if (ok & ~landing).any() else None
    ll = float(np.max(np.where(ok & landing, fu, -np.inf))) if (ok & landing).any() else None
    phase = "landing" if landing[i] else ("run" if run else "walk/stand")
    return metric("M8_grf", "Peak ground reaction", v, _r(pk, 3), lim, "BW", C.fr(i, i),
                  f"peak normal reaction {pk:.2f} BW ({phase} phase, limit {lim}; 6 Hz kinematics)",
                  peak_non_landing_BW=_r(lw, 3), peak_landing_BW=_r(ll, 3), gait_run=run)


PARENT = {"pelvis": None, "spine": "pelvis", "chest": "spine", "neck": "chest", "head": "neck"}
for _s in "LR":
    PARENT.update({f"shoulder.{_s}": "chest", f"upper_arm.{_s}": f"shoulder.{_s}", f"forearm.{_s}": f"upper_arm.{_s}",
                   f"hand.{_s}": f"forearm.{_s}", f"thigh.{_s}": "pelvis", f"shin.{_s}": f"thigh.{_s}",
                   f"foot.{_s}": f"shin.{_s}", f"toe.{_s}": f"foot.{_s}"})


def pop_series(C):
    """Per joint: unexplained rotation per frame (rad) and 6 Hz angular speed (rad/s); per effector: unexplained
    velocity change per frame (m/s). 'Unexplained' = raw per-frame change minus the change the joint's / point's
    own 6 Hz motion predicts; a one-frame glitch or snap of theta leaves ~theta, smooth fast motion leaves ~0."""
    X = C.X
    names = X["role_names"]
    R = X["role_mats"][:, :, :3, :3]
    P = X["role_mats"][:, :, :3, 3]
    k = {n: i for i, n in enumerate(names)}
    joints = {}
    for n in names:
        i = k[n]
        Rr = np.einsum("tji,tjk->tik", R[:, k[PARENT[n]]], R[:, i]) if PARENT.get(n) in k else R[:, i]
        w = rotvec(np.einsum("tji,tjk->tik", Rr[:-1], Rr[1:])) * C.fps        # (T-1,3) between frames t, t+1
        w_lp = lowpass(w, C.fps)
        joints[n] = (np.linalg.norm(w - w_lp, axis=1) / C.fps, np.linalg.norm(w_lp, axis=1))
    eff = {}
    for n in ("pelvis", "hand.L", "hand.R"):
        if n not in k:
            continue
        p = P[:, k[n]]
        v = np.diff(p, axis=0) * C.fps
        dv = np.diff(v, axis=0)                                                # (T-2,) change arriving at frame t+1
        a_lp = central_acc(lowpass(p, C.fps), C.dt)[1:-1]
        eff[n] = np.linalg.norm(dv - a_lp * C.dt, axis=1)
    return joints, eff


def m11_pops(C):
    joints, eff = pop_series(C)
    skip = C.L["M11_skip"]
    joints = {n: x for n, x in joints.items() if n.split(".")[0] not in skip}
    eff = {n: x for n, x in eff.items() if n.split(".")[0] not in skip}
    lim = math.radians(POP_DEG)
    spikes, fast, disc = [], [], []
    worst_r, worst_w = (0.0, None, ""), (0.0, None, "")
    for n, (r, wl) in joints.items():
        side = n.split(".")[1] if "." in n else None
        strike = C.strike[side] if (side and n.split(".")[0] in ("shin", "foot", "toe")) else np.zeros(C.T, bool)
        for t in range(len(r)):
            if C.impact[t] or C.impact[t + 1] or strike[t] or strike[t + 1] or C.ends[t] or C.ends[t + 1]:
                continue
            if r[t] > lim:
                spikes.append((n, t + 1, float(r[t])))
            if wl[t] > W_MAX:
                fast.append((n, t + 1, float(wl[t])))
            if r[t] > worst_r[0]:
                worst_r = (float(r[t]), t + 1, n)
            if wl[t] > worst_w[0]:
                worst_w = (float(wl[t]), t + 1, n)
    for n, d in eff.items():
        for t in range(len(d)):
            if C.impact[t + 1] or C.ends[t + 1]:
                continue
            if d[t] > STEP_MPS:
                disc.append((n, t + 1, float(d[t])))
    v = "FAIL" if (spikes or fast or disc) else "PASS"
    msg = []
    if spikes:
        s = max(spikes, key=lambda x: x[2])
        msg.append(f"{len(spikes)} joint pops (worst {s[0]} {math.degrees(s[2]):.1f} deg in one frame beyond its 6 Hz motion "
                   f"at frame {C.f(s[1])})")
    if fast:
        s = max(fast, key=lambda x: x[2])
        msg.append(f"{len(fast)} frames above {W_MAX:.0f} rad/s (worst {s[0]} {s[2]:.1f} rad/s at frame {C.f(s[1])})")
    if disc:
        d = max(disc, key=lambda x: x[2])
        msg.append(f"{len(disc)} velocity steps (worst {d[0]} {d[2]:.2f} m/s in one frame beyond its 6 Hz motion at frame "
                   f"{C.f(d[1])})")
    wf = None
    ev = spikes + fast + disc
    if ev:
        ts = [s[1] for s in ev]
        wf = [C.f(min(ts)), C.f(min(max(ts) + 1, C.T - 1))]
    okd = ~(C.impact[1:-1] | C.ends[1:-1])
    max_step = max((float(d[okd].max()) if okd.any() else 0.0) for d in eff.values()) if eff else 0.0
    return metric("M11_pops", "Joint velocity spikes / pops", v, _r(math.degrees(worst_r[0]), 2), POP_DEG,
                  "deg (max unexplained joint rotation in one frame)", wf,
                  "; ".join(msg) or f"no pops: max unexplained rotation {math.degrees(worst_r[0]):.1f} deg ({worst_r[2]}), "
                  f"max joint speed {worst_w[0]:.1f} rad/s ({worst_w[2]}), max unexplained velocity step {max_step:.2f} m/s",
                  spikes=len(spikes), over_w_max=len(fast), discontinuities=len(disc),
                  max_joint_speed_rad_s=_r(worst_w[0], 2), max_velocity_step_mps=_r(max_step, 3),
                  worst_rotation_frame=None if worst_r[1] is None else C.f(worst_r[1]), worst_rotation_joint=worst_r[2],
                  limits={"pop_deg": POP_DEG, "w_max_rad_s": W_MAX, "step_mps": STEP_MPS},
                  first_events=[[n, C.f(t), _r(x, 3)] for n, t, x in sorted(ev, key=lambda s: s[1])[:12]])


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
    if g.get("post_hoc"):
        return metric("M13_task", "Task achievement", "N/A", None, None, "",
                      message="goal is post-hoc (derived from the motion itself): task achievement is not judged")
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


def evaluate(X, truth, task, profile="planned"):
    C = Ctx(X, truth, task, profile)
    fit = flight_fit(C)
    m1, sole_state = m1_skate(C)
    Fg, zmp, margin, multilevel, _poly = dynamics(C)
    ms = [m1, m2_penetration(C), m3_float(C, fit), m4_ballistic(C, fit), m5_zmp(C, margin, multilevel),
          m7u_unilateral(C, Fg), m8_grf(C, Fg), m11_pops(C), m13_task(C), m14_gait(C), m15_props(C)]
    overlay = {
        "frames": C.frames, "sole_pts": C.V[:, C.sole_all].astype(np.float32), "sole_state": sole_state,
        "pen_mask": (C.depth > 0.005), "com": C.com.astype(np.float32),
        "zmp_margin": margin.astype(np.float32), "flight": C.flight,
    }
    series = {"com": C.com, "ballistic_residual": fit[0], "grf_BW": (Fg @ C.u) / C.BW, "zmp_margin": margin,
              "max_depth": C.depth.max(axis=1), "contact_any": C.contact_any,
              "foot_contact_L": C.foot_contact["L"], "foot_contact_R": C.foot_contact["R"]}
    info = {"fps": C.fps, "frames": [C.f(0), C.f(C.T - 1)], "gravity": C.gv.tolist(), "body_mass_kg": C.M,
            "static_objects": C.static, "props": C.props, "hull_approx_objects": C.geom.hull_approx(),
            "scene_gravity_matches_task": bool(np.allclose(np.array(X["scene_gravity"]), C.gv, atol=1e-3)),
            "judge_version": JUDGE_VERSION, "profile": profile, "limits": C.L,
            "estimators": {"lowpass_hz": FC_HZ, "contact_h_on_off_m": [H_ON, C.L["H_OFF"]], "contact_v_on_mps": V_ON,
                           "support_h_m": C.L["H_SUP"], "impact_window_s": T_EDGE_S, "zmp_min_fn_bw": FN_MIN_BW}}
    return ms, overlay, series, info


def verdict(ms, key=None):
    app = [m for m in ms if m["verdict"] != "N/A" and (key is None or m["id"] in key or m["id"] == "M13_task")]
    worst = max((ORDER[m["verdict"]] for m in app), default=0)
    score = 1.0
    for m in app:
        score *= {"PASS": 1.0, "WARN": 0.9, "FAIL": 0.5}[m["verdict"]]
    return ["PASS", "WARN", "FAIL"][worst], round(score, 4)
