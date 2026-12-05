"""Judge v2 validation on real motion: noise allowances, positive controls, negative controls (defect injection).

  python controls/judge_v2.py [--stages noise,positive,negative] [--defects lean,...] [--quick] [--scratch DIR]

Reads the extracted control clips (X caches written by this script or analyze.py under $WB_CONTROL_SCRATCH/analysis,
extracted from the control .blend files with bpy when missing) and the baseline runs' X caches
($WB_SCRATCH/runs/*/X.pkl, written by `run_baselines.py --stages verify`). Writes
bench/world/controls/results/{noise_v2,controls_v2,negative_v2}.json, tables_v2.md and
evidence/negative_v2.png. No raw motion is written to the repository.

Split (fixed before any v2 allowance was computed): within each kind of CLIPS, clips at even positions form the
CALIBRATION half (captured-profile allowances are measured on it), clips at odd positions plus the three rig (a)
retargets form the TEST half (the captured profile is judged on it). Negative controls start from real clips and
inject one defect of known size; detection = the target metric's verdict reaches FAIL (and WARN) on every base clip.
"""
import argparse
import copy
import json
import math
import os
import pickle
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
BENCH = os.path.dirname(HERE)
sys.path.insert(0, BENCH)
sys.path.insert(0, HERE)

from clips import CLIPS  # noqa: E402
from verifier import metrics as M  # noqa: E402

SCR = os.environ.get("WB_CONTROL_SCRATCH", os.path.join(tempfile.gettempdir(), "wb-control"))
RESULTS = os.path.join(HERE, "results")
EVID = os.path.join(HERE, "evidence")
COND = "B_24"
RETARGETS = ["07_01", "16_15", "35_01"]
IDS = ["M1_skate", "M2_penetration", "M3_float", "M4_ballistic", "M5_zmp", "M7u_unilateral", "M8_grf", "M11_pops",
       "M13_task", "M14_gait_gravity"]
ORDER = {"N/A": -1, "PASS": 0, "WARN": 1, "FAIL": 2}


def split():
    cal, test, pos = [], [], {}
    for c in CLIPS:
        k = pos.get(c["kind"], 0)
        pos[c["kind"]] = k + 1
        (cal if k % 2 == 0 else test).append(c["id"])
    return cal, test


def kind_of(cid):
    return next(c["kind"] for c in CLIPS if c["id"] == cid)


def load(run_dir, cache):
    truth = json.load(open(os.path.join(run_dir, "truth.json")))
    task = json.load(open(os.path.join(run_dir, "task.json")))
    task.setdefault("goal", {})["post_hoc"] = True   # control clips: the goal is the clip's own end point
    if os.path.exists(cache):
        X = pickle.load(open(cache, "rb"))
    else:
        from verifier import extract
        X = extract.extract(os.path.join(run_dir, "control.blend"), truth, task)
        os.makedirs(os.path.dirname(cache), exist_ok=True)
        pickle.dump(X, open(cache, "wb"))
    return X, truth, task


def load_clip(cid):
    return load(os.path.join(SCR, "runs", f"{cid}_{COND}"), os.path.join(SCR, "analysis", f"{cid}_{COND}.X.pkl"))


def load_retarget(cid):
    return load(os.path.join(SCR, "retarget", f"{cid}_24"), os.path.join(SCR, "analysis", f"rt_{cid}_24.X.pkl"))


def score(X, truth, task, profile):
    ms, _ov, _se, _info = M.evaluate(X, truth, task, profile)
    return {m["id"]: {"verdict": m["verdict"], "value": m["value"], "message": m["message"]} for m in ms
            if m["id"] in IDS}


# ---------------------------------------------------------------------------------------------- noise allowances
def foot_depth(C):
    foot = np.zeros(C.depth.shape[1], bool)
    for p in C.truth["parts"]:
        if p["role"].split(".")[0] in ("foot", "toe"):
            foot[p["vertices"]] = True
    return float(C.depth[:, foot].max())


def stage_noise(cal):
    rows = {}
    for cid in cal:
        X, truth, task = load_clip(cid)
        ms, _o, _s, _i = M.evaluate(X, truth, task, "captured")
        d = {m["id"]: m for m in ms}
        C = M.Ctx(X, truth, task, "captured")
        rows[cid] = {"M1_drift_m": d["M1_skate"]["value"], "M1_mean_mm30": d["M1_skate"]["details"].get("mean_mm_per_frame_30fps"),
                     "M2_foot_depth_m": foot_depth(C), "M4_max": d["M4_ballistic"]["value"],
                     "M4_mean": d["M4_ballistic"]["details"].get("mean"), "M5_worst_m": d["M5_zmp"]["value"]}
        print(cid, rows[cid], flush=True)

    def mx(k, sign=1):
        v = [sign * r[k] for r in rows.values() if r[k] is not None]
        return (sign * max(v), len(v)) if v else (None, 0)
    out = {"calibration_clips": cal, "per_clip": rows,
           "max": {k: mx(k, -1 if k == "M5_worst_m" else 1) for k in rows[cal[0]]},
           "m11_all_clips": m11_stats()}
    json.dump(out, open(os.path.join(RESULTS, "noise_v2.json"), "w"), indent=1)
    print(json.dumps(out["max"]))


def m11_stats():
    """Distribution of the M11 quantities on all 20 clips (the planned POP_DEG / STEP_MPS evidence): per joint group,
    the unexplained one-frame rotation (deg) outside the M11 exclusion windows; pelvis/hand unexplained steps (m/s)."""
    rot, step = {}, {}
    for c in CLIPS:
        X, truth, task = load_clip(c["id"])
        C = M.Ctx(X, truth, task, "planned")
        joints, eff = M.pop_series(C)
        for n, (r, _w) in joints.items():
            g, side = n.split(".")[0], (n.split(".")[1] if "." in n else None)
            ex = C.impact[:-1] | C.impact[1:] | C.ends[:-1] | C.ends[1:]
            if side and g in ("shin", "foot", "toe"):
                ex = ex | C.strike[side][:-1] | C.strike[side][1:]
            rot.setdefault(g, []).extend(np.degrees(r[~ex]).tolist())
        for n, d in eff.items():
            step.setdefault(n.split(".")[0], []).extend(d[~(C.impact[1:-1] | C.ends[1:-1])].tolist())

    def st(v):
        v = np.array(v)
        return {"n": int(len(v)), "p99": round(float(np.percentile(v, 99)), 3),
                "p99_9": round(float(np.percentile(v, 99.9)), 3), "max": round(float(v.max()), 3)}
    body = [x for g, v in rot.items() if g not in ("toe", "hand") for x in v]
    return {"rotation_deg": {g: st(v) for g, v in rot.items()}, "rotation_deg_all_but_toe_hand": st(body),
            "step_mps": {g: st(v) for g, v in step.items()}}


# ---------------------------------------------------------------------------------------------- positive controls
def share(rows, mid, ids):
    app = [rows[i][mid]["verdict"] for i in ids if rows[i][mid]["verdict"] != "N/A"]
    return [sum(v == "PASS" for v in app), len(app)]


def hold_runs():
    from common import paths
    import glob
    out = []
    for r in sorted(glob.glob(os.path.join(paths.SCRATCH, "runs", "*__HOLD"))):
        rig = os.path.basename(r).split("__")[1]
        out.append((os.path.basename(r), r, os.path.join(paths.RIGS_OUT, f"rig_{rig}.truth.json")))
    return out


def stage_positive(cal, test):
    res = {"judge_version": M.JUDGE_VERSION, "split": {"calibration": cal, "test": test, "retargets": RETARGETS},
           "planned": {}, "captured": {}, "hold": {}}
    for prof in ("planned", "captured"):
        for cid in [c["id"] for c in CLIPS]:
            res[prof][cid] = score(*load_clip(cid), prof)
            print(prof, cid, " ".join(f"{k.split('_')[0]}:{v['verdict'][0]}" for k, v in res[prof][cid].items()),
                  flush=True)
        for cid in RETARGETS:
            res[prof]["rt_" + cid] = score(*load_retarget(cid), prof)
        print(prof, "done", flush=True)
    for name, r, tp in hold_runs():
        X = pickle.load(open(os.path.join(r, "X.pkl"), "rb"))
        res["hold"][name] = score(X, json.load(open(tp)), json.load(open(os.path.join(r, "task.json"))), "planned")
    allc = [c["id"] for c in CLIPS] + ["rt_" + c for c in RETARGETS]
    groups = {"all": allc, "test": test + ["rt_" + c for c in RETARGETS], "calibration": cal}
    res["pass_share"] = {prof: {g: {mid: share(res[prof], mid, ids) for mid in IDS} for g, ids in groups.items()}
                         for prof in ("planned", "captured")}
    # HOLD stands still: it must pass every physical metric; its task (M13) is not attempted by design
    res["hold_pass"] = {mid: share(res["hold"], mid, list(res["hold"])) for mid in IDS if mid != "M13_task"}
    res["hold_pass"]["M13_task"] = [0, 0]
    res["v1_pass_share"] = v1_shares(json.load(open(os.path.join(RESULTS, "controls_v1.json"))),
                                     json.load(open(os.path.join(RESULTS, "retarget_v1.json"))))
    json.dump(res, open(os.path.join(RESULTS, "controls_v2.json"), "w"), indent=1)
    write_tables(res)


def v1_shares(v1, rt1):
    """v1 pass shares on the same 20 clips @24 fps (floor B) and the same 3 retargets (controls_v1.json,
    retarget_v1.json)."""
    rows = {cid: c["runs"][COND]["referee"] for cid, c in v1["clips"].items() if COND in c["runs"]}
    for cid in RETARGETS:
        r = rt1["runs"].get(f"{cid}_24")
        if r:
            rows["rt_" + cid] = {m["id"]: m for m in r["referee"]["metrics"]}
    out = {}
    for mid in IDS:
        app = [r[mid]["verdict"] for r in rows.values() if mid in r and r[mid]["verdict"] != "N/A"]
        out[mid] = [sum(v == "PASS" for v in app), len(app)]
    return out


def cell(m):
    v = m["value"]
    vs = "" if v is None else (f"{v:.3g}" if isinstance(v, (int, float)) else str(v))
    return f"{m['verdict'][0] if m['verdict'] != 'N/A' else '-'} {vs}".strip()


def write_tables(res):
    L = ["# Judge v2 on real motion (generated by `controls/judge_v2.py`)", "",
         f"judge_version {res['judge_version']}. 20 CMU clips at 24 fps (floor B) + 3 retargets onto rig (a) (`rt_`). "
         "Calibration half (captured allowances measured on it): " + ", ".join(res["split"]["calibration"]) +
         ". Test half: " + ", ".join(res["split"]["test"]) + " + retargets.", ""]
    L += ["## Pass share (PASS / applicable)", "", "| metric | v1 (20 clips + 3 rt) | planned all | captured all | captured test half | HOLD (planned) |",
          "|---|---|---|---|---|---|"]
    ps = res["pass_share"]
    for mid in IDS:
        f = lambda x: f"{x[0]}/{x[1]}" if x[1] else "-"  # noqa: E731
        L.append(f"| {mid} | {f(res['v1_pass_share'][mid])} | {f(ps['planned']['all'][mid])} | "
                 f"{f(ps['captured']['all'][mid])} | {f(ps['captured']['test'][mid])} | {f(res['hold_pass'][mid])} |")
    for prof in ("planned", "captured"):
        L += ["", f"## Per clip, {prof} profile", "", "| clip | kind | " + " | ".join(m.split("_")[0] for m in IDS) + " |",
              "|---|---|" + "---|" * len(IDS)]
        for cid, ms in res[prof].items():
            k = kind_of(cid[3:] if cid.startswith("rt_") else cid)
            L.append(f"| {cid} | {k} | " + " | ".join(cell(ms[m]) for m in IDS) + " |")
    open(os.path.join(RESULTS, "tables_v2.md"), "w").write("\n".join(L) + "\n")


# ---------------------------------------------------------------------------------------------- negative controls
def copyX(X):
    Y = dict(X)
    for k in ("verts", "seg_com", "role_mats", "rig_mats", "scene_gravity"):
        Y[k] = np.array(X[k], float).copy()
    return Y


def translate(Y, off, parts=None, truth=None):
    """Add a per-frame offset (T,3) to the body (or to the listed roles only)."""
    if parts is None:
        Y["verts"] += off[:, None, :]
        Y["seg_com"] += off[:, None, :]
        Y["role_mats"][:, :, :3, 3] += off[:, None, :]
        return Y
    vm = np.zeros(Y["verts"].shape[1], bool)
    for p in truth["parts"]:
        if p["role"] in parts:
            vm[p["vertices"]] = True
    Y["verts"][:, vm] += off[:, None, :]
    sm = np.array([s["role"] in parts for s in truth["segments"]])
    Y["seg_com"][:, sm] += off[:, None, :]
    for i, r in enumerate(Y["role_names"]):
        if r in parts:
            Y["role_mats"][:, i, :3, 3] += off
    return Y


def ramp(T, a, b):
    """0 before a, cosine ramp to 1 at b, 1 after."""
    r = np.zeros(T)
    t = np.arange(T)
    x = np.clip((t - a) / max(1, b - a), 0, 1)
    r[:] = 0.5 - 0.5 * np.cos(np.pi * x)
    return r


def stance_interval(C):
    """Longest planted interval (first..last slow pivot frame) of any foot, away from the clip ends."""
    best = None
    for s_, sl in (("L", slice(0, C.nL)), ("R", slice(C.nL, None))):
        h = C.sole_h[:, sl]
        pv = np.where(h <= C.L["H_SUP"], C.sole_spd[:, sl], np.inf).min(axis=1)
        for a, b in M.runs(C.foot_contact[s_]):
            slow = np.where(pv[a:b + 1] <= M.V_PLANT)[0]
            if len(slow) < 4:
                continue
            s, e = a + slow[0], a + slow[-1]
            if best is None or e - s > best[1] - best[0]:
                best = (s, e)
    return best


def inj_slide(X, truth, task, C, d):
    s, e = stance_interval(C)
    fwd = facing(C)
    off = d * ramp(C.T, s, e)[:, None] * fwd[None, :]
    return translate(copyX(X), off), {"interval": [int(s), int(e)]}


def facing(C):
    """Horizontal direction of travel (net CoM displacement); for clips that stay in place, the pelvis's
    horizontal forward axis, else the ground axis e1."""
    v = M.tangential(C.com_lp[-1] - C.com_lp[0], C.u)
    if np.linalg.norm(v) < 0.1:
        R = C.X["role_mats"][0, C.X["role_names"].index("pelvis"), :3, :3]
        v = max((M.tangential(R[:, k], C.u) for k in range(3)), key=np.linalg.norm)
    if np.linalg.norm(v) < 1e-3:
        v = C.e1
    return v / np.linalg.norm(v)


def inj_height(X, truth, task, C, h):
    return translate(copyX(X), np.tile(h * C.u, (C.T, 1))), {}


def inj_jetpack(X, truth, task, C, k):
    """Flight with apparent gravity (1 - k) g: add 0.5 k g (t - ta)(tb - t) upward over every flight (take-off and
    landing heights unchanged)."""
    Y = copyX(X)
    off = np.zeros((C.T, 3))
    for a, b in C.flights:
        if b - a + 1 < 5:
            continue
        ta, tb = (a - 1) * C.dt, (b + 1) * C.dt
        for t in range(a, b + 1):
            tt = t * C.dt
            off[t] = 0.5 * k * C.g * (tt - ta) * (tb - tt) * C.u
    return translate(Y, off), {}


def static_margin(C, shift, frames):
    m = []
    for t in frames:
        pts = M.support_points(C, t)
        if not len(pts):
            continue
        c = C.com[t] + shift
        p2 = np.stack([pts @ C.e1, pts @ C.e2], 1)
        m.append(M.signed_margin(np.array([c @ C.e1, c @ C.e2]), p2))
    return min(m)


def inj_lean(X, truth, task, C, d):
    """Shift everything above the feet horizontally (forward) by a constant s for the whole clip (no added dynamics),
    with s found by bisection so that the static CoM projection - the true ZMP of a quiet stance - leaves the base
    clip's own support polygon by d at its worst judged frame (clip ends excluded)."""
    fwd = facing(C)
    frames = [t for t in range(C.T) if not C.ends[t]]
    lo, hi = 0.0, 0.5
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        if static_margin(C, mid * fwd, frames) > -d:
            lo = mid
        else:
            hi = mid
    sft = 0.5 * (lo + hi)
    upper = [r for r in C.X["role_names"] if r.split(".")[0] not in ("foot", "toe")]
    off = np.tile(sft * fwd, (C.T, 1))
    return translate(copyX(X), off, upper, truth), {"shift_m": round(sft, 4)}


def rot_about(P, c, axis, ang):
    k = axis / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    R = np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K
    return (P - c) @ R.T + c, R


def inj_pop(X, truth, task, C, theta_deg):
    """One-frame rotation of the left forearm + hand by theta about the elbow (frame at mid clip)."""
    Y = copyX(X)
    t = C.T // 2
    names = Y["role_names"]
    sub = {"forearm.L", "hand.L"}
    E = Y["role_mats"][t, names.index("forearm.L")]
    c, ax = E[:3, 3].copy(), E[:3, 0].copy()
    ang = math.radians(theta_deg)
    vm = np.zeros(Y["verts"].shape[1], bool)
    for p in truth["parts"]:
        if p["role"] in sub:
            vm[p["vertices"]] = True
    Y["verts"][t, vm], R = rot_about(Y["verts"][t, vm], c, ax, ang)
    sm = np.array([s["role"] in sub for s in truth["segments"]])
    Y["seg_com"][t, sm], _ = rot_about(Y["seg_com"][t, sm], c, ax, ang)
    for i, r in enumerate(names):
        if r in sub:
            Y["role_mats"][t, i, :3, :3] = R @ Y["role_mats"][t, i, :3, :3]
            Y["role_mats"][t, i, :3, 3] = rot_about(Y["role_mats"][t, i, :3, 3][None], c, ax, ang)[0][0]
    return Y, {"frame": int(t)}


def inj_vstep(X, truth, task, C, dv):
    """Upper body (pelvis and above) gains dv forward in one frame and loses it 0.2 s later (two velocity steps)."""
    t0 = C.T // 2
    n = max(2, int(round(0.2 * C.fps)))
    t = np.arange(C.T)
    s = np.clip(t - t0, 0, n) * C.dt * dv
    upper = [r for r in C.X["role_names"] if r.split(".")[0] not in ("thigh", "shin", "foot", "toe")]
    return translate(copyX(X), s[:, None] * facing(C)[None, :], upper, truth), {"frame": int(t0)}


def resample(X, tau):
    """X evaluated at fractional source frames tau (cubic spline in time, so a ballistic arc stays a parabola to
    interpolation accuracy; rotations re-orthonormalised)."""
    from scipy.interpolate import CubicSpline
    Y = copyX(X)
    src = np.arange(len(X["frames"]))
    for k in ("verts", "seg_com", "role_mats", "rig_mats"):
        Y[k] = CubicSpline(src, np.asarray(X[k], float), axis=0)(tau)
    Y["geom_src"] = {k: dict(v, mats=np.asarray(v["mats"])[np.rint(tau).astype(int).clip(0, len(X["frames"]) - 1)])
                     for k, v in X["geom_src"].items()}
    R = Y["role_mats"][:, :, :3, :3]
    U, _S, Vt = np.linalg.svd(R)
    Y["role_mats"][:, :, :3, :3] = U @ Vt
    return Y


def inj_landing(X, truth, task, C, k):
    """Landing compressed in time by k: the 0.4 s after touchdown of the longest flight play k times faster, the rest
    of the clip follows (the end is held)."""
    a, b = max(C.flights, key=lambda r: r[1] - r[0])
    W = 0.4 * C.fps
    t = np.arange(C.T, dtype=float)
    tau = np.where(t <= b, t, np.where(t <= b + W / k, b + (t - b) * k, t + W - W / k))
    return resample(X, np.clip(tau, 0, C.T - 1)), {"touchdown": int(b + 1)}


def gravity(task, gz):
    t = copy.deepcopy(task)
    t["world"]["gravity"] = [0.0, 0.0, -gz]
    return t


HOLDS = ["S1_flat_walk__mixamo__s0__HOLD", "S6_sit_stand__mixamo__s0__HOLD", "S8_jump_down__mixamo__s0__HOLD"]


def load_hold(name):
    from common import paths
    r = os.path.join(paths.SCRATCH, "runs", name)
    rig = name.split("__")[1]
    return (pickle.load(open(os.path.join(r, "X.pkl"), "rb")),
            json.load(open(os.path.join(paths.RIGS_OUT, f"rig_{rig}.truth.json"))),
            json.load(open(os.path.join(r, "task.json"))))


def load_base(key):
    """'clip:<cid>' = real clip judged with the captured profile; 'hold:<run>' = HOLD (planned, noise-free idle on
    rig a) judged with the planned profile."""
    src, name = key.split(":", 1)
    return (load_clip(name), "captured") if src == "clip" else (load_hold(name), "planned")


def stage_negative(quick=False, only=None):
    walks = ["clip:16_15", "clip:35_01", "clip:02_01"]
    stands = ["clip:140_07", "clip:113_21", "clip:140_06"]
    jumps = ["clip:16_05", "clip:118_10", "clip:16_01"]
    holds = ["hold:" + h for h in HOLDS]
    plans = [
        ("slide", "M1_skate", inj_slide, [0.005, 0.01, 0.02, 0.03, 0.05, 0.10], walks + stands + holds, "m"),
        ("lower", "M2_penetration", lambda X, tr, ta, C, h: inj_height(X, tr, ta, C, -h),
         [0.0025, 0.005, 0.01, 0.02, 0.04, 0.08], walks + stands + holds, "m"),
        ("raise", "M3_float", inj_height, [0.005, 0.01, 0.02, 0.04, 0.08], walks + stands + holds, "m"),
        ("jetpack", "M4_ballistic", inj_jetpack, [0.05, 0.1, 0.2, 0.3, 0.5], jumps, "fraction of g removed"),
        # 140_06 (idle with weight shifts and steps) is not a quiet stance: its static CoM already leaves the polygon
        # while stepping, so the static-ZMP construction has no defined size there
        ("lean", "M5_zmp", inj_lean, [0.005, 0.01, 0.02, 0.03, 0.04, 0.06, 0.08], stands[:2] + holds,
         "m outside the sole (static)"),
        ("pop", "M11_pops", inj_pop, [5, 10, 15, 20, 30, 45], walks + stands + holds, "deg (one frame)"),
        ("vstep", "M11_pops", inj_vstep, [0.2, 0.35, 0.5, 0.75, 1.0], walks + stands + holds, "m/s"),
        ("landing", "M8_grf", inj_landing, [1.5, 2.0, 3.0, 4.0], jumps, "time compression factor"),
    ]
    if quick:
        plans = [(n, m, f, s[::2], c[:1] + c[-1:], u) for n, m, f, s, c, u in plans]
    out = {"judge_version": M.JUDGE_VERSION, "defects": {}}
    path = os.path.join(RESULTS, "negative_v2.json")
    if only:
        out = json.load(open(path))
        plans = [p for p in plans if p[0] in only]
    for name, target, fn, sizes, bases, unit in plans:
        rec = {"target": target, "unit": unit, "sizes": sizes, "clips": {}}
        for key in bases:
            (X, truth, task), prof = load_base(key)
            base = score(X, truth, task, prof)
            C = M.Ctx(X, truth, task, prof)
            row = {"profile": prof, "base": {k: v["verdict"] for k, v in base.items()},
                   "base_value": base[target]["value"], "runs": []}
            for sz in sizes:
                Y, meta = fn(X, truth, task, C, sz)
                sc = score(Y, truth, task, prof)
                row["runs"].append({"size": sz, "meta": meta, "verdicts": {k: v["verdict"] for k, v in sc.items()},
                                    "target_value": sc[target]["value"]})
            rec["clips"][key] = row
            print(name, key, prof, row["base"][target], row["base_value"],
                  [(r["size"], r["verdicts"][target], r["target_value"]) for r in row["runs"]], flush=True)
        out["defects"][name] = summarize(rec)
    if not only or "gravity" in only:
        out["defects"]["gravity"] = gravity_controls([w.split(":")[1] for w in walks[:2] + jumps[:2]])
    json.dump(out, open(path, "w"), indent=1)
    plot_negative(out)
    write_negative_table(out)


def write_negative_table(out):
    L = [f"# Judge v{out['judge_version']} negative controls (generated by `controls/judge_v2.py --stages negative`)", "",
         "One defect of known size injected into real clips (judged with the `captured` profile) and into HOLD runs "
         "(noise-free idle on rig a, `planned` profile). *Caught at* = smallest injected size at which the target "
         "metric reaches FAIL (WARN) on every base clip whose own verdict was below that level (n = such clips). "
         "Cross-talk = other metrics whose verdict got worse than on the base clip (count of base clips, per size).", "",
         "| defect | target | unit | base | FAIL at (n) | WARN at (n) | target value vs size (first base clip) | cross-talk |",
         "|---|---|---|---|---|---|---|---|"]
    for name, rec in out["defects"].items():
        if name == "gravity":
            continue
        for grp, d in rec["detect"].items():
            row = next(r for k, r in rec["clips"].items() if k.startswith(grp + ":"))
            vals = ", ".join(f"{x['size']}: {x['target_value']}" for x in row["runs"])
            ct = "; ".join(f"{sz}: " + ", ".join(f"{k.split('_')[0]}×{c}" for k, c in v.items()) for sz, v in d["cross_talk"].items())
            L.append(f"| {name} | {rec['target']} | {rec['unit']} | {'real (captured)' if grp == 'clip' else 'HOLD (planned)'} | "
                     f"{d['FAIL'] if d['FAIL'] is not None else 'not caught'} ({d['FAIL_base_clips']}) | "
                     f"{d['WARN'] if d['WARN'] is not None else 'not caught'} ({d['WARN_base_clips']}) | "
                     f"base {row['base_value']}; {vals} | {ct or 'none'} |")
    g = out["defects"].get("gravity", {})
    if g:
        L += ["", "## Gravity", "", "Earth clip judged under Moon gravity; the same clip time-stretched by sqrt(9.81/1.62) = 2.46 "
              "(Froude-similar motion under Moon gravity) judged under Moon and under Earth. M4 / M14 verdict and value.", "",
              "| clip | Earth as Earth | Earth as Moon | Moon as Moon | Moon as Earth |", "|---|---|---|---|---|"]
        for cid, r in g.items():
            L.append(f"| {cid} | " + " | ".join(f"M4 {r[c]['M4_ballistic']}; M14 {r[c]['M14_gait_gravity']}"
                                                for c in ("earth_as_earth", "earth_as_moon", "moon_as_moon", "moon_as_earth")) + " |")
    open(os.path.join(RESULTS, "negative_v2.md"), "w").write("\n".join(L) + "\n")


def summarize(rec):
    """Per base set (real clips / HOLD): smallest size at which the target metric reaches FAIL (WARN) on EVERY base
    clip whose own verdict was below that level; cross-talk = other metrics that get worse than on the base clip."""
    t = rec["target"]
    rec["detect"] = {}
    for grp in ("clip", "hold"):
        rows = {k: r for k, r in rec["clips"].items() if k.startswith(grp + ":")}
        if not rows:
            continue
        d = {}
        for lvl in ("FAIL", "WARN"):
            elig = [r for r in rows.values() if ORDER[r["base"][t]] < ORDER[lvl]]
            d[lvl] = None
            for sz in rec["sizes"]:
                if elig and all(ORDER[x["verdicts"][t]] >= ORDER[lvl] for r in elig for x in r["runs"] if x["size"] == sz):
                    d[lvl] = sz
                    break
            d[lvl + "_base_clips"] = len(elig)
        cross = {}
        for r in rows.values():
            for x in r["runs"]:
                for k, v in x["verdicts"].items():
                    if k != t and ORDER[v] > ORDER[r["base"][k]] and ORDER[v] >= 1:
                        cross.setdefault(str(x["size"]), {}).setdefault(k, 0)
                        cross[str(x["size"])][k] += 1
        d["cross_talk"] = cross
        d["profile"] = "captured" if grp == "clip" else "planned"
        rec["detect"][grp] = d
    return rec


def gravity_controls(clips):
    """Earth clip judged under Moon gravity (must fail); the same clip time-stretched by sqrt(gE/gM) (Froude-similar
    motion under Moon gravity) judged under Moon (should behave like the Earth clip under Earth) and under Earth (must
    fail)."""
    gE, gM = 9.81, 1.62
    k = math.sqrt(gE / gM)
    out = {}
    for cid in clips:
        X, truth, task = load_clip(cid)
        r = {"earth_as_earth": score(X, truth, task, "captured")}
        XM = copyX(X)
        XM["scene_gravity"] = np.array([0, 0, -gM])
        r["earth_as_moon"] = score(XM, truth, gravity(task, gM), "captured")
        T = len(X["frames"])
        n = int((T - 1) * k) + 1
        Y = resample(X, np.arange(n) / k)
        Y["frames"] = np.arange(1, n + 1)
        Y["scene_gravity"] = np.array([0, 0, -gM])
        r["moon_as_moon"] = score(Y, truth, gravity(task, gM), "captured")
        Y2 = dict(Y)
        Y2["scene_gravity"] = np.array([0, 0, -gE])
        r["moon_as_earth"] = score(Y2, truth, task, "captured")
        out[cid] = {c: {m: v["verdict"] + (f" {v['value']:.3g}" if isinstance(v["value"], (int, float)) else "")
                        for m, v in s.items()} for c, s in r.items()}
        print("gravity", cid, {c: (s["M4_ballistic"], s["M14_gait_gravity"]) for c, s in out[cid].items()}, flush=True)
    return out


def plot_negative(out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    defs = [k for k in out["defects"] if k != "gravity"]
    fig, axs = plt.subplots(2, 4, figsize=(15, 7))
    for ax, name in zip(axs.flat, defs):
        rec = out["defects"][name]
        t = rec["target"]
        for j, (cid, row) in enumerate(rec["clips"].items()):
            xs = [r["size"] for r in row["runs"]]
            ys = [ORDER[r["verdicts"][t]] + 0.04 * (j - 4) for r in row["runs"]]
            ax.plot(xs, ys, marker="o", ls="-" if cid.startswith("clip") else "--", label=cid.split("__")[0], alpha=0.8)
        ax.set_title(f"{name} -> {t}", fontsize=10)
        ax.set_yticks([0, 1, 2], ["PASS", "WARN", "FAIL"])
        ax.set_xlabel(rec["unit"], fontsize=8)
        ax.legend(fontsize=7)
        ax.grid(alpha=0.3)
    fig.suptitle(f"Judge v{out['judge_version']} negative controls: verdict of the target metric vs injected defect size "
                 "(solid: real clips, captured profile; dashed: HOLD, planned profile)")
    fig.tight_layout()
    os.makedirs(EVID, exist_ok=True)
    fig.savefig(os.path.join(EVID, "negative_v2.png"), dpi=80)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stages", default="noise,positive,negative")
    ap.add_argument("--scratch", default=None, help="control scratch root (default $WB_CONTROL_SCRATCH)")
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--defects", default="", help="negative stage: re-run only these defects (merged into the file)")
    a = ap.parse_args()
    global SCR
    if a.scratch:
        SCR = a.scratch
    cal, test = split()
    st = a.stages.split(",")
    if "noise" in st:
        stage_noise(cal)
    if "positive" in st:
        stage_positive(cal, test)
    if "negative" in st:
        stage_negative(a.quick, [x for x in a.defects.split(",") if x])
    if "negtable" in st:
        out = json.load(open(os.path.join(RESULTS, "negative_v2.json")))
        plot_negative(out)
        write_negative_table(out)


if __name__ == "__main__":
    main()
