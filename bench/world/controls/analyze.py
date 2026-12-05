"""Stage 5: diagnostics and sensitivity on top of the referee (bpy for extraction; the referee's own code for every
number). Nothing in bench/world/verifier is edited: variants are made by changing the INPUT (sole vertex widths,
floor position, segment trajectories smoothed before differencing) or, for the contact band only, by setting the
module constant `metrics.H_CONTACT` inside this process.

  python -I analyze.py --scratch SCRATCH

Writes bench/world/controls/results/controls.json and SCRATCH/analysis/<run>.npz (series for the plots).
"""
import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
BENCH = os.path.dirname(HERE)
sys.path.insert(0, BENCH)
sys.path.insert(0, HERE)

import numpy as np  # noqa: E402
from scipy.signal import savgol_filter  # noqa: E402

from clips import CLIPS  # noqa: E402
from verifier import extract  # noqa: E402
from verifier import metrics_v1 as metrics  # noqa: E402  (the v1 study is pinned to judge v1)

IDS = ["M1_skate", "M2_penetration", "M3_float", "M4_ballistic", "M5_zmp", "M7u_unilateral", "M8_grf", "M11_pops",
       "M13_task", "M14_gait_gravity"]


def load_X(run_dir, cache):
    truth = json.load(open(os.path.join(run_dir, "truth.json")))
    task = json.load(open(os.path.join(run_dir, "task.json")))
    if os.path.exists(cache):
        import pickle
        X = pickle.load(open(cache, "rb"))
    else:
        import pickle
        X = extract.extract(os.path.join(run_dir, "control.blend"), truth, task)
        pickle.dump(X, open(cache, "wb"))
    return X, truth, task


def copyX(X):
    Y = dict(X)
    Y["verts"] = X["verts"].copy()
    Y["seg_com"] = X["seg_com"].copy()
    Y["geom_src"] = {k: dict(v, mats=v["mats"].copy()) for k, v in X["geom_src"].items()}
    return Y


def sole_pairs(truth):
    """Lateral vertex pairs (minus, plus) of each sole slab end, with their class."""
    out = []
    for s in "LR":
        sv = truth["sole_vertices"][s]
        h, b, t = sv["heel"], sv["ball"], sv["toe"]
        out += [("heel", h[0], h[1]), ("ball", b[1], b[0]), ("ball", b[2], b[3]), ("toe", t[1], t[0])]
    return out


def set_widths(X, truth, half):
    """half: dict class -> half width (m). Moves only the bottom sole vertices, symmetric about the slab axis."""
    V = X["verts"]
    for cls, a, b in sole_pairs(truth):
        mid = (V[:, a] + V[:, b]) / 2
        u = V[:, b] - V[:, a]
        u /= np.linalg.norm(u, axis=1, keepdims=True)
        V[:, a] = mid - half[cls] * u
        V[:, b] = mid + half[cls] * u


def ctx(X, truth, task, band=0.005, smooth=None):
    old = metrics.H_CONTACT
    metrics.H_CONTACT = band
    try:
        C = metrics.Ctx(X, truth, task)
        if smooth:
            w = smooth if smooth % 2 else smooth + 1
            C.seg_acc = savgol_filter(C.seg, w, 3, deriv=2, delta=C.dt, axis=0)
            C.com_acc = savgol_filter(C.com, w, 3, deriv=2, delta=C.dt, axis=0)
        Fg, zmp, margin, ml, _ = metrics.dynamics(C)
        e = metrics.ballistic_residual(C)
        out = {"C": C, "Fg": Fg, "zmp": zmp, "margin": margin, "ml": ml, "e": e,
               "M5": metrics.m5_zmp(C, margin, ml), "M7u": metrics.m7u_unilateral(C, Fg), "M8": metrics.m8_grf(C, Fg),
               "M4": metrics.m4_ballistic(C, e)}
    finally:
        metrics.H_CONTACT = old
    return out


def generous_margin(r, truth, reach=0.02):
    """ZMP exactly as the referee computes it, but the support polygon is the hull of ALL bottom sole vertices of
    every foot whose lowest sole point is within `reach` of the floor (an upper bound on what better contact
    detection could give)."""
    C = r["C"]
    mg = np.full(C.T, np.nan)
    sides = {s: np.array(truth["sole_vertices"][s]["all"]) for s in "LR"}
    n = len(sides["L"])
    for t in range(C.T):
        if np.isnan(r["margin"][t]):
            continue
        pts = []
        for k, s in enumerate("LR"):
            h = C.sole_h[t, k * n:(k + 1) * n]
            if h.min() <= reach:
                pts.append(C.V[t, sides[s]])
        if not pts:
            continue
        P = np.concatenate(pts)
        mg[t] = metrics.signed_margin(r["zmp"][t], np.stack([P @ C.e1, P @ C.e2], 1))
    return mg


def m5_stats(r, margin=None):
    C, mg = r["C"], (r["margin"] if margin is None else margin)
    ok = ~np.isnan(mg) & ~C.impact
    v = mg[ok]
    m = r["M5"] if margin is None else metrics.m5_zmp(C, mg, r["ml"])
    return {"verdict": m["verdict"], "worst_m": m["value"], "n": int(ok.sum()),
            "frac_below_-2cm": float((v < -0.02).mean()) if len(v) else None,
            "frac_below_+1cm": float((v < 0.01).mean()) if len(v) else None,
            "p05_m": float(np.percentile(v, 5)) if len(v) else None, "p50_m": float(np.percentile(v, 50)) if len(v) else None}


def sole_classes(truth):
    cls = []
    for s in "LR":
        for k in ("heel", "ball", "toe"):
            cls += [(s, k)] * len(truth["sole_vertices"][s][k])
    return cls


def m1_decomp(C, truth):
    """Referee M1 phase rule (h <= 5 mm for >= 100 ms) split by sole class, plus 'planted drift': the same phase
    measured from its first frame with tangential speed <= 0.1 m/s (R3's own speed clause)."""
    P = C.V[:, C.sole_all]
    vel = metrics.tangential(metrics.central_vel(P, C.dt), C.u)
    spd = np.linalg.norm(vel, axis=2)
    near = C.sole_h <= metrics.H_CONTACT
    minlen = max(2, int(math.ceil(metrics.MIN_PHASE_S * C.fps)))
    cls = sole_classes(truth)
    res = {k: {"D": [], "Dplant": [], "entry_speed": []} for k in ("heel", "ball", "toe")}
    for j in range(P.shape[1]):
        k = cls[j][1]
        for a, b in metrics.runs(near[:, j]):
            if b - a + 1 < minlen:
                continue
            D = float(np.linalg.norm(metrics.tangential(P[b, j] - P[a, j], C.u)))
            slow = np.where(spd[a:b + 1, j] <= metrics.V_PLANT)[0]
            Dp = float(np.linalg.norm(metrics.tangential(P[b, j] - P[a + slow[0], j], C.u))) if len(slow) else D
            res[k]["D"].append(D)
            res[k]["Dplant"].append(Dp)
            res[k]["entry_speed"].append(float(spd[a, j]))
    out = {}
    for k, r in res.items():
        D = np.array(r["D"])
        out[k] = {"phases": int(len(D)), "max_drift_m": float(D.max()) if len(D) else None,
                  "frac_over_2cm": float((D > 0.02).mean()) if len(D) else None,
                  "median_entry_speed_mps": float(np.median(r["entry_speed"])) if len(D) else None,
                  "max_planted_drift_m": float(np.max(r["Dplant"])) if len(D) else None,
                  "frac_planted_over_2cm": float((np.array(r["Dplant"]) > 0.02).mean()) if len(D) else None}
    return out, spd


def m2_decomp(C, truth):
    cls = sole_classes(truth)
    d = np.maximum(0, -C.sole_h)
    out = {}
    for k in ("heel", "ball", "toe"):
        js = [j for j, c in enumerate(cls) if c[1] == k]
        out[k] = float(d[:, js].max())
    nonsole = np.ones(C.V.shape[1], bool)
    nonsole[C.sole_all] = False
    out["non_sole"] = float(C.depth[:, nonsole].max())
    return out


def pops(C):
    """Series used for the pop plots and the M11 decomposition (same formulas as metrics.m11_pops)."""
    X = C.X
    names = X["role_names"]
    R = X["role_mats"][:, :, :3, :3]
    P = X["role_mats"][:, :, :3, 3]
    k = {n: i for i, n in enumerate(names)}
    parent = {"spine": "pelvis", "chest": "spine", "neck": "chest", "head": "neck"}
    for s in "LR":
        parent.update({f"shoulder.{s}": "chest", f"upper_arm.{s}": f"shoulder.{s}", f"forearm.{s}": f"upper_arm.{s}",
                       f"hand.{s}": f"forearm.{s}", f"thigh.{s}": "pelvis", f"shin.{s}": f"thigh.{s}",
                       f"foot.{s}": f"shin.{s}", f"toe.{s}": f"foot.{s}"})
    W = {}
    for n in names:
        i = k[n]
        Rr = np.einsum("tji,tjk->tik", R[:, k[parent[n]]], R[:, i]) if n in parent else R[:, i]
        W[n] = metrics.rot_angle(np.einsum("tji,tjk->tik", Rr[:-1], Rr[1:])) * C.fps
    A = {}
    for n in ("pelvis", "hand.L", "hand.R"):
        v = np.diff(P[:, k[n]], axis=0) * C.fps
        A[n] = np.linalg.norm(np.diff(v, axis=0), axis=1) * C.fps   # m/s^2, at frames 1..T-2
    return W, A


def m11_decomp(C, W, A):
    win = max(3, int(0.5 * C.fps))
    by = {}
    for n, w in W.items():
        med = np.array([np.median(w[max(0, t - win):t + win + 1]) for t in range(len(w))])
        for t in range(len(w)):
            if C.impact[t] or C.impact[t + 1]:
                continue
            if w[t] > max(6 * med[t], 8.0) or w[t] > 25.0:
                grp = n.split(".")[0]
                by.setdefault(grp, []).append(float(w[t]))
    acc = {}
    for n, a in A.items():
        ok = ~C.impact[1:-1]
        acc[n] = {"p50": float(np.percentile(a[ok], 50)), "p99": float(np.percentile(a[ok], 99)),
                  "frac_over_15": float((a[ok] > 15.0).mean())}
    return {"spikes_by_joint": {g: {"n": len(v), "max_rad_s": max(v)} for g, v in by.items()}, "acc_mps2": acc}


def flight_stats(C, kind):
    fl = metrics.runs(C.flight)
    return {"flight_frames": int(C.flight.sum()), "flight_phases": len(fl),
            "longest_flight_s": float(max((b - a + 1) for a, b in fl) * C.dt) if fl else 0.0}


def m4_mid(r):
    C, e = r["C"], r["e"]
    vals = []
    for a, b in C.flights:
        idx = [t for t in range(a + 3, b - 2) if not np.isnan(e[t])]
        vals += list(e[idx])
    return {"mid_flight_median": float(np.median(vals)) if vals else None,
            "mid_flight_max": float(np.max(vals)) if vals else None, "n": len(vals)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scratch", required=True)
    ap.add_argument("--clips", default="")
    a = ap.parse_args()
    runs = os.path.join(a.scratch, "runs")
    ana = os.path.join(a.scratch, "analysis")
    os.makedirs(ana, exist_ok=True)
    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    out = {"schema": "forma-world-bench/controls@1", "clips": {}}
    for c in CLIPS:
        if a.clips and c["id"] not in a.clips.split(","):
            continue
        cid = c["id"]
        prepj = json.load(open(os.path.join(a.scratch, "prep", cid, "prep.json")))
        rec = {"kind": c["kind"], "desc": c["desc"], "subject": cid.split("_")[0], "H_m": prepj["sole"]["H"],
               "frames_120": prepj["frames"], "speed_mps": prepj["speed_mps"], "floor_level": prepj["floor"],
               "floor_fit": prepj["floor_fit"], "runs": {}}
        for fl, fps in (("B", 120), ("B", 24), ("A", 120), ("A", 24)):
            name = f"{cid}_{fl}_{fps}"
            d = os.path.join(runs, name)
            m = json.load(open(os.path.join(d, "verify", "metrics.json")))
            R = {"referee": {x["id"]: {"verdict": x["verdict"], "value": x["value"], "limit": x["limit"], "unit": x["unit"],
                                       "message": x["message"]} for x in m["metrics"] if x["id"] in IDS},
                 "verdict": m["verdict"]}
            if fl == "B":
                X, truth, task = load_X(d, os.path.join(ana, name + ".X.pkl"))
                H = truth["height_m"]
                base = ctx(X, truth, task)
                C = base["C"]
                ref_margin = np.load(os.path.join(d, "verify", "overlay.npz"))["zmp_margin"]
                R["reproduces_referee_m5"] = bool(np.allclose(np.nan_to_num(base["margin"], nan=9), np.nan_to_num(ref_margin, nan=9), atol=1e-5))
                R["m1"], spd = m1_decomp(C, truth)
                R["m2"] = m2_decomp(C, truth)
                R["flight"] = flight_stats(C, c["kind"])
                R["m4_mid"] = m4_mid(base)
                Wv, Av = pops(C)
                R["m11"] = m11_decomp(C, Wv, Av)
                fu = (base["Fg"] @ C.u) / C.BW
                okc = C.contact_any.copy()
                okc[0] = okc[-1] = False
                R["grf"] = {"p50": float(np.nanpercentile(fu[okc], 50)), "p99": float(np.nanpercentile(fu[okc], 99)),
                            "frac_le_0": float((fu[okc] <= 0).mean())}
                # ---------------- M5 sensitivity (one factor at a time from the referee setting)
                S = {"referee": m5_stats(base)}
                hw_model = truth["sole_vertices"] and None
                for lab, half in (("anthro_trapezoid", {"heel": 0.037 * H / 2, "ball": 0.055 * H / 2, "toe": 0.055 * H / 2}),
                                  ("anthro_heel_breadth_all", {"heel": 0.037 * H / 2, "ball": 0.037 * H / 2, "toe": 0.037 * H / 2})):
                    Y = copyX(X)
                    set_widths(Y, truth, half)
                    S["width_" + lab] = m5_stats(ctx(Y, truth, task))
                for dz in (-0.01, 0.01):
                    Y = copyX(X)
                    Y["geom_src"]["floor"]["mats"][:, 2, 3] += dz
                    S[f"floor_{dz * 100:+.0f}cm"] = m5_stats(ctx(Y, truth, task))
                for band in (0.010, 0.015):
                    S[f"band_{band * 1000:.0f}mm"] = m5_stats(ctx(X, truth, task, band=band))
                sm_windows = {120: [9, 25], 24: [5]}[fps]
                SM = {}
                for w in sm_windows:
                    r = ctx(X, truth, task, smooth=w)
                    S[f"sg_{w}f_{w / fps * 1000:.0f}ms"] = m5_stats(r)
                    SM[f"sg_{w}f"] = {"M4": r["M4"]["verdict"], "M4_value": r["M4"]["value"], "M4_mid": m4_mid(r),
                                      "M7u": r["M7u"]["verdict"], "M7u_value": r["M7u"]["value"],
                                      "M8": r["M8"]["verdict"], "M8_value": r["M8"]["value"]}
                wbest = sm_windows[0]
                S[f"sg_{wbest}f+band_10mm"] = m5_stats(ctx(X, truth, task, band=0.010, smooth=wbest))
                S["polygon_whole_soles_2cm"] = m5_stats(base, generous_margin(base, truth))
                rb = ctx(X, truth, task, smooth=wbest)
                gm = generous_margin(rb, truth)
                S[f"sg_{wbest}f+polygon_whole_soles_2cm"] = m5_stats(rb, gm)
                R["m5_sensitivity"] = S
                R["smoothing_other"] = SM
                # series for plots
                np.savez_compressed(os.path.join(ana, name + ".series.npz"), margin=base["margin"], grf=fu,
                                    contact=C.contact_any, flight=C.flight, impact=C.impact, sole_h=C.sole_h, sole_spd=spd,
                                    sole_cls=np.array([f"{s}{k}" for s, k in sole_classes(truth)]), e=base["e"],
                                    acc_pelvis=Av["pelvis"], acc_handL=Av["hand.L"], acc_handR=Av["hand.R"],
                                    w_toeL=Wv["toe.L"], w_toeR=Wv["toe.R"], w_shinL=Wv["shin.L"], w_handL=Wv["hand.L"],
                                    w_footL=Wv["foot.L"], fps=C.fps,
                                    margin_sg=rb["margin"], margin_sg_generous=gm, grf_sg=(rb["Fg"] @ C.u) / C.BW)
            rec["runs"][f"{fl}_{fps}"] = R
            print(name, R["verdict"], flush=True)
        out["clips"][cid] = rec
    json.dump(out, open(os.path.join(HERE, "results", "controls.json"), "w"), indent=1,
              default=lambda o: o.item() if hasattr(o, "item") else str(o))


if __name__ == "__main__":
    main()
