"""Stage 2 (numpy only): parse the CMU clips, run forward kinematics, build the sole model per subject and
measure the floor height per clip. Run with `python -I` (it reads downloaded files).

  python -I prep.py --raw RAW_DIR --out WORK_DIR

Writes WORK_DIR/<clip>/fk.npz and WORK_DIR/<clip>/prep.json. All rules below were fixed before any
verifier run; none of them looks at a metric.

Sole model (per subject, per side; shared by every clip of the subject):
  * Stature H = (femur + tibia length) / 0.4918 (de Leva thigh 0.2425 H + shank 0.2493 H, R3 §3.1 / rigs/anthro.py).
  * Sole plane orientation: "flat-foot" frames = ankle and ball joints both slower than 0.1 m/s (horizontal,
    5-frame central difference) and both within 1 cm of their clip-wide 5th-percentile height. In those frames
    the world down vector is mapped into the foot's rest frame; its normalised mean is the sole normal n
    (same for the toe segment). Spread reported as the mean angle to n.
  * Sole plane = 0.039 H below the ankle joint along n (ankle height, R3 §9.7 / anthro.py).
  * Heel 0.25 l_f behind the ankle, ball joint at 0.48 l_f ahead of it (heel->ball 0.73 l_f, R3 §9.7), toe tip =
    CMU toe-segment end projected on the toe sole plane.
  * Sole width as the bench rig: 2 x 1.04 x 0.029 H = 0.0603 H, rectangle heel->toe; thickness 0.011 H.
Every clip loses its first and last 10 frames (EDGE_TRIM).
Floor (per clip): lowest sole corner per foot and frame; frames where that corner moves < 0.1 m/s horizontally
are "stationary"; floor z = median of their heights. Uncertainty = half the inter-quartile range, plus the
spread of per-stance medians.
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np  # noqa: E402

import asfamc  # noqa: E402
from clips import CLIPS  # noqa: E402

FOOT_NAMES = {"L": ("lfoot", "ltoes"), "R": ("rfoot", "rtoes")}
V_FLAT = 0.10
ANKLE_H = 0.039
SOLE_HALF_W = 1.04 * 0.029
SOLE_T = 0.011
EDGE_TRIM = 10  # frames dropped at each end of every clip (capture start/stop solver artefacts, e.g. a 198 rad/s
#                 one-frame arm flip at frame 2 of 16_15); fixed rule, applied to every clip alike


def speed_h(p, fps, k=2):
    v = np.zeros(len(p))
    v[k:-k] = np.linalg.norm((p[2 * k:, :2] - p[:-2 * k, :2]), axis=1) / (2 * k / fps)
    v[:k] = v[k]
    v[-k:] = v[-k - 1]
    return v


def load(raw, clip):
    subj = clip["id"].split("_")[0]
    asf = asfamc.parse_asf(os.path.join(raw, subj + ".asf"))
    root, dofs = asfamc.parse_amc(os.path.join(raw, clip["id"] + ".amc"), asf)
    a, b = clip.get("trim", (0, len(root)))
    a, b = a + EDGE_TRIM, min(b, len(root)) - EDGE_TRIM
    root = root[a:b]
    dofs = {k: v[a:b] for k, v in dofs.items()}
    K = asfamc.fk(asf, root, dofs)
    K["asf"] = asf
    return K


def flat_frames(K, side, fps):
    i = K["names"].index
    fo, to = FOOT_NAMES[side]
    ank = K["head"][:, i(fo)]
    ball = K["head"][:, i(to)]
    ok = (speed_h(ank, fps) < V_FLAT) & (speed_h(ball, fps) < V_FLAT)
    ok &= ank[:, 2] < np.percentile(ank[:, 2], 5) + 0.01
    ok &= ball[:, 2] < np.percentile(ball[:, 2], 5) + 0.01
    return ok


def sole_normal(Ks, side, bone, fps):
    D = []
    for K in Ks:
        m = flat_frames(K, side, fps)
        R = K["rot"][m, K["names"].index(bone)]
        D.append(np.einsum("tji,j->ti", R, np.array([0, 0, -1.0])))  # R^T down
    D = np.concatenate(D)
    n = D.mean(axis=0)
    n /= np.linalg.norm(n)
    spread = float(np.degrees(np.arccos(np.clip(D @ n, -1, 1))).mean())
    return n, spread, len(D)


def sole_model(Ks, fps):
    K = Ks[0]
    i = K["names"].index
    asf = K["asf"]
    s = asf["scale"]
    legs = []
    for sd in "lr":
        legs.append((asf["bones"][sd + "femur"]["length"] + asf["bones"][sd + "tibia"]["length"]) * s)
    H = float(np.mean(legs) / 0.4918)
    out = {"H": H, "sides": {}}
    for side, (fo, to) in FOOT_NAMES.items():
        n, spr, nfr = sole_normal(Ks, side, fo, fps)
        nt, sprt, _ = sole_normal(Ks, side, to, fps)
        A = K["rest_head"][i(fo)]
        B = K["rest_head"][i(to)]
        E = K["rest_tail"][i(to)]
        ha = ANKLE_H * H

        def proj(p, n=n, o=A, h=ha):
            return p + (h - (p - o) @ n) * n
        Ap, Bp = proj(A), proj(B)
        f = Bp - Ap
        d_ab = float(np.linalg.norm(f))
        f /= d_ab
        lf = d_ab / 0.48
        heel = Ap - 0.25 * lf * f
        # toe plane: through Bp with normal nt
        Ep = E + ((Bp - E) @ nt) * nt
        ft = Ep - Bp
        ft /= np.linalg.norm(ft)
        out["sides"][side] = {
            "n_foot": n.tolist(), "n_toe": nt.tolist(), "flat_spread_deg": [spr, sprt], "flat_frames": nfr,
            "heel": heel.tolist(), "ball": Bp.tolist(), "toe": Ep.tolist(), "fwd": f.tolist(), "fwd_toe": ft.tolist(),
            "foot_length_m": float(lf * 0.73 + np.linalg.norm(Ep - Bp)), "lf_anthro_m": lf,
        }
    out["half_width"] = SOLE_HALF_W * H
    out["thickness"] = SOLE_T * H
    out["ankle_height"] = ANKLE_H * H
    return out


def slab(p0, p1, fwd, n, hw, t):
    """8 corners of a slab from p0 to p1 (bottom on the plane with down-normal n), width 2hw, thickness t.
    Order: bottom (p0-l, p0+l, p1+l, p1-l), then top."""
    lat = np.cross(n, fwd)
    lat /= np.linalg.norm(lat)
    bot = [p0 - hw * lat, p0 + hw * lat, p1 + hw * lat, p1 - hw * lat]
    top = [b - t * n for b in bot]
    return np.array(bot + top)


def sole_corners_rest(sm, side, hw_scale=1.0, hw_heel=None, hw_ball=None):
    """Bottom sole corners in rest coordinates: dict bone -> (4,3) points. Optional per-end half widths."""
    S = sm["sides"][side]
    n, nt = np.array(S["n_foot"]), np.array(S["n_toe"])
    heel, ball, toe = (np.array(S[k]) for k in ("heel", "ball", "toe"))
    f, ft = np.array(S["fwd"]), np.array(S["fwd_toe"])
    hw = sm["half_width"] * hw_scale
    lat = np.cross(n, f)
    lat /= np.linalg.norm(lat)
    latt = np.cross(nt, ft)
    latt /= np.linalg.norm(latt)
    wh = hw if hw_heel is None else hw_heel
    wb = hw if hw_ball is None else hw_ball
    rear = np.array([heel - wh * lat, heel + wh * lat, ball + wb * lat, ball - wb * lat])
    front = np.array([ball - wb * latt, ball + wb * latt, toe + wb * latt, toe - wb * latt])
    return rear, front


def world_points(K, bone, P_rest):
    """Rigidly transform rest points with the bone: x(t) = head(t) + R(t) (p - rest_head)."""
    i = K["names"].index(bone)
    return K["head"][:, i, None, :] + np.einsum("tij,nj->tni", K["rot"][:, i], P_rest - K["rest_head"][i])


def measure_floor(K, sm, fps):
    lows, spds, sides = [], [], []
    for side, (fo, to) in FOOT_NAMES.items():
        rear, front = sole_corners_rest(sm, side)
        P = np.concatenate([world_points(K, fo, rear), world_points(K, to, front)], axis=1)  # (T, 8, 3)
        j = np.argmin(P[:, :, 2], axis=1)
        low = P[np.arange(len(P)), j]
        sp = np.array([speed_h(P[:, k], fps) for k in range(P.shape[1])]).T[np.arange(len(P)), j]
        lows.append(low[:, 2])
        spds.append(sp)
    lows = np.stack(lows, 1)
    spds = np.stack(spds, 1)
    stat = spds < V_FLAT
    z = lows[stat]
    if len(z) < 10:
        return None
    med = float(np.median(z))
    q1, q3 = np.percentile(z, [25, 75])
    # per-stance medians
    stance_meds = []
    for c in range(2):
        m = stat[:, c]
        start = None
        for t in range(len(m) + 1):
            on = t < len(m) and m[t]
            if on and start is None:
                start = t
            if not on and start is not None:
                if t - start >= 12:
                    stance_meds.append(float(np.median(lows[start:t, c])))
                start = None
    return {"floor_z": med, "half_iqr_m": float((q3 - q1) / 2), "stationary_frames": int(stat.sum()),
            "stance_medians_m": stance_meds,
            "stance_median_spread_m": float(np.std(stance_meds)) if len(stance_meds) > 1 else None,
            "frac_stationary_beyond_5mm": float((np.abs(z - med) > 0.005).mean()),
            "p05_p95_m": [float(np.percentile(z, 5) - med), float(np.percentile(z, 95) - med)]}


def fit_floor(K, sm, fps):
    """Condition B ("fitted floor"): stationary lowest-sole points are fitted with
    z = a + d_side + b . (x - x0) where d_side = +-d/2 is a left/right sole-height offset and the slope b is
    fitted only along directions in which the points span more than 1 m (a narrow walkway cannot separate a
    lateral slope from the side offset). Iteratively trimmed (3 x 1.4826 MAD, floor 3 mm). The motion is never
    changed: the floor object is tilted and each side's sole plane is shifted by -+d/2."""
    rows = []
    for si, (side, (fo, to)) in enumerate(FOOT_NAMES.items()):
        rear, front = sole_corners_rest(sm, side)
        P = np.concatenate([world_points(K, fo, rear), world_points(K, to, front)], axis=1)
        j = np.argmin(P[:, :, 2], axis=1)
        low = P[np.arange(len(P)), j]
        sp = np.array([speed_h(P[:, k], fps) for k in range(P.shape[1])]).T[np.arange(len(P)), j]
        for p in low[sp < V_FLAT]:
            rows.append([si, *p])
    R = np.array(rows)
    if len(R) < 10:
        return None
    x0 = R[:, 1:3].mean(axis=0)
    X = R[:, 1:3] - x0
    w, V = np.linalg.eigh(np.cov(X.T))
    ext = np.ptp(X @ V, axis=0)
    dirs = [V[:, k] for k in range(2) if ext[k] > 1.0]
    sgn = np.where(R[:, 0] == 0, 0.5, -0.5)  # L: +d/2, R: -d/2
    has_both = len(set(R[:, 0])) == 2
    cols = [np.ones(len(R))] + ([sgn] if has_both else []) + [X @ d for d in dirs]
    A = np.stack(cols, 1)
    m = np.ones(len(R), bool)
    for _ in range(4):
        cf, *_ = np.linalg.lstsq(A[m], R[m, 3], rcond=None)
        r = R[:, 3] - A @ cf
        mad = 1.4826 * np.median(np.abs(r[m]))
        m = np.abs(r) < max(3 * mad, 0.003)
    a = float(cf[0])
    d = float(cf[1]) if has_both else 0.0
    b = np.zeros(2)
    for k, dv in enumerate(dirs):
        b += cf[(2 if has_both else 1) + k] * dv
    q1, q3 = np.percentile(r, [25, 75])
    return {"a": a, "x0": x0.tolist(), "slope": b.tolist(), "slope_deg": float(np.degrees(np.arctan(np.linalg.norm(b)))),
            "side_offset_m": d, "slope_dirs_fitted": len(dirs), "half_iqr_m": float((q3 - q1) / 2),
            "frac_beyond_5mm": float((np.abs(r) > 0.005).mean()), "n": int(len(R))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    fps = 120.0
    bysubj = {}
    for c in CLIPS:
        bysubj.setdefault(c["id"].split("_")[0], []).append(c)
    for subj, cl in bysubj.items():
        Ks = [load(a.raw, c) for c in cl]
        sm = sole_model(Ks, fps)
        for c, K in zip(cl, Ks):
            fl = measure_floor(K, sm, fps)
            ff = fit_floor(K, sm, fps)
            d = os.path.join(a.out, c["id"])
            os.makedirs(d, exist_ok=True)
            np.savez_compressed(os.path.join(d, "fk.npz"), head=K["head"], tail=K["tail"], rot=K["rot"],
                                rest_head=K["rest_head"], rest_tail=K["rest_tail"], parent=K["parent"],
                                names=np.array(K["names"]))
            info = {"clip": c, "subject": subj, "fps": fps, "frames": int(len(K["head"])), "sole": sm, "floor": fl, "floor_fit": ff,
                    "speed_mps": float(np.linalg.norm(K["head"][-1, 0, :2] - K["head"][0, 0, :2]) / (len(K["head"]) / fps))}
            json.dump(info, open(os.path.join(d, "prep.json"), "w"), indent=1)
            print(f"{c['id']:7s} {c['kind']:6s} H={sm['H']:.3f} floor={fl['floor_z'] * 1000 if fl else float('nan'):+.1f} mm "
                  f"+-{(fl or {}).get('half_iqr_m', float('nan')) * 1000:.1f} beyond5mm={(fl or {}).get('frac_stationary_beyond_5mm', float('nan')):.2f} "
                  f"flatspread L={sm['sides']['L']['flat_spread_deg'][0]:.1f}deg n={sm['sides']['L']['flat_frames']} | "
                  f"fit: slope {ff['slope_deg']:.2f}deg side {ff['side_offset_m'] * 1000:+.1f}mm halfIQR {ff['half_iqr_m'] * 1000:.1f} "
                  f"beyond5 {ff['frac_beyond_5mm']:.2f}")


if __name__ == "__main__":
    main()
