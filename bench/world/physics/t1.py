"""T1: engine trajectories vs closed-form physics (tolerances from R4 §3).

Usage: python t1.py RAW/t1.jsonl
Writes results/t1.json and evidence/t1/*.png. Every number is measured here from the
trajectory JSON the engine wrote; nothing is taken from the engine's own tests.
"""

from __future__ import annotations

import math
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from common import EVIDENCE, RESULTS, angle_between, load_jsonl, quat_conj, quat_mul, quat_to_mat, write_json  # noqa: E402

ENGINE_C = "#257de0"
REF_C = "#f47230"
OUT = EVIDENCE / "t1"
G_EARTH = 9.80665


def body(doc, name):
    return next(b for b in doc["bodies"] if b["name"] == name)


def traj(doc, name):
    t = doc["engine"]["trajectory"]
    fps = t["fps"]
    p = np.asarray(t["bodies"][name]["p"], float)
    q = np.asarray(t["bodies"][name]["q"], float)
    return np.arange(len(p)) / fps, p, q


def gmag(doc):
    return float(np.linalg.norm(doc["gravity"]))


def incline_frame(doc, name="incline"):
    b = body(doc, name)
    R = quat_to_mat(b["pose"]["q"])
    n = R[:, 2]
    down = R[:, 0]
    up = -np.asarray(doc["gravity"], float) / gmag(doc)
    theta = angle_between(n, up)
    return theta, down, n


def fig_base(title):
    fig, ax = plt.subplots(figsize=(6.4, 4.2), dpi=110)
    ax.grid(True, color="#e6e6e6", lw=0.6)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.set_title(title, fontsize=10, loc="left")
    return fig, ax


def stamp(ax, lines, ok, pos=(0.02, 0.03, "bottom")):
    txt = "\n".join(l for l in lines if l) + f"\nGATE: {'PASS' if ok else 'FAIL'}"
    ax.text(
        pos[0],
        pos[1],
        txt,
        transform=ax.transAxes,
        fontsize=8,
        family="monospace",
        va=pos[2],
        bbox=dict(boxstyle="round", fc="white", ec="#2e7d32" if ok else "#c62828", lw=1.2),
    )


def save(fig, name):
    OUT.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    path = OUT / f"{name}.png"
    fig.savefig(path)
    plt.close(fig)
    return str(path.relative_to(EVIDENCE.parent))


def strobe_axes(ax, xs, ys, every, label="engine (strobe)"):
    ax.plot(xs[::every], ys[::every], "o", ms=4, mfc="none", mec=ENGINE_C, mew=1.0, label=label)


# ------------------------------------------------------------------ experiments

def free_fall(doc):
    t, p, _ = traj(doc, "ball")
    g = gmag(doc)
    h = doc["profile"]["h"]
    z0 = p[0, 2]
    fell = z0 - p[-1, 2]
    T = t[-1]
    analytic = 0.5 * g * T * T
    err = fell - analytic
    bias = g * T * h / 2
    lateral = float(np.linalg.norm(p[-1, :2] - p[0, :2]))
    ok_bias = abs(err - bias) < 1e-9
    ok_abs = abs(err) <= 2.1e-2
    ok = ok_bias and ok_abs and lateral < 1e-9
    fig, ax = fig_base(f"{doc['id']}: free fall, g = {g:.5g} m/s², h = 1/{1 / h:.0f} s")
    tt = np.linspace(0, T, 200)
    ax.plot(tt, z0 - 0.5 * g * tt * tt, color=REF_C, lw=2, ls="--", label="analytic z0 − g t²/2")
    strobe_axes(ax, t, p[:, 2], 12)
    ax.set_xlabel("t (s)")
    ax.set_ylabel("z (m)")
    ax.legend(fontsize=8, loc="upper right")
    stamp(ax, [f"err(1 s) = {err:.6e} m (gate |err| ≤ 2.1e-2)", f"err − g t h/2 = {err - bias:.3e} m (gate < 1e-9)"], ok)
    return {
        "measured_err_m": err,
        "expected_bias_m": bias,
        "err_minus_bias_m": err - bias,
        "lateral_drift_m": lateral,
        "gate": "|err - g t h/2| < 1e-9 m and |err| <= 2.1e-2 m",
        "pass": ok,
        "evidence": save(fig, doc["id"]),
    }


def projectile(doc):
    t, p, _ = traj(doc, "ball")
    g = gmag(doc)
    iv = doc["initial"][0]["linvel"]
    v0 = math.hypot(iv[0], iv[2])
    a = math.atan2(iv[2], iv[0])
    z0 = p[0, 2]
    x0 = p[0, 0]
    R_an = v0 * v0 * math.sin(2 * a) / g
    H_an = (v0 * math.sin(a)) ** 2 / (2 * g)
    T_an = 2 * v0 * math.sin(a) / g
    zr = p[:, 2] - z0
    j = int(np.argmax(zr))
    # apex: parabola through 3 samples
    y1, y2, y3 = zr[j - 1], zr[j], zr[j + 1]
    den = y1 - 2 * y2 + y3
    off = 0.5 * (y1 - y3) / den
    H_m = y2 - 0.25 * (y1 - y3) * off
    k = next(i for i in range(j, len(zr) - 1) if zr[i] >= 0 > zr[i + 1])
    f = zr[k] / (zr[k] - zr[k + 1])
    T_m = t[k] + f * (t[k + 1] - t[k])
    R_m = p[k, 0] + f * (p[k + 1, 0] - p[k, 0]) - x0
    errs = {"range": R_m / R_an - 1, "apex": H_m / H_an - 1, "time_of_flight": T_m / T_an - 1}
    ok = all(abs(e) <= 0.005 for e in errs.values())
    fig, ax = fig_base(f"{doc['id']}: v0 = {v0:g} m/s at {math.degrees(a):.0f}°, g = {g:.5g}")
    xx = np.linspace(0, R_an, 200)
    ax.plot(xx, xx * math.tan(a) - g * xx * xx / (2 * (v0 * math.cos(a)) ** 2), color=REF_C, lw=2, ls="--", label="analytic parabola")
    strobe_axes(ax, p[:, 0] - x0, zr, 12)
    ax.axhline(0, color="#999", lw=0.6)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("z − z0 (m)")
    ax.legend(fontsize=8, loc="upper right")
    stamp(ax, [f"range err {errs['range']:+.3e}", f"apex  err {errs['apex']:+.3e}", f"tof   err {errs['time_of_flight']:+.3e}", "gate each ≤ 0.5 %"], ok)
    return {
        "analytic": {"range_m": R_an, "apex_m": H_an, "tof_s": T_an},
        "measured": {"range_m": R_m, "apex_m": H_m, "tof_s": T_m},
        "rel_err": errs,
        "gate": "each <= 0.5 %",
        "pass": ok,
        "evidence": save(fig, doc["id"]),
    }


def fit_accel(t, s, t_start):
    m = t >= t_start
    A = np.c_[np.ones(m.sum()), t[m], 0.5 * t[m] ** 2]
    coef, *_ = np.linalg.lstsq(A, s[m], rcond=None)
    return float(coef[2]), coef


def incline(doc):
    theta, down, n = incline_frame(doc)
    g = gmag(doc)
    blk = body(doc, "block")
    mu = math.sqrt(blk["friction"] * body(doc, "incline")["friction"])
    t, p, _ = traj(doc, "block")
    s = (p - p[0]) @ down
    slides_an = mu < math.tan(theta)
    a_an = g * (math.sin(theta) - mu * math.cos(theta)) if slides_an else 0.0
    a_m, coef = fit_accel(t, s, 0.25)
    disp = float(s[-1])
    res = {
        "theta_deg": math.degrees(theta),
        "mu_pair": mu,
        "mu_over_tan": mu / math.tan(theta),
        "a_analytic": a_an,
        "a_measured": a_m,
        "disp_end_m": disp,
        "duration_s": float(t[-1]),
    }
    if doc["id"].startswith("incline_threshold"):
        slides_m = disp > 1e-3
        ok = slides_m == slides_an
        res["verdict_expected"] = "slides" if slides_an else "sticks"
        res["verdict_measured"] = "slides" if slides_m else "sticks"
        if not slides_an:
            res["creep_m"] = disp
            ok = ok and abs(disp) < 1e-3
        res["gate"] = "correct slide/stick verdict; creep < 1 mm over 2 s when sticking"
        lines = [f"μ/tanθ = {mu / math.tan(theta):.3f}", f"expected {res['verdict_expected']}, measured {res['verdict_measured']}", f"disp(2 s) = {disp:.4e} m"]
    else:
        ok = abs(a_m - a_an) <= 0.01
        res["abs_err"] = a_m - a_an
        res["gate"] = "|a - a_analytic| <= 0.01 m/s^2"
        lines = [f"a meas {a_m:.5f}  analytic {a_an:.5f} m/s²", f"err {a_m - a_an:+.2e} (gate ≤ 0.01)"]
    res["pass"] = bool(ok)
    fig, ax = fig_base(f"{doc['id']}: θ = {math.degrees(theta):.1f}°, μ = {mu:.4f}, g = {g:.5g}")
    tt = np.linspace(0, t[-1], 200)
    ax.plot(tt, 0.5 * a_an * tt * tt, color=REF_C, lw=2, ls="--", label="analytic ½ g(sinθ − μ cosθ) t²")
    strobe_axes(ax, t, s, 12)
    ax.set_xlabel("t (s)")
    ax.set_ylabel("distance down the slope (m)")
    ax.legend(fontsize=8, loc="upper left")
    stamp(ax, lines, ok)
    res["evidence"] = save(fig, doc["id"])
    return res


def rolling(doc):
    theta, down, n = incline_frame(doc)
    g = gmag(doc)
    t, p, q = traj(doc, "ball")
    s = (p - p[0]) @ down
    a_an = 5.0 / 7.0 * g * math.sin(theta)
    a_m, _ = fit_accel(t, s, 0.1)
    rel = a_m / a_an - 1
    # no-slip check: contact-point speed from FD
    r = body(doc, "ball")["shape"]["r"]
    i = len(t) // 2
    dtt = t[1] - t[0]
    v = (p[i + 1] - p[i - 1]) / (2 * dtt)
    dq = quat_mul(q[i + 1], quat_conj(q[i - 1]))
    ang = 2 * math.atan2(np.linalg.norm(dq[1:]), dq[0])
    w = (dq[1:] / max(np.linalg.norm(dq[1:]), 1e-300)) * ang / (2 * dtt)
    slip = float(np.linalg.norm(v + np.cross(w, -n * r)))
    ok = abs(rel) <= 0.01
    fig, ax = fig_base(f"{doc['id']}: sphere rolling, θ = {math.degrees(theta):.1f}°, g = {g:.5g}")
    tt = np.linspace(0, t[-1], 200)
    ax.plot(tt, 0.5 * a_an * tt * tt, color=REF_C, lw=2, ls="--", label="analytic ½ (5/7) g sinθ t²")
    strobe_axes(ax, t, s, 12)
    ax.set_xlabel("t (s)")
    ax.set_ylabel("distance down the slope (m)")
    ax.legend(fontsize=8, loc="upper left")
    stamp(ax, [f"a meas {a_m:.5f}  analytic {a_an:.5f}", f"rel err {rel:+.3e} (gate ≤ 1 %)", f"contact slip speed {slip:.1e} m/s"], ok)
    return {"theta_deg": math.degrees(theta), "a_analytic": a_an, "a_measured": a_m, "rel_err": rel, "contact_slip_m_s": slip, "gate": "<= 1 %", "pass": bool(ok), "evidence": save(fig, doc["id"])}


def restitution(doc):
    t, p, _ = traj(doc, "ball")
    ball = body(doc, "ball")
    fl = body(doc, "floor")
    e = 0.5 * (ball["restitution"] + fl["restitution"])
    r = ball["shape"]["r"]
    floor_top = fl["pose"]["p"][2] + fl["shape"]["half"][2]
    hgt = p[:, 2] - r - floor_top
    h0 = hgt[0]
    apex = []
    for i in range(1, len(hgt) - 1):
        if hgt[i] > hgt[i - 1] and hgt[i] >= hgt[i + 1] and hgt[i] > 1e-3:
            y1, y2, y3 = hgt[i - 1], hgt[i], hgt[i + 1]
            den = y1 - 2 * y2 + y3
            off = 0.5 * (y1 - y3) / den if den != 0 else 0.0
            apex.append((t[i], y2 - 0.25 * (y1 - y3) * off))
    hs = [h0] + [a[1] for a in apex]
    ratios = [hs[k + 1] / hs[k] for k in range(min(2, len(hs) - 1))]
    errs = [rt - e * e for rt in ratios]
    ok = len(ratios) == 2 and all(abs(x) <= 0.02 for x in errs)
    fig, ax = fig_base(f"{doc['id']}: ball r = {r} m dropped {h0:.2f} m, pair e = {e:g}")
    ax.plot(t, hgt, color=ENGINE_C, lw=1.6, label="engine: bottom height")
    for k, hh in enumerate([h0 * (e * e) ** n for n in range(1, 4)]):
        ax.axhline(hh, color=REF_C, ls="--", lw=1.4, label="analytic apex h0·e^(2n)" if k == 0 else None)
    for ta, ha in apex[:3]:
        ax.plot([ta], [ha], "o", ms=7, mfc="none", mec="#111", mew=1.2)
    ax.set_xlabel("t (s)")
    ax.set_ylabel("height of ball bottom (m)")
    ax.legend(fontsize=8, loc="upper right")
    stamp(ax, [f"h1/h0 = {ratios[0]:.4f}  (e² = {e * e:.4f}, err {errs[0]:+.4f})" if ratios else "no bounce", f"h2/h1 = {ratios[1]:.4f}  (err {errs[1]:+.4f})" if len(ratios) > 1 else "", "gate ±0.02 on e²"], ok, pos=(0.40, 0.80, "top"))
    return {"e_pair": e, "e2": e * e, "ratios": ratios, "errors": errs, "gate": "|h(n+1)/h(n) - e^2| <= 0.02 for the first two bounces", "pass": bool(ok), "evidence": save(fig, doc["id"])}


def tipping(doc):
    t, pp, qp = traj(doc, "plate")
    _, pb, qb = traj(doc, "block")
    half = body(doc, "block")["shape"]["half"]
    tc = math.degrees(math.atan2(half[0], half[2]))
    up = np.array([0.0, 0.0, 1.0])
    phi = np.array([math.degrees(angle_between(quat_to_mat(q)[:, 2], up)) for q in qp])
    rel = np.array([math.degrees(angle_between(quat_to_mat(a)[:, 2], quat_to_mat(b)[:, 2])) for a, b in zip(qp, qb)])
    # slide relative to the plate before tipping
    res = {"analytic_deg": tc}
    for thr in (0.5, 2.0):
        idx = np.argmax(rel > thr)
        res[f"tip_plane_angle_deg_at_rel_tilt_{thr}deg"] = float(phi[idx]) if rel[idx] > thr else None
    meas = res["tip_plane_angle_deg_at_rel_tilt_0.5deg"]
    ok = meas is not None and abs(meas - tc) <= 1.0
    res.update({"measured_deg": meas, "err_deg": None if meas is None else meas - tc, "gate": "|tip angle - atan(w/h)| <= 1 deg", "pass": bool(ok)})
    fig, ax = fig_base(f"{doc['id']}: box w/h = {half[0] / half[2]:.2f} on a plane tilting 1°/s, μ = 1.5")
    ax.plot(phi, rel, color=ENGINE_C, lw=1.6, label="engine: block tilt relative to plane")
    ax.axvline(tc, color=REF_C, ls="--", lw=2, label=f"analytic atan(w/h) = {tc:.3f}°")
    ax.set_xlim(max(0, tc - 8), tc + 6)
    ax.set_ylim(-1, 20)
    ax.set_xlabel("plane angle (deg)")
    ax.set_ylabel("block tilt relative to plane (deg)")
    ax.legend(fontsize=8, loc="upper left")
    stamp(ax, [f"tips at {meas:.3f}° (rel. tilt > 0.5°)" if meas else "never tipped", f"error {meas - tc:+.3f}° (gate ±1°)" if meas else ""], ok)
    res["evidence"] = save(fig, doc["id"])
    return res


def edge_balance(doc):
    t, p, q = traj(doc, "block")
    half = body(doc, "block")["shape"]["half"]
    tc = math.degrees(math.atan2(half[0], half[2]))
    up = np.array([0, 0, 1.0])
    tilt = np.array([math.degrees(angle_between(quat_to_mat(x)[:, 2], up)) for x in q])
    a0 = tilt[0]
    expected = "tips back" if a0 < tc else "tips over"
    final = tilt[-1]
    measured = "tips back" if final < 10 else ("tips over" if final > 80 else "undecided")
    ok = expected == measured
    fig, ax = fig_base(f"{doc['id']}: released at {a0:.2f}° (θc = {tc:.2f}°)")
    ax.plot(t, tilt, color=ENGINE_C, lw=1.8, label="engine: block tilt from vertical")
    ax.axhline(tc, color=REF_C, ls="--", lw=2, label="critical angle atan(w/h)")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("tilt (deg)")
    ax.legend(fontsize=8, loc="center right")
    stamp(ax, [f"expected: {expected}", f"engine:   {measured} (final tilt {final:.1f}°)"], ok)
    return {"release_deg": a0, "critical_deg": tc, "expected": expected, "measured": measured, "final_tilt_deg": final, "gate": "correct outcome", "pass": bool(ok), "evidence": save(fig, doc["id"])}


def stack10(doc):
    names = [b["name"] for b in doc["bodies"] if b["kind"] == "dynamic"]
    T = None
    drift = 0.0
    fig, ax = fig_base(f"{doc['id']}: ten 1 m cubes, μ 0.5, {doc['duration']:.0f} s")
    series = []
    for n in names:
        t, p, _ = traj(doc, n)
        T = t
        d = np.linalg.norm(p[:, :2] - p[0, :2], axis=1)
        drift = max(drift, float(d[-1]))
        series.append(d)
    top = names[-1]
    _, pt, _ = traj(doc, top)
    sag = float(pt[0, 2] - pt[-1, 2])
    sag_series = pt[0, 2] - pt[:, 2]
    maxdrift = np.max(np.array(series), axis=0)
    ax.plot(T, maxdrift * 1e3, color=ENGINE_C, lw=1.8, label="max horizontal drift (mm)")
    ax.plot(T, sag_series * 1e3, color="#3aa76d", lw=1.8, label="top cube sag (mm)")
    ax.axhline(5, color=REF_C, ls="--", lw=1.5, label="drift gate 5 mm")
    ax.axhline(7, color="#8e44ad", ls=":", lw=1.5, label="sag gate 7 mm")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("mm")
    ax.legend(fontsize=8, loc="center right")
    ok = drift <= 5e-3 and sag <= 7e-3
    stamp(ax, [f"drift(10 s) = {drift * 1e3:.3f} mm (≤ 5)", f"sag(10 s)   = {sag * 1e3:.3f} mm (≤ 7)"], ok)
    return {"drift_m": drift, "sag_m": sag, "gate": "drift <= 5 mm and sag <= 7 mm at 10 s", "pass": bool(ok), "evidence": save(fig, doc["id"])}


def omega_fd(q, dt):
    w = np.zeros((len(q), 3))
    for i in range(1, len(q) - 1):
        dq = quat_mul(q[i + 1], quat_conj(q[i - 1]))
        if dq[0] < 0:
            dq = -dq
        s = np.linalg.norm(dq[1:])
        ang = 2 * math.atan2(s, dq[0])
        w[i] = (dq[1:] / s) * ang / (2 * dt) if s > 0 else 0
    return w[1:-1]


def energy(doc):
    t, p, q = traj(doc, "brick")
    b = body(doc, "brick")
    I = np.asarray(b["inertia_local"], float)
    dt = t[1] - t[0]
    w = omega_fd(q, dt)
    E, L = [], []
    for i, wi in enumerate(w):
        R = quat_to_mat(q[i + 1])
        Iw = R @ I @ R.T
        E.append(0.5 * wi @ Iw @ wi)
        L.append(Iw @ wi)
    E = np.array(E)
    L = np.array(L)
    w0 = np.asarray(doc["initial"][0]["angvel"], float)
    R0 = quat_to_mat(q[0])
    E0 = 0.5 * w0 @ (R0 @ I @ R0.T) @ w0
    L0 = (R0 @ I @ R0.T) @ w0
    dE = float(np.max(np.abs(E - E0)) / E0)
    dL = float(np.max(np.linalg.norm(L - L0, axis=1)) / np.linalg.norm(L0))
    dLmag = float(np.max(np.abs(np.linalg.norm(L, axis=1) - np.linalg.norm(L0))) / np.linalg.norm(L0))
    # flips about the intermediate axis: sign changes of body-y in world
    ok = dE <= 0.01 and dLmag <= 0.01
    fig, (ax, axb) = plt.subplots(2, 1, figsize=(6.4, 5.2), dpi=110, sharex=True, gridspec_kw={"height_ratios": [3, 1.3]})
    for a_ in (ax, axb):
        a_.grid(True, color="#e6e6e6", lw=0.6)
        a_.set_axisbelow(True)
        for s_ in ("top", "right"):
            a_.spines[s_].set_visible(False)
    ax.set_title(f"{doc['id']}: torque-free brick, spin about intermediate axis", fontsize=10, loc="left")
    tt = t[1:-1]
    ax.plot(tt, (E / E0 - 1) * 100, color=ENGINE_C, lw=1.5, label="E/E0 − 1 (%)")
    ax.plot(tt, (np.linalg.norm(L, axis=1) / np.linalg.norm(L0) - 1) * 100, color="#3aa76d", lw=1.5, label="|L|/|L0| − 1 (%)")
    ax.plot(tt, np.linalg.norm(L - L0, axis=1) / np.linalg.norm(L0) * 100, color="#8e44ad", lw=1.2, ls=":", label="|L − L0|/|L0| (%)")
    ax.axhline(1, color=REF_C, ls="--", lw=1.4, label="gate ±1 %")
    ax.axhline(-1, color=REF_C, ls="--", lw=1.4)
    ax.set_ylabel("drift (%)")
    ax.legend(fontsize=7, loc="upper right")
    lhat = L0 / np.linalg.norm(L0)
    axb.plot(t, [quat_to_mat(x)[:, 1] @ lhat for x in q], color="#555", lw=1.0)
    axb.set_ylabel("body-y · L̂", fontsize=8)
    axb.set_xlabel("t (s)  (lower panel: the intermediate-axis flips)")
    stamp(ax, [f"max |ΔE|/E0   = {dE:.2e}", f"max |Δ|L||/|L0| = {dLmag:.2e}", f"max |ΔL|/|L0| (vector) = {dL:.2e}", "gate ≤ 1 % (E, |L|)"], ok)
    return {"max_rel_energy_drift": dE, "max_rel_L_magnitude_drift": dLmag, "max_rel_L_vector_drift": dL, "gate": "<= 1 % (R4 #13)", "pass": bool(ok), "evidence": save(fig, doc["id"])}


def collision(doc):
    ta, pa, _ = traj(doc, "a")
    tb, pb, _ = traj(doc, "b")
    ma, mb = body(doc, "a")["mass"], body(doc, "b")["mass"]
    e = 0.5 * (body(doc, "a")["restitution"] + body(doc, "b")["restitution"])

    def vel(t, p, lo, hi):
        m = (t >= lo) & (t <= hi)
        A = np.c_[np.ones(m.sum()), t[m]]
        return np.linalg.lstsq(A, p[m, 0], rcond=None)[0][1]

    va0, vb0 = vel(ta, pa, 0.0, 0.15), vel(tb, pb, 0.0, 0.15)
    va1, vb1 = vel(ta, pa, 0.7, 1.0), vel(tb, pb, 0.7, 1.0)
    P0 = ma * va0 + mb * vb0
    P1 = ma * va1 + mb * vb1
    dP = abs(P1 - P0) / abs(P0)
    va_an = ((ma - e * mb) * va0 + (1 + e) * mb * vb0) / (ma + mb)
    vb_an = ((mb - e * ma) * vb0 + (1 + e) * ma * va0) / (ma + mb)
    ea = abs(va1 - va_an) / abs(va_an)
    eb = abs(vb1 - vb_an) / abs(vb_an)
    ok = dP <= 1e-9 and ea <= 0.02 and eb <= 0.02
    fig, ax = fig_base(f"{doc['id']}: head-on, m = {ma:g} / {mb:g} kg, pair e = {e:g}")
    strobe_axes(ax, ta, pa[:, 0], 8, "engine sphere a (strobe)")
    ax.plot(tb[::8], pb[::8, 0], "s", ms=4, mfc="none", mec="#3aa76d", label="engine sphere b (strobe)")
    tc = (pb[0, 0] - pa[0, 0] - 0.2) / (va0 - vb0)
    tt1 = np.linspace(tc, 1.0, 50)
    ax.plot(tt1, pa[0, 0] + va0 * tc + va_an * (tt1 - tc), color=REF_C, ls="--", lw=2, label="analytic post-impact")
    ax.plot(tt1, pb[0, 0] + vb0 * tc + vb_an * (tt1 - tc), color=REF_C, ls="--", lw=2)
    ax.set_xlabel("t (s)")
    ax.set_ylabel("x (m)")
    ax.legend(fontsize=8, loc="upper left")
    stamp(ax, [f"|Δp|/|p| = {dP:.2e} (≤ 1e-9)", f"v_a' {va1:+.5f} vs {va_an:+.5f} ({ea:.2%})", f"v_b' {vb1:+.5f} vs {vb_an:+.5f} ({eb:.2%})", "velocity gate ≤ 2 %"], ok, pos=(0.60, 0.66, "top"))
    return {"e_pair": e, "momentum_rel_err": dP, "v_after": [va1, vb1], "v_after_analytic": [va_an, vb_an], "v_rel_err": [ea, eb], "gate": "|dp|/|p| <= 1e-9 and velocities <= 2 %", "pass": bool(ok), "evidence": save(fig, doc["id"])}


def main(path):
    docs = load_jsonl(path)
    rows = {}
    for d in docs:
        fam = d["family"]
        fn = {
            "free_fall": free_fall,
            "projectile": projectile,
            "incline": incline,
            "rolling": rolling,
            "restitution": restitution,
            "tipping": tipping,
            "edge_balance": edge_balance,
            "stack10": stack10,
            "energy": energy,
            "collision": collision,
        }[fam]
        r = fn(d)
        r["provenance"] = d["engine"]["provenance"]
        r["profile"] = d["engine"]["label"]
        r["wall_ms"] = d["engine"]["wall_ms"]
        rows[d["id"]] = r
        print(f"{d['id']:32s} {'PASS' if r['pass'] else 'FAIL'}")
    rows["pendulum_period"] = {
        "pass": None,
        "status": "not exposed",
        "why": "the World contract (types.rs) has no joints; only the raw engine escape hatch Engine::physics_mut can build one, which is not the engine API under test",
    }
    # Lunar scaling
    ratio_exp = 1.62 / G_EARTH
    sc = {}
    for a, b, key in [
        ("rolling_sphere_moon", "rolling_sphere_earth", "a_measured"),
        ("incline_slide_moon_k0.5", "incline_slide_k0.5", "a_measured"),
    ]:
        r = rows[a][key] / rows[b][key]
        sc[a] = {"ratio": r, "expected": ratio_exp, "rel_err": r / ratio_exp - 1}
    moon_ids = ["free_fall_moon", "projectile_moon_45", "rolling_sphere_moon", "incline_slide_moon_k0.5"]
    ok = all(abs(v["rel_err"]) <= 0.01 for v in sc.values()) and all(rows[m]["pass"] for m in moon_ids)
    fig, ax = fig_base("lunar_scaling: accelerations and times under g = 1.62 vs 9.80665")
    labels = list(sc)
    ax.bar(range(len(labels)), [sc[k]["ratio"] for k in labels], color=ENGINE_C, width=0.5, label="engine a_moon / a_earth")
    ax.axhline(ratio_exp, color=REF_C, ls="--", lw=2, label=f"expected 1.62/9.80665 = {ratio_exp:.5f}")
    ax.set_xticks(range(len(labels)))
    ax.set_xticklabels(labels, fontsize=8)
    ax.set_ylim(0, 0.25)
    ax.legend(fontsize=8, loc="upper right")
    stamp(ax, [f"{k}: {v['rel_err']:+.2e}" for k, v in sc.items()] + ["moon cases pass own gates: " + str(all(rows[m]["pass"] for m in moon_ids))], ok)
    rows["lunar_scaling"] = {"ratios": sc, "moon_cases": moon_ids, "gate": "ratios within 1 % and Moon cases pass their own gates", "pass": bool(ok), "evidence": save(fig, "lunar_scaling")}
    print(f"{'lunar_scaling':32s} {'PASS' if ok else 'FAIL'}")
    gated = [r for r in rows.values() if r["pass"] is not None]
    summary = {"experiments": len(gated), "passed": sum(1 for r in gated if r["pass"]), "not_exposed": [k for k, r in rows.items() if r["pass"] is None]}
    write_json(RESULTS / "t1.json", {"summary": summary, "rows": rows})
    print(summary)


if __name__ == "__main__":
    main(sys.argv[1])
