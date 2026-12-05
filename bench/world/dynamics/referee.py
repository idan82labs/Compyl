"""T12 referee: the engine's articulated inverse dynamics against MuJoCo.

Independent of the engine's code: it reads only files the engine exports (an MJCF model,
`.npz` arrays and a JSON manifest) and calls MuJoCo (`mj_inverse`, `mj_forward`,
`mj_applyFT`, `mj_step`).

Modes
-----
random --dir D [--fwd 100]
    D/model.xml and D/states.npz (qpos, qvel, qacc, qfrc). No contacts. For every state:
    MuJoCo's qfrc_inverse vs the engine's qfrc (relative error ||d|| / ||qfrc_mj||); for the
    first --fwd states the round trip mj_forward(qfrc_applied = engine qfrc) -> qacc vs the
    engine's qacc. Constraints are disabled (the states are contact-free by construction).

clip --dir D --stem S [--window 0.5]
    D/S.xml (model), D/S.npz + D/S.json (labels). Per row: forward kinematics of the contact
    sites vs the labelled contact positions; qfrc_inverse - J^T f (contact forces applied at
    the labelled points via mj_applyFT) vs the labelled qfrc; mj_forward with the labelled
    generalised force and contact forces -> qacc vs labelled qacc. Then open-loop forward
    simulation over windows of --window seconds (RK4 at the label rate, forces evaluated at
    the stage times by linear interpolation between rows): drift of the base position and of
    the joint rotations at 0.1 s, 0.25 s and the window length. The applied forces do not
    react to the drift (no feedback), so errors grow at the rate of the body's unstable
    modes; this measures label consistency, not controllability.

Prints a JSON summary and writes it to --out (default D/<mode>[_S].result.json).
Exit code 0 always when the comparison ran; the gate is applied by the caller.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

try:
    import mujoco
except ImportError as e:  # pragma: no cover
    print(json.dumps({"status": "skipped", "reason": f"mujoco not importable: {e}"}))
    sys.exit(3)


def stats(x):
    x = np.asarray(x, dtype=float)
    if x.size == 0:
        return {"n": 0}
    return {
        "n": int(x.size),
        "max": float(np.max(x)),
        "median": float(np.median(x)),
        "p99": float(np.percentile(x, 99)),
        "mean": float(np.mean(x)),
    }


def rel(a, b, floor=1e-12):
    return float(np.linalg.norm(a - b) / max(np.linalg.norm(b), floor))


def disable_constraints(m):
    m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONSTRAINT)


def mode_random(args):
    d_ = Path(args.dir)
    m = mujoco.MjModel.from_xml_path(str(d_ / "model.xml"))
    disable_constraints(m)
    d = mujoco.MjData(m)
    z = np.load(d_ / "states.npz")
    qpos, qvel, qacc, ours = z["qpos"], z["qvel"], z["qacc"], z["qfrc"]
    assert qpos.shape[1] == m.nq and qvel.shape[1] == m.nv, (qpos.shape, m.nq, m.nv)
    inv_err, inv_comp = [], []
    for i in range(qpos.shape[0]):
        d.qpos[:] = qpos[i]
        d.qvel[:] = qvel[i]
        d.qacc[:] = qacc[i]
        mujoco.mj_inverse(m, d)
        mj = d.qfrc_inverse.copy()
        inv_err.append(rel(ours[i], mj))
        inv_comp.append(float(np.max(np.abs(ours[i] - mj)) / max(np.max(np.abs(mj)), 1e-12)))
    fwd_err = []
    for i in range(min(args.fwd, qpos.shape[0])):
        mujoco.mj_resetData(m, d)
        d.qpos[:] = qpos[i]
        d.qvel[:] = qvel[i]
        d.qfrc_applied[:] = ours[i]
        mujoco.mj_forward(m, d)
        fwd_err.append(rel(d.qacc, qacc[i]))
    return {
        "mode": "random",
        "model": {"nq": int(m.nq), "nv": int(m.nv), "nbody": int(m.nbody), "mass": float(np.sum(m.body_mass))},
        "inverse_rel_err": stats(inv_err),
        "inverse_max_component_rel_err": stats(inv_comp),
        "forward_roundtrip_rel_err": stats(fwd_err),
    }


def contact_sites(m, names):
    ids = []
    for i in range(len(names)):
        sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"contact_{i}")
        ids.append(sid)
    return ids


def ext_qfrc(m, d, sites, pos, force, active):
    """J^T f for point forces on the sites' bodies (MuJoCo's own Jacobians)."""
    q = np.zeros(m.nv)
    for c, sid in enumerate(sites):
        if sid < 0 or not active[c]:
            continue
        mujoco.mj_applyFT(m, d, force[c], np.zeros(3), pos[c], int(m.site_bodyid[sid]), q)
    return q


def quat_angle(a, b):
    dot = abs(float(np.dot(a / np.linalg.norm(a), b / np.linalg.norm(b))))
    return 2.0 * math.acos(min(1.0, dot))


def mode_clip(args):
    d_ = Path(args.dir)
    m = mujoco.MjModel.from_xml_path(str(d_ / f"{args.stem}.xml"))
    disable_constraints(m)
    d = mujoco.MjData(m)
    z = np.load(d_ / f"{args.stem}.npz")
    man = json.loads((d_ / f"{args.stem}.json").read_text())
    qpos, qvel, qacc, qfrc = z["qpos"], z["qvel"], z["qacc"], z["qfrc"]
    cpos, cforce, cact = z["contact_pos"], z["contact_force"], z["contact_active"]
    sites = contact_sites(m, man["contact_names"])
    n = qpos.shape[0]
    fk_err, inv_err, inv_abs, fwd_err = [], [], [], []
    exts = np.zeros((n, m.nv))
    for i in range(n):
        d.qpos[:] = qpos[i]
        d.qvel[:] = qvel[i]
        d.qacc[:] = qacc[i]
        mujoco.mj_inverse(m, d)
        mj = d.qfrc_inverse.copy()
        for c, sid in enumerate(sites):
            if sid >= 0:
                fk_err.append(float(np.linalg.norm(d.site_xpos[sid] - cpos[i, c])))
        ext = ext_qfrc(m, d, sites, cpos[i], cforce[i], cact[i])
        exts[i] = ext
        expected = mj - ext
        inv_err.append(float(np.linalg.norm(qfrc[i] - expected) / max(np.linalg.norm(mj), 1e-12)))
        inv_abs.append(float(np.max(np.abs(qfrc[i] - expected))))
        mujoco.mj_resetData(m, d)
        d.qpos[:] = qpos[i]
        d.qvel[:] = qvel[i]
        d.qfrc_applied[:] = qfrc[i] + ext
        mujoco.mj_forward(m, d)
        fwd_err.append(rel(d.qacc, qacc[i], floor=1e-9))

    # Open-loop windows: classical RK4 on (qpos, qvel) with the generalised force evaluated
    # at each stage time (linear interpolation between rows) and positions advanced with
    # mj_integratePos. Errors are measured at several horizons inside each window.
    rate = float(man["rate"])
    forces = qfrc + exts
    ball_adr = list(range(7, m.nq, 4))
    win = max(1, int(round(args.window * rate)))
    horizons = sorted({max(1, int(round(h * rate))) for h in (0.1, 0.25, args.window)})

    def accel(q, v, t):
        r = min(int(math.floor(t)), n - 2)
        a = t - r
        d.qpos[:] = q
        d.qvel[:] = v
        d.qfrc_applied[:] = (1.0 - a) * forces[r] + a * forces[r + 1]
        mujoco.mj_forward(m, d)
        return d.qacc.copy()

    def advance(q, v, h):
        out = q.copy()
        mujoco.mj_integratePos(m, out, v, h)
        return out

    def rk4(q, v, t):
        hs = 1.0 / rate
        a1 = accel(q, v, t)
        v2 = v + 0.5 * hs * a1
        a2 = accel(advance(q, v, 0.5 * hs), v2, t + 0.5)
        v3 = v + 0.5 * hs * a2
        a3 = accel(advance(q, v2, 0.5 * hs), v3, t + 0.5)
        v4 = v + hs * a3
        a4 = accel(advance(q, v3, hs), v4, t + 1.0)
        qn = advance(q, (v + 2 * v2 + 2 * v3 + v4) / 6.0, hs)
        vn = v + hs * (a1 + 2 * a2 + 2 * a3 + a4) / 6.0
        return qn, vn

    windows = []
    s0 = 0
    while s0 + win < n:
        q, v = qpos[s0].copy(), qvel[s0].copy()
        rec = {"start_row": s0}
        for r in range(win):
            q, v = rk4(q, v, float(s0 + r))
            if (r + 1) in horizons:
                e = s0 + r + 1
                joints = [quat_angle(q[a:a + 4], qpos[e, a:a + 4]) for a in ball_adr]
                key = f"{(r + 1) / rate:.2f}s"
                rec[key] = {
                    "root_pos_err_m": float(np.linalg.norm(q[0:3] - qpos[e, 0:3])),
                    "root_rot_err_deg": math.degrees(quat_angle(q[3:7], qpos[e, 3:7])),
                    "joint_rms_err_deg": math.degrees(float(np.sqrt(np.mean(np.square(joints))))) if joints else 0.0,
                    "joint_max_err_deg": math.degrees(float(np.max(joints))) if joints else 0.0,
                }
        windows.append(rec)
        s0 += win
    by_h = {}
    for h in horizons:
        key = f"{h / rate:.2f}s"
        rows = [w[key] for w in windows if key in w]
        by_h[key] = {
            "root_pos_err_m": stats([x["root_pos_err_m"] for x in rows]),
            "joint_rms_err_deg": stats([x["joint_rms_err_deg"] for x in rows]),
            "joint_max_err_deg": stats([x["joint_max_err_deg"] for x in rows]),
        }
    return {
        "mode": "clip",
        "stem": args.stem,
        "rows": n,
        "rate": rate,
        "fk_site_err_m": stats(fk_err),
        "inverse_with_contacts_rel_err": stats(inv_err),
        "inverse_with_contacts_abs_err": stats(inv_abs),
        "forward_qacc_rel_err": stats(fwd_err),
        "window_s": args.window,
        "windows": windows,
        "open_loop_by_horizon": by_h,
    }


def clean(x):
    """JSON-safe copy: non-finite floats become null (strict JSON readers reject NaN)."""
    if isinstance(x, dict):
        return {k: clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [clean(v) for v in x]
    if isinstance(x, float) and not math.isfinite(x):
        return None
    return x


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["random", "clip"])
    ap.add_argument("--dir", required=True)
    ap.add_argument("--stem", default="clip")
    ap.add_argument("--fwd", type=int, default=100)
    ap.add_argument("--window", type=float, default=0.5)
    ap.add_argument("--out")
    args = ap.parse_args()
    res = mode_random(args) if args.mode == "random" else mode_clip(args)
    res["mujoco"] = mujoco.__version__
    res["status"] = "ran"
    out = Path(args.out) if args.out else Path(args.dir) / (
        f"{args.mode}.result.json" if args.mode == "random" else f"clip_{args.stem}.result.json")
    res = clean(res)
    out.write_text(json.dumps(res, indent=1, allow_nan=False))
    print(json.dumps(res, allow_nan=False))


if __name__ == "__main__":
    main()
