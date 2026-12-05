"""Execution check for projected clips (`forma_world::wbto`): `exec_spike.py` (copied
unchanged in its criterion, controller and diagnostics) extended with two controller fixes,
selectable separately so their effect can be measured one at a time:

--ff labels      (default, = exec_spike) feed-forward = the labelled torques, i.e. inverse
                 dynamics with the *engine's* contact-force split;
--ff sim         simulator-consistent feed-forward: at every control step MuJoCo's own inverse
                 dynamics *with its contact model active* (`mj_inverse` at the reference state
                 and reference acceleration), joint rows only, so the feed-forward matches the
                 contact forces the simulator will actually produce at the reference;
--ctrl id        ID-based tracker instead of PD on top of the feed-forward: the feedback
                 is a desired joint acceleration `wn²·e + 2ζ·wn·de` (natural frequency --hz on
                 every dof) mapped to torque by the floating-base joint inertia at the
                 *current* state, `Λ(q) = [(M(q)⁻¹)_jj]⁻¹` (the joint block of the inverse
                 mass matrix, so the base's reaction is accounted for and every coupling term
                 is kept), on top of the feed-forward: `τ = ff + Λ(q)(wn²·e + 2ζ·wn·de)`.
                 (exec_spike's PD uses only the diagonal of Λ at the start pose.) Rejected
                 forms, measured: computed torque `M(q)·acc + bias` with contacts inverted by
                 `mj_inverse`, with the simulator's current `qfrc_constraint`, or with the
                 reference's contact forces, all diverge within 10-130 ms on every clip,
                 because `M_jj` ignores the free base and over-drives joints near the root.

Everything else (criterion, gains of the PD, sub-stepping, diagnostics) is exec_spike's.

Original description of exec_spike follows.

L3 execution spike (report only): replay an engine clip on the exported MJCF in MuJoCo with
feed-forward inverse-dynamics torques plus PD feedback on the ball joints, real MuJoCo contacts
with the exported world geometry, and (by default) NO root assistance: the floating base is
moved only by contact forces.

Inputs: D/S.xml (engine MJCF with collision proxies), D/S.npz + D/S.json (engine labels).
Independent of the engine's code: it reads only those files.

    python exec_wbto.py --dir D --stem S [--assist none|residual|full] [--hz 5] [--zeta 1]
                        [--ff labels|sim] [--ctrl pd|id] [--seconds T] [--out result.json]

Defaults: --sub 16 (480 Hz label rows -> 1.92 kHz sim; at --sub 4 contacts on the light foot
segments go unstable), --gains eff.

--assist residual  adds the labelled base residual wrench to the free joint (the "hand of god"
                   that the clip needs), still open loop on the root;
--assist full      additionally PD-tracks the root pose with a virtual 6-D spring (a fixed
                   root, upper bound of what joint control can do).

Reported, first, the criterion used in the literature so numbers are comparable: the clip
survives if the simulated pelvis height stays within 0.25 m of the reference at every label
row from the first frame (time to failure = first row outside), with MPJPE (mean world
distance of the body origins = joint centres to the labelled `body_pos`, mm; also root-relative)
until failure, and the clip's longest flight (no active contact) with its bucket
(< 0.2 s, 0.2-0.4 s, >= 0.4 s). Then the stricter spike diagnostics: time upright (pelvis above 60 % of its reference height and trunk within 60 deg
of vertical), joint tracking RMSE (deg) and root RMSE (m) while upright, peak joint torque
used, and the first thing that went wrong.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
import mujoco


def quat_rotate(q, v):
    res = np.zeros(3)
    mujoco.mju_rotVecQuat(res, v, q)
    return res


BAND = 0.25


def longest_flight_s(active, rate):
    """Longest run of label rows with no active contact, seconds."""
    best = run = 0
    for row in np.asarray(active):
        run = run + 1 if not np.any(row) else 0
        best = max(best, run)
    return best / rate


def worst_joints(per_joint_sq, names, k=3):
    if not per_joint_sq:
        return {}
    rms = np.degrees(np.sqrt(np.mean(np.array(per_joint_sq), axis=0)))
    return {names[i + 1]: round(float(rms[i]), 2) for i in np.argsort(-rms)[:k]}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", required=True)
    ap.add_argument("--stem", required=True)
    ap.add_argument("--assist", choices=["none", "residual", "full"], default="none")
    ap.add_argument("--hz", type=float, default=5.0, help="PD natural frequency per joint")
    ap.add_argument("--zeta", type=float, default=1.0)
    ap.add_argument("--sub", type=int, default=16, help="sim steps per label row")
    ap.add_argument("--gains", choices=["eff", "diag"], default="eff",
                    help="PD inertia per dof: eff = 1/diag(M^-1) (the dof's own apparent inertia with "
                         "everything else free; stable for explicit PD), diag = diag(M) (stiffer, "
                         "needs ~10x more --sub)")
    ap.add_argument("--seconds", type=float, default=0.0, help="0 = whole clip")
    ap.add_argument("--ff", choices=["labels", "sim"], default="labels")
    ap.add_argument("--ctrl", choices=["pd", "id"], default="pd")
    ap.add_argument("--out")
    a = ap.parse_args()
    d_ = Path(a.dir)
    m = mujoco.MjModel.from_xml_path(str(d_ / f"{a.stem}.xml"))
    d = mujoco.MjData(m)
    z = np.load(d_ / f"{a.stem}.npz")
    man = json.loads((d_ / f"{a.stem}.json").read_text())
    qpos, qvel, qfrc = z["qpos"], z["qvel"], z["qfrc"]
    qacc = z["qacc"]
    rate = float(man["rate"])
    n = qpos.shape[0]
    if a.seconds > 0:
        n = min(n, int(a.seconds * rate) + 1)
    m.opt.timestep = 1.0 / (rate * a.sub)
    m.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
    up = -np.asarray(man["gravity"], float)
    up /= np.linalg.norm(up)

    nb = m.nbody - 1  # skip world
    ball = [(7 + 4 * i, 6 + 3 * i) for i in range(nb - 1)]
    names = [b["name"] for b in man["bodies"]]
    # Gains from the joint-space inertia at the reference start pose (see --gains).
    d.qpos[:] = qpos[0]
    mujoco.mj_forward(m, d)
    M = np.zeros((m.nv, m.nv))
    mujoco.mj_fullM(m, d, M)
    wn = 2 * math.pi * a.hz
    inert = np.diag(M).copy() if a.gains == "diag" else 1.0 / np.diag(np.linalg.inv(M))
    kp = wn * wn * inert
    kd = 2 * a.zeta * wn * inert

    # Reference pelvis height (along up) and trunk axis.
    def pelvis_h(q):
        return float(np.dot(q[0:3], up))

    h_ref0 = pelvis_h(qpos[0])
    floor_h = min(float(np.dot(p, up)) for p in z["contact_pos"][0])
    stance_h = h_ref0 - floor_h

    # MuJoCo inverse dynamics with its contact model (soft constraints), on a scratch data.
    d_inv = mujoco.MjData(m)

    Mcur = np.zeros((m.nv, m.nv))

    def sim_inverse(q, v, acc):
        d_inv.qpos[:] = q
        d_inv.qvel[:] = v
        d_inv.qacc[:] = acc
        mujoco.mj_inverse(m, d_inv)
        return d_inv.qfrc_inverse.copy()

    mujoco.mj_resetData(m, d)
    d.qpos[:] = qpos[0]
    d.qvel[:] = qvel[0]
    mujoco.mj_forward(m, d)

    joint_err_sq, root_err_sq, per_joint_sq = [], [], []
    # Comparable criterion (literature): pelvis height within BAND of the reference at every
    # label row from the first frame; the clip fails at the first row outside the band.
    body_pos = z["body_pos"]
    band_fail_t = None
    mpjpe_ok, mpjpe_all, mpjpe_rel_ok = [], [], []
    flight = longest_flight_s(z["contact_active"], rate)
    first_event = None
    upright_t = None
    peak_tau = 0.0
    err = np.zeros(3)
    tau_hist = []
    t = 0.0
    for r in range(n - 1):
        for k in range(a.sub):
            s = k / a.sub
            # Reference at this sub-step: positions advanced from row r by the interpolated
            # velocity, velocity and feed-forward linearly interpolated.
            v_ref = (1 - s) * qvel[r] + s * qvel[r + 1]
            q_ref = qpos[r].copy()
            mujoco.mj_integratePos(m, q_ref, (qvel[r] + v_ref) / 2.0, s / rate)
            ff = (1 - s) * qfrc[r] + s * qfrc[r + 1]
            a_ref = (1 - s) * qacc[r] + s * qacc[r + 1]
            if a.ff == "sim" and a.ctrl == "pd":
                ff = sim_inverse(q_ref, v_ref, a_ref)
            tau = np.zeros(m.nv)
            if a.ctrl == "id":
                # Computed torque with the simulator's own contact model at the current state.
                acc = a_ref.copy()
                for qa, da in ball:
                    mujoco.mju_subQuat(err, q_ref[qa:qa + 4], d.qpos[qa:qa + 4])
                    acc[da:da + 3] += wn * wn * err + 2 * a.zeta * wn * (v_ref[da:da + 3] - d.qvel[da:da + 3])
                mujoco.mj_fullM(m, d, Mcur)
                lam = np.linalg.inv(np.linalg.inv(Mcur)[6:, 6:])
                tau[6:] = ff[6:] + lam @ (acc[6:] - a_ref[6:])
            else:
                for qa, da in ball:
                    mujoco.mju_subQuat(err, q_ref[qa:qa + 4], d.qpos[qa:qa + 4])
                    tau[da:da + 3] = ff[da:da + 3] + kp[da:da + 3] * err + kd[da:da + 3] * (v_ref[da:da + 3] - d.qvel[da:da + 3])
            if a.assist in ("residual", "full"):
                tau[0:6] = ff[0:6]
            if a.assist == "full":
                ep = q_ref[0:3] - d.qpos[0:3]
                mujoco.mju_subQuat(err, q_ref[3:7], d.qpos[3:7])
                wr = 2 * wn  # root spring twice as stiff as the joints, same inertia rule
                tau[0:3] += wr * wr * inert[0:3] * ep + 2 * wr * inert[0:3] * (v_ref[0:3] - d.qvel[0:3])
                tau[3:6] += wr * wr * inert[3:6] * err + 2 * wr * inert[3:6] * (v_ref[3:6] - d.qvel[3:6])
            d.qfrc_applied[:] = tau
            peak_tau = max(peak_tau, float(np.max(np.abs(tau[6:]))))
            mujoco.mj_step(m, d)
            t += m.opt.timestep
        row = r + 1
        q = d.qpos
        jerr = []
        for qa, _ in ball:
            mujoco.mju_subQuat(err, qpos[row, qa:qa + 4], q[qa:qa + 4])
            jerr.append(float(np.linalg.norm(err)))
        root_e = float(np.linalg.norm(q[0:3] - qpos[row, 0:3]))
        trunk_up = quat_rotate(q[3:7], np.array([0.0, 1.0, 0.0]))
        ref_up = quat_rotate(qpos[row, 3:7], np.array([0.0, 1.0, 0.0]))
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(trunk_up, ref_up))))))
        fallen = (pelvis_h(q) - floor_h) < 0.6 * stance_h or tilt > 60.0 or not np.all(np.isfinite(q))
        if upright_t is None:
            joint_err_sq.append(np.mean(np.square(jerr)))
            per_joint_sq.append(np.square(jerr))
            root_err_sq.append(root_e ** 2)
            if first_event is None:
                worst = int(np.argmax(jerr))
                if jerr[worst] > math.radians(15):
                    first_event = f"t={row / rate:.3f}s joint '{names[worst + 1]}' off by {math.degrees(jerr[worst]):.1f} deg"
                elif root_e > 0.05:
                    first_event = f"t={row / rate:.3f}s root {root_e * 100:.1f} cm off the reference"
            if fallen:
                upright_t = row / rate
                if first_event is None:
                    first_event = f"t={upright_t:.3f}s fell (pelvis {pelvis_h(q) - floor_h:.2f} m, tilt {tilt:.0f} deg)"
        tau_hist.append(float(np.max(np.abs(d.qfrc_applied[6:]))))
        ref_b = body_pos[row]
        sim_b = d.xpos[1:1 + ref_b.shape[0]]
        e = np.linalg.norm(sim_b - ref_b, axis=1) if np.all(np.isfinite(sim_b)) else np.full(ref_b.shape[0], np.inf)
        e_rel = np.linalg.norm((sim_b - sim_b[0]) - (ref_b - ref_b[0]), axis=1) if np.all(np.isfinite(sim_b)) else e
        mpjpe_all.append(float(np.mean(e)))
        dh = abs(pelvis_h(q) - pelvis_h(qpos[row])) if np.all(np.isfinite(q)) else math.inf
        if band_fail_t is None and dh > BAND:
            band_fail_t = row / rate
        if band_fail_t is None:
            mpjpe_ok.append(float(np.mean(e)))
            mpjpe_rel_ok.append(float(np.mean(e_rel)))
    dur = (n - 1) / rate
    finite = [x for x in mpjpe_all if math.isfinite(x)]
    res = {
        "criterion": f"pelvis height within {BAND} m of the reference at every label row, from frame 0",
        "band_success": band_fail_t is None,
        "band_time_to_failure_s": band_fail_t,
        "mpjpe_mm_until_failure": 1000 * float(np.mean(mpjpe_ok)) if mpjpe_ok else None,
        "mpjpe_root_relative_mm_until_failure": 1000 * float(np.mean(mpjpe_rel_ok)) if mpjpe_rel_ok else None,
        "mpjpe_mm_whole_clip": 1000 * float(np.mean(finite)) if len(finite) == len(mpjpe_all) and finite else None,
        "longest_flight_s": flight,
        "flight_bucket": "<0.2s" if flight < 0.2 else ("0.2-0.4s" if flight < 0.4 else ">=0.4s"),
        "stem": a.stem,
        "assist": a.assist,
        "pd_hz": a.hz,
        "zeta": a.zeta,
        "gains": a.gains,
        "ff": a.ff,
        "ctrl": a.ctrl,
        "sim_dt_s": m.opt.timestep,
        "clip_s": dur,
        "time_upright_s": upright_t if upright_t is not None else dur,
        "fell": upright_t is not None,
        "joint_rmse_deg": math.degrees(math.sqrt(float(np.mean(joint_err_sq)))) if joint_err_sq else None,
        "root_rmse_m": math.sqrt(float(np.mean(root_err_sq))) if root_err_sq else None,
        "peak_joint_torque_nm": peak_tau,
        "worst_joints_rmse_deg": worst_joints(per_joint_sq, names),
        "first_event": first_event or "none",
        "mujoco": mujoco.__version__,
    }
    out = Path(a.out) if a.out else d_ / f"exec_{a.stem}_{a.assist}_{a.ff}_{a.ctrl}.json"
    out.write_text(json.dumps(res, indent=1))
    print(json.dumps(res))


if __name__ == "__main__":
    main()
