"""Referee for whole-body projections (`forma_world::wbto`): MuJoCo against the projection's
own torques, contact forces and base residual.

Independent of the engine's code: it reads only the exported files (`<stem>.xml` MJCF,
`<stem>.npz` arrays, `<stem>.json` manifest, as written by `idyn::labels`) and calls MuJoCo.
It extends `referee.py` (whose checks are reused unchanged through `referee.mode_clip`) with
the quantities a projection claims:

* joint torques: MuJoCo's `qfrc_inverse - J^T f` (our contact forces applied at our contact
  points with `mj_applyFT`) against the labelled `qfrc`, joint rows only. Error relative to
  the largest labelled joint torque of the clip, max over rows (gate: <= 1e-6).
* base residual: MuJoCo's own unactuated rows of `qfrc_inverse - J^T f` (force rows in world
  axes, moment rows in base axes about the base origin): the "hand of god" wrench the motion
  still needs, as a fraction of body weight (force) and of body weight x height (moment).
  Gate: force <= 1% BW.
* contact forces: unilateral (`f.n >= 0`, most negative normal force / BW) and the friction
  cone of coefficient `--mu` when given (the labels carry normals, not coefficients): the
  largest excess `|f_t| - mu f_n` / BW over active points, and the usage `|f_t| / (mu f_n)`
  over points loaded with more than 1% BW.

Usage: referee_wbto.py --dir D --stem S [--mu 0.8] [--window 0.5] [--out F]
Prints one JSON line; exit 3 when mujoco is missing, 0 otherwise (gates applied by caller).
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

try:
    import mujoco
except ImportError as e:  # pragma: no cover
    print(json.dumps({"status": "skipped", "reason": f"mujoco not importable: {e}"}))
    sys.exit(3)

import referee  # noqa: E402  (the unchanged T12 referee, for its clip checks)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", required=True)
    ap.add_argument("--stem", required=True)
    ap.add_argument("--mu", type=float, default=None)
    ap.add_argument("--window", type=float, default=0.5)
    ap.add_argument("--out")
    args = ap.parse_args()
    d_ = Path(args.dir)
    m = mujoco.MjModel.from_xml_path(str(d_ / f"{args.stem}.xml"))
    referee.disable_constraints(m)
    d = mujoco.MjData(m)
    z = np.load(d_ / f"{args.stem}.npz")
    man = json.loads((d_ / f"{args.stem}.json").read_text())
    qpos, qvel, qacc, qfrc = z["qpos"], z["qvel"], z["qacc"], z["qfrc"]
    cpos, cforce, cact = z["contact_pos"], z["contact_force"], z["contact_active"]
    cnormal = z["contact_normal"] if "contact_normal" in z.files else None
    sites = referee.contact_sites(m, man["contact_names"])
    g = np.asarray(m.opt.gravity, dtype=float)
    mass = float(sum(m.body_mass))
    bw = mass * max(float(np.linalg.norm(g)), 1e-9)
    height = float(man.get("height", 1.0)) or 1.0
    n = qpos.shape[0]
    tq_abs, res_f, res_m, unilateral, cone, cone_excess = [], [], [], [], [], []
    tq_scale = float(np.max(np.abs(qfrc[:, 6:]))) if n else 1.0
    for i in range(n):
        d.qpos[:] = qpos[i]
        d.qvel[:] = qvel[i]
        d.qacc[:] = qacc[i]
        mujoco.mj_inverse(m, d)
        ext = referee.ext_qfrc(m, d, sites, cpos[i], cforce[i], cact[i])
        need = d.qfrc_inverse - ext
        tq_abs.append(float(np.max(np.abs(need[6:] - qfrc[i, 6:]))))
        res_f.append(float(np.linalg.norm(need[0:3])) / bw)
        res_m.append(float(np.linalg.norm(need[3:6])) / (bw * height))
        for c in range(len(sites)):
            if not cact[i, c]:
                continue
            f = cforce[i, c]
            if np.linalg.norm(f) == 0.0:
                continue
            nrm = cnormal[i, c] if cnormal is not None else -g / np.linalg.norm(g)
            fn = float(np.dot(f, nrm))
            ft = float(np.linalg.norm(f - fn * nrm))
            unilateral.append(-fn / bw)
            if args.mu is not None:
                cone_excess.append((ft - args.mu * max(fn, 0.0)) / bw)
                if fn > 0.01 * bw:
                    cone.append(ft / (args.mu * fn))
    base = referee.mode_clip(argparse.Namespace(dir=args.dir, stem=args.stem, window=args.window))
    out = {
        "mode": "wbto",
        "stem": args.stem,
        "rows": n,
        "body_weight": bw,
        "torque_abs_err": referee.stats(tq_abs),
        "torque_rel_err_max": (max(tq_abs) / max(tq_scale, 1e-12)) if tq_abs else 0.0,
        "torque_scale": tq_scale,
        "base_residual_force_bw": referee.stats(res_f),
        "base_residual_moment_bw_h": referee.stats(res_m),
        "normal_force_negative_bw_max": max(unilateral) if unilateral else 0.0,
        "friction_cone_usage_loaded": referee.stats(cone),
        "friction_cone_excess_bw_max": max(cone_excess) if cone_excess else 0.0,
        "referee_clip": {
            k: base[k]
            for k in (
                "fk_site_err_m",
                "inverse_with_contacts_rel_err",
                "inverse_with_contacts_abs_err",
                "forward_qacc_rel_err",
                "open_loop_by_horizon",
            )
        },
    }
    out = referee.clean(out)
    path = Path(args.out) if args.out else d_ / f"{args.stem}.wbto_referee.json"
    path.write_text(json.dumps(out, indent=2))
    print(json.dumps(out))


if __name__ == "__main__":
    main()
