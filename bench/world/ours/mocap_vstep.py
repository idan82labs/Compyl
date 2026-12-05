"""Velocity-step residual |d2_t - (d2_{t-1}+d2_{t+1})/2|*fps on CMU walk clips resampled to 24 fps
(same metric as tests/motion_loco_gates.rs), for the root (pelvis), head and hands."""
import json, os, sys
import numpy as np
base = sys.argv[1]
rows = []
for c in sorted(os.listdir(base)):
    pj = os.path.join(base, c, "prep.json")
    if not os.path.exists(pj):
        continue
    meta = json.load(open(pj))
    if meta["clip"]["kind"] != "walk":
        continue
    d = np.load(os.path.join(base, c, "fk.npz"))
    names = list(d["names"])
    fps = meta["fps"]
    step = int(round(fps / 24))
    out = [c, meta["clip"]["desc"]]
    for n in ("root", "head", "lhand", "rhand"):
        if n not in names:
            out.append(f"{n}:-"); continue
        p = d["head"][::step, names.index(n)]
        d2 = p[2:] - 2 * p[1:-1] + p[:-2]
        r = np.linalg.norm(d2[1:-1] - 0.5 * (d2[:-2] + d2[2:]), axis=1) * (fps / step)
        out.append(f"{n}: p50 {np.median(r):.3f} p99 {np.percentile(r,99):.3f} max {r.max():.3f}")
    print(" | ".join(out))
