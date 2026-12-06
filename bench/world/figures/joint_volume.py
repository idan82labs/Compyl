#!/usr/bin/env python3
"""Local joint volume of the engine's posed skin, measured by the verifier's own script.

    python3 -I joint_volume.py <statements.txt> <work_dir> <out.md> [example_binary]

For each statement: the engine example (`crates/forma-figure/examples/joint_volume.rs`)
writes the exchange file; the verifier's `verify/poses.py` (unchanged) defines the standard
poses from that skeleton; the example writes the engine's posed skin for each pose (shipping
path: dual quaternion + contact pass, and dual quaternion alone); the verifier's
`verify/deform_indep.py` (unchanged) measures it with `metrics()`, its skinning replaced by
the engine's posed positions (a subclass of its `Rig`). Nothing in the verifier's files is
edited.

Gates (stated before the run): |dV_local| ≤ 10 % and 0 flipped triangles at every standard
pose (all within the joint limits); depth reported.
"""
import csv
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "verify"))
import deform_indep  # noqa: E402  (verifier's script, unchanged)

GATE_DV = 10.0


class EngineRig(deform_indep.Rig):
    """The verifier's rig with its skinning replaced by the engine's posed skin."""

    def __init__(self, doc, posed, which):
        super().__init__(doc)
        self.posed = posed
        self.which = which
        self.key = {}

    def bind(self, poses):
        self.key = {json.dumps(p, sort_keys=True): n for n, p in poses.items()}

    def _get(self, pose, method):
        name = self.key[json.dumps(pose, sort_keys=True)]
        import numpy as np
        return np.asarray(self.posed[name][self.which if method == "dqs" else "dqs"], float)

    def dqs(self, pose):
        return self._get(pose, "dqs")

    def lbs(self, pose):
        return self._get(pose, "lbs")


def one(job):
    i, s, work, exe = job
    d = os.path.join(work, f"{i:03}")
    os.makedirs(d, exist_ok=True)
    fig, poses, posed = (os.path.join(d, x) for x in ("fig.json", "poses.json", "posed.json"))
    subprocess.run([exe, "export", s, fig], check=True)
    subprocess.run([sys.executable, "-I", os.path.join(HERE, "verify", "poses.py"), fig, "standard", poses],
                   check=True, capture_output=True)
    subprocess.run([exe, "pose", s, poses, posed], check=True)
    doc = json.load(open(fig))
    P = json.load(open(poses))
    E = json.load(open(posed))
    rig = EngineRig(doc, E, "contact")
    rig.bind(P)
    out = []
    # metrics() runs "lbs" then "dqs": here "lbs" is the engine's DQS alone and "dqs" the
    # shipping contact path.
    for r in deform_indep.metrics(rig, P, f"{i:03}"):
        r["method"] = "contact" if r["method"] == "dqs" else "dqs"
        r["statement"] = s
        out.append(r)
    return out


def main():
    import multiprocessing
    stmts = [l.strip() for l in open(sys.argv[1]) if l.strip()]
    work, out_md = sys.argv[2], sys.argv[3]
    exe = sys.argv[4] if len(sys.argv) > 4 else os.path.join(HERE, "..", "..", "..", "target", "release", "examples", "joint_volume")
    os.makedirs(work, exist_ok=True)
    with multiprocessing.Pool(min(len(stmts), os.cpu_count() or 1)) as pool:
        rows = [r for rs in pool.map(one, [(i, s, work, exe) for i, s in enumerate(stmts)]) for r in rs]
    keys = list(rows[0].keys())
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    with open(os.path.join(work, "joint_volume.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    lines = [f"# Local joint volume ({len(stmts)} figures; verifier's `deform_indep.metrics`, unchanged)\n",
             "dV_local: change of the fan volume between the skin within R = 0.6 × the longer adjacent "
             "bone of the joint and the joint centre (verifier's definition). Gate: |dV_local| ≤ "
             f"{GATE_DV:.0f} % and 0 flipped triangles, every pose.\n",
             "| method | pose | dV_local min | dV_local max | depth max mm | flipped max | over gate |",
             "|---|---|---|---|---|---|---|"]
    agg = {}
    for r in rows:
        k = (r["method"], r["pose"])
        a = agg.setdefault(k, [1e9, -1e9, 0.0, 0, 0])
        a[0] = min(a[0], r["dV_local_pct"])
        a[1] = max(a[1], r["dV_local_pct"])
        a[2] = max(a[2], r["depth_mm"])
        a[3] = max(a[3], r["flipped_tris"])
        a[4] += int(abs(r["dV_local_pct"]) > GATE_DV or r["flipped_tris"] > 0)
    fails = 0
    for (m, p), a in sorted(agg.items()):
        lines.append(f"| {m} | {p} | {a[0]:+.1f} % | {a[1]:+.1f} % | {a[2]:.1f} | {a[3]} | {a[4]} |")
        if m == "contact":
            fails += a[4]
    lines.append(f"\nShipping path (contact) poses over gate: {fails}.")
    open(out_md, "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
