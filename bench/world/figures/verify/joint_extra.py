"""Round 2: local joint volume of the engine's shipping skin (contact pass) on body shapes the
verifier chose, with `deform_indep.metrics` unchanged, plus poses the builder did not test.

    python -I joint_extra.py <joint_volume_binary> <work_dir> <out.csv> "<statement>" ...

The engine example `joint_volume` writes the exchange file and the posed skin
({"contact", "dqs"} per pose). Standard poses come from `poses.py` (unchanged); extra poses
(spine twist, neck flexion, ankle dorsi-/plantar-flexion, index-finger flexion) are defined
here and measured by the same metrics; the extra motions only add rows to `JOINT`, the metric
code is not touched.
"""
import csv
import json
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import deform_indep  # noqa: E402
import poses as poses_mod  # noqa: E402

deform_indep.JOINT.update({
    "spine_twist": ("spine03", ["spine03", "spine02"]),
    "neck_flex": ("neck01", ["neck01", "neck02"]),
    "ankle_dorsi": ("foot.L", ["lowerleg02.L", "foot.L"]),
    "ankle_plantar": ("foot.L", ["lowerleg02.L", "foot.L"]),
    "finger_flex": ("finger2-1.L", ["finger2-1.L", "metacarpal1.L"]),
})


def extra(doc):
    B = {b["name"]: b for b in doc["bones"]}
    H = lambda n: np.asarray(B[n]["head"], float)
    T = lambda n: np.asarray(B[n]["tail"], float)
    P = lambda ax, d: [float(ax[0]), float(ax[1]), float(ax[2]), float(d)]
    out = {}
    for d in (30, 45):
        out[f"spine_twist_{d}"] = {"spine03": P([0, 0, 1], d)}
    for d in (30, 60):
        out[f"neck_flex_{d}"] = {"neck01": P([1, 0, 0], d)}
    out["ankle_dorsi_20"] = {"foot.L": P([1, 0, 0], -20)}
    out["ankle_plantar_45"] = {"foot.L": P([1, 0, 0], 45)}
    # index finger: axis across the knuckles (index → little finger), sign so the tip moves
    # toward the palm (the side the thumb's metacarpal lies on)
    across = H("finger5-1.L") - H("finger2-1.L")
    across /= np.linalg.norm(across)
    fdir = T("finger2-3.L") - H("finger2-1.L")
    palm = H("finger1-1.L") - H("finger2-1.L")
    palm -= across * (palm @ across) + fdir / np.linalg.norm(fdir) * (palm @ fdir / np.linalg.norm(fdir))
    tip = T("finger2-3.L") - H("finger2-1.L")
    sign = 1.0 if np.cross(across, tip) @ palm > 0 else -1.0
    for d in (45, 90):
        out[f"finger_flex_{d}"] = {f"finger2-{k}.L": P(across * sign, d * 0.6 if k > 1 else d * 0.5)
                                   for k in (1, 2, 3)}
    return out


class EngineRig(deform_indep.Rig):
    """Serves the engine's posed skin: `dqs` → shipping contact path, `lbs` → DQS alone."""

    def __init__(self, doc, posed, poses):
        super().__init__(doc)
        self.posed = posed
        self.key = {json.dumps(p, sort_keys=True): n for n, p in poses.items()}

    def _get(self, pose, which):
        return np.asarray(self.posed[self.key[json.dumps(pose, sort_keys=True)]][which], float)

    def dqs(self, pose):
        return self._get(pose, "contact")

    def lbs(self, pose):
        return self._get(pose, "dqs")


def main():
    exe, work, out_csv = sys.argv[1:4]
    rows = []
    for i, s in enumerate(sys.argv[4:]):
        d = os.path.join(work, f"{i:02}")
        os.makedirs(d, exist_ok=True)
        fig, pz, posed = (os.path.join(d, x) for x in ("fig.json", "poses.json", "posed.json"))
        subprocess.run([exe, "export", s, fig], check=True)
        doc = json.load(open(fig))
        P = poses_mod.standard(doc)
        P.update(extra(doc))
        json.dump(P, open(pz, "w"))
        subprocess.run([exe, "pose", s, pz, posed], check=True)
        rig = EngineRig(doc, json.load(open(posed)), P)
        for r in deform_indep.metrics(rig, P, f"{i:02}"):
            r["method"] = "contact" if r["method"] == "dqs" else "dqs"
            r["statement"] = s
            rows.append(r)
            print(f"{i:02} {r['pose']:18s} {r['method']:7s} dV {r['dV_local_pct']:+7.2f} depth {r['depth_mm']:5.1f} "
                  f"flipped {r['flipped_tris']:3d}", flush=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(out_csv, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    main()
