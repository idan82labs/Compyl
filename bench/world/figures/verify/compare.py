"""Compare the verifier's ruler (measure_indep.py) with the track's own numbers.

    python -I compare.py <dump_root> <out_dir>

<dump_root>/t35/NNN and <dump_root>/survey/NNN come from `figure-verify-dump dump`. Picks 24 of
the 200 T35 figures (the five most extrapolated, the extremes of stature, mass and BMI per sex,
the rest at random with a fixed seed) and all survey-row figures; writes
<out_dir>/indep.csv and prints a per-dimension summary.
"""
import csv
import json
import os
import random
import sys
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import measure_indep  # noqa: E402

ASSET_LO = [0, 0, 0, -1, -1, -1, -1, -1, 0, -1]
ASSET_HI = [1] * 10
PAIRS = [  # (mine, theirs, target key)
    ("stature", "stature", "stature"),
    ("crotch_height", "crotch_height", "legs"),
    ("biacromial", "biacromial", "shoulders"),
    ("biacromial_30", "biacromial", "shoulders"),
    ("hip_breadth", "hip_breadth", "hips"),
    ("foot_length", "foot_length", "feet"),
    ("acromion_radiale", "acromion_radiale", "arms"),
    ("acromion_radiale_30", "acromion_radiale", "arms"),
    ("radiale_stylion", "radiale_stylion", None),
    ("chest_circ", "chest_circ", None),
    ("waist_circ", "waist_circ", None),
    ("volume_div", "volume", None),
    ("volume_vox", "volume", None),
]


def extrap(params):
    return max(max(ASSET_LO[i] - p, p - ASSET_HI[i], 0.0) for i, p in enumerate(params))


def job(d):
    doc = json.load(open(os.path.join(d, "fig.json")))
    their = json.load(open(os.path.join(d, "their.json")))
    return d, measure_indep.measure(doc), their


def main():
    root, out = sys.argv[1], sys.argv[2]
    t35 = sorted(os.path.join(root, "t35", x) for x in os.listdir(os.path.join(root, "t35")))
    info = []
    for d in t35:
        th = json.load(open(os.path.join(d, "their.json")))
        a = th["anthro"]
        male = th["statement"].startswith("male")
        info.append((d, extrap(th["solve"]["params"]), male, a["stature"], a["mass"], a["mass"] / a["stature"] ** 2))
    pick = [x[0] for x in sorted(info, key=lambda x: -x[1])[:5]]
    for male in (True, False):
        sub = [x for x in info if x[2] == male]
        for k in (3, 4, 5):
            for f in (min, max):
                pick.append(f(sub, key=lambda x: x[k])[0])
    pick = list(dict.fromkeys(pick))
    rng = random.Random(7)
    rest = [x[0] for x in info if x[0] not in pick]
    while len(pick) < 24:
        pick.append(rest.pop(rng.randrange(len(rest))))
    survey = sorted(os.path.join(root, "survey", x) for x in os.listdir(os.path.join(root, "survey")))
    rows = json.load(open(os.path.join(root, "survey_rows.json")))
    with Pool(3) as p:
        res = p.map(job, pick + survey)
    os.makedirs(out, exist_ok=True)
    keys = None
    table = []
    for d, mine, their in res:
        src = "survey" if "/survey/" in d else "t35"
        row = {"src": src, "dir": os.path.basename(d), "statement": their["statement"],
               "extrapolation": round(extrap(their["solve"]["params"]), 3),
               "extrapolated": "+".join(their["solve"]["extrapolated"])}
        for m, t, tk in PAIRS:
            row[f"{m}_mine"] = mine[m]
            row[f"{m}_theirs"] = their["anthro"][t]
            row[f"{m}_mine_vs_theirs_pct"] = 100 * (mine[m] - their["anthro"][t]) / their["anthro"][t]
            if tk:
                row[f"{m}_mine_vs_target_pct"] = 100 * (mine[m] - their["targets"][tk]) / their["targets"][tk]
        row["mass_theirs"] = their["anthro"]["mass"]
        row["mass_target"] = their["targets"]["mass"]
        row["rho_implied"] = their["anthro"]["mass"] / their["anthro"]["volume"]
        row["mass_from_my_volume_pct"] = 100 * (row["rho_implied"] * mine["volume_vox"] - their["anthro"]["mass"]) / their["anthro"]["mass"]
        for k in ("open_edges", "components", "vox_odd_columns", "upperarm_bone", "forearm_bone", "chest_loop_width"):
            row[k] = mine[k]
        if src == "survey":
            r = rows[int(os.path.basename(d))]["row"]
            row["why"] = rows[int(os.path.basename(d))]["why"]
            # Untargeted dimensions against the real person (out-of-sample).
            for m, col in (("chest_circ", "chestcircumference"), ("waist_circ", "waistcircumference"),
                           ("radiale_stylion", "radialestylionlength")):
                row[f"{m}_mine_vs_person_pct"] = 100 * (mine[m] - r[col]) / r[col]
                row[f"{m}_theirs_vs_person_pct"] = 100 * (their["anthro"][m] - r[col]) / r[col]
            for name, tgt, got in their["solve"]["residuals"]:
                row[f"solve_{name}_pct"] = 100 * (got - tgt) / tgt
        table.append(row)
        keys = keys or list(row.keys())
    allkeys = list(dict.fromkeys(k for r in table for k in r))
    with open(os.path.join(out, "indep.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=allkeys)
        w.writeheader()
        w.writerows(table)

    def summ(label, vals):
        v = np.asarray(vals, dtype=float)
        v = v[np.isfinite(v)]
        return f"{label:42s} n={len(v):2d} median {np.median(v):+7.2f}  min {v.min():+7.2f}  max {v.max():+7.2f}  max|.| {np.abs(v).max():6.2f}"

    for src in ("t35", "survey"):
        sub = [r for r in table if r["src"] == src]
        print(f"== {src}: {len(sub)} figures")
        for m, t, tk in PAIRS:
            print(summ(f"{m} mine vs theirs %", [r[f'{m}_mine_vs_theirs_pct'] for r in sub]))
            if tk:
                print(summ(f"{m} mine vs target %", [r[f'{m}_mine_vs_target_pct'] for r in sub]))
        print(summ("mass: rho_implied x my voxel volume vs theirs %", [r["mass_from_my_volume_pct"] for r in sub]))
        print(summ("rho implied kg/m3", [r["rho_implied"] for r in sub]))
        print("open edges", {r["open_edges"] for r in sub}, "components", {r["components"] for r in sub},
              "odd columns", {r["vox_odd_columns"] for r in sub})
        if src == "survey":
            for n in ("stature", "mass", "shoulders", "hips", "legs", "arms", "feet"):
                print(summ(f"their solve residual {n} %", [r[f"solve_{n}_pct"] for r in sub]))
            for m in ("chest_circ", "waist_circ", "radiale_stylion"):
                print(summ(f"{m} mine vs real person %", [r[f"{m}_mine_vs_person_pct"] for r in sub]))
                print(summ(f"{m} theirs vs real person %", [r[f"{m}_theirs_vs_person_pct"] for r in sub]))


if __name__ == "__main__":
    main()
