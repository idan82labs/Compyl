"""Pick real ANSUR II rows (extremes and random) and turn them into figure statements with every
measurable target stated, so the solve is tested on real people rather than on targets drawn
from the track's own regression. Also refits the track's regressions (spec.rs) from the files.

    python -I select_survey.py <ansur_dir> <out_dir>

Writes <out_dir>/survey_rows.json (row values in SI) and <out_dir>/survey.stmts.
"""
import csv
import json
import math
import random
import sys

import numpy as np

COLS = ["stature", "weightkg", "biacromialbreadth", "hipbreadth", "crotchheight",
        "acromionradialelength", "footlength", "chestcircumference", "waistcircumference",
        "radialestylionlength", "bideltoidbreadth", "handlength", "Age"]


def load(path):
    with open(path, newline="", encoding="latin-1") as f:
        rows = list(csv.DictReader(f))
    out = []
    for r in rows:
        d = {"id": r["SubjectId"] if "SubjectId" in r else r.get("subjectid")}
        for c in COLS:
            v = float(r[c])
            d[c] = v if c == "Age" else (v / 10.0 if c == "weightkg" else v / 1000.0)
        out.append(d)
    return out


def refit(rows, label):
    s = np.array([r["stature"] for r in rows])
    m = np.array([r["weightkg"] for r in rows])
    A = np.c_[np.ones_like(s), s]
    c, *_ = np.linalg.lstsq(A, np.log(m), rcond=None)
    res = np.log(m) - A @ c
    print(f"{label} stature mean {s.mean():.4f} sd {s.std(ddof=1):.4f}; ln_mass {c[0]:.5f} {c[1]:.5f} sd {res.std(ddof=3):.5f}")
    B = np.c_[np.ones_like(s), s, m]
    for col in ["biacromialbreadth", "hipbreadth", "crotchheight", "acromionradialelength", "footlength"]:
        y = np.array([r[col] for r in rows])
        c, *_ = np.linalg.lstsq(B, y, rcond=None)
        r_ = y - B @ c
        print(f"  {col}: {c[0]:.5f} {c[1]:.5f} {c[2]:.5f} sd {r_.std(ddof=3):.5f}")
    # Residual correlations (the track samples residuals independently).
    R = []
    for col in ["biacromialbreadth", "hipbreadth", "crotchheight", "acromionradialelength", "footlength"]:
        y = np.array([r[col] for r in rows])
        c, *_ = np.linalg.lstsq(B, y, rcond=None)
        R.append(y - B @ c)
    C = np.corrcoef(np.array(R))
    print("  residual correlation (shoulders hips legs arms feet):")
    for row in C:
        print("   ", " ".join(f"{x:+.2f}" for x in row))


def pick(rows, k_random, rng):
    chosen = {}
    keys = [("stature", min), ("stature", max), ("weightkg", min), ("weightkg", max),
            ("bmi", min), ("bmi", max), ("hipbreadth", max), ("biacromialbreadth", max),
            ("biacromialbreadth", min), ("crotchheight", max)]
    for r in rows:
        r["bmi"] = r["weightkg"] / r["stature"] ** 2
    for k, f in keys:
        r = f(rows, key=lambda x: x[k])
        chosen.setdefault(r["id"], (f"{f.__name__}_{k}", r))
    while len(chosen) < len(keys) + k_random:
        r = rng.choice(rows)
        chosen.setdefault(r["id"], ("random", r))
    return list(chosen.values())


def main():
    src, out = sys.argv[1], sys.argv[2]
    rng = random.Random(20261205)
    allrows = []
    for sex, fn in [("male", "ANSUR_II_MALE_Public.csv"), ("female", "ANSUR_II_FEMALE_Public.csv")]:
        rows = load(f"{src}/{fn}")
        refit(rows, sex)
        for why, r in pick(rows, 3, rng):
            age = min(max(r["Age"], 18), 90)
            stmt = (f"{sex} age={age:.0f} height={r['stature']:.4f}m mass={r['weightkg']:.1f}kg "
                    f"shoulders={r['biacromialbreadth']:.4f}m hips={r['hipbreadth']:.4f}m "
                    f"legs={r['crotchheight']:.4f}m arms={r['acromionradialelength']:.4f}m "
                    f"feet={r['footlength']:.4f}m seed=1")
            allrows.append({"sex": sex, "why": why, "row": r, "statement": stmt})
    with open(f"{out}/survey_rows.json", "w") as f:
        json.dump(allrows, f, indent=1)
    with open(f"{out}/survey.stmts", "w") as f:
        for a in allrows:
            f.write(a["statement"] + "\n")
    print(len(allrows), "survey statements")


if __name__ == "__main__":
    main()
