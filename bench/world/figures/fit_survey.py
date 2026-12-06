#!/usr/bin/env python3
"""Fit the figure solver's survey regressions on the TRAINING half of ANSUR II and pick the
HELD-OUT test rows from the other half (the solver never sees them).

    python3 -I fit_survey.py <ansur_dir> <out_dir>

Split: even subject id = training, odd = held out. Writes
  <out_dir>/fit.txt          the constants for `crates/forma-figure/src/spec.rs` and `face.rs`
  <out_dir>/holdout.stmts    250 held-out rows as figure statements (every target stated)
  <out_dir>/holdout.json     the same rows with their other survey measures (SI units)

Test-row selection (deterministic): per sex, the rows with the smallest and largest stature,
mass, BMI and age, then rows evenly spaced in BMI order, 125 per sex. Third-party data stays
out of the repository: this script and the sha256-checked fetch script are committed, the
outputs are not.
"""
import csv
import json
import math
import os
import sys

import numpy as np

DIMS = ["biacromialbreadth", "hipbreadth", "crotchheight", "acromionradialelength", "footlength"]
GIRTHS = ["chestcircumference", "waistcircumference", "buttockcircumference"]
# Plausibility referee: the girths above plus thigh, calf and neck.
PLAUS = GIRTHS + ["thighcircumference", "calfcircumference", "neckcircumference"]
FACE = ["headbreadth", "headlength", "bizygomaticbreadth", "interpupillarybreadth", "mentonsellionlength"]
OTHER = ["bideltoidbreadth", "thighcircumference", "calfcircumference", "neckcircumference", "radialestylionlength", "handlength", "sittingheight", "acromialheight"]


def load(path):
    out = []
    with open(path, newline="", encoding="latin-1") as f:
        for r in csv.DictReader(f):
            sid = int(r.get("subjectid") or r.get("SubjectId"))
            d = {"id": sid, "age": float(r["Age"]), "stature": float(r["stature"]) / 1000,
                 "mass": float(r["weightkg"]) / 10}
            for c in DIMS + GIRTHS + FACE + OTHER:
                v = float(r[c])
                d[c] = v / 10000 if c == "interpupillarybreadth" else v / 1000
            out.append(d)
    return out


def ols(X, y):
    c, *_ = np.linalg.lstsq(X, y, rcond=None)
    return c, y - X @ c


def fit(rows, label, out):
    s = np.array([r["stature"] for r in rows])
    m = np.array([r["mass"] for r in rows])
    out.append(f"// {label}: {len(rows)} training rows (even subject id)")
    out.append(f"stature: ({s.mean():.4f}, {s.std(ddof=1):.4f}),")
    c, res = ols(np.c_[np.ones_like(s), s], np.log(m))
    out.append(f"ln_mass: ({c[0]:.5f}, {c[1]:.5f}, {res.std(ddof=2):.5f}),")
    B = np.c_[np.ones_like(s), s, m]
    R = []
    out.append("dims: [")
    for col in DIMS:
        c, r = ols(B, np.array([x[col] for x in rows]))
        R.append(r)
        out.append(f"    ({c[0]:.5f}, {c[1]:.5f}, {c[2]:.5f}, {r.std(ddof=3):.5f}),")
    out.append("],")
    L = np.linalg.cholesky(np.cov(np.array(R)))
    out.append("// residual Cholesky (shoulders hips legs arms feet), metres")
    out.append("dims_chol: [")
    for row in L:
        out.append("    [" + ", ".join(f"{x:.6f}" for x in row) + "],")
    out.append("],")
    out.append("girths: [")
    for col in GIRTHS:
        c, r = ols(B, np.array([x[col] for x in rows]))
        out.append(f"    ({c[0]:.6f}, {c[1]:.6f}, {c[2]:.6f}, {r.std(ddof=3):.4f}),")
    out.append("],")
    # Acromial height on stature, mass, crotch height and biacromial breadth (soft target).
    X = np.c_[np.ones_like(s), s, m, np.array([x["crotchheight"] for x in rows]),
              np.array([x["biacromialbreadth"] for x in rows])]
    c, r = ols(X, np.array([x["acromialheight"] for x in rows]))
    out.append(f"acromial: ({c[0]:.6f}, {c[1]:.6f}, {c[2]:.6f}, {c[3]:.6f}, {c[4]:.6f}, {r.std(ddof=5):.4f}),")
    # Plausibility referee: log-log (ln g = a + b ln S + c ln M), which holds at the survey's
    # BMI extremes where a linear fit does not; residual SD (log units) linear in BMI.
    out.append("plaus: [")
    hs = []
    bmi = m / s ** 2
    L = np.c_[np.ones_like(s), np.log(s), np.log(m)]
    for col in PLAUS:
        c, r = ols(L, np.log(np.array([x[col] for x in rows])))
        out.append(f"    ({c[0]:.6f}, {c[1]:.6f}, {c[2]:.6f}, {r.std(ddof=3):.5f}), // {col}")
        # SD(BMI) = sqrt(pi/2) * E|residual|, E|residual| linear in BMI.
        h, _ = ols(np.c_[np.ones_like(bmi), bmi], np.abs(r))
        hs.append(h * math.sqrt(math.pi / 2))
    out.append("],")
    out.append("plaus_sd: [")
    for h in hs:
        out.append(f"    ({h[0]:.6f}, {h[1]:.7f}),")
    out.append("],")
    A = np.c_[np.ones_like(s), s]
    R = []
    out.append("// face (on stature)")
    out.append("coef: [")
    for col in FACE:
        c, r = ols(A, np.array([x[col] for x in rows]))
        R.append(r)
        out.append(f"    ({c[0]:.6f}, {c[1]:.6f}),")
    out.append("],")
    L = np.linalg.cholesky(np.cov(np.array(R)))
    out.append("chol: [")
    for row in L:
        out.append("    [" + ", ".join(f"{x:.7f}" for x in row) + "],")
    out.append("],")


def pick(rows, n):
    key = lambda r: r["mass"] / r["stature"] ** 2
    chosen = {}
    for f in (lambda r: r["stature"], lambda r: r["mass"], key, lambda r: r["age"]):
        srt = sorted(rows, key=f)
        for r in srt[:2] + srt[-2:]:
            chosen[r["id"]] = r
    srt = sorted(rows, key=key)
    i = 0
    step = len(srt) / (n - len(chosen) + 1)
    k = step / 2
    while len(chosen) < n and k < len(srt):
        chosen.setdefault(srt[int(k)]["id"], srt[int(k)])
        k += step
    return sorted(chosen.values(), key=lambda r: r["id"])[:n]


def main():
    src, out_dir = sys.argv[1], sys.argv[2]
    os.makedirs(out_dir, exist_ok=True)
    lines = []
    stmts = []
    held = []
    for fn, sex in (("ANSUR_II_MALE_Public.csv", "male"), ("ANSUR_II_FEMALE_Public.csv", "female")):
        rows = load(os.path.join(src, fn))
        train = [r for r in rows if r["id"] % 2 == 0]
        test = [r for r in rows if r["id"] % 2 == 1]
        fit(train, sex, lines)
        for r in pick(test, 125):
            r["sex"] = sex
            held.append(r)
            stmts.append(
                f"{sex} age={r['age']:.0f} height={r['stature']:.4f}m mass={r['mass']:.1f}kg "
                f"shoulders={r['biacromialbreadth']:.4f}m hips={r['hipbreadth']:.4f}m "
                f"legs={r['crotchheight']:.4f}m arms={r['acromionradialelength']:.4f}m "
                f"feet={r['footlength']:.4f}m seed={r['id']}")
    open(os.path.join(out_dir, "fit.txt"), "w").write("\n".join(lines) + "\n")
    open(os.path.join(out_dir, "holdout.stmts"), "w").write("\n".join(stmts) + "\n")
    json.dump(held, open(os.path.join(out_dir, "holdout.json"), "w"))
    print(f"{len(stmts)} held-out rows; constants in {out_dir}/fit.txt")


if __name__ == "__main__":
    main()
