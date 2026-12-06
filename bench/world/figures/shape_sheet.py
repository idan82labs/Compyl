#!/usr/bin/env python3
"""The shape sheet: six people per sex at the survey's medians and ±1 SD, in underwear.

    python3 -I shape_sheet.py stmts <ansur_dir> <out.stmts>
    python3 -I shape_sheet.py table <ansur_dir> <out.stmts> <rows.csv> <out.md>

`stmts`: per sex, stature and mass from the whole survey — median stature with the median
mass for it; stature −1 / +1 SD; mass −1 / +1 SD of ln(mass) at the median stature; and
both +1 SD. Nothing else is stated (the solver draws the rest from the survey).
`table`: with `rows.csv` from `crates/forma-figure/examples/shape_truth.rs` run on those
statements, prints each person's stature, mass, BMI, shoulder-to-hip and leg-length ratios
and sitting-height ratio, each with its percentile among the survey's people of that sex.
"""
import csv
import os
import sys

import numpy as np

CASES = [("median", 0, 0), ("stature -1 SD", -1, 0), ("stature +1 SD", 1, 0),
         ("mass -1 SD", 0, -1), ("mass +1 SD", 0, 1), ("both +1 SD", 1, 1)]


def load(src, sex):
    fn = "ANSUR_II_MALE_Public.csv" if sex == "male" else "ANSUR_II_FEMALE_Public.csv"
    rows = list(csv.DictReader(open(os.path.join(src, fn), newline="", encoding="latin-1")))
    g = lambda c: np.array([float(r[c]) / 1000 for r in rows])
    s, m = g("stature"), g("weightkg") * 100
    return {"stature": s, "mass": m, "bmi": m / s ** 2, "shoulder/hip": g("biacromialbreadth") / g("hipbreadth"),
            "legs/stature": g("crotchheight") / s, "sitting/stature": g("sittingheight") / s}


def stmts(src, out):
    lines = []
    for sex in ("female", "male"):
        d = load(src, sex)
        s, lm = d["stature"], np.log(d["mass"])
        b, a = np.polyfit(s, lm, 1)
        sd_s, sd_m = s.std(), (lm - (a + b * s)).std()
        for k, (label, zs, zm) in enumerate(CASES):
            st = np.median(s) + zs * sd_s
            ms = np.exp(a + b * st + zm * sd_m)
            lines.append(f"{sex} age=30 height={st:.3f}m mass={ms:.1f}kg wearing=underwear seed={900 + k}\t{sex} {label}")
    open(out, "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


def table(src, st, rows_csv, out):
    labels = [l.rstrip("\n").split("\t")[1] for l in open(st) if l.strip()]
    rows = list(csv.DictReader(open(rows_csv)))
    lines = ["# Shape sheet: the survey's medians and ±1 SD, as built\n",
             "Each value with its percentile among the survey's people of the same sex (ANSUR II, "
             "4,082 men, 1,986 women). Shoulder/hip = biacromial / hip breadth; sitting height "
             "measured on our figure with the hips flexed 90°.\n",
             "| person | stature m (pct) | mass kg (pct) | BMI (pct) | shoulder/hip (pct) | legs/stature (pct) | sitting/stature (pct) |",
             "|---|---|---|---|---|---|---|"]
    for lab, r in zip(labels, rows):
        d = load(src, r["sex"])
        s, m = float(r["stature"]), float(r["mass"])
        vals = {"stature": s, "mass": m, "bmi": m / s / s, "shoulder/hip": float(r["biacromial"]) / float(r["hip"]),
                "legs/stature": float(r["crotch"]) / s, "sitting/stature": float(r["sitting"]) / s}
        cell = lambda k, f: f"{vals[k]:{f}} ({100 * np.mean(d[k] < vals[k]):.0f})"
        lines.append(f"| {lab} | {cell('stature', '.3f')} | {cell('mass', '.1f')} | {cell('bmi', '.1f')} | "
                     f"{cell('shoulder/hip', '.3f')} | {cell('legs/stature', '.3f')} | {cell('sitting/stature', '.3f')} |")
    open(out, "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    if sys.argv[1] == "stmts":
        stmts(sys.argv[2], sys.argv[3])
    else:
        table(*sys.argv[2:6])
