#!/usr/bin/env python3
"""Shape truth on dimensions the solver never sees, against ANSUR II.

    python3 -I shape_truth.py <ansur_dir> <holdout.json> <shape_dir> <out.md>

<shape_dir> is the output of `crates/forma-figure/examples/shape_truth.rs` (rows.csv for the
held-out rows, sampled.csv for `vary=1` survey figures). Reports
1. on held-out real people: our bideltoid breadth (standing, arms down) and sitting height
   (hips flexed 90°) against the person's own — neither is a solver target;
2. per sex, the population distributions (p5 / median / p95) of shoulder-to-hip
   (biacromial / hip breadth), bideltoid-to-hip, leg-length (crotch height / stature) and
   sitting-height (sitting height / stature) ratios of the sampled figures against the whole
   survey, and where our median falls among the survey's people (percentile).
"""
import csv
import json
import os
import sys

import numpy as np


def survey(src):
    out = {}
    for fn, sex in (("ANSUR_II_MALE_Public.csv", "male"), ("ANSUR_II_FEMALE_Public.csv", "female")):
        rows = list(csv.DictReader(open(os.path.join(src, fn), newline="", encoding="latin-1")))
        g = lambda c: np.array([float(r[c]) / 1000 for r in rows])
        s = g("stature")
        out[sex] = {
            "shoulder/hip": g("biacromialbreadth") / g("hipbreadth"),
            "bideltoid/hip": g("bideltoidbreadth") / g("hipbreadth"),
            "legs/stature": g("crotchheight") / s,
            "sitting/stature": g("sittingheight") / s,
        }
    return out


def ours(path):
    rows = list(csv.DictReader(open(path)))
    out = {}
    for sex in ("female", "male"):
        r = [x for x in rows if x["sex"] == sex]
        f = lambda c: np.array([float(x[c]) for x in r])
        out[sex] = {
            "shoulder/hip": f("biacromial") / f("hip"),
            "bideltoid/hip": f("bideltoid") / f("hip"),
            "legs/stature": f("crotch") / f("stature"),
            "sitting/stature": f("sitting") / f("stature"),
        }
    return out


def main():
    src, hold, sd, out = sys.argv[1:5]
    held = json.load(open(hold))
    lines = ["# Shape truth: dimensions the solver never sees\n",
             "## Held-out real people (ANSUR II odd ids, never fitted): ours vs the person's own\n",
             "| dimension | sex | n | median rel. error | p05 | p95 | max abs |", "|---|---|---|---|---|---|---|"]
    rows = list(csv.DictReader(open(os.path.join(sd, "rows.csv"))))
    for ours_c, col, name in (("bideltoid", "bideltoidbreadth", "bideltoid breadth (arms down)"),
                              ("sitting", "sittingheight", "sitting height (hips 90°; ruled a measure artefact: seat tissue not compressed)"),
                              ("acromial", "acromialheight", "acromial height (skin top at the acromion's x)")):
        for sex in ("female", "male"):
            e = np.array([(float(r[ours_c]) - held[int(r["row"])][col]) / held[int(r["row"])][col]
                          for r in rows if r["sex"] == sex])
            lines.append(f"| {name} | {sex} | {len(e)} | {100*np.median(e):+.1f} % | {100*np.percentile(e,5):+.1f} % | "
                         f"{100*np.percentile(e,95):+.1f} % | {100*np.abs(e).max():.1f} % |")
    sv = survey(src)
    us = ours(os.path.join(sd, "sampled.csv"))
    lines += ["\n## Ratio distributions: sampled survey figures (`vary=1`) vs the whole survey\n",
              "| sex | ratio | ours p5 / median / p95 | ANSUR II p5 / median / p95 | our median's survey percentile |",
              "|---|---|---|---|---|"]
    for sex in ("female", "male"):
        for k in sv[sex]:
            a, b = us[sex][k], sv[sex][k]
            q = lambda x: " / ".join(f"{v:.3f}" for v in np.percentile(x, [5, 50, 95]))
            pct = 100 * np.mean(b < np.median(a))
            lines.append(f"| {sex} | {k} | {q(a)} | {q(b)} | {pct:.0f} |")
    open(out, "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
