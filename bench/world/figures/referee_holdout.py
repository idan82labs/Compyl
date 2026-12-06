#!/usr/bin/env python3
"""The independent referee on held-out real survey rows: runs the verifier's
`verify/measure_indep.py` (unchanged, the referee of record) on each exported figure and
compares its numbers with the person's own ANSUR II values.

    python3 -I referee_holdout.py <holdout.json> <xchg_dir> <out.md>

Rows are matched by index (`row_NNN.json` is row NNN of holdout.json / holdout.stmts).
Dimensions compared (referee's name → survey column): stature, crotch_height → crotchheight,
hip_breadth → hipbreadth, foot_length → footlength, acromion_radiale and acromion_radiale_30 →
acromionradialelength, biacromial and biacromial_30 → biacromialbreadth, radiale_stylion →
radialestylionlength, chest_circ → chestcircumference, waist_circ → waistcircumference
(the referee's waist is the natural waist, the survey's the omphalion: reported, not gated).
"""
import json
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REF = os.path.join(HERE, "verify", "measure_indep.py")
PAIRS = [
    ("stature", "stature", True),
    ("crotch_height", "crotchheight", True),
    ("hip_breadth", "hipbreadth", True),
    ("foot_length", "footlength", True),
    ("biacromial", "biacromialbreadth", True),
    ("biacromial_30", "biacromialbreadth", True),
    ("acromion_radiale", "acromionradialelength", True),
    ("acromion_radiale_30", "acromionradialelength", True),
    ("radiale_stylion", "radialestylionlength", False),
    ("chest_circ", "chestcircumference", False),
    ("waist_circ", "waistcircumference", False),
]


def main():
    rows = json.load(open(sys.argv[1]))
    xdir, out = sys.argv[2], sys.argv[3]
    errs = {p[0]: [] for p in PAIRS}
    n = 0
    for f in sorted(os.listdir(xdir)):
        if not f.startswith("row_"):
            continue
        i = int(f[4:7])
        m = json.loads(subprocess.run([sys.executable, "-I", REF, os.path.join(xdir, f), "--json"],
                                      capture_output=True, text=True, check=True).stdout)
        r = rows[i]
        truth = dict(r)
        truth["stature"] = r["stature"]
        for ref, col, _ in PAIRS:
            if ref in m and col in truth and truth[col] > 0:
                errs[ref].append((m[ref] - truth[col]) / truth[col])
        n += 1
    lines = [f"# Referee on held-out rows ({n} figures; `verify/measure_indep.py`, unchanged)\n",
             "Relative error of the referee's measurement of our figure against the real person's "
             "survey value. Stated dimensions (solved) and unstated ones (not solved).\n",
             "| referee measure | survey column | solved | median | p05 | p95 | max abs |",
             "|---|---|---|---|---|---|---|"]
    for ref, col, solved in PAIRS:
        e = np.array(errs[ref])
        if len(e) == 0:
            continue
        lines.append(f"| {ref} | {col} | {'yes' if solved else 'no'} | {100*np.median(e):+.2f} % | "
                     f"{100*np.percentile(e,5):+.2f} % | {100*np.percentile(e,95):+.2f} % | {100*np.abs(e).max():.2f} % |")
    open(out, "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
