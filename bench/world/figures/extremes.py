#!/usr/bin/env python3
"""Pick the held-out survey rows for the before/after extremes sheet.

    python3 -I extremes.py <holdout.stmts> <survey_rows.csv> <out.stmts>

Per sex: the 5 lightest, the 5 heaviest, and the 5 with the most levers past the asset's
range (`survey_rows.csv` from `crates/forma-figure/examples/survey_rows.rs`; ties broken by
distance of BMI from 22), not repeating a row. Each is written in underwear (shape visible),
followed by a tab and its label.
"""
import csv
import re
import sys


def main():
    stmts = [l.strip() for l in open(sys.argv[1]) if l.strip()]
    extra = {}
    for r in csv.DictReader(open(sys.argv[2])):
        extra[int(r["row"])] = len([x for x in r["extrapolated"].split("+") if x])
    rows = []
    for i, s in enumerate(stmts):
        h = float(re.search(r"height=([0-9.]+)m", s).group(1))
        m = float(re.search(r"mass=([0-9.]+)kg", s).group(1))
        rows.append({"i": i, "s": s, "sex": s.split()[0], "mass": m, "bmi": m / h / h, "ex": extra.get(i, 0)})
    out = []
    for sex in ("female", "male"):
        rs = [r for r in rows if r["sex"] == sex]
        used = set()

        def take(key, label, rev=False):
            n = 0
            for r in sorted(rs, key=key, reverse=rev):
                if r["i"] in used:
                    continue
                used.add(r["i"])
                out.append(f"{r['s']} wearing=underwear\t{sex} {label} (row {r['i']}, BMI {r['bmi']:.1f}, {r['ex']} extrapolated)")
                n += 1
                if n == 5:
                    break

        take(lambda r: r["mass"], "lightest")
        take(lambda r: r["mass"], "heaviest", rev=True)
        take(lambda r: (r["ex"], abs(r["bmi"] - 22)), "most extrapolated", rev=True)
    open(sys.argv[3], "w").write("\n".join(out) + "\n")
    print("\n".join(out))


if __name__ == "__main__":
    main()
