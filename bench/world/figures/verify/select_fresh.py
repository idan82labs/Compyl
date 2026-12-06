"""Second verification round: fresh real ANSUR II rows the builder never used.

    python -I select_fresh.py <ansur_dir> <builder_holdout.json> <previous_survey_rows.json> <out_dir>

Pool: odd subject ids (the builder fits its regressions on even ids), minus the builder's 250
held-out rows and minus the 26 rows of the first verification. Per sex: the rows with the
largest and smallest sitting-height/stature, biacromial/bideltoid and hip/stature ratios and the
oldest row (shape the solver never sees), then random rows (seed 20261206) to 30 per sex.
Writes <out_dir>/fresh.stmts and <out_dir>/fresh_rows.json (every survey column, SI units).
"""
import csv
import json
import random
import sys

STATED = ["stature", "weightkg", "biacromialbreadth", "hipbreadth", "crotchheight",
          "acromionradialelength", "footlength"]


def load(path):
    rows = []
    with open(path, newline="", encoding="latin-1") as f:
        for r in csv.DictReader(f):
            d = {"id": int(r.get("subjectid") or r.get("SubjectId"))}
            for k, v in r.items():
                try:
                    x = float(v)
                except (TypeError, ValueError):
                    continue
                if k in ("Age", "subjectid", "SubjectId", "Heightin", "Weightlbs", "DODRace",
                         "SubjectNumericRace"):
                    d[k] = x
                elif k == "weightkg":
                    d[k] = x / 10.0
                else:
                    d[k] = x / 1000.0
            rows.append(d)
    return rows


def main():
    src, holdout, prev, out = sys.argv[1:5]
    used = {r["id"] for r in json.load(open(holdout))}
    used |= {int(r["row"]["id"]) for r in json.load(open(prev))}
    rng = random.Random(20261206)
    picked = []
    for sex, fn in (("male", "ANSUR_II_MALE_Public.csv"), ("female", "ANSUR_II_FEMALE_Public.csv")):
        pool = [r for r in load(f"{src}/{fn}") if r["id"] % 2 == 1 and r["id"] not in used]
        for r in pool:
            r["sit_ratio"] = r["sittingheight"] / r["stature"]
            r["shoulder_ratio"] = r["biacromialbreadth"] / r["bideltoidbreadth"]
            r["hip_ratio"] = r["hipbreadth"] / r["stature"]
        chosen = {}
        for key, f in (("sit_ratio", max), ("sit_ratio", min), ("shoulder_ratio", max),
                       ("shoulder_ratio", min), ("hip_ratio", max), ("Age", max)):
            r = f(pool, key=lambda x: x[key])
            chosen.setdefault(r["id"], (f"{f.__name__}_{key}", r))
        while len(chosen) < 30:
            r = rng.choice(pool)
            chosen.setdefault(r["id"], ("random", r))
        for why, r in chosen.values():
            stmt = (f"{sex} age={min(max(r['Age'], 18), 90):.0f} height={r['stature']:.4f}m "
                    f"mass={r['weightkg']:.1f}kg shoulders={r['biacromialbreadth']:.4f}m "
                    f"hips={r['hipbreadth']:.4f}m legs={r['crotchheight']:.4f}m "
                    f"arms={r['acromionradialelength']:.4f}m feet={r['footlength']:.4f}m seed=1")
            picked.append({"sex": sex, "why": why, "row": r, "statement": stmt})
    json.dump(picked, open(f"{out}/fresh_rows.json", "w"), indent=1)
    with open(f"{out}/fresh.stmts", "w") as f:
        for p in picked:
            f.write(p["statement"] + "\n")
    print(len(picked), "fresh rows; overlap with builder's held-out:",
          sum(p["row"]["id"] in used for p in picked))


if __name__ == "__main__":
    main()
