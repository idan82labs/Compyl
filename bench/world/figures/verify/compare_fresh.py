"""Round 2: fresh real rows — the track's numbers, the verifier's two rulers and the person.

    python -I compare_fresh.py <r2_dir> <out_dir>

<r2_dir>/fresh/NNN (figure-verify-dump dump), <r2_dir>/fresh_rows.json (select_fresh.py),
<r2_dir>/st/rows.csv (the track's shape_truth example on the same statements: its sitting
height). Writes <out_dir>/fresh.csv and prints per-sex summaries.
"""
import csv
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import measure_indep  # noqa: E402  (unchanged)
import measure_more  # noqa: E402

GIRTHS = ["chest", "waist", "buttock", "thigh", "calf"]
# my chest is at the bust point (chest_bust); chest_max is reported alongside
G_COL = ["chestcircumference", "waistcircumference", "buttockcircumference", "thighcircumference", "calfcircumference"]
G_MINE = ["chest_bust", "waist_navel", "buttock", "thigh", "calf"]


def job(a):
    d, row = a
    doc = json.load(open(os.path.join(d, "fig.json")))
    return measure_indep.measure(doc), measure_more.measure(doc, row["acromialheight"], row["chestheight"],
                                                            row["waistheightomphalion"])


def main():
    root, out = sys.argv[1], sys.argv[2]
    rows = json.load(open(os.path.join(root, "fresh_rows.json")))
    dirs = [os.path.join(root, "fresh", f"{i:03}") for i in range(len(rows))]
    st = {int(r["row"]): r for r in csv.DictReader(open(os.path.join(root, "st", "rows.csv")))}
    with Pool(4) as p:
        res = p.map(job, [(d, r["row"]) for d, r in zip(dirs, rows)])
    table = []
    for i, (d, r, (mi, mm)) in enumerate(zip(dirs, rows, res)):
        th = json.load(open(os.path.join(d, "their.json")))
        p = r["row"]
        pct = lambda x, y: 100.0 * (x - y) / y
        t = {"i": i, "sex": r["sex"], "why": r["why"], "statement": r["statement"],
             "extrapolated": "+".join(th["solve"]["extrapolated"]), "defects": len(th["defects"])}
        for name, tgt, got in th["solve"]["residuals"]:
            t[f"solve_{name.replace(' ', '_')}_pct"] = pct(got, tgt)
        # stated dimensions on my unchanged ruler vs the person
        for mine, col in (("stature", "stature"), ("crotch_height", "crotchheight"), ("hip_breadth", "hipbreadth"),
                          ("foot_length", "footlength"), ("biacromial", "biacromialbreadth"),
                          ("biacromial_30", "biacromialbreadth"), ("acromion_radiale_30", "acromionradialelength")):
            t[f"r1_{mine}_vs_person"] = pct(mi[mine], p[col])
        t["theirs_biacromial_vs_person"] = pct(th["anthro"]["biacromial"], p["biacromialbreadth"])
        t["ah_biacromial_vs_person"] = pct(mm["biacromial_ah"], p["biacromialbreadth"])
        t["theirs_bideltoid_vs_person"] = pct(th["anthro"]["bideltoid"], p["bideltoidbreadth"])
        t["mine_bideltoid_vs_person"] = pct(mm["bideltoid_down"], p["bideltoidbreadth"])
        t["ratio_biac_bidelt_person"] = p["biacromialbreadth"] / p["bideltoidbreadth"]
        t["ratio_biac30_bideltdown_mesh"] = mi["biacromial_30"] / mm["bideltoid_down"]
        t["ratio_theirs_mesh"] = th["anthro"]["biacromial"] / mm["bideltoid_down"]
        t["theirs_sitting_vs_person"] = pct(float(st[i]["sitting"]), p["sittingheight"])
        t["mine_sitting_vs_person"] = pct(mm["sitting"], p["sittingheight"])
        t["proxy_sitting_vs_person"] = pct(mm["stature_minus_crotch"] + 0.010, p["sittingheight"])
        t["person_sit_minus_trunk_cm"] = 100 * (p["sittingheight"] - (p["stature"] - p["crotchheight"]))
        t["mesh_sit_minus_trunk_cm"] = 100 * (mm["sitting"] - mm["stature_minus_crotch"])
        for g, col, mine in zip(GIRTHS, G_COL, G_MINE):
            k = GIRTHS.index(g)
            t[f"theirs_{g}_vs_person"] = pct(th["girths"][k], p[col])
            t[f"mine_{g}_vs_person"] = pct(mm[mine], p[col])
        t["mine_chest_at_height_vs_person"] = pct(mm["chest_at_person_height"], p["chestcircumference"])
        t["mine_waist_at_height_vs_person"] = pct(mm["waist_at_person_height"], p["waistcircumference"])
        t["mine_chestmax_vs_person"] = pct(mm["chest_max"], p["chestcircumference"])
        t["acromion_dz_cm"] = 100 * (measure_more.profile_z_at(mm["_profiles"], p["biacromialbreadth"] / 2) - p["acromialheight"])
        t["navel_height_ratio"] = mm["navel_height_ratio"]
        t["bust_height_ratio"] = mm["bust_height_ratio"]
        t["person_chest_height_ratio"] = p["chestheight"] / p["stature"]
        t["person_omphalion_ratio"] = p["waistheightomphalion"] / p["stature"]
        table.append(t)
    os.makedirs(out, exist_ok=True)
    keys = list(dict.fromkeys(k for t in table for k in t))
    with open(os.path.join(out, "fresh.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(table)
    num = [k for k in keys if k.endswith(("_pct", "_person", "_cm", "_ratio")) or k.startswith("ratio") or k.endswith("ratio")]
    for sex in ("female", "male"):
        sub = [t for t in table if t["sex"] == sex]
        print(f"== {sex} n={len(sub)}")
        for k in num:
            v = np.array([t[k] for t in sub], float)
            v = v[np.isfinite(v)]
            if len(v):
                print(f"{k:38s} median {np.median(v):+8.3f}  p05 {np.percentile(v, 5):+8.3f}  p95 {np.percentile(v, 95):+8.3f}  max|.| {np.abs(v).max():7.3f}")
    for k in ("solve_stature_pct", "solve_mass_pct", "solve_shoulders_pct", "solve_hips_pct", "solve_legs_pct", "solve_arms_pct", "solve_feet_pct"):
        gate = 1.0 if "stature" in k else 3.0
        bad = [(t["i"], round(t[k], 2)) for t in table if abs(t[k]) > gate]
        print(k, "over gate:", bad)
    print("defects:", sum(t["defects"] for t in table), " extrapolated rows:", sum(1 for t in table if t["extrapolated"]))


if __name__ == "__main__":
    main()
