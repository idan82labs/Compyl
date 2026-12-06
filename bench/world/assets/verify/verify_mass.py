#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Claim 3: engine mass vs ABO product weights, re-derived independently.

* reproduces median ratio / within x1.5 / x2 from the sidecars;
* per category; worst 20 by |log ratio|;
* hold-out check: the lock carried `listing_mass_kg` from the first commit, and the mass
  model changed between commits (effective density -> shell cap). Compares the first
  commit's priors (effective density x volume) with the current ones on the same items:
  if the change improved the fit on ABO, the "held out" weights informed the priors;
* a split: per-category densities fitted on a random half of the ABO items (median of
  listing/volume-proxy) and evaluated on the other half, against the fixed priors on that
  same half (does a prior "tuned" on half beat the engine's? by how much?).

    FORMA_ASSET_LIB=... python3 verify_mass.py --out mass.json
"""
import argparse, collections, json, math, os, random, re, statistics, subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "../../../.."))


def first_commit_priors():
    src = subprocess.run(["git", "show", "37ebf6c:crates/forma-world/src/assets/priors.rs"],
                         cwd=ROOT, capture_output=True, text=True).stdout
    out = {}
    for m in re.finditer(r'p!\("(\w+)",\s*(\w+),\s*([\d.]+),\s*([\d.]+),\s*([\d.]+),', src):
        out[m.group(1)] = float(m.group(5))
    return out


def stats(ratios):
    lr = [abs(math.log(r)) for r in ratios]
    return {"n": len(ratios), "median_ratio": round(statistics.median(ratios), 3),
            "within_x1_5": round(sum(x <= math.log(1.5) for x in lr) / len(lr), 3),
            "within_x2": round(sum(x <= math.log(2) for x in lr) / len(lr), 3),
            "median_abs_log2": round(statistics.median(lr) / math.log(2), 3)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    lib = os.environ["FORMA_ASSET_LIB"]
    recs = []
    for f in sorted(os.listdir(lib)):
        if f.startswith("abo_") and f.endswith(".json"):
            r = json.load(open(os.path.join(lib, f)))
            if r.get("listing_mass_kg"):
                recs.append(r)
    old = first_commit_priors()
    rows = []
    for r in recs:
        lm = r["listing_mass_kg"]
        m = r["mass"]["value"]
        v = r["volume"]["value"]
        rows.append({"id": r["id"], "category": r["category"], "name": r["name"][:70],
                     "listing_kg": lm, "engine_kg": m, "ratio": m / lm,
                     "old_model_kg": old.get(r["category"], 500.0) * v,
                     "volume_l": v * 1000, "method": r["mass"]["method"][:60],
                     "dims_m": r["dims"]["aabb"]})
    rows = [x for x in rows if x["listing_kg"] > 0]
    res = {"reproduced": stats([x["ratio"] for x in rows])}
    res["first_commit_priors_same_items"] = stats([x["old_model_kg"] / x["listing_kg"] for x in rows])
    by = collections.defaultdict(list)
    for x in rows:
        by[x["category"]].append(x["ratio"])
    res["per_category"] = {c: stats(v) for c, v in sorted(by.items())}
    rows.sort(key=lambda x: -abs(math.log(x["ratio"])))
    res["worst20"] = [{k: (round(v, 3) if isinstance(v, float) else v) for k, v in x.items()}
                      for x in rows[:20]]
    # implausible listings (weight below 2 % of a solid of water-density bounding box or
    # > 300 kg): listing errors that make the comparison noisy
    # split-half density fit: per category, median(listing / engine) on half A applied to B
    gains = []
    for seed in range(20):
        rng = random.Random(seed)
        A, B = [], []
        for c, xs in collections.defaultdict(list, {}).items():
            pass
        cats = collections.defaultdict(list)
        for x in rows:
            cats[x["category"]].append(x)
        fitted, engine = [], []
        for c, xs in cats.items():
            xs = xs[:]
            rng.shuffle(xs)
            h = len(xs) // 2
            a_, b_ = xs[:h], xs[h:]
            corr = statistics.median([x["listing_kg"] / x["engine_kg"] for x in a_]) if a_ else 1.0
            for x in b_:
                fitted.append(x["engine_kg"] * corr / x["listing_kg"])
                engine.append(x["ratio"])
        gains.append((stats(engine), stats(fitted)))
    res["split_half_20_seeds"] = {
        "engine_on_B_within_x2_mean": round(statistics.mean(g[0]["within_x2"] for g in gains), 3),
        "fitted_on_A_applied_to_B_within_x2_mean": round(statistics.mean(g[1]["within_x2"] for g in gains), 3),
        "engine_on_B_median_abs_log2": round(statistics.mean(g[0]["median_abs_log2"] for g in gains), 3),
        "fitted_median_abs_log2": round(statistics.mean(g[1]["median_abs_log2"] for g in gains), 3)}
    json.dump(res, open(a.out, "w"), indent=1)
    print(json.dumps({k: v for k, v in res.items() if k not in ("worst20",)}, indent=1))
    for x in res["worst20"]:
        print(f'{x["id"]:16s} {x["category"]:12s} listing {x["listing_kg"]:7.2f} engine {x["engine_kg"]:7.2f} '
              f'x{x["ratio"]:.2f} {x["dims_m"]} {x["name"][:50]}')


if __name__ == "__main__":
    main()
