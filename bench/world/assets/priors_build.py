#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Builds ``crates/forma-world/src/assets/priors.json``: knowledge for world checks, per
category and per asset, every number with its basis (sample + n, or a cited source).

Per category:
* ``dims_m`` length / width / height (length = longer horizontal OBB side, height along
  up in the as-authored pose): median and a 90 % prediction range from the library's
  measured dimensions — log-normal, ``exp(m ± t(0.95, n−1) · s · sqrt(1 + 1/n))`` — with n;
* ``mass_kg`` and ``bulk_density_kg_m3`` (mass ÷ bounding-box volume): same method on the
  sources' published product weights (ABO listings) where n ≥ 3; otherwise the engine's
  estimate model is named instead, with its measured error against listings;
* ``up``: share of the category whose as-authored pose is a stable rest (engine rest
  analysis, static test or simulation), n;
* ``front``: distribution of the shape-only front finder's answers, n (see
  ``docs/world/assets.md`` for its measured error rate);
* ``support`` and ``rooms``: the category's definition (a convention, stated as such);
* ``load``: a test load from a furniture standard where a source was checked, as a test
  load (not a user rating), with the source and whether it was checked.

Per asset: measured dims, mass with a range (published weight, or the estimate × the
5–95 % spread of estimate/listing ratios), measured front, whether the as-authored pose
rests.

``--holdout`` splits the library in two halves by a hash of the id, builds the category
ranges on one half and reports how often the other half's values fall inside (gate: the
90 % ranges cover 85–95 %).

    FORMA_ASSET_CACHE=... python priors_build.py --out crates/forma-world/src/assets/priors.json
    FORMA_ASSET_CACHE=... python priors_build.py --holdout --report DIR
"""

import argparse
import collections
import hashlib
import json
import math
import os
import statistics

HERE = os.path.dirname(os.path.abspath(__file__))

# One-sided 0.95 quantiles of Student's t, df = 1..30 (two-sided 90 %); then normal.
T95 = [6.314, 2.920, 2.353, 2.132, 2.015, 1.943, 1.895, 1.860, 1.833, 1.812, 1.796, 1.782,
       1.771, 1.761, 1.753, 1.746, 1.740, 1.734, 1.729, 1.725, 1.721, 1.717, 1.714, 1.711,
       1.708, 1.706, 1.703, 1.701, 1.699, 1.697]


def t95(df):
    return T95[df - 1] if df <= 30 else 1.645 + 2.5 / df


def interval(xs):
    """90 % log-normal prediction interval of a new draw; None when n < 3."""
    xs = [x for x in xs if x and x > 0]
    n = len(xs)
    if n < 3:
        return None
    ls = [math.log(x) for x in xs]
    m, s = statistics.mean(ls), statistics.stdev(ls)
    w = t95(n - 1) * s * math.sqrt(1 + 1 / n)
    return {"lo": round(math.exp(m - w), 4), "hi": round(math.exp(m + w), 4),
            "median": round(statistics.median(xs), 4), "n": n}


SUPPORT = {
    "floor": ["appliance", "barrel", "bed", "bench", "bin", "cabinet", "cart", "chair",
              "coffee_table", "desk", "dining_table", "fence", "ladder", "ottoman",
              "outdoor_prop", "planter", "potted_plant", "rug", "shelving", "side_table",
              "sofa", "stool", "street_light", "vehicle", "lamp", "plant", "rack", "wheel"],
    "on_table": ["baked_food", "book", "bottle", "box", "can_bottle", "clock", "cookware",
                 "electronics", "figurine", "packaged_food", "produce", "small_light",
                 "stationery", "tableware", "utensil", "vase", "basket", "personal_item",
                 "toy", "hand_tool", "power_tool", "workshop", "screen", "instrument",
                 "shoe", "bag", "pillow", "sports", "garden_tool"],
    "on_wall": ["wall_decor", "wall_light", "window", "door"],
    "hangs": ["ceiling_light"],
}
ROOMS = {
    "appliance": ["kitchen", "utility"], "bed": ["bedroom"], "bench": ["hall", "garden"],
    "cabinet": ["kitchen", "living", "office", "bedroom"], "chair": ["dining", "office", "living"],
    "coffee_table": ["living"], "desk": ["office", "bedroom"], "dining_table": ["dining", "kitchen"],
    "ottoman": ["living", "bedroom"], "shelving": ["living", "office", "workshop"],
    "side_table": ["living", "bedroom"], "sofa": ["living"], "stool": ["kitchen", "workshop"],
    "rug": ["living", "bedroom", "hall"], "lamp": ["living", "bedroom", "office"],
    "ceiling_light": ["any"], "wall_light": ["any"], "wall_decor": ["living", "bedroom", "hall"],
    "cookware": ["kitchen"], "tableware": ["kitchen", "dining"], "produce": ["kitchen"],
    "baked_food": ["kitchen"], "packaged_food": ["kitchen"], "can_bottle": ["kitchen"],
    "bottle": ["kitchen"], "utensil": ["kitchen"], "hand_tool": ["workshop", "garage"],
    "power_tool": ["workshop", "garage"], "workshop": ["workshop", "garage"],
    "garden_tool": ["garden", "garage"], "ladder": ["garage", "workshop"],
    "outdoor_prop": ["garden", "street"], "street_light": ["street"], "fence": ["garden"],
    "planter": ["garden", "living"], "potted_plant": ["living", "office"], "plant": ["garden"],
    "electronics": ["living", "office"], "screen": ["living", "office"], "clock": ["living", "kitchen"],
    "book": ["living", "office"], "stationery": ["office"], "toy": ["bedroom", "living"],
    "shoe": ["hall", "bedroom"], "bag": ["hall", "bedroom"], "pillow": ["living", "bedroom"],
    "vase": ["living"], "basket": ["living", "kitchen"], "box": ["any"], "bin": ["kitchen", "office"],
    "barrel": ["garden", "workshop"], "cart": ["kitchen", "workshop"], "rack": ["hall", "kitchen"],
    "small_light": ["living", "bedroom"], "figurine": ["living"], "personal_item": ["bedroom"],
    "sports": ["garage"], "instrument": ["living"], "wheel": ["garage"], "vehicle": ["street"],
    "window": ["any"], "door": ["any"],
}
# Test loads from furniture standards (test loads, not user ratings). Checked = the figure
# was found in the cited (secondary) source during this build; unchecked = carried over
# from the older table in priors.rs and not confirmed by a source check.
LOADS = {
    "desk": {"test_load_n": 1000, "what": "vertical static load on the main surface, 10 cycles",
             "source": "EN 527-2:2016+A1:2019 cl. 6.3.1 via CATAS summary "
                       "(catas.com/uploads/media/unien527eng.pdf)", "checked": True},
    "dining_table": {"test_load_n": 1000, "what": "vertical static load on the main surface, 10 cycles",
                     "source": "EN 12521 / EN 1730 cl. 6.3 via CATAS comparison 2024 "
                               "(catas.com/uploads/media/catas-tables-comparative-requirements-2024eng.pdf)",
                     "checked": True},
    "coffee_table": {"test_load_n": 1000, "what": "vertical static load on the main surface, 10 cycles",
                     "source": "EN 12521 / EN 1730 cl. 6.3 via CATAS comparison 2024", "checked": True},
    "side_table": {"test_load_n": 1000, "what": "vertical static load on the main surface, 10 cycles",
                   "source": "EN 12521 / EN 1730 cl. 6.3 via CATAS comparison 2024", "checked": True},
    "chair": {"test_load_n": 667, "what": "backrest functional static load (proof 1001 N), 16 in above seat",
              "source": "ANSI/BIFMA X5.1-2017 (R2022) test report; BIFMA states there is no "
                        "load-rating methodology (BIFMA memo, March 2026)", "checked": True},
    "shelving": {"test_load_n": None, "what": "shelf load per area not confirmed",
                 "source": "EN 16122 cl. 6.1.5 (strength of shelf supports); one lab report "
                           "shows 0.65 kg/dm2, not confirmed as normative", "checked": False},
}


def cited_dims():
    """Category -> dimension of its prior row in priors.rs (height or max)."""
    import re
    src = open(os.path.join(HERE, "..", "..", "..", "crates", "forma-world", "src", "assets",
                            "priors.rs")).read()
    rows = re.findall(r'p!\(\s*"(\w+)",\s*[\d.]+,\s*(\w+),', src)
    return {c: ("height" if d == "Height" else "max") for c, d in rows}


CITED_DIMS = None


def size_ref(c, rs):
    """Robust peer size: log-median and sigma = 1.4826 MAD (>= 0.25) of height or max."""
    global CITED_DIMS
    if CITED_DIMS is None:
        CITED_DIMS = cited_dims()
    dim = CITED_DIMS.get(c, "max")
    xs = [r["dims"]["aabb"][2] if dim == "height" else max(r["dims"]["aabb"]) for r in rs]
    ls = sorted(math.log(x) for x in xs if x > 0)
    if not ls:
        return None
    med = statistics.median(ls)
    mad = statistics.median(abs(x - med) for x in ls)
    return {"dim": dim, "log_median": round(med, 5), "sigma": round(max(1.4826 * mad, 0.25), 5),
            "n": len(ls)}


def records(lib):
    out = []
    for f in sorted(os.listdir(lib)):
        if f.endswith(".json") and f not in ("ingest_rows.json", "index.json", "front.json"):
            out.append(json.load(open(os.path.join(lib, f))))
    return out


def lwh(r):
    o = r["dims"]["obb"]
    return max(o[0], o[1]), min(o[0], o[1]), o[2]


def half(aid):
    return hashlib.sha256(aid.encode()).digest()[0] % 2


def mass_spread(recs):
    """5 / 50 / 95 % of estimate ÷ listing over assets with a published weight."""
    rs = sorted(r["mass"]["value"] / r["listing_mass_kg"] for r in recs
                if r.get("listing_mass_kg") and r["mass"]["value"] > 0)
    q = lambda p: rs[min(len(rs) - 1, int(p * len(rs)))]
    return {"p05": round(q(0.05), 3), "median": round(q(0.5), 3), "p95": round(q(0.95), 3),
            "n": len(rs)}


def category_block(c, rs):
    dims = {k: interval([lwh(r)[i] for r in rs]) for i, k in enumerate(("length", "width", "height"))}
    listed = [r for r in rs if r.get("listing_mass_kg")]
    mass = interval([r["listing_mass_kg"] for r in listed])
    dens = interval([r["listing_mass_kg"] / max(1e-9, math.prod(lwh(r))) for r in listed])
    fronts = collections.Counter((r["frame"].get("front_measured") or {}).get("dir", "?") for r in rs)
    top, cnt = fronts.most_common(1)[0]
    support = next((k for k, v in SUPPORT.items() if c in v), "floor")
    return {
        "n": len(rs),
        "dims_m": {k: v for k, v in dims.items() if v},
        "dims_basis": "library sample (measured OBB), 90 % log-normal prediction range",
        "mass_kg": mass,
        "bulk_density_kg_m3": dens,
        "mass_basis": "published listing weights (ABO)" if mass else
        "none published for n >= 3; engine estimate (density prior x measured volume) only",
        "up": {"axis": "+z", "default_rests": sum(r["rest"]["default_stable"] for r in rs),
               "n": len(rs), "basis": "engine rest analysis of the as-authored pose"},
        "front": {"mode": top, "share": round(cnt / len(rs), 3), "counts": dict(fronts),
                  "n": len(rs), "basis": "shape-only front finder (assets::front)"},
        "support": support, "support_basis": "category definition (convention)",
        "rooms": ROOMS.get(c, ["any"]), "rooms_basis": "category definition (convention)",
        "load": LOADS.get(c),
        "size_ref": size_ref(c, rs),
    }


def build(recs):
    by = collections.defaultdict(list)
    for r in recs:
        by[r["category"]].append(r)
    spread = mass_spread(recs)
    assets = {}
    for r in recs:
        l, w, h = lwh(r)
        if r.get("listing_mass_kg"):
            m = {"value": r["listing_mass_kg"], "lo": r["listing_mass_kg"],
                 "hi": r["listing_mass_kg"], "basis": "published listing weight"}
        else:
            v = r["mass"]["value"]
            m = {"value": round(v, 3), "lo": round(v / spread["p95"], 3),
                 "hi": round(v / spread["p05"], 3),
                 "basis": f"engine estimate; range from estimate/listing ratios (n={spread['n']})"}
        fm = r["frame"].get("front_measured") or {}
        assets[r["id"]] = {"category": r["category"], "dims_m": [round(l, 4), round(w, 4), round(h, 4)],
                           "mass_kg": m, "front": fm.get("dir"),
                           "rests_as_authored": r["rest"]["default_stable"]}
    return {
        "schema": "forma.priors/1",
        "note": "every number has a basis: library sample with n, published listing, or a cited source",
        "mass_estimate_vs_listing": spread,
        "categories": {c: category_block(c, rs) for c, rs in sorted(by.items())},
        "assets": assets,
    }


def holdout_one(recs, k):
    train = [r for r in recs if half(r["id"]) == k]
    test = [r for r in recs if half(r["id"]) != k]
    by = collections.defaultdict(list)
    for r in train:
        by[r["category"]].append(r)
    blocks = {c: category_block(c, rs) for c, rs in by.items()}
    hits = collections.Counter()
    tot = collections.Counter()
    skipped = 0
    for r in test:
        b = blocks.get(r["category"])
        vals = dict(zip(("length", "width", "height"), lwh(r)))
        for k, v in vals.items():
            rng = b and b["dims_m"].get(k)
            if not rng:
                skipped += 1
                continue
            tot["dims"] += 1
            hits["dims"] += rng["lo"] <= v <= rng["hi"]
        if r.get("listing_mass_kg") and b:
            for q, v in (("mass_kg", r["listing_mass_kg"]),
                         ("bulk_density_kg_m3", r["listing_mass_kg"] / max(1e-9, math.prod(lwh(r))))):
                if b[q]:
                    tot[q] += 1
                    hits[q] += b[q]["lo"] <= v <= b[q]["hi"]
    rep = {"train": len(train), "test": len(test),
           "coverage": {k: {"inside": hits[k], "n": tot[k], "share": round(hits[k] / tot[k], 3)}
                        for k in tot},
           "skipped_test_values_no_range": skipped,
           "gate": "90 % ranges must cover 85-95 % of held-out values"}
    all_in = sum(hits.values())
    all_n = sum(tot.values())
    rep["coverage_all"] = round(all_in / all_n, 3)
    rep["gate_met"] = 0.85 <= rep["coverage"]["dims"]["share"] <= 0.95
    return rep


def holdout(recs, out):
    rep = {"split": "sha256(id)[0] % 2", "train_half_0": holdout_one(recs, 0),
           "train_half_1": holdout_one(recs, 1)}
    os.makedirs(out, exist_ok=True)
    json.dump(rep, open(os.path.join(out, "holdout.json"), "w"), indent=1)
    print(json.dumps(rep, indent=1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out")
    ap.add_argument("--holdout", action="store_true")
    ap.add_argument("--report")
    a = ap.parse_args()
    cache = os.environ.get("FORMA_ASSET_CACHE", os.path.expanduser("~/.cache/forma-assets"))
    lib = os.environ.get("FORMA_ASSET_LIB", os.path.join(cache, "library"))
    recs = records(lib)
    if a.holdout:
        holdout(recs, a.report or ".")
    if a.out:
        json.dump(build(recs), open(a.out, "w"), indent=1, sort_keys=True)
        print(f"priors: {len(recs)} assets -> {a.out}")


if __name__ == "__main__":
    main()
