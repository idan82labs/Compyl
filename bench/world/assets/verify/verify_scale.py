#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Claim 2: scale verdicts against independent sizes.

Independent references (never the model file itself):
* ABO: the product listing's stated item dimensions (`listing_dims_m`, seller data), not the
  3dmodels.csv extents (those are computed from the same GLB, so agreement with them is by
  construction);
* Poly Haven / GSO: real-world sizes in `real_sizes.json` (one citation per row).

An asset is *truly mis-scaled* when its ingested size differs from the reference by more
than a factor 1.5 (largest extent, or height when the reference gives one). Counts false
`wrong_scale` (flagged, truly fine), missed (truly mis-scaled, verdict ok/borderline).

    FORMA_ASSET_LIB=... python3 verify_scale.py --out scale.json
"""
import argparse, json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    lib = os.environ["FORMA_ASSET_LIB"]
    lock = {e["id"]: e for e in json.load(open(os.path.join(HERE, "..", "assets.lock.json")))["entries"]}
    real = {k: v for k, v in json.load(open(os.path.join(HERE, "real_sizes.json"))).items() if not k.startswith("_")}
    rows = []
    for aid, e in sorted(lock.items()):
        if e["kind"] != "model":
            continue
        p = os.path.join(lib, aid + ".json")
        if not os.path.exists(p):
            continue
        r = json.load(open(p))
        ing = r["dims"]["aabb"]
        ref, cite = None, None
        if e["source"] == "abo" and e.get("listing_dims_m"):
            d = e["listing_dims_m"]
            vals = [v for v in (d.get("length"), d.get("width"), d.get("height")) if v]
            if len(vals) == 3:
                ref = {"max": max(vals), "height": None}  # listing "height" is often thickness/drop: max only
                cite = "ABO listing item_dimensions (seller-stated)"
        if aid in real:
            ref = {"max": real[aid]["max_m"], "height": real[aid].get("height_m")}
            if ref["max"] is None:
                ref["max"] = max(ing)  # height-only reference
            cite = real[aid]["cite"]
        if ref is None:
            continue
        rmax = max(ing) / ref["max"]
        rh = ing[2] / ref["height"] if ref.get("height") else None
        worst = max(abs(math.log(rmax)), abs(math.log(rh)) if rh else 0)
        rows.append({"id": aid, "source": e["source"], "category": e["category"],
                     "name": e["name"][:60], "ingested_m": ing, "ref": ref, "cite": cite,
                     "ratio_max": round(rmax, 3), "ratio_height": round(rh, 3) if rh else None,
                     "truly_misscaled": worst > math.log(1.5),
                     "verdict": r["scale"]["verdict"],
                     "factor": (r["scale"].get("likely_factor") or [None])[0],
                     "findings": [f["code"] for f in r["findings"]]})
    flagged = lambda x: x["verdict"] == "wrong_scale"
    res = {"n": len(rows), "by_source": {s: sum(x["source"] == s for x in rows) for s in ("abo", "polyhaven", "gso")},
           "truly_misscaled": sum(x["truly_misscaled"] for x in rows),
           "flagged_wrong_scale": sum(flagged(x) for x in rows),
           "true_positive": sum(flagged(x) and x["truly_misscaled"] for x in rows),
           "false_wrong_scale": [x["id"] for x in rows if flagged(x) and not x["truly_misscaled"]],
           "missed": [{k: x[k] for k in ("id", "name", "ingested_m", "ref", "ratio_max", "ratio_height", "verdict", "cite")}
                      for x in rows if x["truly_misscaled"] and not flagged(x)],
           "within_10pct_max": sum(abs(x["ratio_max"] - 1) <= 0.10 for x in rows),
           "rows": rows}
    json.dump(res, open(a.out, "w"), indent=1)
    print(json.dumps({k: v for k, v in res.items() if k != "rows"}, indent=1))


if __name__ == "__main__":
    main()
