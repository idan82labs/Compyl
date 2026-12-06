#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Mass estimate against published weights (ABO listings, n = 91), honestly split.

The density priors were written while the listing weights were in the lock, so the whole-set
numbers (median estimate/listing ratio, share within x2) are **tuned in-sample**. This script
adds a real split: the 91 items are halved by ``sha256(id)[0] % 2``; a per-category correction
(median listing/estimate ratio, categories with >= 2 items in the half, else 1) is fitted on
one half and applied to the other, both ways. What it shows is how much a correction learnt
from weights generalises; it does not make the priors themselves held out.

    FORMA_ASSET_LIB=... python mass_split.py --out docs/world/evidence/assets/ingest/mass_split.json
"""

import argparse
import collections
import hashlib
import json
import math
import os
import statistics


def stats(pairs):
    lr = [abs(math.log(e / l)) for e, l in pairs]
    return {"n": len(pairs),
            "median_ratio": round(statistics.median(e / l for e, l in pairs), 3),
            "within_x1_5": round(sum(x <= math.log(1.5) for x in lr) / len(lr), 3),
            "within_x2": round(sum(x <= math.log(2) for x in lr) / len(lr), 3)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    lib = os.environ["FORMA_ASSET_LIB"]
    rows = []
    for f in sorted(os.listdir(lib)):
        if not f.endswith(".json") or f in ("ingest_rows.json", "index.json", "front.json"):
            continue
        r = json.load(open(os.path.join(lib, f)))
        if r.get("listing_mass_kg") and r["mass"]["value"] > 0:
            rows.append((r["id"], r["category"], r["mass"]["value"], r["listing_mass_kg"]))
    half = lambda i: hashlib.sha256(i.encode()).digest()[0] % 2
    out = {"in_sample_all": stats([(e, l) for _, _, e, l in rows]),
           "note": "in-sample: the priors were tuned while the weights were available"}
    for k in (0, 1):
        train = [x for x in rows if half(x[0]) == k]
        test = [x for x in rows if half(x[0]) != k]
        by = collections.defaultdict(list)
        for _, c, e, l in train:
            by[c].append(l / e)
        corr = {c: statistics.median(v) for c, v in by.items() if len(v) >= 2}
        out[f"fit_on_half_{k}"] = {
            "test_raw": stats([(e, l) for _, _, e, l in test]),
            "test_corrected": stats([(e * corr.get(c, 1.0), l) for _, c, e, l in test]),
            "categories_corrected": len(corr),
        }
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    json.dump(out, open(a.out, "w"), indent=1)
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
