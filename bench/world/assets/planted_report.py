#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Scale-verdict recall on planted errors (`world assets planted` → `<cache>/planted.json`):
every asset whose own verdict is `ok` re-judged with geometry, parts and surface heights
scaled by a factor (unit errors and ×2, ×0.5); name, tags and listing kept. Per factor:
recall of `wrong_scale`, `suspect`, factors named and right; per category size (thin =
fewer than 5 assets); per evidence kind that fired.

    FORMA_ASSET_CACHE=... python planted_report.py --out docs/world/evidence/assets/scale/planted.json
"""
import argparse, collections, json, os

ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); a = ap.parse_args()
R = json.load(open(os.path.join(os.environ["FORMA_ASSET_CACHE"], "planted.json")))
per = collections.defaultdict(list)
for r in R:
    per[round(r["planted"], 4)].append(r)
ncat = collections.Counter(r["category"] for r in per[100.0])


def stats(rs):
    n = len(rs)
    named = [r for r in rs if r["factor"] is not None]
    return {"n": n, "wrong_scale": round(sum(r["verdict"] == "wrong_scale" for r in rs) / n, 3),
            "suspect": round(sum(r["verdict"] == "suspect" for r in rs) / n, 3),
            "factor_named": len(named), "factor_right": sum(bool(r["factor_right"]) for r in named)}


out = {"by_factor": {str(f): stats(rs) for f, rs in sorted(per.items())},
       "thin_categories": sorted(c for c, n in ncat.items() if n < 5),
       "by_category_size": {}, "evidence_firing": {}}
for name, sel in (("thin (<5 assets)", lambda r: ncat[r["category"]] < 5),
                  ("5-14 assets", lambda r: 5 <= ncat[r["category"]] < 15),
                  ("15+ assets", lambda r: ncat[r["category"]] >= 15)):
    out["by_category_size"][name] = {str(f): stats([r for r in rs if sel(r)]) for f, rs in sorted(per.items())
                                     if any(sel(r) for r in rs)}
for f, rs in sorted(per.items()):
    c = collections.Counter(k for r in rs if r["verdict"] == "wrong_scale" for k in set(r["kinds"]))
    out["evidence_firing"][str(f)] = dict(c)
named = [r for r in R if r["factor"] is not None]
out["factor_right_when_named"] = {"named": len(named), "right": sum(bool(r["factor_right"]) for r in named),
                                  "share": round(sum(bool(r["factor_right"]) for r in named) / len(named), 3)}
json.dump(out, open(a.out, "w"), indent=1)
print(json.dumps({k: out[k] for k in ("factor_right_when_named",)}), json.dumps(out["by_category_size"]["thin (<5 assets)"].get("100.0")))
