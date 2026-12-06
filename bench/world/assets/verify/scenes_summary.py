#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Summarise verify_scenes.py output.  python scenes_summary.py scenes.json"""
import collections, json, sys

R = json.load(open(sys.argv[1]))
kind = lambda r: ("scatter" if r["name"].startswith("sc_") else "against" if "against" in r["how"] and "row=" not in r["how"]
                  else "row" if "row=" in r["how"] else "facing_near" if "facing" in r["how"] else "inside" if " inside " in r["how"]
                  else "centred" if "centred" in r["how"] else "on_shelf" if ".shelf" in r["how"] else "on_top")
out = {"items": len(R)}
pen = [max(r["pen_item_mm"], r["pen_wall_mm"], r["pen_floor_mm"]) for r in R]
out["pen_over_1mm"] = [{k: r[k] for k in ("scene", "name", "asset", "pen_item_mm", "pen_with", "pen_wall_mm", "pen_floor_mm")} for r, p in zip(R, pen) if p > 1.0]
out["max_pen_mm"] = max(pen)
out["unsupported"] = [{k: r[k] for k in ("scene", "name", "asset", "support_gap_mm", "rests_on", "tilt_deg", "how")} for r in R if not r["supported"]]
out["gap_over_3mm"] = sum((r["support_gap_mm"] or 0) > 3 for r in R)
out["in_door_zone"] = [(r["scene"], r["name"]) for r in R if r["in_door_zone"]]
out["tilt_over_5deg"] = sum(r["tilt_deg"] > 5 for r in R)
rel = collections.defaultdict(lambda: {"n": 0, "violations": 0})
viol = []
for r in R:
    x = r["rel"]
    checks = []
    if "against_gap_err_mm" in x:
        checks.append(("against_gap>5mm", x["against_gap_err_mm"] > 5))
        checks.append(("against_front>30deg", x["against_front_deg"] > 30))
    if "facing_deg" in x:
        checks.append(("facing>30deg", x["facing_deg"] > 30))
    if "near_gap_m" in x:
        checks.append(("near>max", x["near_gap_m"] > x["near_max_m"]))
    if "on_ok" in x:
        checks.append(("on/inside target not under it", not x["on_ok"]))
    if "centred_err_m" in x:
        checks.append(("centred>5cm", x["centred_err_m"] > 0.05))
    if "row_spacing_err_mm" in x:
        checks.append(("row_spacing>5mm", x["row_spacing_err_mm"] > 5))
        checks.append(("row_offaxis>2cm", x["row_offaxis_m"] > 0.02))
    for name, bad in checks:
        rel[name]["n"] += 1
        rel[name]["violations"] += bad
        if bad:
            viol.append({"check": name, "scene": r["scene"], "name": r["name"], "asset": r["asset"], "rel": x})
out["relations"] = dict(rel)
out["relation_violations"] = viol
out["by_kind_n"] = collections.Counter(kind(r) for r in R)
print(json.dumps({k: v for k, v in out.items() if k not in ("relation_violations",)}, indent=1))
json.dump(out, open(sys.argv[1].replace(".json", "_summary.json"), "w"), indent=1)
