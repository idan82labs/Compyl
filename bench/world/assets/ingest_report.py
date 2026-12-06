#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Ingest evidence: one row per pinned model (scale verdict, watertightness, how volume and
mass were obtained, resting poses, surfaces, containers, time) and a summary, including
the engine's mass against published product weights (ABO listings; not used by ingest).

    FORMA_ASSET_CACHE=... python ingest_report.py --out docs/world/evidence/assets/ingest
"""

import argparse
import collections
import csv
import json
import math
import os
import statistics

HERE = os.path.dirname(os.path.abspath(__file__))


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(p * len(xs)))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    cache = os.environ.get("FORMA_ASSET_CACHE", os.path.expanduser("~/.cache/forma-assets"))
    lib = os.environ.get("FORMA_ASSET_LIB", os.path.join(cache, "library"))
    os.makedirs(a.out, exist_ok=True)
    lock = json.load(open(os.path.join(HERE, "assets.lock.json")))["entries"]
    rows_in = {r["id"]: r for r in json.load(open(os.path.join(lib, "ingest_rows.json")))}
    out = []
    for e in lock:
        if e["kind"] != "model":
            continue
        r = json.load(open(os.path.join(lib, e["id"] + ".json")))
        row = rows_in.get(e["id"], {})
        out.append({
            "id": r["id"], "source": r["source"], "category": r["category"],
            "scale": r["scale"]["verdict"], "scale_factor": (r["scale"].get("likely_factor") or [""])[0],
            "source_dims_diff_mm": r["dims"].get("source_dims_diff_mm"),
            "tris": r["mesh"]["tris"], "watertight": r["mesh"]["watertight"],
            "mesh_cause": r["mesh"].get("cause") or "",
            "volume_how": r["volume"]["how"], "volume_l": round(r["volume"]["value"] * 1000, 3),
            "volume_err_l": round(r["volume"]["err"] * 1000, 3),
            "mass_kg": r["mass"]["value"], "listing_mass_kg": r.get("listing_mass_kg"),
            "default_stable": r["rest"]["default_stable"],
            "default_tilt_deg": r["rest"]["poses"][0]["settle_tilt_deg"],
            "poses": len(r["rest"]["poses"]),
            "surfaces": " ".join(s["name"] for s in r["surfaces"]),
            "containers_l": " ".join(str(c["capacity_l"]) for c in r["containers"]),
            "grasp": " ".join(g["kind"] for g in r["grasp"]),
            "collision": f'{r["collision"]["kind"]}:{len(r["collision"]["parts"])}',
            "collision_out_mm": round(r["collision"]["out_err"] * 1000, 2),
            "collision_in_mm": round(r["collision"]["in_err"] * 1000, 2),
            "lod1_tris": r["lods"][0]["tris"] if r["lods"] else "",
            "lod1_max_err_mm": round(r["lods"][0]["max_err"] * 1000, 2) if r["lods"] else "",
            "findings": " ".join(f["code"] for f in r["findings"]),
            "ms": round(row.get("ms", 0.0), 1), "cached": row.get("cached"),
        })
    with open(os.path.join(a.out, "ingest_table.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0]))
        w.writeheader()
        w.writerows(out)
    ms = [r["ms"] for r in out if not r["cached"]]
    ratios = [r["mass_kg"] / r["listing_mass_kg"] for r in out
              if r["listing_mass_kg"] and r["mass_kg"] > 0]
    lr = [abs(math.log(x)) for x in ratios]
    sd = [r["source_dims_diff_mm"] for r in out if r["source_dims_diff_mm"] is not None]
    bytes_by_kind = collections.Counter()
    for e in lock:
        bytes_by_kind[e["kind"]] += sum(f["size"] for f in e["files"])
    summary = {
        "models": len(out),
        "categories": len({r["category"] for r in out}),
        "by_source": dict(collections.Counter(r["source"] for r in out)),
        "scale_verdicts": dict(collections.Counter(r["scale"] for r in out)),
        "watertight": sum(r["watertight"] for r in out),
        "volume_how": dict(collections.Counter(r["volume_how"] for r in out)),
        "default_stable": sum(r["default_stable"] for r in out),
        "default_tilt_le_10deg": sum(r["default_tilt_deg"] <= 10 for r in out),
        "with_surfaces": sum(bool(r["surfaces"]) for r in out),
        "with_containers": sum(bool(r["containers_l"]) for r in out),
        "with_grasp": sum(bool(r["grasp"]) for r in out),
        "ms_per_asset": {"n_measured": len(ms), "median": statistics.median(ms) if ms else None,
                         "p95": pct(ms, 0.95) if ms else None, "max": max(ms) if ms else None},
        "mass_vs_listing": {
            "n": len(ratios),
            "median_ratio": round(statistics.median(ratios), 3) if ratios else None,
            "within_x1_5": round(sum(x <= math.log(1.5) for x in lr) / len(lr), 3) if lr else None,
            "within_x2": round(sum(x <= math.log(2) for x in lr) / len(lr), 3) if lr else None,
        },
        "source_dims": {"n": len(sd), "within_1mm": sum(x <= 1.0 for x in sd),
                        "max_mm": max(sd) if sd else None,
                        "over_5pct": [r["id"] for r in out if "SOURCE_DIMS_DISAGREE" in r["findings"]]},
        "bytes": dict(bytes_by_kind), "bytes_total": sum(bytes_by_kind.values()),
        "pinned": dict(collections.Counter(e["kind"] for e in lock)),
    }
    json.dump(summary, open(os.path.join(a.out, "ingest_summary.json"), "w"), indent=1)
    print(json.dumps(summary, indent=1))


if __name__ == "__main__":
    main()
