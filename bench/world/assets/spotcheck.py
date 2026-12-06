#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Independent spot check of ingested assets in Blender.

For 30 assets picked by a fixed rule (every k-th id of the library, sorted, so all three
sources appear) this imports the published file with Blender's own importer and compares:

* dimensions: Blender's bounding box of the evaluated mesh objects, in the asset frame
  (the engine's recorded offset applied), against the engine's sidecar ``dims.aabb``;
* resting pose: Blender's rigid-body solver (Bullet, convex-hull shape, its own centre of
  mass) settles the asset from the engine's chosen rest orientation for 3 s; the pose
  agrees when both engines call it stable (tilt <= 2 deg) or both call it unstable.

Run with a Python that has ``bpy``::

    FORMA_ASSET_CACHE=... python spotcheck.py --out docs/world/evidence/assets/spotcheck
"""

import argparse
import csv
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "blender"))

from forma_bridge import assets as A  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--n", type=int, default=30)
    a = ap.parse_args()
    cache = os.environ.get("FORMA_ASSET_CACHE", os.path.expanduser("~/.cache/forma-assets"))
    lib = os.environ.get("FORMA_ASSET_LIB", os.path.join(cache, "library"))
    ids = sorted(f[:-5] for f in os.listdir(lib)
                 if f.endswith(".json") and f not in ("ingest_rows.json", "index.json"))
    step = max(1, len(ids) // a.n)
    pick = ids[::step][: a.n]
    os.makedirs(a.out, exist_ok=True)
    rows = []
    for aid in pick:
        rec = json.load(open(os.path.join(lib, aid + ".json")))
        path = os.path.join(cache, "models", aid, rec["main"])
        t0 = time.time()
        m = A.cmd_measure({"path": path, "up": rec["frame"]["up_from"],
                           "offset": rec["frame"]["offset"]})
        diff = max(abs(m["dims"][i] - rec["dims"]["aabb"][i]) for i in range(3))
        lo_diff = max(abs(m["lo"][i] - (-rec["dims"]["aabb"][i] / 2 if i < 2 else 0.0))
                      for i in range(3))
        # Engine's chosen rest pose for placement (same rule as place::rest_rotation).
        poses = rec["rest"]["poses"]
        default = poses[0]
        use = default
        if not (rec["rest"]["default_stable"] or default["settle_tilt_deg"] <= 10.0):
            use = max(poses[1:], key=lambda p: (p["drop_share"], p["name"]), default=default)
        engine_stable = use["settle_tilt_deg"] <= rec["rest"]["tol_deg"]
        s = A.cmd_settle({"path": path, "up": rec["frame"]["up_from"],
                          "offset": rec["frame"]["offset"], "quat": use["quat"],
                          "mass": max(rec["mass"]["value"], 0.01), "frames": 72})
        blender_stable = s["tilt_deg"] <= rec["rest"]["tol_deg"]
        rows.append({
            "id": aid, "source": rec["source"], "category": rec["category"],
            "engine_dims_m": rec["dims"]["aabb"], "blender_dims_m": [round(x, 6) for x in m["dims"]],
            "max_dim_diff_mm": round(diff * 1000, 4),
            "frame_origin_diff_mm": round(lo_diff * 1000, 4),
            "pose": use["name"], "engine_tilt_deg": use["settle_tilt_deg"],
            "blender_tilt_deg": round(s["tilt_deg"], 3),
            "engine_stable": engine_stable, "blender_stable": blender_stable,
            "pose_agrees": engine_stable == blender_stable,
            "seconds": round(time.time() - t0, 2),
        })
        print(aid, rows[-1]["max_dim_diff_mm"], engine_stable, blender_stable, file=sys.stderr)
    with open(os.path.join(a.out, "spotcheck.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    summary = {
        "n": len(rows),
        "max_dim_diff_mm": max(r["max_dim_diff_mm"] for r in rows),
        "dims_within_1mm": sum(r["max_dim_diff_mm"] <= 1.0 for r in rows),
        "max_frame_origin_diff_mm": max(r["frame_origin_diff_mm"] for r in rows),
        "pose_agree": sum(r["pose_agrees"] for r in rows),
        "engine_stable": sum(r["engine_stable"] for r in rows),
        "blender_stable": sum(r["blender_stable"] for r in rows),
        "disagreements": [r["id"] for r in rows if not r["pose_agrees"]],
    }
    with open(os.path.join(a.out, "spotcheck_summary.json"), "w") as f:
        json.dump(summary, f, indent=1)
    print(json.dumps(summary, indent=1))


if __name__ == "__main__":
    main()
