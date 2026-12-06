#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Claim 2 (frame/dims): every pinned model loaded with trimesh (not the engine's reader),
own glTF->Z-up conversion, axis-aligned extents compared with the sidecar `dims.aabb`.

    FORMA_ASSET_CACHE=... FORMA_ASSET_LIB=... python verify_dims.py --out dims.json"""
import argparse, json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vlib  # noqa

ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); a = ap.parse_args()
cache, lib = os.environ["FORMA_ASSET_CACHE"], os.environ["FORMA_ASSET_LIB"]
rows = []
for aid, e in sorted(vlib.lock().items()):
    if e["kind"] != "model":
        continue
    try:
        m, _ = vlib.normalise(vlib.load_source(cache, e))
        ext = m.extents.tolist()
    except Exception as x:  # noqa
        rows.append({"id": aid, "error": repr(x)[:120]}); continue
    r = json.load(open(os.path.join(lib, aid + ".json")))
    d = float(np.max(np.abs(np.array(ext) - np.array(r["dims"]["aabb"])))) * 1000
    rows.append({"id": aid, "trimesh_m": [round(x, 5) for x in ext], "engine_m": r["dims"]["aabb"], "max_diff_mm": round(d, 3)})
ok = [x for x in rows if "max_diff_mm" in x]
res = {"n": len(rows), "loaded": len(ok), "errors": [x for x in rows if "error" in x],
       "within_1mm": sum(x["max_diff_mm"] <= 1 for x in ok),
       "over_1mm": [x for x in ok if x["max_diff_mm"] > 1], "rows": rows}
json.dump(res, open(a.out, "w"), indent=1)
print(json.dumps({k: (v if k != "rows" else None) for k, v in res.items()}, indent=1)[:3000])
