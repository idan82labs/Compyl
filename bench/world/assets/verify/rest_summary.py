#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Summarise rest_mujoco.py output against the engine's poses.  python rest_summary.py rest.json"""
import json, statistics, sys

R = [r for r in json.load(open(sys.argv[1])) if "error" not in r]
out = {"n": len(R), "errors": [r for r in json.load(open(sys.argv[1])) if "error" in r]}
dis = [r for r in R if r["engine_default_stable"] != r["mj_default_stable"]]
out["default_stable_agree"] = len(R) - len(dis)
out["default_disagree"] = [{"id": r["id"], "engine_stable": r["engine_default_stable"], "mujoco_tilt_deg": r["mj_default_tilt_deg"]} for r in dis]
same = sub = 0
missing_pose = []  # MuJoCo rests (>=5 % of drops) at an orientation the engine does not list
spurious = []      # engine pose with >= 10 % drop share that MuJoCo never reached
for r in R:
    eng = {k for k, v in r["engine_share"].items() if v >= 0.05}
    mj = set(r["mj_stable_set"])
    same += eng == mj
    if r["mj_share"].get("unmatched", 0) >= 0.05:
        missing_pose.append({"id": r["id"], "share": r["mj_share"]["unmatched"], "clusters": r["unmatched_clusters"]})
    for k, v in r["engine_share"].items():
        if v >= 0.10 and r["mj_share"].get(k, 0) == 0:
            spurious.append({"id": r["id"], "pose": k, "engine_share": v})
tv = [r["tv_distance"] for r in R]
out.update({"identical_stable_sets": same, "tv_median": statistics.median(tv), "tv_mean": round(sum(tv) / len(tv), 3),
            "assets_with_unlisted_rest": len(missing_pose), "unlisted": missing_pose,
            "engine_poses_share_ge_10pct_never_reached": spurious})
print(json.dumps(out, indent=1))
