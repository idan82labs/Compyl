#!/usr/bin/env python3
"""Buttock girth of held-out figures on the verifier's `verify/measure_more.py` (unchanged), per sex.

    python3 -I buttock_referee.py <verify_dir> <holdout.json> <xchg_dir>
"""
import json, os, sys
import numpy as np
sys.path.insert(0, sys.argv[1])
import measure_more
rows = json.load(open(sys.argv[2])); xd = sys.argv[3]
res = {"female": {}, "male": {}}
for f in sorted(os.listdir(xd)):
    i = int(f[4:7]); r = rows[i]
    sex = "male" if r.get("sex", r.get("Gender", "")).lower().startswith("m") else "female"
    m = measure_more.measure(json.load(open(os.path.join(xd, f))), r["acromialheight"])
    for k, col in (("buttock", "buttockcircumference"), ("acromion_dz", None)):
        if k in m and m[k] is not None:
            v = m[k] if col is None else m[k] / r[col] - 1
            res[sex].setdefault(k, []).append(v)
for sex, d in res.items():
    for k, v in d.items():
        v = np.array(v); s = 100 if k == "buttock" else 100
        print(sex, k, len(v), "median %+.2f" % (s * np.median(v)), "p05 %+.2f p95 %+.2f" % (s*np.percentile(v,5), s*np.percentile(v,95)), "(% or cm)")
