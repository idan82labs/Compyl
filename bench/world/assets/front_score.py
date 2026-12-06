#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Scores the front-direction finders (v1 shape-only, v2 shape + function cues) of
`world assets front` (<cache>/front.json) against picture labels (front_labels.py).

v2 answers a direction with a confidence (high / low) or `none`; a low-confidence answer
is a flag ("unsure"), so v2 is also scored on its confident answers only.

    python front_score.py --front <cache>/front.json --labels L1.json [L2.json] --out S.json
"""

import argparse
import json
import re


def parse(f):
    m = re.search(r"v2 (\S+) (\S+)", f["how"])
    return f["dir"], m.group(1), m.group(2)


def score(rows):
    n = len(rows)
    out = {"n": n}
    for k in ("v1", "v2"):
        out[k + "_exact"] = sum(r[k] == r["label"] for r in rows)
    wf = [r for r in rows if r["label"] != "none"]
    nf = [r for r in rows if r["label"] == "none"]
    out["with_front"] = {"n": len(wf), "v1_right": sum(r["v1"] == r["label"] for r in wf),
                         "v2_right": sum(r["v2"] == r["label"] for r in wf),
                         "v2_opposite": sum(r["v2"] == "-+"["+-".index(r["label"][0])] + r["label"][1]
                                            for r in wf)}
    out["no_front"] = {"n": len(nf), "v1_none": sum(r["v1"] == "none" for r in nf),
                       "v2_none": sum(r["v2"] == "none" for r in nf)}
    hi = [r for r in rows if r["conf"] == "high"]
    out["v2_high_conf"] = {"n": len(hi), "right": sum(r["v2"] == r["label"] for r in hi)}
    lo = [r for r in rows if r["conf"] == "low"]
    out["v2_flagged_low"] = {"n": len(lo), "right": sum(r["v2"] == r["label"] for r in lo)}
    # A direction stated with high confidence that is wrong (the harmful case).
    out["v2_confident_wrong_direction"] = sum(r["conf"] == "high" and r["v2"] != "none"
                                              and r["v2"] != r["label"] for r in rows)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--front", required=True)
    ap.add_argument("--labels", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    fr = json.load(open(a.front))
    res = {}
    allrows = []
    for path in a.labels:
        rows = []
        for l in json.load(open(path))["labels"]:
            v1, v2, conf = parse(fr[l["id"]])
            rows.append({"id": l["id"], "label": l["front"], "label_conf": l["confidence"],
                         "v1": v1, "v2": v2, "conf": conf, "how": fr[l["id"]]["how"]})
        res[path.split("/")[-1]] = score(rows)
        allrows += rows
    res["all"] = score(allrows)
    res["rows"] = allrows
    json.dump(res, open(a.out, "w"), indent=1)
    print(json.dumps({k: v for k, v in res.items() if k != "rows"}, indent=1))


if __name__ == "__main__":
    main()
