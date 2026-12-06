#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Scale-verdict gate: precision and recall of ``wrong_scale`` and factor correctness on

* **A — the verifier's cases** (`verify/real_sizes.json`, ABO listing dimensions, and the
  cases judged on pictures in `docs/world/evidence/assets/VERIFY.md` §2): truly mis-scaled =
  more than ×1.5 off the reference; the 7 references the verifier itself set aside
  (cord-inclusive pendant listings, a box not a block, a pair, a barrier segment, a large
  croissant) are left out;
* **B — blind labels** (`docs/world/evidence/assets/scale/labels.json`, 152 assets by a fixed
  hash rule, labelled on scale-reference pictures before the new verdict was run on them).

A factor is right when the corrected size lies within ×1.3 of the reference (A with a
reference), or within ×1.5 of the labeller's approximate factor (B).

    FORMA_ASSET_LIB=... python scale_eval.py --out docs/world/evidence/assets/scale/gate.json
"""

import argparse
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
SET_ASIDE = {"abo_b07149t97d", "abo_b0719h3ktx", "abo_b0719h3lg2", "gso_2_of_jenga_classic_game",
             "ph_football", "ph_concrete_road_barrier", "ph_croissant"}
# Judged on pictures by the verifier (VERIFY.md §2): true unit errors among the old 20
# flags, plus two seen on the asset sheet; the other 17 old flags are false.
PICTURE_TRUE = {"ph_steel_frame_shelves_01", "ph_fir_sapling_medium", "ph_pine_sapling_medium",
                "ph_chinese_commode", "ph_othonna_cerarioides"}
PICTURE_FALSE = {"abo_b0714qgrsl", "ph_bananas", "ph_brass_candleholders", "ph_compost_bags",
                 "ph_gate_latch_01", "ph_industrial_caged_sconce", "ph_lateral_sea_marker",
                 "ph_modular_airduct_rectangular_01", "ph_modular_chainlink_fence",
                 "ph_office_notepads", "ph_overhead_crane", "ph_postcard_set_01",
                 "ph_rollershutter_window_01", "ph_rubber_boots", "ph_security_light",
                 "ph_standing_chalkboard_01", "ph_tea_set_01"}


OVERRIDE = {}


def rec(lib, aid):
    r = json.load(open(os.path.join(lib, aid + ".json")))
    if aid in OVERRIDE:
        r["scale"] = OVERRIDE[aid]
    return r


def score(rows):
    tp = sum(r["truth"] and r["flag"] for r in rows)
    fp = sum((not r["truth"]) and r["flag"] for r in rows)
    fn = sum(r["truth"] and not r["flag"] for r in rows)
    named = [r for r in rows if r["flag"] and r.get("factor") is not None and r.get("factor_right") is not None]
    return {"n": len(rows), "positives": sum(r["truth"] for r in rows), "flagged": tp + fp,
            "tp": tp, "fp": fp, "fn": fn,
            "precision": round(tp / (tp + fp), 3) if tp + fp else None,
            "recall": round(tp / (tp + fn), 3) if tp + fn else None,
            "factor_named_checkable": len(named),
            "factor_right": sum(r["factor_right"] for r in named),
            "false_flags": [r["id"] for r in rows if r["flag"] and not r["truth"]],
            "missed": [r["id"] for r in rows if r["truth"] and not r["flag"]],
            "suspect": [r["id"] for r in rows if r["verdict"] == "suspect"]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--verdicts", help="scale.json from `world assets rescale` (else the sidecars)")
    ap.add_argument("--labels", default=os.path.join(HERE, "..", "..", "..", "docs", "world",
                                                     "evidence", "assets", "scale", "labels.json"))
    a = ap.parse_args()
    lib = os.environ["FORMA_ASSET_LIB"]
    if a.verdicts:
        OVERRIDE.update(json.load(open(a.verdicts)))
    lock = {e["id"]: e for e in json.load(open(os.path.join(HERE, "assets.lock.json")))["entries"]}
    real = {k: v for k, v in json.load(open(os.path.join(HERE, "verify", "real_sizes.json"))).items()
            if not k.startswith("_")}
    rows_a = []
    for aid, e in sorted(lock.items()):
        if e["kind"] != "model" or aid in SET_ASIDE:
            continue
        r = rec(lib, aid)
        ing = r["dims"]["aabb"]
        ref = None
        if e["source"] == "abo" and e.get("listing_dims_m"):
            d = e["listing_dims_m"]
            vals = [v for v in (d.get("length"), d.get("width"), d.get("height")) if v]
            if len(vals) == 3:
                ref = {"max": max(vals), "height": None}
        if aid in real:
            ref = {"max": real[aid]["max_m"] or max(ing), "height": real[aid].get("height_m")}
        truth = None
        if ref is not None:
            rmax = max(ing) / ref["max"]
            rh = ing[2] / ref["height"] if ref.get("height") else None
            truth = max(abs(math.log(rmax)), abs(math.log(rh)) if rh else 0) > math.log(1.5)
        if aid in PICTURE_TRUE:
            truth = True
        if aid in PICTURE_FALSE:
            truth = False
        if truth is None:
            continue
        v = r["scale"]
        f = (v.get("likely_factor") or [None])[0]
        right = None
        if f is not None and ref is not None:
            right = abs(math.log(max(ing) * f / ref["max"])) <= math.log(1.3)
        rows_a.append({"id": aid, "truth": truth, "verdict": v["verdict"],
                       "flag": v["verdict"] == "wrong_scale", "factor": f, "factor_right": right,
                       "set": v.get("set"), "ref": ref})
    labels = json.load(open(a.labels))["labels"]
    rows_b = []
    for l in labels:
        r = rec(lib, l["id"])
        v = r["scale"]
        f = (v.get("likely_factor") or [None])[0]
        truth = l["label"] == "wrong_scale"
        right = None
        if f is not None and truth:
            want = 1.0 / l["approx_factor_off"] if l["direction"] == "too_big" else l["approx_factor_off"]
            right = abs(math.log(f / want)) <= math.log(1.5)
        rows_b.append({"id": l["id"], "truth": truth, "verdict": v["verdict"],
                       "flag": v["verdict"] == "wrong_scale", "factor": f, "factor_right": right,
                       "set": v.get("set"), "confidence": l["confidence"]})
    out = {"A_verifier_cases": score(rows_a), "B_blind_labels": score(rows_b),
           "gate": "precision >= 0.9 and recall >= 0.9 for wrong_scale; factor right >= 0.9 when named",
           "rows_A": rows_a, "rows_B": rows_b}
    json.dump(out, open(a.out, "w"), indent=1)
    print(json.dumps({k: v for k, v in out.items() if not k.startswith("rows")}, indent=1))


if __name__ == "__main__":
    main()
