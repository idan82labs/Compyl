"""Independent referee entry point.

  python verify_blend.py --blend X.blend --truth rig.truth.json --task task.json --out DIR [--label NAME]

Steps the .blend's frame range with scene.frame_set, reads Blender's EVALUATED data (skinned mesh
vertices, deform-bone matrices, object matrices) and writes DIR/metrics.json (+ overlay.npz used by
render/evidence.py). Verdict rule (stated up front, see README): a run FAILS if any applicable metric
FAILs, WARNs if any WARNs, else PASSes. The R3 §6 key-metric verdict and the R3 aggregate score are
reported alongside.
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np  # noqa: E402

from verifier import extract, metrics  # noqa: E402

VERSION = "wb-verifier 1.0"


def run(blend, truth_path, task_path, out, label=None):
    t0 = time.time()
    truth = json.load(open(truth_path))
    task = json.load(open(task_path))
    X = extract.extract(blend, truth, task)
    t1 = time.time()
    ms, overlay, series, info = metrics.evaluate(X, truth, task)
    from scenarios.specs import KEY_METRICS
    key = KEY_METRICS.get(task.get("scenario"))
    v_all, s_all = metrics.verdict(ms)
    v_key, s_key = metrics.verdict(ms, key) if key else (v_all, s_all)
    res = {
        "schema": "forma-world-bench/metrics@1", "verifier": VERSION, "label": label, "blend": os.path.abspath(blend),
        "instance": task.get("instance"), "scenario": task.get("scenario"),
        "verdict": v_all, "score_r3": s_all, "key_metrics": key, "key_verdict": v_key, "key_score_r3": s_key,
        "verdict_rule": "FAIL if any applicable metric FAILs; WARN if any WARNs; else PASS. key_verdict: same rule over "
                        "the R3 §6 key metrics of the scenario plus M13. score_r3 = prod(PASS 1, WARN 0.9, FAIL 0.5).",
        "info": info, "metrics": ms,
        "timing_s": {"extract": round(t1 - t0, 2), "metrics": round(time.time() - t1, 2)},
    }
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "metrics.json"), "w") as f:
        json.dump(res, f, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o))
    np.savez_compressed(os.path.join(out, "overlay.npz"), **overlay, **{"series_" + k: v for k, v in series.items()})
    return res


def summary(res):
    fails = [m for m in res["metrics"] if m["verdict"] == "FAIL"]
    warns = [m for m in res["metrics"] if m["verdict"] == "WARN"]
    lines = [f"VERIFY {res['instance']} [{res['label']}] -> {res['verdict']} (key {res['key_verdict']}, score {res['score_r3']})"]
    for m in fails + warns + [m for m in res["metrics"] if m["verdict"] in ("PASS", "N/A")]:
        fr = m["worst_frames"]
        lines.append(f"  {m['verdict']:4s} {m['id']:<18s} {('f%d-f%d' % tuple(fr)) if fr else '':>10s}  {m['message']}")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--blend", required=True)
    ap.add_argument("--truth", required=True)
    ap.add_argument("--task", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--label", default=None)
    a = ap.parse_args()
    res = run(a.blend, a.truth, a.task, a.out, a.label)
    print(summary(res))


if __name__ == "__main__":
    main()
