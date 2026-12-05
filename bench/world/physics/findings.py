"""Engine findings: collects the minimal-repro outputs into results/findings.json.

Usage: python findings.py RAW_DIR
Expects RAW_DIR/repro_sleep.jsonl, repro_graze.jsonl, diag_ensemble_*.jsonl (see run_all.sh).
"""

from __future__ import annotations

import sys
from pathlib import Path

from common import RESULTS, load_jsonl, write_json


def main(raw):
    raw = Path(raw)
    sleep = load_jsonl(raw / "repro_sleep.jsonl")
    graze = load_jsonl(raw / "repro_graze.jsonl")
    ens = {p.stem.split("_")[-1]: load_jsonl(p) for p in sorted(raw.glob("diag_ensemble_*.jsonl"))}
    out = {
        "F1_sleep_freezes_nonequilibrium_pose": {
            "repro": "target/release/examples/bench_physics repro-sleep --out /dev/stdout",
            "what": "box w 0.2 h 0.4 on a floor released past its critical tilt; with sleeping on (production default) "
            "it is put to sleep mid-topple and settle() answers 'rests'",
            "rows": sleep,
            "frozen_cases": [r["delta_deg"] for r in sleep if r["sleep_on"]["final_tilt_deg"] < 80 and r["sleep_off"]["final_tilt_deg"] > 80],
        },
        "F2_phantom_grazing_contact": {
            "repro": "target/release/examples/bench_physics repro-graze --out /dev/stdout",
            "what": "sphere r 0.03 falls past a static box edge with a horizontal gap (no geometric contact); "
            "accurate profile imparts large horizontal velocity for gaps <= 2 mm",
            "rows": graze,
        },
        "F3_fast_profile_collapses_stable_stacks": {
            "repro": "target/release/examples/bench_physics diag-ensemble --family 1 --seed 43 --out /dev/stdout",
            "what": "the stable() ensemble settles with SimProfile::fast(); with NO perturbation the fast profile alone makes "
            "clear-cut stable 4-box stacks (static margins >= 16 mm, MuJoCo moves < 0.5 mm) slide or topple, while "
            "accurate and stiff_stack say rests",
            "by_seed": {
                s: [
                    {k: d[k] for k in ("run", "profile", "perturb") if k in d}
                    | {"bodies": {b["body"]: b.get("verdict") or b.get("majority") for b in d["bodies"]}}
                    for d in rows
                ]
                for s, rows in ens.items()
            },
        },
    }
    write_json(RESULTS / "findings.json", out)
    print("F1 frozen at deltas:", out["F1_sleep_freezes_nonequilibrium_pose"]["frozen_cases"])


if __name__ == "__main__":
    main(sys.argv[1])
