#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Replays the dry-run rooms on the current engine: the last `world` call of each
`<room>.calls.jsonl` (render dropped, `save` kept), then the referee (run separately with a
Blender Python) on the saved `.blend`. Shows what the stricter placement now refuses and
what the referee's new relation checks say.

    FORMA_ASSET_CACHE=... python replay.py --bin target/release/forma-world --out DIR
    <blender-python> ../referee.py --blend DIR/<room>/<room>.blend --brief <room>.json --out ...
"""

import argparse
import json
import os
import re
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
EVID = os.path.join(HERE, "..", "..", "..", "..", "docs", "world", "evidence", "assets", "room_trial")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    out = {}
    for room in ("office", "kitchen_diner", "workshop"):
        calls = [json.loads(l) for l in open(os.path.join(EVID, f"{room}.calls.jsonl"))]
        last = [c for c in calls if c["tool"] == "world"][-1]["text"]
        parts = [p.strip() for p in last.split(";")]
        parts = [p for p in parts if not p.startswith("render")]
        sess = os.path.abspath(os.path.join(a.out, room))
        subprocess.run(["rm", "-rf", sess])
        os.makedirs(sess, exist_ok=True)
        parts = [re.sub(r"^save \S+", f"save {room}.blend", p) for p in parts]
        text = "; ".join(parts)
        p = subprocess.run([a.bin, "world", text, "--session", sess], capture_output=True, text=True)
        lines = p.stdout.strip().splitlines()
        out[room] = {"statements": len(parts), "rc": p.returncode,
                     "refusals": [l.strip() for l in lines if " ERR " in l or l.strip().startswith("ERR")],
                     "reply_tail": lines[-4:]}
    json.dump(out, open(os.path.join(a.out, "replay.json"), "w"), indent=1)
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
