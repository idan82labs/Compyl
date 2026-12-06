#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Minimal reproducer scenes for what static placement leaves to the physics core (`dyn`
track): every placed item of a ``place_bench.py`` run that still breaks a gate (drift from
the resolved pose > 5 mm, or back-to-wall gap error > 5 mm), as the shortest statement list
that rebuilds it — the room, the chain of supports it stands on, the statement itself.
Each reproducer is replayed in a fresh session and kept only if the gate still fails there.

    python dyn_repro.py --bin target/release/forma-world --bench DIR --out docs/world/evidence/assets/dyn_repro
"""

import argparse
import json
import os
import subprocess

GATE = 5e-3


def room_stmt(r):
    s = f"room {r['w']}x{r['d']}m h={r['h']}m"
    for d in r.get("doors", []):
        s += f" door={d['wall']}:{d['offset']}:{d['width']}"
    return s


def chain(items, name):
    by = {i["name"]: i for i in items}
    out, cur = [], by.get(name)
    while cur:
        out.append(cur)
        owner = (cur.get("support") or "floor").split(".")[0]
        cur = by.get(owner) if owner != "floor" else None
    return list(reversed(out))


def run(binary, session, text):
    p = subprocess.run([binary, "world", text, "--session", session], capture_output=True,
                       text=True)
    return p.stdout


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True)
    ap.add_argument("--bench", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    cases = []
    for sc in sorted(os.listdir(a.bench)):
        if not sc.startswith("scene_"):
            continue
        d = os.path.join(a.bench, sc)
        scene = json.load(open(os.path.join(d, "asset_scene.json")))
        checks = {c["name"]: c for c in json.load(open(os.path.join(d, "asset_scene_check.json")))}
        for it in scene["items"]:
            c = checks.get(it["name"])
            if not c:
                continue
            wall = c.get("wall_gap_err")
            if c["drift"] <= GATE and (wall is None or wall <= GATE):
                continue
            stmts = [room_stmt(scene["room"])]
            for x in chain(scene["items"], it["name"]):
                if x["how"] not in stmts:
                    stmts.append(x["how"])
            # Replay in a fresh session.
            sess = os.path.join(a.out, "_replay", f"{sc}_{it['name']}")
            subprocess.run(["rm", "-rf", sess])
            replies = [run(a.bin, sess, s) for s in stmts]
            run(a.bin, sess, "room check")
            chk = {x["name"]: x for x in json.load(open(os.path.join(sess, "asset_scene_check.json")))}
            r = chk.get(it["name"])
            reproduces = bool(r) and (r["drift"] > GATE or (r.get("wall_gap_err") or 0) > GATE)
            cases.append({
                "case": f"{sc}_{it['name']}", "asset": it["asset"], "statements": stmts,
                "bench": {"drift_mm": round(c["drift"] * 1000, 2),
                          "wall_gap_err_mm": round(wall * 1000, 2) if wall is not None else None,
                          "settled": c.get("settled")},
                "replay": {"drift_mm": round(r["drift"] * 1000, 2) if r else None,
                           "wall_gap_err_mm": round((r.get("wall_gap_err") or 0) * 1000, 2) if r else None,
                           "settled": r.get("settled") if r else None,
                           "last_reply": replies[-1].strip().splitlines()[-1:] if replies else []},
                "reproduces": reproduces,
            })
    subprocess.run(["rm", "-rf", os.path.join(a.out, "_replay")])
    json.dump(cases, open(os.path.join(a.out, "cases.json"), "w"), indent=1)
    print(json.dumps({"residual_items": len(cases),
                      "reproduce_in_fresh_session": sum(c["reproduces"] for c in cases)}, indent=1))


if __name__ == "__main__":
    main()
