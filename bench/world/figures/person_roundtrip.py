#!/usr/bin/env python3
"""Round-trip gate for a whole person (``forma-figure/2``) through the Blender bridge.

    FORMA_BLENDER_PY=<venv>/bin/python person_roundtrip.py <person.json> <job_dir>

Creates the person with ``figure.create`` (body with region materials and baked maps,
eyes, mouth, garments, hair curves, expression keyframes), saves a .blend, then for every
pose samples the deformed body with ``figure.sample`` at the engine's check vertices and
compares (gate 1e-4 m: Blender's dual-quaternion deform in float32 against the engine's
f64 DQS). Also pulls the rest mesh back (vertices <= 1e-5 m). Prints one JSON line and
PASS/FAIL. The person file must be inside the job directory (the worker's jail).
"""
import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WORKER = os.path.normpath(os.path.join(HERE, "..", "..", "..", "blender", "forma_bridge", "worker.py"))


def call(proc, rid, cmd, args):
    proc.stdin.write(json.dumps({"id": rid, "cmd": cmd, "args": args}) + "\n")
    proc.stdin.flush()
    while True:
        line = proc.stdout.readline()
        if not line:
            raise RuntimeError("worker exited")
        msg = json.loads(line)
        if msg.get("id") == rid:
            if not msg.get("ok"):
                raise RuntimeError(f"{cmd}: {msg.get('error')}")
            return msg["data"]


def main():
    src, job = sys.argv[1], sys.argv[2]
    py = os.environ.get("FORMA_BLENDER_PY", sys.executable)
    rel = os.path.relpath(src, job)
    eng = json.load(open(src))
    proc = subprocess.Popen([py, WORKER, "--job-dir", job], stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    worst = {}
    try:
        ready = json.loads(proc.stdout.readline())
        assert ready.get("id") == "__ready__", ready
        made = call(proc, 1, "figure.create", {"path": rel, "name": "ann", "save": "ann.blend",
                                               "overwrite": True})
        rid = 2
        for pose in eng["poses"]:
            ids = [c[0] for c in pose["check"]]
            got = call(proc, rid, "figure.sample", {"name": "ann", "frame": pose["frame"],
                                                    "vertices": ids})
            rid += 1
            worst[pose["name"]] = max(math.dist(c[1], g) for c, g in zip(pose["check"], got["positions"]))
        call(proc, rid, "figure.pull", {"name": "ann", "out": "pull.json"})
        call(proc, rid + 1, "shutdown", {})
    finally:
        try:
            proc.wait(timeout=120)
        except subprocess.TimeoutExpired:
            proc.kill()
    back = json.load(open(os.path.join(job, "pull.json")))
    dv = max(math.dist(a, b) for a, b in zip(eng["vertices"], back["vertices"]))
    n_parts = len(eng.get("parts", []))
    ok = (dv <= 1e-5 and max(worst.values()) <= 1e-4 and len(made["parts"]) == n_parts
          and made["hair"] is not None and made["poses"] == len(eng["poses"]))
    print(json.dumps({"created": made, "rest_max_vertex_m": dv, "pose_max_m": worst,
                      "result": "PASS" if ok else "FAIL"}))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
