#!/usr/bin/env python3
"""Round-trip gate for the Blender bridge command ``figure.create`` (figures track, T35).

    FORMA_BLENDER_PY=<venv>/bin/python bridge_roundtrip.py <exchange.json> <job_dir>

Starts the bridge worker (``blender/forma_bridge/worker.py``) with the job directory,
creates the figure from the engine's exchange file, saves a .blend, pulls it back with
``figure.pull``, and compares with the engine's data:

    vertex positions <= 1e-5 m, weights <= 1e-6, bone heads/tails <= 1e-6 m

Prints one JSON line with the measured maxima and PASS/FAIL. The exchange file must be
inside the job directory (the worker's jail).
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
    os.makedirs(job, exist_ok=True)
    rel = os.path.relpath(src, job)
    proc = subprocess.Popen([py, WORKER, "--job-dir", job], stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    try:
        ready = json.loads(proc.stdout.readline())
        assert ready.get("id") == "__ready__", ready
        made = call(proc, 1, "figure.create", {"path": rel, "name": "fig", "save": "fig.blend",
                                               "overwrite": True})
        call(proc, 2, "figure.pull", {"name": "fig", "out": "pull.json"})
        call(proc, 3, "shutdown", {})
    finally:
        try:
            proc.wait(timeout=60)
        except subprocess.TimeoutExpired:
            proc.kill()
    eng = json.load(open(src))
    back = json.load(open(os.path.join(job, "pull.json")))
    dv = max(math.dist(a, b) for a, b in zip(eng["vertices"], back["vertices"]))
    nv_ok = len(eng["vertices"]) == len(back["vertices"])
    faces_ok = eng["faces"] == back["faces"]
    ew = {(g, v): w for g, l in eng["weights"].items() for v, w in l}
    bw = {(g, v): w for g, l in back["weights"].items() for v, w in l}
    keys = set(ew) | set(bw)
    dw = max(abs(ew.get(k, 0.0) - bw.get(k, 0.0)) for k in keys)
    eb = {b["name"]: b for b in eng["bones"]}
    db = 0.0
    dz = 0.0
    parents_ok = True
    for b in back["bones"]:
        e = eb[b["name"]]
        db = max(db, math.dist(e["head"], b["head"]), math.dist(e["tail"], b["tail"]))
        dot = sum(x * y for x, y in zip(e["z_axis"], b["z_axis"]))
        dz = max(dz, math.degrees(math.acos(max(-1.0, min(1.0, dot)))))
        parents_ok &= e["parent"] == b["parent"]
    ok = nv_ok and faces_ok and parents_ok and len(back["bones"]) == len(eng["bones"]) \
        and dv <= 1e-5 and dw <= 1e-6 and db <= 1e-6
    print(json.dumps({"created": made, "max_vertex_m": dv, "max_weight": dw, "max_bone_m": db,
                      "max_roll_axis_deg": dz, "faces_equal": faces_ok, "parents_equal": parents_ok,
                      "result": "PASS" if ok else "FAIL"}))
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
