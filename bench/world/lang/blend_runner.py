"""Runs reference Blender scripts on a .blend and dumps each result (bpy module, Blender 5.x).

usage: python blend_runner.py BASE.blend JOBS.json OUTDIR
JOBS.json: [{"id": ..., "script": "<python source>"}]. For every job: reopen BASE.blend, run
the script (a reference solution written for this benchmark, not agent output), dump the
scene to OUTDIR/<id>.json with dump_blend.dump.
"""
import json
import os
import sys
import time

import bpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dump_blend import dump  # noqa: E402

base, jobs, out = sys.argv[1], json.load(open(sys.argv[2])), sys.argv[3]
os.makedirs(out, exist_ok=True)
times = {}
for j in jobs:
    bpy.ops.wm.open_mainfile(filepath=base)
    t0 = time.time()
    try:
        exec(compile(j["script"], j["id"], "exec"), {"__name__": "__ref__"})
        err = None
    except Exception as e:  # recorded as a failed solution
        err = repr(e)
    times[j["id"]] = (time.time() - t0, err)
    json.dump(dump(), open(os.path.join(out, j["id"] + ".json"), "w"))
json.dump(times, open(os.path.join(out, "_times.json"), "w"))
print(f"ran {len(jobs)} jobs")
