"""Per-frame animation cost in Cycles, two ways in one process, frames alternating:
in blocks (argv[3] = "ab" or "ba"): (a) as cycles_dense.py times it (set matrices + render with EXR write + reload + pixel read-back),
(b) set matrices + render without writing a file.
usage: cycles_anim_split.py <export_dir> [frames]"""
import os
import sys
import time

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
import cycles_dense as cd  # noqa: E402

exp = sys.argv[1]
frames = int(sys.argv[2]) if len(sys.argv) > 2 else 20
sc, W, H, dense, holders, statics, movers, anim = cd.build(exp)
cd.settings(sc, 1, 4, 3, 4)
tmp = os.path.join(os.getcwd(), f"split_{os.getpid()}.exr")
bpy.ops.render.render(write_still=False)
order = sys.argv[3] if len(sys.argv) > 3 else "ab"
a, b = [], []
for blk in order:
    for f in range(min(frames, len(anim))):
        t = time.time()
        for k, ob in enumerate(movers):
            ob.matrix_world = cd.matrix(anim[f, k])
        if blk == "a":
            cd.render(sc, tmp, W, H)
            a.append(time.time() - t)
        else:
            bpy.ops.render.render(write_still=False)
            b.append(time.time() - t)
print(f"frames {len(a)}+{len(b)}: cycles_dense-style {1e3 * sum(a) / len(a):.1f} ms, render-only {1e3 * sum(b) / len(b):.1f} ms, loadavg {open('/proc/loadavg').read().split()[0]}")
