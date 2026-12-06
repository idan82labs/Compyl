"""Equal-error time for a T36 run of dense-bench run.sh-style outputs (ours `two`, Cycles):
16-spp errors against each renderer's 1024-spp converged image, the systematic difference
between the two converged images, and the time each renderer needs to reach Cycles' 16-spp error
(error² = σ²/n + bias² + reference noise²).
usage: equal_error.py <t36_dir>"""
import json
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from compare_t36 import read_pfm  # noqa: E402

d = sys.argv[1]
for s in ["machine", "warehouse", "street"]:
    o16 = read_pfm(f"{d}/img/{s}_two.pfm")
    c16 = read_pfm(f"{d}/img/{s}_cycles.pfm")
    oref = read_pfm(f"{d}/img/{s}_two_ref.pfm")
    cref = read_pfm(f"{d}/img/{s}_cycles_ref.pfm")
    o = json.loads(open(f"{d}/res_ours_{s}.jsonl").read().strip().splitlines()[-1])
    c = json.loads(open(f"{d}/res_cycles_{s}.jsonl").read().strip().splitlines()[-1])
    m = cref.mean()
    rel = lambda a, b: np.sqrt(np.mean((a - b) ** 2)) / m  # noqa: E731
    so, sc = o["noise_rel"] * 4, c["noise_rel"] * 4  # per-sample relative noise (from 2 seeds)
    nref_o, nref_c = so / 32, sc / 32
    sys_rms = np.sqrt(max(rel(oref, cref) ** 2 - nref_o**2 - nref_c**2, 0))
    c_build = c["first_render_ms"] - c["ms_per_spp"]
    t_c = c_build + 16 * c["ms_per_spp"]
    out = [f"{s}: converged mean ours/Cycles {oref.mean() / cref.mean():.4f}, systematic RMS {sys_rms:.4f}"]
    for name, ref, nref, bias in [("Cycles ref", cref, nref_c, sys_rms), ("own refs", None, 0, 0)]:
        if ref is None:
            target2 = rel(c16, cref) ** 2 - nref_c**2
            floor2 = nref_o**2
        else:
            target2 = rel(c16, ref) ** 2 - nref**2
            floor2 = bias**2
        if target2 <= floor2:
            out.append(f"  vs {name}: ours cannot reach Cycles' 16-spp error")
            continue
        n = so**2 / (target2 - floor2)
        t_o = o["build_ms"] + n * o["ms_per_spp"]
        out.append(f"  vs {name}: ours needs {n:.1f} spp → {t_o:.0f} ms vs Cycles {t_c:.0f} ms = {t_c / t_o:.2f}×")
    print("\n".join(out))
