"""Per-mesh comparison against the supersampled referee: pixels where one mesh covers ≥ `cov`
of the footprint (default 0.5), means of ours / referee and Cycles / referee.
usage: referee_ss_compare.py <prefix> [cov]   (<prefix>_ref.pfm, _frac.npy, _ours.pfm, _cyc.pfm)"""
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from compare_t36 import read_pfm  # noqa: E402

p = sys.argv[1]
cov = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5
ref, ours, cyc = read_pfm(p + "_ref.pfm"), read_pfm(p + "_ours.pfm"), read_pfm(p + "_cyc.pfm")
frac = np.load(p + "_frac.npy")
print(f"{'mesh':>5} {'px':>6} {'ref':>9} {'ours/ref':>9} {'cyc/ref':>9}")
for k in range(frac.shape[2] - 1):
    m = (frac[..., k] >= cov) & (ref[..., 0] >= 0)
    if m.sum() < 10:
        continue
    r = ref[m].mean()
    print(f"{k:5d} {m.sum():6d} {r:9.5f} {ours[m].mean() / r:9.4f} {cyc[m].mean() / r:9.4f}")
