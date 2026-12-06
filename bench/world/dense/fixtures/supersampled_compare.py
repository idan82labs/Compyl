"""Compare ours and Cycles (480×270) with a 4×-resolution pixel-centre referee box-averaged 4×4.

usage: supersampled_compare.py <export_4x> <ref_4x_prefix> <ours.pfm> <cycles.pfm>
"""
import json
import sys

import numpy as np


def pfm(p):
    with open(p, "rb") as f:
        f.readline()
        w, h = map(int, f.readline().split())
        s = float(f.readline())
        a = np.frombuffer(f.read(), dtype="<f4").reshape(h, w, 3)
    return (a[::-1] if s < 0 else a).astype(np.float64)


exp, ref, ours, cyc = sys.argv[1:5]
R = pfm(ref + "_ref.pfm")
cls4 = np.load(ref + "_cls.npy")
o, c = pfm(ours), pfm(cyc)
if np.mean((o - c[::-1]) ** 2) < np.mean((o - c) ** 2):
    c = c[::-1]
H, W = o.shape[:2]
Rd = np.nan_to_num(R).reshape(H, 4, W, 4, 3).mean(axis=(1, 3))
if np.mean((o - Rd[::-1]) ** 2) < np.mean((o - Rd) ** 2):
    Rd, cls4 = Rd[::-1], cls4[::-1]
names = [m["name"].rstrip("0123") for m in json.load(open(exp + "/scene.json"))["meshes"]]
c4 = cls4.reshape(H, 4, W, 4)
same = (c4 == c4[:, 0:1, :, 0:1]).all(axis=(1, 3))
k = c4[:, 0, :, 0]
for name in ["floor", "crate", "rack", "bin", "bolt"]:
    m = same & np.isin(k, [i for i, n in enumerate(names) if n == name])
    if m.sum() == 0:
        continue
    r = Rd[m].mean()
    print(f"{name}: {m.sum()} px  ours/ref {o[m].mean() / r:.4f}  Cycles/ref {c[m].mean() / r:.4f}")
