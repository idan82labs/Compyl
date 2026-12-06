"""Compare ours and Cycles against the referee (referee_direct.py) per object class, on
interior pixels (3×3 neighbourhood hits the same mesh, so pixel-area averages equal the
pixel-centre value up to shading variation).
usage: referee_compare.py <prefix>   (reads <prefix>_ref.pfm, _cls.npy, _ours.pfm, _cyc.pfm)"""
import sys

import numpy as np


def read_pfm(path):
    with open(path, "rb") as f:
        assert f.readline().strip() == b"PF"
        w, h = map(int, f.readline().split())
        s = float(f.readline())
        d = np.fromfile(f, dtype="<f4" if s < 0 else ">f4")
    return d.reshape(h, w, 3).astype(np.float64)


p = sys.argv[1]
ref = read_pfm(p + "_ref.pfm")
cls = np.load(p + "_cls.npy")
ours = read_pfm(p + "_ours.pfm")
cyc = read_pfm(p + "_cyc.pfm")
# The referee writes bottom-up PFM (standard); pick the orientation of each image that matches.
def orient(x):
    if "--noflip" in sys.argv:
        return x, False
    a = np.nanmean(np.abs(x - ref[...] ))
    b = np.nanmean(np.abs(x[::-1] - ref))
    return (x, False) if a <= b else (x[::-1], True)
ours, fo = orient(ours)
cyc, fc = orient(cyc)
cls_img = cls[::-1]  # same row order as ref (bottom-up file read as-is)
H, W = cls.shape
c = cls_img
inner = np.zeros_like(c, dtype=bool)
inner[1:-1, 1:-1] = True
for dy in (-1, 0, 1):
    for dx in (-1, 0, 1):
        inner[1:-1, 1:-1] &= c[1 + dy:H - 1 + dy, 1 + dx:W - 1 + dx] == c[1:-1, 1:-1]
names = {-1: "background", 0: "floor", 1: "racks", 2: "bins", 3: "bolt0", 4: "bolt1",
         5: "bolt2", 6: "bolt3", 7: "crates"}
print(f"flipped: ours {fo}, cycles {fc}; interior pixels {inner.sum()} of {H * W}")
print(f"{'class':10} {'px':>6} {'ref mean':>9} {'ours/ref':>9} {'cyc/ref':>9} {'ours≈ref':>9} {'cyc≈ref':>9}")
for k in sorted(names):
    m = inner & (c == k)
    if m.sum() < 20:
        continue
    r = ref[m].mean()
    o = ours[m].mean()
    y = cyc[m].mean()
    lr = ref[m].mean(axis=1)
    close = lambda x: np.mean(np.abs(x[m].mean(axis=1) - lr) <= 0.05 * np.maximum(lr, 0.02))  # noqa
    print(f"{names[k]:10} {m.sum():6d} {r:9.4f} {o / r if r else float('nan'):9.4f} {y / r if r else float('nan'):9.4f} {100 * close(ours):8.1f}% {100 * close(cyc):8.1f}%")
