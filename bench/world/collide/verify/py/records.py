"""Pose records shared by the verification scripts (format of collide-verify's pose files)."""
import numpy as np


def parse(line):
    v = [float(x) for x in line.split()]
    k = 0
    def take(n):
        nonlocal k
        s = v[k:k + n]
        k += n
        return s
    def geo():
        t = int(take(1)[0]); size = take(3); pos = take(3); mat = take(9)
        n = int(take(1)[0]); flat = take(3 * n)
        return dict(t=t, size=size, pos=pos, mat=mat, pts=[flat[3*i:3*i+3] for i in range(n)])
    a = geo(); b = geo(); margin = take(1)[0]
    return a, b, margin


def fmt(g):
    s = [str(g["t"])] + [repr(float(x)) for x in list(g["size"]) + list(g["pos"]) + list(g["mat"])]
    s.append(str(len(g["pts"])))
    for p in g["pts"]:
        s += [repr(float(x)) for x in p]
    return " ".join(s)
