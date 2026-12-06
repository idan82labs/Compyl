"""Convert a track oracle 'pairs' DYNO1 file (T1-T2.dat) into verification pose records."""
import sys
import numpy as np
sys.path.insert(0, __file__.rsplit("/", 1)[0])
from records import fmt
TYPES = {"plane": 0, "sphere": 2, "capsule": 3, "ellipsoid": 4, "cylinder": 5, "box": 6, "mesh": 7}


def read(path):
    raw = open(path, "rb").read()
    nl = raw.index(b"\n")
    head = raw[:nl].decode().split()[1:]
    off = nl + 1
    out = {}
    for item in head:
        k, n = item.rsplit(":", 1)
        n = int(n)
        out[k] = np.frombuffer(raw[off:off + 8 * n], dtype="<f8")
        off += 8 * n
    return out


def main(path, out):
    name = path.rsplit("/", 1)[-1].split(".")[0]
    t1, t2 = (TYPES[x] for x in name.split("-"))
    f = read(path)
    if 7 in (t1, t2):
        raise SystemExit("mesh pairs not converted")
    n = len(f["xpos1"]) // 3
    lines = []
    for i in range(n):
        g = []
        for k, t in ((1, t1), (2, t2)):
            g.append(dict(t=t, size=f[f"size{k}"][3 * i:3 * i + 3].tolist(), pos=f[f"xpos{k}"][3 * i:3 * i + 3].tolist(),
                          mat=f[f"xmat{k}"][9 * i:9 * i + 9].tolist(), pts=[]))
        lines.append(fmt(g[0]) + " " + fmt(g[1]) + " 0.0")
    open(out, "w").write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
