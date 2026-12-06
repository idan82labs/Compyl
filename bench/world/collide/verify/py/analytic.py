"""Claim 3: transcribed analytic colliders vs MuJoCo 4.1, bit for bit, near feature switches.

    python -I analytic.py gen N SEED OUT.poses     N poses per pair type
    python -I analytic.py compare MJ_PREFIX OURS   (MJ_PREFIX from mjpose.py; OURS from
                                                   `collide-verify narrow MJ_PREFIX.poses`)

Regimes: random; near-parallel (relative rotation 1e-9..1e-2 rad about a random axis from an
axis-aligned start, including about the face normal only); edge-on (45 deg about one axis, then a
small tilt); capsule axes near the 0.006 deg parallel threshold (1e-5..1e-3 rad); plane-touching
boxes/cylinders tilted 1e-9..1e-3 rad; random margins (0 or up to 30 % of the size).
"""
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from records import fmt  # noqa: E402

PAIRS = [(0, 2), (0, 3), (0, 4), (0, 5), (0, 6), (2, 2), (2, 3), (2, 5), (2, 6), (3, 3), (3, 6), (6, 6)]
NAMES = {0: "plane", 2: "sphere", 3: "capsule", 4: "ellipsoid", 5: "cylinder", 6: "box"}


def q2m(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def rot(axis, ang):
    axis = np.asarray(axis, float)
    axis /= np.linalg.norm(axis)
    return q2m(np.array([np.cos(ang / 2), *(np.sin(ang / 2) * axis)]))


def size(t, rng):
    u = lambda: rng.uniform(0.05, 0.5)  # noqa: E731
    return {0: [0, 0, 1], 2: [u(), 0, 0], 3: [u(), u(), 0], 5: [u(), u(), 0]}.get(t, [u(), u(), u()])


def rb(t, s):
    return {0: 0, 2: s[0], 3: s[0] + s[1], 5: float(np.hypot(s[0], s[1]))}.get(t, float(np.linalg.norm(s)))


def gen(n, seed, out):
    rng = np.random.default_rng(seed)
    lines, regs = [], []
    for t1, t2 in PAIRS:
        for _ in range(n):
            reg = ["random", "nearpar", "edge", "capthr", "tilt"][int(rng.integers(0, 5))]
            s1, s2 = size(t1, rng), size(t2, rng)
            m1 = q2m(rng.normal(size=4)) if reg == "random" else np.eye(3)
            if reg == "random":
                m2 = q2m(rng.normal(size=4))
            elif reg == "nearpar":
                ax = rng.normal(size=3) if rng.uniform() < 0.5 else [0, 0, 1]
                m2 = rot(ax, 10 ** rng.uniform(-9, -2))
            elif reg == "edge":
                k = int(rng.integers(0, 3))
                e = np.eye(3)[k]
                m2 = rot(e, np.pi / 4) @ rot(rng.normal(size=3), 10 ** rng.uniform(-9, -2))
                if rng.uniform() < 0.5:
                    m2 = rot(np.eye(3)[(k + 1) % 3], np.pi / 4) @ m2
            elif reg == "capthr":
                # 0.006 deg = 1.05e-4 rad
                m2 = rot(rng.normal(size=3), 1.0472e-4 * (1 + rng.uniform(-0.05, 0.05)) if rng.uniform() < 0.6 else 10 ** rng.uniform(-6, -2))
            else:
                m2 = rot(rng.normal(size=3), 10 ** rng.uniform(-9, -3))
            base = q2m(rng.normal(size=4)) if rng.uniform() < 0.5 else np.eye(3)
            m1, m2 = base @ m1, base @ m2
            r1, r2 = rb(t1, s1), rb(t2, s2)
            p1 = rng.uniform(-1, 1, 3)
            if reg in ("nearpar", "tilt", "capthr") and rng.uniform() < 0.7:
                u = base[:, int(rng.integers(0, 3))] * (1 if rng.uniform() < 0.5 else -1)
            else:
                u = rng.normal(size=3)
                u /= np.linalg.norm(u)
            if t1 == 0:
                u = m1[:, 2]
                c = rng.uniform(-0.3, 1.0) * r2
                p2 = p1 + u * c + rng.uniform(-0.5, 0.5, 3) * (1 - abs(u))
            else:
                c = rng.uniform(0.3, 1.05) * (r1 + r2)
                p2 = p1 + u * c
            margin = 0.0 if rng.uniform() < 0.5 else rng.uniform(0, 0.3) * min(r1 if t1 else r2, r2)
            a = dict(t=t1, size=s1, pos=p1.tolist(), mat=m1.ravel().tolist(), pts=[])
            b = dict(t=t2, size=s2, pos=p2.tolist(), mat=m2.ravel().tolist(), pts=[])
            lines.append(fmt(a) + " " + fmt(b) + f" {margin!r}")
            regs.append(reg)
    open(out, "w").write("\n".join(lines) + "\n")
    open(out + ".regime", "w").write("\n".join(regs) + "\n")


def compare(prefix, ours, regfile):
    regs = open(regfile).read().split()
    P = [l.split() for l in open(prefix + ".poses") if l.strip()]
    MJ = [l.split() for l in open(prefix + ".mj") if l.strip()]
    O = [l.split() for l in open(ours) if l.strip()]
    tab = {}
    examples = {}
    for reg, p, mj, o in zip(regs, P, MJ, O):
        key = NAMES[int(p[0])] + "-" + NAMES[int(p[17])]
        t = tab.setdefault(key, {}).setdefault(reg, [0, 0, 0, 0.0, 0.0, 0.0, 0])
        t[0] += 1
        nm, no = int(mj[0]), int(o[0])
        t[1] += nm
        if nm != no:
            t[2] += 1
            examples.setdefault(key, []).append((reg, " ".join(p), nm, no))
            continue
        bits_equal = True
        for k in range(nm):
            a = [float(x) for x in mj[2 + 7 * k:9 + 7 * k]]
            b = [float(x) for x in o[1 + 7 * k:8 + 7 * k]]
            t[3] = max(t[3], abs(a[0] - b[0]))
            t[4] = max(t[4], max(abs(a[i] - b[i]) for i in (1, 2, 3)))
            t[5] = max(t[5], max(abs(a[i] - b[i]) for i in (4, 5, 6)))
            bits_equal &= a == b
        t[6] += 0 if bits_equal else 1
    print(f"{'pair':<16}{'regime':<9}{'poses':>6}{'mj con':>7}{'count≠':>7}{'|Δdist|':>10}{'|Δpos|':>10}{'|Δnormal|':>10}{'not bit-eq':>11}")
    for key in sorted(tab):
        for reg in sorted(tab[key]):
            t = tab[key][reg]
            print(f"{key:<16}{reg:<9}{t[0]:>6}{t[1]:>7}{t[2]:>7}{t[3]:>10.2e}{t[4]:>10.2e}{t[5]:>10.2e}{t[6]:>11}")
    with open(ours + ".mismatch", "w") as f:
        for key, ex in examples.items():
            for reg, line, nm, no in ex:
                f.write(f"# {key} {reg} mj {nm} ours {no}\n{line}\n")


if __name__ == "__main__":
    if sys.argv[1] == "gen":
        gen(int(sys.argv[2]), int(sys.argv[3]), sys.argv[4])
    else:
        compare(sys.argv[2], sys.argv[3], sys.argv[4])
