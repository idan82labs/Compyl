"""Claim 2: closed-form pairs against the 40-digit referee (exact.py), degenerate regimes.

    python -I closed.py gen N SEED OUT.poses        N poses per pair type, regimes mixed
    python -I closed.py exact IN.poses OUT.exact    40-digit referee, 4 processes
    python -I closed.py compare IN.poses OURS EXACT summary table

Regimes: std (the track's distribution), scale (one global scale 1e-4..1e3 and a size ratio up
to 1e3), far (both shapes 1e4 m from the origin), parallel (axes/faces aligned exactly or within
1e-12..1e-6 rad), touch (gap ~ 1e-15 relative), deep (centres within 0.3 of the bound radii).
Ours: deepest contact of the collision pass (margin = 10 × scale, so separated pairs report) and,
for box–box and capsule–box, also the convex query (the path the track graded).
"""
import multiprocessing as mpc
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from records import fmt, parse  # noqa: E402

PAIRS = [(0, 2), (0, 3), (0, 6), (0, 5), (0, 4), (2, 2), (2, 3), (2, 6), (2, 5), (2, 4),
         (3, 3), (3, 6), (6, 6)]
NAMES = {0: "plane", 2: "sphere", 3: "capsule", 4: "ellipsoid", 5: "cylinder", 6: "box"}
REGIMES = ["std", "scale", "far", "parallel", "touch", "deep"]


def quat2mat(q):
    w, x, y, z = q
    return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
            2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
            2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]


def rrot(rng):
    q = rng.normal(size=4)
    return quat2mat(q / np.linalg.norm(q))


def small(rng, ang):
    ax = rng.normal(size=3)
    ax /= np.linalg.norm(ax)
    return quat2mat([np.cos(ang / 2), *(np.sin(ang / 2) * ax)])


def mm(a, b):
    return (np.array(a).reshape(3, 3) @ np.array(b).reshape(3, 3)).ravel().tolist()


def size(t, rng, s):
    u = lambda: s * rng.uniform(0.05, 0.8)  # noqa: E731
    return {0: [0, 0, 1], 2: [u(), 0, 0], 3: [u(), u(), 0], 5: [u(), u(), 0]}.get(t, [u(), u(), u()])


def rbound(t, sz):
    return {0: 0.0, 2: sz[0], 3: sz[0] + sz[1], 5: float(np.hypot(sz[0], sz[1]))}.get(t, float(np.linalg.norm(sz)))


def gen(n, seed, out):
    rng = np.random.default_rng(seed)
    lines = []
    for t1, t2 in PAIRS:
        for _ in range(n):
            reg = REGIMES[int(rng.integers(0, len(REGIMES)))]
            s1 = s2 = 1.0
            if reg == "scale":
                s1 = 10 ** rng.uniform(-4, 3)
                s2 = s1 * (10 ** rng.uniform(-3, 3) if rng.uniform() < 0.5 else 1.0)
            a = dict(t=t1, size=size(t1, rng, s1), pts=[])
            b = dict(t=t2, size=size(t2, rng, s2), pts=[])
            if reg == "parallel":
                base = rrot(rng) if rng.uniform() < 0.5 else quat2mat([1, 0, 0, 0])
                perm = [[1, 0, 0, 0, 1, 0, 0, 0, 1], [0, 1, 0, 0, 0, 1, 1, 0, 0], [0, 0, 1, 1, 0, 0, 0, 1, 0]][int(rng.integers(0, 3))]
                eps = 0.0 if rng.uniform() < 0.4 else 10 ** rng.uniform(-12, -6)
                a["mat"] = base
                b["mat"] = mm(mm(base, perm), small(rng, eps))
            else:
                a["mat"] = rrot(rng)
                b["mat"] = rrot(rng)
            r1, r2 = rbound(t1, a["size"]), rbound(t2, b["size"])
            far = 1e4 * rng.normal(size=3) / np.sqrt(3) if reg == "far" else np.zeros(3)
            sc = max(r1, r2) if t1 != 0 else r2
            a["pos"] = (far + rng.uniform(-1, 1, 3) * sc).tolist()
            if reg == "parallel" and rng.uniform() < 0.7:
                # offset along an axis of a's frame: face-to-face / side-by-side configurations
                ax = np.array(a["mat"]).reshape(3, 3)[:, int(rng.integers(0, 3))]
                u = ax * (1 if rng.uniform() < 0.5 else -1)
            else:
                u = rng.normal(size=3)
                u /= np.linalg.norm(u)
            c = rng.uniform(0.0, 0.3) if reg == "deep" else rng.uniform(0.2, 1.3)
            b["pos"] = (np.array(a["pos"]) + u * c * (r1 + r2 if t1 else r2)).tolist()
            m = 10.0 * (r1 + r2)
            lines.append((reg, fmt(a) + " " + fmt(b) + f" {m!r}"))
    with open(out, "w") as f:
        for reg, l in lines:
            f.write(l + "\n")
    with open(out + ".regime", "w") as f:
        f.write("\n".join(r for r, _ in lines) + "\n")


def _exact(line):
    import exact  # noqa: PLC0415
    a, b, _ = parse(line)
    r = exact.sd(a, b)
    if r is None:
        return "skip"
    d, n = r
    import mpmath as mp  # noqa: PLC0415
    ns = " ".join("nan" if n is None else mp.nstr(n[k], 25) for k in range(3))
    return f"{mp.nstr(d, 30)} {ns}"


def exact_all(inp, out, touch_fix=True):
    lines = [l for l in open(inp) if l.strip()]
    with mpc.Pool(4) as p:
        res = p.map(_exact, lines, chunksize=8)
    open(out, "w").write("\n".join(res) + "\n")


def touch(inp, ex, out):
    """Move shape 2 of every 'touch' pose so the exact gap becomes ~0 (then re-run exact)."""
    regs = open(inp + ".regime").read().split()
    lines = [l for l in open(inp) if l.strip()]
    exs = open(ex).read().split("\n")
    new = []
    for reg, l, e in zip(regs, lines, exs):
        if reg == "touch" and e != "skip" and "nan" not in e:
            a, b, m = parse(l)
            v = [float(x) for x in e.split()]
            d, n = v[0], np.array(v[1:4])
            b["pos"] = (np.array(b["pos"]) - d * n).tolist()
            l = fmt(a) + " " + fmt(b) + f" {m!r}"
        new.append(l.strip())
    open(out, "w").write("\n".join(new) + "\n")
    import shutil  # noqa: PLC0415
    shutil.copy(inp + ".regime", out + ".regime")


def compare(inp, ours, ex):
    regs = open(inp + ".regime").read().split()
    lines = [l for l in open(inp) if l.strip()]
    ol = open(ours).read().split("\n")
    el = open(ex).read().split("\n")
    stats = {}
    worst = {}
    for reg, l, o, e in zip(regs, lines, ol, el):
        a, b, _ = parse(l)
        key = (NAMES[a["t"]] + "-" + NAMES[b["t"]])
        if e == "skip":
            stats.setdefault(key, {}).setdefault("skip", 0)
            stats[key]["skip"] += 1
            continue
        ev = e.split()
        ed = float(ev[0])
        en = None if ev[1] == "nan" else np.array([float(x) for x in ev[1:4]])
        tok = o.split()
        nc = int(tok[0])
        scale = 1.0
        for path in ("pass", "query"):
            if path == "pass":
                if nc == 0:
                    st = stats.setdefault(key, {}).setdefault(path, [0, 0.0, 0.0, 0, 0])
                    st[3] += 1
                    continue
                cs = [tok[1 + 7 * k:8 + 7 * k] for k in range(nc)]
                c = min(cs, key=lambda x: float(x[0]))
                od, on = float(c[0]), np.array([float(x) for x in c[4:7]])
            else:
                if "Q" not in tok or key not in ("box-box", "capsule-box"):
                    continue
                q = tok[tok.index("Q") + 1:]
                od, on = float(q[0]), np.array([float(x) for x in q[1:4]])
            de = abs(od - ed)
            ne = float(np.max(np.abs(on - en))) if en is not None else 0.0
            st = stats.setdefault(key, {}).setdefault(path, [0, 0.0, 0.0, 0, 0])
            st[0] += 1
            st[1] = max(st[1], de)
            st[2] = max(st[2], ne)
            if de > 1e-12 or ne > 1e-12:
                st[4] += 1
            w = worst.setdefault((key, path), (0, "", ""))
            if max(de, ne) > w[0]:
                worst[(key, path)] = (max(de, ne), reg, f"ours {od!r} exact {ed!r} dn {ne:.2e}")
    print(f"{'pair':<20} {'path':<6} {'n':>6} {'max|dd|':>10} {'max|dn|':>10} {'>1e-12':>7} {'nocon':>6}  worst (regime)")
    for key in sorted(stats):
        for path, st in sorted(stats[key].items()):
            if path == "skip":
                print(f"{key:<20} skip {st}")
                continue
            w = worst.get((key, path), (0, "", ""))
            print(f"{key:<20} {path:<6} {st[0]:>6} {st[1]:>10.2e} {st[2]:>10.2e} {st[4]:>7} {st[3]:>6}  {w[1]}: {w[2]}")


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "gen":
        gen(int(sys.argv[2]), int(sys.argv[3]), sys.argv[4])
    elif cmd == "exact":
        exact_all(sys.argv[2], sys.argv[3])
    elif cmd == "touch":
        touch(sys.argv[2], sys.argv[3], sys.argv[4])
    else:
        compare(sys.argv[2], sys.argv[3], sys.argv[4])
