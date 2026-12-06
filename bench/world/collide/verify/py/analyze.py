"""Per pair type, path and regime: counts of distance errors above thresholds, relative to scale."""
import sys
import numpy as np
sys.path.insert(0, __file__.rsplit("/", 1)[0])
from records import parse
NAMES = {0: "plane", 2: "sphere", 3: "capsule", 4: "ellipsoid", 5: "cylinder", 6: "box", 7: "mesh"}
poses, ours, ex = sys.argv[1:4]
want = sys.argv[4] if len(sys.argv) > 4 else None
regs = open(poses + ".regime").read().split()
P = [l for l in open(poses) if l.strip()]
O = open(ours).read().split("\n"); E = open(ex).read().split("\n")
tab = {}
for reg, l, o, e in zip(regs, P, O, E):
    if e == "skip":
        continue
    a, b, _ = parse(l)
    key = NAMES[a["t"]] + "-" + NAMES[b["t"]]
    ed = float(e.split()[0])
    sc = max(np.abs(a["size"]).max(), np.abs(b["size"]).max())
    tok = o.split()
    for path in ("pass", "query"):
        if path == "pass":
            n = int(tok[0])
            if n == 0:
                od = None
            else:
                od = min(float(tok[1 + 7 * j]) for j in range(n))
        else:
            if "Q" not in tok:
                continue
            od = float(tok[tok.index("Q") + 1])
        t = tab.setdefault((key, path, reg), [0, 0, 0, 0, 0, 0.0, ""])
        t[0] += 1
        if od is None:
            t[4] += 1
            continue
        r = abs(od - ed) / sc
        t[1] += r > 1e-12
        t[2] += r > 1e-9
        t[3] += r > 1e-6
        if r > t[5]:
            t[5] = r
            t[6] = f"ours {od!r} exact {ed!r} scale {sc:.3g}"
print(f"{'pair':<18}{'path':<6}{'regime':<9}{'n':>5}{'>1e-12':>7}{'>1e-9':>6}{'>1e-6':>6}{'nocon':>6} {'max rel':>9}  worst")
for k in sorted(tab):
    if want and want not in k[0]:
        continue
    t = tab[k]
    print(f"{k[0]:<18}{k[1]:<6}{k[2]:<9}{t[0]:>5}{t[1]:>7}{t[2]:>6}{t[3]:>6}{t[4]:>6} {t[5]:>9.2e}  {t[6]}")
