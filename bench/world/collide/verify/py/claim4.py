"""Claim 4: MuJoCo's convex solver and ours against the certified referee, per MuJoCo setting.

    python -I claim4.py REF OURS MJPREFIX[:label] ...
REF: `collide-verify referee` output; OURS: `collide-verify narrow`; MJPREFIX.mj from mjpose.py.
Error of a value v against the referee interval [lo, hi]: 0 inside, else the distance to it.
"""
import sys
import numpy as np


def outside(v, lo, hi):
    return max(lo - v, v - hi, 0.0)


ref = [l.split() for l in open(sys.argv[1]) if l.strip()]
ours = [l.split() for l in open(sys.argv[2]) if l.strip()]
lo = np.array([float(r[0]) for r in ref]); hi = np.array([float(r[1]) for r in ref])
conv = np.array([r[2] == "1" for r in ref])
mid = 0.5 * (lo + hi)
pen = mid < 0
print(f"poses {len(ref)}, referee converged {conv.sum()}, max referee width {np.max(hi - lo):.2e}, penetrating {pen.sum()}")
q = np.array([float(o[o.index('Q') + 1]) for o in ours])
qe = np.array([float(o[o.index('Q') + 5]) for o in ours])
eo = np.array([outside(v, a, b) for v, a, b in zip(q, lo, hi)])
viol = eo > qe + 1e-12
print(f"ours (query): max outside referee {eo.max():.2e}; certificate violations {viol.sum()} (pen {np.sum(viol & pen)}); max claimed err {qe.max():.2e}")
nc = np.array([int(o[0]) for o in ours])
for arg in sys.argv[3:]:
    pre, _, label = arg.partition(":")
    mj = [l.split() for l in open(pre + ".mj") if l.strip()]
    gd = np.array([float(m[1]) for m in mj])
    e = np.array([outside(v, a, b) for v, a, b in zip(gd, lo, hi)])
    ncm = np.array([int(m[0]) for m in mj])
    cnt_mis = np.sum((ncm > 0) != (nc > 0))
    w = int(np.argmax(e))
    print(f"{label or pre:<34} mj_geomDistance: max err {e.max():.3e} (pose {w}: mj {gd[w]:.6g}, truth [{lo[w]:.10g}, {hi[w]:.10g}], size scale {abs(mid[w]):.3g})"
          f"; >1e-6: {np.sum(e > 1e-6)} (penetrating {np.sum((e > 1e-6) & pen)}, separated {np.sum((e > 1e-6) & ~pen)})"
          f"; contact/no-contact vs ours differs {cnt_mis}")
    rel = e / np.maximum(np.abs(mid), 1e-300)

# deepest contact distance (collision pass) on penetrating poses
print("collision-pass deepest contact on penetrating poses (margin 0):")
for arg in sys.argv[3:]:
    pre, _, label = arg.partition(":")
    mj = [l.split() for l in open(pre + ".mj") if l.strip()]
    errs = []
    for m, a, b, p in zip(mj, lo, hi, pen):
        n = int(m[0])
        if n and p:
            d = min(float(m[2 + 7 * k]) for k in range(n))
            errs.append(outside(d, a, b))
    errs = np.array(errs)
    print(f"  {label or pre:<34} n {len(errs)}, max err {errs.max():.3e}, >1e-6: {np.sum(errs > 1e-6)}, median {np.median(errs):.2e}")
