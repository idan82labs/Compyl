"""Self-contained reproduction of the worst reference error in RESULTS.md (two ellipsoids),
with a third referee independent of both engines.

    cd $SCRATCH && $VENV/bin/python -I $REPO/bench/world/collide/worst_case.py
    cargo run --release -p forma-collide --example collide -- worstcase   # ours, same pose

Referee: for two convex sets the signed distance is max over unit n of
s(n) = -h1(n) - h2(-n), and for an ellipsoid with centre c, rotation R and semi-axes r the
support function is closed-form: h(n) = n.c + sqrt(n^T A n), A = R diag(r^2) R^T. s is smooth;
it is maximised at 50 significant digits (mpmath) by Newton's method on the sphere from the
best of 4,000 directions. Certificate printed: at the optimum the two support points satisfy
p1 - p2 = -s n (the minimal translation), and the gradient is zero.
"""
import json
import os

import mpmath as mp
import numpy as np

mp.mp.dps = 50
here = os.path.dirname(os.path.abspath(__file__))
case = json.load(open(os.path.join(here, "cases", "ellipsoid_worst.json")))


def A_of(size, mat):
    R = mp.matrix(3, 3)
    for i in range(3):
        for j in range(3):
            R[i, j] = mp.mpf(mat[3 * i + j])
    D = mp.diag([mp.mpf(s) ** 2 for s in size])
    return R * D * R.T


A1, A2 = A_of(case["size1"], case["xmat1"]), A_of(case["size2"], case["xmat2"])
c1 = mp.matrix([mp.mpf(x) for x in case["xpos1"]])
c2 = mp.matrix([mp.mpf(x) for x in case["xpos2"]])


def s_of(n):
    n = n / mp.norm(n)
    h1 = (n.T * c1)[0] + mp.sqrt((n.T * A1 * n)[0])
    h2 = (-n.T * c2)[0] + mp.sqrt((n.T * A2 * n)[0])
    return -h1 - h2


def sph(t, p):
    return mp.matrix([mp.cos(p) * mp.sin(t), mp.sin(p) * mp.sin(t), mp.cos(t)])


# global start: best of 4,000 Fibonacci directions (float), then Newton at 50 digits
N = 4000
ga = np.pi * (3 - np.sqrt(5))
best = None
for i in range(N):
    z = 1 - 2 * (i + 0.5) / N
    r = np.sqrt(1 - z * z)
    v = s_of(mp.matrix([r * np.cos(ga * i), r * np.sin(ga * i), z]))
    if best is None or v > best[0]:
        best = (v, float(np.arccos(z)), float(ga * i))
t0, p0 = best[1], best[2]
f = lambda t, p: s_of(sph(t, p))
gt = lambda t, p: mp.diff(lambda x: f(x, p), t)
gp = lambda t, p: mp.diff(lambda x: f(t, x), p)
t, p = mp.findroot([gt, gp], (mp.mpf(t0), mp.mpf(p0)))
n = sph(t, p)
sd = f(t, p)
q1 = mp.sqrt((n.T * A1 * n)[0])
q2 = mp.sqrt((n.T * A2 * n)[0])
p1 = c1 + A1 * n / q1          # support point of ellipsoid 1 along +n
p2 = c2 - A2 * n / q2          # support point of ellipsoid 2 along -n
resid = mp.norm((p1 - p2) + sd * n)
print(f"referee signed distance  {mp.nstr(sd, 20)}")
print(f"  normal                 {[mp.nstr(x, 12) for x in n]}")
print(f"  |p1 - p2 + sd n|       {mp.nstr(resid, 5)}   |grad| {mp.nstr(abs(gt(t, p)) + abs(gp(t, p)), 5)}")

try:
    import mujoco
    xml = (f'<mujoco><worldbody>'
           f'<body><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>'
           f'<geom type="ellipsoid" size="{" ".join(repr(x) for x in case["size1"])}"/></body>'
           f'<body><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>'
           f'<geom type="ellipsoid" size="{" ".join(repr(x) for x in case["size2"])}"/></body>'
           f'</worldbody></mujoco>')
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    def quat(mat):
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, np.array(mat, dtype=float))
        return q
    d.qpos[0:3] = case["xpos1"]; d.qpos[3:7] = quat(case["xmat1"])
    d.qpos[7:10] = case["xpos2"]; d.qpos[10:14] = quat(case["xmat2"])
    mujoco.mj_forward(m, d)
    print(f"MuJoCo {mujoco.__version__}: mj_geomDistance {mujoco.mj_geomDistance(m, d, 0, 1, 1e3, None):.15g}, "
          f"contact dist {d.contact.dist[0] if d.ncon else float('nan'):.15g}")
    print(f"  reference error vs referee: {abs(float(sd) - mujoco.mj_geomDistance(m, d, 0, 1, 1e3, None)):.3e} m"
          f" (default ccd_iterations={m.opt.ccd_iterations}, ccd_tolerance={m.opt.ccd_tolerance:g})")
    # the error is MuJoCo's iteration cap, not its algorithm: with more iterations it meets
    # its own tolerance
    for it in (100, 1000):
        m.opt.ccd_iterations = it
        mujoco.mj_forward(m, d)
        g = mujoco.mj_geomDistance(m, d, 0, 1, 1e3, None)
        print(f"  ccd_iterations={it}: mj_geomDistance {g:.15g}, error vs referee {abs(float(sd) - g):.3e} m")
except ImportError:
    print("mujoco not installed: reference value from RESULTS.md is -93.9715992713286")
