"""MuJoCo 4.1.0 contacts of random box pairs (and box-plane), for tests/contact_sets.rs.

    python -I boxbox_oracle.py OUT [N] [SEED]

Two free boxes and a floor plane, random sizes, margins and gaps; poses are random, biased to
near-touching, face-parallel stacks (offset edges, the five-point case), tilted and edge-edge
configurations. Each case: one line `case <sizes1> <sizes2> <m1> <g1> <m2> <g2> <qpos(14)>`, then
one line per contact `c <g1> <g2> <dist> <exclude> <pos(3)> <normal(3)>` (17 significant digits).
"""
import sys
import numpy as np
import mujoco

out, n, seed = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 200, int(sys.argv[3]) if len(sys.argv) > 3 else 4101
rng = np.random.default_rng(seed)

TEMPLATE = """<mujoco><option timestep="0.002"/><worldbody>
<geom type="plane" size="0 0 1"/>
<body pos="0 0 0.5"><freejoint/><geom type="box" size="{s1}" margin="{m1}" gap="{g1}"/></body>
<body pos="0 0 1.5"><freejoint/><geom type="box" size="{s2}" margin="{m2}" gap="{g2}"/></body>
</worldbody></mujoco>"""


def quat_small(scale):
    v = rng.normal(size=3) * scale
    q = np.array([1.0, *v])
    return q / np.linalg.norm(q)


def rand_quat():
    q = rng.normal(size=4)
    return q / np.linalg.norm(q)


with open(out, "w") as f:
    for k in range(n):
        s1 = rng.uniform(0.03, 0.2, 3)
        s2 = rng.uniform(0.03, 0.2, 3)
        m1, m2 = [float(rng.choice([0.0, 0.0, 0.003])) for _ in range(2)]
        g1, g2 = [float(rng.choice([0.0, 0.0, 0.002])) for _ in range(2)]
        kind = k % 4
        q1 = quat_small(0.0 if kind == 0 else 0.002) if kind < 3 else rand_quat()
        p1 = np.array([0.0, 0.0, s1[2] + rng.uniform(-0.002, 0.002)])
        if kind == 0:  # exactly aligned stack, edges flush on one side (five-point case after tilt)
            q2 = np.array([1.0, 0.0, 0.0, 0.0])
            off = np.array([s1[0] - s2[0], rng.uniform(-0.02, 0.02), 0.0])
        elif kind == 1:  # slightly tilted stack
            q2 = quat_small(0.003)
            off = np.array([rng.uniform(-0.05, 0.05), rng.uniform(-0.05, 0.05), 0.0])
        elif kind == 2:  # rotated about z (polygon clipping with 8 vertices)
            a = rng.uniform(0, np.pi)
            q2 = np.array([np.cos(a / 2), 0, 0, np.sin(a / 2)])
            off = np.array([rng.uniform(-0.03, 0.03), rng.uniform(-0.03, 0.03), 0.0])
        else:  # arbitrary orientation, centres at about the support distance
            q2 = rand_quat()
            off = np.zeros(3)
        p2 = p1 + off
        m = mujoco.MjModel.from_xml_string(TEMPLATE.format(
            s1=" ".join(repr(float(x)) for x in s1), s2=" ".join(repr(float(x)) for x in s2), m1=m1, g1=g1, m2=m2, g2=g2))
        d = mujoco.MjData(m)
        d.qpos[:3], d.qpos[3:7] = p1, q1
        d.qpos[7:10], d.qpos[10:14] = p2, q2
        # lift box 2 until the pair is just separated (+ a random approach), using MuJoCo itself
        lo, hi = 0.0, 1.0
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            d.qpos[9] = p1[2] + mid
            mujoco.mj_forward(m, d)
            touch = any(set(d.contact[i].geom) == {1, 2} and d.contact[i].dist < 0 for i in range(d.ncon))
            lo, hi = (mid, hi) if touch else (lo, mid)
        d.qpos[9] = p1[2] + hi + rng.choice([-0.003, -0.001, -1e-4, 0.0, 1e-3, 0.004])
        mujoco.mj_forward(m, d)
        f.write("case " + " ".join(repr(float(x)) for x in [*s1, *s2, m1, g1, m2, g2, *d.qpos]) + "\n")
        for i in range(d.ncon):
            c = d.contact[i]
            f.write("c %d %d %r %d %s %s\n" % (c.geom[0], c.geom[1], float(c.dist), c.exclude,
                    " ".join(repr(float(x)) for x in c.pos), " ".join(repr(float(x)) for x in c.frame[:3])))
