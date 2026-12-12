"""MuJoCo 4.1.0 plane-cylinder contacts of random cylinder states, for tests/contact_sets.rs.

    python -I cyl_oracle.py OUT [N] [SEED]

A free cylinder over a floor plane, random size, margin, gap and orientation (upright, lying,
tilted and arbitrary), its height set from MuJoCo's own lowest point plus a random offset
in and around the margin band. Lines as boxbox_oracle.py:
`case <radius> <halflength> <margin> <gap> <qpos(7)>`, then `c ...` per contact.
"""
import sys
import numpy as np
import mujoco

out, n, seed = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 120, int(sys.argv[3]) if len(sys.argv) > 3 else 4102
rng = np.random.default_rng(seed)
T = """<mujoco><worldbody><geom type="plane" size="0 0 1"/>
<body pos="0 0 1"><freejoint/><geom type="cylinder" size="{r} {h}" margin="{m}" gap="{g}"/></body>
</worldbody></mujoco>"""
with open(out, "w") as f:
    for k in range(n):
        r, h = float(rng.uniform(0.02, 0.2)), float(rng.uniform(0.02, 0.3))
        mg, gp = float(rng.choice([0.0, 0.0, 0.004])), float(rng.choice([0.0, 0.003]))
        kind = k % 4
        if kind == 0:
            q = np.array([1.0, *(rng.normal(size=3) * 1e-3)])
        elif kind == 1:
            a = np.pi / 2 + rng.normal() * 1e-3
            q = np.array([np.cos(a / 2), np.sin(a / 2), 0, 0])
        elif kind == 2:
            a = rng.uniform(0.1, 1.4)
            ax = rng.normal(size=3); ax[2] = 0; ax /= np.linalg.norm(ax)
            q = np.array([np.cos(a / 2), *(np.sin(a / 2) * ax)])
        else:
            q = rng.normal(size=4)
        q = q / np.linalg.norm(q)
        m = mujoco.MjModel.from_xml_string(T.format(r=r, h=h, m=mg, g=gp))
        d = mujoco.MjData(m)
        d.qpos[3:7] = q
        mat = np.zeros(9); mujoco.mju_quat2Mat(mat, q)
        axis = mat.reshape(3, 3)[:, 2]
        low = h * abs(axis[2]) + r * np.sqrt(max(0.0, 1 - axis[2] ** 2))
        d.qpos[2] = low + float(rng.choice([-0.003, -1e-4, 0.0, 0.002, 0.005, 0.009]))
        mujoco.mj_forward(m, d)
        f.write("case " + " ".join(repr(float(x)) for x in [r, h, mg, gp, *d.qpos]) + "\n")
        for i in range(d.ncon):
            c = d.contact[i]
            f.write("c %d %d %r %d %s %s\n" % (c.geom[0], c.geom[1], float(c.dist), c.exclude,
                    " ".join(repr(float(x)) for x in c.pos), " ".join(repr(float(x)) for x in c.frame[:3])))
