"""Claim 7: contact parameter mixing attacked with extreme values (MuJoCo 4.1 vs ours).

    python -I mixing.py N SEED DIR CV

Each model: two or three overlapping spheres on free bodies with random, often extreme,
parameters: priorities (negative, equal, large), condim 1/3/4/6, friction 0, < mjMINMU, 1e6,
solref standard / direct / zero / mixed sign, solimp at its limits, margins and gaps (contacts
inside the gap band), and explicit pairs with partial attributes overriding the geoms. MuJoCo
gets the XML with `<option solmix=… fricmix=…>`; forma-dyn rejects those options, so ours gets
the same XML without them and the options on the command line. Every parameter is compared
bit for bit; models MuJoCo rejects are counted and skipped, models forma-dyn rejects while
MuJoCo accepts are reported.
"""
import os
import subprocess
import sys

import numpy as np
import mujoco


def f(x):
    return repr(float(x))


def rand_solref(rng):
    r = rng.uniform()
    if r < 0.35:
        return [rng.uniform(0.002, 0.2), rng.uniform(0.1, 3)]
    if r < 0.6:
        return [-rng.uniform(10, 1e6), -rng.uniform(0, 1e3)]
    if r < 0.7:
        return [0.0, 0.0]
    if r < 0.8:
        return [-rng.uniform(10, 1e5), 0.0]
    if r < 0.9:
        return [0.0, -rng.uniform(1, 100)]
    return [rng.uniform(1e-6, 1e-3), rng.uniform(1e-3, 10)]


def rand_solimp(rng):
    r = rng.uniform()
    if r < 0.3:
        return [0.0001, 0.9999, rng.uniform(0, 1), rng.uniform(0.0001, 0.9999), rng.uniform(1, 10)]
    d0 = rng.uniform(0.0001, 0.9999)
    return [d0, rng.uniform(0.0001, 0.9999), rng.uniform(1e-6, 0.1), rng.uniform(0.01, 0.99), rng.uniform(1, 6)]


def rand_fric(rng):
    r = rng.uniform()
    if r < 0.15:
        return [0, 0, 0]
    if r < 0.3:
        return [1e-7, 1e-8, 1e-9]
    if r < 0.4:
        return [1e6, 1e3, 1e2]
    return [rng.uniform(0, 2), rng.uniform(0, 0.1), rng.uniform(0, 0.01)]


def geom(name, rng):
    a = f'name="{name}" type="sphere" size="0.1"'
    if rng.uniform() < 0.9:
        a += f' priority="{int(rng.choice([-3, -1, 0, 0, 0, 1, 2, 100]))}"'
    if rng.uniform() < 0.9:
        a += f' condim="{int(rng.choice([1, 3, 4, 6]))}"'
    if rng.uniform() < 0.9:
        a += ' friction="' + " ".join(f(x) for x in rand_fric(rng)) + '"'
    if rng.uniform() < 0.9:
        a += ' solref="' + " ".join(f(x) for x in rand_solref(rng)) + '"'
    if rng.uniform() < 0.9:
        a += ' solimp="' + " ".join(f(x) for x in rand_solimp(rng)) + '"'
    if rng.uniform() < 0.6:
        a += f' margin="{f(rng.uniform(0, 0.05))}" gap="{f(rng.uniform(0, 0.05) if rng.uniform() < 0.5 else 0)}"'
    return f"<geom {a}/>"


def pair(g1, g2, rng):
    a = f'geom1="{g1}" geom2="{g2}"'
    if rng.uniform() < 0.5:
        a += f' condim="{int(rng.choice([1, 3, 4, 6]))}"'
    if rng.uniform() < 0.5:
        fr = rand_fric(rng)
        a += f' friction="{f(fr[0])} {f(fr[0] * rng.uniform(0.5, 2))} {f(fr[1])} {f(fr[2])} {f(fr[2])}"'
    if rng.uniform() < 0.5:
        a += ' solref="' + " ".join(f(x) for x in rand_solref(rng)) + '"'
    if rng.uniform() < 0.5:
        a += ' solreffriction="' + " ".join(f(x) for x in rand_solref(rng)) + '"'
    if rng.uniform() < 0.5:
        a += ' solimp="' + " ".join(f(x) for x in rand_solimp(rng)) + '"'
    if rng.uniform() < 0.5:
        a += f' margin="{f(rng.uniform(0, 0.08))}"'
    if rng.uniform() < 0.3:
        a += f' gap="{f(rng.uniform(0, 0.05))}"'
    return f"<pair {a}/>"


def main(n, seed, out, cv):
    os.makedirs(out, exist_ok=True)
    rng = np.random.default_rng(seed)
    stats = dict(models=0, mj_reject=0, ours_reject=0, contacts=0, mism=0, count_mism=0, explicit=0)
    fields = ["dim", "friction", "solref", "solreffriction", "solimp", "includemargin", "exclude", "dist"]
    worst = {}
    for k in range(n):
        ng = int(rng.integers(2, 4))
        bodies = "".join(
            f'<body name="b{i}" pos="{f(0.17 * i + rng.uniform(0, 0.06))} 0 0"><freejoint/>'
            f'<inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>{geom(f"g{i}", rng)}</body>' for i in range(ng))
        pairs = ""
        if rng.uniform() < 0.4:
            i, j = sorted(rng.choice(ng, 2, replace=False))
            if rng.uniform() < 0.5:
                i, j = j, i
            pairs = f"<contact>{pair(f'g{i}', f'g{j}', rng)}</contact>"
            stats["explicit"] += 1
        sm, fm = int(rng.integers(0, 2)), int(rng.integers(0, 3))
        opt = f'<option solmix="{["average", "series"][sm]}" fricmix="{["max", "geometric", "min"][fm]}"/>'
        body = f"<worldbody>{bodies}</worldbody>{pairs}</mujoco>"
        p_mj = os.path.join(out, f"m{k}_mj.xml")
        p_us = os.path.join(out, f"m{k}.xml")
        open(p_mj, "w").write(f"<mujoco>{opt}{body}")
        open(p_us, "w").write(f"<mujoco>{body}")
        try:
            m = mujoco.MjModel.from_xml_path(p_mj)
        except ValueError:
            stats["mj_reject"] += 1
            continue
        stats["models"] += 1
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        r = subprocess.run([cv, "mix", p_us, str(sm), str(fm)], capture_output=True, text=True)
        if r.returncode != 0 or "LOADFAIL" in r.stdout:
            stats["ours_reject"] += 1
            worst.setdefault("reject", []).append((k, r.stdout.strip()[:200]))
            continue
        ours = [l.split() for l in r.stdout.strip().split("\n") if l.strip()]
        if len(ours) != d.ncon:
            stats["count_mism"] += 1
            worst.setdefault("count", []).append(k)
            continue
        for i in range(d.ncon):
            c = d.contact[i]
            ref = [c.dim, *c.friction, *c.solref, *c.solreffriction, *c.solimp, c.includemargin, c.exclude, c.dist]
            o = ours[i]
            got = [float(o[2])] + [float(x) for x in o[3:17]] + [float(o[17]), float(o[18]), float(o[19])]
            stats["contacts"] += 1
            if [int(c.geom1), int(c.geom2)] != [int(o[0]), int(o[1])] or any(a != b for a, b in zip(ref, got)):
                stats["mism"] += 1
                worst.setdefault("param", []).append((k, i, [(x, y) for x, y in zip(ref, got) if x != y][:4]))
    print(stats)
    for key, v in worst.items():
        print(key, v[:6])


if __name__ == "__main__":
    main(int(sys.argv[1]), int(sys.argv[2]), sys.argv[3], sys.argv[4])
