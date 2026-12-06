"""Random MJCF scenes for the candidate-pair attack, and MuJoCo's candidate pairs for them.

    python -I scenes.py gen N SEED DIR      writes DIR/sK.xml (+ a cube OBJ) and DIR/sK.flags
    python -I scenes.py mj XML OUT          MuJoCo's candidate pairs: lines "g1 g2 explicit"

Distributions (deliberately unlike the track's generator): deep nesting (up to 7 levels),
jointless (welded) bodies at every level including chains of welds, static children of the
world, geoms on the world body, free/ball/hinge/slide joints, wide contype/conaffinity bit
patterns (high bits, zero, all ones), explicit pairs in either geom order and across welds,
excludes in either body order (including with the world), filterparent on/off, margins/gaps,
default classes, frames, and mesh geoms.

MuJoCo's candidate set: midphase disabled, every size, mesh vertex, bounding radius and AABB
scaled by 1e3 and every margin set to 1e5 m, so that no geometric test can drop a pair; then
the explicit pairs alone are found by a second run with every contype/conaffinity zeroed
(only explicit pairs survive that).
"""
import os
import sys

import numpy as np
import mujoco

CUBE_OBJ = """v -1 -1 -1
v 1 -1 -1
v 1 1 -1
v -1 1 -1
v -1 -1 1
v 1 -1 1
v 1 1 1
v -1 1 1
v 0.3 0.2 1.4
f 1 2 3
f 1 3 4
f 5 6 7
f 5 7 8
f 1 2 6
f 1 6 5
f 2 3 7
f 2 7 6
f 3 4 8
f 3 8 7
f 4 1 5
f 4 5 8
"""


def bits(rng):
    r = rng.uniform()
    if r < 0.15:
        return 0
    if r < 0.25:
        return -1 & 0x7FFFFFFF
    if r < 0.45:
        return 1
    if r < 0.6:
        return 1 << int(rng.integers(0, 31))
    return int(rng.integers(0, 16))


def gen(n, seed, out):
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "cube.obj"), "w") as f:
        f.write(CUBE_OBJ)
    rng = np.random.default_rng(seed)
    for k in range(n):
        geoms = []  # (name, body)
        bodies = ["world"]
        gid = [0]

        def geom(body, static, rng=rng):
            gid[0] += 1
            name = f"g{gid[0]}"
            geoms.append((name, body))
            choices = ["sphere", "capsule", "box", "cylinder", "ellipsoid", "mesh"]
            if static and rng.uniform() < 0.25:
                choices = ["plane"]
            t = choices[int(rng.integers(0, len(choices)))]
            attrs = f'name="{name}" type="{t}"'
            if t == "mesh":
                attrs += ' mesh="cube"'
            elif t == "plane":
                attrs += ' size="0 0 1"'
            else:
                attrs += f' size="{rng.uniform(0.02, 0.2):.4f} {rng.uniform(0.02, 0.2):.4f} {rng.uniform(0.02, 0.2):.4f}"'
            if rng.uniform() < 0.8:
                attrs += f' contype="{bits(rng)}" conaffinity="{bits(rng)}"'
            if rng.uniform() < 0.3:
                attrs += f' margin="{rng.uniform(0, 0.05):.4f}" gap="{rng.uniform(0, 0.02):.4f}"'
            if rng.uniform() < 0.2:
                attrs += ' class="c1"'
            p = rng.uniform(-0.3, 0.3, 3)
            return f'<geom {attrs} pos="{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}"/>'

        def body(depth, parent_static):
            bodies.append(f"b{len(bodies)}")
            name = bodies[-1]
            r = rng.uniform()
            joint = ""
            static = False
            if r < 0.35:
                static = parent_static  # welded to the parent
            elif r < 0.45 and depth == 1:
                joint = "<freejoint/>"
            elif r < 0.6:
                joint = f'<joint name="j{name}" type="ball"/>'
            elif r < 0.8:
                joint = f'<joint name="j{name}" type="hinge" axis="0 0 1"/>'
            else:
                joint = f'<joint name="j{name}" type="slide" axis="1 0 0"/>'
                if rng.uniform() < 0.3:
                    joint += f'<joint name="j{name}b" type="hinge" axis="0 1 0"/>'
            ng = int(rng.integers(0, 4))
            gs = "".join(geom(name, static) for _ in range(ng))
            if rng.uniform() < 0.15:
                gs = f'<frame pos="0.1 0 0" euler="0 0 30">{gs}</frame>'
            kids = ""
            if depth < 7:
                for _ in range(int(rng.integers(0, 3 if depth < 3 else 2))):
                    kids += body(depth + 1, static)
            p = rng.uniform(-0.5, 0.5, 3)
            inert = '<inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>'
            cls = ' childclass="c1"' if rng.uniform() < 0.1 else ""
            return f'<body name="{name}" pos="{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}"{cls}>{joint}{inert}{gs}{kids}</body>'

        world_geoms = "".join(geom("world", True) for _ in range(int(rng.integers(0, 3))))
        top = "".join(body(1, rng.uniform() < 0.3) for _ in range(int(rng.integers(1, 5))))
        # explicit pairs (any order) and excludes (any order)
        contact = ""
        if len(geoms) >= 2:
            seen = set()
            for _ in range(int(rng.integers(0, 6))):
                i, j = rng.choice(len(geoms), 2, replace=False)
                if geoms[i][1] == geoms[j][1] or (i, j) in seen or (j, i) in seen:
                    continue
                seen.add((i, j))
                extra = f' margin="{rng.uniform(0, 0.05):.4f}"' if rng.uniform() < 0.3 else ""
                contact += f'<pair geom1="{geoms[i][0]}" geom2="{geoms[j][0]}"{extra}/>'
        if len(bodies) >= 2:
            seen = set()
            for _ in range(int(rng.integers(0, 4))):
                i, j = rng.choice(len(bodies), 2, replace=False)
                key = tuple(sorted((i, j)))
                if key in seen:
                    continue
                seen.add(key)
                contact += f'<exclude body1="{bodies[i]}" body2="{bodies[j]}"/>'
        fp = rng.uniform() < 0.3
        flag = '<flag filterparent="disable"/>' if fp else ""
        xml = (f'<mujoco model="s{k}"><compiler angle="degree"/><option>{flag}</option>'
               f'<default><default class="c1"><geom contype="{bits(rng)}" conaffinity="{bits(rng)}"/></default></default>'
               f'<asset><mesh name="cube" file="cube.obj" scale="0.1 0.08 0.06"/></asset>'
               f'<worldbody>{world_geoms}{top}</worldbody><contact>{contact}</contact></mujoco>')
        with open(os.path.join(out, f"s{k}.xml"), "w") as f:
            f.write(xml)
        with open(os.path.join(out, f"s{k}.flags"), "w") as f:
            f.write("0\n" if fp else "1\n")


def mj_pairs(m, explicit_only):
    m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_MIDPHASE)
    m.geom_size[:] *= 1e3
    m.geom_rbound[:] *= 1e3
    m.geom_aabb[:] *= 1e3
    if m.nmesh:
        m.mesh_vert[:] *= 1e3
    m.geom_margin[:] = 1e5
    m.body_margin[:] = 2e5 if hasattr(m, "body_margin") else 0
    if m.npair:
        m.pair_margin[:] = 1e5
    if explicit_only:
        m.geom_contype[:] = 0
        m.geom_conaffinity[:] = 0
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    if d.warning[mujoco.mjtWarning.mjWARN_CONTACTFULL].number:
        raise RuntimeError("contact buffer full")
    return {(int(d.contact.geom1[i]), int(d.contact.geom2[i])) for i in range(d.ncon)}


def mj(xml, out):
    try:
        allp = mj_pairs(mujoco.MjModel.from_xml_path(xml), False)
        expl = mj_pairs(mujoco.MjModel.from_xml_path(xml), True)
    except ValueError as e:
        open(out, "w").write(f"MJFAIL {e}\n".replace("\n", " ") + "\n")
        return
    lines = [f"{a} {b} {1 if (a, b) in expl else 0}" for a, b in sorted(allp)]
    open(out, "w").write("\n".join(lines) + ("\n" if lines else ""))


if __name__ == "__main__":
    if sys.argv[1] == "gen":
        gen(int(sys.argv[2]), int(sys.argv[3]), sys.argv[4])
    else:
        mj(sys.argv[2], sys.argv[3])
