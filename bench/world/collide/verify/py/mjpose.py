"""MuJoCo 4.1 on verification pose records (reference only).

    python -I mjpose.py POSES.txt OUT_PREFIX [key=value ...]

Options (MuJoCo <option> attributes / flags): ccd_tolerance, ccd_iterations, nativeccd=0|1,
multiccd=0|1, margin (geom margin for both geoms; default: half the record's pair margin), distmax (mj_geomDistance cutoff; default
1e6·scale).

Each record becomes a two-body model (free joints; a plane is a world geom); MuJoCo's own geom
poses (and processed float32 mesh vertices, re-centred) are written back as OUT_PREFIX.poses so
that every other referee sees exactly MuJoCo's geometry. OUT_PREFIX.mj has per record:
`ncon gd  [dist px py pz nx ny nz]*` where gd is mj_geomDistance (nan for planes).
"""
import sys

import numpy as np
import mujoco

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from records import fmt, parse  # noqa: E402

TYPES = {0: "plane", 2: "sphere", 3: "capsule", 4: "ellipsoid", 5: "cylinder", 6: "box", 7: "mesh"}


def mat2quat(m):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(m, dtype=float))
    return q / np.linalg.norm(q)


def geom_xml(k, g, margin):
    t = TYPES[g["t"]]
    mg = f' margin="{margin!r}"' if margin else ""
    if t == "mesh":
        return f'<geom name="g{k}" type="mesh" mesh="m{k}"{mg}/>'
    if t == "plane":
        return f'<geom name="g{k}" type="plane" size="0 0 1"{mg}/>'
    s = list(g["size"])
    if t == "sphere":
        s = [s[0]]
    elif t in ("capsule", "cylinder"):
        s = s[:2]
    return f'<geom name="g{k}" type="{t}" size="{" ".join(repr(float(x)) for x in s)}"{mg}/>'


def build(a, b, opts, margin):
    assets = ""
    for k, g in enumerate((a, b)):
        if g["t"] == 7:
            shell = ' inertia="shell"' if opts.get("_shell") else ""
            assets += f'<mesh name="m{k}"{shell} vertex="{" ".join(repr(float(x)) for p in g["pts"] for x in p)}"/>'
    o = []
    for key in ("ccd_tolerance", "ccd_iterations"):
        if key in opts:
            o.append(f'{key}="{opts[key]}"')
    flags = []
    if opts.get("nativeccd") == "0":
        flags.append('nativeccd="disable"')
    if opts.get("multiccd") == "0":
        flags.append('multiccd="disable"')
    flag = f"<flag {' '.join(flags)}/>" if flags else ""
    inertial = '<inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>'
    world = ""
    bodies = ""
    if a["t"] == 0:
        world = geom_xml(0, a, margin)
    else:
        bodies += f'<body name="b0"><freejoint/>{inertial}{geom_xml(0, a, margin)}</body>'
    bodies += f'<body name="b1"><freejoint/>{inertial}{geom_xml(1, b, margin)}</body>'
    xml = (f'<mujoco><option {" ".join(o)}>{flag}</option><size memory="10M"/>'
           f'<asset>{assets}</asset><worldbody>{world}{bodies}</worldbody></mujoco>')
    return mujoco.MjModel.from_xml_string(xml)


def main():
    path, prefix = sys.argv[1], sys.argv[2]
    opts = dict(kv.split("=", 1) for kv in sys.argv[3:])
    poses_out, mj_out = [], []
    for line in open(path):
        if not line.strip():
            continue
        a, b, margin = parse(line)
        # the record's margin is the pair's: MuJoCo adds the two geom margins
        if "margin" in opts:
            margin = 2.0 * float(opts["margin"])
        try:
            m = build(a, b, opts, 0.5 * margin)
        except ValueError:
            # tiny meshes: MuJoCo refuses volume inertia; shell inertia does not touch collision
            try:
                m = build(a, b, dict(opts, _shell=1), 0.5 * margin)
            except ValueError:
                poses_out.append(line.strip())
                mj_out.append("-1 nan")
                continue
        d = mujoco.MjData(m)
        k = 0
        for g in (a, b):
            if g["t"] == 0:
                continue
            # mesh: MuJoCo re-centres; place the body so that the geom frame is the record's
            q = d.qpos[7 * k:7 * k + 7]
            q[:3] = g["pos"]
            q[3:] = mat2quat(g["mat"])
            k += 1
        if a["t"] == 0:
            m.geom_pos[0] = a["pos"]
            m.geom_quat[0] = mat2quat(a["mat"])
        mujoco.mj_forward(m, d)
        ng = m.ngeom
        gi = [0, ng - 1]
        new = []
        for j, g in zip(gi, (a, b)):
            h = dict(g)
            h["pos"] = d.geom_xpos[j].tolist()
            h["mat"] = d.geom_xmat[j].tolist()
            if g["t"] == 7:
                mid = m.geom_dataid[j]
                v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
                h["pts"] = v.astype(float).tolist()
            new.append(h)
        poses_out.append(fmt(new[0]) + " " + fmt(new[1]) + f" {margin!r}")
        scale = 1.0 + np.linalg.norm(d.geom_xpos[gi[0]] - d.geom_xpos[gi[1]]) + 2 * float(np.max(m.geom_rbound))
        dm = float(opts.get("distmax", 1e6 * scale))
        gd = np.nan if a["t"] == 0 else mujoco.mj_geomDistance(m, d, gi[0], gi[1], dm, None)
        row = [str(d.ncon), repr(float(gd))]
        for c in range(d.ncon):
            con = d.contact[c]
            row += [repr(float(x)) for x in [con.dist, *con.pos, *con.frame[:3]]]
        mj_out.append(" ".join(row))
    open(prefix + ".poses", "w").write("\n".join(poses_out) + "\n")
    open(prefix + ".mj", "w").write("\n".join(mj_out) + "\n")


if __name__ == "__main__":
    main()
