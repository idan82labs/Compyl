"""MuJoCo oracle for forma-collide (reference only; never a dependency of the engine).

Run from a scratch directory (MuJoCo may write MUJOCO_LOG.TXT into the working directory),
with the venv's interpreter in isolated mode:

    cd $SCRATCH && $VENV/bin/python -I $REPO/bench/world/collide/oracle.py <cmd> ...

Outputs are "DYNO1" files (as bench/world/dyncore/oracle.py): one ASCII header line
`DYNO1 name:count ...`, then the fields as little-endian float64 in header order.

Commands

    probe XML OUT
        Candidate geom pairs as MuJoCo generates them: every geom margin and every explicit
        pair margin is set to 1e3 m (and the compiled body margins to 2e3 m) so that no
        geometric filter (broadphase, bounding sphere, midphase) can discard a pair, and every
        shape is scaled by 1e3 so that every pair overlaps deeply and its collider reports a
        contact; then mj_collision runs at qpos0. Explicit pairs are
        marked by a sentinel pair solref. Fields: pairs (g1, g2, explicit) unique and sorted,
        disableflags, contactfull warnings.
    contacts XML NRAND SEED OUT [EXTRA]
        Contacts at every keyframe, at qpos0 and at NRAND seeded random configurations whose
        root is placed so that the lowest geom is between 3 cm below and 2 cm above z = 0.
        EXTRA = "floor" adds a plane at z = 0 and four static boxes around the robot (the
        robot XML is included from a generated scene file next to it). Per configuration:
        qpos, geom_xpos, geom_xmat, every contact, and for every geom pair with contacts
        MuJoCo's own signed distance (mj_geomDistance, its convex solver's answer).
    meshes XML OUT
        MuJoCo's processed mesh vertices (float32, re-centred frame) per mesh, and per geom
        MuJoCo's geom_pos/geom_quat (to place them).
    pairs T1 T2 N SEED OUT [SHALLOW]
        (SHALLOW > 0: body 2 is then moved so that MuJoCo's signed distance is
        -SHALLOW x the smaller bounding radius: a resting-contact pose for manifold gates.)
        N random poses of one geom of type T1 and one of type T2 (each on its own free body;
        T1 = plane is static), random sizes with ratios from 1e-3 to 1e3 in a fraction of the
        draws, centre distance around the sum of bounding radii; every contact. Mesh geoms are
        random convex point clouds (vertices exported).
    scene IDX SEED XMLOUT
        Writes a random MJCF scene for the filtering gate (bodies, welds, joints, bitmasks,
        explicit pairs, excludes, margins, gaps, filterparent on or off).
    referee PAIRS K OUT
        Engine-independent high-precision signed distance for the first K poses of a pairs
        file: max over unit n of  min_b n.b - max_a n.a  (support functions in closed form),
        multi-started from 2,000 directions plus face normals and edge-pair axes, then
        refined by a shrinking pattern search at 30 significant digits (mpmath). The value
        is a certified lower bound on the true signed distance and is exact at convergence.
    mixing N SEED OUT
        N two-sphere models with random contact parameters on each geom (priority, condim,
        friction, solref in standard or direct form, solimp, margin, gap) and a random
        solmix / fricmix option; the spheres overlap or sit inside the margin/gap band. Per
        model: both geoms' parameters, the options and the contact MuJoCo generates.
    bigscene N SEED XMLOUT
        N free bodies with one random primitive each (sphere, capsule, box, cylinder,
        ellipsoid; sizes 2-8 cm), placed uniformly in a box whose volume gives a packing
        fraction of about 5 %, above a floor plane; for the broadphase and speed tables.
    timing XML NRAND SEED OUT [EXTRA]
        Best-of-five mean time of mj_collision per configuration (Python loop; see the C tool
        timing.c for the C-API figure).
"""
import os
import sys
import time

import numpy as np
import mujoco

TYPES = {"plane": 0, "sphere": 2, "capsule": 3, "ellipsoid": 4, "cylinder": 5, "box": 6, "mesh": 7}


def write(path, fields):
    names = []
    blobs = []
    for k, v in fields:
        a = np.ascontiguousarray(np.asarray(v, dtype="<f8").ravel())
        names.append(f"{k}:{a.size}")
        blobs.append(a.tobytes())
    with open(path, "wb") as f:
        f.write(("DYNO1 " + " ".join(names) + "\n").encode())
        for b in blobs:
            f.write(b)


def contact_fields(d):
    n = d.ncon
    c = d.contact
    return dict(
        geom=np.array([[c.geom1[i], c.geom2[i]] for i in range(n)]).reshape(-1, 2),
        pos=np.array(c.pos[:n]).reshape(-1, 3),
        frame=np.array(c.frame[:n]).reshape(-1, 9),
        dist=np.array(c.dist[:n]).reshape(-1),
        dim=np.array(c.dim[:n]).reshape(-1),
        friction=np.array(c.friction[:n]).reshape(-1, 5),
        solref=np.array(c.solref[:n]).reshape(-1, 2),
        solreffriction=np.array(c.solreffriction[:n]).reshape(-1, 2),
        solimp=np.array(c.solimp[:n]).reshape(-1, 5),
        includemargin=np.array(c.includemargin[:n]).reshape(-1),
        exclude=np.array(c.exclude[:n]).reshape(-1),
    )


SENTINEL = 0.0123456


def probe_cmd(xml, out):
    m = mujoco.MjModel.from_xml_path(xml)
    m.geom_margin[:] = 1e3
    # the midphase prunes inner BVH nodes with the compiled per-body margins
    m.body_margin[:] = 2e3
    # colliders may return nothing for separated shapes inside the margin (box-box without
    # face overlap): inflate every shape so that every candidate pair overlaps deeply
    m.geom_size[:] *= 1e3
    if m.nmesh:
        m.mesh_vert[:] *= 1e3
    if m.npair:
        m.pair_margin[:] = 1e3
        m.pair_solref[:, 0] = SENTINEL
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    cf = contact_fields(d)
    keys = set()
    for i in range(d.ncon):
        expl = 1 if abs(cf["solref"][i][0] - SENTINEL) < 1e-12 else 0
        keys.add((int(cf["geom"][i][0]), int(cf["geom"][i][1]), expl))
    pairs = sorted(keys)
    warn = int(d.warning[mujoco.mjtWarning.mjWARN_CONTACTFULL].number)
    write(out, [("pairs", np.array(pairs).reshape(-1)), ("disableflags", [m.opt.disableflags]),
                ("contactfull", [warn]), ("ncon", [d.ncon])])
    print(f"probe {os.path.basename(xml)}: {len(pairs)} pairs, ncon={d.ncon}, contactfull={warn}")


def scene_with_floor(xml):
    base = os.path.basename(xml)
    path = os.path.join(os.path.dirname(xml), "_collide_scene_" + base)
    boxes = "".join(
        f'<geom name="_cbox{i}" type="box" size="{s[0]} {s[1]} {s[2]}" pos="{p[0]} {p[1]} {s[2]}" '
        f'euler="0 0 {a}"/>'
        for i, (s, p, a) in enumerate([((0.15, 0.1, 0.08), (0.35, 0.05), 20),
                                       ((0.1, 0.2, 0.12), (-0.3, 0.2), -35),
                                       ((0.2, 0.15, 0.05), (0.05, -0.35), 5),
                                       ((0.08, 0.08, 0.2), (-0.1, 0.4), 60)]))
    with open(path, "w") as f:
        f.write(f'<mujoco><include file="{base}"/><worldbody>'
                f'<geom name="_cfloor" type="plane" size="0 0 0.05"/>{boxes}</worldbody></mujoco>')
    return path


def random_config(m, rng):
    q = m.qpos0.copy()
    for j in range(m.njnt):
        a = m.jnt_qposadr[j]
        t = m.jnt_type[j]
        if t == mujoco.mjtJoint.mjJNT_FREE:
            q[a:a + 3] = [rng.uniform(-0.05, 0.05), rng.uniform(-0.05, 0.05), q[a + 2]]
            ax = rng.normal(size=3)
            ax /= np.linalg.norm(ax)
            ang = rng.uniform(-0.3, 0.3)
            q[a + 3:a + 7] = [np.cos(ang / 2), *(np.sin(ang / 2) * ax)]
        elif t == mujoco.mjtJoint.mjJNT_BALL:
            v = rng.normal(size=4)
            q[a:a + 4] = v / np.linalg.norm(v)
        else:
            if m.jnt_limited[j]:
                lo, hi = m.jnt_range[j]
                q[a] = rng.uniform(lo, hi)
            else:
                q[a] = q[a] + rng.uniform(-1.0, 1.0)
    return q


def lowest_z(m, d, skip):
    zmin = np.inf
    for g in range(m.ngeom):
        if g in skip or m.geom_type[g] == 0:
            continue
        if not (m.geom_contype[g] or m.geom_conaffinity[g]):
            continue
        R = d.geom_xmat[g].reshape(3, 3)
        c = d.geom_xpos[g] + R @ m.geom_aabb[g][:3]
        h = np.abs(R) @ m.geom_aabb[g][3:]
        zmin = min(zmin, c[2] - h[2])
    return zmin


def contacts_cmd(xml, nrand, seed, out, extra=""):
    if extra == "floor":
        xml = scene_with_floor(xml)
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    rng = np.random.default_rng(seed)
    skip = {g for g in range(m.ngeom) if m.geom_bodyid[g] == 0}
    free = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE and m.jnt_bodyid[j] != 0]
    configs = [m.qpos0.copy()] + [m.key_qpos[k].copy() for k in range(m.nkey)]
    tags = [0] + [1] * m.nkey
    for _ in range(nrand):
        configs.append(random_config(m, rng))
        tags.append(2)
    rows = {k: [] for k in ["qpos", "gxpos", "gxmat", "ncon", "tag"]}
    cons = {}
    sd_rows = []  # (config, g1, g2, mj_geomDistance) for every geom pair with contacts
    for q, tag in zip(configs, tags):
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        if free and tag == 2:
            a = m.jnt_qposadr[free[0]]
            z = lowest_z(m, d, skip)
            d.qpos[a + 2] += rng.uniform(-0.03, 0.02) - z
        mujoco.mj_forward(m, d)
        rows["qpos"].append(d.qpos.copy())
        rows["gxpos"].append(d.geom_xpos.copy())
        rows["gxmat"].append(d.geom_xmat.copy())
        rows["ncon"].append(d.ncon)
        rows["tag"].append(tag)
        cf_ = contact_fields(d)
        for k, v in cf_.items():
            cons.setdefault(k, []).append(v)
        for g1, g2 in sorted(set(map(tuple, cf_["geom"].astype(int).tolist()))):
            sd_rows.append((len(rows["ncon"]) - 1, g1, g2, mujoco.mj_geomDistance(m, d, g1, g2, 1.0, None)))
    fields = [("sizes", [len(configs), m.nq, m.ngeom]), ("disableflags", [m.opt.disableflags]),
              ("pair_sd", np.array(sd_rows).reshape(-1)),
              ("solmix_fricmix", [m.opt.solmix, m.opt.fricmix])]
    for k in ["qpos", "gxpos", "gxmat", "ncon", "tag"]:
        fields.append((k, np.array(rows[k])))
    for k, v in cons.items():
        fields.append(("con_" + k, np.concatenate(v) if v else []))
    write(out, fields)
    print(f"contacts {os.path.basename(xml)}: {len(configs)} configs, {sum(rows['ncon'])} contacts")
    if extra == "floor":
        print(f"scene file: {xml}")


def meshes_cmd(xml, out):
    m = mujoco.MjModel.from_xml_path(xml)
    write(out, [("sizes", [m.nmesh, m.ngeom]),
                ("mesh_vertadr", m.mesh_vertadr), ("mesh_vertnum", m.mesh_vertnum),
                ("mesh_vert", m.mesh_vert), ("geom_dataid", m.geom_dataid),
                ("geom_pos", m.geom_pos), ("geom_quat", m.geom_quat),
                ("mesh_pos", m.mesh_pos), ("mesh_quat", m.mesh_quat)])


def rand_rot(rng):
    v = rng.normal(size=4)
    return v / np.linalg.norm(v)


def rand_size(t, rng, s):
    if t == "sphere":
        return [s * rng.uniform(0.05, 0.5), 0, 0]
    if t in ("capsule", "cylinder"):
        return [s * rng.uniform(0.05, 0.4), s * rng.uniform(0.05, 0.5), 0]
    if t in ("ellipsoid", "box"):
        return list(s * rng.uniform(0.05, 0.5, size=3))
    return [0, 0, 0]


def rbound(t, size, mv=None):
    if t == "sphere":
        return size[0]
    if t == "capsule":
        return size[0] + size[1]
    if t == "cylinder":
        return np.hypot(size[0], size[1])
    if t == "ellipsoid":
        return max(size)
    if t == "box":
        return np.linalg.norm(size)
    if t == "mesh":
        return np.max(np.linalg.norm(mv, axis=1))
    return 0.0


def pairs_cmd(t1, t2, n, seed, out, shallow=0.0):
    rng = np.random.default_rng(seed)
    recs = {k: [] for k in ["size1", "size2", "xpos1", "xmat1", "xpos2", "xmat2", "ncon", "geomdist"]}
    cons = {}
    meshverts = []
    for it in range(n):
        # size ratio: 20% of draws with scale ratios 1e-3..1e3
        s1 = 1.0
        s2 = 10 ** rng.uniform(-3, 3) if rng.uniform() < 0.2 else 1.0
        size1 = rand_size(t1, rng, s1)
        size2 = rand_size(t2, rng, s2)
        assets = ""
        mv = {}
        for k, (t, s) in enumerate([(t1, s1), (t2, s2)]):
            if t == "mesh":
                pts = rng.normal(size=(int(rng.integers(8, 40)), 3)) * s * rng.uniform(0.05, 0.4, size=3)
                mv[k] = pts
                assets += f'<mesh name="m{k}" vertex="{" ".join(f"{x:.17g}" for x in pts.ravel())}"/>'
        def geom(k, t, size):
            if t == "mesh":
                return f'<geom name="g{k}" type="mesh" mesh="m{k}"/>'
            return f'<geom name="g{k}" type="{t}" size="{size[0]} {size[1] or 0.1} {size[2] or 0.1}"/>'
        bodies = ""
        inertial = '<inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>'
        if t1 == "plane":
            world = '<geom name="g0" type="plane" size="0 0 1"/>'
        else:
            world = ""
            bodies += f'<body name="b0"><freejoint/>{inertial}{geom(0, t1, size1)}</body>'
        bodies += f'<body name="b1"><freejoint/>{inertial}{geom(1, t2, size2)}</body>'
        xml = (f'<mujoco><compiler angle="radian"/><asset>{assets}</asset>'
               f'<worldbody>{world}{bodies}</worldbody></mujoco>')
        m = mujoco.MjModel.from_xml_string(xml)
        d = mujoco.MjData(m)
        r1 = rbound(t1, m.geom_size[0], None if t1 != "mesh" else m.mesh_vert[:m.mesh_vertnum[0]])
        g2 = m.ngeom - 1
        r2 = rbound(t2, m.geom_size[g2], None if t2 != "mesh" else
                    m.mesh_vert[m.mesh_vertadr[m.geom_dataid[g2]]:][:m.mesh_vertnum[m.geom_dataid[g2]]])
        q = d.qpos
        if t1 == "plane":
            q[0:3] = [rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-1.0, 1.1) * r2]
            q[3:7] = rand_rot(rng)
        else:
            q[0:3] = 0
            q[3:7] = rand_rot(rng)
            dirv = rng.normal(size=3)
            dirv /= np.linalg.norm(dirv)
            q[7:10] = dirv * (r1 + r2) * rng.uniform(0.2, 1.05)
            q[10:14] = rand_rot(rng)
        mujoco.mj_forward(m, d)
        if shallow > 0 and t1 != "plane":
            # move body 2 along the separating direction until the signed distance is
            # -shallow x (smaller bounding radius): a resting-contact configuration
            ft = np.zeros(6)
            target = -shallow * min(r1, r2)
            for _ in range(6):
                dd = mujoco.mj_geomDistance(m, d, 0, m.ngeom - 1, 10.0 * (r1 + r2) + 1.0, ft)
                u = ft[3:] - ft[:3]
                nu = np.linalg.norm(u)
                if nu < 1e-12:
                    break
                u = u / nu if dd >= 0 else -u / nu
                d.qpos[7:10] += (target - dd) * u
                mujoco.mj_forward(m, d)
        elif shallow > 0:
            # plane: lowest support point at -shallow x radius
            dd = mujoco.mj_geomDistance(m, d, 0, m.ngeom - 1, 10.0 * r2 + 1.0, None)
            d.qpos[2] += -shallow * r2 - dd
            mujoco.mj_forward(m, d)
        g1 = 0
        recs["size1"].append(m.geom_size[g1])
        recs["size2"].append(m.geom_size[g2])
        recs["xpos1"].append(d.geom_xpos[g1].copy())
        recs["xmat1"].append(d.geom_xmat[g1].copy())
        recs["xpos2"].append(d.geom_xpos[g2].copy())
        recs["xmat2"].append(d.geom_xmat[g2].copy())
        recs["ncon"].append(d.ncon)
        # MuJoCo's own convex-solver signed distance for the pair (planes: not defined)
        recs["geomdist"].append(np.nan if t1 == "plane" else mujoco.mj_geomDistance(m, d, g1, g2, 10.0 * (r1 + r2) + 1.0, None))
        for k, v in contact_fields(d).items():
            cons.setdefault(k, []).append(v)
        for k in (0, 1):
            if (t1 if k == 0 else t2) == "mesh":
                g = g1 if k == 0 else g2
                did = m.geom_dataid[g]
                vv = m.mesh_vert[m.mesh_vertadr[did]:m.mesh_vertadr[did] + m.mesh_vertnum[did]]
                meshverts.append((it, k, np.array(vv, dtype=np.float64)))
    fields = [("meta", [TYPES[t1], TYPES[t2], n])]
    for k, v in recs.items():
        fields.append((k, np.array(v)))
    for k, v in cons.items():
        fields.append(("con_" + k, np.concatenate(v)))
    mvi = [(it, k, len(v)) for it, k, v in meshverts]
    fields.append(("mesh_index", np.array(mvi).reshape(-1)))
    fields.append(("mesh_verts", np.concatenate([v for _, _, v in meshverts]) if meshverts else []))
    write(out, fields)
    print(f"pairs {t1}-{t2}: {n} poses, {sum(recs['ncon'])} contacts")


def scene_cmd(idx, seed, xmlout):
    rng = np.random.default_rng(seed * 100003 + idx)
    nb = int(rng.integers(3, 13))
    parents = [0]
    bodies = []  # (parent, joint kind)
    for b in range(1, nb + 1):
        p = int(rng.integers(0, b))
        kinds = ["none", "hinge", "slide", "ball"] + (["free"] if p == 0 else [])
        k = kinds[int(rng.integers(0, len(kinds)))]
        bodies.append((p, k))
    bits = [0, 1, 2, 3, 4, 5, 7, 8]
    gtypes = ["sphere", "capsule", "box", "ellipsoid", "cylinder"]

    def geom_xml(name):
        t = gtypes[int(rng.integers(0, len(gtypes)))]
        ct = bits[int(rng.integers(0, len(bits)))] if rng.uniform() < 0.6 else 1
        ca = bits[int(rng.integers(0, len(bits)))] if rng.uniform() < 0.6 else 1
        extra = ""
        if rng.uniform() < 0.2:
            extra += f' margin="{rng.uniform(0, 0.02):.4f}"'
        if rng.uniform() < 0.1:
            extra += f' gap="{rng.uniform(0, 0.01):.4f}"'
        p = rng.uniform(-0.3, 0.3, size=3)
        return (f'<geom name="{name}" type="{t}" size="0.05 0.04 0.03" pos="{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}" '
                f'contype="{ct}" conaffinity="{ca}"{extra}/>')

    geom_names = []
    body_names = ["world"]
    world_geoms = ""
    for g in range(int(rng.integers(0, 3))):
        n = f"wg{g}"
        geom_names.append(n)
        world_geoms += geom_xml(n) if g else '<geom name="wg0" type="plane" size="0 0 1"/>'
    children = {i: [] for i in range(nb + 1)}
    for b, (p, k) in enumerate(bodies, start=1):
        children[p].append(b)

    def body_xml(b):
        p, k = bodies[b - 1]
        name = f"b{b}"
        body_names.append(name)
        s = f'<body name="{name}" pos="{rng.uniform(-0.5, 0.5):.3f} {rng.uniform(-0.5, 0.5):.3f} {rng.uniform(0, 0.5):.3f}">'
        if k == "free":
            s += "<freejoint/>"
        elif k != "none":
            s += f'<joint type="{k}" axis="0 0 1"/>' if k != "ball" else '<joint type="ball"/>'
        if k != "none" or True:
            s += '<inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>'
        for g in range(int(rng.integers(0, 4))):
            n = f"g{b}_{g}"
            geom_names.append(n)
            s += geom_xml(n)
        for c in children[b]:
            s += body_xml(c)
        return s + "</body>"

    tree = "".join(body_xml(c) for c in children[0])
    contact = ""
    if len(body_names) > 2:
        for _ in range(int(rng.integers(0, 4))):
            a, b = rng.choice(len(body_names), size=2, replace=False)
            contact += f'<exclude body1="{body_names[a]}" body2="{body_names[b]}"/>'
    if len(geom_names) > 1:
        for _ in range(int(rng.integers(0, 4))):
            a, b = rng.choice(len(geom_names), size=2, replace=False)
            extra = f' margin="{rng.uniform(0, 0.01):.4f}"' if rng.uniform() < 0.3 else ""
            contact += f'<pair geom1="{geom_names[a]}" geom2="{geom_names[b]}"{extra}/>'
    flag = '<option><flag filterparent="disable"/></option>' if rng.uniform() < 0.25 else ""
    xml = (f'<mujoco model="scene{idx}">{flag}<worldbody>{world_geoms}{tree}</worldbody>'
           f'<contact>{contact}</contact></mujoco>')
    with open(xmlout, "w") as f:
        f.write(xml)


def mixing_cmd(n, seed, out):
    rng = np.random.default_rng(seed)
    rows = []
    for it in range(n):
        geoms = []
        for k in range(2):
            pr = int(rng.integers(0, 3)) if rng.uniform() < 0.5 else 0
            cd = [1, 3, 4, 6][int(rng.integers(0, 4))]
            fr = [float(x) for x in rng.uniform(0, 2, size=3) * (rng.uniform(size=3) < 0.9)]
            if rng.uniform() < 0.3:
                sr = [-float(rng.uniform(100, 1e4)), -float(rng.uniform(1, 100))]
            else:
                sr = [float(rng.uniform(0.005, 0.1)), float(rng.uniform(0.2, 2.0))]
            si = [float(x) for x in (rng.uniform(0.5, 0.95), rng.uniform(0.9, 0.99), rng.uniform(0.0005, 0.01),
                                     rng.uniform(0.2, 0.8), rng.uniform(1, 4))]
            mg = float(rng.uniform(0, 0.02)) if rng.uniform() < 0.5 else 0.0
            gp = float(rng.uniform(0, 0.01)) if rng.uniform() < 0.3 else 0.0
            geoms.append((pr, cd, fr, sr, si, mg, gp))
        solmix = int(rng.integers(0, 2))
        fricmix = int(rng.integers(0, 3))
        msum = geoms[0][5] + geoms[1][5] + geoms[0][6] + geoms[1][6]
        dist = float(rng.uniform(-0.02, msum + 1e-4))
        def g(k, x):
            pr, cd, fr, sr, si, mg, gp = geoms[k]
            return (f'<geom type="sphere" size="0.1" priority="{pr}" condim="{cd}" '
                    f'friction="{fr[0]!r} {fr[1]!r} {fr[2]!r}" solref="{sr[0]!r} {sr[1]!r}" '
                    f'solimp="{" ".join(repr(v) for v in si)}" margin="{mg!r}" gap="{gp!r}"/>')
        xml = (f'<mujoco><option solmix="{["average", "series"][solmix]}" '
               f'fricmix="{["max", "geometric", "min"][fricmix]}"/><worldbody>'
               f'<body><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>{g(0, 0)}</body>'
               f'<body pos="{0.2 + dist!r} 0 0"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>{g(1, 0)}</body>'
               f'</worldbody></mujoco>')
        m = mujoco.MjModel.from_xml_string(xml)
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        c = contact_fields(d)
        if d.ncon != 1:
            continue
        row = [solmix, fricmix]
        for k in range(2):
            pr, cd, fr, sr, si, mg, gp = geoms[k]
            row += [m.geom_priority[k], m.geom_condim[k], *m.geom_friction[k], *m.geom_solref[k],
                    *m.geom_solimp[k], m.geom_margin[k], m.geom_gap[k]]
        row += [c["dim"][0], *c["friction"][0], *c["solref"][0], *c["solimp"][0], c["includemargin"][0],
                c["exclude"][0], c["dist"][0]]
        rows.append(row)
    write(out, [("rows", np.array(rows).reshape(-1)), ("ncols", [len(rows[0])])])
    print(f"mixing: {len(rows)} contacts")


def bigscene_cmd(n, seed, xmlout):
    rng = np.random.default_rng(seed)
    types = ["sphere", "capsule", "box", "cylinder", "ellipsoid"]
    side = (n * 4.0 / 3.0 * np.pi * 0.05 ** 3 / 0.05) ** (1.0 / 3.0)
    # MuJoCo's broadphase stacks n²/2 body pairs: give it the arena it needs
    mem = max(64, int(n * n * 4 / 2 / 2 ** 20 * 3.5) + 64)
    parts = [f'<mujoco model="big"><size memory="{mem}M"/><option><flag gravity="disable"/></option><worldbody>',
             '<geom type="plane" size="0 0 1"/>']
    for i in range(n):
        t = types[int(rng.integers(0, len(types)))]
        sz = rng.uniform(0.02, 0.08, size=3)
        p = [rng.uniform(-side / 2, side / 2), rng.uniform(-side / 2, side / 2), rng.uniform(0.0, side / 2)]
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        parts.append(f'<body pos="{p[0]:.5f} {p[1]:.5f} {p[2]:.5f}" quat="{q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}">'
                     f'<freejoint/><inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>'
                     f'<geom type="{t}" size="{sz[0]:.4f} {sz[1]:.4f} {sz[2]:.4f}"/></body>')
    parts.append("</worldbody></mujoco>")
    with open(xmlout, "w") as f:
        f.write("".join(parts))


def read_dyno(path):
    with open(path, "rb") as f:
        data = f.read()
    nl = data.index(b"\n")
    items = data[:nl].decode().split()[1:]
    out = {}
    off = nl + 1
    for it in items:
        name, n = it.rsplit(":", 1)
        n = int(n)
        out[name] = np.frombuffer(data[off:off + 8 * n], dtype="<f8").copy()
        off += 8 * n
    return out


def referee_cmd(path, k, out):
    import mpmath as mp
    mp.mp.dps = 30
    f = read_dyno(path)
    t1, t2, n = int(f["meta"][0]), int(f["meta"][1]), int(f["meta"][2])
    names = {v: k_ for k_, v in TYPES.items()}
    mi = f["mesh_index"].reshape(-1, 3).astype(int)
    mverts = {}
    off = 0
    for it, side, nv in mi:
        mverts[(it, side)] = f["mesh_verts"][3 * off:3 * (off + nv)].reshape(-1, 3)
        off += nv

    def support_np(t, size, R, p, d, verts):
        # h(d) for unit or non-unit d (numpy, float64)
        l = R.T @ d
        if t == "sphere":
            return d @ p + size[0] * np.linalg.norm(l)
        if t == "capsule":
            return d @ p + size[0] * np.linalg.norm(l) + size[1] * abs(l[2])
        if t == "ellipsoid":
            return d @ p + np.linalg.norm(size * l)
        if t == "cylinder":
            return d @ p + size[0] * np.hypot(l[0], l[1]) + size[1] * abs(l[2])
        if t == "box":
            return d @ p + np.abs(l) @ size
        if t == "mesh":
            return d @ p + np.max(verts @ l)
        raise ValueError(t)

    def support_mp(t, size, R, p, d, verts):
        l = [sum(R[j][i] * d[j] for j in range(3)) for i in range(3)]
        dp = sum(d[i] * p[i] for i in range(3))
        nl = mp.sqrt(l[0] ** 2 + l[1] ** 2 + l[2] ** 2)
        if t == "sphere":
            return dp + size[0] * nl
        if t == "capsule":
            return dp + size[0] * nl + size[1] * abs(l[2])
        if t == "ellipsoid":
            return dp + mp.sqrt(sum((size[i] * l[i]) ** 2 for i in range(3)))
        if t == "cylinder":
            return dp + size[0] * mp.sqrt(l[0] ** 2 + l[1] ** 2) + size[1] * abs(l[2])
        if t == "box":
            return dp + sum(abs(l[i]) * size[i] for i in range(3))
        if t == "mesh":
            return dp + max(sum(v[i] * l[i] for i in range(3)) for v in verts)
        raise ValueError(t)

    fib = []
    N = 2000
    ga = np.pi * (3 - np.sqrt(5))
    for i in range(N):
        z = 1 - 2 * (i + 0.5) / N
        r = np.sqrt(1 - z * z)
        fib.append([r * np.cos(ga * i), r * np.sin(ga * i), z])
    fib = np.array(fib)
    res = np.full(n, np.nan)
    ncon = f["ncon"].astype(int)
    cbase = np.concatenate([[0], np.cumsum(ncon)])
    done = 0
    for i in range(n):
        if done >= k:
            break
        if ncon[i] == 0:
            continue
        done += 1
        A = (names[t1], f["size1"][3 * i:3 * i + 3], f["xmat1"][9 * i:9 * i + 9].reshape(3, 3),
             f["xpos1"][3 * i:3 * i + 3], mverts.get((i, 0)))
        B = (names[t2], f["size2"][3 * i:3 * i + 3], f["xmat2"][9 * i:9 * i + 9].reshape(3, 3),
             f["xpos2"][3 * i:3 * i + 3], mverts.get((i, 1)))

        def s_np(d):
            return -support_np(*A[:4], d, A[4]) - support_np(*B[:4], -d, B[4])

        cands = list(fib)
        cands.append(f["con_frame"][9 * cbase[i]:9 * cbase[i] + 3])
        # polytopes: face normals and edge-pair axes (the separating-axis candidates, at which
        # the maximum lies for penetrating polytopes)
        edges = []
        for (t, size, R, p, verts) in (A, B):
            if t == "box":
                cands += [R[:, j] * sg for j in range(3) for sg in (1, -1)]
                edges.append([R[:, j] for j in range(3)])
            elif t == "mesh":
                from scipy.spatial import ConvexHull
                h = ConvexHull(verts)
                cands += [R @ e[:3] for e in h.equations] + [-(R @ e[:3]) for e in h.equations]
                es = set()
                for sim in h.simplices:
                    for a_, b_ in ((sim[0], sim[1]), (sim[1], sim[2]), (sim[2], sim[0])):
                        es.add((min(a_, b_), max(a_, b_)))
                edges.append([R @ (verts[b_] - verts[a_]) for a_, b_ in es])
        if len(edges) == 2:
            for e1 in edges[0]:
                for e2 in edges[1]:
                    c = np.cross(e1, e2)
                    nc = np.linalg.norm(c)
                    if nc > 1e-12 * np.linalg.norm(e1) * np.linalg.norm(e2):
                        cands += [c / nc, -c / nc]
        vals = np.array([s_np(np.asarray(c) / np.linalg.norm(c)) for c in cands])
        order = np.argsort(-vals)[:6]
        Amp = (A[0], [mp.mpf(x) for x in A[1]], [[mp.mpf(x) for x in row] for row in A[2]],
               [mp.mpf(x) for x in A[3]], None if A[4] is None else [[mp.mpf(x) for x in v] for v in A[4]])
        Bmp = (B[0], [mp.mpf(x) for x in B[1]], [[mp.mpf(x) for x in row] for row in B[2]],
               [mp.mpf(x) for x in B[3]], None if B[4] is None else [[mp.mpf(x) for x in v] for v in B[4]])

        def s_mp(d):
            nrm = mp.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2)
            d = [d[0] / nrm, d[1] / nrm, d[2] / nrm]
            return -support_mp(*Amp[:4], d, Amp[4]) - support_mp(*Bmp[:4], [-x for x in d], Bmp[4])

        best = None
        for o in order:
            d0 = np.asarray(cands[o], dtype=float)
            d0 = d0 / np.linalg.norm(d0)
            # float64 pattern search, then mpmath pattern search
            e1 = np.cross(d0, [1, 0, 0] if abs(d0[0]) < 0.6 else [0, 1, 0])
            e1 /= np.linalg.norm(e1)
            e2 = np.cross(d0, e1)
            x = d0.copy()
            fx = s_np(x)
            h = 0.05
            while h > 1e-13:
                moved = False
                for e in (e1, -e1, e2, -e2, e1 + e2, -e1 - e2, e1 - e2, e2 - e1):
                    y = x + h * e
                    y /= np.linalg.norm(y)
                    fy = s_np(y)
                    if fy > fx:
                        x, fx, moved = y, fy, True
                        break
                if not moved:
                    h *= 0.5
            xm = [mp.mpf(v) for v in x]
            em = [[mp.mpf(v) for v in e] for e in (e1, -e1, e2, -e2, e1 + e2, -e1 - e2, e1 - e2, e2 - e1)]
            fm = s_mp(xm)
            h = mp.mpf("1e-9")
            while h > mp.mpf("1e-24"):
                moved = False
                for e in em:
                    y = [xm[j] + h * e[j] for j in range(3)]
                    fy = s_mp(y)
                    if fy > fm:
                        xm, fm, moved = y, fy, True
                        break
                if not moved:
                    h /= 2
            if best is None or fm > best:
                best = fm
        res[i] = float(best)
    write(out, [("sd", res)])
    print(f"referee {os.path.basename(path)}: {done} poses")


def timing_cmd(xml, nrand, seed, out, extra=""):
    if extra == "floor":
        xml = scene_with_floor(xml)
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    rng = np.random.default_rng(seed)
    free = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
    skip = {g for g in range(m.ngeom) if m.geom_bodyid[g] == 0}
    qs = []
    for _ in range(nrand):
        q = random_config(m, rng)
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        if free:
            a = m.jnt_qposadr[free[0]]
            d.qpos[a + 2] += rng.uniform(-0.03, 0.02) - lowest_z(m, d, skip)
        qs.append(d.qpos.copy())
    best = np.inf
    for _ in range(5):
        t0 = time.perf_counter()
        for q in qs:
            d.qpos[:] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_collision(m, d)
        t1 = time.perf_counter()
        for q in qs:
            d.qpos[:] = q
            mujoco.mj_kinematics(m, d)
        t2 = time.perf_counter()
        best = min(best, ((t1 - t0) - (t2 - t1)) / len(qs))
    write(out, [("collision_s", [best])])
    print(f"timing {os.path.basename(xml)}: mj_collision {best * 1e6:.2f} us (python loop)")


if __name__ == "__main__":
    cmd = sys.argv[1]
    a = sys.argv[2:]
    if cmd == "probe":
        probe_cmd(a[0], a[1])
    elif cmd == "contacts":
        contacts_cmd(a[0], int(a[1]), int(a[2]), a[3], a[4] if len(a) > 4 else "")
    elif cmd == "meshes":
        meshes_cmd(a[0], a[1])
    elif cmd == "pairs":
        pairs_cmd(a[0], a[1], int(a[2]), int(a[3]), a[4], float(a[5]) if len(a) > 5 else 0.0)
    elif cmd == "scene":
        scene_cmd(int(a[0]), int(a[1]), a[2])
    elif cmd == "mixing":
        mixing_cmd(int(a[0]), int(a[1]), a[2])
    elif cmd == "bigscene":
        bigscene_cmd(int(a[0]), int(a[1]), a[2])
    elif cmd == "referee":
        referee_cmd(a[0], int(a[1]), a[2])
    elif cmd == "timing":
        timing_cmd(a[0], int(a[1]), int(a[2]), a[3], a[4] if len(a) > 4 else "")
    else:
        raise SystemExit(f"unknown command {cmd}")
