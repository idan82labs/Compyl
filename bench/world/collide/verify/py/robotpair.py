"""Extract one geom pair of one configuration of a track oracle robot run as a pose record.

    python -I robotpair.py CONTACTS MESHES MODEL.xml CONFIG G1 G2 OUT
"""
import sys
import numpy as np
import mujoco
sys.path.insert(0, __file__.rsplit("/", 1)[0])
from records import fmt
from dat2rec import read  # noqa: E402  (DYNO1 reader)


def main(contacts, meshes, xml, cfg, g1, g2, out):
    c = read(contacts)
    m = mujoco.MjModel.from_xml_path(xml)
    ng = m.ngeom
    recs = []
    for g in (g1, g2):
        t = int(m.geom_type[g])
        pos = c["gxpos"][3 * (cfg * ng + g):3 * (cfg * ng + g) + 3].tolist()
        mat = c["gxmat"][9 * (cfg * ng + g):9 * (cfg * ng + g) + 9].tolist()
        pts = []
        if t == 7:
            mid = m.geom_dataid[g]
            pts = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]].astype(float).tolist()
        recs.append(dict(t=t, size=m.geom_size[g].tolist(), pos=pos, mat=mat, pts=pts))
        d = mujoco.MjData(m)
    a, b = recs
    open(out, "w").write(fmt(a) + " " + fmt(b) + " 0.0\n")
    # MuJoCo's own distance at that configuration, default and 1000 iterations
    q = c["qpos"][cfg * m.nq:(cfg + 1) * m.nq]
    for it in (35, 1000):
        m.opt.ccd_iterations = it
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        print(f"mj_geomDistance (ccd_iterations {it}):", mujoco.mj_geomDistance(m, d, g1, g2, 1.0, None))


if __name__ == "__main__":
    a = sys.argv[1:]
    main(a[0], a[1], a[2], int(a[3]), int(a[4]), int(a[5]), a[6])
