"""Independent MuJoCo / mpmath reference generator for the forma-dyn verification.

Written by the verifier; shares no code with bench/world/dyncore/oracle.py.
Output format "VREF1": one ASCII line `VREF1 name:len ...`, then little-endian float64 data.

  dyn   XML N SEED OUT [VSCALE]   model scalars + N random states (constraints disabled):
                                  M, bias, passive, actuator force, act_dot, qacc, inverse
                                  dynamics, body poses. Velocities ~ N(0, s) with s log-uniform
                                  in [0.1, VSCALE] (default 30) per state.
  eqres XML N SEED OUT            random states; max |efc_pos| of equality rows (limits,
                                  contact, friction loss off)
  chain OUT.xml OUT N SEED MASSES planar n-link pendulum chain (hinges about y, rods along -z),
                                  masses given as comma list; MJCF written to OUT.xml; mpmath
                                  (50 digits) Lagrangian M, bias and qacc at N states
"""
import sys
import numpy as np
import mujoco


def wr(path, fields):
    head, blobs = [], []
    for k, v in fields:
        a = np.ascontiguousarray(np.asarray(v, dtype="<f8").ravel())
        head.append(f"{k}:{a.size}")
        blobs.append(a.tobytes())
    with open(path, "wb") as f:
        f.write(("VREF1 " + " ".join(head) + "\n").encode())
        for b in blobs:
            f.write(b)


def sample_q(m, rng):
    q = m.qpos0.copy()
    for j in range(m.njnt):
        a, t = m.jnt_qposadr[j], m.jnt_type[j]
        if t == 0:
            q[a:a + 3] = rng.uniform(-3, 3, 3)
            u = rng.normal(size=4)
            q[a + 3:a + 7] = u / np.linalg.norm(u)
        elif t == 1:
            u = rng.normal(size=4)
            if rng.uniform() < 0.3:
                u[0] = rng.uniform(-1e-9, 1e-9)  # rotation angle near pi
            q[a:a + 4] = u / np.linalg.norm(u)
        else:
            if m.jnt_limited[j] and rng.uniform() < 0.8:
                lo, hi = m.jnt_range[j]
                q[a] = rng.choice([lo, hi, rng.uniform(lo, hi)])
            else:
                q[a] = rng.uniform(-4, 4)
    return q


def model_fields(m):
    full = []
    for i in range(m.nbody):
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, m.body_iquat[i])
        R = R.reshape(3, 3)
        full.append(R @ np.diag(m.body_inertia[i]) @ R.T)
    key = m.key_qpos[0] if m.nkey else m.qpos0
    return [("sizes", [m.nq, m.nv, m.nu, m.na, m.nbody, m.njnt, m.neq, m.ntendon, m.nkey]),
            ("opt", [m.opt.timestep, *m.opt.gravity, m.opt.integrator]),
            ("body_mass", m.body_mass), ("body_inertia_full", np.array(full)),
            ("body_ipos", m.body_ipos), ("body_pos", m.body_pos), ("body_quat", m.body_quat),
            ("jnt_axis", m.jnt_axis), ("jnt_pos", m.jnt_pos), ("jnt_range", m.jnt_range),
            ("dof_armature", m.dof_armature), ("dof_damping", m.dof_damping),
            ("jnt_stiffness", m.jnt_stiffness),
            ("qpos0", m.qpos0), ("qpos_spring", m.qpos_spring), ("key_qpos", key),
            ("act_gear", m.actuator_gear[:, 0] if m.nu else []),
            ("ten_coef", m.wrap_prm if m.nwrap else [])]


def dyn_cmd(xml, n, seed, out, vscale=30.0):
    m = mujoco.MjModel.from_xml_path(xml)
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    d = mujoco.MjData(m)
    rng = np.random.default_rng(seed)
    cols = {k: [] for k in ["qpos", "qvel", "act", "ctrl", "qfrc_applied", "xfrc_applied", "M",
                            "bias", "passive", "qfrc_actuator", "act_dot", "qacc", "qacc_in",
                            "inverse", "xpos", "xquat", "xipos", "cond"]}
    M = np.zeros((m.nv, m.nv))
    for _ in range(n):
        mujoco.mj_resetData(m, d)
        d.qpos[:] = sample_q(m, rng)
        s = np.exp(rng.uniform(np.log(0.1), np.log(vscale)))
        d.qvel[:] = rng.normal(0, s, m.nv)
        d.act[:] = rng.normal(0, 1, m.na)
        d.ctrl[:] = rng.normal(0, 1, m.nu) * 2
        d.qfrc_applied[:] = rng.normal(0, 20, m.nv)
        d.xfrc_applied[1:] = rng.normal(0, 10, (m.nbody - 1, 6))
        mujoco.mj_forward(m, d)
        mujoco.mj_fullM(m, d, M)
        for k, v in [("qpos", d.qpos), ("qvel", d.qvel), ("act", d.act), ("ctrl", d.ctrl),
                     ("qfrc_applied", d.qfrc_applied), ("xfrc_applied", d.xfrc_applied),
                     ("M", M), ("bias", d.qfrc_bias), ("passive", d.qfrc_passive),
                     ("qfrc_actuator", d.qfrc_actuator), ("act_dot", d.act_dot),
                     ("qacc", d.qacc), ("xpos", d.xpos), ("xquat", d.xquat), ("xipos", d.xipos)]:
            cols[k].append(np.array(v).copy())
        cols["cond"].append([np.linalg.cond(M)])
        qa = rng.normal(0, 3, m.nv)
        d.qacc[:] = qa
        d.xfrc_applied[:] = 0  # inverse with xfrc: compare without wrenches
        mujoco.mj_inverse(m, d)
        cols["qacc_in"].append(qa)
        cols["inverse"].append(d.qfrc_inverse.copy())
    wr(out, model_fields(m) + [("n", [n])] + [(k, np.array(v)) for k, v in cols.items()])


def eqres_cmd(xml, n, seed, out):
    m = mujoco.MjModel.from_xml_path(xml)
    B = mujoco.mjtDisableBit
    m.opt.disableflags |= B.mjDSBL_CONTACT | B.mjDSBL_LIMIT | B.mjDSBL_FRICTIONLOSS
    d = mujoco.MjData(m)
    rng = np.random.default_rng(seed)
    qs, rs = [], []
    for _ in range(n):
        mujoco.mj_resetData(m, d)
        d.qpos[:] = sample_q(m, rng)
        mujoco.mj_forward(m, d)
        e = d.efc_type[:d.nefc] == mujoco.mjtConstraint.mjCNSTR_EQUALITY
        qs.append(d.qpos.copy())
        rs.append([np.abs(d.efc_pos[:d.nefc][e]).max() if e.any() else 0.0])
    wr(out, [("n", [n]), ("nq", [m.nq]), ("qpos", np.array(qs)), ("res", np.array(rs))])


CHAIN = """<mujoco model="vchain">
  <option timestep="0.001" gravity="0 0 -9.81" integrator="RK4"/>
  <worldbody>
{bodies}
  </worldbody>
</mujoco>
"""


def chain_cmd(xml_out, out, n, seed, masses):
    import mpmath as mp
    mp.mp.dps = 50
    ms = [float(x) for x in masses.split(",")]
    L = [0.3 + 0.1 * i for i in range(len(ms))]
    # body i: hinge at its origin, point mass (with tiny rotational inertia) at -L_i along z
    # inertia: thin rod about COM I = m L^2/12 about x and y, 1e-9 m about z (so it is legal)
    s, ind = "", "    "
    for i, (mi, li) in enumerate(zip(ms, L)):
        pos = "0 0 0" if i == 0 else f"0 0 {-L[i - 1]!r}"
        I = mi * li * li / 12.0
        s += ind * (i + 1) + f'<body name="b{i}" pos="{pos}">\n'
        s += ind * (i + 2) + f'<joint name="j{i}" type="hinge" axis="0 1 0"/>\n'
        s += ind * (i + 2) + (f'<inertial pos="0 0 {-li / 2!r}" mass="{mi!r}" '
                              f'diaginertia="{I!r} {I!r} {mi * 1e-9!r}"/>\n')
    for i in reversed(range(len(ms))):
        s += ind * (i + 1) + "</body>\n"
    with open(xml_out, "w") as f:
        f.write(CHAIN.format(bodies=s))
    m = mujoco.MjModel.from_xml_path(xml_out)
    d = mujoco.MjData(m)
    rng = np.random.default_rng(seed)
    nv = len(ms)
    g = mp.mpf("9.81")
    cols = {k: [] for k in ["qpos", "qvel", "M_ref", "bias_ref", "qacc_ref", "M_mj", "bias_mj",
                            "qacc_mj", "qfrc_applied"]}
    Mm = np.zeros((nv, nv))
    for _ in range(n):
        q = rng.uniform(-np.pi, np.pi, nv)
        v = rng.normal(0, rng.choice([0.3, 3.0, 30.0]), nv)
        tau = rng.normal(0, 5, nv)
        # Lagrangian in mpmath: absolute angle phi_i = sum_{k<=i} q_k; rotation about +y:
        # a point at (0,0,-r) in the body goes to (-r sin phi, 0, -r cos phi)
        qm = [mp.mpf(float(x)) for x in q]
        vm = [mp.mpf(float(x)) for x in v]
        phi = [sum(qm[:i + 1]) for i in range(nv)]
        Lm = [mp.mpf(repr(x)) for x in L]
        mm = [mp.mpf(repr(x)) for x in ms]
        Iy = [mm[i] * Lm[i] ** 2 / 12 for i in range(nv)]
        # COM position c_i(q) = sum_{k<i} L_k e(phi_k) + (L_i/2) e(phi_i), e(p) = (-sin p, -cos p)
        # Jacobian dc_i/dq_j = sum over segments k>=j up to i of d e(phi_k)/dphi_k * len_k
        def e_d(p):
            return (-mp.cos(p), mp.sin(p))
        def e_dd(p):
            return (mp.sin(p), mp.cos(p))
        def seglen(i, k):
            return Lm[k] if k < i else Lm[i] / 2
        M = mp.zeros(nv, nv)
        bias = mp.zeros(nv, 1)
        for i in range(nv):
            # J_i[j] (2-vector) and Jdot_i qdot
            J = []
            for j in range(nv):
                jx = mp.mpf(0); jz = mp.mpf(0)
                for k in range(j, i + 1):
                    ex, ez = e_d(phi[k]); jx += seglen(i, k) * ex; jz += seglen(i, k) * ez
                J.append((jx, jz))
            # c_ddot bias = sum_k len_k e_dd(phi_k) phidot_k^2
            ax = mp.mpf(0); az = mp.mpf(0)
            for k in range(i + 1):
                pd = sum(vm[:k + 1])
                ex, ez = e_dd(phi[k]); ax += seglen(i, k) * ex * pd * pd; az += seglen(i, k) * ez * pd * pd
            for a in range(nv):
                # rotation: omega_i = sum_{k<=i} qdot_k -> Jw[a] = 1 if a <= i
                wa = 1 if a <= i else 0
                for b in range(nv):
                    wb = 1 if b <= i else 0
                    M[a, b] += mm[i] * (J[a][0] * J[b][0] + J[a][1] * J[b][1]) + Iy[i] * wa * wb
                # bias: J^T m (Jdot qdot) + gravity: potential m g z, z-component index 1
                bias[a] += mm[i] * (J[a][0] * ax + J[a][1] * az) + mm[i] * g * J[a][1]
        taum = mp.matrix([mp.mpf(float(x)) for x in tau])
        qacc = mp.lu_solve(M, taum - bias)
        mujoco.mj_resetData(m, d)
        d.qpos[:] = q; d.qvel[:] = v; d.qfrc_applied[:] = tau
        mujoco.mj_forward(m, d)
        mujoco.mj_fullM(m, d, Mm)
        cols["qpos"].append(q); cols["qvel"].append(v); cols["qfrc_applied"].append(tau)
        cols["M_ref"].append([float(M[a, b]) for a in range(nv) for b in range(nv)])
        cols["bias_ref"].append([float(bias[a]) for a in range(nv)])
        cols["qacc_ref"].append([float(qacc[a]) for a in range(nv)])
        cols["M_mj"].append(Mm.copy()); cols["bias_mj"].append(d.qfrc_bias.copy())
        cols["qacc_mj"].append(d.qacc.copy())
    wr(out, [("n", [n]), ("nv", [nv])] + [(k, np.array(v)) for k, v in cols.items()])


if __name__ == "__main__":
    c = sys.argv[1]
    if c == "dyn":
        dyn_cmd(sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), sys.argv[5],
                float(sys.argv[6]) if len(sys.argv) > 6 else 30.0)
    elif c == "eqres":
        eqres_cmd(sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), sys.argv[5])
    elif c == "chain":
        chain_cmd(sys.argv[2], sys.argv[3], int(sys.argv[4]), int(sys.argv[5]), sys.argv[6])
    elif c not in ("growth", "ctraj", "cset"):
        sys.exit("unknown command")


def growth_main():
    """growth XML TRAJ DQ DV EVERY: MuJoCo's self-divergence curve on a builder trajectory
    (oracle.py traj file) after a one-time perturbation of size (DQ, DV) along 8 seeded
    directions; prints step, median max|Δqpos|, median max|Δqvel|."""
    xml, traj, dq, dv, every = sys.argv[2], sys.argv[3], float(sys.argv[4]), float(sys.argv[5]), int(sys.argv[6])
    with open(traj, "rb") as f:
        data = f.read()
    nl = data.index(b"\n")
    t, off = {}, nl + 1
    for item in data[:nl].decode().split()[1:]:
        k, n = item.rsplit(":", 1); n = int(n)
        t[k] = np.frombuffer(data[off:off + 8 * n], dtype="<f8"); off += 8 * n
    m = mujoco.MjModel.from_xml_path(xml)
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    m.opt.integrator = int(t["integrator"][0])
    ns = int(t["nstep"][0])
    ctrl = t["ctrl"].reshape(ns, m.nu)
    Q = t["qpos"].reshape(ns, m.nq); V = t["qvel"].reshape(ns, m.nv)
    d = mujoco.MjData(m)
    rng = np.random.default_rng(5)
    curves = []
    for _ in range(8):
        mujoco.mj_resetData(m, d)
        d.qpos[:] = t["qpos0"]
        u = rng.uniform(-1, 1, m.nv); mujoco.mj_integratePos(m, d.qpos, u / np.abs(u).max(), dq)
        w = rng.uniform(-1, 1, m.nv); d.qvel[:] = t["qvel0"] + dv * w / np.abs(w).max()
        d.act[:] = t["act0"]
        c = []
        for k in range(ns):
            d.ctrl[:] = ctrl[k]; mujoco.mj_step(m, d)
            if (k + 1) % every == 0 or k + 1 == ns:
                c.append((k + 1, np.abs(d.qpos - Q[k]).max(), np.abs(d.qvel - V[k]).max()))
        curves.append(c)
    for i in range(len(curves[0])):
        print(curves[0][i][0], "%.3e" % np.median([c[i][1] for c in curves]), "%.3e" % np.median([c[i][2] for c in curves]))


if __name__ == "__main__" and sys.argv[1] == "growth":
    growth_main()


def ctraj_main():
    """ctraj XML SECONDS CONE OUT: contact trajectory in MuJoCo's accuracy setting
    (tolerance 0, 1000 iterations, 100 line-search iterations), zero controls, from qpos0 or
    keyframe 0; per step qpos/qvel before the step and qacc of mj_forward; plus MuJoCo's own
    run from qvel0 moved by one ulp (its divergence floor)."""
    xml, secs, cone, out = sys.argv[2], float(sys.argv[3]), sys.argv[4], sys.argv[5]
    m = mujoco.MjModel.from_xml_path(xml)
    m.opt.tolerance = 0.0
    m.opt.iterations = 1000
    m.opt.ls_iterations = 100
    m.opt.cone = {"elliptic": mujoco.mjtCone.mjCONE_ELLIPTIC,
                  "pyramidal": mujoco.mjtCone.mjCONE_PYRAMIDAL}[cone]
    d = mujoco.MjData(m)
    key = int(sys.argv[6]) if len(sys.argv) > 6 else 0
    if m.nkey and key >= 0:
        mujoco.mj_resetDataKeyframe(m, d, key)
    q0, v0 = d.qpos.copy(), d.qvel.copy()
    n = int(round(secs / m.opt.timestep))
    Q, V, A, NC = [], [], [], []
    for _ in range(n):
        Q.append(d.qpos.copy()); V.append(d.qvel.copy())
        mujoco.mj_forward(m, d)
        A.append(d.qacc.copy()); NC.append(d.ncon)
        mujoco.mj_step(m, d)
    Q.append(d.qpos.copy())
    d2 = mujoco.MjData(m)
    d2.qpos[:] = q0
    d2.qvel[:] = np.nextafter(v0, np.inf)
    P = []
    for _ in range(n):
        mujoco.mj_step(m, d2)
        P.append(d2.qpos.copy())
    floor = [float(np.abs(P[k] - Q[k + 1]).max()) for k in range(n)]
    wr(out, [("nstep", [n]), ("cone", [1.0 if cone == "elliptic" else 0.0]), ("qpos", np.array(Q)),
             ("qvel", np.array(V)), ("qacc", np.array(A)), ("ncon", NC), ("floor", floor),
             ("warnings", [sum(int(d.warning[i].number) for i in range(len(d.warning)))])])


if __name__ == "__main__" and sys.argv[1] == "ctraj":
    ctraj_main()


def cset_main():
    """cset XML N SEED CAT OUT: two free boxes (bodies 1, 2) over a floor plane; N poses of
    category CAT (flush | side | edge | random); MuJoCo 4.1.0's full contact list per pose
    (geom1, geom2, dist, pos, frame, exclude), for point-by-point comparison."""
    xml, n, seed, cat, out = sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), sys.argv[5], sys.argv[6]
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    rng = np.random.default_rng(seed)
    hA, hB = m.geom_size[1].copy(), m.geom_size[2].copy()

    def quat_axis(ax, ang):
        ax = np.asarray(ax, float); ax = ax / np.linalg.norm(ax)
        return np.r_[np.cos(ang / 2), np.sin(ang / 2) * ax]

    Q, C = [], []
    for _ in range(n):
        q = m.qpos0.copy()
        if cat == "flush":
            ya, yb = rng.uniform(-np.pi, np.pi, 2)
            q[0:3] = [rng.uniform(-0.1, 0.1), rng.uniform(-0.1, 0.1), hA[2]]
            q[3:7] = quat_axis([0, 0, 1], ya)
            off = rng.uniform(-0.5, 0.5, 2) * min(hA[0], hA[1])
            q[7:10] = [q[0] + off[0], q[1] + off[1], 2 * hA[2] + hB[2]]
            q[10:14] = quat_axis([0, 0, 1], yb) if rng.uniform() < 0.5 else quat_axis([0, 0, 1], ya)
        elif cat == "side":
            q[0:3] = [0.0, 0.0, hA[2]]
            q[3:7] = [1, 0, 0, 0]
            q[7:10] = [hA[0] + hB[0] + rng.choice([0.0, -1e-6, 1e-6, -1e-4]), rng.uniform(-1, 1) * hA[1], hB[2]]
            q[10:14] = [1, 0, 0, 0]
        elif cat == "edge":
            a = rng.uniform(0.6, 0.9)
            q[0:3] = [0, 0, 0.5]
            q[3:7] = quat_axis([1, 0, 0], a)
            q[10:14] = quat_axis([0, 1, 0], rng.uniform(0.6, 0.9))
            # B above A, lowered until it just penetrates: search the touching height
            lo, hi = 0.5, 0.5 + 2 * (np.linalg.norm(hA) + np.linalg.norm(hB))
            for _ in range(80):
                mid = 0.5 * (lo + hi)
                q[7:10] = [rng.uniform(-1e-3, 1e-3) * 0, 0, mid]
                d.qpos[:] = q; mujoco.mj_forward(m, d)
                pen = any(c.geom1 == 1 and c.geom2 == 2 and c.dist < 0 for c in d.contact[:d.ncon])
                lo, hi = (mid, hi) if pen else (lo, mid)
            q[7:10] = [0, 0, lo - rng.uniform(1e-6, 1e-3)]
        else:
            q[0:3] = [0, 0, rng.uniform(0.0, 0.3)]
            u = rng.normal(size=4); q[3:7] = u / np.linalg.norm(u)
            q[7:10] = q[0:3] + rng.normal(0, 0.6, 3) * np.linalg.norm(hA)
            u = rng.normal(size=4); q[10:14] = u / np.linalg.norm(u)
        d.qpos[:] = q
        mujoco.mj_forward(m, d)
        Q.append(q.copy())
        rows = []
        for c in d.contact[:d.ncon]:
            rows.append([c.geom1, c.geom2, c.dist, *c.pos, *c.frame, c.exclude])
        C.append(rows)
    nc = [len(r) for r in C]
    flat = [x for r in C for row in r for x in row]
    wr(out, [("n", [n]), ("ncon", nc), ("qpos", np.array(Q)), ("con", flat if flat else [0.0])])


if __name__ == "__main__" and sys.argv[1] == "cset":
    cset_main()
